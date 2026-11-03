// Copyright 2026, Carbonian
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Carbonian: H.264 with NVENC called directly (no ffmpeg). See comp_phone_nvenc.h.
 * @ingroup comp_main
 */

#include "comp_phone_nvenc.h"

#include <ffnvcodec/dynlink_loader.h>

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

struct phone_nvenc
{
	CudaFunctions *cu;
	NvencFunctions *nvdl;
	NV_ENCODE_API_FUNCTION_LIST fn;
	CUcontext ctx;
	void *enc;
	NV_ENC_INPUT_PTR in;
	NV_ENC_OUTPUT_PTR out;
	uint32_t width, height;
	bool session;
};

static void
why_set(char *why, size_t len, const char *what, long code)
{
	if (why != NULL && len > 0) {
		snprintf(why, len, "%s (%ld)", what, code);
	}
}

struct phone_nvenc *
phone_nvenc_create(uint32_t width, uint32_t height, uint32_t fps, uint32_t bitrate_bps, char *why, size_t why_len)
{
	struct phone_nvenc *e = calloc(1, sizeof *e);
	if (e == NULL) {
		return NULL;
	}
	e->width = width;
	e->height = height;

	if (cuda_load_functions(&e->cu, NULL) < 0) {
		why_set(why, why_len, "no libcuda (the NVIDIA driver's)", 0);
		goto fail;
	}
	if (nvenc_load_functions(&e->nvdl, NULL) < 0) {
		why_set(why, why_len, "no libnvidia-encode (the NVIDIA driver's)", 0);
		goto fail;
	}
	CUresult cr = e->cu->cuInit(0);
	CUdevice dev;
	if (cr != CUDA_SUCCESS || e->cu->cuDeviceGet(&dev, 0) != CUDA_SUCCESS) {
		why_set(why, why_len, "no CUDA device", cr);
		goto fail;
	}
	cr = e->cu->cuCtxCreate(&e->ctx, 0, dev);
	if (cr != CUDA_SUCCESS) {
		why_set(why, why_len, "cuCtxCreate", cr);
		goto fail;
	}

	e->fn.version = NV_ENCODE_API_FUNCTION_LIST_VER;
	NVENCSTATUS ns = e->nvdl->NvEncodeAPICreateInstance(&e->fn);
	if (ns != NV_ENC_SUCCESS) {
		why_set(why, why_len, "NvEncodeAPICreateInstance (the driver is older than the headers)", ns);
		goto fail;
	}

	NV_ENC_OPEN_ENCODE_SESSION_EX_PARAMS op = {0};
	op.version = NV_ENC_OPEN_ENCODE_SESSION_EX_PARAMS_VER;
	op.deviceType = NV_ENC_DEVICE_TYPE_CUDA;
	op.device = e->ctx;
	op.apiVersion = NVENCAPI_VERSION;
	ns = e->fn.nvEncOpenEncodeSessionEx(&op, &e->enc);
	if (ns != NV_ENC_SUCCESS) {
		why_set(why, why_len, "nvEncOpenEncodeSessionEx", ns);
		goto fail;
	}
	e->session = true;

	NV_ENC_PRESET_CONFIG pc = {0};
	pc.version = NV_ENC_PRESET_CONFIG_VER;
	pc.presetCfg.version = NV_ENC_CONFIG_VER;
	ns = e->fn.nvEncGetEncodePresetConfigEx(e->enc, NV_ENC_CODEC_H264_GUID, NV_ENC_PRESET_P1_GUID,
	                                        NV_ENC_TUNING_INFO_ULTRA_LOW_LATENCY, &pc);
	if (ns != NV_ENC_SUCCESS) {
		why_set(why, why_len, "nvEncGetEncodePresetConfigEx", ns);
		goto fail;
	}
	NV_ENC_CONFIG cfg = pc.presetCfg;
	cfg.version = NV_ENC_CONFIG_VER;
	uint32_t gop = fps * 2;
	cfg.gopLength = gop;
	cfg.frameIntervalP = 1; // no B-frames: a unit out for each frame in
	cfg.rcParams.rateControlMode = NV_ENC_PARAMS_RC_CBR;
	cfg.rcParams.averageBitRate = bitrate_bps;
	cfg.rcParams.maxBitRate = bitrate_bps;
	cfg.rcParams.vbvBufferSize = bitrate_bps / fps; // one frame of buffer: the latency stays one frame
	cfg.rcParams.vbvInitialDelay = bitrate_bps / fps;
	cfg.encodeCodecConfig.h264Config.idrPeriod = gop;
	cfg.encodeCodecConfig.h264Config.repeatSPSPPS = 1;
	cfg.encodeCodecConfig.h264Config.sliceMode = 3; // one slice per frame: one NAL a frame, one unit
	cfg.encodeCodecConfig.h264Config.sliceModeData = 1;

	NV_ENC_INITIALIZE_PARAMS ip = {0};
	ip.version = NV_ENC_INITIALIZE_PARAMS_VER;
	ip.encodeGUID = NV_ENC_CODEC_H264_GUID;
	ip.presetGUID = NV_ENC_PRESET_P1_GUID;
	ip.tuningInfo = NV_ENC_TUNING_INFO_ULTRA_LOW_LATENCY;
	ip.encodeWidth = ip.darWidth = ip.maxEncodeWidth = width;
	ip.encodeHeight = ip.darHeight = ip.maxEncodeHeight = height;
	ip.frameRateNum = fps;
	ip.frameRateDen = 1;
	ip.enablePTD = 1;
	ip.encodeConfig = &cfg;
	ns = e->fn.nvEncInitializeEncoder(e->enc, &ip);
	if (ns != NV_ENC_SUCCESS) {
		why_set(why, why_len, "nvEncInitializeEncoder", ns);
		goto fail;
	}

	NV_ENC_CREATE_INPUT_BUFFER ib = {0};
	ib.version = NV_ENC_CREATE_INPUT_BUFFER_VER;
	ib.width = width;
	ib.height = height;
	ib.bufferFmt = NV_ENC_BUFFER_FORMAT_ABGR; // R, G, B, A in memory order
	ns = e->fn.nvEncCreateInputBuffer(e->enc, &ib);
	if (ns != NV_ENC_SUCCESS) {
		why_set(why, why_len, "nvEncCreateInputBuffer", ns);
		goto fail;
	}
	e->in = ib.inputBuffer;

	NV_ENC_CREATE_BITSTREAM_BUFFER bb = {0};
	bb.version = NV_ENC_CREATE_BITSTREAM_BUFFER_VER;
	ns = e->fn.nvEncCreateBitstreamBuffer(e->enc, &bb);
	if (ns != NV_ENC_SUCCESS) {
		why_set(why, why_len, "nvEncCreateBitstreamBuffer", ns);
		goto fail;
	}
	e->out = bb.bitstreamBuffer;
	return e;

fail:
	phone_nvenc_destroy(e);
	return NULL;
}

size_t
phone_nvenc_encode(struct phone_nvenc *e,
                   const uint8_t *rgba,
                   size_t stride,
                   bool force_idr,
                   uint32_t frame_id,
                   uint8_t *out,
                   size_t cap)
{
	e->cu->cuCtxPushCurrent(e->ctx);
	NV_ENC_LOCK_INPUT_BUFFER li = {0};
	li.version = NV_ENC_LOCK_INPUT_BUFFER_VER;
	li.inputBuffer = e->in;
	if (e->fn.nvEncLockInputBuffer(e->enc, &li) != NV_ENC_SUCCESS) {
		e->cu->cuCtxPopCurrent(NULL);
		return 0;
	}
	const size_t row = (size_t)e->width * 4;
	for (uint32_t y = 0; y < e->height; y++) {
		memcpy((uint8_t *)li.bufferDataPtr + (size_t)y * li.pitch, rgba + (size_t)y * stride, row);
	}
	uint32_t pitch = li.pitch;
	e->fn.nvEncUnlockInputBuffer(e->enc, e->in);

	NV_ENC_PIC_PARAMS pp = {0};
	pp.version = NV_ENC_PIC_PARAMS_VER;
	pp.inputWidth = e->width;
	pp.inputHeight = e->height;
	pp.inputPitch = pitch;
	pp.inputBuffer = e->in;
	pp.outputBitstream = e->out;
	pp.bufferFmt = NV_ENC_BUFFER_FORMAT_ABGR;
	pp.pictureStruct = NV_ENC_PIC_STRUCT_FRAME;
	pp.inputTimeStamp = frame_id;
	if (force_idr) {
		pp.encodePicFlags = NV_ENC_PIC_FLAG_FORCEIDR | NV_ENC_PIC_FLAG_OUTPUT_SPSPPS;
	}
	if (e->fn.nvEncEncodePicture(e->enc, &pp) != NV_ENC_SUCCESS) {
		e->cu->cuCtxPopCurrent(NULL);
		return 0;
	}

	NV_ENC_LOCK_BITSTREAM lb = {0};
	lb.version = NV_ENC_LOCK_BITSTREAM_VER;
	lb.outputBitstream = e->out;
	if (e->fn.nvEncLockBitstream(e->enc, &lb) != NV_ENC_SUCCESS) {
		e->cu->cuCtxPopCurrent(NULL);
		return 0;
	}
	size_t n = lb.bitstreamSizeInBytes;
	if (n > cap) {
		n = 0;
	} else {
		memcpy(out, lb.bitstreamBufferPtr, n);
	}
	e->fn.nvEncUnlockBitstream(e->enc, e->out);
	e->cu->cuCtxPopCurrent(NULL);
	return n;
}

void
phone_nvenc_destroy(struct phone_nvenc *e)
{
	if (e == NULL) {
		return;
	}
	if (e->session) {
		if (e->out != NULL) {
			e->fn.nvEncDestroyBitstreamBuffer(e->enc, e->out);
		}
		if (e->in != NULL) {
			e->fn.nvEncDestroyInputBuffer(e->enc, e->in);
		}
		e->fn.nvEncDestroyEncoder(e->enc);
	}
	if (e->ctx != NULL) {
		e->cu->cuCtxDestroy(e->ctx);
	}
	if (e->nvdl != NULL) {
		nvenc_free_functions(&e->nvdl);
	}
	if (e->cu != NULL) {
		cuda_free_functions(&e->cu);
	}
	free(e);
}
