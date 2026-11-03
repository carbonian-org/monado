// Copyright 2026, Carbonian
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Carbonian: H.264 with NVENC called directly (no ffmpeg), for the phone compositor target.
 *
 * CUDA and NVENC are opened at run time (ffnvcodec's loaders: libcuda and libnvidia-encode, which the NVIDIA driver brings), so the
 * build needs only ffnvcodec's headers (MIT, header only) and nothing is linked. One RGBA frame in, one H.264 access unit out,
 * synchronously: the unit belongs to the frame given, so a frame's pose is paired with it exactly. Low latency: preset P1, ultra low
 * latency tuning, constant bitrate, no B-frames, the parameter sets repeated, an IDR every two seconds or when asked.
 *
 * @ingroup comp_main
 */

#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

struct phone_nvenc;

/*!
 * Opens an encoder for @p width x @p height RGBA frames (R, G, B, A bytes) on the first CUDA device.
 * Returns NULL (and says why through @p why, if not NULL) when there is no NVIDIA driver, no NVENC or the session refuses.
 */
struct phone_nvenc *
phone_nvenc_create(uint32_t width, uint32_t height, uint32_t fps, uint32_t bitrate_bps, char *why, size_t why_len);

/*!
 * Encodes one frame; the access unit is copied to @p out (at most @p cap bytes). Returns its length, 0 on failure.
 * @p stride is the bytes between the rows of @p rgba: wider than the encoder's width, the left part of the picture is what is encoded.
 * @p force_idr makes it a key frame (a new viewer needs one).
 */
size_t
phone_nvenc_encode(struct phone_nvenc *e,
                   const uint8_t *rgba,
                   size_t stride,
                   bool force_idr,
                   uint32_t frame_id,
                   uint8_t *out,
                   size_t cap);

void
phone_nvenc_destroy(struct phone_nvenc *e);

#ifdef __cplusplus
}
#endif
