// Copyright 2019-2026, Collabora, Ltd.
// Copyright 2024-2026, NVIDIA CORPORATION.
// Copyright 2026, Carbonian
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Carbonian: a compositor target that sends the picture to a phone (no window, nothing presented).
 *
 * Modelled on the debug image target: the compositor renders into images of its own. After each frame the image is
 * copied to host memory and written, with a small header (frame number, the head's pose at the display time, the time),
 * to the encoder (the header on its descriptor 3, the pixels on its standard input) (carbonian-vr-phone-encode, the carbonian-vr-phone package), which encodes H.264 with the GPU's NVENC and
 * sends it to the phone's app over USB tethering. The pose lets the phone reproject the picture with its own, faster
 * gyroscope (timewarp). Nothing is shown on the Dell, so the compositor can run on any GPU, the NVIDIA one included
 * (no window to present to: the graphics queue is enough).
 *
 * XRT_COMPOSITOR_FORCE_PHONE=1 selects it. XRT_PHONE_ENCODER names the encoder program (default carbonian-vr-phone-encode, from
 * the PATH), XRT_PHONE_ARGS gives it extra arguments (e.g. "--host 192.168.87.220 --bitrate 40M").
 * Each frame: on descriptor 3 'PHF1', frame id (u32), time ns (u64), pose qx qy qz qw px py pz (7 x f32), width, height
 * (u32 each); on the standard input width*height RGBA bytes.
 *
 * @ingroup comp_main
 */

#include "util/u_misc.h"
#include "util/u_pacing.h"
#include "util/u_pretty_print.h"
#include "util/u_debug.h"

#include "xrt/xrt_device.h"

#include "main/comp_window.h"

#ifdef XRT_HAVE_FFNVCODEC
#include "main/comp_phone_nvenc.h"
#include <pthread.h>
#include <stdatomic.h>
#include <netdb.h>
#include <arpa/inet.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <sys/socket.h>
#include <time.h>
#endif

#include <errno.h>
#include <fcntl.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <sys/wait.h>


/*
 *
 * Structs and defines.
 *
 */

struct phone_target
{
	//! Base "class", so that we are a target the compositor can use.
	struct comp_target base;

	//! For error checking.
	int64_t index;

	//! Used to create the Vulkan resources, also manages index.
	struct comp_scratch_single_images target;

	/*!
	 * Storage for 'exported' images, these are pointed at by
	 * comt_target::images pointer in the @p base struct.
	 */
	struct comp_target_image images[COMP_SCRATCH_NUM_IMAGES];

	//! Compositor frame pacing helper.
	struct u_pacing_compositor *upc;

	// So we know we can free Vulkan resources safely.
	bool has_init_vulkan;

	// The copy to host memory.
	struct
	{
		VkBuffer buffer;
		VkDeviceMemory memory;
		void *map;
		VkDeviceSize size;
		VkCommandPool pool;
		VkCommandBuffer cmd;
		VkFence fence;
		bool ready;
	} readback;

#ifdef XRT_HAVE_FFNVCODEC
	//! NVENC in the compositor (no ffmpeg), and the thread that sends its units to the phone.
	struct
	{
		struct phone_nvenc *nv;
		uint8_t *au; //!< The unit just encoded.
		size_t cap;
		pthread_t thread;
		bool running;
		pthread_mutex_t lock;
		pthread_cond_t cond;
		uint8_t *msg; //!< The mailbox: the newest message (length, header, unit); a newer one replaces an unsent one.
		size_t msg_len, msg_cap;
		atomic_int fd; //!< The phone's socket, -1 while there is no phone.
		atomic_bool need_idr;
		atomic_bool connected;
		char host[64];
		bool flat;        //!< Only the left half of the picture is encoded.
		size_t src_stride; //!< The readback's bytes per row.
		FILE *rec;        //!< The recording tap: the units as encoded (see nv_rec_poll).
		unsigned rec_poll;
	} nv;
#endif

	// The encoder process.
	struct
	{
		pid_t pid;
		int fd;      //!< Its standard input, the pixels; -1 when it is not running.
		int meta_fd; //!< Its descriptor 3, the frame headers.
		uint32_t frame;
		bool warned;
	} enc;

	//! Where the time goes, summed over a few seconds (ns).
	struct
	{
		int64_t gpu_wait, write, frames, since;
	} prof;
};

DEBUG_GET_ONCE_OPTION(phone_encoder, "XRT_PHONE_ENCODER", "carbonian-vr-phone-encode")
DEBUG_GET_ONCE_OPTION(phone_args, "XRT_PHONE_ARGS", "")


/*
 *
 * The encoder.
 *
 */

static void
enc_stop(struct phone_target *pt)
{
	if (pt->enc.fd >= 0) {
		close(pt->enc.fd);
		pt->enc.fd = -1;
	}
	if (pt->enc.meta_fd >= 0) {
		close(pt->enc.meta_fd);
		pt->enc.meta_fd = -1;
	}
	if (pt->enc.pid > 0) {
		waitpid(pt->enc.pid, NULL, 0);
		pt->enc.pid = 0;
	}
}

static void
enc_start(struct phone_target *pt, uint32_t w, uint32_t h)
{
	struct comp_compositor *c = pt->base.c;

	// Two pipes: the pixels (the encoder's standard input, handed straight on to ffmpeg, no copy in between; as large
	// a buffer as an ordinary user may have) and the frame headers (descriptor 3).
	int p[2], m[2];
	if (pipe(p) != 0 || pipe(m) != 0) {
		COMP_ERROR(c, "phone: pipe: %s", strerror(errno));
		return;
	}
	fcntl(p[1], F_SETPIPE_SZ, 1 << 20);

	char size[32], fps[16];
	snprintf(size, sizeof size, "%ux%u", w, h);
	snprintf(fps, sizeof fps, "%.0f", 1e9 / (double)c->settings.nominal_frame_interval_ns);

	// Extra arguments, split on blanks.
	char *extra = strdup(debug_get_option_phone_args());
	char *argv[40];
	int n = 0;
	argv[n++] = (char *)debug_get_option_phone_encoder();
	argv[n++] = "--size";
	argv[n++] = size;
	argv[n++] = "--fps";
	argv[n++] = fps;
	for (char *tok = strtok(extra, " "); tok != NULL && n < 38; tok = strtok(NULL, " ")) {
		argv[n++] = tok;
	}
	argv[n] = NULL;

	pid_t pid = fork();
	if (pid < 0) {
		COMP_ERROR(c, "phone: fork: %s", strerror(errno));
		close(p[0]);
		close(p[1]);
		close(m[0]);
		close(m[1]);
		free(extra);
		return;
	}
	if (pid == 0) {
		dup2(p[0], 0);
		dup2(m[0], 3);
		close(p[0]);
		close(p[1]);
		close(m[0]);
		close(m[1]);
		// the child must not keep what the compositor has open (the head tracking's socket among it: a connection the driver closes
		// stays half open while a copy of it lives here): everything above descriptor 3 goes
		close_range(4, ~0U, 0);
		execvp(argv[0], argv);
		fprintf(stderr, "phone: cannot run %s: %s\n", argv[0], strerror(errno));
		_exit(127);
	}
	free(extra);
	close(p[0]);
	close(m[0]);
	pt->enc.meta_fd = m[1];
	signal(SIGPIPE, SIG_IGN); // an encoder that ends is a lost phone, not a dead compositor
	pt->enc.pid = pid;
	pt->enc.fd = p[1];
	COMP_INFO(c, "phone: encoder %s started for %s at %s fps", debug_get_option_phone_encoder(), size, fps);
}

static bool
write_all(int fd, const void *data, size_t len)
{
	const uint8_t *b = data;
	while (len > 0) {
		ssize_t n = write(fd, b, len);
		if (n < 0) {
			if (errno == EINTR) {
				continue;
			}
			return false;
		}
		b += n;
		len -= (size_t)n;
	}
	return true;
}

static void
put_u32(uint8_t *b, uint32_t v)
{
	memcpy(b, &v, 4);
}

static void
put_f32(uint8_t *b, float v)
{
	memcpy(b, &v, 4);
}

#ifdef XRT_HAVE_FFNVCODEC
/*
 *
 * NVENC in the compositor: the unit of a frame goes straight to the phone (no encoder program, no ffmpeg), so the pose in its
 * header is the one of exactly that frame. A thread of its own sends, from a mailbox that keeps the newest message only: a phone
 * that stalls costs frames, never latency; after a second without taking data the connection is dropped and made again with an IDR.
 *
 */

#define NV_PORT 7702

static bool
nv_find_phone(char *out, size_t len)
{
	// the neighbour of the USB tethering interface (rndis_host, cdc_ncm, cdc_ether)
	FILE *f = popen("for d in /sys/class/net/*; do case $(basename $(readlink $d/device/driver 2>/dev/null)) in "
	                "rndis_host|cdc_ncm|cdc_ether) ip -4 neigh show dev $(basename $d) 2>/dev/null | "
	                "awk '$NF!=\"FAILED\" && $NF!=\"INCOMPLETE\" {print $1; exit}';; esac; done | head -1",
	                "r");
	if (f == NULL) {
		return false;
	}
	bool ok = fgets(out, (int)len, f) != NULL;
	pclose(f);
	if (ok) {
		out[strcspn(out, "\r\n")] = '\0';
	}
	return ok && out[0] != '\0';
}

static void
nv_sleep_ms(long ms)
{
	struct timespec ts = {.tv_sec = ms / 1000, .tv_nsec = (ms % 1000) * 1000000L};
	nanosleep(&ts, NULL);
}

static void *
nv_sender(void *ptr)
{
	struct phone_target *pt = (struct phone_target *)ptr;
	struct comp_compositor *c = pt->base.c;
	uint8_t *buf = NULL;
	size_t cap = 0;

	for (;;) {
		pthread_mutex_lock(&pt->nv.lock);
		bool run = pt->nv.running;
		pthread_mutex_unlock(&pt->nv.lock);
		if (!run) {
			break;
		}

		int fd = atomic_load(&pt->nv.fd);
		if (fd < 0) {
			char host[64];
			const char *h = getenv("XRT_PHONE_HOST");
			if (h != NULL && h[0] != '\0') {
				snprintf(host, sizeof host, "%s", h);
			} else if (!nv_find_phone(host, sizeof host)) {
				nv_sleep_ms(500);
				continue;
			}
			fd = socket(AF_INET, SOCK_STREAM, 0);
			struct sockaddr_in sa = {.sin_family = AF_INET, .sin_port = htons(NV_PORT)};
			struct timeval tv = {.tv_sec = 1};
			if (fd >= 0) {
				setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof tv);
			}
			if (fd < 0 || inet_pton(AF_INET, host, &sa.sin_addr) != 1 || connect(fd, (struct sockaddr *)&sa, sizeof sa) != 0) {
				if (fd >= 0) {
					close(fd);
				}
				nv_sleep_ms(500);
				continue;
			}
			int one = 1;
			setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof one);
			atomic_store(&pt->nv.need_idr, true); // a new viewer starts on a key frame
			atomic_store(&pt->nv.fd, fd);
			atomic_store(&pt->nv.connected, true);
			COMP_INFO(c, "phone: connected to %s:%d (NVENC)", host, NV_PORT);
		}

		pthread_mutex_lock(&pt->nv.lock);
		struct timespec until;
		clock_gettime(CLOCK_REALTIME, &until);
		until.tv_sec += 1;
		while (pt->nv.running && pt->nv.msg_len == 0) {
			if (pthread_cond_timedwait(&pt->nv.cond, &pt->nv.lock, &until) != 0) {
				break;
			}
		}
		size_t n = pt->nv.msg_len;
		if (n > 0) {
			if (cap < n) {
				buf = realloc(buf, n);
				cap = buf != NULL ? n : 0;
			}
			if (buf != NULL) {
				memcpy(buf, pt->nv.msg, n);
			}
			pt->nv.msg_len = 0;
		}
		pthread_mutex_unlock(&pt->nv.lock);
		if (n == 0 || buf == NULL) {
			continue;
		}

		size_t off = 0;
		while (off < n) {
			ssize_t w = send(fd, buf + off, n - off, MSG_NOSIGNAL);
			if (w <= 0) {
				break;
			}
			off += (size_t)w;
		}
		if (off < n) {
			COMP_INFO(c, "phone: the phone left (NVENC)");
			atomic_store(&pt->nv.connected, false);
			atomic_store(&pt->nv.fd, -1);
			close(fd);
		}
	}
	int fd = atomic_load(&pt->nv.fd);
	if (fd >= 0) {
		close(fd);
		atomic_store(&pt->nv.fd, -1);
	}
	atomic_store(&pt->nv.connected, false);
	free(buf);
	return NULL;
}

static void
nv_stop(struct phone_target *pt)
{
	if (pt->nv.rec != NULL) {
		fclose(pt->nv.rec);
		pt->nv.rec = NULL;
	}
	if (pt->nv.running) {
		pthread_mutex_lock(&pt->nv.lock);
		pt->nv.running = false;
		pthread_cond_signal(&pt->nv.cond);
		pthread_mutex_unlock(&pt->nv.lock);
		pthread_join(pt->nv.thread, NULL);
		pthread_mutex_destroy(&pt->nv.lock);
		pthread_cond_destroy(&pt->nv.cond);
	}
	if (pt->nv.nv != NULL) {
		phone_nvenc_destroy(pt->nv.nv);
		pt->nv.nv = NULL;
	}
	free(pt->nv.au);
	free(pt->nv.msg);
	pt->nv.au = NULL;
	pt->nv.msg = NULL;
	pt->nv.msg_len = pt->nv.msg_cap = 0;
}

static bool
nv_start(struct phone_target *pt, uint32_t w, uint32_t h)
{
	struct comp_compositor *c = pt->base.c;
	char why[160] = "";
	uint32_t fps = (uint32_t)(1e9 / (double)c->settings.nominal_frame_interval_ns + 0.5);
	const char *br = getenv("XRT_PHONE_BITRATE");
	uint32_t bitrate = br != NULL && atoi(br) > 0 ? (uint32_t)atoi(br) : 25000000u;

	// XRT_PHONE_VIEW=flat: the runtime renders two eyes of the screen's size side by side (the simulated HMD, SIMULATED_PHONE_FLAT), and only the
	// left one is encoded: the phone shows it over its whole screen (one flat view, all its pixels)
	const char *vw = getenv("XRT_PHONE_VIEW");
	pt->nv.flat = vw != NULL && strcmp(vw, "flat") == 0;
	pt->nv.src_stride = (size_t)w * 4;
	if (pt->nv.flat) {
		w /= 2;
	}
	pt->nv.nv = phone_nvenc_create(w, h, fps, bitrate, why, sizeof why);
	if (pt->nv.nv == NULL) {
		COMP_INFO(c, "phone: NVENC not used: %s; the encoder program instead", why);
		return false;
	}
	pt->nv.cap = 4u << 20;
	pt->nv.au = malloc(pt->nv.cap);
	pt->nv.msg_cap = pt->nv.cap + 64;
	pt->nv.msg = malloc(pt->nv.msg_cap);
	pt->nv.msg_len = 0;
	atomic_store(&pt->nv.fd, -1);
	atomic_store(&pt->nv.connected, false);
	atomic_store(&pt->nv.need_idr, true);
	pthread_mutex_init(&pt->nv.lock, NULL);
	pthread_cond_init(&pt->nv.cond, NULL);
	pt->nv.running = true;
	if (pt->nv.au == NULL || pt->nv.msg == NULL || pthread_create(&pt->nv.thread, NULL, nv_sender, pt) != 0) {
		pt->nv.running = false;
		pthread_mutex_destroy(&pt->nv.lock);
		pthread_cond_destroy(&pt->nv.cond);
		nv_stop(pt);
		return false;
	}
	COMP_INFO(c, "phone: NVENC in the compositor, %ux%u at %u fps, %u kbit/s (no ffmpeg)%s", w, h, fps, bitrate / 1000,
	          pt->nv.flat ? ", the left half of the picture (flat view)" : "");
	return true;
}

/*!
 * The recording tap: while the file $XDG_RUNTIME_DIR/carbonian-vr-phone-record exists, its first line names a file the encoded units
 * (both eyes, 2400x1080 side by side, no lens distortion: what the compositor drew) are appended to as a raw H.264 stream, from a key
 * frame; when it goes, the file is closed. `carbonian-vr-phone record` writes it, waits, removes it and cuts the eye out. Looked at every
 * 30 frames. Frames are encoded while recording even if no phone is there.
 */
static bool
nv_rec_poll(struct phone_target *pt)
{
	if (pt->nv.rec_poll++ % 30 != 0) {
		return pt->nv.rec != NULL;
	}
	const char *dir = getenv("XDG_RUNTIME_DIR");
	char ctl[256];
	snprintf(ctl, sizeof ctl, "%s/carbonian-vr-phone-record", dir != NULL && dir[0] != '\0' ? dir : "/tmp");
	FILE *f = fopen(ctl, "r");
	if (f == NULL) {
		if (pt->nv.rec != NULL) {
			fclose(pt->nv.rec);
			pt->nv.rec = NULL;
			COMP_INFO(pt->base.c, "phone: recording ended");
		}
		return false;
	}
	char path[512] = "";
	if (fgets(path, sizeof path, f) != NULL) {
		path[strcspn(path, "\r\n")] = '\0';
	}
	fclose(f);
	if (pt->nv.rec == NULL && path[0] != '\0') {
		pt->nv.rec = fopen(path, "wb");
		if (pt->nv.rec != NULL) {
			atomic_store(&pt->nv.need_idr, true); // the file starts on a key frame
			COMP_INFO(pt->base.c, "phone: recording the encoded stream to %s", path);
		}
	}
	return pt->nv.rec != NULL;
}

//! Encodes the frame in the readback buffer and leaves its message (length, header, unit) for the sender.
static void
nv_send(struct phone_target *pt, int64_t display_time_ns)
{
	bool recording = nv_rec_poll(pt);
	if (!atomic_load(&pt->nv.connected) && !recording) {
		return; // nobody to show it to and nothing to record: nothing is encoded
	}
	struct comp_compositor *c = pt->base.c;

	struct xrt_space_relation rel = XRT_SPACE_RELATION_ZERO;
	if (c->xdev != NULL) {
		xrt_device_get_tracked_pose(c->xdev, XRT_INPUT_GENERIC_HEAD_POSE, display_time_ns, &rel);
	}

	bool idr = atomic_exchange(&pt->nv.need_idr, false);
	uint32_t frame = pt->enc.frame++;
	size_t n = phone_nvenc_encode(pt->nv.nv, pt->readback.map, pt->nv.src_stride, idr, frame, pt->nv.au, pt->nv.cap);
	if (n == 0) {
		if (!pt->enc.warned) {
			COMP_WARN(c, "phone: NVENC failed to encode a frame");
			pt->enc.warned = true;
		}
		return;
	}

	if (pt->nv.rec != NULL) {
		fwrite(pt->nv.au, 1, n, pt->nv.rec);
	}
	if (!atomic_load(&pt->nv.connected)) {
		return; // only the recording wanted this frame
	}

	// 4 bytes big endian: the rest's length; then 40 bytes little endian: frame, time, the pose (qx qy qz qw px py pz); then the unit
	pthread_mutex_lock(&pt->nv.lock);
	uint8_t *m = pt->nv.msg;
	uint32_t len_be = __builtin_bswap32((uint32_t)(40 + n));
	memcpy(m, &len_be, 4);
	memcpy(m + 4, &frame, 4);
	uint64_t t = (uint64_t)os_monotonic_get_ns();
	memcpy(m + 8, &t, 8);
	const float pose[7] = {rel.pose.orientation.x, rel.pose.orientation.y, rel.pose.orientation.z, rel.pose.orientation.w,
	                       rel.pose.position.x,    rel.pose.position.y,    rel.pose.position.z};
	memcpy(m + 16, pose, 28);
	memcpy(m + 44, pt->nv.au, n);
	pt->nv.msg_len = 44 + n;
	pthread_cond_signal(&pt->nv.cond);
	pthread_mutex_unlock(&pt->nv.lock);
}
#endif

static void
enc_send(struct phone_target *pt, int64_t display_time_ns)
{
#ifdef XRT_HAVE_FFNVCODEC
	if (pt->nv.nv != NULL) {
		nv_send(pt, display_time_ns);
		return;
	}
#endif
	if (pt->enc.fd < 0) {
		return;
	}
	struct comp_compositor *c = pt->base.c;

	// The head's pose at the display time: what the picture was drawn for.
	struct xrt_space_relation rel = XRT_SPACE_RELATION_ZERO;
	if (c->xdev != NULL) {
		xrt_device_get_tracked_pose(c->xdev, XRT_INPUT_GENERIC_HEAD_POSE, display_time_ns, &rel);
	}

	uint8_t head[4 + 4 + 8 + 28 + 8];
	memcpy(head, "PHF1", 4);
	put_u32(head + 4, pt->enc.frame++);
	uint64_t t = (uint64_t)os_monotonic_get_ns();
	memcpy(head + 8, &t, 8);
	put_f32(head + 16, rel.pose.orientation.x);
	put_f32(head + 20, rel.pose.orientation.y);
	put_f32(head + 24, rel.pose.orientation.z);
	put_f32(head + 28, rel.pose.orientation.w);
	put_f32(head + 32, rel.pose.position.x);
	put_f32(head + 36, rel.pose.position.y);
	put_f32(head + 40, rel.pose.position.z);
	put_u32(head + 44, pt->base.width);
	put_u32(head + 48, pt->base.height);

	if (!write_all(pt->enc.meta_fd, head, sizeof head) || !write_all(pt->enc.fd, pt->readback.map, pt->readback.size)) {
		if (!pt->enc.warned) {
			COMP_WARN(c, "phone: the encoder is gone; frames are dropped");
			pt->enc.warned = true;
		}
		enc_stop(pt);
	}
}


/*
 *
 * Readback.
 *
 */

static bool
readback_init(struct phone_target *pt, uint32_t w, uint32_t h)
{
	struct vk_bundle *vk = &pt->base.c->base.vk;
	VkResult ret;

	pt->readback.size = (VkDeviceSize)w * h * 4;

	if (!vk_buffer_init(vk, pt->readback.size, VK_BUFFER_USAGE_TRANSFER_DST_BIT,
	                    VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT |
	                        VK_MEMORY_PROPERTY_HOST_CACHED_BIT,
	                    &pt->readback.buffer, &pt->readback.memory)) {
		// Without cached memory: slower reads, but it works.
		if (!vk_buffer_init(vk, pt->readback.size, VK_BUFFER_USAGE_TRANSFER_DST_BIT,
		                    VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT,
		                    &pt->readback.buffer, &pt->readback.memory)) {
			COMP_ERROR(pt->base.c, "phone: cannot allocate the readback buffer");
			return false;
		}
	}
	ret = vk->vkMapMemory(vk->device, pt->readback.memory, 0, VK_WHOLE_SIZE, 0, &pt->readback.map);
	if (ret != VK_SUCCESS) {
		COMP_ERROR(pt->base.c, "phone: vkMapMemory: %s", vk_result_string(ret));
		return false;
	}

	VkCommandPoolCreateInfo pci = {
	    .sType = VK_STRUCTURE_TYPE_COMMAND_POOL_CREATE_INFO,
	    .flags = VK_COMMAND_POOL_CREATE_RESET_COMMAND_BUFFER_BIT,
	    .queueFamilyIndex = vk->main_queue->family_index,
	};
	ret = vk->vkCreateCommandPool(vk->device, &pci, NULL, &pt->readback.pool);
	if (ret != VK_SUCCESS) {
		return false;
	}
	VkCommandBufferAllocateInfo cai = {
	    .sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO,
	    .commandPool = pt->readback.pool,
	    .level = VK_COMMAND_BUFFER_LEVEL_PRIMARY,
	    .commandBufferCount = 1,
	};
	ret = vk->vkAllocateCommandBuffers(vk->device, &cai, &pt->readback.cmd);
	if (ret != VK_SUCCESS) {
		return false;
	}
	VkFenceCreateInfo fci = {.sType = VK_STRUCTURE_TYPE_FENCE_CREATE_INFO};
	ret = vk->vkCreateFence(vk->device, &fci, NULL, &pt->readback.fence);
	if (ret != VK_SUCCESS) {
		return false;
	}

	// The renderer signals this binary semaphore when it is done with the image; the copy waits for it.
	VkSemaphoreCreateInfo sci = {.sType = VK_STRUCTURE_TYPE_SEMAPHORE_CREATE_INFO};
	ret = vk->vkCreateSemaphore(vk->device, &sci, NULL, &pt->base.semaphores.render_complete);
	if (ret != VK_SUCCESS) {
		return false;
	}
	pt->base.semaphores.render_complete_is_timeline = false;

	pt->readback.ready = true;
	return true;
}

static void
readback_free(struct phone_target *pt)
{
	struct vk_bundle *vk = &pt->base.c->base.vk;
	if (pt->base.semaphores.render_complete != VK_NULL_HANDLE) {
		vk->vkDestroySemaphore(vk->device, pt->base.semaphores.render_complete, NULL);
		pt->base.semaphores.render_complete = VK_NULL_HANDLE;
	}
	if (pt->readback.fence != VK_NULL_HANDLE) {
		vk->vkDestroyFence(vk->device, pt->readback.fence, NULL);
	}
	if (pt->readback.pool != VK_NULL_HANDLE) {
		vk->vkDestroyCommandPool(vk->device, pt->readback.pool, NULL);
	}
	if (pt->readback.map != NULL) {
		vk->vkUnmapMemory(vk->device, pt->readback.memory);
	}
	if (pt->readback.buffer != VK_NULL_HANDLE) {
		vk->vkDestroyBuffer(vk->device, pt->readback.buffer, NULL);
	}
	if (pt->readback.memory != VK_NULL_HANDLE) {
		vk->vkFreeMemory(vk->device, pt->readback.memory, NULL);
	}
	memset(&pt->readback, 0, sizeof pt->readback);
}

//! Copies the finished image to host memory (waits for the renderer's semaphore), then hands it to the encoder.
static void
readback_and_send(struct phone_target *pt, struct vk_bundle_queue *queue, uint32_t index, int64_t display_time_ns)
{
	struct vk_bundle *vk = &pt->base.c->base.vk;
	VkImage image = pt->images[index].handle;

	VkCommandBufferBeginInfo bi = {
	    .sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO,
	    .flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT,
	};
	vk->vkBeginCommandBuffer(pt->readback.cmd, &bi);

	VkImageSubresourceRange range = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
	VkImageMemoryBarrier to_src = {
	    .sType = VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER,
	    .srcAccessMask = VK_ACCESS_MEMORY_WRITE_BIT,
	    .dstAccessMask = VK_ACCESS_TRANSFER_READ_BIT,
	    .oldLayout = pt->base.final_layout,
	    .newLayout = VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL,
	    .srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED,
	    .dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED,
	    .image = image,
	    .subresourceRange = range,
	};
	vk->vkCmdPipelineBarrier(pt->readback.cmd, VK_PIPELINE_STAGE_ALL_COMMANDS_BIT, VK_PIPELINE_STAGE_TRANSFER_BIT, 0,
	                         0, NULL, 0, NULL, 1, &to_src);

	VkBufferImageCopy region = {
	    .imageSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1},
	    .imageExtent = {pt->base.width, pt->base.height, 1},
	};
	vk->vkCmdCopyImageToBuffer(pt->readback.cmd, image, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, pt->readback.buffer, 1,
	                           &region);

	VkImageMemoryBarrier back = to_src;
	back.srcAccessMask = VK_ACCESS_TRANSFER_READ_BIT;
	back.dstAccessMask = 0;
	back.oldLayout = VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL;
	back.newLayout = pt->base.final_layout;
	vk->vkCmdPipelineBarrier(pt->readback.cmd, VK_PIPELINE_STAGE_TRANSFER_BIT, VK_PIPELINE_STAGE_BOTTOM_OF_PIPE_BIT, 0,
	                         0, NULL, 0, NULL, 1, &back);
	vk->vkEndCommandBuffer(pt->readback.cmd);

	VkPipelineStageFlags wait_stage = VK_PIPELINE_STAGE_TRANSFER_BIT;
	VkSubmitInfo si = {
	    .sType = VK_STRUCTURE_TYPE_SUBMIT_INFO,
	    .waitSemaphoreCount = 1,
	    .pWaitSemaphores = &pt->base.semaphores.render_complete,
	    .pWaitDstStageMask = &wait_stage,
	    .commandBufferCount = 1,
	    .pCommandBuffers = &pt->readback.cmd,
	};

	int64_t t_a = os_monotonic_get_ns();
	os_mutex_lock(&queue->mutex);
	VkResult ret = vk->vkQueueSubmit(queue->queue, 1, &si, pt->readback.fence);
	os_mutex_unlock(&queue->mutex);
	if (ret != VK_SUCCESS) {
		COMP_ERROR(pt->base.c, "phone: vkQueueSubmit: %s", vk_result_string(ret));
		return;
	}
	ret = vk->vkWaitForFences(vk->device, 1, &pt->readback.fence, VK_TRUE, UINT64_MAX);
	vk->vkResetFences(vk->device, 1, &pt->readback.fence);
	if (ret != VK_SUCCESS) {
		return;
	}

	int64_t t_b = os_monotonic_get_ns();
	enc_send(pt, display_time_ns);
	int64_t t_c = os_monotonic_get_ns();

	pt->prof.gpu_wait += t_b - t_a;
	pt->prof.write += t_c - t_b;
	pt->prof.frames++;
	if (t_c - pt->prof.since > 3000000000LL) {
		COMP_INFO(pt->base.c, "phone: %.1f frames/s; per frame: waiting for the GPU %.1f ms, writing to the encoder %.1f ms",
		          pt->prof.frames * 1e9 / (double)(t_c - pt->prof.since), pt->prof.gpu_wait / 1e6 / pt->prof.frames,
		          pt->prof.write / 1e6 / pt->prof.frames);
		memset(&pt->prof, 0, sizeof pt->prof);
		pt->prof.since = t_c;
	}
}


/*
 *
 * Target members.
 *
 */

static bool
target_init_pre_vulkan(struct comp_target *ct)
{
	return true; // No-op
}

static bool
target_init_post_vulkan(struct comp_target *ct, uint32_t preferred_width, uint32_t preferred_height)
{
	struct phone_target *pt = (struct phone_target *)ct;

	// We now know Vulkan is running and we can use it.
	pt->has_init_vulkan = true;

	return true;
}

static bool
target_check_ready(struct comp_target *ct)
{
	return true; // Always ready.
}

static void
target_create_images(struct comp_target *ct,
                     const struct comp_target_create_images_info *create_info,
                     struct vk_bundle_queue *present_queue)
{
	struct phone_target *pt = (struct phone_target *)ct;
	struct vk_bundle *vk = &pt->base.c->base.vk;
	bool use_unorm = false, use_srgb = false, maybe_convert = false;

	assert(present_queue != NULL);
	(void)present_queue;

	// Paranoia.
	assert(pt->has_init_vulkan);

	// The scratch images are R8G8B8A8, as in the debug image target: pick the SRGB or the UNORM view the same way.
	for (uint32_t i = 0; i < create_info->format_count; i++) {
		VkFormat format = create_info->formats[i];

		if (!maybe_convert && format == VK_FORMAT_B8G8R8A8_UNORM) {
			use_unorm = true;
			maybe_convert = true;
			continue;
		}
		if (!maybe_convert && format == VK_FORMAT_B8G8R8A8_SRGB) {
			use_srgb = true;
			maybe_convert = true;
			continue;
		}
		if (format == VK_FORMAT_R8G8B8A8_UNORM) {
			use_unorm = true;
			maybe_convert = false;
			break;
		}
		if (format == VK_FORMAT_R8G8B8A8_SRGB) {
			use_srgb = true;
			maybe_convert = false;
			break;
		}
	}

	assert(use_unorm || use_srgb);
	if (maybe_convert) {
		COMP_WARN(ct->c, "Ignoring the format and picking something we use.");
	}

	// Do the allocation.
	comp_scratch_single_images_ensure_mutable(&pt->target, vk, create_info->extent);

	for (uint32_t i = 0; i < COMP_SCRATCH_NUM_IMAGES; i++) {
		pt->images[i].handle = pt->target.images[i].image;
		if (use_unorm) {
			pt->images[i].view = pt->target.images[i].unorm_view;
		}
		if (use_srgb) {
			pt->images[i].view = pt->target.images[i].srgb_view;
		}
	}

	pt->base.image_count = COMP_SCRATCH_NUM_IMAGES;
	pt->base.images = &pt->images[0];
	pt->base.width = create_info->extent.width;
	pt->base.height = create_info->extent.height;
	if (use_unorm) {
		pt->base.format = VK_FORMAT_R8G8B8A8_UNORM;
	}
	if (use_srgb) {
		pt->base.format = VK_FORMAT_R8G8B8A8_SRGB;
	}
	pt->base.final_layout = VK_IMAGE_LAYOUT_PRESENT_SRC_KHR;

	// The size is known now: the readback, and the encoder for it (restarted when the size changes).
	if (pt->readback.ready) {
		readback_free(pt);
	}
	enc_stop(pt);
#ifdef XRT_HAVE_FFNVCODEC
	nv_stop(pt);
#endif
	pt->enc.warned = false;
	if (readback_init(pt, create_info->extent.width, create_info->extent.height)) {
#ifdef XRT_HAVE_FFNVCODEC
		if (!nv_start(pt, create_info->extent.width, create_info->extent.height)) {
			enc_start(pt, create_info->extent.width, create_info->extent.height);
		}
#else
		enc_start(pt, create_info->extent.width, create_info->extent.height);
#endif
	}
}

static bool
target_has_images(struct comp_target *ct)
{
	struct phone_target *pt = (struct phone_target *)ct;

	return pt->base.images != NULL;
}

static VkResult
target_acquire(struct comp_target *ct, uint32_t *out_index)
{
	struct phone_target *pt = (struct phone_target *)ct;

	assert(pt->index == -1);

	uint32_t index = 0;
	comp_scratch_single_images_get(&pt->target, &index);

	pt->index = index;
	*out_index = index;

	return VK_SUCCESS;
}

static VkResult
target_present(struct comp_target *ct,
               struct vk_bundle_queue *present_queue,
               uint32_t index,
               uint64_t timeline_semaphore_value,
               int64_t desired_present_time_ns,
               int64_t present_slop_ns)
{
	struct phone_target *pt = (struct phone_target *)ct;

	assert(present_queue != NULL);
	assert(index == pt->index);

	if (pt->readback.ready) {
		readback_and_send(pt, present_queue, index, desired_present_time_ns);
	}

	comp_scratch_single_images_done(&pt->target);

	pt->index = -1;

	return VK_SUCCESS;
}

static VkResult
target_wait_for_present(struct comp_target *ct, time_duration_ns timeout_ns)
{
	return VK_ERROR_EXTENSION_NOT_PRESENT;
}

static void
target_flush(struct comp_target *ct)
{
	// No-op
}

static void
target_calc_frame_pacing(struct comp_target *ct,
                         int64_t *out_frame_id,
                         int64_t *out_wake_up_time_ns,
                         int64_t *out_desired_present_time_ns,
                         int64_t *out_present_slop_ns,
                         int64_t *out_predicted_display_time_ns)
{
	struct phone_target *pt = (struct phone_target *)ct;

	int64_t frame_id = -1;
	int64_t wake_up_time_ns = 0;
	int64_t desired_present_time_ns = 0;
	int64_t present_slop_ns = 0;
	int64_t predicted_display_time_ns = 0;
	int64_t predicted_display_period_ns = 0;
	int64_t min_display_period_ns = 0;
	int64_t now_ns = os_monotonic_get_ns();

	u_pc_predict(pt->upc,                      //
	             now_ns,                       //
	             &frame_id,                    //
	             &wake_up_time_ns,             //
	             &desired_present_time_ns,     //
	             &present_slop_ns,             //
	             &predicted_display_time_ns,   //
	             &predicted_display_period_ns, //
	             &min_display_period_ns);      //

	*out_frame_id = frame_id;
	*out_wake_up_time_ns = wake_up_time_ns;
	*out_desired_present_time_ns = desired_present_time_ns;
	*out_predicted_display_time_ns = predicted_display_time_ns;
	*out_present_slop_ns = present_slop_ns;
}

static void
target_mark_timing_point(struct comp_target *ct, enum comp_target_timing_point point, int64_t frame_id, int64_t when_ns)
{
	struct phone_target *pt = (struct phone_target *)ct;

	switch (point) {
	case COMP_TARGET_TIMING_POINT_WAKE_UP: u_pc_mark_point(pt->upc, U_TIMING_POINT_WAKE_UP, frame_id, when_ns); break;
	case COMP_TARGET_TIMING_POINT_BEGIN: u_pc_mark_point(pt->upc, U_TIMING_POINT_BEGIN, frame_id, when_ns); break;
	case COMP_TARGET_TIMING_POINT_SUBMIT_BEGIN:
		u_pc_mark_point(pt->upc, U_TIMING_POINT_SUBMIT_BEGIN, frame_id, when_ns);
		break;
	case COMP_TARGET_TIMING_POINT_SUBMIT_END:
		u_pc_mark_point(pt->upc, U_TIMING_POINT_SUBMIT_END, frame_id, when_ns);
		break;
	default: assert(false);
	}
}

static VkResult
target_update_timings(struct comp_target *ct)
{
	return VK_SUCCESS; // No-op
}

static void
target_info_gpu(struct comp_target *ct, int64_t frame_id, int64_t gpu_start_ns, int64_t gpu_end_ns, int64_t when_ns)
{
	struct phone_target *pt = (struct phone_target *)ct;

	u_pc_info_gpu(pt->upc, frame_id, gpu_start_ns, gpu_end_ns, when_ns);
}

static VkResult
target_queue_supports_present(struct comp_target *ct, struct vk_bundle_queue *queue, VkBool32 *out_supported)
{
	// Nothing is presented, so every queue will do: the graphics queue of an NVIDIA GPU included.
	(void)queue;
	*out_supported = VK_TRUE;
	return VK_SUCCESS;
}

static void
target_set_title(struct comp_target *ct, const char *title)
{
	// No-op
}

static bool
target_is_shared_presentable_image(struct comp_target *ct)
{
	return false;
}

static void
target_destroy(struct comp_target *ct)
{
	struct phone_target *pt = (struct phone_target *)ct;
	struct vk_bundle *vk = &pt->base.c->base.vk;

	enc_stop(pt);
#ifdef XRT_HAVE_FFNVCODEC
	nv_stop(pt);
#endif

	// Do this first.
	u_var_remove_root(pt);

	if (pt->has_init_vulkan) {
		readback_free(pt);
		comp_scratch_single_images_free(&pt->target, vk);
		pt->has_init_vulkan = false;
		pt->base.image_count = 0;
		pt->base.images = NULL;
		pt->base.width = 0;
		pt->base.height = 0;
		pt->base.format = VK_FORMAT_UNDEFINED;
		pt->base.final_layout = VK_IMAGE_LAYOUT_UNDEFINED;
	}

	comp_scratch_single_images_destroy(&pt->target);

	u_pc_destroy(&pt->upc);

	free(pt);
}

static struct comp_target *
target_create(struct comp_compositor *c)
{
	struct phone_target *pt = U_TYPED_CALLOC(struct phone_target);

	pt->base.name = "phone";
	pt->base.init_pre_vulkan = target_init_pre_vulkan;
	pt->base.init_post_vulkan = target_init_post_vulkan;
	pt->base.check_ready = target_check_ready;
	pt->base.create_images = target_create_images;
	pt->base.has_images = target_has_images;
	pt->base.acquire = target_acquire;
	pt->base.present = target_present;
	pt->base.wait_for_present = target_wait_for_present;
	pt->base.flush = target_flush;
	pt->base.calc_frame_pacing = target_calc_frame_pacing;
	pt->base.mark_timing_point = target_mark_timing_point;
	pt->base.update_timings = target_update_timings;
	pt->base.info_gpu = target_info_gpu;
	pt->base.set_title = target_set_title;
	pt->base.queue_supports_present = target_queue_supports_present;
	pt->base.is_shared_presentable_image = target_is_shared_presentable_image;
	pt->base.destroy = target_destroy;
	pt->base.c = c;

	pt->base.wait_for_present_supported = false;

	// Create the pacer.
	uint64_t now_ns = os_monotonic_get_ns();
	u_pc_fake_create(c->settings.nominal_frame_interval_ns, now_ns, &pt->upc);

	// Only inits locking, Vulkan resources inited later.
	comp_scratch_single_images_init(&pt->target);

	pt->index = -1;
	pt->enc.fd = -1;
	pt->enc.meta_fd = -1;

	u_var_add_root(pt, "Phone output", true);
	u_var_add_native_images_debug(pt, &pt->target.unid, "Image");

	return &pt->base;
}


/*
 *
 * Factory
 *
 */

static bool
factory_detect(const struct comp_target_factory *ctf, struct comp_compositor *c)
{
	return false; // Only when asked for: XRT_COMPOSITOR_FORCE_PHONE=1
}

static bool
factory_create_target(const struct comp_target_factory *ctf, struct comp_compositor *c, struct comp_target **out_ct)
{
	struct comp_target *ct = target_create(c);
	if (ct == NULL) {
		return false;
	}

	COMP_INFO(c, "Phone target: the picture goes to the phone's app through %s", debug_get_option_phone_encoder());

	*out_ct = ct;

	return true;
}

const struct comp_target_factory comp_target_factory_phone = {
    .name = "Phone (Carbonian)",
    .identifier = "phone",
    .requires_vulkan_for_create = false,
    .is_deferred = false,
    .required_instance_version = 0,
    .required_instance_extensions = NULL,
    .required_instance_extension_count = 0,
    .optional_device_extensions = NULL,
    .optional_device_extension_count = 0,
    .detect = factory_detect,
    .create_target = factory_create_target,
};
