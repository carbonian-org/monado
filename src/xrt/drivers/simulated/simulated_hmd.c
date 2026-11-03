// Copyright 2020-2023, Collabora, Ltd.
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Simulated HMD device.
 * @author Jakob Bornecrantz <jakob@collabora.com>
 * @ingroup drv_simulated
 */

#include "xrt/xrt_device.h"

#include "os/os_time.h"

#include "math/m_api.h"
#include "math/m_mathinclude.h"

#include "util/u_debug.h"
#include "util/u_device.h"
#include "util/u_distortion_mesh.h"
#include "util/u_logging.h"
#include "util/u_misc.h"
#include "util/u_pretty_print.h"
#include "util/u_time.h"
#include "util/u_var.h"

#include "os/os_threading.h"

#include "simulated_interface.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include <poll.h>
#include <unistd.h>
#include <arpa/inet.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <sys/socket.h>
#include <sys/time.h>


/*
 *
 * Structs and defines.
 *
 */

/*!
 * A example HMD device.
 *
 * @implements xrt_device
 */
struct simulated_hmd
{
	struct xrt_device base;

	struct xrt_pose pose;
	struct xrt_pose center;

	uint64_t created_ns;
	float diameter_m;

	enum u_logging_level log_level;
	enum simulated_movement movement;

	//! Carbonian: the head's orientation from a phone (devtools/vr/phone), when SIMULATED_PHONE is set.
	struct
	{
		bool enabled;
		struct os_thread_helper oth;
		struct os_mutex lock;
		struct xrt_quat latest;   //!< The phone's game rotation vector as Android gives it (device to world, ENU).
		uint64_t latest_ns;       //!< When the last packet arrived (monotonic), 0 before the first.
		struct xrt_quat recenter; //!< Yaw taken off so the phone's heading at the first packet is straight ahead.
		bool have_recenter;
		bool recenter_dirty; //!< The recentring is to be sent to the phone (it reprojects with it).
		uint64_t packets;
		char host[64]; //!< SIMULATED_PHONE_HOST; empty: the USB interface's neighbour
		int port;
	} phone;
};


/*
 *
 * Functions
 *
 */

static inline struct simulated_hmd *
simulated_hmd(struct xrt_device *xdev)
{
	return (struct simulated_hmd *)xdev;
}

DEBUG_GET_ONCE_LOG_OPTION(simulated_log, "SIMULATED_LOG", U_LOGGING_WARN)
DEBUG_GET_ONCE_NUM_OPTION(view_count, "SIMULATED_VIEW_COUNT", 2)

#define HMD_TRACE(hmd, ...) U_LOG_XDEV_IFL_T(&hmd->base, hmd->log_level, __VA_ARGS__)
#define HMD_DEBUG(hmd, ...) U_LOG_XDEV_IFL_D(&hmd->base, hmd->log_level, __VA_ARGS__)
#define HMD_INFO(hmd, ...) U_LOG_XDEV_IFL_I(&hmd->base, hmd->log_level, __VA_ARGS__)
#define HMD_ERROR(hmd, ...) U_LOG_XDEV_IFL_E(&hmd->base, hmd->log_level, __VA_ARGS__)

/*
 * Carbonian: head tracking from a phone.
 *
 * The app (devtools/vr/phone/hmd) sends 32-byte big-endian packets over TCP (the app listens, this driver connects), on the USB
 * tethering link or an adb forward tunnel: 'QHMD', sensor timestamp (ns), x y z w (float), sequence. The quaternion is Android's, untouched:
 * the device frame (x right, y top edge, z out of the screen) to the world (x east, y north, z up).
 * The phone is worn in landscape, screen towards the eyes, top edge to the left: device x is the head's up, device y
 * its left, device z its back. The world is turned to OpenXR's (x east, y up, z south).
 */
#define PHONE_PACKET 32
#define PHONE_MAGIC 0x51484d44u

static uint32_t
phone_u32(const uint8_t *b)
{
	return ((uint32_t)b[0] << 24) | ((uint32_t)b[1] << 16) | ((uint32_t)b[2] << 8) | b[3];
}

static float
phone_f32(const uint8_t *b)
{
	uint32_t u = phone_u32(b);
	float f;
	memcpy(&f, &u, sizeof f);
	return f;
}

static void
phone_handle_packet(struct simulated_hmd *hmd, const uint8_t *b)
{
	struct xrt_quat q = {phone_f32(b + 12), phone_f32(b + 16), phone_f32(b + 20), phone_f32(b + 24)};
	math_quat_normalize(&q);

	os_mutex_lock(&hmd->phone.lock);
	hmd->phone.latest = q;
	hmd->phone.latest_ns = os_monotonic_get_ns();
	hmd->phone.packets++;
	os_mutex_unlock(&hmd->phone.lock);
}

//! The phone's address on USB tethering: the neighbour of the USB network interface (rndis_host, cdc_ncm, cdc_ether).
static bool
phone_find(char *out, size_t len)
{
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

static void *
phone_thread(void *ptr)
{
	struct simulated_hmd *hmd = (struct simulated_hmd *)ptr;
	int one = 1;

	// The app listens, the Dell connects: nobody types an address (the tethering's network is random, the phone is
	// always the USB interface's neighbour). SIMULATED_PHONE_HOST names it for an adb reverse tunnel or another link.
	while (os_thread_helper_is_running(&hmd->phone.oth)) {
		char host[64];
		if (hmd->phone.host[0] != '\0') {
			snprintf(host, sizeof host, "%s", hmd->phone.host);
		} else if (!phone_find(host, sizeof host)) {
			os_nanosleep(500 * U_TIME_1MS_IN_NS);
			continue;
		}
		int c = socket(AF_INET, SOCK_STREAM, 0);
		struct sockaddr_in sa = {.sin_family = AF_INET, .sin_port = htons(hmd->phone.port)};
		struct timeval tv = {.tv_sec = 1};
		setsockopt(c, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof tv);
		if (c < 0 || inet_pton(AF_INET, host, &sa.sin_addr) != 1 || connect(c, (struct sockaddr *)&sa, sizeof sa) != 0) {
			if (c >= 0) {
				close(c);
			}
			os_nanosleep(500 * U_TIME_1MS_IN_NS);
			continue;
		}
		setsockopt(c, IPPROTO_TCP, TCP_NODELAY, &one, sizeof one);
		HMD_INFO(hmd, "phone: connected to %s:%d", host, hmd->phone.port);
		os_mutex_lock(&hmd->phone.lock);
		hmd->phone.have_recenter = false; // a new connection straightens the heading again
		os_mutex_unlock(&hmd->phone.lock);

		uint8_t buf[PHONE_PACKET * 8];
		size_t have = 0;
		while (os_thread_helper_is_running(&hmd->phone.oth)) {
			// The yaw taken off at the first packet goes to the phone: 'RCTR', x y z w (big endian floats). With it the app
			// finds the head's pose in this runtime's frame from its own sensors, for the timewarp.
			os_mutex_lock(&hmd->phone.lock);
			bool send_r = hmd->phone.recenter_dirty;
			struct xrt_quat rq = hmd->phone.recenter;
			hmd->phone.recenter_dirty = false;
			os_mutex_unlock(&hmd->phone.lock);
			if (send_r) {
				uint8_t out[20] = {'R', 'C', 'T', 'R'};
				const float v[4] = {rq.x, rq.y, rq.z, rq.w};
				for (int k = 0; k < 4; k++) {
					uint32_t u;
					memcpy(&u, &v[k], 4);
					out[4 + k * 4] = (uint8_t)(u >> 24);
					out[5 + k * 4] = (uint8_t)(u >> 16);
					out[6 + k * 4] = (uint8_t)(u >> 8);
					out[7 + k * 4] = (uint8_t)u;
				}
				if (send(c, out, sizeof out, MSG_NOSIGNAL) < 0) {
					break;
				}
			}
			struct pollfd cp = {.fd = c, .events = POLLIN};
			if (poll(&cp, 1, 200) <= 0) {
				continue;
			}
			ssize_t n = recv(c, buf + have, sizeof buf - have, 0);
			if (n <= 0) {
				break;
			}
			have += (size_t)n;
			size_t off = 0;
			while (have - off >= PHONE_PACKET) {
				if (phone_u32(buf + off) != PHONE_MAGIC) {
					off = have; // lost framing: drop what we have, the next read starts a packet
					break;
				}
				phone_handle_packet(hmd, buf + off);
				off += PHONE_PACKET;
			}
			memmove(buf, buf + off, have - off);
			have -= off;
		}
		close(c);
		HMD_INFO(hmd, "phone: left");
	}
	return NULL;
}

//! The head's orientation from the phone's quaternion; false while no packet is fresh.
static bool
phone_orientation(struct simulated_hmd *hmd, struct xrt_quat *out)
{
	os_mutex_lock(&hmd->phone.lock);
	struct xrt_quat qa = hmd->phone.latest;
	uint64_t at = hmd->phone.latest_ns;
	os_mutex_unlock(&hmd->phone.lock);
	if (at == 0 || os_monotonic_get_ns() - at > 500 * U_TIME_1MS_IN_NS) {
		return false;
	}

	const float h = 0.70710678f;
	const struct xrt_quat world = {-h, 0, 0, h};    // ENU -> OpenXR: -90 degrees about x
	const struct xrt_quat device_inv = {0, 0, -h, h}; // head -> device: the landscape phone, -90 degrees about z
	struct xrt_quat tmp, q;
	math_quat_rotate(&world, &qa, &tmp);
	math_quat_rotate(&tmp, &device_inv, &q);

	// The yaw at the first packet of a connection is straight ahead.
	os_mutex_lock(&hmd->phone.lock);
	if (!hmd->phone.have_recenter) {
		struct xrt_vec3 fwd = {0, 0, -1}, v;
		math_quat_rotate_vec3(&q, &fwd, &v);
		float yaw = atan2f(-v.x, -v.z);
		const struct xrt_vec3 up = {0, 1, 0};
		struct xrt_quat y;
		math_quat_from_angle_vector(-yaw, &up, &y);
		hmd->phone.recenter = y;
		hmd->phone.have_recenter = true;
		hmd->phone.recenter_dirty = true;
	}
	struct xrt_quat r = hmd->phone.recenter;
	os_mutex_unlock(&hmd->phone.lock);
	math_quat_rotate(&r, &q, out);
	math_quat_normalize(out);
	return true;
}

static void
simulated_hmd_destroy(struct xrt_device *xdev)
{
	struct simulated_hmd *dh = simulated_hmd(xdev);

	if (dh->phone.enabled) {
		os_thread_helper_destroy(&dh->phone.oth);
		os_mutex_destroy(&dh->phone.lock);
	}

	// Remove the variable tracking.
	u_var_remove_root(dh);

	u_device_free(&dh->base);
}

static xrt_result_t
simulated_hmd_get_tracked_pose(struct xrt_device *xdev,
                               enum xrt_input_name name,
                               int64_t at_timestamp_ns,
                               struct xrt_space_relation *out_relation)
{
	struct simulated_hmd *hmd = simulated_hmd(xdev);

	if (name != XRT_INPUT_GENERIC_HEAD_POSE) {
		U_LOG_XDEV_UNSUPPORTED_INPUT(&hmd->base, hmd->log_level, name);
		return XRT_ERROR_INPUT_UNSUPPORTED;
	}

	if (hmd->phone.enabled) {
		// Carbonian: the phone is the head. No fresh packet: the head stays where it was.
		struct xrt_quat q;
		if (phone_orientation(hmd, &q)) {
			hmd->pose.orientation = q;
		}
		struct xrt_pose tmp = {.orientation = hmd->pose.orientation, .position = {0, 0, 0}};
		tmp.position = (struct xrt_vec3){0, 0, 0};
		out_relation->pose.orientation = tmp.orientation;
		out_relation->pose.position = hmd->center.position;
		out_relation->relation_flags = (enum xrt_space_relation_flags)(XRT_SPACE_RELATION_ORIENTATION_VALID_BIT |
		                                                               XRT_SPACE_RELATION_POSITION_VALID_BIT |
		                                                               XRT_SPACE_RELATION_ORIENTATION_TRACKED_BIT);
		return XRT_SUCCESS;
	}

	const double time_s = time_ns_to_s(at_timestamp_ns - hmd->created_ns);
	const double d = hmd->diameter_m;
	const double d2 = d * 2;
	const double t = 2.0;
	const double t2 = t * 2;
	const double t3 = t * 3;
	const double t4 = t * 4;
	const struct xrt_vec3 up = {0, 1, 0};

	switch (hmd->movement) {
	default:
	case SIMULATED_MOVEMENT_WOBBLE: {
		struct xrt_pose tmp = XRT_POSE_IDENTITY;

		// Wobble time.
		tmp.position.x = sin((time_s / t2) * M_PI) * d2 - d;
		tmp.position.y = sin((time_s / t) * M_PI) * d;
		tmp.orientation.x = sin((time_s / t3) * M_PI) / 64.0f;
		tmp.orientation.y = sin((time_s / t4) * M_PI) / 16.0f;
		tmp.orientation.z = sin((time_s / t4) * M_PI) / 64.0f;
		math_quat_normalize(&tmp.orientation);

		// Transform with center to set it.
		math_pose_transform(&hmd->center, &tmp, &hmd->pose);
	} break;
	case SIMULATED_MOVEMENT_ROTATE: {
		struct xrt_pose tmp = XRT_POSE_IDENTITY;

		// Rotate around the up vector.
		math_quat_from_angle_vector(time_s / 4, &up, &hmd->pose.orientation);

		// Transform with center to set it.
		math_pose_transform(&hmd->center, &tmp, &hmd->pose);
	} break;
	case SIMULATED_MOVEMENT_STATIONARY:
		// Reset pose.
		hmd->pose = hmd->center;
		break;
	}

	out_relation->pose = hmd->pose;
	out_relation->relation_flags = (enum xrt_space_relation_flags)(XRT_SPACE_RELATION_ORIENTATION_VALID_BIT |
	                                                               XRT_SPACE_RELATION_POSITION_VALID_BIT |
	                                                               XRT_SPACE_RELATION_ORIENTATION_TRACKED_BIT);

	return XRT_SUCCESS;
}

static xrt_result_t
simulated_ref_space_usage(struct xrt_device *xdev,
                          enum xrt_reference_space_type type,
                          enum xrt_input_name name,
                          bool used)
{
	struct simulated_hmd *hmd = simulated_hmd(xdev);

	struct u_pp_sink_stack_only sink;
	u_pp_delegate_t dg = u_pp_sink_stack_only_init(&sink);

	u_pp(dg, "Ref space ");
	u_pp_xrt_reference_space_type(dg, type);
	u_pp(dg, " is %sused", used ? "" : "not ");

	if (name != 0) {
		u_pp(dg, ", driven by ");
		u_pp_xrt_input_name(dg, name);
		u_pp(dg, ".");
	} else {
		u_pp(dg, ", not controlled by us.");
	}

	HMD_INFO(hmd, "%s", sink.buffer);

	return XRT_SUCCESS;
}

/*
 *
 * 'Exported' functions.
 *
 */

enum u_logging_level
simulated_log_level(void)
{
	return debug_get_log_option_simulated_log();
}

struct xrt_device *
simulated_hmd_create(enum simulated_movement movement, const struct xrt_pose *center)
{
	enum u_device_alloc_flags flags =
	    (enum u_device_alloc_flags)(U_DEVICE_ALLOC_HMD | U_DEVICE_ALLOC_TRACKING_NONE);
	struct simulated_hmd *hmd = U_DEVICE_ALLOCATE(struct simulated_hmd, flags, 1, 0);
	hmd->base.update_inputs = u_device_noop_update_inputs;
	hmd->base.get_tracked_pose = simulated_hmd_get_tracked_pose;
	hmd->base.get_view_poses = u_device_get_view_poses;
	hmd->base.get_visibility_mask = u_device_get_visibility_mask;
	hmd->base.ref_space_usage = simulated_ref_space_usage;
	hmd->base.destroy = simulated_hmd_destroy;
	hmd->base.name = XRT_DEVICE_GENERIC_HMD;
	hmd->base.device_type = XRT_DEVICE_TYPE_HMD;
	hmd->base.supported.ref_space_usage = true;
	hmd->pose.orientation.w = 1.0f; // All other values set to zero.
	hmd->center = *center;
	hmd->created_ns = os_monotonic_get_ns();
	hmd->diameter_m = 0.05f;
	hmd->log_level = simulated_log_level();
	hmd->movement = movement;

	// Carbonian: SIMULATED_PHONE=1 turns on the phone's head tracking (SIMULATED_PHONE_HOST names the phone, default
	// the USB tethering's; SIMULATED_PHONE_PORT, default 7701).
	const char *phone_on = getenv("SIMULATED_PHONE");
	const char *phone_host = getenv("SIMULATED_PHONE_HOST");
	if ((phone_on != NULL && phone_on[0] == '1') || (phone_host != NULL && phone_host[0] != '\0')) {
		const char *pp = getenv("SIMULATED_PHONE_PORT");
		hmd->phone.port = pp != NULL ? atoi(pp) : 7701;
		snprintf(hmd->phone.host, sizeof hmd->phone.host, "%s", phone_host != NULL ? phone_host : "");
		hmd->phone.latest.w = 1.0f;
		hmd->phone.recenter.w = 1.0f;
		os_mutex_init(&hmd->phone.lock);
		os_thread_helper_init(&hmd->phone.oth);
		hmd->phone.enabled = os_thread_helper_start(&hmd->phone.oth, phone_thread, hmd) == 0;
	}

	hmd->base.hmd->view_count = debug_get_num_option_view_count();
	// Print name.
	snprintf(hmd->base.str, XRT_DEVICE_NAME_LEN, "Simulated HMD");
	snprintf(hmd->base.serial, XRT_DEVICE_NAME_LEN, "Simulated HMD");

	// Setup input.
	hmd->base.inputs[0].name = XRT_INPUT_GENERIC_HEAD_POSE;

	// Setup info.
	bool ret = true;
	struct u_device_simple_info info;
	info.display.w_pixels = 1280;
	info.display.h_pixels = 720;
	info.display.w_meters = 0.13f;
	info.display.h_meters = 0.07f;
	info.lens_horizontal_separation_meters = 0.13f / 2.0f;
	info.lens_vertical_position_meters = 0.07f / 2.0f;
	if (hmd->phone.enabled) {
		// Carbonian: a 6.7 inch 20:9 phone in a holder: each eye gets half of 2400x1080
		info.display.w_pixels = 2400;
		info.display.h_pixels = 1080;
		info.display.w_meters = 0.155f;
		info.display.h_meters = 0.070f;
		info.lens_horizontal_separation_meters = 0.062f;
		info.lens_vertical_position_meters = 0.035f;
		if (getenv("SIMULATED_PHONE_FLAT") != NULL) {
			// A flat view, no lenses: two eyes the size of the whole screen side by side, each lens at the middle of its half (so
			// each eye's field of view is symmetric); the compositor target encodes the left one (XRT_PHONE_VIEW=flat).
			info.display.w_pixels = 4800;
			info.display.w_meters = 0.310f;
			info.lens_horizontal_separation_meters = 0.155f;
		}
	}

	if (hmd->base.hmd->view_count == 1) {
		info.fov[0] = 120.0f * (M_PI / 180.0f);
		ret = u_device_setup_one_eye(&hmd->base, &info);
	} else if (hmd->base.hmd->view_count == 2) {
		float fov_deg = hmd->phone.enabled ? 90.0f : 85.0f;
		if (hmd->phone.enabled && getenv("SIMULATED_PHONE_FLAT") != NULL && getenv("SIMULATED_PHONE_FOV") != NULL) {
			fov_deg = (float)atof(getenv("SIMULATED_PHONE_FOV")); // the flat view's horizontal field of view, per eye
		}
		info.fov[0] = fov_deg * (M_PI / 180.0f);
		info.fov[1] = fov_deg * (M_PI / 180.0f);
		ret = u_device_setup_split_side_by_side(&hmd->base, &info);
	} else {
		U_LOG_E("Invalid view count");
		ret = false;
	}
	if (!ret) {
		HMD_ERROR(hmd, "Failed to setup basic device info");
		simulated_hmd_destroy(&hmd->base);
		return NULL;
	}

	// Setup variable tracker.
	u_var_add_root(hmd, "Simulated HMD", true);
	u_var_add_pose(hmd, &hmd->pose, "pose");
	u_var_add_pose(hmd, &hmd->center, "center");
	u_var_add_f32(hmd, &hmd->diameter_m, "diameter_m");
	u_var_add_log_level(hmd, &hmd->log_level, "log_level");

	// Distortion information, fills in xdev->compute_distortion().
	u_distortion_mesh_set_none(&hmd->base);

	return &hmd->base;
}
