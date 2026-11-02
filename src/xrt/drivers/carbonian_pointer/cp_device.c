// Copyright 2026, Carbonian.
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  The desktop's mouse as an eye gaze for OpenXR apps (XR_EXT_eye_gaze_interaction).
 *
 * Seated in VR the head is the worst pointer (holding it still on a point tires); the mouse is a good one. This
 * device gives apps a gaze pose: from where the head is now, along a direction the mouse turns (yaw all round,
 * pitch within PITCH_MAX), aimed ahead of the head at first and on a recenter. Apps that point with the gaze get the
 * mouse; the compositor owns the mouse (Wayland) and sends its motion here while a VR app has the focus.
 *
 * The socket: $XDG_RUNTIME_DIR/carbonian-gaze.sock, datagrams of three native int32: kind (1 motion, 2 recenter),
 * then dx and dy in 1/16 pixel.
 *
 * Mode "head" (CARBONIAN_GAZE=head) gives the head's own forward instead, for tests.
 * @ingroup drv_carbonian_pointer
 */

#include "cp_interface.h"

#include "math/m_api.h"
#include "os/os_threading.h"
#include "os/os_time.h"
#include "util/u_debug.h"
#include "util/u_device.h"
#include "util/u_logging.h"
#include "util/u_misc.h"

#include <errno.h>
#include <math.h>
#include <poll.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>

DEBUG_GET_ONCE_OPTION(carbonian_gaze, "CARBONIAN_GAZE", "mouse")

//! Radians per pixel of the mouse's motion, and the most it points up or down (the VR home's own cone).
#define RAD_PER_PX 0.0015f
#define PITCH_MAX 1.2f

enum cp_kind
{
	CP_MOTION = 1,
	CP_RECENTER = 2,
};

struct cp_device
{
	struct xrt_device base;
	struct xrt_device *head;
	bool from_head; //!< mode "head": the head's forward, no mouse

	struct os_thread_helper oth;
	int fd;
	char path[108];

	struct os_mutex lock;
	float yaw, pitch; //!< the direction, in the tracking origin's space
	bool aimed;       //!< false: aimed ahead of the head at the next pose asked for
};

static inline struct cp_device *
cp_device(struct xrt_device *xdev)
{
	return (struct cp_device *)xdev;
}

static void *
cp_thread(void *ptr)
{
	struct cp_device *cp = ptr;
	os_thread_name_self("Gaze mouse");

	os_thread_helper_lock(&cp->oth);
	while (os_thread_helper_is_running_locked(&cp->oth)) {
		os_thread_helper_unlock(&cp->oth);
		struct pollfd p = {.fd = cp->fd, .events = POLLIN};
		if (poll(&p, 1, 200) > 0) {
			int32_t w[3];
			while (recv(cp->fd, w, sizeof(w), MSG_DONTWAIT) == (ssize_t)sizeof(w)) {
				os_mutex_lock(&cp->lock);
				if (w[0] == CP_MOTION) {
					cp->yaw -= (float)w[1] / 16.0f * RAD_PER_PX;
					float pitch = cp->pitch - (float)w[2] / 16.0f * RAD_PER_PX;
					cp->pitch = pitch > PITCH_MAX ? PITCH_MAX : pitch < -PITCH_MAX ? -PITCH_MAX : pitch;
				} else if (w[0] == CP_RECENTER) {
					cp->aimed = false;
				}
				os_mutex_unlock(&cp->lock);
			}
		}
		os_thread_helper_lock(&cp->oth);
	}
	os_thread_helper_unlock(&cp->oth);
	return NULL;
}

static xrt_result_t
cp_get_tracked_pose(struct xrt_device *xdev,
                    enum xrt_input_name name,
                    int64_t at_timestamp_ns,
                    struct xrt_space_relation *out_relation)
{
	struct cp_device *cp = cp_device(xdev);
	if (name != XRT_INPUT_GENERIC_EYE_GAZE_POSE) {
		return XRT_ERROR_INPUT_UNSUPPORTED;
	}

	struct xrt_space_relation head = XRT_SPACE_RELATION_ZERO;
	xrt_result_t xret = xrt_device_get_tracked_pose(cp->head, XRT_INPUT_GENERIC_HEAD_POSE, at_timestamp_ns, &head);
	if (xret != XRT_SUCCESS) {
		return xret;
	}
	*out_relation = head;
	out_relation->linear_velocity = (struct xrt_vec3){0};
	out_relation->angular_velocity = (struct xrt_vec3){0};
	if (cp->from_head || (head.relation_flags & XRT_SPACE_RELATION_ORIENTATION_VALID_BIT) == 0) {
		return XRT_SUCCESS; // the head's own forward
	}

	// the head's forward, level: where the gaze is aimed at first
	struct xrt_vec3 fwd = {0, 0, -1};
	math_quat_rotate_vec3(&head.pose.orientation, &fwd, &fwd);

	os_mutex_lock(&cp->lock);
	if (!cp->aimed) {
		cp->yaw = atan2f(-fwd.x, -fwd.z);
		cp->pitch = 0;
		cp->aimed = true;
	}
	float yaw = cp->yaw, pitch = cp->pitch;
	os_mutex_unlock(&cp->lock);

	struct xrt_quat qy, qp;
	math_quat_from_angle_vector(yaw, &(struct xrt_vec3){0, 1, 0}, &qy);
	math_quat_from_angle_vector(pitch, &(struct xrt_vec3){1, 0, 0}, &qp);
	math_quat_rotate(&qy, &qp, &out_relation->pose.orientation);
	out_relation->relation_flags |=
	    XRT_SPACE_RELATION_ORIENTATION_VALID_BIT | XRT_SPACE_RELATION_ORIENTATION_TRACKED_BIT;
	return XRT_SUCCESS;
}

static xrt_result_t
cp_update_inputs(struct xrt_device *xdev)
{
	xdev->inputs[0].timestamp = os_monotonic_get_ns();
	return XRT_SUCCESS;
}

//! An app that turns eye tracking on (XR_EXT_eye_gaze_interaction): nothing to start, the mouse is always there.
static xrt_result_t
cp_feature(struct xrt_device *xdev, enum xrt_device_feature_type type)
{
	return XRT_SUCCESS;
}

static void
cp_destroy(struct xrt_device *xdev)
{
	struct cp_device *cp = cp_device(xdev);
	os_thread_helper_destroy(&cp->oth);
	if (cp->fd >= 0) {
		close(cp->fd);
		unlink(cp->path);
	}
	os_mutex_destroy(&cp->lock);
	u_device_free(&cp->base);
}

struct xrt_device *
carbonian_pointer_create(struct xrt_device *head)
{
	const char *mode = debug_get_option_carbonian_gaze();
	if (head == NULL || strcmp(mode, "off") == 0) {
		return NULL;
	}
	bool from_head = strcmp(mode, "head") == 0;

	struct cp_device *cp = U_DEVICE_ALLOCATE(struct cp_device, U_DEVICE_ALLOC_NO_FLAGS, 1, 0);
	u_device_populate_function_pointers(&cp->base, cp_get_tracked_pose, cp_destroy);
	cp->base.update_inputs = cp_update_inputs;
	cp->base.begin_feature = cp_feature;
	cp->base.end_feature = cp_feature;
	cp->base.name = XRT_DEVICE_EYE_GAZE_INTERACTION;
	cp->base.device_type = XRT_DEVICE_TYPE_EYE_TRACKER;
	cp->base.tracking_origin = head->tracking_origin;
	cp->base.supported.orientation_tracking = true;
	cp->base.supported.position_tracking = true;
	cp->base.supported.eye_gaze = true;
	cp->base.inputs[0].name = XRT_INPUT_GENERIC_EYE_GAZE_POSE;
	cp->base.inputs[0].active = true;
	snprintf(cp->base.str, sizeof(cp->base.str), "Carbonian gaze (%s)", from_head ? "head" : "mouse");
	snprintf(cp->base.serial, sizeof(cp->base.serial), "carbonian-gaze");
	cp->head = head;
	cp->from_head = from_head;
	cp->fd = -1;
	os_mutex_init(&cp->lock);
	os_thread_helper_init(&cp->oth);

	if (!from_head) {
		const char *dir = getenv("XDG_RUNTIME_DIR");
		snprintf(cp->path, sizeof(cp->path), "%s/carbonian-gaze.sock", dir != NULL ? dir : "/tmp");
		unlink(cp->path);
		cp->fd = socket(AF_UNIX, SOCK_DGRAM | SOCK_CLOEXEC, 0);
		struct sockaddr_un addr = {.sun_family = AF_UNIX};
		snprintf(addr.sun_path, sizeof(addr.sun_path), "%s", cp->path);
		if (cp->fd < 0 || bind(cp->fd, (struct sockaddr *)&addr, sizeof(addr)) < 0) {
			U_LOG_W("Carbonian gaze: no socket at %s (%s): the gaze stays ahead of the head", cp->path,
			        strerror(errno));
			if (cp->fd >= 0) {
				close(cp->fd);
			}
			cp->fd = -1;
		} else {
			os_thread_helper_start(&cp->oth, cp_thread, cp);
		}
	}
	U_LOG_I("Carbonian gaze: %s", cp->base.str);
	return &cp->base;
}
