// Copyright 2026, Carbonian.
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  The desktop's mouse as an eye gaze (XR_EXT_eye_gaze_interaction): a direction around the head that the
 *         compositor's mouse turns. See cp_device.c.
 * @ingroup drv_carbonian_pointer
 */

#pragma once

#include "xrt/xrt_device.h"

#ifdef __cplusplus
extern "C" {
#endif

/*!
 * The gaze device for @p head: from the mouse (mode "mouse"), or the head's own forward (mode "head", for tests).
 * CARBONIAN_GAZE picks the mode (mouse, head or off: NULL, no device). The mouse's motion comes from the compositor
 * as datagrams on $XDG_RUNTIME_DIR/carbonian-gaze.sock.
 */
struct xrt_device *
carbonian_pointer_create(struct xrt_device *head);

#ifdef __cplusplus
}
#endif
