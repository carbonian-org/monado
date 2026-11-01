// Copyright 2025, Beyley Cardellio
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Radio state machine functions for the Oculus Rift.
 * @author Beyley Cardellio <ep1cm1n10n123@gmail.com>
 * @ingroup drv_rift
 */

#include "rift_internal.h"

// Handles reading from the radio HID device and processing any incoming messages
int
rift_radio_handle_read(struct rift_hmd *hmd);

// Handles updating the haptic state of the controllers
int
rift_radio_handle_haptics(struct rift_hmd *hmd);

// Checks for completed async commands and processes them
int
rift_radio_handle_command(struct rift_hmd *hmd);

// Creates the left and right Touch controllers before any radio message from them, so they are among the
// system's devices from the start: a controller asleep when the service starts (or slow on the radio) is not
// left out. Call before the radio thread starts.
void
rift_radio_create_touch_controllers(struct rift_hmd *hmd);
