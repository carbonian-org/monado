// Copyright 2025, Beyley Cardellio
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Radio state machine functions for the Oculus Rift.
 * @author Beyley Cardellio <ep1cm1n10n123@gmail.com>
 * @ingroup drv_rift
 */

#include "xrt/xrt_byte_order.h"
#include "math/m_relation_history.h"
#include "math/m_space.h"

#include "util/u_device.h"
#include "os/os_time.h"
#include "math/m_vec3.h"
#include "util/u_debug.h"
#include "util/u_var.h"
#include "util/u_file.h"

#include "rift_internal.h"
#include "rift_radio.h"
#include "rift_usb.h"

#include <errno.h>
#include <math.h>


static void
rift_update_input(struct xrt_device *device, size_t index, union xrt_input_value value, int64_t now)
{
	device->inputs[index].value = value;
	device->inputs[index].timestamp = now;
}

/*
 * Rift Touch Controller device functions
 */

DEBUG_GET_ONCE_FLOAT_OPTION(rift_touch_max_reach, "RIFT_TOUCH_MAX_REACH", 1.0f)
DEBUG_GET_ONCE_FLOAT_OPTION(rift_touch_max_speed, "RIFT_TOUCH_MAX_SPEED", 6.0f)
DEBUG_GET_ONCE_FLOAT_OPTION(rift_touch_imu_tilt, "RIFT_TOUCH_IMU_TILT", 45.0f)

//! Poses rejected in a row for this long mean the controller really is elsewhere (back from out of view).
#define RIFT_TOUCH_REACQUIRE_NS (300 * U_TIME_1MS_IN_NS)

//! A controller whose last IMU sample is older than this is asleep, out of radio range or out of battery.
#define RIFT_TOUCH_STALE_NS (250 * U_TIME_1MS_IN_NS)

/*!
 * Whether a tracked pose of the controller can be trusted:
 * - its IMU is alive (a controller that went to sleep keeps its last fused state, which the tracker extrapolates);
 * - it is within reach of the head (RIFT_TOUCH_MAX_REACH, 1 m: an arm and a margin; the user sits or stands at the
 *   desk, a hand cannot be 2 m from the head): a pose beyond is a wrong LED correspondence (jumps of metres).
 */
static bool
touch_pose_plausible(struct rift_touch_controller *controller, int64_t at_ns, const struct xrt_space_relation *tracked)
{
	int64_t last = __atomic_load_n(&controller->last_imu_receive_ns, __ATOMIC_RELAXED);
	if (last == 0 || (int64_t)os_monotonic_get_ns() - last > RIFT_TOUCH_STALE_NS) {
		return false;
	}

	if ((tracked->relation_flags & XRT_SPACE_RELATION_POSITION_VALID_BIT) == 0) {
		return true;
	}

	struct xrt_space_relation head = XRT_SPACE_RELATION_ZERO;
	if (xrt_device_get_tracked_pose(&controller->hmd->base, XRT_INPUT_GENERIC_HEAD_POSE, at_ns, &head) !=
	        XRT_SUCCESS ||
	    (head.relation_flags & XRT_SPACE_RELATION_POSITION_VALID_BIT) == 0) {
		return true; // nothing to compare with
	}

	struct xrt_vec3 d = m_vec3_sub(tracked->pose.position, head.pose.position);
	return m_vec3_len(d) <= debug_get_float_option_rift_touch_max_reach();
}

//! The angle between two orientations, radians.
static float
touch_quat_angle(const struct xrt_quat *a, const struct xrt_quat *b)
{
	struct xrt_quat inv;
	struct xrt_quat d;
	math_quat_invert(a, &inv);
	math_quat_rotate(&inv, b, &d);
	float w = fabsf(d.w) > 1.0f ? 1.0f : fabsf(d.w);
	return 2.0f * acosf(w);
}

//! Turns a vector from the Touch IMU's frame into the LED model's: v' = Rx(-tilt) v.
static void
touch_imu_to_model(struct xrt_vec3 *v)
{
	static float c = 0.0f, s = 0.0f;
	static bool init = false;
	if (!init) {
		float tilt = DEG_TO_RAD(debug_get_float_option_rift_touch_imu_tilt());
		c = cosf(tilt);
		s = sinf(tilt);
		init = true;
	}
	float y = v->y, z = v->z;
	v->y = c * y + s * z;
	v->z = -s * y + c * z;
}

/*!
 * Moves the IMU-to-tracker world offset toward what a fresh, plausible optical orientation says: offset =
 * tracked * imu^-1 (left-multiplied: a world frame change, the same for any hand orientation), slerped 5% a call
 * (a few hundred milliseconds to settle; an outlier barely moves it). The first one sets it outright.
 */
static void
touch_update_world_offset(struct rift_touch_controller *controller,
                          const struct xrt_quat *imu_q,
                          const struct xrt_quat *tracked_q,
                          bool orientation_tracked)
{
	if (!orientation_tracked) {
		return;
	}
	struct xrt_quat inv_imu;
	struct xrt_quat target;
	math_quat_invert(imu_q, &inv_imu);
	math_quat_rotate(tracked_q, &inv_imu, &target);
	math_quat_normalize(&target);

	/*
	 * Settled before use, then slow (carbonian): right after a controller is found the optical orientation flips
	 * between solutions, and following it at 5% a query (~200 queries a second) spun the hand at up to 900
	 * deg/s with the hand still. The offset is set outright only once the optical estimate has held within 15
	 * degrees for kSettleCount updates (also later, if it then disagrees with the offset by over 45 degrees: a
	 * wrong start), and otherwise moves at most kMaxRateRadS.
	 */
	const int kSettleCount = 25;
	const float kSettleRad = DEG_TO_RAD(15.0f);
	const float kWrongStartRad = DEG_TO_RAD(45.0f);
	const float kMaxRateRadS = DEG_TO_RAD(60.0f);

	int64_t now_ns = (int64_t)os_monotonic_get_ns();
	if (controller->offset_candidate_count > 0 &&
	    touch_quat_angle(&controller->offset_candidate, &target) <= kSettleRad) {
		controller->offset_candidate_count++;
	} else {
		controller->offset_candidate = target;
		controller->offset_candidate_count = 1;
	}
	bool settled = controller->offset_candidate_count >= kSettleCount;

	if (!controller->have_world_offset ||
	    (settled && touch_quat_angle(&controller->world_offset, &target) > kWrongStartRad)) {
		if (settled) {
			controller->world_offset = controller->offset_candidate;
			controller->have_world_offset = true;
			controller->offset_update_ns = now_ns;
		}
		return;
	}

	float dt = controller->offset_update_ns != 0 ? (float)(now_ns - controller->offset_update_ns) / 1e9f : 0.0f;
	controller->offset_update_ns = now_ns;
	float angle = touch_quat_angle(&controller->world_offset, &target);
	float max_step = kMaxRateRadS * (dt > 0.1f ? 0.1f : dt);
	float t = angle > 1e-6f ? (max_step / angle < 0.05f ? max_step / angle : 0.05f) : 0.05f;
	struct xrt_quat next;
	math_quat_slerp(&controller->world_offset, &target, t, &next);	math_quat_normalize(&next);
	controller->world_offset = next;
}

static void
touch_apply_world_offset(struct rift_touch_controller *controller, const struct xrt_quat *imu_q, struct xrt_quat *out)
{
	if (!controller->have_world_offset) {
		*out = *imu_q;
		return;
	}
	math_quat_rotate(&controller->world_offset, imu_q, out);
	math_quat_normalize(out);
}

/*!
 * Whether reaching @p tracked from the last good pose needs a speed a hand at a desk cannot have
 * (RIFT_TOUCH_MAX_SPEED, 6 m/s): such a pose is a jump (a wrong correspondence). Rejections in a row for longer than
 * RIFT_TOUCH_REACQUIRE_NS accept the new place: the controller came back into view somewhere else.
 */
static bool
touch_speed_plausible(struct rift_touch_controller *controller,
                      int64_t at_ns,
                      const struct xrt_space_relation *tracked,
                      const struct xrt_quat *imu_q)
{
	if (!controller->have_last_good || (tracked->relation_flags & XRT_SPACE_RELATION_POSITION_VALID_BIT) == 0) {
		return true;
	}
	double dt = (double)(at_ns - controller->last_good_ns) / (double)U_TIME_1S_IN_NS;
	if (dt <= 0.0) {
		return true;
	}
	struct xrt_vec3 d = m_vec3_sub(tracked->pose.position, controller->last_good_relation.pose.position);
	if (m_vec3_len(d) / dt <= debug_get_float_option_rift_touch_max_speed()) {
		controller->rejecting_since_ns = 0;
		return true;
	}
	if (controller->rejecting_since_ns == 0) {
		controller->rejecting_since_ns = at_ns;
	}
	if (at_ns - controller->rejecting_since_ns > RIFT_TOUCH_REACQUIRE_NS) {
		/*
		 * The jump has lasted: take it as the new place only if its orientation agrees with the IMU's (in the
		 * tracker's frame). A pose built from the wrong LEDs (the headset's, with the hand at the face) lasts
		 * too, but points elsewhere.
		 */
		if (controller->have_world_offset && (tracked->relation_flags & XRT_SPACE_RELATION_ORIENTATION_VALID_BIT)) {
			struct xrt_quat expected;
			struct xrt_quat inv;
			struct xrt_quat diff;
			math_quat_rotate(&controller->world_offset, imu_q, &expected);
			math_quat_invert(&expected, &inv);
			math_quat_rotate(&inv, &tracked->pose.orientation, &diff);
			float w = fabsf(diff.w) > 1.0f ? 1.0f : fabsf(diff.w);
			if (2.0f * acosf(w) > DEG_TO_RAD(35.0f)) {
				return false;
			}
		}
		controller->rejecting_since_ns = 0;
		return true;
	}
	return false;
}

static xrt_result_t
rift_touch_controller_get_tracked_pose(struct xrt_device *xdev,
                                       const enum xrt_input_name name,
                                       int64_t at_timestamp_ns,
                                       struct xrt_space_relation *out_relation)
{
	struct rift_touch_controller *controller = (struct rift_touch_controller *)xdev;

	struct xrt_relation_chain xrc = {0};
	struct xrt_pose pose_offset = XRT_POSE_IDENTITY;
	struct xrt_vec3 pose_angle_vector = XRT_VEC3_UNIT_X;

	// Values from
	// SteamVR/resources/rendermodels/oculus_quest_plus_controller_(left/right)/oculus_quest_plus_controller_(left/right).json
	switch (name) {
	case XRT_INPUT_TOUCH_GRIP_POSE:
		math_quat_from_angle_vector(DEG_TO_RAD(20.6f), &pose_angle_vector, &pose_offset.orientation);
		pose_offset.position.y = -0.00182941f;
		pose_offset.position.z = 0.1019482f;
		break;
	case XRT_INPUT_TOUCH_AIM_POSE:
		math_quat_from_angle_vector(DEG_TO_RAD(-39.4f), &pose_angle_vector, &pose_offset.orientation);
		pose_offset.position.y = -0.03894766f;
		pose_offset.position.z = 0.00949694f;
		break;
	default: return XRT_ERROR_INPUT_UNSUPPORTED;
	}

	// Grip pose and aim pose both have the same X value, but it's sign changes depending on the handedness of the
	// controller.
	switch (controller->device_type) {
	case RIFT_RADIO_DEVICE_LEFT_TOUCH: pose_offset.position.x = 0.007f; break;
	case RIFT_RADIO_DEVICE_RIGHT_TOUCH: pose_offset.position.x = -0.007f; break;
	default: break;
	}

	m_relation_chain_push_pose(&xrc, &pose_offset);

	struct xrt_space_relation *relation = m_relation_chain_reserve(&xrc);
	struct xrt_space_relation rec_tracked = XRT_SPACE_RELATION_ZERO;
	struct xrt_quat rec_imu_q = XRT_QUAT_IDENTITY;
	bool rec_plausible = false, rec_speed_ok = false, rec_have = false;

	/*
	 * No IMU sample for RIFT_TOUCH_STALE_NS (the controller asleep, out of radio range, or the radio stalled):
	 * the orientation is the last one, not extrapolated with the last angular velocity, which spun the hand on
	 * and on. Not flagged tracked then.
	 */
	int64_t imu_age_ns = (int64_t)os_monotonic_get_ns() -
	                     __atomic_load_n(&controller->last_imu_receive_ns, __ATOMIC_RELAXED);
	bool imu_stale = imu_age_ns > RIFT_TOUCH_STALE_NS;
	int64_t predict_ns = at_timestamp_ns;
	if (imu_stale && controller->input.last_imu_sample.timestamp_ns != 0 &&
	    controller->input.last_imu_sample.timestamp_ns < predict_ns) {
		predict_ns = controller->input.last_imu_sample.timestamp_ns;
	}

	if (imu_fusion_get_prediction(controller->input.imu_fusion, (uint64_t)predict_ns,
	                              &relation->pose.orientation, &relation->angular_velocity) == 0) {
		relation->relation_flags = XRT_SPACE_RELATION_ORIENTATION_VALID_BIT |
		                           XRT_SPACE_RELATION_ORIENTATION_TRACKED_BIT |
		                           XRT_SPACE_RELATION_ANGULAR_VELOCITY_VALID_BIT;
		if (imu_stale) {
			relation->angular_velocity = (struct xrt_vec3)XRT_VEC3_ZERO;
			relation->relation_flags = XRT_SPACE_RELATION_ORIENTATION_VALID_BIT;
		}

		if (controller->use_constellation) {
			// Asleep (no IMU for RIFT_TOUCH_STALE_NS): the tracker stops searching for it until it wakes.
			int64_t last_imu = __atomic_load_n(&controller->last_imu_receive_ns, __ATOMIC_RELAXED);
			if (last_imu == 0 || (int64_t)os_monotonic_get_ns() - last_imu > RIFT_TOUCH_STALE_NS) {
				os_mutex_lock(&controller->constellation_mutex);
				if (!controller->tracker_inactive) {
					t_constellation_tracker_set_device_active(controller->constellation_tracker,
					                                          controller->constellation_device_id, false);
					controller->tracker_inactive = true;
				}
				os_mutex_unlock(&controller->constellation_mutex);
			}

			// The constellation tracker fuses the cameras with the controller's IMU (since the tracker
			// took over fusion): take its pose, borrowing the angular velocity from our own IMU fusion.
			// Without a pose from it (not seen yet, lost) the IMU-only orientation stays.
			struct xrt_vec3 ang_vel = relation->angular_velocity;
			struct xrt_space_relation tracked = XRT_SPACE_RELATION_ZERO;
			if (t_constellation_tracker_get_tracked_pose(controller->constellation_tracker,
			                                             controller->constellation_device_id,
			                                             at_timestamp_ns, &tracked) >= 0 &&
			    tracked.relation_flags != 0) {
				const struct xrt_quat imu_q = relation->pose.orientation;
				int64_t last_seen_ns = t_constellation_tracker_get_last_seen_ns(
				    controller->constellation_tracker, controller->constellation_device_id);
				bool lost = rift_lost_hold_is_lost(last_seen_ns);
				bool plausible = false;
				bool speed_ok = false;
				if (lost) {
					// No camera sees it: no guards (they would learn the IMU's drift), the position held
					// from the last good one (the hold below keeps it), the next optical pose a fresh start.
					relation->pose.position = controller->have_last_good
					                              ? controller->last_good_relation.pose.position
					                              : tracked.pose.position;
					relation->relation_flags |= XRT_SPACE_RELATION_POSITION_VALID_BIT;
					controller->was_lost = true;
				} else {
					if (controller->was_lost) {
						controller->was_lost = false;
						controller->have_last_good = false;
						controller->rejecting_since_ns = 0;
					}
					plausible = touch_pose_plausible(controller, at_timestamp_ns, &tracked);
					speed_ok = plausible && touch_speed_plausible(controller, at_timestamp_ns, &tracked, &imu_q);
				}
				rec_tracked = tracked;
				rec_imu_q = imu_q;
				rec_plausible = plausible;
				rec_speed_ok = speed_ok;
				rec_have = true;
				if (!lost && plausible && speed_ok) {
					// Position from the tracker; its orientation only nudges the IMU's world offset.
					touch_update_world_offset(controller, &imu_q, &tracked.pose.orientation,
					                        (tracked.relation_flags &
					                         XRT_SPACE_RELATION_ORIENTATION_TRACKED_BIT) != 0);
					relation->pose.position = tracked.pose.position;
					relation->linear_velocity = tracked.linear_velocity;
					relation->relation_flags |= tracked.relation_flags &
					                            (XRT_SPACE_RELATION_POSITION_VALID_BIT |
					                             XRT_SPACE_RELATION_POSITION_TRACKED_BIT |
					                             XRT_SPACE_RELATION_LINEAR_VELOCITY_VALID_BIT);
					controller->last_good_relation = *relation;
					controller->last_good_ns = at_timestamp_ns;
					controller->have_last_good = true;
				} else if (!lost && controller->have_last_good) {
					// Hold the last good position, untracked.
					relation->pose.position = controller->last_good_relation.pose.position;
					relation->relation_flags |= XRT_SPACE_RELATION_POSITION_VALID_BIT;
				}
				// No camera has seen it for a while: hold the position (the IMU alone drifts it away).
				rift_lost_hold_apply(&controller->lost_hold, relation, last_seen_ns);
				// The orientation is the IMU's, in the tracker's frame (once the offset is known).
				touch_apply_world_offset(controller, &imu_q, &relation->pose.orientation);
				relation->angular_velocity = ang_vel;
			}
		}
	}

	m_relation_chain_resolve(&xrc, out_relation);

	if (controller->pose_record != NULL && name == XRT_INPUT_TOUCH_AIM_POSE) {
		const struct xrt_pose *t = &rec_tracked.pose;
		const struct xrt_pose *o = &out_relation->pose;
		fprintf(controller->pose_record,
		        "%" PRIi64 ",%" PRIi64 ",aim,%u,%d,%d,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,"
		        "%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f\n",
		        at_timestamp_ns, (int64_t)os_monotonic_get_ns(), rec_have ? (unsigned)rec_tracked.relation_flags : 0u,
		        rec_plausible, rec_speed_ok, t->position.x, t->position.y, t->position.z, t->orientation.x,
		        t->orientation.y, t->orientation.z, t->orientation.w, o->position.x, o->position.y, o->position.z,
		        o->orientation.x, o->orientation.y, o->orientation.z, o->orientation.w, rec_imu_q.x, rec_imu_q.y,
		        rec_imu_q.z, rec_imu_q.w);
		if (++controller->pose_record_lines % 128 == 0) {
			fflush(controller->pose_record);
		}
	}

	return XRT_SUCCESS;
}

static void
touch_controller_constellation_tracking_source_get_tracked_pose(
    struct t_constellation_tracker_tracking_source *tracking_source,
    timepoint_ns when_ns,
    struct xrt_space_relation *out_relation)
{
	struct rift_touch_controller *controller =
	    container_of(tracking_source, struct rift_touch_controller, constellation_tracking_source);

	*out_relation = (struct xrt_space_relation)XRT_SPACE_RELATION_ZERO;

	m_relation_history_get(controller->constellation_relation_history, when_ns, out_relation);
}

static void
rift_touch_controller_destroy(struct xrt_device *xdev)
{
	struct rift_touch_controller *controller = rift_touch_controller(xdev);

	controller->node.break_apart(&controller->node);
}

static xrt_result_t
rift_touch_controller_update_inputs(struct xrt_device *xdev)
{
	struct rift_touch_controller *controller = rift_touch_controller(xdev);

	os_mutex_lock(&controller->input.mutex);
	struct rift_touch_controller_input_state input_state = controller->input.state;
	os_mutex_unlock(&controller->input.mutex);

	uint64_t update_ns = controller->input.device_local_ns;

	rift_update_input(&controller->base, RIFT_TOUCH_CONTROLLER_INPUT_A_CLICK,
	                  (union xrt_input_value){.boolean = input_state.buttons & RIFT_TOUCH_CONTROLLER_BUTTON_A},
	                  update_ns);
	rift_update_input(&controller->base, RIFT_TOUCH_CONTROLLER_INPUT_B_CLICK,
	                  (union xrt_input_value){.boolean = input_state.buttons & RIFT_TOUCH_CONTROLLER_BUTTON_B},
	                  update_ns);
	rift_update_input(&controller->base, RIFT_TOUCH_CONTROLLER_INPUT_SYSTEM_CLICK,
	                  (union xrt_input_value){.boolean = input_state.buttons & RIFT_TOUCH_CONTROLLER_BUTTON_MENU},
	                  update_ns);
	rift_update_input(&controller->base, RIFT_TOUCH_CONTROLLER_INPUT_THUMBSTICK_CLICK,
	                  (union xrt_input_value){.boolean = input_state.buttons & RIFT_TOUCH_CONTROLLER_BUTTON_STICK},
	                  update_ns);

	rift_update_input(&controller->base, RIFT_TOUCH_CONTROLLER_INPUT_THUMBSTICK,
	                  (union xrt_input_value){.vec2 = {CLAMP(input_state.stick.x, -1.0f, 1.0f),
	                                                   CLAMP(input_state.stick.y, -1.0f, 1.0f)}},
	                  update_ns);

	rift_update_input(&controller->base, RIFT_TOUCH_CONTROLLER_INPUT_TRIGGER_VALUE,
	                  (union xrt_input_value){.vec1 = {CLAMP(input_state.trigger, 0.0f, 1.0f)}}, update_ns);
	rift_update_input(&controller->base, RIFT_TOUCH_CONTROLLER_INPUT_SQUEEZE_VALUE,
	                  (union xrt_input_value){.vec1 = {CLAMP(input_state.grip, 0.0f, 1.0f)}}, update_ns);

	rift_update_input(&controller->base, RIFT_TOUCH_CONTROLLER_INPUT_A_TOUCH,
	                  (union xrt_input_value){.boolean = input_state.cap_a_x >= 1}, update_ns);
	rift_update_input(&controller->base, RIFT_TOUCH_CONTROLLER_INPUT_B_TOUCH,
	                  (union xrt_input_value){.boolean = input_state.cap_b_y >= 1}, update_ns);
	rift_update_input(&controller->base, RIFT_TOUCH_CONTROLLER_INPUT_TRIGGER_TOUCH,
	                  (union xrt_input_value){.boolean = input_state.cap_trigger >= 1}, update_ns);
	rift_update_input(&controller->base, RIFT_TOUCH_CONTROLLER_INPUT_THUMBSTICK_TOUCH,
	                  (union xrt_input_value){.boolean = input_state.cap_stick >= 1}, update_ns);
	rift_update_input(&controller->base, RIFT_TOUCH_CONTROLLER_INPUT_THUMBREST_TOUCH,
	                  (union xrt_input_value){.boolean = input_state.cap_thumbrest >= 1}, update_ns);

	return XRT_SUCCESS;
}

static xrt_result_t
rift_touch_controller_set_output(struct xrt_device *xdev,
                                 enum xrt_output_name name,
                                 const struct xrt_output_value *value)
{
	struct rift_touch_controller *controller = rift_touch_controller(xdev);

	if (name != XRT_OUTPUT_NAME_TOUCH_HAPTIC) {
		return XRT_ERROR_OUTPUT_UNSUPPORTED;
	}

	if (value->type != XRT_OUTPUT_VALUE_TYPE_VIBRATION) {
		return XRT_ERROR_OUTPUT_UNSUPPORTED;
	}

	timepoint_ns now = os_monotonic_get_ns();
	// Set the minimum time to 5ms to help guarantee we actually get a pulse of haptics
	timepoint_ns end_time = now + MAX(value->vibration.duration_ns, U_TIME_1MS_IN_NS * 5);

	// if it's higher than the middle of the two possible frequencies, pick the high frequency rumble
	bool high_freq = value->vibration.frequency > ((320.0 + 160.0) / 2.0);

	os_mutex_lock(&controller->input.mutex);
	controller->input.haptic.end_time_ns = end_time;
	controller->input.haptic.high_freq = high_freq;
	controller->input.haptic.amplitude = CLAMP(value->vibration.amplitude, 0.0f, 1.0f);
	os_mutex_unlock(&controller->input.mutex);

	return XRT_SUCCESS;
}

static xrt_result_t
rift_touch_controller_get_battery_status(struct xrt_device *xdev,
                                         bool *out_present,
                                         bool *out_charging,
                                         float *out_charge)
{
	struct rift_touch_controller *controller = rift_touch_controller(xdev);

	int32_t battery_status = xrt_atomic_s32_load(&controller->input.battery_status);

	*out_charging = false;

	if (battery_status == -1) {
		*out_present = false;
		return XRT_SUCCESS;
	}

	*out_present = true;
	*out_charge = (float)battery_status / 100.0f;

	return XRT_SUCCESS;
}

void
rift_touch_controller_node_break_apart(struct xrt_frame_node *node)
{
	struct rift_touch_controller *controller = rift_touch_controller_from_node(node);

	os_mutex_lock(&controller->constellation_mutex);

	if (controller->constellation_tracker &&
	    controller->constellation_device_id != XRT_CONSTELLATION_INVALID_DEVICE_ID) {
		t_constellation_tracker_remove_device(controller->constellation_tracker,
		                                      controller->constellation_device_id);

		controller->constellation_device_id = XRT_CONSTELLATION_INVALID_DEVICE_ID;
		controller->use_constellation = false;
	}

	os_mutex_unlock(&controller->constellation_mutex);
}

void
rift_touch_controller_node_destroy(struct xrt_frame_node *node)
{
	struct rift_touch_controller *controller = rift_touch_controller_from_node(node);

	u_var_remove_root(controller);

	if (controller->input.mutex_created) {
		os_mutex_destroy(&controller->input.mutex);
	}

	if (controller->constellation_mutex_created) {
		os_mutex_destroy(&controller->constellation_mutex);
	}

	if (controller->imu_record != NULL) {
		fclose(controller->imu_record);
		controller->imu_record = NULL;
	}
	if (controller->pose_record != NULL) {
		fclose(controller->pose_record);
		controller->pose_record = NULL;
	}

	if (controller->radio_data.calibration_body_json) {
		free(controller->radio_data.calibration_body_json);
	}

	if (controller->input.calibration.led_model.leds) {
		free(controller->input.calibration.led_model.leds);
	}

	if (controller->input.clock_tracker) {
		m_clock_windowed_skew_tracker_destroy(controller->input.clock_tracker);
	}

	if (controller->input.imu_fusion) {
		imu_fusion_destroy(controller->input.imu_fusion);
	}

	m_relation_history_destroy(&controller->constellation_relation_history);

	u_device_free(&controller->base);
}

/*
 *
 * Rift Remote device functions
 *
 */

static xrt_result_t
rift_remote_get_tracked_pose(struct xrt_device *xdev,
                             const enum xrt_input_name name,
                             int64_t at_timestamp_ns,
                             struct xrt_space_relation *out_relation)
{
	// The remote has no tracked poses
	return XRT_ERROR_INPUT_UNSUPPORTED;
}

static void
rift_remote_destroy(struct xrt_device *xdev)
{
	// stub
}

static xrt_result_t
rift_remote_update_inputs(struct xrt_device *xdev)
{
	struct rift_remote *remote = rift_remote(xdev);

	uint64_t now = os_monotonic_get_ns();

	uint16_t buttons = xrt_atomic_s32_load(&remote->buttons);

	rift_update_input(&remote->base, RIFT_REMOTE_INPUT_DPAD_UP,
	                  (union xrt_input_value){.boolean = buttons & RIFT_REMOTE_BUTTON_MASK_DPAD_UP}, now);
	rift_update_input(&remote->base, RIFT_REMOTE_INPUT_DPAD_DOWN,
	                  (union xrt_input_value){.boolean = buttons & RIFT_REMOTE_BUTTON_MASK_DPAD_DOWN}, now);
	rift_update_input(&remote->base, RIFT_REMOTE_INPUT_DPAD_LEFT,
	                  (union xrt_input_value){.boolean = buttons & RIFT_REMOTE_BUTTON_MASK_DPAD_LEFT}, now);
	rift_update_input(&remote->base, RIFT_REMOTE_INPUT_DPAD_RIGHT,
	                  (union xrt_input_value){.boolean = buttons & RIFT_REMOTE_BUTTON_MASK_DPAD_RIGHT}, now);
	rift_update_input(&remote->base, RIFT_REMOTE_INPUT_SELECT,
	                  (union xrt_input_value){.boolean = buttons & RIFT_REMOTE_BUTTON_MASK_SELECT}, now);
	rift_update_input(&remote->base, RIFT_REMOTE_INPUT_VOLUME_UP,
	                  (union xrt_input_value){.boolean = buttons & RIFT_REMOTE_BUTTON_MASK_VOLUME_UP}, now);
	rift_update_input(&remote->base, RIFT_REMOTE_INPUT_VOLUME_DOWN,
	                  (union xrt_input_value){.boolean = buttons & RIFT_REMOTE_BUTTON_MASK_VOLUME_DOWN}, now);
	rift_update_input(&remote->base, RIFT_REMOTE_INPUT_BACK,
	                  (union xrt_input_value){.boolean = buttons & RIFT_REMOTE_BUTTON_MASK_BACK}, now);
	rift_update_input(&remote->base, RIFT_REMOTE_INPUT_OCULUS,
	                  (union xrt_input_value){.boolean = buttons & RIFT_REMOTE_BUTTON_MASK_OCULUS}, now);

	return XRT_SUCCESS;
}

static void
rift_remote_node_break_apart(struct xrt_frame_node *node)
{}

static void
rift_remote_node_destroy(struct xrt_frame_node *node)
{
	struct rift_remote *remote = rift_remote_from_node(node);

	u_var_remove_root(remote);

	u_device_free(&remote->base);
}

/*
 * Implementation functions
 */

static struct rift_remote *
rift_remote_create(struct rift_hmd *hmd, struct xrt_frame_context *xfctx)
{
	struct rift_remote *remote =
	    U_DEVICE_ALLOCATE(struct rift_remote, U_DEVICE_ALLOC_TRACKING_NONE, RIFT_REMOTE_INPUT_COUNT, 1);
	if (remote == NULL) {
		HMD_ERROR(hmd, "Failed to allocate remote");
		return NULL;
	}

	remote->node.break_apart = rift_remote_node_break_apart;
	remote->node.destroy = rift_remote_node_destroy;

	snprintf(remote->base.str, XRT_DEVICE_NAME_LEN, "Oculus Rift Remote");
	remote->base.device_type = XRT_DEVICE_TYPE_GAMEPAD;
	remote->base.name = XRT_DEVICE_RIFT_REMOTE;

#define SET_INPUT(NAME)                                                                                                \
	do {                                                                                                           \
		remote->base.inputs[RIFT_REMOTE_INPUT_##NAME].name = XRT_INPUT_RIFT_REMOTE_##NAME##_CLICK;             \
	} while (0)
	SET_INPUT(DPAD_UP);
	SET_INPUT(DPAD_DOWN);
	SET_INPUT(DPAD_LEFT);
	SET_INPUT(DPAD_RIGHT);
	SET_INPUT(SELECT);
	SET_INPUT(VOLUME_UP);
	SET_INPUT(VOLUME_DOWN);
	SET_INPUT(BACK);
	SET_INPUT(OCULUS);
#undef SET_INPUT

	u_device_populate_function_pointers(&remote->base, rift_remote_get_tracked_pose, rift_remote_destroy);
	remote->base.update_inputs = rift_remote_update_inputs;

	u_var_add_root(remote, "Rift Remote", true);
	u_var_add_ro_u32(remote, (uint32_t *)&remote->buttons, "buttons");

	xrt_frame_context_add(xfctx, &remote->node);

	return remote;
}

void
touch_controller_constellation_device_push_constellation_tracker_sample(
    struct t_constellation_tracker_device *connection, struct t_constellation_tracker_sample *sample)
{
	// Since the constellation tracker does the fusion itself, poses are asked of it
	// (rift_touch_controller_get_tracked_pose), as the HMD does: nothing to keep here.
	(void)connection;
	(void)sample;
}

static struct rift_touch_controller *
rift_touch_controller_create(struct rift_hmd *hmd,
                             enum rift_radio_device_type device_type,
                             struct xrt_frame_context *xfctx)
{
	int result;

	struct rift_touch_controller *controller = U_DEVICE_ALLOCATE(
	    struct rift_touch_controller, U_DEVICE_ALLOC_NO_FLAGS, RIFT_TOUCH_CONTROLLER_INPUT_COUNT, 1);
	if (controller == NULL) {
		HMD_ERROR(hmd, "Failed to allocate touch controller");
		return NULL;
	}

	controller->node.break_apart = rift_touch_controller_node_break_apart;
	controller->node.destroy = rift_touch_controller_node_destroy;

	controller->device_type = device_type;
	controller->hmd = hmd;

	controller->base.tracking_origin = hmd->base.tracking_origin;

	snprintf(controller->base.str, XRT_DEVICE_NAME_LEN, "Oculus Touch (Unknown)");
	switch (device_type) {
	case RIFT_RADIO_DEVICE_LEFT_TOUCH:
		snprintf(controller->base.str, XRT_DEVICE_NAME_LEN, "Oculus Touch (Left)");
		controller->base.device_type = XRT_DEVICE_TYPE_LEFT_HAND_CONTROLLER;
		break;
	case RIFT_RADIO_DEVICE_RIGHT_TOUCH:
		snprintf(controller->base.str, XRT_DEVICE_NAME_LEN, "Oculus Touch (Right)");
		controller->base.device_type = XRT_DEVICE_TYPE_RIGHT_HAND_CONTROLLER;
		break;
	case RIFT_RADIO_DEVICE_TRACKED_OBJECT:
		snprintf(controller->base.str, XRT_DEVICE_NAME_LEN, "Oculus Touch (Tracked Object)");
		controller->base.device_type = XRT_DEVICE_TYPE_ANY_HAND_CONTROLLER;
		break;
	default: break; return controller;
	}
	controller->base.name = XRT_DEVICE_TOUCH_CONTROLLER_RIFT_CV1;

	if (device_type == RIFT_RADIO_DEVICE_LEFT_TOUCH || device_type == RIFT_RADIO_DEVICE_RIGHT_TOUCH) {
		bool left = device_type == RIFT_RADIO_DEVICE_LEFT_TOUCH;
		controller->imu_record = rift_imu_record_open(left ? "imu_touch_left" : "imu_touch_right", NULL);
		controller->pose_record =
		    rift_imu_record_open(left ? "pose_touch_left" : "pose_touch_right",
		                         "at_ns,host_ns,input,tracked_flags,plausible,speed_ok,tx,ty,tz,tqx,tqy,tqz,tqw,"
		                         "ox,oy,oz,oqx,oqy,oqz,oqw,iqx,iqy,iqz,iqw\n");
	}

	m_relation_history_create(&controller->constellation_relation_history);

	controller->use_constellation = false;
	controller->constellation_tracking_source.get_tracked_pose =
	    touch_controller_constellation_tracking_source_get_tracked_pose;
	controller->constellation_device.push_constellation_tracker_sample =
	    touch_controller_constellation_device_push_constellation_tracker_sample;

#define SET_INPUT(NAME, ACTIVE)                                                                                        \
	do {                                                                                                           \
		if (ACTIVE) {                                                                                          \
			controller->base.inputs[RIFT_TOUCH_CONTROLLER_INPUT_##NAME].name = XRT_INPUT_TOUCH_##NAME;     \
			controller->base.inputs[RIFT_TOUCH_CONTROLLER_INPUT_##NAME].active = ACTIVE;                   \
		}                                                                                                      \
	} while (0)
	SET_INPUT(X_CLICK, device_type == RIFT_RADIO_DEVICE_LEFT_TOUCH);
	SET_INPUT(X_TOUCH, device_type == RIFT_RADIO_DEVICE_LEFT_TOUCH);
	SET_INPUT(Y_CLICK, device_type == RIFT_RADIO_DEVICE_LEFT_TOUCH);
	SET_INPUT(Y_TOUCH, device_type == RIFT_RADIO_DEVICE_LEFT_TOUCH);
	SET_INPUT(MENU_CLICK, device_type == RIFT_RADIO_DEVICE_LEFT_TOUCH);

	SET_INPUT(A_CLICK, device_type == RIFT_RADIO_DEVICE_RIGHT_TOUCH);
	SET_INPUT(A_TOUCH, device_type == RIFT_RADIO_DEVICE_RIGHT_TOUCH);
	SET_INPUT(B_CLICK, device_type == RIFT_RADIO_DEVICE_RIGHT_TOUCH);
	SET_INPUT(B_TOUCH, device_type == RIFT_RADIO_DEVICE_RIGHT_TOUCH);
	SET_INPUT(SYSTEM_CLICK, device_type == RIFT_RADIO_DEVICE_RIGHT_TOUCH);

	SET_INPUT(SQUEEZE_VALUE, true);
	SET_INPUT(TRIGGER_TOUCH, true);
	SET_INPUT(TRIGGER_VALUE, true);
	SET_INPUT(THUMBSTICK_CLICK, true);
	SET_INPUT(THUMBSTICK_TOUCH, true);
	SET_INPUT(THUMBSTICK, true);
	SET_INPUT(THUMBREST_TOUCH, true);
	SET_INPUT(GRIP_POSE, true);
	SET_INPUT(AIM_POSE, true);
	SET_INPUT(TRIGGER_PROXIMITY, true);
	SET_INPUT(THUMB_PROXIMITY, true);
#undef SET_INPUT

	controller->base.outputs[0].name = XRT_OUTPUT_NAME_TOUCH_HAPTIC;

	u_device_populate_function_pointers(&controller->base, rift_touch_controller_get_tracked_pose,
	                                    rift_touch_controller_destroy);
	controller->base.update_inputs = rift_touch_controller_update_inputs;
	controller->base.set_output = rift_touch_controller_set_output;
	controller->base.get_battery_status = rift_touch_controller_get_battery_status;

	controller->base.supported.battery_status = true;
	controller->base.supported.orientation_tracking = true;

	result = os_mutex_init(&controller->input.mutex);
	if (result < 0) {
		HMD_ERROR(hmd, "Failed to init touch controller input mutex");
		rift_touch_controller_node_destroy(&controller->node);
		return NULL;
	}
	controller->input.mutex_created = true;

	result = os_mutex_init(&controller->constellation_mutex);
	if (result < 0) {
		HMD_ERROR(hmd, "Failed to init touch controller constellation mutex");
		rift_touch_controller_node_destroy(&controller->node);
		return NULL;
	}
	controller->constellation_mutex_created = true;

	controller->input.clock_tracker = m_clock_windowed_skew_tracker_alloc(64);
	if (controller->input.clock_tracker == NULL) {
		HMD_ERROR(hmd, "Failed to allocate touch controller clock tracker");
		rift_touch_controller_node_destroy(&controller->node);
		return NULL;
	}

	controller->input.imu_fusion = imu_fusion_create();
	if (controller->input.imu_fusion == NULL) {
		HMD_ERROR(hmd, "Failed to create touch controller IMU fusion");
		rift_touch_controller_node_destroy(&controller->node);
		return NULL;
	}

	// -1 means unknown battery level/no data
	xrt_atomic_s32_store(&controller->input.battery_status, -1);

	u_var_add_root(controller, "Rift Touch Controller", true);
	u_var_add_ro_i64_ns(controller, &controller->input.device_remote_ns, "Device Remote Timestamp");
	u_var_add_ro_i64_ns(controller, &controller->input.device_local_ns, "Device Local Timestamp");
	u_var_add_bool(controller, &controller->input.calibration_read, "Read Calibration");

	{
		u_var_add_gui_header(controller, NULL, "Input State");
		u_var_add_ro_vec3_f64(controller, &controller->input.last_imu_sample.accel_m_s2, "Last Accel (m/s²)");
		u_var_add_ro_vec3_f64(controller, &controller->input.last_imu_sample.gyro_rad_secs,
		                      "Last Gyro (rad/s)");
		u_var_add_ro_i32(controller, (int32_t *)&controller->input.battery_status, "battery_status");
		u_var_add_u8(controller, &controller->input.state.buttons, "buttons");
		u_var_add_f32(controller, &controller->input.state.trigger, "trigger");
		u_var_add_f32(controller, &controller->input.state.grip, "grip");
		u_var_add_f32(controller, &controller->input.state.stick.x, "stick.x");
		u_var_add_f32(controller, &controller->input.state.stick.y, "stick.y");
		u_var_add_u8(controller, &controller->input.state.haptic_counter, "haptic_counter");
		u_var_add_f32(controller, &controller->input.state.cap_stick, "cap_stick");
		u_var_add_f32(controller, &controller->input.state.cap_b_y, "cap_b_y");
		u_var_add_f32(controller, &controller->input.state.cap_a_x, "cap_a_x");
		u_var_add_f32(controller, &controller->input.state.cap_trigger, "cap_trigger");
		u_var_add_f32(controller, &controller->input.state.cap_thumbrest, "cap_thumbrest");
	}

	xrt_frame_context_add(xfctx, &controller->node);

	return controller;
}

static int
rift_radio_read_device_serial_async_locked(struct rift_hmd *hmd,
                                           enum rift_radio_device_type device_type,
                                           char serial[SERIAL_NUMBER_LENGTH + 1],
                                           bool *serial_valid)
{
	// Radio is already busy
	if (hmd->radio_state.current_command != RIFT_RADIO_COMMAND_NONE) {
		return -EBUSY;
	}

	HMD_DEBUG(hmd, "Reading serial for device type %d", device_type);

	int result = rift_send_radio_cmd(
	    hmd, true,
	    &(struct rift_radio_cmd_report){.a = 0x03, .b = RIFT_RADIO_READ_CMD_SERIAL, .c = (uint8_t)device_type});
	if (result < 0) {
		HMD_ERROR(hmd, "Failed to send read serial command");
		return result;
	}

	hmd->radio_state.current_command = RIFT_RADIO_COMMAND_READ_SERIAL;
	hmd->radio_state.command_data.read_serial = (struct rift_radio_command_data_read_serial){
	    .serial = serial,
	    .serial_valid = serial_valid,
	};

	return 0;
}

static int
rift_radio_read_device_flash_async_locked(struct rift_hmd *hmd,
                                          void *user_data,
                                          enum rift_radio_device_type device_type,
                                          uint16_t offset,
                                          uint16_t length,
                                          uint8_t *buffer,
                                          flash_read_callback_t callback)
{
	// Radio is already busy
	if (hmd->radio_state.current_command != RIFT_RADIO_COMMAND_NONE) {
		return -EBUSY;
	}

	HMD_DEBUG(hmd, "Queueing flash read at %d of length %d for device %d", offset, length, device_type);

	int result =
	    rift_radio_send_data_read_cmd(hmd, &(struct rift_radio_data_read_cmd){.offset = offset, .length = length});
	if (result < 0) {
		HMD_ERROR(hmd, "Failed to send data read command to radio, reason %d", result);
		return result;
	}

	result = rift_send_radio_cmd(hmd, true,
	                             &(struct rift_radio_cmd_report){
	                                 .a = 0x03, .b = RIFT_RADIO_READ_CMD_FLASH_CONTROL, .c = (uint8_t)device_type});
	if (result < 0) {
		HMD_ERROR(hmd, "Failed to send radio command report to HMD, reason %d", result);
		return result;
	}

	hmd->radio_state.current_command = RIFT_RADIO_COMMAND_READ_FLASH;
	hmd->radio_state.command_data.read_flash = (struct rift_radio_command_data_read_flash){
	    .user_data = user_data,
	    .address = offset,
	    .length = length,
	    .buffer = buffer,
	    .read_callback = callback,
	};

	return 0;
}

static int
rift_touch_controller_calibration_body_read_callback(void *user_data, uint16_t address, uint16_t length);

static int
rift_touch_controller_calibration_read_body_async_locked(struct rift_touch_controller *controller, uint16_t address)
{
	return rift_radio_read_device_flash_async_locked(
	    controller->hmd, controller, controller->device_type, address + CALIBRATION_BODY_BYTE_OFFSET,
	    MIN(controller->radio_data.calibration_body_json_length - address, CALIBRATION_BODY_BYTE_CHUNK_LENGTH),
	    controller->radio_data.calibration_data_buffer, rift_touch_controller_calibration_body_read_callback);
}

// strlen("touchXX_.cal") + NULL == 13
#define RIFT_TOUCH_CONTROLLER_CALIBRATION_FILENAME_MAX_LEN (XRT_DEVICE_NAME_LEN + 13)

static void
rift_touch_controller_get_calibration_filename(struct rift_touch_controller *controller, char *out_filename)
{
	snprintf(out_filename, RIFT_TOUCH_CONTROLLER_CALIBRATION_FILENAME_MAX_LEN, "touch%d_%s.cal",
	         controller->device_type, controller->base.serial);
}

static int
rift_touch_controller_calibration_body_read_callback(void *user_data, uint16_t address, uint16_t length)
{
	int result;
	struct rift_touch_controller *controller = user_data;

	const uint8_t *chunk_buffer = controller->radio_data.calibration_data_buffer;

	if (address == CALIBRATION_HEADER_BYTE_OFFSET) {
		assert(length == CALIBRATION_HEADER_BYTE_LENGTH);

		if (chunk_buffer[0] != 1 || chunk_buffer[1] != 0) {
			HMD_ERROR(controller->hmd, "Got bad flash header");
			return -1;
		}

		__le16 length_raw;
		memcpy(&length_raw, chunk_buffer + 2, sizeof(length_raw));
		HMD_DEBUG(controller->hmd, "Calibration body length: %d", length_raw);

		uint16_t length = __le16_to_cpu(length_raw);

		controller->radio_data.calibration_body_json = U_TYPED_ARRAY_CALLOC(uint8_t, length + 1);
		if (controller->radio_data.calibration_body_json == NULL) {
			HMD_ERROR(controller->hmd, "Failed to allocate calibration body JSON");
			return -1;
		}
		// null terminate
		controller->radio_data.calibration_body_json[length] = '\0';
		controller->radio_data.calibration_body_json_length = length;

		result = rift_touch_controller_calibration_read_body_async_locked(controller, 0);
		assert(result != -EBUSY); // radio cannot be busy at this point
		if (result < 0) {
			return result;
		}

		return 0;
	}

	uint16_t body_offset = address - CALIBRATION_BODY_BYTE_OFFSET;

	assert(body_offset + length <= controller->radio_data.calibration_body_json_length);
	assert(length <= CALIBRATION_BODY_BYTE_CHUNK_LENGTH);

	memcpy(controller->radio_data.calibration_body_json + body_offset, chunk_buffer, length);

	if (body_offset + length < controller->radio_data.calibration_body_json_length) {
		result = rift_touch_controller_calibration_read_body_async_locked(controller, body_offset + length);
		assert(result != -EBUSY); // radio cannot be busy at this point
		if (result < 0) {
			return result;
		}

		return 0;
	}

	// Finished reading calibration body
	HMD_INFO(controller->hmd, "Finished reading touch controller calibration JSON body for controller %d",
	         controller->device_type);
#if 0
	printf("%s\n", controller->radio_data.calibration_body_json);
#endif

	os_mutex_lock(&controller->input.mutex);
	if (!rift_touch_calibration_parse((const char *)controller->radio_data.calibration_body_json,
	                                  controller->radio_data.calibration_body_json_length,
	                                  &controller->input.calibration)) {
		HMD_ERROR(controller->hmd, "Failed to parse touch controller calibration JSON");
		os_mutex_unlock(&controller->input.mutex);
		return -1;
	}

	controller->input.calibration_read = true;
	os_mutex_unlock(&controller->input.mutex);

	char calibration_filename[RIFT_TOUCH_CONTROLLER_CALIBRATION_FILENAME_MAX_LEN];
	rift_touch_controller_get_calibration_filename(controller, calibration_filename);

	FILE *calibration_file = u_file_open_file_in_config_dir_subpath(RIFT_CONFIG_SUBDIR, calibration_filename, "wb");
	if (calibration_file == NULL) {
		HMD_ERROR(controller->hmd, "Failed to open calibration file for writing");
		return 0;
	}

	if (fwrite(controller->radio_data.calibration_hash, 1, CALIBRATION_HASH_BYTE_LENGTH, calibration_file) !=
	    CALIBRATION_HASH_BYTE_LENGTH) {
		HMD_ERROR(controller->hmd, "Failed to write calibration hash to file");
		fclose(calibration_file);
		return 0;
	}

	size_t to_write = controller->radio_data.calibration_body_json_length;
	while (to_write > 0) {
		size_t written = fwrite(controller->radio_data.calibration_body_json +
		                            controller->radio_data.calibration_body_json_length - to_write,
		                        1, to_write, calibration_file);
		if (written == 0) {
			HMD_ERROR(controller->hmd, "Failed to write calibration body to file");
			fclose(calibration_file);
			return 0;
		}
		to_write -= written;
	}
	fclose(calibration_file);

	HMD_DEBUG(controller->hmd, "Wrote calibration data to %s", calibration_filename);

	return 0;
}

static int
rift_touch_controller_calibration_hash_read_callback(void *user_data, uint16_t address, uint16_t length)
{
	assert(address == CALIBRATION_HASH_BYTE_OFFSET);
	if (length != CALIBRATION_HASH_BYTE_LENGTH) {
		return -EINVAL;
	}

	struct rift_touch_controller *controller = user_data;

	assert(controller->hmd->radio_state.current_command == RIFT_RADIO_COMMAND_NONE);

	char calibration_filename[RIFT_TOUCH_CONTROLLER_CALIBRATION_FILENAME_MAX_LEN];
	rift_touch_controller_get_calibration_filename(controller, calibration_filename);

	FILE *calibration_file = u_file_open_file_in_config_dir_subpath(RIFT_CONFIG_SUBDIR, calibration_filename, "r");
	if (calibration_file != NULL) {
		size_t file_size;
		char *calibration_data = u_file_read_content(calibration_file, &file_size);
		fclose(calibration_file);

		if (memcmp(calibration_data, controller->radio_data.calibration_hash, CALIBRATION_HASH_BYTE_LENGTH) ==
		    0) {
			HMD_INFO(controller->hmd,
			         "Calibration hash matches cached file for controller %d, loading from disk",
			         controller->device_type);
			if (rift_touch_calibration_parse(calibration_data + CALIBRATION_HASH_BYTE_LENGTH,
			                                 file_size - CALIBRATION_HASH_BYTE_LENGTH,
			                                 &controller->input.calibration)) {
				controller->input.calibration_read = true;
				free(calibration_data);
				return 0;
			} else {
				HMD_ERROR(controller->hmd,
				          "Failed to parse touch controller calibration JSON from disk, reading from "
				          "device flash");
				free(calibration_data);
				// fall through to reading from device flash
			}
		} else {
			HMD_INFO(
			    controller->hmd,
			    "Calibration hash does not match cached file for controller %d, reading from device flash",
			    controller->device_type);
			free(calibration_data);
		}
	}

	int result = rift_radio_read_device_flash_async_locked(
	    controller->hmd, controller, controller->device_type, CALIBRATION_HEADER_BYTE_OFFSET,
	    CALIBRATION_HEADER_BYTE_LENGTH, controller->radio_data.calibration_data_buffer,
	    rift_touch_controller_calibration_body_read_callback);
	assert(result != -EBUSY); // radio cannot be busy at this point
	if (result < 0) {
		return result;
	}
	return 0;
}

static int
rift_radio_read_touch_calibration_hash_async_locked(struct rift_hmd *hmd, struct rift_touch_controller *controller)
{
	int result;

	result = rift_radio_read_device_flash_async_locked(
	    hmd, controller, controller->device_type, CALIBRATION_HASH_BYTE_OFFSET, CALIBRATION_HASH_BYTE_LENGTH,
	    controller->radio_data.calibration_hash, rift_touch_controller_calibration_hash_read_callback);
	if (result < 0) {
		return result;
	}

	return 0;
}

bool
rift_radio_read_device_serial(struct rift_hmd *hmd,
                              enum rift_radio_device_type device_type,
                              char *serial,
                              bool *serial_valid)
{
	// Early out if read.
	if (*serial_valid) {
		return true;
	}

	int result = rift_radio_read_device_serial_async_locked(hmd, device_type, serial, serial_valid);

	if (result == -EBUSY) {
		// try again later
		return false;
	}

	if (result < 0) {
		HMD_ERROR(hmd, "Failed to start reading serial for device type %d, reason %d", device_type, result);
		return false;
	}

	return true;
}

static bool
rift_radio_read_controller_calibration(struct rift_hmd *hmd, struct rift_touch_controller *controller)
{
	// Early out if read.
	if (controller->input.calibration_read) {
		return true;
	}

	int result = rift_radio_read_touch_calibration_hash_async_locked(hmd, controller);

	if (result == -EBUSY) {
		// try again later
		return false;
	}

	if (result < 0) {
		HMD_ERROR(hmd, "Failed to start reading calibration hash for device type %d, reason %d",
		          controller->device_type, result);
		return false;
	}

	return true;
}

static void
rift_touch_controller_handle_radio_input_report(struct rift_hmd *hmd,
                                                struct rift_touch_controller *controller,
                                                struct rift_radio_report_message message,
                                                int64_t receive_ns)
{
	struct rift_touch_controller_calibration *c = &controller->input.calibration;

	uint8_t tgs[5];
	memcpy(tgs, message.touch.touch_grip_stick_state, sizeof tgs);
	uint16_t raw_trigger = tgs[0] | ((tgs[1] & 0x03) << 8);
	uint16_t raw_grip = ((tgs[1] & 0xfc) >> 2) | ((tgs[2] & 0xf) << 6);
	uint16_t raw_stick_x = ((tgs[2] & 0xf0) >> 4) | ((tgs[3] & 0x3f) << 4);
	uint16_t raw_stick_y = ((tgs[3] & 0xc0) >> 6) | ((tgs[4] & 0xff) << 2);

	float trigger = rift_min_mid_max_range_to_float(c->trigger_range, (float)raw_trigger);
	float grip = rift_min_mid_max_range_to_float(c->middle_range, (float)raw_grip);

	struct xrt_vec2 joy;
	if (raw_stick_x >= c->joy_x_dead[0] && raw_stick_x <= c->joy_x_dead[1] && raw_stick_y >= c->joy_y_dead[0] &&
	    raw_stick_y <= c->joy_y_dead[1]) {
		joy.x = 0.0f;
		joy.y = 0.0f;
	} else {
		joy.x =
		    ((float)raw_stick_x - c->joy_x_range[0]) / (c->joy_x_range[1] - c->joy_x_range[0]) * 2.0f - 1.0f;
		joy.y =
		    ((float)raw_stick_y - c->joy_y_range[0]) / (c->joy_y_range[1] - c->joy_y_range[0]) * 2.0f - 1.0f;
	}

	struct xrt_vec3 raw_accel = {
	    MATH_GRAVITY_M_S2 / 2048.0 * (float)message.touch.accel[0],
	    MATH_GRAVITY_M_S2 / 2048.0 * (float)message.touch.accel[1],
	    MATH_GRAVITY_M_S2 / 2048.0 * (float)message.touch.accel[2],
	};

	// Gyro is MPU 6500, configured for 2000°/s.
	// The datasheet has 16.4 LSB/°/s, but I'm using
	// 32768 / 2000 = 16.384 here because that actually
	// yields a 2000°/s full range, then converting to
	// radians for the fusion.
	struct xrt_vec3 raw_gyro = {
	    message.touch.gyro[0] / (16.384 * 180.0) * M_PI,
	    message.touch.gyro[1] / (16.384 * 180.0) * M_PI,
	    message.touch.gyro[2] / (16.384 * 180.0) * M_PI,
	};
	struct xrt_vec3 gyro;
	struct xrt_vec3 accel;

	// For controllers, we apply the rotation matrix first,
	// and then add the provided factory offsets
	math_matrix_3x3_transform_vec3((struct xrt_matrix_3x3 *)&c->gyro_calibration, &raw_gyro, &gyro);
	math_vec3_accum(&c->gyro_offset, &gyro);

	math_matrix_3x3_transform_vec3((struct xrt_matrix_3x3 *)&c->accel_calibration, &raw_accel, &accel);
	math_vec3_accum(&c->accel_offset, &accel);

	// The IMU sits tilted in the controller: its frame is the LED model's (the tracker's device frame) turned
	// by RIFT_TOUCH_IMU_TILT (45 degrees) about X. The calibration only straightens its axes, so the samples
	// are turned into the model's frame here, for the tracker's fusion and ours. Measured on both CV1 Touch,
	// from the optical angular velocity against the gyro (carbonian-control reports/monado-study.md); left
	// out, the fused orientation fought the optical one (worst on the left hand) and twisting the wrist moved
	// the aim, a device-side rotation no world-side offset can absorb.
	touch_imu_to_model(&gyro);
	touch_imu_to_model(&accel);

	controller->input.device_remote_ns +=
	    (timepoint_ns)(message.touch.timestamp - controller->input.last_device_remote_us) * U_TIME_1US_IN_NS;
	controller->input.last_device_remote_us = message.touch.timestamp;

	os_mutex_lock(&controller->input.mutex);
	m_clock_windowed_skew_tracker_push(       //
	    controller->input.clock_tracker,      //
	    receive_ns - RIFT_RADIO_LATENCY_BIAS, //
	    controller->input.device_remote_ns);  //

	if (!m_clock_windowed_skew_tracker_to_local(controller->input.clock_tracker, controller->input.device_remote_ns,
	                                            &controller->input.device_local_ns)) {
		HMD_WARN(hmd, "Failed to convert device remote time to local time");
		os_mutex_unlock(&controller->input.mutex);
		return;
	}

	controller->input.state.buttons = message.touch.buttons & 0x0F;
	controller->input.state.trigger = trigger;
	controller->input.state.grip = grip;
	controller->input.state.stick = joy;

	switch (message.touch.adc_channel) {
	case RIFT_TOUCH_CONTROLLER_ADC_STICK:
		controller->input.state.cap_stick = rift_min_mid_max_cap(c, 0, (float)message.touch.adc_value);
		break;
	case RIFT_TOUCH_CONTROLLER_ADC_A_X:
		controller->input.state.cap_a_x = rift_min_mid_max_cap(c, 3, (float)message.touch.adc_value);
		break;
	case RIFT_TOUCH_CONTROLLER_ADC_B_Y:
		controller->input.state.cap_b_y = rift_min_mid_max_cap(c, 1, (float)message.touch.adc_value);
		break;
	case RIFT_TOUCH_CONTROLLER_ADC_TRIGGER:
		controller->input.state.cap_trigger = rift_min_mid_max_cap(c, 2, (float)message.touch.adc_value);
		break;
	case RIFT_TOUCH_CONTROLLER_ADC_THUMBREST:
		controller->input.state.cap_thumbrest = rift_min_mid_max_cap(c, 7, (float)message.touch.adc_value);
		break;
	case RIFT_TOUCH_CONTROLLER_ADC_HAPTIC_COUNTER:
		controller->input.state.haptic_counter = (uint8_t)message.touch.adc_value;
		break;
	case RIFT_TOUCH_CONTROLLER_ADC_BATTERY:
		xrt_atomic_s32_store(&controller->input.battery_status, message.touch.adc_value);
		break;
	}

	struct xrt_imu_sample imu_sample = {
	    .timestamp_ns = controller->input.device_local_ns,
	    .gyro_rad_secs = {gyro.x, gyro.y, gyro.z},
	    .accel_m_s2 = {accel.x, accel.y, accel.z},
	};
	controller->input.last_imu_sample = imu_sample;
	__atomic_store_n(&controller->last_imu_receive_ns, (int64_t)os_monotonic_get_ns(), __ATOMIC_RELAXED);

	os_mutex_lock(&controller->constellation_mutex);
	if (controller->constellation_imu_sink && xrt_atomic_s32_load(&controller->hmd->optical_tracking_idle) == 0) {
		xrt_sink_push_imu(controller->constellation_imu_sink, &imu_sample);
	}
	if (controller->use_constellation && controller->tracker_inactive) {
		// Awake again: searched for again.
		t_constellation_tracker_set_device_active(controller->constellation_tracker,
		                                          controller->constellation_device_id, true);
		controller->tracker_inactive = false;
	}
	os_mutex_unlock(&controller->constellation_mutex);

	struct xrt_vec3 accel_variance = {0.01, 0.01, 0.01};
	struct xrt_vec3 gyro_variance = {0.01, 0.01, 0.01};
	imu_fusion_incorporate_gyros_and_accelerometer(controller->input.imu_fusion, imu_sample.timestamp_ns, &gyro,
	                                               &gyro_variance, &accel, &accel_variance, NULL);

	if (controller->imu_record != NULL) {
		struct xrt_quat fused = XRT_QUAT_IDENTITY;
		struct xrt_vec3 angular;
		imu_fusion_get_prediction(controller->input.imu_fusion, (uint64_t)imu_sample.timestamp_ns, &fused,
		                          &angular);
		rift_imu_record_write(controller->imu_record, &controller->imu_record_lines, imu_sample.timestamp_ns,
		                      &accel, &gyro, &fused);
	}

	os_mutex_unlock(&controller->input.mutex);
}

/*!
 * The controller of @p device_type, created (and added to the HMD's devices) the first time it is asked for:
 * by its first radio message, or up front by @ref rift_radio_create_touch_controllers.
 */
static struct rift_touch_controller *
touch_controller_get_or_create(struct rift_hmd *hmd, enum rift_radio_device_type device_type)
{
	size_t touch_index = rift_radio_device_type_to_touch_index(device_type);

	struct rift_touch_controller *controller = hmd->radio_state.touch_controllers[touch_index];
	if (controller != NULL) {
		return controller;
	}

	controller = hmd->radio_state.touch_controllers[touch_index] =
	    rift_touch_controller_create(hmd, device_type, hmd->xfctx);
	if (controller == NULL) {
		HMD_ERROR(hmd, "Failed to create touch controller for device type %d", device_type);
		return NULL;
	}

	HMD_INFO(hmd, "Created touch controller for device type %d", device_type);

	os_mutex_lock(&hmd->device_mutex);
	hmd->devices[hmd->device_count++] = &controller->base;
	os_mutex_unlock(&hmd->device_mutex);

	return controller;
}

void
rift_radio_create_touch_controllers(struct rift_hmd *hmd)
{
	touch_controller_get_or_create(hmd, RIFT_RADIO_DEVICE_LEFT_TOUCH);
	touch_controller_get_or_create(hmd, RIFT_RADIO_DEVICE_RIGHT_TOUCH);
}

int
rift_radio_handle_read(struct rift_hmd *hmd)
{
	// int result;
	uint8_t buf[REPORT_MAX_SIZE];
	int length;

	// 1ms so the radio thread is ticking at 1khz for haptics.
	length = os_hid_read(hmd->radio_dev, buf, sizeof(buf), 1);

	timepoint_ns receive_ns = os_monotonic_get_ns() - RIFT_USB_LATENCY_BIAS;

	if (length < 0) {
		HMD_ERROR(hmd, "Got error reading from radio device, assuming fatal, reason %d", length);
		return length;
	}

	// non fatal, but nothing to do
	if (length == 0) {
		// HMD_TRACE(hmd, "Timed out waiting for packet from radio, packets should come in at 500hz");
		return 0;
	}

	// do nothing with the keepalive
	if (buf[0] == IN_REPORT_CV1_RADIO_KEEPALIVE) {
		HMD_TRACE(hmd, "Got radio keepalive(?)");
		return 0;
	}

	if (buf[0] != IN_REPORT_RADIO_DATA) {
		HMD_WARN(hmd, "Got radio IN report with bad ID (got %d, expected %d, size %d), ignoring...", buf[0],
		         IN_REPORT_RADIO_DATA, length);
		return 0;
	}

	if (length != IN_REPORT_RADIO_DATA_SIZE) {
		HMD_WARN(hmd, "Got radio IN report with bad size (got %d, expected %d), ignoring...", length,
		         IN_REPORT_RADIO_DATA_SIZE);
		return 0;
	}

	struct rift_radio_report radio_report;
	memcpy(&radio_report, buf + 1, sizeof(radio_report));

	for (uint32_t i = 0; i < ARRAY_SIZE(radio_report.messages); i++) {
		const struct rift_radio_report_message message = radio_report.messages[i];

		if (message.flags != 0x1c && message.flags != 0x05) {
			// HMD_TRACE(hmd, "Got message with unknown radio flags %04x. skipping", message.flags);

			continue;
		}

		switch (message.device_type) {
		case RIFT_RADIO_DEVICE_LEFT_TOUCH:
		case RIFT_RADIO_DEVICE_RIGHT_TOUCH:
		case RIFT_RADIO_DEVICE_TRACKED_OBJECT: {
			struct rift_touch_controller *controller = touch_controller_get_or_create(hmd, message.device_type);
			if (controller == NULL) {
				continue;
			}

			if (!rift_radio_read_device_serial(hmd, message.device_type, controller->base.serial,
			                                   &controller->radio_data.serial_valid)) {
				// still waiting for serial
				break;
			}

			if (!rift_radio_read_controller_calibration(hmd, controller)) {
				// still waiting for calibration
				break;
			}

			// The LED model has arrived: a controller that woke after the tracker was made joins it now.
			// Under the device mutex, which the tracker's creation holds while it adds the ready ones: both
			// paths otherwise saw "not added" at once and added the same controller twice.
			if (!controller->use_constellation) {
				os_mutex_lock(&hmd->device_mutex);
				rift_touch_controller_add_to_constellation(hmd, controller);
				os_mutex_unlock(&hmd->device_mutex);
			}

			rift_touch_controller_handle_radio_input_report(hmd, controller, message, receive_ns);

			break;
		}
		case RIFT_RADIO_DEVICE_REMOTE: {
			struct rift_remote *remote = hmd->radio_state.remote;

			if (remote == NULL) {
				remote = hmd->radio_state.remote = rift_remote_create(hmd, hmd->xfctx);

				if (remote == NULL) {
					HMD_ERROR(hmd, "Failed to create remote");
					continue;
				}

				HMD_INFO(hmd, "Created remote");

				os_mutex_lock(&hmd->device_mutex);
				hmd->devices[hmd->device_count++] = &remote->base;
				os_mutex_unlock(&hmd->device_mutex);
			}

			if (!rift_radio_read_device_serial(hmd, message.device_type, remote->base.serial,
			                                   &remote->serial_valid)) {
				// still waiting for serial
				break;
			}

			xrt_atomic_s32_store(&remote->buttons, message.remote.buttons);

			break;
		}
		}
	}

	return 0;
}

static int
rift_radio_set_touch_controller_haptics_sync(struct rift_hmd *hmd,
                                             enum rift_radio_device_type device_type,
                                             bool high_freq,
                                             uint8_t amplitude)
{
	int result;
	unsigned char buf[30] = {0};

	// radio is already busy!
	if (hmd->radio_state.current_command != RIFT_RADIO_COMMAND_NONE) {
		return -EBUSY;
	}

	if (amplitude != 0) {
		buf[high_freq ? 3 /* 320hz */ : 2 /* 160hz */] = 0xa0;

		buf[6] = amplitude;
	}

	result = rift_send_radio_data(
	    hmd, &(struct rift_radio_cmd_report){.a = 0x02, .b = 0x03, .c = (uint8_t)device_type}, buf, sizeof(buf));

	if (result < 0) {
		return result;
	}

	/*
	 * Sent, not waited for (carbonian): the answer is polled by rift_radio_handle_command on the next ticks, so
	 * the radio thread goes on reading both controllers meanwhile. Waiting here blocked it on a controller that
	 * did not answer (asleep, out of range, a flood of pulses).
	 */
	hmd->radio_state.current_command = RIFT_RADIO_COMMAND_SEND_HAPTICS;
	hmd->radio_state.haptics_device_type = device_type;

	return 0;
}

static int
rift_radio_update_touch_haptics(struct rift_hmd *hmd, enum rift_radio_device_type device_type, timepoint_ns now)
{
	int result = 0;
	size_t touch_index = rift_radio_device_type_to_touch_index(device_type);

	struct rift_touch_controller *controller = hmd->radio_state.touch_controllers[touch_index];

	if (controller == NULL || now < controller->input.haptic.backoff_until_ns) {
		return 0;
	}

	// Asleep or out of range (no IMU lately): it cannot answer, and each try would hold the radio thread.
	int64_t last_imu = __atomic_load_n(&controller->last_imu_receive_ns, __ATOMIC_RELAXED);
	if (last_imu == 0 || now - last_imu > RIFT_TOUCH_STALE_NS) {
		return 0;
	}

	// Haptic duration has elapsed, turn it off
	if (now > controller->input.haptic.end_time_ns) {
		if (controller->input.haptic.set_enabled) {
			result = rift_radio_set_touch_controller_haptics_sync(hmd, device_type, false, 0);
			if (result == 0) {
				controller->input.haptic.set_enabled = false;
				controller->input.haptic.set_amplitude = -1.0f;
			}

			return result;
		}

		// no haptic needed
		return 0;
	}

	if (controller->input.haptic.amplitude != controller->input.haptic.set_amplitude ||
	    controller->input.haptic.high_freq != controller->input.haptic.set_high_freq) {
		result = rift_radio_set_touch_controller_haptics_sync(
		    hmd, device_type, controller->input.haptic.high_freq,
		    CLAMP(controller->input.haptic.amplitude * 255.0f, 0, 255));

		if (result == 0) {
			controller->input.haptic.set_enabled = true;
			controller->input.haptic.set_amplitude = controller->input.haptic.amplitude;
			controller->input.haptic.set_high_freq = controller->input.haptic.high_freq;
		}

		return result;
	}

	return 0;
}

int
rift_radio_handle_haptics(struct rift_hmd *hmd)
{
	int result;

	timepoint_ns now = os_monotonic_get_ns();

	static const enum rift_radio_device_type to_check[] = {
	    RIFT_RADIO_DEVICE_LEFT_TOUCH,
	    RIFT_RADIO_DEVICE_RIGHT_TOUCH,
	    RIFT_RADIO_DEVICE_TRACKED_OBJECT,
	};
	for (size_t i = 0; i < ARRAY_SIZE(to_check); i++) {
		result = rift_radio_update_touch_haptics(hmd, to_check[i], now);

		// radio busy, try again later
		if (result == -EBUSY) {
			return 0;
		}

		if (result < 0) {
			/*
			 * A controller not answering a haptics command (-ETIMEDOUT) is not the radio failing: this used
			 * to be returned to the radio thread, which then ended, and both controllers froze until the
			 * service restarted (a fast stream of haptic pulses, a dart gun on automatic, hit it). Logged,
			 * and that controller gets no haptics for a moment.
			 */
			HMD_WARN(hmd, "Failed to update haptics for device type %d, reason %d", to_check[i], result);
			size_t touch_index = rift_radio_device_type_to_touch_index(to_check[i]);
			struct rift_touch_controller *c = hmd->radio_state.touch_controllers[touch_index];
			if (c != NULL) {
				c->input.haptic.backoff_until_ns = now + 100 * U_TIME_1MS_IN_NS;
			}
		}
	}

	return 0;
}

int
rift_radio_handle_command(struct rift_hmd *hmd)
{
	// No active command
	if (hmd->radio_state.current_command == RIFT_RADIO_COMMAND_NONE) {
		return 0;
	}

	int result = rift_get_radio_cmd_response(hmd, false, true);

	if (result == -EINPROGRESS) {
		// still waiting for response
		return 0;
	}

	if (result == -ETIMEDOUT) {
		switch (hmd->radio_state.current_command) {

		case RIFT_RADIO_COMMAND_READ_SERIAL:
			break; // @note this can be erroneous since the headset likes to send remote packets even when
			       //       there's no remote sometimes
		case RIFT_RADIO_COMMAND_SEND_HAPTICS: {
			// The controller did not take it: send it again later (not at once, it may be asleep).
			size_t touch_index = rift_radio_device_type_to_touch_index(hmd->radio_state.haptics_device_type);
			struct rift_touch_controller *c = hmd->radio_state.touch_controllers[touch_index];
			if (c != NULL) {
				c->input.haptic.set_amplitude = -1.0f;
				c->input.haptic.backoff_until_ns = os_monotonic_get_ns() + 100 * U_TIME_1MS_IN_NS;
			}
			break;
		}
		default:
			HMD_WARN(hmd, "Timed out waiting for radio command response %d, cancelling request",
			         hmd->radio_state.current_command);
			break;
		}

		hmd->radio_state.current_command = RIFT_RADIO_COMMAND_NONE;

		return 0;
	}

	// Unexpected error
	if (result < 0) {
		HMD_ERROR(hmd, "Unexpected error getting radio command response, reason %d", result);
		return result;
	}

	enum rift_radio_command command = hmd->radio_state.current_command;
	hmd->radio_state.current_command = RIFT_RADIO_COMMAND_NONE;

	HMD_TRACE(hmd, "Successfully received response for radio command %d", command);

	switch (command) {
	case RIFT_RADIO_COMMAND_READ_SERIAL: {
		struct rift_radio_command_data_read_serial *data = &hmd->radio_state.command_data.read_serial;

		uint8_t buf[24]; // size of data response
		result = rift_radio_read_data(hmd, (uint8_t *)&buf, sizeof(buf), false);
		if (result < 0) {
			HMD_ERROR(hmd, "Failed to read serial data from radio, reason %d", result);
			break;
		}

		const char *serial_ptr = (const char *)(buf + 5); // first 5 bytes are unknown

		(*data->serial_valid) = true;

		HMD_INFO(hmd, "Read radio serial: %s", serial_ptr);
		memcpy(data->serial, (char *)serial_ptr, SERIAL_NUMBER_LENGTH);
		data->serial[SERIAL_NUMBER_LENGTH] = 0;

		break;
	}
	case RIFT_RADIO_COMMAND_READ_FLASH: {
		struct rift_radio_command_data_read_flash *data = &hmd->radio_state.command_data.read_flash;

		result = rift_radio_read_data(hmd, data->buffer, data->length, true);
		if (result < 0) {
			HMD_ERROR(hmd, "Failed to read flash data from radio, reason %d", result);
			break;
		}

		// call user callback
		result = data->read_callback(data->user_data, data->address, data->length);
		if (result < 0) {
			HMD_ERROR(hmd, "Flash read callback returned error %d", result);
			break;
		}

		break;
	}
	default: break;
	}

	return 0;
}
