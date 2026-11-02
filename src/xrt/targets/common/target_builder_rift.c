// Copyright 2026, Beyley Cardellio
// Copyright 2026, NVIDIA CORPORATION.
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Rift prober code.
 * @author Beyley Cardellio <ep1cm1n10n123@gmail.com>
 * @ingroup xrt_iface
 */

#include "xrt/xrt_config_build.h"
#include "xrt/xrt_config_drivers.h"
#include "xrt/xrt_prober.h"
#include "xrt/xrt_frameserver.h"
#include "xrt/xrt_system.h"

#include "tracking/t_constellation.h"

#include "constellation/t_rift_blobwatch.h"
#include "constellation/t_constellation_tracker.h"

#include "util/u_debug.h"
#include "util/u_misc.h"
#include "util/u_logging.h"
#include "util/u_trace_marker.h"
#include "util/u_var.h"
#include "util/u_sink.h"
#include "util/u_builder_search.h"
#include "util/u_file.h"
#include "util/u_json.h"

#include "target_builder_helpers.h"
#include "b_system_devices.h"

#include "rift/rift_interface.h"
#include "carbonian_pointer/cp_interface.h"

#ifdef XRT_BUILD_DRIVER_RIFT_SENSOR
#include "rift_sensor/rift_sensor_interface.h"
#endif

#ifdef XRT_BUILD_DRIVER_PSSENSE
#include "pssense/pssense_interface.h"
#endif

#ifdef XRT_BUILD_DRIVER_CONTACTGLOVE
#include "contactglove/contactglove_interface.h"
#endif


/*
 *
 * Internal structures
 *
 */

struct rift_builder
{
	struct t_builder base;

	enum u_logging_level log_level;

	struct rift_hmd *hmd;
	struct t_timing_event_source *timing_event_source;

#ifdef XRT_BUILD_DRIVER_RIFT_SENSOR
	struct rift_sensor_context *sensor_context;
	struct rift_sensor **sensors;
	size_t num_sensors;

	struct t_blobwatch **blobwatches;
	struct u_sink_debug *blobwatch_debug_sinks;

	struct t_constellation_tracker *constellation_tracker;

	//! The serial of each camera of the tracker's mosaic, in mosaic order: keys the saved sensor poses.
	const char *camera_serials[XRT_TRACKING_MAX_CAMS];
	size_t num_camera_serials;

	//! One per streaming sensor, between its frame server and the tracker: closed while no session tracks.
	struct u_sink_gate **tracking_gates;
	size_t num_tracking_gates;
#endif

#ifdef XRT_BUILD_DRIVER_PSSENSE
	struct xrt_device *pssense_left;
	struct xrt_device *pssense_right;
#endif
};

static struct rift_builder *
rift_builder(struct xrt_builder *xb)
{
	return (struct rift_builder *)xb;
}

/*
 *
 * Misc stuff.
 *
 */

#ifdef XRT_BUILD_DRIVER_OHMD
#define DEFAULT_ENABLE false
#else
#define DEFAULT_ENABLE true
#endif

DEBUG_GET_ONCE_LOG_OPTION(rift_log, "RIFT_LOG", U_LOGGING_WARN)
DEBUG_GET_ONCE_BOOL_OPTION(rift_prober_enable, "RIFT_PROBER_ENABLE", DEFAULT_ENABLE)
DEBUG_GET_ONCE_BOOL_OPTION(rift_prober_constellation_tracking, "RIFT_PROBER_CONSTELLATION_TRACKING", false)
DEBUG_GET_ONCE_BOOL_OPTION(rift_prober_tracking_on_demand, "RIFT_PROBER_TRACKING_ON_DEMAND", false)
// With tracking on demand, frames per second each sensor still gives the tracker while no session runs (the IMU too):
// it keeps the headset, so a session starts with it tracked. 0: none (idle costs nothing).
DEBUG_GET_ONCE_NUM_OPTION(rift_idle_tracking_hz, "RIFT_IDLE_TRACKING_HZ", 5)

#undef DEFAULT_ENABLE

#define RIFT_ERROR(p, ...) U_LOG_IFL_E(p->log_level, __VA_ARGS__)
#define RIFT_WARN(p, ...) U_LOG_IFL_W(p->log_level, __VA_ARGS__)
#define RIFT_INFO(p, ...) U_LOG_IFL_I(p->log_level, __VA_ARGS__)
#define RIFT_DEBUG(p, ...) U_LOG_IFL_D(p->log_level, __VA_ARGS__)

static const char *driver_list[] = {
    "rift",
#ifdef XRT_BUILD_DRIVER_PSSENSE
    "pssense",
#endif
#ifdef XRT_BUILD_DRIVER_CONTACTGLOVE
    "contactglove",
#endif
};

static bool
rift_is_oculus(struct xrt_prober *xp, struct xrt_prober_device *dev)
{
	unsigned char manufacturer[128] = {0};
	int result = xrt_prober_get_string_descriptor(xp, dev, XRT_PROBER_STRING_MANUFACTURER, manufacturer,
	                                              sizeof(manufacturer));
	if (result < 0) {
		return false;
	}

	// Some non-oculus devices (VR-Tek HMDs) reuse the same USB IDs as the oculus headsets, so we should check the
	// manufacturer
	if (strncmp((const char *)manufacturer, "Oculus VR, Inc.", sizeof(manufacturer)) != 0) {
		return false;
	}

	return true;
}

/*
 *
 * Member functions.
 *
 */

static xrt_result_t
rift_estimate_system(struct xrt_builder *xb,
                     cJSON *config,
                     struct xrt_prober *xp,
                     struct xrt_builder_estimate *estimate)
{
	struct rift_builder *rb = rift_builder(xb);

	struct xrt_prober_device **xpdevs = NULL;
	size_t xpdev_count = 0;
	xrt_result_t xret = XRT_SUCCESS;

	U_ZERO(estimate);

	if (!debug_get_bool_option_rift_prober_enable()) {
		return XRT_SUCCESS;
	}

	xret = xrt_prober_lock_list(xp, &xpdevs, &xpdev_count);
	U_LOG_CHK_AND_RET(rb->log_level, xret, "xrt_prober_lock_list");

	struct xrt_prober_device *dev =
	    u_builder_find_prober_device(xpdevs, xpdev_count, OCULUS_VR_VID, OCULUS_CV1_PID, XRT_BUS_TYPE_USB);
	if (dev != NULL && rift_is_oculus(xp, dev)) {
		estimate->certain.head = true;

		// We *might* have controllers
		estimate->maybe.left = true;
		estimate->maybe.right = true;

		// We *might* have a tracker and a remote
		estimate->maybe.extra_device_count = 2;
	}

	dev = u_builder_find_prober_device(xpdevs, xpdev_count, OCULUS_VR_VID, OCULUS_DK2_PID, XRT_BUS_TYPE_USB);
	if (dev != NULL && rift_is_oculus(xp, dev)) {
		estimate->certain.head = true;
	}

#ifdef XRT_BUILD_DRIVER_PSSENSE
	struct xrt_prober_device *dev_controller_left =
	    u_builder_find_prober_device(xpdevs, xpdev_count, PSSENSE_VID, PSSENSE_PID_LEFT, XRT_BUS_TYPE_ANY);
	if (dev_controller_left != NULL) {
		estimate->certain.left = true;
	}

	struct xrt_prober_device *dev_controller_right =
	    u_builder_find_prober_device(xpdevs, xpdev_count, PSSENSE_VID, PSSENSE_PID_RIGHT, XRT_BUS_TYPE_ANY);
	if (dev_controller_right != NULL) {
		estimate->certain.right = true;
	}
#endif

#ifdef XRT_BUILD_DRIVER_CONTACTGLOVE
	dev = u_builder_find_prober_device(xpdevs, xpdev_count, CONTACTGLOVE2_VID, CONTACTGLOVE2_PID, XRT_BUS_TYPE_USB);
	// All dongles can create two hand devices
	if (dev != NULL) {
		estimate->certain.left = true;
		estimate->certain.right = true;
	}
#endif

	RIFT_DEBUG(rb, "Rift builder estimate: head %d, left %d, right %d, extra %d", estimate->certain.head,
	           estimate->maybe.left, estimate->maybe.right, estimate->maybe.extra_device_count);

	xret = xrt_prober_unlock_list(xp, &xpdevs);
	U_LOG_CHK_AND_RET(rb->log_level, xret, "xrt_prober_unlock_list");

	return xret;
}

void
rift_open_pssense(struct rift_builder *rb,
                  struct xrt_frame_context *xfctx,
                  struct xrt_system_devices *xsysd,
                  struct xrt_prober *xp,
                  struct xrt_prober_device **xpdevs,
                  size_t xpdev_count,
                  struct t_builder_options *tbo)
{
#ifdef XRT_BUILD_DRIVER_PSSENSE
	struct xrt_prober_device *left_xpdev = u_builder_find_prober_device( //
	    xpdevs,                                                          //
	    xpdev_count,                                                     //
	    PSSENSE_VID,                                                     //
	    PSSENSE_PID_LEFT,                                                //
	    XRT_BUS_TYPE_ANY);

	if (left_xpdev != NULL) {
		struct t_timing_event_sink *timing_sink;
		struct xrt_device *left_xdev = pssense_create(xp, left_xpdev, xfctx, &timing_sink);
		if (left_xdev == NULL) {
			RIFT_ERROR(rb, "PS Sense left controller device creation failed.");
		} else {
			xsysd->static_xdevs[xsysd->static_xdev_count++] = left_xdev;
			tbo->left = left_xdev;

			if (rb->timing_event_source != NULL) {
				t_timing_event_source_add_sink(rb->timing_event_source, timing_sink);
			}

			rb->pssense_left = left_xdev;
		}
	}

	struct xrt_prober_device *right_xpdev = u_builder_find_prober_device( //
	    xpdevs,                                                           //
	    xpdev_count,                                                      //
	    PSSENSE_VID,                                                      //
	    PSSENSE_PID_RIGHT,                                                //
	    XRT_BUS_TYPE_ANY);

	if (right_xpdev != NULL) {
		struct t_timing_event_sink *timing_sink;
		struct xrt_device *right_xdev = pssense_create(xp, right_xpdev, xfctx, &timing_sink);
		if (right_xdev == NULL) {
			RIFT_ERROR(rb, "PS Sense right controller device creation failed.");
		} else {
			xsysd->static_xdevs[xsysd->static_xdev_count++] = right_xdev;
			tbo->right = right_xdev;

			if (rb->timing_event_source != NULL) {
				t_timing_event_source_add_sink(rb->timing_event_source, timing_sink);
			}

			rb->pssense_right = right_xdev;
		}
	}
#endif
}

void
rift_open_contactglove(struct rift_builder *rb,
                       struct xrt_system_devices *xsysd,
                       struct xrt_prober *xp,
                       struct xrt_prober_device **xpdevs,
                       size_t xpdev_count,
                       struct t_builder_options *tbo)
{
#ifdef XRT_BUILD_DRIVER_CONTACTGLOVE
	xrt_result_t ret;

	struct xrt_prober_device *dongle_xpdev = u_builder_find_prober_device( //
	    xpdevs,                                                            //
	    xpdev_count,                                                       //
	    CONTACTGLOVE2_VID,                                                 //
	    CONTACTGLOVE2_PID,                                                 //
	    XRT_BUS_TYPE_USB);

	if (dongle_xpdev == NULL) {
		return;
	}

	unsigned char serial_number[64] = {0};
	ret = xrt_prober_get_string_descriptor(xp, dongle_xpdev, XRT_PROBER_STRING_SERIAL_NUMBER, serial_number,
	                                       sizeof(serial_number));
	if (ret < 0) {
		RIFT_WARN(rb, "Failed to get ContactGlove dongle serial number with code %d. Setting default.", ret);
		snprintf((char *)serial_number, sizeof(serial_number), "contactglove_serial");
	}

	struct os_serial_device *contactglove_dongle_serial;
	ret = xrt_prober_open_serial_device(xp, dongle_xpdev, &CONTACTGLOVE2_SERIAL_PARAMETERS,
	                                    &contactglove_dongle_serial);
	if (ret == 0) {
		struct contactglove_dongle *dongle;

		ret = contactglove_create(CONTACTGLOVE_TYPE_CONTACTGLOVE2, (char *)serial_number,
		                          contactglove_dongle_serial, &dongle,
		                          xsysd->static_xdevs + xsysd->static_xdev_count);

		if (ret > 0) {
			xsysd->static_xdev_count += ret;

			// Fill in the devices into the static xdev array.
			tbo->left = xsysd->static_xdevs[xsysd->static_xdev_count - 2];
			tbo->right = xsysd->static_xdevs[xsysd->static_xdev_count - 1];

			// Set the hand tracking roles to the gloves
			tbo->hand_tracking.unobstructed.left = tbo->left;
			tbo->hand_tracking.unobstructed.right = tbo->right;
			RIFT_DEBUG(rb, "Created ContactGlove devices for serial number %s", serial_number);
		} else {
			RIFT_ERROR(rb, "Failed to create ContactGlove devices with code %d.", ret);
			os_serial_destroy(contactglove_dongle_serial);
		}
	} else {
		RIFT_ERROR(rb, "Failed to open ContactGlove dongle serial device with code %d.", ret);
	}
#endif
}

static void
add_devices_to_constellation_tracker(struct rift_builder *rb)
{
	int ret = rift_add_to_constellation_tracker(rb->hmd, rb->constellation_tracker);
	if (ret != 0) {
		RIFT_ERROR(rb, "Failed to add Rift HMD to constellation tracker with code %d", ret);
	}

#ifdef XRT_BUILD_DRIVER_PSSENSE
	if (rb->pssense_left != NULL) {
		ret = pssense_add_to_constellation_tracker(rb->pssense_left, rb->constellation_tracker);
		if (ret != 0) {
			RIFT_ERROR(rb, "Failed to add PS Sense left controller to constellation tracker with code %d",
			           ret);
		}
	}

	if (rb->pssense_right != NULL) {
		ret = pssense_add_to_constellation_tracker(rb->pssense_right, rb->constellation_tracker);
		if (ret != 0) {
			RIFT_ERROR(rb, "Failed to add PS Sense right controller to constellation tracker with code %d",
			           ret);
		}
	}
#endif
}

#ifdef XRT_BUILD_DRIVER_RIFT_SENSOR
/*
 * The sensors' poses, saved after a sensor (rig) calibration and given back as concrete poses at the next start:
 * the sensors stay where they are, so the ~3000 samples of the headset moving in view are needed once, not at
 * every start. ~/.config/monado/rift/sensor_poses.json, the poses keyed by each sensor's USB serial; used only when
 * every sensor of the mosaic is in it (one origin for all), otherwise the calibration runs as before. Delete the
 * file after moving a sensor.
 */
#define RIFT_SENSOR_POSES_FILE "sensor_poses.json"

static bool
rift_load_sensor_poses(struct rift_builder *rb, struct t_constellation_tracker_camera_mosaic *mosaic)
{
	FILE *f = u_file_open_file_in_config_dir_subpath("rift", RIFT_SENSOR_POSES_FILE, "r");
	if (f == NULL) {
		return false;
	}
	char buf[8192];
	size_t n = fread(buf, 1, sizeof(buf) - 1, f);
	fclose(f);
	buf[n] = '\0';

	cJSON *root = cJSON_Parse(buf);
	const cJSON *cams = root ? u_json_get(root, "cameras") : NULL;
	struct xrt_pose poses[XRT_TRACKING_MAX_CAMS];
	bool found_all = cams != NULL && cJSON_IsArray(cams) && mosaic->num_cameras > 0;

	for (size_t c = 0; found_all && c < mosaic->num_cameras; c++) {
		bool found = false;
		const cJSON *cam = NULL;
		cJSON_ArrayForEach(cam, cams)
		{
			char serial[64] = {0};
			const cJSON *p = u_json_get(cam, "position");
			const cJSON *o = u_json_get(cam, "orientation");
			if (!u_json_get_string_into_array(u_json_get(cam, "serial"), serial, sizeof(serial)) ||
			    strcmp(serial, rb->camera_serials[c]) != 0 || p == NULL || o == NULL ||
			    cJSON_GetArraySize(p) != 3 || cJSON_GetArraySize(o) != 4) {
				continue;
			}
			poses[c] = (struct xrt_pose){
			    .orientation = {(float)cJSON_GetArrayItem(o, 0)->valuedouble,
			                    (float)cJSON_GetArrayItem(o, 1)->valuedouble,
			                    (float)cJSON_GetArrayItem(o, 2)->valuedouble,
			                    (float)cJSON_GetArrayItem(o, 3)->valuedouble},
			    .position = {(float)cJSON_GetArrayItem(p, 0)->valuedouble,
			                 (float)cJSON_GetArrayItem(p, 1)->valuedouble,
			                 (float)cJSON_GetArrayItem(p, 2)->valuedouble},
			};
			found = true;
			break;
		}
		found_all = found_all && found && rb->camera_serials[c][0] != '\0';
	}
	cJSON_Delete(root);

	if (!found_all) {
		RIFT_INFO(rb, "Saved sensor poses do not cover every sensor: calibrating");
		return false;
	}
	for (size_t c = 0; c < mosaic->num_cameras; c++) {
		mosaic->cameras[c].pose_in_origin = poses[c];
		mosaic->cameras[c].has_concrete_pose = true;
	}
	RIFT_INFO(rb, "Sensor poses loaded for %zu sensors: no calibration needed", mosaic->num_cameras);
	return true;
}

//! The tracker's calibrated callback: every camera's pose, keyed by serial, into the file.
static void
rift_save_sensor_poses(void *data)
{
	struct rift_builder *rb = (struct rift_builder *)data;

	cJSON *root = cJSON_CreateObject();
	cJSON_AddNumberToObject(root, "version", 1);
	cJSON *cams = cJSON_AddArrayToObject(root, "cameras");
	for (size_t c = 0; c < rb->num_camera_serials; c++) {
		struct xrt_pose pose;
		bool concrete = false;
		if (t_constellation_tracker_get_camera_pose(rb->constellation_tracker, 0, c, &pose, &concrete) < 0 ||
		    !concrete || rb->camera_serials[c][0] == '\0') {
			RIFT_WARN(rb, "Sensor %zu has no calibrated pose or serial: poses not saved", c);
			cJSON_Delete(root);
			return;
		}
		cJSON *cam = cJSON_CreateObject();
		cJSON_AddStringToObject(cam, "serial", rb->camera_serials[c]);
		const double p[3] = {pose.position.x, pose.position.y, pose.position.z};
		const double o[4] = {pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w};
		cJSON_AddItemToObject(cam, "position", cJSON_CreateDoubleArray(p, 3));
		cJSON_AddItemToObject(cam, "orientation", cJSON_CreateDoubleArray(o, 4));
		cJSON_AddItemToArray(cams, cam);
	}

	char *text = cJSON_Print(root);
	cJSON_Delete(root);
	FILE *f = u_file_open_file_in_config_dir_subpath("rift", RIFT_SENSOR_POSES_FILE, "w");
	if (f == NULL || text == NULL) {
		RIFT_WARN(rb, "Could not write ~/.config/monado/rift/" RIFT_SENSOR_POSES_FILE);
	} else {
		fputs(text, f);
		RIFT_INFO(rb, "Sensor poses saved: the next start skips the calibration");
	}
	if (f != NULL) {
		fclose(f);
	}
	cJSON_free(text);
}
#endif

#ifdef XRT_BUILD_DRIVER_RIFT_SENSOR
/*!
 * XRT_DEVICE_FEATURE_OPTICAL_TRACKING going into use (a session runs) or out of it (none does): with
 * RIFT_PROBER_TRACKING_ON_DEMAND the sensors' frames reach the blob detection and the constellation tracker only
 * while it is in use, so an idle service costs next to nothing. The sensors keep streaming (stopping them would
 * free frames still held downstream).
 */
static xrt_result_t
rift_optical_tracking_in_use(void *data, enum xrt_device_feature_type type, bool in_use)
{
	struct rift_builder *rb = (struct rift_builder *)data;

	// The IMU samples first on resume, the frames first on idle: the tracker never gets frames without IMU. With an
	// idle watch (RIFT_IDLE_TRACKING_HZ) the IMU keeps going and a few frames a second pass the closed gates.
	const bool watch = debug_get_num_option_rift_idle_tracking_hz() > 0;
	if ((in_use || watch) && rb->hmd != NULL) {
		rift_set_optical_tracking_in_use(rb->hmd, true);
	}
	for (size_t i = 0; i < rb->num_tracking_gates; i++) {
		u_sink_gate_set_open(rb->tracking_gates[i], in_use);
	}
	if (!in_use && !watch && rb->hmd != NULL) {
		rift_set_optical_tracking_in_use(rb->hmd, false);
	}
	RIFT_INFO(rb, "Optical tracking %s (%zu sensors)",
	          in_use ? "on: a session runs" : watch ? "watching: no session, a few frames a second" : "idle: no session",
	          rb->num_tracking_gates);

	return XRT_SUCCESS;
}
#endif

static xrt_result_t
rift_open_system_impl(struct xrt_builder *xb,
                      cJSON *config,
                      struct xrt_prober *xp,
                      struct xrt_tracking_origin *origin,
                      struct xrt_system_devices *xsysd,
                      struct xrt_frame_context *xfctx,
                      struct t_builder_options *tbo)
{
	struct rift_builder *rb = rift_builder(xb);

	struct xrt_prober_device **xpdevs = NULL;
	size_t xpdev_count = 0;
	xrt_result_t xret = XRT_SUCCESS;
	int ret;
	(void)ret; // Avoid unused variable warning when sensors are disabled.

	DRV_TRACE_MARKER();

	xret = xrt_prober_lock_list(xp, &xpdevs, &xpdev_count);
	if (xret != XRT_SUCCESS) {
		goto unlock_and_fail;
	}

	enum rift_variant variant = RIFT_VARIANT_CV1;

	struct xrt_prober_device *head_xpdev =
	    u_builder_find_prober_device(xpdevs, xpdev_count, OCULUS_VR_VID, OCULUS_CV1_PID, XRT_BUS_TYPE_USB);

	// If there's no CV1, search for a DK2
	if (head_xpdev == NULL) {
		head_xpdev =
		    u_builder_find_prober_device(xpdevs, xpdev_count, OCULUS_VR_VID, OCULUS_DK2_PID, XRT_BUS_TYPE_USB);

		if (head_xpdev != NULL) {
			variant = RIFT_VARIANT_DK2;
		}
	}

	if (head_xpdev != NULL && rift_is_oculus(xp, head_xpdev)) {
		unsigned char serial_number[21] = {0};
		int result = xrt_prober_get_string_descriptor(xp, head_xpdev, XRT_PROBER_STRING_SERIAL_NUMBER,
		                                              serial_number, sizeof(serial_number));
		if (result < 0) {
			return -1;
		}

		struct os_hid_device *hmd_hid_dev = NULL;
		result = xrt_prober_open_hid_interface(xp, head_xpdev, 0, &hmd_hid_dev);
		if (result != 0) {
			return -1;
		}

		struct os_hid_device *radio_hid_dev = NULL;
		if (variant == RIFT_VARIANT_CV1) {
			result = xrt_prober_open_hid_interface(xp, head_xpdev, 1, &radio_hid_dev);
			if (result != 0) {
				return -1;
			}
		}

		struct xrt_device *xdevs[XRT_SYSTEM_MAX_DEVICES] = {0};
		int created_devices = rift_devices_create( //
		    hmd_hid_dev,                           //
		    radio_hid_dev,                         //
		    variant,                               //
		    (char *)serial_number,                 //
		    xfctx,                                 //
		    &rb->hmd,                              //
		    xdevs);                                //
		if (rb->hmd == NULL) {
			RIFT_ERROR(rb, "Rift HMD device creation failed");
			goto unlock_and_fail;
		}

		if (created_devices < 0) {
			RIFT_ERROR(rb, "Rift HMD device creation failed with code %d", created_devices);
			goto unlock_and_fail;
		}

		rb->timing_event_source = rift_hmd_get_timing_event_source(rb->hmd);

		// Just clamp instead of overflowing the buffer
		if (created_devices + (int)xsysd->static_xdev_count > XRT_SYSTEM_MAX_DEVICES) {
			created_devices = XRT_SYSTEM_MAX_DEVICES - (int)xsysd->static_xdev_count;
		}

		memcpy(xsysd->static_xdevs + xsysd->static_xdev_count, xdevs,
		       sizeof(struct xrt_device *) * created_devices);
		xsysd->static_xdev_count += (size_t)created_devices;

		for (int i = 0; i < created_devices; i++) {
			struct xrt_device *xdev = xdevs[i];
			switch (xdev->device_type) {
			case XRT_DEVICE_TYPE_HMD: tbo->head = xdev; break;
			case XRT_DEVICE_TYPE_LEFT_HAND_CONTROLLER: tbo->left = xdev; break;
			case XRT_DEVICE_TYPE_RIGHT_HAND_CONTROLLER: tbo->right = xdev; break;
			case XRT_DEVICE_TYPE_GAMEPAD: tbo->gamepad = xdev; break;
			default: break;
			}
		}
	}

	rift_open_pssense(rb, xfctx, xsysd, xp, xpdevs, xpdev_count, tbo);
	rift_open_contactglove(rb, xsysd, xp, xpdevs, xpdev_count, tbo);

	xret = xrt_prober_unlock_list(xp, &xpdevs);
	if (xret != XRT_SUCCESS) {
		goto fail;
	}

#ifdef XRT_BUILD_DRIVER_RIFT_SENSOR
	ret = rift_sensor_context_create(&rb->sensor_context, xfctx);
	if (ret != 0) {
		RIFT_WARN(rb, "Rift sensor context creation failed with code %d", ret);
	}

	uint32_t sensor_count = 0;
	bool have_applicable_sensor = false;
	if (rb->sensor_context) {
		ret = rift_sensor_context_get_sensors(rb->sensor_context, &rb->sensors, &sensor_count);
		if (ret < 0) {
			RIFT_WARN(rb, "Rift sensor context get sensors failed with code: %u", sensor_count);
		}

		// See if any sensors are applicable
		for (uint32_t i = 0; i < sensor_count; i++) {
			struct rift_sensor *sensor = rb->sensors[i];
			enum rift_variant sensor_variant = rift_sensor_get_variant(sensor);
			if (sensor_variant != variant) {
				continue;
			}

			have_applicable_sensor = true;
			break;
		}
	}

	uint8_t radio_id[5] = {0};
	if (rb->hmd) {
		rift_get_radio_id(rb->hmd, radio_id);
	}

	// Only do constellation tracking if we have applicable sensors.
	if (have_applicable_sensor && debug_get_bool_option_rift_prober_constellation_tracking()) {
		ret = rift_sensor_context_start(rb->sensor_context);
		if (ret != 0) {
			RIFT_WARN(rb, "Rift sensor context start failed with code %d", ret);
		}

		rb->blobwatches = U_TYPED_ARRAY_CALLOC(struct t_blobwatch *, sensor_count);
		rb->tracking_gates = U_TYPED_ARRAY_CALLOC(struct u_sink_gate *, sensor_count);
		const bool on_demand = debug_get_bool_option_rift_prober_tracking_on_demand();
		rb->blobwatch_debug_sinks = U_TYPED_ARRAY_CALLOC(struct u_sink_debug, sensor_count);

		struct t_constellation_tracker_params constellation_tracker_params = {
		    .flags = T_CONSTELLATION_TRACKER_FLAGS_NONE,
		    .num_mosaics = 1,
		};

		struct t_constellation_tracker_camera_mosaic *mosaic = &constellation_tracker_params.mosaics[0];

		for (uint32_t i = 0; i < sensor_count && i < XRT_TRACKING_MAX_CAMS; i++) {
			struct rift_sensor *sensor = rb->sensors[i];

			enum rift_variant sensor_variant = rift_sensor_get_variant(sensor);
			if (sensor_variant != variant) {
				continue;
			}

			struct t_camera_calibration calibration;
			rift_sensor_get_calibration(sensor, &calibration);

			rb->camera_serials[mosaic->num_cameras] = rift_sensor_get_serial(sensor);
			mosaic->cameras[mosaic->num_cameras++] = (struct t_constellation_tracker_camera){
			    .calibration = calibration,
			    .has_concrete_pose = false,
			    .pose_in_origin = XRT_POSE_IDENTITY,
			};
			rb->num_camera_serials = mosaic->num_cameras;

			RIFT_DEBUG(rb, "Rift sensor %u added to constellation tracker at index %zu", i,
			           mosaic->num_cameras - 1);
		}

		// Sensors calibrated before keep their poses; otherwise the tracker calibrates and we save the result.
		if (!rift_load_sensor_poses(rb, mosaic)) {
			constellation_tracker_params.calibrated_callback = rift_save_sensor_poses;
			constellation_tracker_params.calibrated_callback_data = rb;
		}

		ret = t_constellation_tracker_create(xfctx, &constellation_tracker_params, &rb->constellation_tracker);
		if (ret != 0) {
			RIFT_ERROR(rb, "Failed to create Rift constellation tracker with code %d", ret);
			goto unlock_and_fail;
		}

		add_devices_to_constellation_tracker(rb);

		for (uint32_t i = 0; i < sensor_count && rb->num_sensors < mosaic->num_cameras; i++) {
			struct rift_sensor *sensor = rb->sensors[i];

			enum rift_variant sensor_variant = rift_sensor_get_variant(sensor);
			if (sensor_variant != variant) {
				continue;
			}

			rift_sensor_setup_frame_timestamp_callback(sensor, rb->hmd);

			struct u_sink_debug *debug_sink = &rb->blobwatch_debug_sinks[rb->num_sensors];
			struct t_blobwatch **blobwatch = &rb->blobwatches[rb->num_sensors];

			u_sink_debug_init(debug_sink);

			struct t_blob_sink *blob_sink = mosaic->cameras[rb->num_sensors].blob_sink;
			u_sink_blob_visualizer_create(xfctx, blob_sink, debug_sink, RIFT_SENSOR_WIDTH,
			                              RIFT_SENSOR_HEIGHT, &blob_sink);

			struct xrt_frame_sink *frame_sink;
			struct t_rift_blobwatch_params params = {
			    .pixel_threshold = variant == RIFT_VARIANT_CV1 ? RIFT_BLOBWATCH_PIXEL_THRESHOLD_CV1
			                                                   : RIFT_BLOBWATCH_PIXEL_THRESHOLD_DK2,
			    .blob_required_threshold = RIFT_BLOBWATCH_BLOB_REQUIRED_THRESHOLD,
			    .max_match_dist = RIFT_BLOBWATCH_DEFAULT_MAX_MATCH_DIST,
			    .max_blob_width = RIFT_BLOBWATCH_DEFAULT_MAX_BLOB_WIDTH,
			    .camera_calibration = {0},
			};
			rift_sensor_get_calibration(sensor, &params.camera_calibration);

			ret = t_rift_blobwatch_create(&params, xfctx, blob_sink, &frame_sink, blobwatch);
			if (ret != 0) {
				RIFT_WARN(rb, "Failed to create Rift blobwatch for sensor %u with code %d", i, ret);
				continue;
			}

#ifdef XRT_FEATURE_RERUN
			t_rift_blobwatch_set_rerun_data(*blobwatch, rb->constellation_tracker, 0, rb->num_sensors);
#endif

			u_sink_create_format_converter(xfctx, XRT_FORMAT_L8, frame_sink, &frame_sink);

			if (!u_sink_simple_queue_create(xfctx, frame_sink, &frame_sink)) {
				RIFT_WARN(rb, "Failed to create Rift blobwatch queue for sensor %u", i);
				continue;
			}

			// Frames reach the queue only while tracking is in use (always, without on demand).
			u_sink_gate_create(xfctx, frame_sink, !on_demand, &rb->tracking_gates[rb->num_tracking_gates],
			                   &frame_sink);
			rb->num_tracking_gates++;

			struct xrt_fs *fs = rift_sensor_get_frame_server(sensor);

			xret = xrt_fs_stream_start(fs, frame_sink, XRT_FS_CAPTURE_TYPE_TRACKING, 0);
			if (xret != XRT_SUCCESS) {
				RIFT_WARN(rb, "Failed to start Rift sensor frame server stream for sensor %u, got %d",
				          i, xret);
				continue;
			}

			u_var_add_sink_debug(rb, debug_sink, "Sensor Blobwatch");
			RIFT_DEBUG(rb, "Rift sensor %u initialized and streaming at index %zu", i, rb->num_sensors);

			// Mark that we've added another sensor
			rb->num_sensors++;

			// @note radio_id may be null on DK2, but DK2 doesn't use the radio ID so this is fine.
			ret = rift_sensor_enable_exposure_sync(rb->sensor_context, sensor, radio_id);
			if (ret != 0) {
				RIFT_WARN(rb, "Rift sensor context exposure sync enable failed with code %d", ret);
			}
		}

		if (on_demand && rb->num_tracking_gates > 0) {
			struct b_system_devices_static *bsysds = b_system_devices_static(xsysd);
			bsysds->feature_callback = rift_optical_tracking_in_use;
			bsysds->feature_callback_data = rb;
			int64_t hz = debug_get_num_option_rift_idle_tracking_hz();
			for (size_t i = 0; i < rb->num_tracking_gates; i++) {
				u_sink_gate_set_closed_interval(rb->tracking_gates[i], hz > 0 ? U_TIME_1S_IN_NS / hz : 0);
			}
			if (rb->hmd != NULL) {
				rift_set_optical_tracking_in_use(rb->hmd, hz > 0);
			}
			if (hz > 0) {
				RIFT_INFO(rb, "Optical tracking on demand: %d frames a second until a session runs", (int)hz);
			} else {
				RIFT_INFO(rb, "Optical tracking on demand: idle until a session runs");
			}
		}
	}
#endif

	// The desktop's mouse as the gaze for apps (XR_EXT_eye_gaze_interaction), CARBONIAN_GAZE: mouse, head, off. Made
	// last: it shares the head's tracking origin, which the constellation tracker has replaced by now.
	if (tbo->head != NULL && tbo->eyes == NULL && xsysd->static_xdev_count < ARRAY_SIZE(xsysd->static_xdevs)) {
		struct xrt_device *gaze = carbonian_pointer_create(tbo->head);
		if (gaze != NULL) {
			xsysd->static_xdevs[xsysd->static_xdev_count++] = gaze;
			tbo->eyes = gaze;
		}
	}

	return XRT_SUCCESS;

unlock_and_fail:
	xret = xrt_prober_unlock_list(xp, &xpdevs);
	if (xret != XRT_SUCCESS) {
		return xret;
	}

	/* Fallthrough */
fail:
	return XRT_ERROR_DEVICE_CREATION_FAILED;
}

static void
rift_destroy(struct xrt_builder *xb)
{
	struct rift_builder *rb = rift_builder(xb);

#ifdef XRT_BUILD_DRIVER_RIFT_SENSOR
	if (rb->sensors) {
		free(rb->sensors);
	}

	if (rb->blobwatch_debug_sinks) {
		for (size_t i = 0; i < rb->num_sensors; i++) {
			u_sink_debug_destroy(&rb->blobwatch_debug_sinks[i]);
		}

		free(rb->blobwatch_debug_sinks);
		rb->blobwatch_debug_sinks = NULL;
	}

	// The gates themselves are frame nodes, destroyed with the frame context.
	free(rb->tracking_gates);
	rb->tracking_gates = NULL;

	if (rb->blobwatches) {
		// @note The blobwatches are freed when their frame nodes are destroyed, so we don't need to destroy
		// them here, just free the array.

		free(rb->blobwatches);
		rb->blobwatches = NULL;
	}
#endif

	u_var_remove_root(rb);

	free(xb);
}


/*
 *
 * 'Exported' functions.
 *
 */

struct xrt_builder *
rift_builder_create(void)
{
	struct rift_builder *rb = U_TYPED_CALLOC(struct rift_builder);

	rb->log_level = debug_get_log_option_rift_log();

	// xrt_builder fields.
	rb->base.base.estimate_system = rift_estimate_system;
	rb->base.base.open_system = t_builder_open_system_static_roles;
	rb->base.base.destroy = rift_destroy;
	rb->base.base.identifier = "rift";
	rb->base.base.name = "Oculus Rift";
	rb->base.base.driver_identifiers = driver_list;
	rb->base.base.driver_identifier_count = ARRAY_SIZE(driver_list);

	// t_builder fields.
	rb->base.open_system_static_roles = rift_open_system_impl;

	u_var_add_root(rb, "Rift Builder", false);
	u_var_add_log_level(rb, &rb->log_level, "Log Level");

	return &rb->base.base;
}
