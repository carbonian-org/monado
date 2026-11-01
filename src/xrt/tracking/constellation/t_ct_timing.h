// Copyright 2026, Carbonian
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Stage timings of the constellation tracking pipeline (CONSTELLATION_TRACKER_TIMING=1): how long
 *         each stage takes and how old a camera frame is when it reaches each one, summarised in the log
 *         every 5 s (p50, p99, max, in milliseconds).
 * @ingroup tracking
 */

#pragma once

#include "os/os_threading.h"
#include "os/os_time.h"
#include "util/u_debug.h"
#include "util/u_logging.h"

#include <pthread.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#ifdef __cplusplus
extern "C" {
#endif

enum ct_timing_stage
{
	CT_TIMING_BLOBWATCH,        //!< blob detection on one frame
	CT_TIMING_FRAME_AGE_BLOBS,  //!< frame age (now - exposure) when its blobs are ready
	CT_TIMING_FAST,             //!< the fast thread on one sample
	CT_TIMING_SLOW,             //!< the slow thread (full search) on one sample
	CT_TIMING_FRAME_AGE_POSE,   //!< frame age when a pose from it reaches the fusion
	CT_TIMING_FUSION_SOLVE,     //!< one sensor fusion solve (Ceres)
	CT_TIMING_COUNT,
};

#define CT_TIMING_BUCKETS 400 //!< 0.25 ms buckets: 0-100 ms, the last one is "100 ms or more"

struct ct_timing
{
	struct os_mutex mutex;
	bool on;
	int64_t window_start_ns;
	uint32_t hist[CT_TIMING_COUNT][CT_TIMING_BUCKETS];
	uint32_t count[CT_TIMING_COUNT];
	double max_ms[CT_TIMING_COUNT];
};

static struct ct_timing ct_timing_state;

static inline void
ct_timing_init(void)
{
	os_mutex_init(&ct_timing_state.mutex);
	ct_timing_state.on = debug_get_bool_option("CONSTELLATION_TRACKER_TIMING", false);
	ct_timing_state.window_start_ns = os_monotonic_get_ns();
}

static inline struct ct_timing *
ct_timing_get(void)
{
	static pthread_once_t once = PTHREAD_ONCE_INIT;
	pthread_once(&once, ct_timing_init);
	return &ct_timing_state;
}

static inline double
ct_timing_percentile(const uint32_t *hist, uint32_t count, double p)
{
	uint32_t want = (uint32_t)(p * count);
	uint32_t seen = 0;
	for (int i = 0; i < CT_TIMING_BUCKETS; i++) {
		seen += hist[i];
		if (seen > want) {
			return (i + 0.5) * 0.25;
		}
	}
	return CT_TIMING_BUCKETS * 0.25;
}

static inline void
ct_timing_add(enum ct_timing_stage stage, int64_t duration_ns)
{
	struct ct_timing *t = ct_timing_get();
	if (!t->on || duration_ns < 0) {
		return;
	}
	double ms = (double)duration_ns / 1e6;
	int bucket = (int)(ms / 0.25);
	if (bucket >= CT_TIMING_BUCKETS) {
		bucket = CT_TIMING_BUCKETS - 1;
	}

	static const char *names[CT_TIMING_COUNT] = {
	    "blobwatch", "frame age at blobs", "fast thread", "slow thread", "frame age at pose", "fusion solve",
	};

	os_mutex_lock(&t->mutex);
	t->hist[stage][bucket]++;
	t->count[stage]++;
	if (ms > t->max_ms[stage]) {
		t->max_ms[stage] = ms;
	}
	int64_t now = os_monotonic_get_ns();
	if (now - t->window_start_ns >= 5 * (int64_t)1000000000) {
		double secs = (double)(now - t->window_start_ns) / 1e9;
		for (int s = 0; s < CT_TIMING_COUNT; s++) {
			if (t->count[s] == 0) {
				continue;
			}
			U_LOG_W("timing %-19s %6.1f/s  p50 %6.2f  p99 %6.2f  max %7.2f ms", names[s], t->count[s] / secs,
			        ct_timing_percentile(t->hist[s], t->count[s], 0.50),
			        ct_timing_percentile(t->hist[s], t->count[s], 0.99), t->max_ms[s]);
		}
		memset(t->hist, 0, sizeof(t->hist));
		memset(t->count, 0, sizeof(t->count));
		memset(t->max_ms, 0, sizeof(t->max_ms));
		t->window_start_ns = now;
	}
	os_mutex_unlock(&t->mutex);
}

#ifdef __cplusplus
}
#endif
