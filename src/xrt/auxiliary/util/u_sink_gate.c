// Copyright 2026, Carbonian.
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  An @ref xrt_frame_sink that passes frames on only while it is open.
 *
 * Put between a frame server and costly processing (blob detection, a tracker), it lets the processing go
 * idle while nothing needs it, without stopping the frame server itself (which would free frames still held
 * downstream). A closed gate releases nothing it was not given: the frame server keeps owning its frames.
 * @ingroup aux_util
 */

#include "xrt/xrt_compiler.h"

#include "util/u_misc.h"
#include "util/u_sink.h"


/*!
 * An @ref xrt_frame_sink that drops frames while closed.
 * @implements xrt_frame_sink
 * @implements xrt_frame_node
 */
struct u_sink_gate
{
	struct xrt_frame_sink base;
	struct xrt_frame_node node;

	struct xrt_frame_sink *downstream;

	//! 1 while frames pass, 0 while they are dropped.
	xrt_atomic_s32_t open;

	//! While closed, one frame passes every this many ns (0: none); see u_sink_gate_set_closed_interval.
	xrt_atomic_s64_t closed_interval_ns;

	//! The timestamp of the last frame passed while closed (only the pushing thread touches it).
	int64_t last_closed_pass_ns;
};

static void
gate_push_frame(struct xrt_frame_sink *xfs, struct xrt_frame *xf)
{
	struct u_sink_gate *g = (struct u_sink_gate *)xfs;

	if (xrt_atomic_s32_load(&g->open) == 0) {
		int64_t interval = xrt_atomic_s64_load(&g->closed_interval_ns);
		if (interval <= 0 || xf->timestamp - g->last_closed_pass_ns < interval) {
			return;
		}
		g->last_closed_pass_ns = xf->timestamp;
	}

	g->downstream->push_frame(g->downstream, xf);
}

static void
gate_break_apart(struct xrt_frame_node *node)
{
	// Nothing to stop: the gate holds no frames and runs no thread.
}

static void
gate_destroy(struct xrt_frame_node *node)
{
	struct u_sink_gate *g = container_of(node, struct u_sink_gate, node);
	free(g);
}


/*
 *
 * Exported functions.
 *
 */

void
u_sink_gate_set_open(struct u_sink_gate *gate, bool open)
{
	xrt_atomic_s32_store(&gate->open, open ? 1 : 0);
}

void
u_sink_gate_set_closed_interval(struct u_sink_gate *gate, int64_t interval_ns)
{
	xrt_atomic_s64_store(&gate->closed_interval_ns, interval_ns);
}

bool
u_sink_gate_is_open(struct u_sink_gate *gate)
{
	return xrt_atomic_s32_load(&gate->open) != 0;
}

void
u_sink_gate_create(struct xrt_frame_context *xfctx,
                   struct xrt_frame_sink *downstream,
                   bool open,
                   struct u_sink_gate **out_gate,
                   struct xrt_frame_sink **out_xfs)
{
	struct u_sink_gate *g = U_TYPED_CALLOC(struct u_sink_gate);
	g->base.push_frame = gate_push_frame;
	g->node.break_apart = gate_break_apart;
	g->node.destroy = gate_destroy;
	g->downstream = downstream;
	xrt_atomic_s32_store(&g->open, open ? 1 : 0);

	xrt_frame_context_add(xfctx, &g->node);

	*out_gate = g;
	*out_xfs = &g->base;
}
