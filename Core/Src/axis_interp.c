#include "axis_interp.h"

#include <math.h>

#include "aux_func.h"
#include "cnc_func.h"
#include "uv.h"

static bool finite_point(fpoint_t q) {
	return isfinite(q.x) && isfinite(q.y);
}

static bool scale_ok(const scale_t* const s) {
	return s->x >= SCALE_MIN && s->x <= SCALE_MAX && s->y >= SCALE_MIN && s->y <= SCALE_MAX;
}

static bool path_init(axis_path_t* const path, const axis_input_t* const input, const scale_t* const scale, bool reverse) {
	if (input->line.valid == input->arc.flag.valid)
		return false;

	fpoint_t start, end;
	if (input->line.valid) {
		start = input->line.A;
		end = input->line.B;
		if (!finite_point(start) || !finite_point(end)) return false;
	}
	else {
		const arc_result_t result = arc_initCenter(&path->arc, &input->arc, scale);
		if (result == ARC_INVALID)
			return false;

		if (result == ARC_READY) {
			path->kind = PATH_ARC;
			if (reverse) arc_reverse(&path->arc);
			path->length = arc_length(&path->arc);
			return true;
		}
		/* An empty upper arc holds the endpoint while XY moves. */
		start = end = input->arc.B;
	}

	path->kind = PATH_LINE;
	line_init(&path->line, reverse ? end : start, reverse ? start : end);
	path->length = line_length(&path->line);
	return isfinite(path->length);
}

static fpoint_t at(const axis_path_t* const path, double k) {
	return path->kind == PATH_LINE ? line_pointAt(&path->line, k) : arc_pointAt(&path->arc, k);
}

axis_result_t axis_init(axis_plan_t* const p, axis_cursor_t* const c, const axis_config_t* const config,
                        const axis_input_t* const lower, const axis_input_t* const upper
) {
	*p = (axis_plan_t){.config = *config};
	*c = (axis_cursor_t){0};
	const scale_t* const xy = &p->config.xy;
	const double step = p->config.step_mm;

	if (!scale_ok(xy) || !(step > 0 && step <= STEP_MAX))
		return AXIS_BAD_CONFIG;

	if (!path_init(&p->lower, lower, xy, p->config.reverse))
		return AXIS_BAD_LOWER;

	c->xy = at(&p->lower, 0);
	if (p->lower.kind == PATH_LINE && fpoint_cmp(&p->lower.line.A, &p->lower.line.B, xy))
		return AXIS_DONE;

	if (!(p->lower.length > 0))
		return AXIS_BAD_LOWER;

	if (!upper && p->lower.kind == PATH_LINE) {
		line2_t *line = &p->lower.line;
		/* The faster motor leads even when X and Y have different scales. */
		line->lead = fabs(line->dx) * xy->x >= fabs(line->dy) * xy->y ? AXIS_X : AXIS_Y;
	}
	if (upper) {
		if (!scale_ok(&p->config.uv) || !uv_valid())
			return AXIS_BAD_CONFIG;

		if (!path_init(&p->upper, upper, &p->config.uv, p->config.reverse))
			return AXIS_BAD_UPPER;
	}

	p->advance_steps.x = (int32_t)fmax(1.0, round(step * xy->x));
	p->advance_steps.y = (int32_t)fmax(1.0, round(step * xy->y));
	p->length = fmax(p->lower.length, p->upper.length);

	if (p->lower.kind == PATH_ARC) {
		p->span_count = arc_buildSpans(&p->lower.arc, p->spans);
		if (!p->span_count)
			return AXIS_BAD_LOWER;
	}

	return AXIS_READY;
}

static fpoint_t lower_position(const axis_plan_t* const p, point_t pos, point_t tilt, fpoint_t* const upper) {
	const fpoint_t xy = steps_to_fpoint_mm(&pos, &p->config.xy);

	if (p->upper.kind == PATH_NONE)
		return xy;

	const fpoint_t uv = steps_to_fpoint_mm(&tilt, &p->config.uv);
	fpoint_t lower = uv_motors_to_XY(&xy, &uv);
	fpoint_t top = uv_motors_to_UV(&xy, &uv);

	if (uv_D_ena()) {
		const fpoint_t err = roller_error(top.x - lower.x, top.y - lower.y);
		lower.x += err.x;
		lower.y += err.y;
		top.x += err.x;
		top.y += err.y;
	}

	if (upper) *upper = top;
	return lower;
}

axis_result_t axis_seek(const axis_plan_t* const p, axis_cursor_t* const c, point_t pos, point_t tilt) {
	const fpoint_t q = lower_position(p, pos, tilt, NULL);
	if (!finite_point(q))
		return AXIS_BAD_POSITION;

	const double k = p->lower.kind == PATH_LINE ?	line_project(&p->lower.line, q) : arc_project(&p->lower.arc, q, &p->config.xy, c->k);

	if (!isfinite(k))
		return AXIS_BAD_POSITION;

	axis_cursor_t projected = {.k = k, .xy = at(&p->lower, k)};

	if (!finite_point(projected.xy))
		return AXIS_BAD_POSITION;

	while (projected.span < p->span_count && k >= p->spans[projected.span].k_end)
		projected.span++;

	if (p->upper.kind == PATH_NONE && p->lower.kind == PATH_LINE)
		projected.corrected =	round(projected.xy.x * p->config.xy.x) != pos.x ||
								round(projected.xy.y * p->config.xy.y) != pos.y;
	*c = projected;
	return AXIS_READY;
}

/* Advance one candidate, including the shortened block at each boundary. */
static bool advance(const axis_plan_t* const p, axis_block_t* const block) {
	axis_cursor_t* const c = &block->end;
	const axis_path_t* const path = &p->lower;
	const arc_span_t* span = NULL;
	fpoint_t end;
	double limit;

	if (path->kind == PATH_ARC) {
		if (c->span >= p->span_count)
			return false;

		span = &p->spans[c->span];
		end = span->end;
		limit = span->k_end;
		block->lead = span->lead;
	}
	else {
		end = path->line.B;
		limit = 1.0;
		block->lead = path->line.lead;
	}

	const bool x = block->lead == AXIS_X;
	const double scale = x ? p->config.xy.x : p->config.xy.y;
	const double n = x ? p->advance_steps.x : p->advance_steps.y;
	const double start = x ? c->xy.x : c->xy.y;
	const double stop = x ? end.x : end.y;
	const double lead = (round(start * scale) + (stop > start ? n : -n)) / scale;

	/* Merge any sub-step tail into the last XY line command. */
	bool last_cell = !span && p->upper.kind == PATH_NONE && round(lead * scale) == round(stop * scale);

	if (!last_cell && ((stop > start) ? lead < stop : lead > stop)) {
		fpoint_t q;
		double k;

		if (span)
			k = arc_pointOnAxis(&path->arc, span, lead, c->xy, c->k, &q);
		else {
			k = line_fractionAtAxis(&path->line, lead);
			q = line_pointAt(&path->line, k);
		}

		if (!finite_point(q) || !isfinite(k) || k <= c->k)
			return false;

		if (k < limit) {
			c->k = k;
			c->xy = q;
			return true;
		}
	}

	c->k = limit;
	c->xy = end;
	if (span) c->span++;
	return true;
}

static bool motor_point(fpoint_t q, const scale_t* const s, point_t* const out) {
	return double_to_int32_checked(q.x * s->x, &out->x) && double_to_int32_checked(q.y * s->y, &out->y);
}

static bool difference(point_t target, point_t pos, point_t* const delta) {
	bool ex, ey;
	delta->x = diff_s32(target.x, pos.x, &ex);
	delta->y = diff_s32(target.y, pos.y, &ey);
	return !ex && !ey;
}

static bool targets(const axis_plan_t* const p, axis_block_t* const b, point_t pos, point_t tilt) {
	fpoint_t xy = b->end.xy;
	if (p->upper.kind != PATH_NONE) {
		b->uv = at(&p->upper, b->end.k);
		fpoint_t uv = b->uv;

		if (uv_D_ena()) {
			const fpoint_t err = roller_error(uv.x - xy.x, uv.y - xy.y);
			xy.x -= err.x;
			xy.y -= err.y;
			uv.x -= err.x;
			uv.y -= err.y;
		}

		const fpoint_t uv_motor = uv_UV_to_motors(&xy, &uv);
		xy = uv_XY_to_motors(&xy, &uv);

		if (!motor_point(uv_motor, &p->config.uv, &b->tilt) || !difference(b->tilt, tilt, &b->delta_uv))
			return false;
	}

	return motor_point(xy, &p->config.xy, &b->target) && difference(b->target, pos, &b->delta);
}

axis_result_t axis_next(const axis_plan_t* const p, const axis_cursor_t* const c, point_t pos, point_t tilt, axis_block_t* const b) {
	*b = (axis_block_t){.end = *c, .tilt = tilt, .lead = MOTORS};
	b->end.corrected = false;
	b->remaining = (1 - c->k) * p->length;

	/* Bound work per call. Skip coinciding rounded points without issuing moves. */
	for (; b->skipped < 32; b->skipped++) {
		if (b->end.k < 1 && !advance(p, b))
			return AXIS_NO_PROGRESS;

		if (!targets(p, b, pos, tilt))
			return AXIS_RANGE_ERROR;

		if (b->delta.x || b->delta.y || b->delta_uv.x || b->delta_uv.y) {
			if (p->upper.kind == PATH_NONE) {
				const line2_t* const line = &p->lower.line;
				const bool x = b->lead == AXIS_X;
				const double n = fabs((double)(x ? b->delta.x : b->delta.y));
				const double m = fabs((double)(x ? b->delta.y : b->delta.x));
				const double nominal = x ? p->advance_steps.x : p->advance_steps.y;

				if (p->lower.kind == PATH_LINE && !c->corrected && c->k < 1 && n > 0 && n <= nominal && m <= n) {
					const double projection = x ? fabs(line->dx) * p->config.xy.x : fabs(line->dy) * p->config.xy.y;
					b->line_step_mm = p->lower.length / projection;
					b->distance = b->line_step_mm * n;
				}
				else {
					/* Arc, encoder catch-up, transverse or off-grid residual. */
					b->distance = steps_to_mm2(b->delta.x, b->delta.y, &p->config.xy);
				}
			}
			else if (c->k < 1)
				b->distance = (b->end.k - c->k) * p->length;
			else {
				/* End projection with a residual tilt or transverse displacement. */
				fpoint_t top = {0};
				fpoint_t q = lower_position(p, pos, tilt, &top);
				b->distance = fmax(hypot(q.x - b->end.xy.x, q.y - b->end.xy.y), hypot(top.x - b->uv.x, top.y - b->uv.y));
			}

			b->remaining = fmax(b->remaining, b->distance);
			return isfinite(b->distance) && b->distance > 0 ? AXIS_MOVE : AXIS_RANGE_ERROR;
		}

		if (b->end.k >= 1)
			return AXIS_DONE;
	}

	return AXIS_EMPTY_LIMIT;
}

double axis_blockTicks(const axis_block_t* const b, double ticks_per_mm) {
	if (!isfinite(ticks_per_mm) || ticks_per_mm <= 0)
		return NAN;

	if (b->line_step_mm == 0)
		return ceil(b->distance * ticks_per_mm);

	/* Re-evaluate the lead period after this iteration's feed control. */
	const double pulses = fabs((double)(b->lead == AXIS_X ? b->delta.x : b->delta.y));
	const double period = ceil(b->line_step_mm * ticks_per_mm);
	return pulses * period;
}
