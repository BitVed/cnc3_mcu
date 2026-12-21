#include "arc2.h"

#include <math.h>

#include "aux_func.h"

void garc_clear(garc2_t* const arc) {
	*arc = (garc2_t){0};
}

void garc_print(const garc2_t* const arc) {
#ifdef DEBUG
	if (arc && arc->flag.valid) {
		PRINT("GARC CCW=%d ", (int)arc->flag.ccw);
		fpoint_print(&arc->A);
		fpoint_print(&arc->B);
		if (!arc->flag.R) fpoint_print(&arc->C);
		PRINT("\n");
	}
#else
	(void)arc;
#endif
}

/* Angles and their differences here are within one turn of [0, 2*pi]. */
static double positive(double angle) {
	if (angle < 0)
		angle += 2 * M_PI;
	else if (angle >= 2 * M_PI)
		angle -= 2 * M_PI;

	return angle;
}

/* Returns the angular distance from start to end in the specified
 * direction (CW or CCW), normalized to [0, 2*pi) radians.
 */
static double sweep(double start, double end, bool ccw) {
	return positive(ccw ? end - start : start - end);
}

/* Converts a Cartesian point to polar coordinates relative to origin.
 * Returns the radius and stores the angle in radians in [0, 2*pi).
 * If the radius is zero or invalid, both values are set to zero.
 * Retain the controller's original polar convention for chord construction.
 */
static double polar(fpoint_t origin, fpoint_t point, double* const angle) {
	const double x = point.x - origin.x;
	const double y = point.y - origin.y;
	const double radius = sqrt(x * x + y * y);

	if (!(radius > 0) || !isfinite(radius)) {
		*angle = 0;
		return 0;
	}

	const double phi = asin(fmax(-1.0, fmin(1.0, y / radius)));

	*angle = positive(x < 0 ? M_PI - phi : phi);
	return radius;
}

/* Fits a circle through both arc endpoints using the mean radius
 * calculated from the specified center.
 * Adjusts the center and computes the start, end and sweep angles.
 * Returns false if the circle cannot be constructed.
 */
/* Fit both endpoints using the mean input radius, as in the I/J parser. */
static bool fit_circle(arc2_t* const a, fpoint_t center) {
	double start, end, chord_angle;

	const double r1 = polar(center, a->A, &start);
	const double r2 = polar(center, a->B, &end);
	const double half = polar(a->A, a->B, &chord_angle) / 2;

	if (!(r1 > 0 && r2 > 0 && half > 0))
		return false;

	const bool major = sweep(start, end, a->ccw) > M_PI;

	a->R = fmax(half, (r1 + r2) / 2);
	double offset = sqrt(a->R * a->R - half * half);

	if (a->ccw != major)
		offset = -offset;

	a->C.x = (a->A.x + a->B.x) / 2 + offset * sin(chord_angle);
	a->C.y = (a->A.y + a->B.y) / 2 - offset * cos(chord_angle);
	a->alpha = positive(atan2(a->A.y - a->C.y, a->A.x - a->C.x));
	a->beta  = positive(atan2(a->B.y - a->C.y, a->B.x - a->C.x));
	a->delta = sweep(a->alpha, a->beta, a->ccw);
	return true;
}

arc_result_t arc_initCenter(arc2_t* const a, const garc2_t* const input, const scale_t* const scale) {
	*a = (arc2_t){0};
	if (!input->flag.valid || input->flag.R ||
		!isfinite(input->C.x) || !isfinite(input->C.y) ||
		!isfinite(input->A.x) || !isfinite(input->A.y) ||
		!isfinite(input->B.x) || !isfinite(input->B.y)) return ARC_INVALID;

	a->A = input->A;
	a->B = input->B;
	a->ccw = input->flag.ccw;
	const bool at_center = fpoint_cmp(&a->A, &input->C, scale);

	if (fpoint_cmp(&a->A, &a->B, scale)) {
		if (at_center)
			return ARC_POINT;

		a->C = input->C;
		a->R = polar(a->C, a->A, &a->alpha);
		a->beta = a->alpha;
		a->is_circle = true;
		a->delta = 2 * M_PI;
	}
	else {
		/* Center coinciding with just one endpoint is ambiguous. */
		if (at_center || fpoint_cmp(&a->B, &input->C, scale) || !fit_circle(a, input->C))
			return ARC_INVALID;
	}

	if (!isfinite(a->R * a->delta) || !(a->R > 0 && a->delta > 0))
		return ARC_INVALID;

	if (a->R * scale->x < 0.5 || a->R * scale->y < 0.5)
		return ARC_POINT;

	return ARC_READY;
}

void arc_reverse(arc2_t* const a) {
	const fpoint_t point = a->A;
	a->A = a->B;
	a->B = point;
	const double angle = a->alpha;
	a->alpha = a->beta;
	a->beta = angle;
	a->ccw = !a->ccw;
}

double arc_length(const arc2_t* const a) {
	return a->R * a->delta;
}

/* Returns the point at the relative distance k along the arc.
 * k = 0 returns the start point, k = 1 returns the end point.
 * Values outside [0, 1] are clamped to the nearest endpoint.
 */
fpoint_t arc_pointAt(const arc2_t* const a, double k) {
	if (k <= 0) return a->A;
	if (k >= 1) return a->B;
	const double phi = a->alpha + (a->ccw ? k : -k) * a->delta;
	return (fpoint_t){a->C.x + a->R * cos(phi), a->C.y + a->R * sin(phi)};
}

/* Projects a point radially onto the arc.
 * Returns the relative position k along the arc, clamped to [0, 1].
 * For a full circle, previous_k distinguishes the start from the end.
 * Returns NAN if the point coincides with the circle center.
 */
double arc_project(const arc2_t* const a, fpoint_t point, const scale_t* const scale, double previous_k) {
	if (point.x == a->C.x && point.y == a->C.y)
		return NAN;

	double d = sweep(a->alpha, positive(atan2(point.y - a->C.y, point.x - a->C.x)), a->ccw);

	if (d > a->delta)
		d = d - a->delta < 2 * M_PI - d ? a->delta : 0;

	if (a->is_circle && fpoint_cmp(&point, &a->A, scale))
	    d = previous_k > 0.5 ? 2 * M_PI : 0;

	return d / a->delta;
}

/* Build the current span up to the next 45-degree
 * boundary or arc end.
 */
bool arc_nextSpan(const arc2_t* const a, fpoint_t start, double k, arc_span_t* const s) {
	const double octant = M_PI / 4;
	const double phase = fmod(a->alpha, octant);
	double d = a->ccw ? octant - phase : phase;

	if (d < 1e-14)
		d += octant;

	while (d < a->delta - 1e-14 && d / a->delta <= k)
		d += octant;

	s->k_end = d < a->delta - 1e-14 ? d / a->delta : 1.0;
	s->end = arc_pointAt(a, s->k_end);

	s->lead = fabs(s->end.x - start.x) >= fabs(s->end.y - start.y) ? AXIS_X : AXIS_Y;

	const double side = s->lead == AXIS_X ?	(start.y - a->C.y) + (s->end.y - a->C.y) :
											(start.x - a->C.x) + (s->end.x - a->C.x);

	s->root_sign = side < 0 ? -1 : 1;

	return isfinite(s->end.x) && isfinite(s->end.y);
}

/* Local angle stays within 45 degrees, even at the 0/360 boundary. */
double arc_pointOnAxis(	const arc2_t* const a, const arc_span_t* const span,
						double lead_mm, fpoint_t previous, double previous_k,
						fpoint_t* const point
) {
	const bool x = span->lead == AXIS_X;
	const double d = lead_mm - (x ? a->C.x : a->C.y);
	const double h = span->root_sign * sqrt(fmax(0.0, (a->R - d) * (a->R + d)));
	*point = x ? (fpoint_t){lead_mm, a->C.y + h} : (fpoint_t){a->C.x + h, lead_mm};
	const double ax = previous.x - a->C.x, ay = previous.y - a->C.y;
	const double bx = point->x - a->C.x, by = point->y - a->C.y;
	const double da = atan2(ax * by - ay * bx, ax * bx + ay * by);
	return previous_k + (a->ccw ? da : -da) / a->delta;
}
