#include "line2.h"
#include <math.h>

void gline_clear(gline2_t* const line) {
	*line = (gline2_t){0};
}

void gline_print(const gline2_t* const line) {
#ifdef DEBUG
	if (line && line->valid) {
		PRINT("GLINE: ");
		fpoint_print(&line->A);
		PRINT(" - ");
		fpoint_print(&line->B);
		PRINT("\n");
	}
#else
	(void)line;
#endif
}

void line_init(line2_t* const line, fpoint_t start, fpoint_t end) {
	line->A = start;
	line->B = end;
	line->dx = end.x - start.x;
	line->dy = end.y - start.y;
	line->lead = fabs(line->dx) >= fabs(line->dy) ? AXIS_X : AXIS_Y;
}

double line_length(const line2_t* const line) {
	return sqrt(line->dx * line->dx + line->dy * line->dy);
}

/* Returns the point at the relative distance k along the line.
 * k = 0 returns the start point, k = 1 returns the end point.
 * Values outside [0, 1] are clamped to the nearest endpoint.
 */
fpoint_t line_pointAt(const line2_t* const line, double k) {
	if (k <= 0) return line->A;
	if (k >= 1) return line->B;
	return (fpoint_t){line->A.x + k * line->dx, line->A.y + k * line->dy};
}

/* Projects a point orthogonally onto the line segment.
 * Returns the relative distance k from the start, clamped to [0, 1].
 * Returns NAN if the line has zero length or the projection is invalid.
 */
double line_project(const line2_t* const line, fpoint_t point) {
	const double length = line_length(line);
	if (!(length > 0))
		return NAN;

	const double k = ((point.x - line->A.x) * line->dx + (point.y - line->A.y) * line->dy) / (length * length);
	if (!isfinite(k))
		return NAN;

	return fmin(1.0, fmax(0.0, k));
}

/* Returns the relative position k along the line for a given
 * coordinate of the leading axis in mm.
 * The result is not clamped to [0, 1].
 * Returns NAN if the leading axis displacement is zero.
 */
double line_fractionAtAxis(const line2_t* const line, double lead_mm) {
	const bool x = line->lead == AXIS_X;
	const double start = x ? line->A.x : line->A.y;
	const double delta = x ? line->dx : line->dy;
	if (delta == 0)
		return NAN;

	return (lead_mm - start) / delta;
}

/* Entry point for TEST=5. */
void line_test(void) {
#ifdef DEBUG
	line2_t line;
	line_init(&line, (fpoint_t){1, 1}, (fpoint_t){5, 5});
	for (int i = 0; i <= 4; ++i) {
		const fpoint_t q = line_pointAt(&line, (double)i / 4.0);
		fpoint_print(&q);
		PRINT(" k x 1000 = %d\n", (int)round(1000 * line_project(&line, q)));
	}
#endif
}
