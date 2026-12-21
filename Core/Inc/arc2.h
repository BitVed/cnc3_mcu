#ifndef INC_ARC2_H_
#define INC_ARC2_H_

#include "my_types.h"

/* Parser input. */
typedef struct {
	struct {
		uint8_t valid:1;
		uint8_t ccw:1;
		uint8_t R:1;
	} flag;
	fpoint_t A, B, C;
	double R;
} garc2_t;

void garc_clear(garc2_t* const arc);
void garc_print(const garc2_t* const arc);

/* Directed geometry in mm and radians. delta is the positive sweep. */
typedef struct {
	fpoint_t A, B, C;
	double R;
	double alpha, beta, delta;
	bool ccw, is_circle;
} arc2_t;

/* Current arc span with a fixed leading axis and square root sign. */
typedef struct {
	fpoint_t end;		/* Span endpoint coordinates in mm */
	double k_end;		/* Relative position of the span endpoint along the entire arc [0, 1] */
	AXIS_T lead;		/* Leading interpolation axis (X or Y) */
	int8_t root_sign;	/* Square root sign (+1 or -1) used to calculate the other axis coordinate */
} arc_span_t;

typedef enum { ARC_INVALID, ARC_POINT, ARC_READY } arc_result_t;

arc_result_t arc_initCenter(arc2_t *arc, const garc2_t *input, const scale_t *scale);
void arc_reverse(arc2_t *arc);
double arc_length(const arc2_t *arc);
fpoint_t arc_pointAt(const arc2_t *arc, double k);
double arc_project(const arc2_t *arc, fpoint_t point, const scale_t *scale, double previous_k);
bool arc_nextSpan(const arc2_t *a, fpoint_t start, double k, arc_span_t* const s);
double arc_pointOnAxis(	const arc2_t *arc, const arc_span_t *span, double lead_mm,
						fpoint_t previous, double previous_k, fpoint_t *point);

#endif
