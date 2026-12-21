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

/* A full circle starting between two boundaries uses nine spans. */
typedef struct {
	fpoint_t end;
	double k_end;
	AXIS_T lead;
	int root_sign;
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
