#ifndef INC_LINE2_H_
#define INC_LINE2_H_

#include "my_types.h"

/* Parser input. */
typedef struct {
	bool valid;
	fpoint_t A, B;
} gline2_t;

void gline_clear(gline2_t *line);
void gline_print(const gline2_t *line);

/* Continuous segment in mm. A stationary upper profile is allowed. */
typedef struct {
	fpoint_t A, B;
	double dx, dy;
	AXIS_T lead;
} line2_t;

void line_init(line2_t *line, fpoint_t start, fpoint_t end);
double line_length(const line2_t *line);
fpoint_t line_pointAt(const line2_t *line, double k);
double line_project(const line2_t *line, fpoint_t point);
double line_fractionAtAxis(const line2_t *line, double lead_mm);
void line_test(void);

#endif
