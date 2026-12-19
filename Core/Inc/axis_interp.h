#ifndef CNC3_AXIS_INTERP_H
#define CNC3_AXIS_INTERP_H

#include "line2.h"
#include "arc2.h"

/* pa_getSegment fills one valid member per plane. */
typedef struct {
    gline2_t line;
    garc2_t arc;
} axis_input_t;

typedef struct {
    double step_mm;
    scale_t xy, uv;
    bool reverse;
} axis_config_t;

/* The plan owns both profiles. Only the member indicated by kind is active. */
typedef enum { PATH_NONE, PATH_LINE, PATH_ARC } axis_kind_t;
typedef struct {
    axis_kind_t kind;
    double length;
    union {
        line2_t line;
        arc2_t arc;
    };
} axis_path_t;

typedef struct {
    axis_config_t config;
    axis_path_t lower, upper;      /* upper.kind == PATH_NONE for XY */
    point_t advance_steps;         /* nominal increments on the lead grid */
    double length;                 /* longer profile in mm */
    unsigned span_count;           /* only lower arcs need spans */
    arc_span_t spans[ARC_MAX_SPANS];
} axis_plan_t;

typedef struct {
    double k;                      /* 0 at the directed start, 1 at the end */
    fpoint_t xy;                   /* continuous lower profile, mm */
    bool corrected;                /* off-path position after axis_seek */
    unsigned span;                 /* active lower arc span, span_count at end */
} axis_cursor_t;

/* A candidate can be discarded without advancing the cursor. */
typedef struct {
    axis_cursor_t end;
    fpoint_t uv;                   /* upper profile before compensation, mm */
    point_t target, tilt;          /* absolute motor targets, steps */
    point_t delta, delta_uv;       /* signed motor counts for the FPGA */
    double distance, remaining;    /* mm, remaining before this block */
    double line_step_mm;           /* path length per lead pulse, zero for other moves */
    AXIS_T lead;
    unsigned skipped;              /* points rounded to the previous position */
} axis_block_t;

typedef enum {
    AXIS_READY, AXIS_MOVE, AXIS_DONE,
    AXIS_BAD_CONFIG, AXIS_BAD_LOWER, AXIS_BAD_UPPER,
    AXIS_BAD_POSITION, AXIS_NO_PROGRESS, AXIS_RANGE_ERROR, AXIS_EMPTY_LIMIT,
    AXIS_PERIOD_ERROR
} axis_result_t;

/* Pass NULL for upper in XY mode. Initialization can return AXIS_DONE for a point. */
axis_result_t axis_init(axis_plan_t *plan, axis_cursor_t *cursor, const axis_config_t *config,
                        const axis_input_t *lower, const axis_input_t *upper);
axis_result_t axis_seek(const axis_plan_t *plan, axis_cursor_t *cursor, point_t pos, point_t tilt);
axis_result_t axis_next(const axis_plan_t *plan, const axis_cursor_t *cursor,
                        point_t pos, point_t tilt, axis_block_t *block);

/* Call after the PID / acceleration decision for this block. */
double axis_blockTicks(const axis_block_t *block, double ticks_per_mm);

#endif
