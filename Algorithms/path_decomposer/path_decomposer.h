#pragma once

#include "maze/maze.h"
#include <stdbool.h>
#include <stdint.h>

typedef enum {
    PATH_SEGMENT_STRAIGHT,
    PATH_SEGMENT_DIAGONAL,    /* Staircase: A B A B... */
    PATH_SEGMENT_SLALOM       /* Zigzag: A B A -B A... */
} PATH_SEGMENT_Type_t;

typedef struct {
    PATH_SEGMENT_Type_t type;

    MAZE_Direction_t direction;         /* First step */
    MAZE_Direction_t cross_direction;   /* Second step. MAZE_DIRECTION_INVALID for a straight */
    MAZE_Direction_t exit_direction;    /* Last step */

    uint8_t count;                      /* Length in cells */

    MAZE_Cell_t start;
    MAZE_Cell_t end;
} PATH_SEGMENT_t;

/* Splits a path of neighbouring cells into moves and returns how many there are.
 * Returns 0 if the path has a jump in it or needs more than max_segments.
 */
uint16_t path_decompose(const MAZE_Cell_t *path, uint16_t cell_count, PATH_SEGMENT_t *segments, uint16_t max_segments, bool allow_diagonals);

/* Direction of a one-cell step, or MAZE_DIRECTION_INVALID if not neighbours. */
MAZE_Direction_t path_step_direction(MAZE_Cell_t from, MAZE_Cell_t to);
