#pragma once

#include "maze/maze.h"
#include <stdbool.h>
#include <stdint.h>

#define FLOODFILL_UNREACHABLE  UINT16_MAX

typedef enum {
    FLOODFILL_OK,
    FLOODFILL_ERR
} FLOODFILL_Status_t;

/* About 1.3 KB. Make it static or global, not a local variable. */
typedef struct {
    const MAZE_t *maze;

    uint16_t distance[MAZE_WIDTH][MAZE_HEIGHT];
    bool goal[MAZE_WIDTH][MAZE_HEIGHT];

    MAZE_Cell_t queue[MAZE_CELL_COUNT];
} FLOODFILL_t;

/* Targets the center and calculates once. Call maze_reset() on the maze first. */
FLOODFILL_Status_t floodfill_init(FLOODFILL_t *flood, const MAZE_t *maze);

/* After changing the goal, call floodfill_update(). */
FLOODFILL_Status_t floodfill_set_goal_center(FLOODFILL_t *flood);
FLOODFILL_Status_t floodfill_set_goal_start(FLOODFILL_t *flood);

/* Recalculates every distance. Call after the maze walls change. */
FLOODFILL_Status_t floodfill_update(FLOODFILL_t *flood);

/* Best direction to leave this cell. Ties prefer straight, right, left, then back.
 * Returns MAZE_DIRECTION_INVALID if the goal cannot be reached.
 */
MAZE_Direction_t floodfill_next_direction(const FLOODFILL_t *flood, int8_t x, int8_t y, MAZE_Direction_t heading);

uint16_t floodfill_get_distance(const FLOODFILL_t *flood, int8_t x, int8_t y);

bool floodfill_at_goal(const FLOODFILL_t *flood, int8_t x, int8_t y);
