#pragma once

#include "maze/maze.h"
#include <stdbool.h>
#include <stdint.h>

/* Fastest-path planner for the return and speed runs. Unlike the floodfill, it
 * prices turns, long straights, diagonals and slaloms, and it only drives
 * through cells already marked visited.
 *
 * Uses about 15 KB of static RAM and is not reentrant.
 */

typedef bool (*DIJKSTRA_Goal_t)(int8_t x, int8_t y);

/* Writes every cell from the start to the goal, both included, and returns how
 * many there are. Returns 0 if there is no path or it does not fit.
 * MAZE_CELL_COUNT cells is always enough.
 */
uint16_t dijkstra_find_path(const MAZE_t *maze, int8_t start_x, int8_t start_y, MAZE_Direction_t heading, DIJKSTRA_Goal_t is_goal, MAZE_Cell_t *path, uint16_t max_cells);

uint16_t dijkstra_find_path_to_center(const MAZE_t *maze, int8_t start_x, int8_t start_y, MAZE_Direction_t heading, MAZE_Cell_t *path, uint16_t max_cells);

uint16_t dijkstra_find_path_to_start(const MAZE_t *maze, int8_t start_x, int8_t start_y, MAZE_Direction_t heading, MAZE_Cell_t *path, uint16_t max_cells);
