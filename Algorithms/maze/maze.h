#pragma once

#include <stddef.h>
#include <stdbool.h>
#include <stdint.h>

#define MAZE_WIDTH       16
#define MAZE_HEIGHT      16
#define MAZE_CELL_COUNT  (MAZE_WIDTH * MAZE_HEIGHT)

/* maze_render_line(): number of lines, and buffer size including the '\0' */
#define MAZE_RENDER_LINES      (2 * MAZE_HEIGHT + 1)
#define MAZE_RENDER_LINE_SIZE  (4 * MAZE_WIDTH + 2)

typedef enum {
    MAZE_NORTH = 0,     /* +y */
    MAZE_EAST  = 1,     /* +x */
    MAZE_SOUTH = 2,     /* -y */
    MAZE_WEST  = 3,     /* -x */
    MAZE_DIRECTION_INVALID = 255
} MAZE_Direction_t;

/* Turns relative to the current heading */
typedef enum {
    MAZE_TURN_NONE   = 0,
    MAZE_TURN_RIGHT  = 1,
    MAZE_TURN_AROUND = 2,
    MAZE_TURN_LEFT   = 3
} MAZE_Turn_t;

typedef struct {
    int8_t x;
    int8_t y;
} MAZE_Cell_t;

/* (0, 0) is the start cell. No pointers inside, so it can be stored as raw bytes. */
typedef struct {
    uint8_t cells[MAZE_WIDTH][MAZE_HEIGHT];
} MAZE_t;

/* Clears the map, then adds the outer walls and the wall east of the start cell. */
void maze_reset(MAZE_t *maze);

bool maze_in_bounds(int8_t x, int8_t y);

/* Anything outside the maze counts as a wall. */
bool maze_has_wall(const MAZE_t *maze, int8_t x, int8_t y, MAZE_Direction_t direction);

/* Both update the matching wall of the neighbouring cell too. */
void maze_set_wall(MAZE_t *maze, int8_t x, int8_t y, MAZE_Direction_t direction);
void maze_clear_wall(MAZE_t *maze, int8_t x, int8_t y, MAZE_Direction_t direction);

bool maze_is_visited(const MAZE_t *maze, int8_t x, int8_t y);
void maze_set_visited(MAZE_t *maze, int8_t x, int8_t y);

/* Marks the cell visited and adds the walls the sensors see. Never removes walls. */
void maze_update_cell(MAZE_t *maze, int8_t x, int8_t y, MAZE_Direction_t heading, bool wall_left, bool wall_front, bool wall_right);

MAZE_Direction_t maze_turn(MAZE_Direction_t heading, MAZE_Turn_t turn);

/* The cell one step away. May be outside the maze. */
MAZE_Cell_t maze_neighbor(int8_t x, int8_t y, MAZE_Direction_t direction);

/* Draws one line of the map (line 0 is the top), so a caller can send it over
 * the console piece by piece. Returns false if line or buffer size is invalid.
 */
bool maze_render_line(const MAZE_t *maze, uint8_t line, int8_t mouse_x, int8_t mouse_y, char *buffer, size_t buffer_size);
