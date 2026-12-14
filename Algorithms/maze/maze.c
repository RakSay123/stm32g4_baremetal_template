#include "maze.h"
#include <string.h>

/* Bits 0-3 are the walls, in MAZE_Direction_t order */
#define MAZE_WALL_BIT(direction)  ((uint8_t)(1U << (direction)))
#define MAZE_VISITED_BIT          ((uint8_t)(1U << 4))

static const int8_t maze_dx[4] = { 0, 1, 0, -1 };
static const int8_t maze_dy[4] = { 1, 0, -1, 0 };

static bool maze_direction_valid(MAZE_Direction_t direction)
{
    return (uint32_t)direction <= (uint32_t)MAZE_WEST;
}

void maze_reset(MAZE_t *maze)
{
    if (maze == NULL) return;

    memset(maze->cells, 0, sizeof(maze->cells));

    for (int8_t x = 0; x < MAZE_WIDTH; x++)
    {
        maze_set_wall(maze, x, 0, MAZE_SOUTH);
        maze_set_wall(maze, x, MAZE_HEIGHT - 1, MAZE_NORTH);
    }

    for (int8_t y = 0; y < MAZE_HEIGHT; y++)
    {
        maze_set_wall(maze, 0, y, MAZE_WEST);
        maze_set_wall(maze, MAZE_WIDTH - 1, y, MAZE_EAST);
    }

    /* Classic rules: the start cell only opens to the north */
    maze_set_wall(maze, 0, 0, MAZE_EAST);
}

bool maze_in_bounds(int8_t x, int8_t y)
{
    return x >= 0 && x < MAZE_WIDTH && y >= 0 && y < MAZE_HEIGHT;
}

bool maze_has_wall(const MAZE_t *maze, int8_t x, int8_t y, MAZE_Direction_t direction)
{
    if (maze == NULL || !maze_in_bounds(x, y) || !maze_direction_valid(direction)) return true;

    return (maze->cells[x][y] & MAZE_WALL_BIT(direction)) != 0U;
}

void maze_set_wall(MAZE_t *maze, int8_t x, int8_t y, MAZE_Direction_t direction)
{
    if (maze == NULL || !maze_in_bounds(x, y) || !maze_direction_valid(direction)) return;

    maze->cells[x][y] |= MAZE_WALL_BIT(direction);

    const MAZE_Cell_t next = maze_neighbor(x, y, direction);
    if (maze_in_bounds(next.x, next.y)) maze->cells[next.x][next.y] |= MAZE_WALL_BIT(maze_turn(direction, MAZE_TURN_AROUND));
}

void maze_clear_wall(MAZE_t *maze, int8_t x, int8_t y, MAZE_Direction_t direction)
{
    if (maze == NULL || !maze_in_bounds(x, y) || !maze_direction_valid(direction)) return;

    maze->cells[x][y] &= (uint8_t)~MAZE_WALL_BIT(direction);

    const MAZE_Cell_t next = maze_neighbor(x, y, direction);
    if (maze_in_bounds(next.x, next.y)) maze->cells[next.x][next.y] &= (uint8_t)~MAZE_WALL_BIT(maze_turn(direction, MAZE_TURN_AROUND));
}

bool maze_is_visited(const MAZE_t *maze, int8_t x, int8_t y)
{
    if (maze == NULL || !maze_in_bounds(x, y)) return false;

    return (maze->cells[x][y] & MAZE_VISITED_BIT) != 0U;
}

void maze_set_visited(MAZE_t *maze, int8_t x, int8_t y)
{
    if (maze == NULL || !maze_in_bounds(x, y)) return;

    maze->cells[x][y] |= MAZE_VISITED_BIT;
}

void maze_update_cell(MAZE_t *maze, int8_t x, int8_t y, MAZE_Direction_t heading, bool wall_left, bool wall_front, bool wall_right)
{
    maze_set_visited(maze, x, y);

    if (wall_front) maze_set_wall(maze, x, y, heading);
    if (wall_right) maze_set_wall(maze, x, y, maze_turn(heading, MAZE_TURN_RIGHT));
    if (wall_left) maze_set_wall(maze, x, y, maze_turn(heading, MAZE_TURN_LEFT));
}

MAZE_Direction_t maze_turn(MAZE_Direction_t heading, MAZE_Turn_t turn)
{
    if (!maze_direction_valid(heading)) return MAZE_DIRECTION_INVALID;

    return (MAZE_Direction_t)(((uint32_t)heading + (uint32_t)turn) % 4U);
}

MAZE_Cell_t maze_neighbor(int8_t x, int8_t y, MAZE_Direction_t direction)
{
    MAZE_Cell_t cell = { x, y };

    if (maze_direction_valid(direction))
    {
        cell.x = (int8_t)(x + maze_dx[direction]);
        cell.y = (int8_t)(y + maze_dy[direction]);
    }

    return cell;
}

bool maze_render_line(const MAZE_t *maze, uint8_t line, int8_t mouse_x, int8_t mouse_y, char *buffer, size_t buffer_size)
{
    if (maze == NULL || buffer == NULL || line >= MAZE_RENDER_LINES || buffer_size < MAZE_RENDER_LINE_SIZE) return false;

    const bool bottom_line = (line == MAZE_RENDER_LINES - 1);
    const bool wall_line = (line % 2U) == 0U;
    const int8_t y = bottom_line ? 0 : (int8_t)(MAZE_HEIGHT - 1 - line / 2);

    char *out = buffer;

    for (int8_t x = 0; x < MAZE_WIDTH; x++)
    {
        if (wall_line)
        {
            const bool wall = maze_has_wall(maze, x, y, bottom_line ? MAZE_SOUTH : MAZE_NORTH);
            memcpy(out, wall ? "+---" : "+   ", 4U);
        }
        else
        {
            out[0] = maze_has_wall(maze, x, y, MAZE_WEST) ? '|' : ' ';
            out[1] = ' ';
            out[2] = (x == mouse_x && y == mouse_y) ? 'M' : (maze_is_visited(maze, x, y) ? '.' : ' ');
            out[3] = ' ';
        }
        out += 4;
    }

    *out++ = wall_line ? '+' : (maze_has_wall(maze, MAZE_WIDTH - 1, y, MAZE_EAST) ? '|' : ' ');
    *out = '\0';

    return true;
}
