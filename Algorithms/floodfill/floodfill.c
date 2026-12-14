#include "floodfill.h"
#include <string.h>

FLOODFILL_Status_t floodfill_init(FLOODFILL_t *flood, const MAZE_t *maze)
{
    if (flood == NULL || maze == NULL) return FLOODFILL_ERR;

    flood->maze = maze;

    if (floodfill_set_goal_center(flood) != FLOODFILL_OK) return FLOODFILL_ERR;

    return floodfill_update(flood);
}

FLOODFILL_Status_t floodfill_set_goal_center(FLOODFILL_t *flood)
{
    if (flood == NULL) return FLOODFILL_ERR;

    memset(flood->goal, 0, sizeof(flood->goal));

    flood->goal[MAZE_WIDTH / 2 - 1][MAZE_HEIGHT / 2 - 1] = true;
    flood->goal[MAZE_WIDTH / 2 - 1][MAZE_HEIGHT / 2] = true;
    flood->goal[MAZE_WIDTH / 2][MAZE_HEIGHT / 2 - 1] = true;
    flood->goal[MAZE_WIDTH / 2][MAZE_HEIGHT / 2] = true;

    return FLOODFILL_OK;
}

FLOODFILL_Status_t floodfill_set_goal_start(FLOODFILL_t *flood)
{
    if (flood == NULL) return FLOODFILL_ERR;

    memset(flood->goal, 0, sizeof(flood->goal));
    flood->goal[0][0] = true;

    return FLOODFILL_OK;
}

FLOODFILL_Status_t floodfill_update(FLOODFILL_t *flood)
{
    if (flood == NULL || flood->maze == NULL) return FLOODFILL_ERR;

    /* Each cell is queued at most once, so the queue never wraps */
    uint16_t head = 0U;
    uint16_t tail = 0U;

    for (int8_t x = 0; x < MAZE_WIDTH; x++)
    {
        for (int8_t y = 0; y < MAZE_HEIGHT; y++)
        {
            flood->distance[x][y] = FLOODFILL_UNREACHABLE;

            if (flood->goal[x][y])
            {
                flood->distance[x][y] = 0U;
                flood->queue[tail++] = (MAZE_Cell_t){ x, y };
            }
        }
    }

    while (head < tail)
    {
        const MAZE_Cell_t cell = flood->queue[head++];
        const uint16_t next_distance = (uint16_t)(flood->distance[cell.x][cell.y] + 1U);

        for (uint8_t i = 0U; i < 4U; i++)
        {
            const MAZE_Direction_t direction = (MAZE_Direction_t)i;
            if (maze_has_wall(flood->maze, cell.x, cell.y, direction)) continue;

            const MAZE_Cell_t next = maze_neighbor(cell.x, cell.y, direction);
            if (!maze_in_bounds(next.x, next.y)) continue;
            if (flood->distance[next.x][next.y] != FLOODFILL_UNREACHABLE) continue;

            flood->distance[next.x][next.y] = next_distance;
            flood->queue[tail++] = next;
        }
    }

    return FLOODFILL_OK;
}

MAZE_Direction_t floodfill_next_direction(const FLOODFILL_t *flood, int8_t x, int8_t y, MAZE_Direction_t heading)
{
    static const MAZE_Turn_t preference[4] = { MAZE_TURN_NONE, MAZE_TURN_RIGHT, MAZE_TURN_LEFT, MAZE_TURN_AROUND };

    if (flood == NULL) return MAZE_DIRECTION_INVALID;

    MAZE_Direction_t best_direction = MAZE_DIRECTION_INVALID;
    uint16_t best_distance = FLOODFILL_UNREACHABLE;

    for (uint8_t i = 0U; i < 4U; i++)
    {
        const MAZE_Direction_t direction = maze_turn(heading, preference[i]);
        if (maze_has_wall(flood->maze, x, y, direction)) continue;

        const MAZE_Cell_t next = maze_neighbor(x, y, direction);
        const uint16_t distance = floodfill_get_distance(flood, next.x, next.y);

        if (distance < best_distance)
        {
            best_distance = distance;
            best_direction = direction;
        }
    }

    return best_direction;
}

uint16_t floodfill_get_distance(const FLOODFILL_t *flood, int8_t x, int8_t y)
{
    if (flood == NULL || !maze_in_bounds(x, y)) return FLOODFILL_UNREACHABLE;

    return flood->distance[x][y];
}

bool floodfill_at_goal(const FLOODFILL_t *flood, int8_t x, int8_t y)
{
    if (flood == NULL || !maze_in_bounds(x, y)) return false;

    return flood->goal[x][y];
}
