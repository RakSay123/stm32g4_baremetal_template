#include "path_decomposer.h"

#define SLALOM_MIN_STEPS  5U

/* Directions of each step in the path being decomposed */
static uint8_t steps[MAZE_CELL_COUNT];
static uint16_t step_count;

/* Only valid for real directions, which path_decompose() has already checked */
static bool is_perpendicular(uint8_t a, uint8_t b)
{
    return ((a ^ b) & 1U) != 0U;
}

static uint16_t slalom_length(uint16_t start)
{
    if (start + SLALOM_MIN_STEPS > step_count) return 0U;

    const uint8_t forward = steps[start];
    const uint8_t cross = steps[start + 1U];
    const uint8_t cross_back = (uint8_t)((cross + 2U) % 4U);

    if (!is_perpendicular(forward, cross)) return 0U;

    uint16_t length = 2U;
    while (start + length < step_count)
    {
        uint8_t expected = forward;
        if ((length % 2U) != 0U) expected = ((length / 2U) % 2U) == 0U ? cross : cross_back;

        if (steps[start + length] != expected) break;
        length++;
    }

    /* Odd length, so it enters and leaves on the same heading */
    if ((length % 2U) == 0U) length--;

    return length >= SLALOM_MIN_STEPS ? length : 0U;
}

static uint16_t diagonal_length(uint16_t start)
{
    if (start + 1U >= step_count || !is_perpendicular(steps[start], steps[start + 1U])) return 0U;

    uint16_t length = 2U;
    while (start + length < step_count && steps[start + length] == steps[start + length - 2U]) length++;

    return length;
}

static uint16_t straight_length(uint16_t start, bool allow_diagonals)
{
    uint16_t length = 1U;

    while (start + length < step_count && steps[start + length] == steps[start])
    {
        if (allow_diagonals)
        {
            /* Leave the last straight step to the slalom or diagonal that follows */
            const uint16_t next = start + length;

            if (slalom_length(next) != 0U || slalom_length(next + 1U) != 0U) break;
            if (next + 1U < step_count && is_perpendicular(steps[next], steps[next + 1U])) break;
        }
        length++;
    }

    return length;
}

MAZE_Direction_t path_step_direction(MAZE_Cell_t from, MAZE_Cell_t to)
{
    for (uint8_t i = 0U; i < 4U; i++)
    {
        const MAZE_Cell_t next = maze_neighbor(from.x, from.y, (MAZE_Direction_t)i);
        if (next.x == to.x && next.y == to.y) return (MAZE_Direction_t)i;
    }

    return MAZE_DIRECTION_INVALID;
}

uint16_t path_decompose(const MAZE_Cell_t *path, uint16_t cell_count, PATH_SEGMENT_t *segments, uint16_t max_segments, bool allow_diagonals)
{
    if (path == NULL || segments == NULL || cell_count < 2U || cell_count > MAZE_CELL_COUNT) return 0U;

    step_count = cell_count - 1U;
    for (uint16_t i = 0U; i < step_count; i++)
    {
        const MAZE_Direction_t direction = path_step_direction(path[i], path[i + 1U]);
        if (direction == MAZE_DIRECTION_INVALID) return 0U;

        steps[i] = (uint8_t)direction;
    }

    uint16_t segment_count = 0U;
    uint16_t i = 0U;

    while (i < step_count)
    {
        if (segment_count >= max_segments) return 0U;

        PATH_SEGMENT_Type_t type = PATH_SEGMENT_STRAIGHT;
        uint16_t length = 0U;

        if (allow_diagonals)
        {
            length = slalom_length(i);
            if (length != 0U) type = PATH_SEGMENT_SLALOM;
            else if (slalom_length(i + 1U) != 0U) length = 1U; /* One straight step, then the slalom */
            else
            {
                length = diagonal_length(i);
                if (length != 0U) type = PATH_SEGMENT_DIAGONAL;
            }
        }

        if (length == 0U) length = straight_length(i, allow_diagonals);

        segments[segment_count++] = (PATH_SEGMENT_t){
            .type = type,
            .direction = (MAZE_Direction_t)steps[i],
            .cross_direction = type == PATH_SEGMENT_STRAIGHT ? MAZE_DIRECTION_INVALID : (MAZE_Direction_t)steps[i + 1U],
            .exit_direction = (MAZE_Direction_t)steps[i + length - 1U],
            .count = (uint8_t)length,
            .start = path[i],
            .end = path[i + length]
        };

        i += length;
    }

    return segment_count;
}
