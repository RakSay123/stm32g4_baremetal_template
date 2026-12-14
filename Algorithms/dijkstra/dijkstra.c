#include "dijkstra.h"

/* One search state is a cell plus a heading */
#define DIJKSTRA_STATE_COUNT  (MAZE_CELL_COUNT * 4)
#define DIJKSTRA_NO_STATE     (-1)
#define DIJKSTRA_INFINITY     1e9f

/* Longest single move, in cells */
#define DIJKSTRA_MAX_MOVE     15U

/* Move costs, relative to entering one cell straight ahead */
#define COST_TURN             1.5f
#define COST_STRAIGHT_FIRST   1.0f
#define COST_STRAIGHT_NEXT    0.35f
#define COST_DIAGONAL_BASE    1.8f
#define COST_DIAGONAL_STEP    0.5f
#define COST_SLALOM_ENTRY     1.5f
#define COST_SLALOM_WAVE      1.2f
#define COST_SLALOM_EXIT      0.5f

typedef enum {
    MOVE_TURN,
    MOVE_STRAIGHT,
    MOVE_DIAGONAL,
    MOVE_SLALOM
} Move_t;

/* How the cheapest known route reaches a state */
typedef struct {
    int16_t previous;
    uint8_t move;
    uint8_t count;
    uint8_t cross;
} Parent_t;

static float best_cost[DIJKSTRA_STATE_COUNT];
static Parent_t parents[DIJKSTRA_STATE_COUNT];
static bool finalized[DIJKSTRA_STATE_COUNT];

/* Binary min-heap of states, ordered by best_cost */
static int16_t heap[DIJKSTRA_STATE_COUNT];
static int16_t heap_position[DIJKSTRA_STATE_COUNT];
static int16_t heap_size;

static int16_t state_index(MAZE_Cell_t cell, MAZE_Direction_t heading)
{
    return (int16_t)((cell.x * MAZE_HEIGHT + cell.y) * 4 + (int16_t)heading);
}

static MAZE_Cell_t state_cell(int16_t state)
{
    const int16_t cell = state / 4;
    return (MAZE_Cell_t){ (int8_t)(cell / MAZE_HEIGHT), (int8_t)(cell % MAZE_HEIGHT) };
}

static MAZE_Direction_t state_heading(int16_t state)
{
    return (MAZE_Direction_t)(state % 4);
}

static void heap_swap(int16_t a, int16_t b)
{
    const int16_t state = heap[a];
    heap[a] = heap[b];
    heap[b] = state;

    heap_position[heap[a]] = a;
    heap_position[heap[b]] = b;
}

static void heap_sift_up(int16_t i)
{
    while (i > 0)
    {
        const int16_t parent = (i - 1) / 2;
        if (best_cost[heap[parent]] <= best_cost[heap[i]]) return;

        heap_swap(parent, i);
        i = parent;
    }
}

static void heap_sift_down(int16_t i)
{
    while (true)
    {
        const int16_t left = 2 * i + 1;
        const int16_t right = left + 1;
        int16_t smallest = i;

        if (left < heap_size && best_cost[heap[left]] < best_cost[heap[smallest]]) smallest = left;
        if (right < heap_size && best_cost[heap[right]] < best_cost[heap[smallest]]) smallest = right;
        if (smallest == i) return;

        heap_swap(i, smallest);
        i = smallest;
    }
}

static int16_t heap_pop(void)
{
    const int16_t root = heap[0];
    heap_position[root] = DIJKSTRA_NO_STATE;
    heap_size--;

    if (heap_size > 0)
    {
        heap[0] = heap[heap_size];
        heap_position[heap[0]] = 0;
        heap_sift_down(0);
    }

    return root;
}

static void relax(int16_t state, float cost, Parent_t parent)
{
    if (finalized[state] || cost >= best_cost[state]) return;

    best_cost[state] = cost;
    parents[state] = parent;

    if (heap_position[state] == DIJKSTRA_NO_STATE)
    {
        heap[heap_size] = state;
        heap_position[state] = heap_size;
        heap_size++;
    }

    heap_sift_up(heap_position[state]);
}

/* Direction of step number `step` (from 0) inside a move */
static MAZE_Direction_t move_direction(uint8_t move, MAZE_Direction_t heading, MAZE_Direction_t cross, uint8_t step)
{
    if (move == MOVE_STRAIGHT || (step % 2U) == 0U) return heading;
    if (move == MOVE_DIAGONAL || ((step / 2U) % 2U) == 0U) return cross;

    return maze_turn(cross, MAZE_TURN_AROUND);
}

static bool step_is_known(const MAZE_t *maze, MAZE_Cell_t *cell, MAZE_Direction_t direction)
{
    if (maze_has_wall(maze, cell->x, cell->y, direction)) return false;

    *cell = maze_neighbor(cell->x, cell->y, direction);

    return maze_is_visited(maze, cell->x, cell->y);
}

static void expand_turns(int16_t state)
{
    static const MAZE_Turn_t turns[2] = { MAZE_TURN_RIGHT, MAZE_TURN_LEFT };

    for (uint8_t i = 0U; i < 2U; i++)
    {
        const MAZE_Direction_t heading = maze_turn(state_heading(state), turns[i]);

        relax(state_index(state_cell(state), heading), best_cost[state] + COST_TURN,
              (Parent_t){ .previous = state, .move = MOVE_TURN });
    }
}

static void expand_straight(const MAZE_t *maze, int16_t state)
{
    const MAZE_Direction_t heading = state_heading(state);
    MAZE_Cell_t cell = state_cell(state);

    for (uint8_t count = 1U; count <= DIJKSTRA_MAX_MOVE; count++)
    {
        if (!step_is_known(maze, &cell, heading)) return;

        const float cost = best_cost[state] + COST_STRAIGHT_FIRST + COST_STRAIGHT_NEXT * (float)(count - 1U);

        relax(state_index(cell, heading), cost,
              (Parent_t){ .previous = state, .move = MOVE_STRAIGHT, .count = count });
    }
}

/* Staircase: heading, cross, heading, cross... Can end on either direction. */
static void expand_diagonal(const MAZE_t *maze, int16_t state, MAZE_Direction_t cross)
{
    MAZE_Cell_t cell = state_cell(state);

    for (uint8_t count = 1U; count <= DIJKSTRA_MAX_MOVE; count++)
    {
        const MAZE_Direction_t direction = move_direction(MOVE_DIAGONAL, state_heading(state), cross, count - 1U);
        if (!step_is_known(maze, &cell, direction)) return;
        if (count < 2U) continue;

        const float cost = best_cost[state] + COST_DIAGONAL_BASE + COST_DIAGONAL_STEP * (float)(count - 1U);

        relax(state_index(cell, direction), cost,
              (Parent_t){ .previous = state, .move = MOVE_DIAGONAL, .count = count, .cross = (uint8_t)cross });
    }
}

/* Zigzag: heading, cross, heading, opposite cross... Ends on the original heading. */
static void expand_slalom(const MAZE_t *maze, int16_t state, MAZE_Direction_t cross)
{
    const MAZE_Direction_t heading = state_heading(state);
    MAZE_Cell_t cell = state_cell(state);

    for (uint8_t count = 1U; count <= DIJKSTRA_MAX_MOVE; count++)
    {
        if (!step_is_known(maze, &cell, move_direction(MOVE_SLALOM, heading, cross, count - 1U))) return;
        if (count < 5U || (count % 2U) == 0U) continue;

        const uint8_t waves = (count - 1U) / 2U;
        const float cost = best_cost[state] + COST_SLALOM_ENTRY + COST_SLALOM_WAVE * (float)waves + COST_SLALOM_EXIT;

        relax(state_index(cell, heading), cost,
              (Parent_t){ .previous = state, .move = MOVE_SLALOM, .count = count, .cross = (uint8_t)cross });
    }
}

/* Follows the parents back from the goal, filling path from the end */
static uint16_t build_path(int16_t goal, MAZE_Cell_t *path, uint16_t max_cells)
{
    uint16_t length = 1U;
    for (int16_t state = goal; parents[state].previous != DIJKSTRA_NO_STATE; state = parents[state].previous)
    {
        length += parents[state].count;
    }

    if (length > max_cells) return 0U;

    uint16_t end = length;
    for (int16_t state = goal; parents[state].previous != DIJKSTRA_NO_STATE; state = parents[state].previous)
    {
        const Parent_t *parent = &parents[state];
        MAZE_Cell_t cell = state_cell(parent->previous);

        end -= parent->count;

        for (uint8_t step = 0U; step < parent->count; step++)
        {
            const MAZE_Direction_t direction = move_direction(parent->move, state_heading(parent->previous),
                                                              (MAZE_Direction_t)parent->cross, step);
            cell = maze_neighbor(cell.x, cell.y, direction);
            path[end + step] = cell;
        }
    }

    return length;
}

uint16_t dijkstra_find_path(const MAZE_t *maze, int8_t start_x, int8_t start_y, MAZE_Direction_t heading, DIJKSTRA_Goal_t is_goal, MAZE_Cell_t *path, uint16_t max_cells)
{
    if (maze == NULL || is_goal == NULL || path == NULL || max_cells < 2U) return 0U;
    if (!maze_in_bounds(start_x, start_y) || (uint32_t)heading > (uint32_t)MAZE_WEST) return 0U;

    for (int16_t i = 0; i < DIJKSTRA_STATE_COUNT; i++)
    {
        best_cost[i] = DIJKSTRA_INFINITY;
        parents[i].previous = DIJKSTRA_NO_STATE;
        finalized[i] = false;
        heap_position[i] = DIJKSTRA_NO_STATE;
    }
    heap_size = 0;

    path[0] = (MAZE_Cell_t){ start_x, start_y };
    relax(state_index(path[0], heading), 0.0f, (Parent_t){ .previous = DIJKSTRA_NO_STATE });

    while (heap_size > 0)
    {
        const int16_t state = heap_pop();
        const MAZE_Cell_t cell = state_cell(state);

        finalized[state] = true;

        if (is_goal(cell.x, cell.y)) return build_path(state, path, max_cells);

        const MAZE_Direction_t right = maze_turn(state_heading(state), MAZE_TURN_RIGHT);
        const MAZE_Direction_t left = maze_turn(state_heading(state), MAZE_TURN_LEFT);

        expand_turns(state);
        expand_straight(maze, state);
        expand_diagonal(maze, state, right);
        expand_diagonal(maze, state, left);
        expand_slalom(maze, state, right);
        expand_slalom(maze, state, left);
    }

    return 0U;
}

static bool is_center(int8_t x, int8_t y)
{
    return (x == MAZE_WIDTH / 2 - 1 || x == MAZE_WIDTH / 2) && (y == MAZE_HEIGHT / 2 - 1 || y == MAZE_HEIGHT / 2);
}

static bool is_start(int8_t x, int8_t y)
{
    return x == 0 && y == 0;
}

uint16_t dijkstra_find_path_to_center(const MAZE_t *maze, int8_t start_x, int8_t start_y, MAZE_Direction_t heading, MAZE_Cell_t *path, uint16_t max_cells)
{
    return dijkstra_find_path(maze, start_x, start_y, heading, is_center, path, max_cells);
}

uint16_t dijkstra_find_path_to_start(const MAZE_t *maze, int8_t start_x, int8_t start_y, MAZE_Direction_t heading, MAZE_Cell_t *path, uint16_t max_cells)
{
    return dijkstra_find_path(maze, start_x, start_y, heading, is_start, path, max_cells);
}
