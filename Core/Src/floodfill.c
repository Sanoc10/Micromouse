#pragma GCC optimize ("Os")

#include "floodfill.h"

#define FLOODFILL_UNREACHED 0xFFFFU

void FloodFill_Init(FloodFill_HandleTypeDef *floodfill)
{
    if (floodfill == 0)
    {
        return;
    }

    floodfill->state = FLOODFILL_STATE_IDLE;
    floodfill->goal_count = 0U;
    FloodFill_Start(floodfill);
    floodfill->state = FLOODFILL_STATE_IDLE;
}

void FloodFill_SetGoals(FloodFill_HandleTypeDef *floodfill, const FloodFill_Goal *goals, uint8_t goal_count)
{
    uint8_t i;

    if ((floodfill == 0) || (goals == 0))
    {
        return;
    }

    if (goal_count > 4U)
    {
        goal_count = 4U;
    }

    floodfill->goal_count = goal_count;
    for (i = 0U; i < goal_count; i++)
    {
        floodfill->goals[i] = goals[i];
    }
}

void FloodFill_Start(FloodFill_HandleTypeDef *floodfill)
{
    uint8_t y;
    uint8_t x;

    if (floodfill == 0)
    {
        return;
    }

    for (y = 0U; y < MM_MAZE_MAX_HEIGHT_CELLS; y++)
    {
        for (x = 0U; x < MM_MAZE_MAX_WIDTH_CELLS; x++)
        {
            floodfill->distance[y][x] = FLOODFILL_UNREACHED;
        }
    }

    floodfill->state = FLOODFILL_STATE_RUNNING;
}

void FloodFill_Step(FloodFill_HandleTypeDef *floodfill, const Maze_HandleTypeDef *maze)
{
    (void)maze;

    if (floodfill == 0)
    {
        return;
    }

    /*
     * Paso incremental del algoritmo flood fill.
     * Se implementara sin memoria dinamica usando arreglos estaticos.
     */
    if (floodfill->state == FLOODFILL_STATE_RUNNING)
    {
        floodfill->state = FLOODFILL_STATE_DONE;
    }
}

uint16_t FloodFill_GetDistance(const FloodFill_HandleTypeDef *floodfill, uint8_t x, uint8_t y)
{
    if ((floodfill == 0) || (x >= MM_MAZE_MAX_WIDTH_CELLS) || (y >= MM_MAZE_MAX_HEIGHT_CELLS))
    {
        return FLOODFILL_UNREACHED;
    }

    return floodfill->distance[y][x];
}

FloodFill_State FloodFill_GetState(const FloodFill_HandleTypeDef *floodfill)
{
    return (floodfill != 0) ? floodfill->state : FLOODFILL_STATE_IDLE;
}
