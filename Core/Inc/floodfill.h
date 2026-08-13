#ifndef FLOODFILL_H
#define FLOODFILL_H

#ifdef __cplusplus
extern "C" {
#endif

#include "maze.h"
#include <stdint.h>

typedef enum
{
    FLOODFILL_STATE_IDLE = 0,
    FLOODFILL_STATE_RUNNING,
    FLOODFILL_STATE_DONE
} FloodFill_State;

typedef struct
{
    uint8_t x;
    uint8_t y;
} FloodFill_Goal;

typedef struct
{
    FloodFill_State state;
    uint16_t distance[MM_MAZE_MAX_HEIGHT_CELLS][MM_MAZE_MAX_WIDTH_CELLS];
    FloodFill_Goal goals[4];
    uint8_t goal_count;
} FloodFill_HandleTypeDef;

void FloodFill_Init(FloodFill_HandleTypeDef *floodfill);
void FloodFill_SetGoals(FloodFill_HandleTypeDef *floodfill, const FloodFill_Goal *goals, uint8_t goal_count);
void FloodFill_Start(FloodFill_HandleTypeDef *floodfill);
void FloodFill_Step(FloodFill_HandleTypeDef *floodfill, const Maze_HandleTypeDef *maze);
uint16_t FloodFill_GetDistance(const FloodFill_HandleTypeDef *floodfill, uint8_t x, uint8_t y);
FloodFill_State FloodFill_GetState(const FloodFill_HandleTypeDef *floodfill);

#ifdef __cplusplus
}
#endif

#endif /* FLOODFILL_H */
