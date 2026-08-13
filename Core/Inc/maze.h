#ifndef MAZE_H
#define MAZE_H

#ifdef __cplusplus
extern "C" {
#endif

#include "micromouse_config.h"
#include "pose.h"
#include <stdint.h>

typedef enum
{
    MAZE_WALL_NORTH = 0x01,
    MAZE_WALL_EAST  = 0x02,
    MAZE_WALL_SOUTH = 0x04,
    MAZE_WALL_WEST  = 0x08
} Maze_Wall;

typedef struct
{
    uint8_t walls;
    uint8_t known_walls;
    uint8_t visited;
} Maze_Cell;

typedef struct
{
    Maze_Cell cells[MM_MAZE_MAX_HEIGHT_CELLS][MM_MAZE_MAX_WIDTH_CELLS];
    uint8_t width;
    uint8_t height;
} Maze_HandleTypeDef;

void Maze_Init(Maze_HandleTypeDef *maze, uint8_t width, uint8_t height);
void Maze_Clear(Maze_HandleTypeDef *maze);
void Maze_SetWall(Maze_HandleTypeDef *maze, uint8_t x, uint8_t y, Maze_Wall wall, uint8_t exists);
void Maze_MarkVisited(Maze_HandleTypeDef *maze, uint8_t x, uint8_t y);
uint8_t Maze_IsInside(const Maze_HandleTypeDef *maze, uint8_t x, uint8_t y);
const Maze_Cell *Maze_GetCell(const Maze_HandleTypeDef *maze, uint8_t x, uint8_t y);

#ifdef __cplusplus
}
#endif

#endif /* MAZE_H */
