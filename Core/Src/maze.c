#pragma GCC optimize ("Os")

#include "maze.h"

void Maze_Init(Maze_HandleTypeDef *maze, uint8_t width, uint8_t height)
{
    if (maze == 0)
    {
        return;
    }

    maze->width = (width <= MM_MAZE_MAX_WIDTH_CELLS) ? width : MM_MAZE_MAX_WIDTH_CELLS;
    maze->height = (height <= MM_MAZE_MAX_HEIGHT_CELLS) ? height : MM_MAZE_MAX_HEIGHT_CELLS;
    Maze_Clear(maze);
}

void Maze_Clear(Maze_HandleTypeDef *maze)
{
    uint8_t y;
    uint8_t x;

    if (maze == 0)
    {
        return;
    }

    for (y = 0U; y < MM_MAZE_MAX_HEIGHT_CELLS; y++)
    {
        for (x = 0U; x < MM_MAZE_MAX_WIDTH_CELLS; x++)
        {
            maze->cells[y][x].walls = 0U;
            maze->cells[y][x].known_walls = 0U;
            maze->cells[y][x].visited = 0U;
        }
    }
}

void Maze_SetWall(Maze_HandleTypeDef *maze, uint8_t x, uint8_t y, Maze_Wall wall, uint8_t exists)
{
    if ((maze == 0) || (Maze_IsInside(maze, x, y) == 0U))
    {
        return;
    }

    maze->cells[y][x].known_walls |= wall;

    if (exists != 0U)
    {
        maze->cells[y][x].walls |= wall;
    }
    else
    {
        maze->cells[y][x].walls &= (uint8_t)(~wall);
    }
}

void Maze_MarkVisited(Maze_HandleTypeDef *maze, uint8_t x, uint8_t y)
{
    if ((maze != 0) && (Maze_IsInside(maze, x, y) != 0U))
    {
        maze->cells[y][x].visited = 1U;
    }
}

uint8_t Maze_IsInside(const Maze_HandleTypeDef *maze, uint8_t x, uint8_t y)
{
    return ((maze != 0) && (x < maze->width) && (y < maze->height)) ? 1U : 0U;
}

const Maze_Cell *Maze_GetCell(const Maze_HandleTypeDef *maze, uint8_t x, uint8_t y)
{
    if ((maze == 0) || (Maze_IsInside(maze, x, y) == 0U))
    {
        return 0;
    }

    return &maze->cells[y][x];
}
