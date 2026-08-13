#ifndef AUTODRIVE_H
#define AUTODRIVE_H

#ifdef __cplusplus
extern "C" {
#endif

#include "motion.h"
#include "slalom.h"
#include "wall_detection.h"
#include <stdint.h>

/*
 * Movimiento autonomo reactivo.
 *
 * Este modulo no guarda mapa ni explora con Flood Fill. Solo lee paredes y
 * encadena movimientos ya calibrados para probar el robot dentro del laberinto.
 */

typedef enum
{
    AUTODRIVE_STATE_IDLE = 0,
    AUTODRIVE_STATE_OBSERVE,
    AUTODRIVE_STATE_START_FORWARD,
    AUTODRIVE_STATE_WAIT_FORWARD,
    AUTODRIVE_STATE_START_SLALOM,
    AUTODRIVE_STATE_WAIT_SLALOM,
    AUTODRIVE_STATE_START_U_TURN,
    AUTODRIVE_STATE_WAIT_U_TURN,
    AUTODRIVE_STATE_FINISHED,
    AUTODRIVE_STATE_ERROR
} Autodrive_State;

typedef enum
{
    AUTODRIVE_ACTION_NONE = 0,
    AUTODRIVE_ACTION_FORWARD,
    AUTODRIVE_ACTION_LEFT,
    AUTODRIVE_ACTION_RIGHT,
    AUTODRIVE_ACTION_U_TURN_LEFT,
    AUTODRIVE_ACTION_U_TURN_RIGHT
} Autodrive_Action;

typedef enum
{
    AUTODRIVE_ERROR_NONE = 0x00,
    AUTODRIVE_ERROR_NOT_READY = 0x01,
    AUTODRIVE_ERROR_MOTION = 0x02,
    AUTODRIVE_ERROR_SLALOM = 0x04,
    AUTODRIVE_ERROR_LIMIT = 0x08
} Autodrive_ErrorFlags;

typedef struct
{
    Autodrive_State state;
    Autodrive_Action action;
    uint8_t left_wall;
    uint8_t front_wall;
    uint8_t right_wall;
    uint16_t action_count;
    uint8_t error_flags;
} Autodrive_Progress;

typedef struct
{
    Motion_HandleTypeDef *motion;
    Slalom_HandleTypeDef *slalom;
    WallDetection_HandleTypeDef *wall_detection;
    Autodrive_Progress progress;
    uint32_t state_start_ms;
    Slalom_Direction pending_slalom_direction;
    int16_t pending_turn_degrees;
    uint8_t next_u_turn_right;
} Autodrive_HandleTypeDef;

void Autodrive_Init(Autodrive_HandleTypeDef *autodrive,
                    Motion_HandleTypeDef *motion,
                    Slalom_HandleTypeDef *slalom,
                    WallDetection_HandleTypeDef *wall_detection);
void Autodrive_Start(Autodrive_HandleTypeDef *autodrive, uint32_t now_ms);
void Autodrive_Update(Autodrive_HandleTypeDef *autodrive, uint32_t now_ms);
void Autodrive_Abort(Autodrive_HandleTypeDef *autodrive);
uint8_t Autodrive_IsBusy(const Autodrive_HandleTypeDef *autodrive);
uint8_t Autodrive_HasError(const Autodrive_HandleTypeDef *autodrive);
Autodrive_State Autodrive_GetState(const Autodrive_HandleTypeDef *autodrive);
Autodrive_Progress Autodrive_GetProgress(const Autodrive_HandleTypeDef *autodrive);

#ifdef __cplusplus
}
#endif

#endif /* AUTODRIVE_H */
