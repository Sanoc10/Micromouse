#ifndef FRONT_ALIGNMENT_H
#define FRONT_ALIGNMENT_H

#ifdef __cplusplus
extern "C" {
#endif

#include "ir_sensors.h"
#include "wall_detection.h"
#include <stdint.h>

/*
 * Cuadre frontal del Micromouse.
 *
 * Este modulo usa solo los sensores frontales FL y FR para acercarse a una
 * pared frontal y dejar el robot perpendicular a ella. No mide celdas ni toma
 * decisiones de navegacion.
 */

typedef enum
{
    FRONT_ALIGN_STATE_IDLE = 0,
    FRONT_ALIGN_STATE_APPROACH,
    FRONT_ALIGN_STATE_ALIGNING,
    FRONT_ALIGN_STATE_HOLDING,
    FRONT_ALIGN_STATE_FINISHED,
    FRONT_ALIGN_STATE_ERROR
} FrontAlignment_State;

typedef enum
{
    FRONT_ALIGN_ERROR_NONE = 0x00,
    FRONT_ALIGN_ERROR_NOT_READY = 0x01,
    FRONT_ALIGN_ERROR_NO_FRONT_WALL = 0x02,
    FRONT_ALIGN_ERROR_TIMEOUT = 0x04
} FrontAlignment_ErrorFlags;

typedef struct
{
    int16_t approach_pwm;
    int16_t align_pwm;
    int16_t reverse_pwm;
    int16_t max_correction;
    uint16_t target_band;
    /* Compensacion angular en cuentas ADC: objetivo = FR - FL. */
    int16_t angle_band;
} FrontAlignment_Config;

typedef struct
{
    FrontAlignment_State state;
    uint8_t error_flags;
    uint16_t front_left;
    uint16_t front_right;
    uint16_t target_left;
    uint16_t target_right;
    int16_t front_error;
    int16_t correction;
    int16_t left_pwm;
    int16_t right_pwm;
    uint8_t stable_count;
} FrontAlignment_Progress;

typedef struct
{
    IrSensors_HandleTypeDef *ir;
    WallDetection_HandleTypeDef *wall_detection;
    FrontAlignment_Config config;
    FrontAlignment_Progress progress;
} FrontAlignment_HandleTypeDef;

void FrontAlignment_Init(FrontAlignment_HandleTypeDef *front_alignment,
                         IrSensors_HandleTypeDef *ir,
                         WallDetection_HandleTypeDef *wall_detection);
void FrontAlignment_Start(FrontAlignment_HandleTypeDef *front_alignment);
void FrontAlignment_Update(FrontAlignment_HandleTypeDef *front_alignment,
                           float dt_seconds,
                           uint32_t now_ms);
void FrontAlignment_Abort(FrontAlignment_HandleTypeDef *front_alignment);
uint8_t FrontAlignment_IsBusy(const FrontAlignment_HandleTypeDef *front_alignment);
uint8_t FrontAlignment_IsFinished(const FrontAlignment_HandleTypeDef *front_alignment);
uint8_t FrontAlignment_HasError(const FrontAlignment_HandleTypeDef *front_alignment);
FrontAlignment_State FrontAlignment_GetState(const FrontAlignment_HandleTypeDef *front_alignment);
uint8_t FrontAlignment_GetErrorFlags(const FrontAlignment_HandleTypeDef *front_alignment);
FrontAlignment_Progress FrontAlignment_GetProgress(const FrontAlignment_HandleTypeDef *front_alignment);
FrontAlignment_Config FrontAlignment_GetConfig(const FrontAlignment_HandleTypeDef *front_alignment);
void FrontAlignment_SetConfig(FrontAlignment_HandleTypeDef *front_alignment,
                              const FrontAlignment_Config *config);

#ifdef __cplusplus
}
#endif

#endif /* FRONT_ALIGNMENT_H */
