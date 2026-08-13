#ifndef ENCODER_CALIBRATION_H
#define ENCODER_CALIBRATION_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

/*
 * Rutina no bloqueante para estimar pulsos de encoder por celda.
 * Se ejecuta solo si MM_ENCODER_CALIBRATION_ENABLE esta activo.
 */

typedef enum
{
    ENCODER_CAL_STATE_IDLE = 0,
    ENCODER_CAL_STATE_RUNNING,
    ENCODER_CAL_STATE_BRAKING,
    ENCODER_CAL_STATE_REPORTING,
    ENCODER_CAL_STATE_DONE,
    ENCODER_CAL_STATE_TIMEOUT,
    ENCODER_CAL_STATE_STALLED
} EncoderCalibrationState_t;

void EncoderCalibration_Init(void);
void EncoderCalibration_Start(void);
void EncoderCalibration_StartCells(uint8_t cells);
void EncoderCalibration_StartCellsPwm(uint8_t cells, int16_t pwm);
void EncoderCalibration_SetPwm(int16_t pwm);
int16_t EncoderCalibration_GetPwm(void);
void EncoderCalibration_Update(uint32_t now_ms);
EncoderCalibrationState_t EncoderCalibration_GetState(void);
uint8_t EncoderCalibration_IsBusy(void);
void EncoderCalibration_Abort(void);

#ifdef __cplusplus
}
#endif

#endif /* ENCODER_CALIBRATION_H */
