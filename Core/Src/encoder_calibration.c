#pragma GCC optimize ("Os")

#include "encoder_calibration.h"
#include "calibration_storage.h"
#include "encoder.h"
#include "micromouse_config.h"
#include "motors.h"
#include "stm32f1xx_hal.h"
#include <limits.h>
#if MM_ENCODER_CALIBRATION_ENABLE
#include <stdio.h>
#endif

#if MM_ENCODER_CALIBRATION_ENABLE
extern UART_HandleTypeDef huart1;
#endif

static EncoderCalibrationState_t encoder_cal_state = ENCODER_CAL_STATE_IDLE;
#if MM_ENCODER_CALIBRATION_ENABLE
static uint32_t encoder_cal_start_ms = 0U;
static uint32_t encoder_cal_brake_start_ms = 0U;
static uint32_t encoder_cal_last_motion_ms = 0U;
static int32_t encoder_cal_last_average = 0;
static uint8_t encoder_cal_test_cells = MM_ENCODER_CALIBRATION_TEST_CELLS;
static int16_t encoder_cal_pwm = MM_ENCODER_CALIBRATION_PWM;
static uint8_t encoder_cal_report_sent = 0U;
static uint8_t encoder_cal_tx_buffer[MM_ENCODER_CAL_TX_BUFFER_SIZE];
#endif

#if MM_ENCODER_CALIBRATION_ENABLE
static int32_t EncoderCalibration_Abs32(int32_t value)
{
    if (value == INT32_MIN)
    {
        return INT32_MAX;
    }
    return (value < 0) ? -value : value;
}

static int32_t EncoderCalibration_TargetPulses(void)
{
    return (int32_t)(CalibrationStorage_GetEncoderCountsPerCell() *
                     (uint32_t)encoder_cal_test_cells);
}

static int16_t EncoderCalibration_LimitPwm(int16_t pwm)
{
    if (pwm < MM_ENCODER_CALIBRATION_PWM_MIN)
    {
        return MM_ENCODER_CALIBRATION_PWM_MIN;
    }
    if (pwm > MM_ENCODER_CALIBRATION_PWM_MAX)
    {
        return MM_ENCODER_CALIBRATION_PWM_MAX;
    }
    return pwm;
}
#endif

void EncoderCalibration_Init(void)
{
    encoder_cal_state = ENCODER_CAL_STATE_IDLE;
#if MM_ENCODER_CALIBRATION_ENABLE
    CalibrationStorage_Init();
    encoder_cal_start_ms = 0U;
    encoder_cal_brake_start_ms = 0U;
    encoder_cal_last_motion_ms = 0U;
    encoder_cal_last_average = 0;
    encoder_cal_test_cells = MM_ENCODER_CALIBRATION_TEST_CELLS;
    encoder_cal_pwm = EncoderCalibration_LimitPwm(CalibrationStorage_GetEncoderCalibrationPwm());
    encoder_cal_report_sent = 0U;
#endif
}

void EncoderCalibration_Start(void)
{
    EncoderCalibration_StartCells(MM_ENCODER_CALIBRATION_TEST_CELLS);
}

void EncoderCalibration_StartCells(uint8_t cells)
{
    EncoderCalibration_StartCellsPwm(cells, encoder_cal_pwm);
}

void EncoderCalibration_StartCellsPwm(uint8_t cells, int16_t pwm)
{
#if MM_ENCODER_CALIBRATION_ENABLE
    if ((cells != 1U) && (cells != 3U) && (cells != 5U))
    {
        cells = MM_ENCODER_CALIBRATION_TEST_CELLS;
    }

    encoder_cal_pwm = EncoderCalibration_LimitPwm(pwm);

    Encoder_Reset();
    Motors_Enable();
    Motors_Set(encoder_cal_pwm, encoder_cal_pwm);

    encoder_cal_test_cells = cells;
    encoder_cal_state = ENCODER_CAL_STATE_RUNNING;
    encoder_cal_start_ms = HAL_GetTick();
    encoder_cal_last_motion_ms = encoder_cal_start_ms;
    encoder_cal_last_average = 0;
    encoder_cal_report_sent = 0U;
#endif
}

void EncoderCalibration_SetPwm(int16_t pwm)
{
#if MM_ENCODER_CALIBRATION_ENABLE
    encoder_cal_pwm = EncoderCalibration_LimitPwm(pwm);
#else
    (void)pwm;
#endif
}

int16_t EncoderCalibration_GetPwm(void)
{
#if MM_ENCODER_CALIBRATION_ENABLE
    return encoder_cal_pwm;
#else
    return MM_ENCODER_CALIBRATION_PWM;
#endif
}

void EncoderCalibration_Update(uint32_t now_ms)
{
#if MM_ENCODER_CALIBRATION_ENABLE
    EncoderSnapshot_t snapshot;
    int32_t average;
    int32_t target_pulses;
    int32_t calculated_per_cell;
    CalibrationStorageStatus_t save_status;
    int length;

    switch (encoder_cal_state)
    {
    case ENCODER_CAL_STATE_RUNNING:
        snapshot = Encoder_GetSnapshot();
        average = EncoderCalibration_Abs32((int32_t)(((int64_t)snapshot.left + (int64_t)snapshot.right) / 2));
        target_pulses = EncoderCalibration_TargetPulses();

        if (average != encoder_cal_last_average)
        {
            encoder_cal_last_average = average;
            encoder_cal_last_motion_ms = now_ms;
        }

        if (average >= target_pulses)
        {
            Motors_Set(0, 0);
            Motors_Brake();
            encoder_cal_brake_start_ms = now_ms;
            encoder_cal_state = ENCODER_CAL_STATE_BRAKING;
        }
        else if ((now_ms - encoder_cal_start_ms) >= MM_ENCODER_CALIBRATION_TIMEOUT_MS)
        {
            Motors_Set(0, 0);
            Motors_Brake();
            encoder_cal_state = ENCODER_CAL_STATE_TIMEOUT;
        }
        else if ((now_ms - encoder_cal_last_motion_ms) >= MM_ENCODER_CALIBRATION_STALL_TIMEOUT_MS)
        {
            Motors_Set(0, 0);
            Motors_Brake();
            encoder_cal_state = ENCODER_CAL_STATE_STALLED;
        }
        break;

    case ENCODER_CAL_STATE_BRAKING:
        if ((now_ms - encoder_cal_brake_start_ms) >= MM_ENCODER_CALIBRATION_BRAKE_MS)
        {
            Motors_Disable();
            encoder_cal_state = ENCODER_CAL_STATE_REPORTING;
        }
        break;

    case ENCODER_CAL_STATE_REPORTING:
    case ENCODER_CAL_STATE_TIMEOUT:
    case ENCODER_CAL_STATE_STALLED:
        if ((encoder_cal_report_sent == 0U) && (huart1.gState == HAL_UART_STATE_READY))
        {
            snapshot = Encoder_GetSnapshot();
            average = Encoder_GetAverage();
            calculated_per_cell = average / (int32_t)encoder_cal_test_cells;
            save_status = CAL_STORAGE_STATUS_INVALID;

            if (encoder_cal_state == ENCODER_CAL_STATE_REPORTING)
            {
                save_status = CalibrationStorage_SetEncoderCalibration((uint32_t)EncoderCalibration_Abs32(calculated_per_cell),
                                                                       encoder_cal_pwm,
                                                                       encoder_cal_test_cells);
            }

            length = snprintf((char *)encoder_cal_tx_buffer,
                              sizeof(encoder_cal_tx_buffer),
                              "CAL ENC N:%u PWM:%d L:%ld R:%ld AVG:%ld DIF:%ld CELL:%ld STATE:%u SAVE:%u\r\n",
                              (unsigned int)encoder_cal_test_cells,
                              (int)encoder_cal_pwm,
                              (long)snapshot.left,
                              (long)snapshot.right,
                              (long)average,
                              (long)Encoder_GetDifference(),
                              (long)calculated_per_cell,
                              (unsigned int)encoder_cal_state,
                              (unsigned int)save_status);

            if ((length > 0) && ((uint32_t)length < sizeof(encoder_cal_tx_buffer)))
            {
                (void)HAL_UART_Transmit_IT(&huart1, encoder_cal_tx_buffer, (uint16_t)length);
                encoder_cal_report_sent = 1U;
                encoder_cal_state = ENCODER_CAL_STATE_DONE;
            }
        }
        break;

    case ENCODER_CAL_STATE_IDLE:
    case ENCODER_CAL_STATE_DONE:
    default:
        break;
    }
#else
    (void)now_ms;
#endif
}

EncoderCalibrationState_t EncoderCalibration_GetState(void)
{
    return encoder_cal_state;
}

uint8_t EncoderCalibration_IsBusy(void)
{
#if MM_ENCODER_CALIBRATION_ENABLE
    return ((encoder_cal_state == ENCODER_CAL_STATE_RUNNING) ||
            (encoder_cal_state == ENCODER_CAL_STATE_BRAKING) ||
            (encoder_cal_state == ENCODER_CAL_STATE_REPORTING) ||
            (encoder_cal_state == ENCODER_CAL_STATE_TIMEOUT) ||
            (encoder_cal_state == ENCODER_CAL_STATE_STALLED))
               ? 1U
               : 0U;
#else
    return 0U;
#endif
}

void EncoderCalibration_Abort(void)
{
#if MM_ENCODER_CALIBRATION_ENABLE
    Motors_Set(0, 0);
    Motors_Brake();
    Motors_Disable();

    encoder_cal_state = ENCODER_CAL_STATE_IDLE;
    encoder_cal_start_ms = 0U;
    encoder_cal_brake_start_ms = 0U;
    encoder_cal_last_motion_ms = 0U;
    encoder_cal_last_average = 0;
    encoder_cal_report_sent = 1U;
#endif
}
