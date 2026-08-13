#pragma GCC optimize ("Os")

#include "micromouse.h"
#include "calibration_storage.h"
#include "main.h"
#include "micromouse_config.h"

void Micromouse_Init(Micromouse_HandleTypeDef *micromouse, const Micromouse_Hardware *hardware)
{
    WallDetection_Thresholds wall_thresholds;
    IrSensor_Config ir_config[MM_IR_SENSOR_COUNT];
    Slalom_Config slalom_config;
    FrontAlignment_Config front_alignment_config;

    if ((micromouse == 0) || (hardware == 0))
    {
        return;
    }

    micromouse->state = MICROMOUSE_STATE_WAIT_START;
    micromouse->start_requested = 0U;

    (void)hardware->left_pwm_timer;
    (void)hardware->right_pwm_timer;

    Motors_Init();
    Encoder_Init();
    CalibrationStorage_Init();
    /*
     * PB13 tambien aparece como CS en CubeMX. Se deja inactivo para evitar
     * que otro dispositivo SPI pueda sostener MISO mientras usamos PA4.
     */
    HAL_GPIO_WritePin(CS_MPUB13_GPIO_Port, CS_MPUB13_Pin, GPIO_PIN_SET);
    Gyro_Init(&micromouse->gyro, hardware->gyro_spi, CS_MPU_GPIO_Port, CS_MPU_Pin);

    /*
     * Asociacion fisica de izquierda a derecha mirando el robot desde atras
     * hacia adelante:
     *   1) Frontal izquierdo: emisor PB12 / receptor PB1 / ADC1_IN9
     *   2) Lateral izquierdo: emisor PB5  / receptor PB0 / ADC1_IN8
     *   3) Lateral derecho:   emisor PB8  / receptor PA3 / ADC1_IN3
     *   4) Frontal derecho:   emisor PB9  / receptor PA0 / ADC1_IN0
     */
    ir_config[IR_FRONT_LEFT].emitter_port = IR_4_GPIO_Port;
    ir_config[IR_FRONT_LEFT].emitter_pin = IR_4_Pin;
    ir_config[IR_FRONT_LEFT].emitter_active_high = MM_IR_FL_EMITTER_ACTIVE_HIGH;
    ir_config[IR_FRONT_LEFT].adc_channel = ADC_CHANNEL_9;
    ir_config[IR_SIDE_LEFT].emitter_port = IR_1_GPIO_Port;
    ir_config[IR_SIDE_LEFT].emitter_pin = IR_1_Pin;
    ir_config[IR_SIDE_LEFT].emitter_active_high = MM_IR_SL_EMITTER_ACTIVE_HIGH;
    ir_config[IR_SIDE_LEFT].adc_channel = ADC_CHANNEL_8;
    ir_config[IR_SIDE_RIGHT].emitter_port = IR_2_GPIO_Port;
    ir_config[IR_SIDE_RIGHT].emitter_pin = IR_2_Pin;
    ir_config[IR_SIDE_RIGHT].emitter_active_high = MM_IR_SR_EMITTER_ACTIVE_HIGH;
    ir_config[IR_SIDE_RIGHT].adc_channel = ADC_CHANNEL_3;
    ir_config[IR_FRONT_RIGHT].emitter_port = IR_3_GPIO_Port;
    ir_config[IR_FRONT_RIGHT].emitter_pin = IR_3_Pin;
    ir_config[IR_FRONT_RIGHT].emitter_active_high = MM_IR_FR_EMITTER_ACTIVE_HIGH;
    ir_config[IR_FRONT_RIGHT].adc_channel = ADC_CHANNEL_0;
    IrSensors_Init(&micromouse->ir_sensors, hardware->adc, ir_config);

    CalibrationStorage_GetWallThresholds(&wall_thresholds);
    WallDetection_Init(&micromouse->wall_detection, &wall_thresholds);

    Pose_Init(&micromouse->pose, MM_START_X_CELL, MM_START_Y_CELL, POSE_DIR_NORTH);
    Maze_Init(&micromouse->maze, MM_MAZE_MAX_WIDTH_CELLS, MM_MAZE_MAX_HEIGHT_CELLS);
    FloodFill_Init(&micromouse->floodfill);
    Motion_Init(&micromouse->motion, 0, 0, &micromouse->gyro);
    Motion_SetWallDetection(&micromouse->motion, &micromouse->wall_detection);
    Slalom_Init(&micromouse->slalom, &micromouse->gyro, &micromouse->wall_detection);
    slalom_config = CalibrationStorage_GetSlalomConfig();
    Slalom_SetConfig(&micromouse->slalom, &slalom_config);
    Autodrive_Init(&micromouse->autodrive,
                   &micromouse->motion,
                   &micromouse->slalom,
                   &micromouse->wall_detection);
    FrontAlignment_Init(&micromouse->front_alignment,
                        &micromouse->ir_sensors,
                        &micromouse->wall_detection);
    front_alignment_config = CalibrationStorage_GetFrontAlignmentConfig();
    FrontAlignment_SetConfig(&micromouse->front_alignment, &front_alignment_config);
    Exploration_Init(&micromouse->exploration,
                     &micromouse->maze,
                     &micromouse->floodfill,
                     &micromouse->pose,
                     &micromouse->motion,
                     &micromouse->wall_detection);
    Route_Init(&micromouse->route);
    Telemetry_Init(&micromouse->telemetry, hardware->debug_uart, MM_TELEMETRY_PERIOD_MS);
}

void Micromouse_Update(Micromouse_HandleTypeDef *micromouse, uint32_t now_ms)
{
    if (micromouse == 0)
    {
        return;
    }

    Gyro_Update(&micromouse->gyro, ((float)MM_CONTROL_PERIOD_MS) / 1000.0f);

    /* Maquina de estados principal; la logica completa se agregara despues. */
    switch (micromouse->state)
    {
    case MICROMOUSE_STATE_WAIT_START:
        IrSensors_Stop(&micromouse->ir_sensors);
        if (micromouse->start_requested != 0U)
        {
            micromouse->start_requested = 0U;
            Exploration_Start(&micromouse->exploration);
            micromouse->state = MICROMOUSE_STATE_EXPLORE;
        }
        break;
    case MICROMOUSE_STATE_EXPLORE:
        IrSensors_Update(&micromouse->ir_sensors);
        WallDetection_Update(&micromouse->wall_detection, &micromouse->ir_sensors);
        Exploration_Update(&micromouse->exploration);
        break;
    case MICROMOUSE_STATE_PLAN_FAST_RUN:
        IrSensors_Stop(&micromouse->ir_sensors);
        Route_Update(&micromouse->route);
        break;
    case MICROMOUSE_STATE_FAST_RUN:
        IrSensors_Update(&micromouse->ir_sensors);
        WallDetection_Update(&micromouse->wall_detection, &micromouse->ir_sensors);
        break;
    case MICROMOUSE_STATE_STOPPED:
    case MICROMOUSE_STATE_INIT:
    case MICROMOUSE_STATE_ERROR:
    default:
        IrSensors_Stop(&micromouse->ir_sensors);
        break;
    }

    Motion_Update(&micromouse->motion, ((float)MM_CONTROL_PERIOD_MS) / 1000.0f);
    Slalom_Update(&micromouse->slalom, ((float)MM_CONTROL_PERIOD_MS) / 1000.0f);
    FrontAlignment_Update(&micromouse->front_alignment,
                          ((float)MM_CONTROL_PERIOD_MS) / 1000.0f,
                          now_ms);
    Telemetry_Update(&micromouse->telemetry, now_ms);
}

void Micromouse_RequestStart(Micromouse_HandleTypeDef *micromouse)
{
    if (micromouse != 0)
    {
        micromouse->start_requested = 1U;
    }
}

void Micromouse_Stop(Micromouse_HandleTypeDef *micromouse)
{
    if (micromouse == 0)
    {
        return;
    }

    Motion_Stop(&micromouse->motion);
    Slalom_Abort(&micromouse->slalom);
    Autodrive_Abort(&micromouse->autodrive);
    FrontAlignment_Abort(&micromouse->front_alignment);
    IrSensors_Stop(&micromouse->ir_sensors);
    micromouse->state = MICROMOUSE_STATE_STOPPED;
}

Micromouse_State Micromouse_GetState(const Micromouse_HandleTypeDef *micromouse)
{
    return (micromouse != 0) ? micromouse->state : MICROMOUSE_STATE_ERROR;
}
