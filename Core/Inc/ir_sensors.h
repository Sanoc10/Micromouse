#ifndef IR_SENSORS_H
#define IR_SENSORS_H

#ifdef __cplusplus
extern "C" {
#endif

#include "micromouse_config.h"
#include "stm32f1xx_hal.h"
#include <stdint.h>

typedef enum
{
    /* Frontal izquierdo: emisor PB12 / receptor PB1 / ADC1_IN9. */
    IR_FRONT_LEFT = 0,
    /* Frontal derecho: emisor PB9 / receptor PA0 / ADC1_IN0. */
    IR_FRONT_RIGHT,
    /* Lateral izquierdo a 45 grados: emisor PB5 / receptor PB0 / ADC1_IN8. */
    IR_SIDE_LEFT,
    /* Lateral derecho a 45 grados: emisor PB8 / receptor PA3 / ADC1_IN3. */
    IR_SIDE_RIGHT
} IrSensor_Id;

typedef enum
{
    IR_STATE_IDLE = 0,
    IR_STATE_AMBIENT_SETTLE,
    IR_STATE_AMBIENT_SAMPLE,
    IR_STATE_EMITTER_ON,
    IR_STATE_EMITTER_SETTLE,
    IR_STATE_ACTIVE_SAMPLE,
    IR_STATE_EMITTER_OFF,
    IR_STATE_ERROR
} IrSensors_State;

typedef struct
{
    GPIO_TypeDef *emitter_port;
    uint16_t emitter_pin;
    uint8_t emitter_active_high;
    uint32_t adc_channel;
} IrSensor_Config;

typedef struct
{
    uint16_t ambient;
    uint16_t active;
    uint16_t corrected;
    uint16_t filtered;
} IRSensorData_t;

typedef struct
{
    ADC_HandleTypeDef *adc;
    IrSensor_Config sensors[MM_IR_SENSOR_COUNT];
    IRSensorData_t data[MM_IR_SENSOR_COUNT];
    IrSensors_State state;
    uint8_t current_sensor;
    uint32_t state_start_us;
    uint8_t cycle_complete;
    uint8_t error;
} IrSensors_HandleTypeDef;

void IrSensors_Init(IrSensors_HandleTypeDef *ir, ADC_HandleTypeDef *adc, const IrSensor_Config sensors[MM_IR_SENSOR_COUNT]);
void IrSensors_Update(IrSensors_HandleTypeDef *ir);
void IrSensors_Stop(IrSensors_HandleTypeDef *ir);
uint16_t IrSensors_GetRaw(const IrSensors_HandleTypeDef *ir, IrSensor_Id sensor);
uint16_t IrSensors_GetFiltered(const IrSensors_HandleTypeDef *ir, IrSensor_Id sensor);
IRSensorData_t IrSensors_GetData(const IrSensors_HandleTypeDef *ir, IrSensor_Id sensor);
IrSensors_State IrSensors_GetState(const IrSensors_HandleTypeDef *ir);
uint8_t IrSensors_IsCycleComplete(const IrSensors_HandleTypeDef *ir);
uint8_t IrSensors_HasError(const IrSensors_HandleTypeDef *ir);
uint16_t IrSensors_GetAmbient(const IrSensors_HandleTypeDef *ir, IrSensor_Id sensor);
uint16_t IrSensors_GetActive(const IrSensors_HandleTypeDef *ir, IrSensor_Id sensor);
uint16_t IrSensors_GetReflected(const IrSensors_HandleTypeDef *ir, IrSensor_Id sensor);
uint8_t IrSensors_ReadReceiverNow(IrSensors_HandleTypeDef *ir, IrSensor_Id sensor, uint16_t *value);
uint8_t IrSensors_ReadReflectedNow(IrSensors_HandleTypeDef *ir, IrSensor_Id sensor, uint16_t *value);
uint8_t IrSensors_SetEmitterActiveHigh(IrSensors_HandleTypeDef *ir, IrSensor_Id sensor, uint8_t active_high);

/* Alias con el nombre solicitado para este modulo. */
void IRSensors_Init(IrSensors_HandleTypeDef *ir, ADC_HandleTypeDef *adc, const IrSensor_Config sensors[MM_IR_SENSOR_COUNT]);
void IRSensors_Update(IrSensors_HandleTypeDef *ir);
void IRSensors_Stop(IrSensors_HandleTypeDef *ir);
uint16_t IRSensors_GetRaw(const IrSensors_HandleTypeDef *ir, IrSensor_Id sensor);
uint16_t IRSensors_GetFiltered(const IrSensors_HandleTypeDef *ir, IrSensor_Id sensor);

#ifdef __cplusplus
}
#endif

#endif /* IR_SENSORS_H */
