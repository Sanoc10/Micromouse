#pragma GCC optimize ("Os")

#include "ir_sensors.h"

/*
 * Lectura secuencial de sensores IR analogicos.
 *
 * Asociacion logica usada por el firmware, de izquierda a derecha mirando el
 * robot desde atras hacia adelante:
 *   IR_FRONT_LEFT:  receptor PB1 / ADC1_IN9 con emisor PB12 / IR_4
 *   IR_SIDE_LEFT:   receptor PB0 / ADC1_IN8 con emisor PB5  / IR_1
 *   IR_SIDE_RIGHT:  receptor PA3 / ADC1_IN3 con emisor PB8  / IR_2
 *   IR_FRONT_RIGHT: receptor PA0 / ADC1_IN0 con emisor PB9  / IR_3
 *
 * La maquina de estados evita encender todos los emisores a la vez para
 * reducir interferencia optica y consumo instantaneo.
 */

static uint32_t IrSensors_Micros(void)
{
    if ((CoreDebug->DEMCR & CoreDebug_DEMCR_TRCENA_Msk) != 0U)
    {
        return DWT->CYCCNT / (HAL_RCC_GetHCLKFreq() / 1000000U);
    }

    return HAL_GetTick() * 1000U;
}

static void IrSensors_EnableMicros(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0U;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

static uint8_t IrSensors_ElapsedUs(uint32_t start_us, uint32_t delay_us)
{
    return ((uint32_t)(IrSensors_Micros() - start_us) >= delay_us) ? 1U : 0U;
}

static void IrSensors_SetEmitter(const IrSensor_Config *sensor, GPIO_PinState state)
{
    if ((sensor != 0) && (sensor->emitter_port != 0))
    {
        GPIO_PinState pin_state = state;

        if (sensor->emitter_active_high == 0U)
        {
            pin_state = (state == GPIO_PIN_SET) ? GPIO_PIN_RESET : GPIO_PIN_SET;
        }

        HAL_GPIO_WritePin(sensor->emitter_port, sensor->emitter_pin, pin_state);
    }
}

static void IrSensors_AllEmittersOff(IrSensors_HandleTypeDef *ir)
{
    uint8_t i;

    if (ir == 0)
    {
        return;
    }

    for (i = 0U; i < MM_IR_SENSOR_COUNT; i++)
    {
        IrSensors_SetEmitter(&ir->sensors[i], GPIO_PIN_RESET);
    }
}

static uint8_t IrSensors_IsValidSensor(IrSensor_Id sensor)
{
    return ((uint8_t)sensor < MM_IR_SENSOR_COUNT) ? 1U : 0U;
}

static uint16_t IrSensors_Filter(uint16_t previous, uint16_t corrected)
{
    uint32_t alpha_num = MM_IR_FILTER_ALPHA_NUM;
    uint32_t alpha_den = MM_IR_FILTER_ALPHA_DEN;
    uint32_t filtered;

    if ((alpha_den == 0U) || (alpha_num >= alpha_den))
    {
        return corrected;
    }

    filtered = (((uint32_t)previous * (alpha_den - alpha_num)) +
                ((uint32_t)corrected * alpha_num)) /
               alpha_den;

    return (filtered > 4095U) ? 4095U : (uint16_t)filtered;
}

static HAL_StatusTypeDef IrSensors_ConfigAdcSingleMode(IrSensors_HandleTypeDef *ir)
{
    if ((ir == 0) || (ir->adc == 0))
    {
        return HAL_ERROR;
    }

    /*
     * CubeMX inicializa ADC1 en modo scan porque existen cuatro entradas
     * analogicas. Para este modulo conviene usar conversion unica: cada sensor
     * enciende solo su emisor y luego lee solamente su receptor. Asi evitamos
     * depender de DMA o de la lectura exacta de los ranks del scan.
     */
    (void)HAL_ADC_Stop(ir->adc);
    (void)HAL_ADC_DeInit(ir->adc);

    ir->adc->Init.ScanConvMode = ADC_SCAN_DISABLE;
    ir->adc->Init.ContinuousConvMode = DISABLE;
    ir->adc->Init.DiscontinuousConvMode = DISABLE;
    ir->adc->Init.ExternalTrigConv = ADC_SOFTWARE_START;
    ir->adc->Init.DataAlign = ADC_DATAALIGN_RIGHT;
    ir->adc->Init.NbrOfConversion = 1U;

    return HAL_ADC_Init(ir->adc);
}

static HAL_StatusTypeDef IrSensors_ConfigAdcChannel(IrSensors_HandleTypeDef *ir, uint32_t adc_channel)
{
    ADC_ChannelConfTypeDef config;

    if ((ir == 0) || (ir->adc == 0))
    {
        return HAL_ERROR;
    }

    config.Channel = adc_channel;
    config.Rank = ADC_REGULAR_RANK_1;
    /*
     * Tiempo de muestreo configurable. Para control rapido se usa un muestreo
     * mas corto; si el hardware muestra ruido por impedancia alta, aumentar
     * MM_IR_ADC_SAMPLING_TIME en micromouse_config.h.
     */
    config.SamplingTime = MM_IR_ADC_SAMPLING_TIME;

    return HAL_ADC_ConfigChannel(ir->adc, &config);
}

static HAL_StatusTypeDef IrSensors_ReadSingle(IrSensors_HandleTypeDef *ir, uint16_t *value)
{
    if ((ir == 0) || (ir->adc == 0) || (value == 0))
    {
        return HAL_ERROR;
    }

    if (HAL_ADC_Start(ir->adc) != HAL_OK)
    {
        return HAL_ERROR;
    }
    if (HAL_ADC_PollForConversion(ir->adc, MM_IR_ADC_TIMEOUT_MS) != HAL_OK)
    {
        (void)HAL_ADC_Stop(ir->adc);
        return HAL_ERROR;
    }

    *value = (uint16_t)HAL_ADC_GetValue(ir->adc);
    (void)HAL_ADC_Stop(ir->adc);
    return HAL_OK;
}

static HAL_StatusTypeDef IrSensors_ReadAverage(IrSensors_HandleTypeDef *ir, uint32_t adc_channel, uint16_t *value)
{
    uint32_t sum = 0U;
    uint8_t samples = MM_IR_SAMPLES_PER_READING;
    uint8_t i;
    uint16_t reading;

    if ((ir == 0) || (value == 0) || (samples == 0U))
    {
        return HAL_ERROR;
    }

    if (IrSensors_ConfigAdcChannel(ir, adc_channel) != HAL_OK)
    {
        return HAL_ERROR;
    }

#if (MM_IR_DISCARD_FIRST_CONVERSION != 0U)
    /*
     * Opcion de seguridad para hardware con mucha carga residual al cambiar
     * de canal ADC. Desactivada por defecto para reducir latencia.
     */
    if (IrSensors_ReadSingle(ir, &reading) != HAL_OK)
    {
        return HAL_ERROR;
    }
#endif

    for (i = 0U; i < samples; i++)
    {
        if (IrSensors_ReadSingle(ir, &reading) != HAL_OK)
        {
            return HAL_ERROR;
        }
        sum += reading;
    }

    *value = (uint16_t)(sum / samples);
    return HAL_OK;
}

void IrSensors_Init(IrSensors_HandleTypeDef *ir, ADC_HandleTypeDef *adc, const IrSensor_Config sensors[MM_IR_SENSOR_COUNT])
{
    uint8_t i;

    if ((ir == 0) || (sensors == 0))
    {
        return;
    }

    IrSensors_EnableMicros();

    ir->adc = adc;
    ir->state = IR_STATE_IDLE;
    ir->current_sensor = 0U;
    ir->state_start_us = IrSensors_Micros();
    ir->cycle_complete = 0U;
    ir->error = 0U;

    for (i = 0U; i < MM_IR_SENSOR_COUNT; i++)
    {
        ir->sensors[i] = sensors[i];
        ir->data[i].ambient = 0U;
        ir->data[i].active = 0U;
        ir->data[i].corrected = 0U;
        ir->data[i].filtered = 0U;
    }

    IrSensors_AllEmittersOff(ir);

    if (ir->adc != 0)
    {
        if (IrSensors_ConfigAdcSingleMode(ir) == HAL_OK)
        {
            (void)HAL_ADCEx_Calibration_Start(ir->adc);
        }
        else
        {
            ir->error = 1U;
            ir->state = IR_STATE_ERROR;
        }
    }
}

void IrSensors_Update(IrSensors_HandleTypeDef *ir)
{
    uint8_t index;
    uint16_t reading;
    int32_t corrected;

    if (ir == 0)
    {
        return;
    }

    index = ir->current_sensor;
    if (index >= MM_IR_SENSOR_COUNT)
    {
        index = 0U;
        ir->current_sensor = 0U;
    }

    switch (ir->state)
    {
    case IR_STATE_IDLE:
        ir->cycle_complete = 0U;
        ir->current_sensor = 0U;
        IrSensors_AllEmittersOff(ir);
        ir->state_start_us = IrSensors_Micros();
        ir->state = IR_STATE_AMBIENT_SETTLE;
        break;

    case IR_STATE_AMBIENT_SETTLE:
        if (IrSensors_ElapsedUs(ir->state_start_us, MM_IR_AMBIENT_SETTLE_US) != 0U)
        {
            ir->state = IR_STATE_AMBIENT_SAMPLE;
        }
        break;

    case IR_STATE_AMBIENT_SAMPLE:
        if (IrSensors_ReadAverage(ir, ir->sensors[index].adc_channel, &reading) == HAL_OK)
        {
            ir->data[index].ambient = reading;
            ir->state = IR_STATE_EMITTER_ON;
        }
        else
        {
            ir->error = 1U;
            IrSensors_AllEmittersOff(ir);
            ir->state = IR_STATE_ERROR;
        }
        break;

    case IR_STATE_EMITTER_ON:
        IrSensors_SetEmitter(&ir->sensors[index], GPIO_PIN_SET);
        ir->state_start_us = IrSensors_Micros();
        ir->state = IR_STATE_EMITTER_SETTLE;
        break;

    case IR_STATE_EMITTER_SETTLE:
        if (IrSensors_ElapsedUs(ir->state_start_us, MM_IR_EMITTER_SETTLE_US) != 0U)
        {
            ir->state = IR_STATE_ACTIVE_SAMPLE;
        }
        break;

    case IR_STATE_ACTIVE_SAMPLE:
        if (IrSensors_ReadAverage(ir, ir->sensors[index].adc_channel, &reading) == HAL_OK)
        {
            ir->data[index].active = reading;
            corrected = (int32_t)ir->data[index].active - (int32_t)ir->data[index].ambient;
            ir->data[index].corrected = (corrected > 0) ? (uint16_t)corrected : 0U;
            ir->data[index].filtered = IrSensors_Filter(ir->data[index].filtered, ir->data[index].corrected);
            ir->state = IR_STATE_EMITTER_OFF;
        }
        else
        {
            ir->error = 1U;
            IrSensors_AllEmittersOff(ir);
            ir->state = IR_STATE_ERROR;
        }
        break;

    case IR_STATE_EMITTER_OFF:
        IrSensors_SetEmitter(&ir->sensors[index], GPIO_PIN_RESET);
        ir->current_sensor++;
        if (ir->current_sensor >= MM_IR_SENSOR_COUNT)
        {
            ir->cycle_complete = 1U;
            ir->current_sensor = 0U;
            ir->state = IR_STATE_IDLE;
        }
        else
        {
            ir->state_start_us = IrSensors_Micros();
            ir->state = IR_STATE_AMBIENT_SETTLE;
        }
        break;

    case IR_STATE_ERROR:
    default:
        IrSensors_AllEmittersOff(ir);
        break;
    }
}

void IrSensors_Stop(IrSensors_HandleTypeDef *ir)
{
    if (ir == 0)
    {
        return;
    }

    /*
     * Parada segura del sistema optico: todos los emisores quedan apagados y
     * la siguiente lectura comenzara desde el primer sensor.
     */
    IrSensors_AllEmittersOff(ir);
    ir->current_sensor = 0U;
    ir->cycle_complete = 0U;
    if (ir->state != IR_STATE_ERROR)
    {
        ir->state = IR_STATE_IDLE;
    }
}

uint16_t IrSensors_GetRaw(const IrSensors_HandleTypeDef *ir, IrSensor_Id sensor)
{
    return ((ir != 0) && (IrSensors_IsValidSensor(sensor) != 0U)) ? ir->data[sensor].corrected : 0U;
}

uint16_t IrSensors_GetFiltered(const IrSensors_HandleTypeDef *ir, IrSensor_Id sensor)
{
    return ((ir != 0) && (IrSensors_IsValidSensor(sensor) != 0U)) ? ir->data[sensor].filtered : 0U;
}

IRSensorData_t IrSensors_GetData(const IrSensors_HandleTypeDef *ir, IrSensor_Id sensor)
{
    IRSensorData_t empty = {0U, 0U, 0U, 0U};

    return ((ir != 0) && (IrSensors_IsValidSensor(sensor) != 0U)) ? ir->data[sensor] : empty;
}

IrSensors_State IrSensors_GetState(const IrSensors_HandleTypeDef *ir)
{
    return (ir != 0) ? ir->state : IR_STATE_ERROR;
}

uint8_t IrSensors_IsCycleComplete(const IrSensors_HandleTypeDef *ir)
{
    return (ir != 0) ? ir->cycle_complete : 0U;
}

uint8_t IrSensors_HasError(const IrSensors_HandleTypeDef *ir)
{
    return (ir != 0) ? ir->error : 1U;
}

uint16_t IrSensors_GetAmbient(const IrSensors_HandleTypeDef *ir, IrSensor_Id sensor)
{
    return ((ir != 0) && (IrSensors_IsValidSensor(sensor) != 0U)) ? ir->data[sensor].ambient : 0U;
}

uint16_t IrSensors_GetActive(const IrSensors_HandleTypeDef *ir, IrSensor_Id sensor)
{
    return ((ir != 0) && (IrSensors_IsValidSensor(sensor) != 0U)) ? ir->data[sensor].active : 0U;
}

uint16_t IrSensors_GetReflected(const IrSensors_HandleTypeDef *ir, IrSensor_Id sensor)
{
#if (MM_IR_REFLECTED_USE_FILTERED != 0U)
    return IrSensors_GetFiltered(ir, sensor);
#else
    return IrSensors_GetRaw(ir, sensor);
#endif
}

uint8_t IrSensors_ReadReceiverNow(IrSensors_HandleTypeDef *ir, IrSensor_Id sensor, uint16_t *value)
{
    if ((ir == 0) || (value == 0) || (IrSensors_IsValidSensor(sensor) == 0U))
    {
        return 0U;
    }

    /*
     * Lectura directa para diagnostico: apaga todos los emisores y lee solo
     * el canal ADC del receptor seleccionado.
     */
    IrSensors_AllEmittersOff(ir);
    return (IrSensors_ReadAverage(ir, ir->sensors[sensor].adc_channel, value) == HAL_OK) ? 1U : 0U;
}

uint8_t IrSensors_ReadReflectedNow(IrSensors_HandleTypeDef *ir, IrSensor_Id sensor, uint16_t *value)
{
    uint16_t ambient;
    uint16_t active;
    int32_t corrected;
    uint32_t start_us;

    if ((ir == 0) || (value == 0) || (IrSensors_IsValidSensor(sensor) == 0U))
    {
        return 0U;
    }

    /*
     * Lectura rapida para pruebas de control lateral:
     * mide ambiente y reflejo de un solo sensor, sin aplicar el filtro
     * exponencial. No usa HAL_Delay; solo espera microsegundos con DWT.
     */
    IrSensors_AllEmittersOff(ir);
    start_us = IrSensors_Micros();
    while (IrSensors_ElapsedUs(start_us, MM_IR_AMBIENT_SETTLE_US) == 0U)
    {
    }

    if (IrSensors_ReadAverage(ir, ir->sensors[sensor].adc_channel, &ambient) != HAL_OK)
    {
        IrSensors_AllEmittersOff(ir);
        return 0U;
    }

    IrSensors_SetEmitter(&ir->sensors[sensor], GPIO_PIN_SET);
    start_us = IrSensors_Micros();
    while (IrSensors_ElapsedUs(start_us, MM_IR_EMITTER_SETTLE_US) == 0U)
    {
    }

    if (IrSensors_ReadAverage(ir, ir->sensors[sensor].adc_channel, &active) != HAL_OK)
    {
        IrSensors_AllEmittersOff(ir);
        return 0U;
    }

    IrSensors_SetEmitter(&ir->sensors[sensor], GPIO_PIN_RESET);
    corrected = (int32_t)active - (int32_t)ambient;
    *value = (corrected > 0) ? (uint16_t)corrected : 0U;
    return 1U;
}

uint8_t IrSensors_SetEmitterActiveHigh(IrSensors_HandleTypeDef *ir, IrSensor_Id sensor, uint8_t active_high)
{
    if ((ir == 0) || (IrSensors_IsValidSensor(sensor) == 0U))
    {
        return 0U;
    }

    ir->sensors[sensor].emitter_active_high = (active_high != 0U) ? 1U : 0U;
    IrSensors_SetEmitter(&ir->sensors[sensor], GPIO_PIN_RESET);
    return 1U;
}

void IRSensors_Init(IrSensors_HandleTypeDef *ir, ADC_HandleTypeDef *adc, const IrSensor_Config sensors[MM_IR_SENSOR_COUNT])
{
    IrSensors_Init(ir, adc, sensors);
}

void IRSensors_Update(IrSensors_HandleTypeDef *ir)
{
    IrSensors_Update(ir);
}

void IRSensors_Stop(IrSensors_HandleTypeDef *ir)
{
    IrSensors_Stop(ir);
}

uint16_t IRSensors_GetRaw(const IrSensors_HandleTypeDef *ir, IrSensor_Id sensor)
{
    return IrSensors_GetRaw(ir, sensor);
}

uint16_t IRSensors_GetFiltered(const IrSensors_HandleTypeDef *ir, IrSensor_Id sensor)
{
    return IrSensors_GetFiltered(ir, sensor);
}
