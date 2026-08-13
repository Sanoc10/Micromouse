#ifndef UART_COMMANDS_H
#define UART_COMMANDS_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32f1xx_hal.h"
#include "autodrive.h"
#include "front_alignment.h"
#include "gyro.h"
#include "ir_sensors.h"
#include "motion.h"
#include "slalom.h"
#include "wall_detection.h"
#include <stdint.h>

/*
 * Consola UART no bloqueante para pruebas del robot.
 * Recibe comandos por interrupcion y ejecuta acciones en el lazo principal.
 */

void UartCommands_Init(UART_HandleTypeDef *uart);
void UartCommands_SetGyro(Gyro_HandleTypeDef *gyro);
void UartCommands_SetMotion(Motion_HandleTypeDef *motion);
void UartCommands_SetSlalom(Slalom_HandleTypeDef *slalom);
void UartCommands_SetAutodrive(Autodrive_HandleTypeDef *autodrive);
void UartCommands_SetFrontAlignment(FrontAlignment_HandleTypeDef *front_alignment);
void UartCommands_SetIrSensors(IrSensors_HandleTypeDef *ir);
void UartCommands_SetWallDetection(WallDetection_HandleTypeDef *wall_detection);
void UartCommands_Update(uint32_t now_ms);
void UartCommands_RxCpltCallback(UART_HandleTypeDef *uart);
void UartCommands_TxCpltCallback(UART_HandleTypeDef *uart);
void UartCommands_PrintPrompt(void);

#ifdef __cplusplus
}
#endif

#endif /* UART_COMMANDS_H */
