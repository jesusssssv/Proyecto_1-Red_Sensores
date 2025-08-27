/*
 * VL53L0X_PB.h
 *
 * Header file para la librería mejorada VL53L0X
 * Compatible con ATMega328PB usando I2C_Global
 */

#ifndef VL53L0X_PB_H_
#define VL53L0X_PB_H_

#include <avr/io.h>
#include <util/delay.h>
#include <stdint.h>
#include "I2C_Global.h"

// Dirección I2C del VL53L0X (7-bit address)
#define VL53L0X_ADDRESS                 0x29

// Registros importantes del VL53L0X
#define VL53L0X_REG_IDENTIFICATION_MODEL_ID         0xC0
#define VL53L0X_REG_IDENTIFICATION_REVISION_ID      0xC2
#define VL53L0X_REG_SYSRANGE_START                  0x00
#define VL53L0X_REG_RESULT_INTERRUPT_STATUS         0x13
#define VL53L0X_REG_RESULT_RANGE_STATUS             0x14

// Códigos de error
#define VL53L0X_ERROR_NONE              0x00
#define VL53L0X_ERROR_INIT              0x01
#define VL53L0X_ERROR_I2C               0x02
#define VL53L0X_ERROR_TIMEOUT           0x03
#define VL53L0X_ERROR_RANGE             0x04

// Funciones principales
uint8_t VL53L0X_Init(void);
uint16_t VL53L0X_ReadDistance(void);
void VL53L0X_StartMeasurement(void);
uint8_t VL53L0X_DataReady(void);
uint8_t VL53L0X_GetLastError(void);

// Funciones de bajo nivel
uint8_t VL53L0X_ReadByte(uint8_t reg);
uint8_t VL53L0X_WriteByte(uint8_t reg, uint8_t data);

// Funciones de utilidad
uint8_t VL53L0X_DevicePresent(void);
uint8_t VL53L0X_Reset(void);
uint8_t VL53L0X_IsReady(void);

#endif /* VL53L0X_PB_H_ */