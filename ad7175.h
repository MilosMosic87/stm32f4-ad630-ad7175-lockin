/*
 * ad7175.h
 *
 *  Created on: Feb 16, 2026
 *      Author: Milos Mosic
 */

#ifndef INC_AD7175_H_
#define INC_AD7175_H_

#include "stm32f4xx_hal.h"

// --- Register addresses ---
// --- Register addresses ---
#define AD7175_STATUS_REG     0x00
#define AD7175_MODE_REG       0x01
#define AD7175_IFACE_MODE_REG 0x02
#define AD7175_DATA_REG       0x04
#define AD7175_ID_REG         0x07
#define AD7175_CH_REG_BASE    0x10
#define AD7175_CH_REG_1    0x11
#define AD7175_CH_REG_2    0x12
#define AD7175_CH_REG_3    0x13
#define AD7175_SETUP_REG_BASE 0x20
#define AD7175_FILCON_REG_BASE 0x28
#define AD7175_RESOLUTION_BIPOLAR 8388607   // 2^23 - 1
#define AD7175_RESOLUTION_UNIPOLAR 16777215 // 2^24 - 1
#define AD7175_FILTER_REG_BASE 0x28

// --- Communication bits ---
#define AD7175_COMM_READ      0x40
#define AD7175_COMM_WRITE     0x00

// --- Resolution ---
#define AD7175_RESOLUTION     8388607  // 2^23 - 1


// --- Driver context ---
typedef struct {
    SPI_HandleTypeDef *hspi;
    GPIO_TypeDef *cs_port;
    uint16_t cs_pin;
} AD7175_HandleTypeDef;


// Allow tuning of CS settle time (microseconds). Default 40 us.
// Allow tuning of CS settle time (microseconds). Default 40 us.
#ifndef AD7175_CS_SETTLE_US
#define AD7175_CS_SETTLE_US 10U
#endif

// --- API ---
HAL_StatusTypeDef AD7175_AdcID(AD7175_HandleTypeDef *hadc, uint8_t *id);
HAL_StatusTypeDef AD7175_ReadReg(AD7175_HandleTypeDef *hadc, uint8_t reg, uint8_t *buf, uint8_t len);
void AD7175_Reset(AD7175_HandleTypeDef *hadc);
HAL_StatusTypeDef AD7175_ReadStatusReg(AD7175_HandleTypeDef *hadc, uint8_t *status);
HAL_StatusTypeDef AD7175_WriteReg(AD7175_HandleTypeDef *hadc, uint8_t reg, uint8_t *buf, uint8_t len);
HAL_StatusTypeDef AD7175_ReadReg2(AD7175_HandleTypeDef *hadc, uint8_t reg, uint8_t *buf, uint8_t len);
void AD7175_SetupConfig(AD7175_HandleTypeDef *hadc, uint8_t setup, uint16_t config);
uint8_t AD7175_WriteReg2(AD7175_HandleTypeDef *hadc, uint8_t reg, uint8_t *buf, uint8_t len);

// --- API additions: assert/deassert CS and read without toggling CS ---
void AD7175_AssertCS(AD7175_HandleTypeDef *hadc);
void AD7175_DeassertCS(AD7175_HandleTypeDef *hadc);
HAL_StatusTypeDef AD7175_ReadRegNoCS(AD7175_HandleTypeDef *hadc, uint8_t reg, uint8_t *buf, uint8_t len);

#endif /* INC_AD7175_H_ */
