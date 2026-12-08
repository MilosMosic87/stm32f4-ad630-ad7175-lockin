/*
 * ad7175.c
 *
 *  Created on: Feb 16, 2026
 *      Author: Milos Mosic
 */
#include "ad7175.h"
extern UART_HandleTypeDef huart2;

// --- DWT microsecond delay helper ---
#include "core_cm4.h"
static uint8_t dwt_initialized = 0;
static inline void dwt_init(void) {
    if (dwt_initialized) return;
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    dwt_initialized = 1;
}
static inline void delay_us(uint32_t us) {
    dwt_init();
    uint32_t start = DWT->CYCCNT;
    uint32_t ticks = (SystemCoreClock / 1000000UL) * us;
    while ((DWT->CYCCNT - start) < ticks) {
        __NOP();
    }
}

static inline void cs_low(AD7175_HandleTypeDef *hadc) {
    HAL_GPIO_WritePin(hadc->cs_port, hadc->cs_pin, GPIO_PIN_RESET);
}
static inline void cs_high(AD7175_HandleTypeDef *hadc) {
    HAL_GPIO_WritePin(hadc->cs_port, hadc->cs_pin, GPIO_PIN_SET);
}

void AD7175_AssertCS(AD7175_HandleTypeDef *hadc) {
    cs_low(hadc);
    delay_us(AD7175_CS_SETTLE_US);
}
void AD7175_DeassertCS(AD7175_HandleTypeDef *hadc) {
    delay_us(AD7175_CS_SETTLE_US);
    cs_high(hadc);
}

HAL_StatusTypeDef AD7175_ReadReg(AD7175_HandleTypeDef *hadc, uint8_t reg, uint8_t *buf, uint8_t len) {
    uint8_t cmd = AD7175_COMM_READ | (reg & 0x3F);

    // toggle debug pin PB0 to mark transfer boundary (short pulse)
    //HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, GPIO_PIN_SET);

    AD7175_AssertCS(hadc);
    if (HAL_SPI_Transmit(hadc->hspi, &cmd, 1, HAL_MAX_DELAY) != HAL_OK) {
        AD7175_DeassertCS(hadc);
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, GPIO_PIN_RESET);
        return HAL_ERROR;
    }
    for (uint8_t i = 0; i < len; i++) {
        uint8_t dummy = 0x00;
        if (HAL_SPI_TransmitReceive(hadc->hspi, &dummy, &buf[i], 1, HAL_MAX_DELAY) != HAL_OK) {
            AD7175_DeassertCS(hadc);
            HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, GPIO_PIN_RESET);
            return HAL_ERROR;
        }
    }
    AD7175_DeassertCS(hadc);
    //HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, GPIO_PIN_RESET);

    return HAL_OK;
}

HAL_StatusTypeDef AD7175_ReadRegNoCS(AD7175_HandleTypeDef *hadc, uint8_t reg, uint8_t *buf, uint8_t len) {
    uint8_t cmd = AD7175_COMM_READ | (reg & 0x3F);
    // Caller must assert CS before calling
    if (HAL_SPI_Transmit(hadc->hspi, &cmd, 1, HAL_MAX_DELAY) != HAL_OK) {
        return HAL_ERROR;
    }
    for (uint8_t i = 0; i < len; i++) {
        uint8_t dummy = 0x00;
        if (HAL_SPI_TransmitReceive(hadc->hspi, &dummy, &buf[i], 1, HAL_MAX_DELAY) != HAL_OK) {
            return HAL_ERROR;
        }
    }
    return HAL_OK;
}

HAL_StatusTypeDef AD7175_AdcID(AD7175_HandleTypeDef *hadc, uint8_t *id) {
    return AD7175_ReadReg(hadc, AD7175_ID_REG, id, 1);
}

HAL_StatusTypeDef AD7175_ReadStatusReg(AD7175_HandleTypeDef *hadc, uint8_t *status) {
    return AD7175_ReadReg(hadc, AD7175_STATUS_REG, status, 1);
}

void AD7175_Reset(AD7175_HandleTypeDef *hadc) {
    // Per AD7175 datasheet: send at least 64 consecutive 1-bits to reset device
    uint8_t ones = 0xFF;
    cs_low(hadc);
    for (int i = 0; i < 70; ++i) {
        HAL_SPI_Transmit(hadc->hspi, &ones, 1, HAL_MAX_DELAY);
    }
    cs_high(hadc);
}

HAL_StatusTypeDef AD7175_WriteReg(AD7175_HandleTypeDef *hadc, uint8_t reg, uint8_t *buf, uint8_t len) {
    uint8_t cmd = AD7175_COMM_WRITE | (reg & 0x3F);

    AD7175_AssertCS(hadc);
    if (HAL_SPI_Transmit(hadc->hspi, &cmd, 1, HAL_MAX_DELAY) != HAL_OK) {
        AD7175_DeassertCS(hadc);
        return HAL_ERROR;
    }
    if (HAL_SPI_Transmit(hadc->hspi, buf, len, HAL_MAX_DELAY) != HAL_OK) {
        AD7175_DeassertCS(hadc);
        return HAL_ERROR;
    }
    AD7175_DeassertCS(hadc);

    return HAL_OK;
}

HAL_StatusTypeDef AD7175_ReadReg2(AD7175_HandleTypeDef *hadc, uint8_t reg, uint8_t *buf, uint8_t len) {
    uint8_t cmd = AD7175_COMM_READ | (reg & 0x3F); // use same read opcode

    AD7175_AssertCS(hadc);
    if (HAL_SPI_Transmit(hadc->hspi, &cmd, 1, 100) != HAL_OK) {
        AD7175_DeassertCS(hadc);
        return HAL_ERROR;
    }
    for (uint8_t i = 0; i < len; i++) {
        uint8_t dummy = 0x00;
        if (HAL_SPI_TransmitReceive(hadc->hspi, &dummy, &buf[i], 1, 100) != HAL_OK) {
            AD7175_DeassertCS(hadc);
            return HAL_ERROR;
        }
    }
    AD7175_DeassertCS(hadc);
    return HAL_OK;
}

// Setup configuration: gain, reference, buffers
void AD7175_SetupConfig(AD7175_HandleTypeDef *hadc, uint8_t setup, uint16_t config) {
    uint8_t tx[2] = { (uint8_t)(config >> 8), (uint8_t)(config & 0xFF) };
    // Each setup register is 2 bytes, spaced by 2 addresses
    AD7175_WriteReg2(hadc, AD7175_SETUP_REG_BASE + setup, tx, 2);
}
uint8_t AD7175_WriteReg2(AD7175_HandleTypeDef *hadc, uint8_t reg, uint8_t *buf, uint8_t len) {
    uint8_t cmd = AD7175_COMM_WRITE | (reg & 0x3F);

    // Debug print using sprintf + UART
    //char dbg[64];
    //sprintf(dbg, "WR cmd=%02X data=%02X %02X len=%u\r\n", cmd, buf[0], buf[1], len);
    //HAL_UART_Transmit(&huart2, (uint8_t*)dbg, strlen(dbg), HAL_MAX_DELAY);

    cs_low(hadc);
    HAL_SPI_Transmit(hadc->hspi, &cmd, 1, HAL_MAX_DELAY);
    HAL_SPI_Transmit(hadc->hspi, buf, len, HAL_MAX_DELAY);
    cs_high(hadc);

    return len;
}