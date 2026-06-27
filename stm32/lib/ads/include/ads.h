/**
 ******************************************************************************
 * @file     ads.h
 * @author   Stephen Taylor
 * @brief    This file contains all the function prototypes for
 *           the ads.c file
 * @date     11/27/2023
 ******************************************************************************
 * Copyright [2023] <Stephen Taylor>
 */

#ifndef LIB_ADS_INCLUDE_ADS_H_
#define LIB_ADS_INCLUDE_ADS_H_

#ifdef __cplusplus
extern "C" {
#endif

#include <stdio.h>

#include "i2c.h"
#include "stm32_systime.h"
#include "transcoder.h"
#include "usart.h"

/**
 * @ingroup stm32
 * @defgroup ads ADS1219
 * @brief Library for interfacing with the ADS1219 ADC
 *
 * This library is designed to read measurements from the ADS1219 ADC. When not
 * actively taking measurements, the analog frontend is power down to reduce
 * parasitic current.
 *
 * Library expected I2C and GPIO to be initialized before use.
 *
 * Example: @ref example_adc.c
 *
 * Datasheet: https://www.ti.com/product/ADS1219
 *
 * Daisy chain (clockwise): split -> TL -> TR -> BR -> BL.
 * Chain order does not set the address; each board's hardware does.
 *
 * Empirical map (plug/unplug verified on this hardware):
 * | Quadrant | 7-bit address |
 * |----------|---------------|
 * | TL       | 0x40          |
 * | BR       | 0x41          |
 * | TR       | 0x44          |
 * | BL       | 0x45          |
 *
 * Not the default ADS1219 A0/A1 strap table (0x40-0x43). Use addresses
 * discovered on the bus, not strap labels alone.
 *
 * @{
 */

/** 7-bit I2C addresses for quadrant AFE boards on this hardware. */
#define AFE_ADDR_TL 0x40
#define AFE_ADDR_BR 0x41
#define AFE_ADDR_TR 0x44
#define AFE_ADDR_BL 0x45

/** Quadrant indices for EnabledSensorMultiple.index (maps to AFE I2C addr). */
#define AFE_QUADRANT_TL 0
#define AFE_QUADRANT_TR 1
#define AFE_QUADRANT_BR 2
#define AFE_QUADRANT_BL 3

/**
 * @brief Reset and bring up an ADS1219 at the given 7-bit I2C address.
 *
 * The ADS1219 requires a minimum of 500 us after power-on or reset.
 *
 * @param addr7bit 7-bit I2C address (e.g. AFE_ADDR_TL).
 * @return HAL_StatusTypeDef
 */
HAL_StatusTypeDef ADC_initAt(uint8_t addr7bit);

/**
 * @brief Reset and bring up the TL AFE (0x40). @see ADC_initAt
 */
HAL_StatusTypeDef ADC_init(void);

/**
 * @brief Read voltage from an AFE at the given 7-bit I2C address.
 *
 * @param addr7bit 7-bit I2C address.
 * @return double Voltage in microvolts, or -1 on error.
 */
double ADC_readVoltageAt(uint8_t addr7bit);

/**
 * @brief Read voltage from the TL AFE (0x40). @see ADC_readVoltageAt
 */
double ADC_readVoltage(void);

/**
 * @brief Read current from an AFE at the given 7-bit I2C address.
 *
 * @param addr7bit 7-bit I2C address.
 * @return double Current in microamps, or -1 on error.
 */
double ADC_readCurrentAt(uint8_t addr7bit);

/**
 * @brief Read current from the TL AFE (0x40). @see ADC_readCurrentAt
 */
double ADC_readCurrent(void);

/**
 * @brief Probe an AFE at the given 7-bit I2C address.
 *
 * @param addr7bit 7-bit I2C address.
 * @return HAL_StatusTypeDef
 */
HAL_StatusTypeDef ADC_probeAt(uint8_t addr7bit);

/**
 * @brief Probe the TL AFE (0x40). @see ADC_probeAt
 */
HAL_StatusTypeDef ADC_probe(void);

/**
 * @brief Re-init I2C1 after a failed transfer leaves the bus stuck.
 */
void ADC_recoverI2cBus(void);

/**
 * @brief Measures the voltage channel.
 *
 * @see SensorsPrototypeMeasure
 */
size_t ADC_measureVoltage(uint8_t *data, SysTime_t ts, uint32_t idx);

/**
 * @brief Measures the voltage channel.
 *
 * @see SensorsPrototypeMeasure
 */
size_t ADC_measureCurrent(uint8_t *data, SysTime_t ts, uint32_t idx);

/**
 * @brief Reset and bring up all four quadrant AFE boards.
 */
void ADC_initAllQuadrants(void);

/**
 * @brief Map EnabledSensorMultiple.index to the 7-bit AFE I2C address.
 *
 * @param index 0=TL, 1=TR, 2=BR, 3=BL.
 * @return 7-bit address, or 0 on invalid index.
 */
uint8_t ADC_addrFromQuadrantIndex(uint32_t index);

/**
 * @brief Measure TL quadrant voltage and current (EnabledSensorMultiple.index=0).
 * @see SensorsPrototypeMeasure
 */
size_t ADC_measureQuadrantTL(uint8_t *data, SysTime_t ts, uint32_t idx);

/** @see ADC_measureQuadrantTL */
size_t ADC_measureQuadrantTR(uint8_t *data, SysTime_t ts, uint32_t idx);

/** @see ADC_measureQuadrantTL */
size_t ADC_measureQuadrantBR(uint8_t *data, SysTime_t ts, uint32_t idx);

/** @see ADC_measureQuadrantTL */
size_t ADC_measureQuadrantBL(uint8_t *data, SysTime_t ts, uint32_t idx);

/**
 * @}
 */

#ifdef __cplusplus
}
#endif

#endif  // LIB_ADS_INCLUDE_ADS_H_
