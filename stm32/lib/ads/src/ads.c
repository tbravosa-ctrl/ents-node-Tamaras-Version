/**
 * @file    ads.c
 * @author  Stephen Taylor
 * @brief   Soil Power Sensor ADS12 library
 * @date    11/27/2023
 *
 * This file provides a function to read from the ADS1219.
 *
 * TODO (jmadden173): Improve lib with big bang for regs
 * TODO (jmadden173): Add offset calibration at startup
 **/

#include "ads.h"

#include <stm32wlxx_hal_gpio.h>

#include "sensor.h"
#include "sensors.h"
#include "userConfig.h"

static uint8_t addrls_from_addr7(uint8_t addr7bit) { return addr7bit << 1; }

/** Reset the device */
static const uint8_t cmd_reset = 0x06;
/** Start or restart conversion */
static const uint8_t cmd_start = 0x08;
/** Enter power-down mode */
static const uint8_t cmd_powerdown = 0x02;
/** Read data */
static const uint8_t cmd_rdata = 0x10;
/** Write to register */
// prev 0x80
static const uint8_t cmd_rreg = 0x20;
/** Read from register */
static const uint8_t cmd_wreg = 0x40;

#define DISABLE_CALIBRATION
int32_t previous_voltage_reading = 0;
int32_t previous_current_reading = 0;

// default sane calibration
static double voltage_calibration_m = 0.0;
static double voltage_calibration_b = 0.0;
static double current_calibration_m = 0.0;
static double current_calibration_b = 0.0;

/**
 * Control register breakdown.
 *
 * The implementation for the bit field uses the first value as the LSB. Aka
 * vref is the LSB and mux is the MSB.
 *
 *  7:5 MUX (default)
 *  4   Gain (default)
 *  3:2 Data rate (default)
 *  1   Conversion mode (default)
 *  0   VREF (External reference 3.3V)
 */
typedef union {
  uint8_t value;
  struct {
    uint8_t vref : 1;
    uint8_t mode : 1;
    uint8_t dr : 2;
    uint8_t gain : 1;
    uint8_t mux : 3;
  } bits;
} ConfigReg;

/** Uart timeout in ms */
static const unsigned int g_timeout = 5000;

void PowerOn(void);
void PowerDown(void);
HAL_StatusTypeDef Measure(uint8_t addr7bit, int32_t *meas);
HAL_StatusTypeDef Configure(uint8_t addr7bit, const ConfigReg reg_data);

static void LoadCalibrationFromUserConfig(void) {
  const UserConfiguration *cfg = UserConfigGet();

  voltage_calibration_m = cfg->Voltage_Slope;
  voltage_calibration_b = cfg->Voltage_Offset;
  current_calibration_m = cfg->Current_Slope;
  current_calibration_b = cfg->Current_Offset;
}

static HAL_StatusTypeDef AfeResetAt(uint8_t addr7bit) {
  const uint8_t addrls = addrls_from_addr7(addr7bit);
  HAL_StatusTypeDef ret =
      HAL_I2C_Master_Transmit(&hi2c1, addrls, (uint8_t *)&cmd_reset, 1,
                              g_timeout);
  if (ret == HAL_OK) {
    HAL_Delay(1);
  }
  return ret;
}

void ADC_recoverI2cBus(void) {
  (void)HAL_I2C_DeInit(&hi2c1);
  MX_I2C1_Init();
}

HAL_StatusTypeDef ADC_initAt(uint8_t addr7bit) {
  LoadCalibrationFromUserConfig();

  const uint8_t addrls = addrls_from_addr7(addr7bit);
  HAL_StatusTypeDef ret =
      HAL_I2C_Master_Transmit(&hi2c1, addrls, (uint8_t *)&cmd_reset, 1,
                              g_timeout);
  if (ret != HAL_OK) {
    return ret;
  }

  HAL_Delay(1);
  return ret;
}

HAL_StatusTypeDef ADC_init(void) { return ADC_initAt(AFE_ADDR_TL); }

HAL_StatusTypeDef Configure(uint8_t addr7bit, const ConfigReg reg_data) {
  const uint8_t addrls = addrls_from_addr7(addr7bit);
  const uint8_t i2c_data[2] = {cmd_wreg, reg_data.value};
  return HAL_I2C_Master_Transmit(&hi2c1, addrls, (uint8_t *)i2c_data,
                                 sizeof(i2c_data), g_timeout);
}

double ADC_readVoltageAt(uint8_t addr7bit) {
  HAL_StatusTypeDef ret = HAL_OK;
  int32_t raw = 0;
  double meas = 0.0;

  ConfigReg reg_data = {0};
  reg_data.bits.vref = 1;

  if (AfeResetAt(addr7bit) != HAL_OK) {
    return -1;
  }

  ret = Configure(addr7bit, reg_data);
  if (ret != HAL_OK) {
    return -1;
  }

  ret = Measure(addr7bit, &raw);
  if (ret != HAL_OK) {
    return -1;
  }

#ifdef DISABLE_CALIBRATION
  meas = (double)raw;
#else
  meas = (voltage_calibration_m * raw) + voltage_calibration_b;
#endif

  meas /= 1000;

  return meas;
}

double ADC_readVoltage(void) { return ADC_readVoltageAt(AFE_ADDR_TL); }

double ADC_readCurrentAt(uint8_t addr7bit) {
  HAL_StatusTypeDef ret = HAL_OK;
  int32_t raw = 0;
  double meas = 0.0;

  ConfigReg reg_data = {0};
  reg_data.bits.mux = 0b001;
  reg_data.bits.vref = 1;

  if (AfeResetAt(addr7bit) != HAL_OK) {
    return -1;
  }

  ret = Configure(addr7bit, reg_data);
  if (ret != HAL_OK) {
    return -1;
  }

  ret = Measure(addr7bit, &raw);
  if (ret != HAL_OK) {
    return -1;
  }

#ifdef DISABLE_CALIBRATION
  meas = (double)raw;
#else
  meas = (current_calibration_m * raw) + current_calibration_b;
#endif

  return meas;
}

double ADC_readCurrent(void) { return ADC_readCurrentAt(AFE_ADDR_TL); }

HAL_StatusTypeDef ADC_probeAt(uint8_t addr7bit) {
  return HAL_I2C_IsDeviceReady(&hi2c1, addrls_from_addr7(addr7bit), 10, 20);
}

HAL_StatusTypeDef ADC_probe(void) { return ADC_probeAt(AFE_ADDR_TL); }

void ADC_initAllQuadrants(void) {
  (void)ADC_initAt(AFE_ADDR_TL);
  (void)ADC_initAt(AFE_ADDR_TR);
  (void)ADC_initAt(AFE_ADDR_BR);
  (void)ADC_initAt(AFE_ADDR_BL);
}

uint8_t ADC_addrFromQuadrantIndex(uint32_t index) {
  switch (index) {
    case AFE_QUADRANT_TL:
      return AFE_ADDR_TL;
    case AFE_QUADRANT_TR:
      return AFE_ADDR_TR;
    case AFE_QUADRANT_BR:
      return AFE_ADDR_BR;
    case AFE_QUADRANT_BL:
      return AFE_ADDR_BL;
    default:
      return 0;
  }
}

static uint32_t ADC_cellIdForQuadrant(uint32_t quadrant_index) {
  const UserConfiguration *cfg = UserConfigGet();

  for (int i = 0; i < cfg->enabled_sensors_multiple_count; i++) {
    const EnabledSensorMultiple *entry = &cfg->enabled_sensors_multiple[i];
    if (entry->enabled_sensor == EnabledSensor_Voltage &&
        entry->index == quadrant_index) {
      return entry->cell_id;
    }
  }

  return cfg->cell_id;
}

static size_t ADC_measureQuadrant(uint8_t *data, SysTime_t ts,
                                  uint32_t quadrant_index) {
  const uint8_t addr7bit = ADC_addrFromQuadrantIndex(quadrant_index);
  if (addr7bit == 0) {
    return (size_t)-1;
  }

  const UserConfiguration *cfg = UserConfigGet();
  Metadata meta = Metadata_init_zero;
  meta.ts = ts.Seconds;
  meta.logger_id = cfg->logger_id;
  meta.cell_id = ADC_cellIdForQuadrant(quadrant_index);

  size_t data_len = 0;
  size_t last_len = 0;
  bool any_ok = false;

  const double voltage = ADC_readVoltageAt(addr7bit);
  if (voltage >= 0.0) {
    if (EncodeDoubleMeasurement(meta, voltage, SensorType_POWER_VOLTAGE, data,
                                &data_len) != SENSOR_OK) {
      return (size_t)-1;
    }
    SensorsAddMeasurement(data, data_len);
    last_len = data_len;
    any_ok = true;
  }

  const double current = ADC_readCurrentAt(addr7bit);
  if (current >= 0.0) {
    if (EncodeDoubleMeasurement(meta, current, SensorType_POWER_CURRENT, data,
                                &data_len) != SENSOR_OK) {
      return (size_t)-1;
    }
    SensorsAddMeasurement(data, data_len);
    last_len = data_len;
    any_ok = true;
  }

  if (!any_ok) {
    return (size_t)-1;
  }

  return last_len;
}

size_t ADC_measureQuadrantTL(uint8_t *data, SysTime_t ts, uint32_t idx) {
  return ADC_measureQuadrant(data, ts, AFE_QUADRANT_TL);
}

size_t ADC_measureQuadrantTR(uint8_t *data, SysTime_t ts, uint32_t idx) {
  return ADC_measureQuadrant(data, ts, AFE_QUADRANT_TR);
}

size_t ADC_measureQuadrantBR(uint8_t *data, SysTime_t ts, uint32_t idx) {
  return ADC_measureQuadrant(data, ts, AFE_QUADRANT_BR);
}

size_t ADC_measureQuadrantBL(uint8_t *data, SysTime_t ts, uint32_t idx) {
  return ADC_measureQuadrant(data, ts, AFE_QUADRANT_BL);
}

size_t ADC_measureVoltage(uint8_t *data, SysTime_t ts, uint32_t idx) {
  double voltage = ADC_readVoltage();

  const UserConfiguration *cfg = UserConfigGet();

  Metadata meta = Metadata_init_zero;
  meta.ts = ts.Seconds;
  meta.logger_id = cfg->logger_id;
  meta.cell_id = cfg->cell_id;

  size_t data_len = 0;

  SensorStatus status = SENSOR_OK;
  status = EncodeDoubleMeasurement(meta, voltage, SensorType_POWER_VOLTAGE,
                                   data, &data_len);
  if (status != SENSOR_OK) {
    return -1;
  }

  return data_len;
}

size_t ADC_measureCurrent(uint8_t *data, SysTime_t ts, uint32_t idx) {
  double voltage = ADC_readCurrent();

  const UserConfiguration *cfg = UserConfigGet();

  Metadata meta = Metadata_init_zero;
  meta.ts = ts.Seconds;
  meta.logger_id = cfg->logger_id;
  meta.cell_id = cfg->cell_id;

  size_t data_len = 0;

  SensorStatus status = SENSOR_OK;
  status = EncodeDoubleMeasurement(meta, voltage, SensorType_POWER_CURRENT,
                                   data, &data_len);
  if (status != SENSOR_OK) {
    return -1;
  }

  return data_len;
}

void PowerOn(void) { HAL_Delay(1); }

void PowerOff(void) {}

HAL_StatusTypeDef Measure(uint8_t addr7bit, int32_t *meas) {
  HAL_StatusTypeDef ret = HAL_OK;
  uint8_t rx_data[3] = {0x00, 0x00, 0x00};
  const uint8_t addrls = addrls_from_addr7(addr7bit);

  PowerOn();

  // Original driver ignores the return value here; the conversion still runs.
  (void)HAL_I2C_Master_Transmit(&hi2c1, addrls, (uint8_t *)&cmd_start, 1,
                                g_timeout);

  HAL_Delay(60);
  HAL_Delay(60);

  ret = HAL_I2C_Master_Transmit(&hi2c1, addrls, (uint8_t *)&cmd_rdata, 1,
                                g_timeout);
  if (ret != HAL_OK) {
    return ret;
  }

  ret = HAL_I2C_Master_Receive(&hi2c1, addrls, rx_data, 3, g_timeout);
  if (ret != HAL_OK) {
    return ret;
  }

  PowerOff();

  *meas = ((int32_t)rx_data[0] << 16) | ((int32_t)rx_data[1] << 8) |
          ((int32_t)rx_data[2]);
  if (*meas & 0x800000) {
    *meas |= 0xFF000000;
  }

  return ret;
}
