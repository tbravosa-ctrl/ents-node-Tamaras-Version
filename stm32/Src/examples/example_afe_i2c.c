/**
 * @example example_afe_i2c.c
 *
 * Bring-up for daisy-chained AFE boards on split board I2C1 Port 1.
 *
 * Wiring: split I2C1 Port 1 -> TL -> TR -> BR -> BL (clockwise).
 * Address map (this hardware): TL 0x40, BR 0x41, TR 0x44, BL 0x45.
 *
 * Flash:  pio run -e example_afe_i2c -t upload -t monitor
 * If the monitor is blank, press Wio-E5 RST while it is open.
 */

#include <stdio.h>
#include <string.h>

#include "ads.h"
#include "board.h"
#include "dma.h"
#include "gpio.h"
#include "i2c.h"
#include "main.h"
#include "status_led.h"
#include "sys_app.h"
#include "tca9535.h"
#include "usart.h"

typedef struct {
  const char *name;
  uint8_t addr7bit;
} AfeTarget;

static const AfeTarget kAfeTargets[] = {
    {"TL", AFE_ADDR_TL}, {"TR", AFE_ADDR_TR},
    {"BR", AFE_ADDR_BR}, {"BL", AFE_ADDR_BL},
};

/** Blocking print on USART2 (CP2102 / COM5), bypasses trace DMA. */
static void UartPrint(const char *msg) {
  HAL_UART_Transmit(&huart2, (uint8_t *)msg, strlen(msg), HAL_MAX_DELAY);
}

/** Enable the external I2C1 connector used for AFE daisy-chain port 1. */
static void AfeBusEnable(void) {
  if (!TCA9535Init(false)) {
    UartPrint("TCA9535 init failed\r\n");
    return;
  }

  TCA9535WritePin(TCA9535_I2C1_PORT1_SHUTDOWN_PORT,
                  TCA9535_I2C1_PORT1_SHUTDOWN_PIN, GPIO_PIN_SET);
  HAL_Delay(10);
}

static void I2cScan(void) {
  UartPrint("I2C scan (7-bit addresses):\r\n");

  for (uint8_t addr = 0x08; addr < 0x78; addr++) {
    if (HAL_I2C_IsDeviceReady(&hi2c1, addr << 1, 2, 50) == HAL_OK) {
      char line[32];
      snprintf(line, sizeof(line), "  found 0x%02X\r\n", addr);
      UartPrint(line);
    }
  }
}

static void ProbeAllAfes(void) {
  UartPrint("Probing quadrant AFEs:\r\n");

  for (size_t i = 0; i < sizeof(kAfeTargets) / sizeof(kAfeTargets[0]); i++) {
    const AfeTarget *afe = &kAfeTargets[i];
    HAL_StatusTypeDef ret = ADC_probeAt(afe->addr7bit);
    char line[48];

    if (ret == HAL_OK) {
      snprintf(line, sizeof(line), "  %s at 0x%02X: ACK\r\n", afe->name,
               afe->addr7bit);
    } else {
      snprintf(line, sizeof(line), "  %s at 0x%02X: no ACK (%d)\r\n",
               afe->name, afe->addr7bit, ret);
    }
    UartPrint(line);
  }
}

static void InitAllAfes(void) {
  UartPrint("Initializing quadrant AFEs:\r\n");

  for (size_t i = 0; i < sizeof(kAfeTargets) / sizeof(kAfeTargets[0]); i++) {
    const AfeTarget *afe = &kAfeTargets[i];
    HAL_StatusTypeDef ret = ADC_initAt(afe->addr7bit);
    char line[48];

    if (ret == HAL_OK) {
      snprintf(line, sizeof(line), "  %s at 0x%02X: init OK\r\n", afe->name,
               afe->addr7bit);
    } else {
      snprintf(line, sizeof(line), "  %s at 0x%02X: init failed (%d)\r\n",
               afe->name, afe->addr7bit, ret);
    }
    UartPrint(line);
  }
}

static void ReadAllAfes(void) {
  for (size_t i = 0; i < sizeof(kAfeTargets) / sizeof(kAfeTargets[0]); i++) {
    const AfeTarget *afe = &kAfeTargets[i];
    double voltage = ADC_readVoltageAt(afe->addr7bit);
    double current = ADC_readCurrentAt(afe->addr7bit);
    char line[72];

    // if (voltage < 0.0) {
    //   snprintf(line, sizeof(line), "  %s Voltage: read error\r\n", afe->name);
    // } else {
      // snprintf(line, sizeof(line), "  %s Voltage: %f uV\r\n", afe->name,
      //          voltage);
    //}

    snprintf(line, sizeof(line), "  %s Voltage: %f uV\r\n", afe->name,
         voltage);

    UartPrint(line);

    

    // if (current < 0.0) {
    //   snprintf(line, sizeof(line), "  %s Current: read error\r\n", afe->name);
    // } else {
      // snprintf(line, sizeof(line), "  %s Current: %f uA (raw counts)\r\n",
      //          afe->name, current);
    //}
    
    snprintf(line, sizeof(line), "  %s Current: %f uA (raw counts)\r\n",
               afe->name, current);
    UartPrint(line);
  }
}

int main(void) {
  HAL_Init();
  SystemClock_Config();

  MX_GPIO_Init();
  MX_DMA_Init();
  MX_USART2_UART_Init();

  UartPrint("\r\n*** example_afe_i2c boot ***\r\n");

  StatusLedInit();
  SystemApp_Init();

  UartPrint("example_afe_i2c, compiled on ");
  UartPrint(__DATE__);
  UartPrint(" ");
  UartPrint(__TIME__);
  UartPrint("\r\n");

  MX_I2C1_Init();

  AfeBusEnable();
  I2cScan();
  ProbeAllAfes();
  InitAllAfes();

  UartPrint("Reading TL/TR/BR/BL V/I every 5 s (current shown as raw counts)\r\n");

  while (1) {
    UartPrint("---\r\n");
    ReadAllAfes();

    StatusLedOn();
    HAL_Delay(100);
    StatusLedOff();
    HAL_Delay(4900);
  }
}
