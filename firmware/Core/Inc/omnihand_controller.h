#ifndef __OMNIHAND_CONTROLLER_H
#define __OMNIHAND_CONTROLLER_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include <stdint.h>

#define OMNIHAND_DBG_WORDS 216U

typedef struct
{
  FDCAN_HandleTypeDef *fdcan;
  I2C_HandleTypeDef *touch_i2c;
  UART_HandleTypeDef *rs485_uart;
  UART_HandleTypeDef *hls_uart;
  UART_HandleTypeDef *scs_uart;
  GPIO_TypeDef *rs485_de_port;
  uint16_t rs485_de_pin;
} OmniHandHwIf_t;

HAL_StatusTypeDef OmniHand_ControllerInit(const OmniHandHwIf_t *hw);
void OmniHand_UsbCdcReceive(const uint8_t *data, uint32_t len);
void OmniHand_ServoTimerIrqHandler(void);
void OmniHand_ScsTimerIrqHandler(void);
void OmniHand_FilterHlsLineNoiseIrq(UART_HandleTypeDef *huart);
extern volatile uint32_t g_omnihand_dbg[OMNIHAND_DBG_WORDS];

#ifdef __cplusplus
}
#endif

#endif /* __OMNIHAND_CONTROLLER_H */
