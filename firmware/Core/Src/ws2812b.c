#include "ws2812b.h"

#include "cmsis_os.h"

#include <string.h>

#define WS2812B_LED_COUNT              1U
#define WS2812B_BITS_PER_LED           24U
#define WS2812B_SPI_BITS_PER_WS_BIT    3U
#define WS2812B_DATA_BYTES             ((WS2812B_LED_COUNT * WS2812B_BITS_PER_LED * WS2812B_SPI_BITS_PER_WS_BIT) / 8U)
#define WS2812B_RESET_BYTES            80U
#define WS2812B_TX_BYTES               (WS2812B_DATA_BYTES + WS2812B_RESET_BYTES)
#define WS2812B_TX_TIMEOUT_MS          10U

#define WS2812B_SPI_ZERO_PATTERN       0x04U
#define WS2812B_SPI_ONE_PATTERN        0x06U

#define WS2812B_DATA_GPIO_PORT         GPIOA
#define WS2812B_DATA_GPIO_PIN          GPIO_PIN_7
#define WS2812B_DATA_GPIO_AF           GPIO_AF5_SPI1

typedef struct
{
  SPI_HandleTypeDef *spi;
  osSemaphoreId_t tx_done_sem;
  uint8_t tx_buf[WS2812B_TX_BYTES];
  uint8_t initialized;
} WS2812B_Context_t;

static WS2812B_Context_t g_ws2812b;

static void WS2812B_DataPinToSpi(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  __HAL_RCC_GPIOA_CLK_ENABLE();
  GPIO_InitStruct.Pin = WS2812B_DATA_GPIO_PIN;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_PULLDOWN;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  GPIO_InitStruct.Alternate = WS2812B_DATA_GPIO_AF;
  HAL_GPIO_Init(WS2812B_DATA_GPIO_PORT, &GPIO_InitStruct);
}

static void WS2812B_DataPinIdleLow(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  __HAL_RCC_GPIOA_CLK_ENABLE();
  HAL_GPIO_WritePin(WS2812B_DATA_GPIO_PORT, WS2812B_DATA_GPIO_PIN, GPIO_PIN_RESET);
  GPIO_InitStruct.Pin = WS2812B_DATA_GPIO_PIN;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_PULLDOWN;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(WS2812B_DATA_GPIO_PORT, &GPIO_InitStruct);
  HAL_GPIO_WritePin(WS2812B_DATA_GPIO_PORT, WS2812B_DATA_GPIO_PIN, GPIO_PIN_RESET);
}

static void WS2812B_WriteEncodedBit(uint32_t *bit_pos, uint8_t bit_value)
{
  uint8_t pattern = (bit_value != 0U) ? WS2812B_SPI_ONE_PATTERN : WS2812B_SPI_ZERO_PATTERN;

  for (int8_t i = 2; i >= 0; --i)
  {
    uint32_t pos = *bit_pos;
    uint32_t byte_index = pos / 8U;
    uint8_t bit_index = (uint8_t)(7U - (pos % 8U));

    if (((pattern >> (uint8_t)i) & 0x01U) != 0U)
    {
      g_ws2812b.tx_buf[byte_index] |= (uint8_t)(1U << bit_index);
    }
    ++(*bit_pos);
  }
}

static void WS2812B_EncodeByte(uint32_t *bit_pos, uint8_t value)
{
  for (int8_t i = 7; i >= 0; --i)
  {
    WS2812B_WriteEncodedBit(bit_pos, (uint8_t)((value >> (uint8_t)i) & 0x01U));
  }
}

HAL_StatusTypeDef WS2812B_Init(SPI_HandleTypeDef *hspi)
{
  if (hspi == NULL)
  {
    return HAL_ERROR;
  }

  memset(&g_ws2812b, 0, sizeof(g_ws2812b));
  g_ws2812b.spi = hspi;
  g_ws2812b.tx_done_sem = osSemaphoreNew(1U, 1U, NULL);
  if (g_ws2812b.tx_done_sem == NULL)
  {
    return HAL_ERROR;
  }

  g_ws2812b.initialized = 1U;
  WS2812B_DataPinIdleLow();
  return HAL_OK;
}

HAL_StatusTypeDef WS2812B_SetRGB(uint8_t red, uint8_t green, uint8_t blue)
{
  HAL_StatusTypeDef status;
  uint32_t bit_pos = 0U;

  if ((g_ws2812b.initialized == 0U) || (g_ws2812b.spi == NULL) || (g_ws2812b.tx_done_sem == NULL))
  {
    return HAL_ERROR;
  }

  if (osSemaphoreAcquire(g_ws2812b.tx_done_sem, WS2812B_TX_TIMEOUT_MS) != osOK)
  {
    return HAL_BUSY;
  }

  memset(g_ws2812b.tx_buf, 0, sizeof(g_ws2812b.tx_buf));

  /* WS2812B samples color in GRB order; SPI uses 100 for 0 and 110 for 1. */
  WS2812B_EncodeByte(&bit_pos, green);
  WS2812B_EncodeByte(&bit_pos, red);
  WS2812B_EncodeByte(&bit_pos, blue);

  WS2812B_DataPinToSpi();
  status = HAL_SPI_Transmit_DMA(g_ws2812b.spi, g_ws2812b.tx_buf, sizeof(g_ws2812b.tx_buf));
  if (status != HAL_OK)
  {
    WS2812B_DataPinIdleLow();
    (void)osSemaphoreRelease(g_ws2812b.tx_done_sem);
  }
  else if (osSemaphoreAcquire(g_ws2812b.tx_done_sem, WS2812B_TX_TIMEOUT_MS) != osOK)
  {
    (void)HAL_SPI_Abort(g_ws2812b.spi);
    WS2812B_DataPinIdleLow();
    (void)osSemaphoreRelease(g_ws2812b.tx_done_sem);
    status = HAL_TIMEOUT;
  }
  else
  {
    (void)osSemaphoreRelease(g_ws2812b.tx_done_sem);
  }

  return status;
}

HAL_StatusTypeDef WS2812B_Off(void)
{
  return WS2812B_SetRGB(0U, 0U, 0U);
}

void HAL_SPI_TxCpltCallback(SPI_HandleTypeDef *hspi)
{
  if ((g_ws2812b.initialized != 0U) && (hspi == g_ws2812b.spi) && (g_ws2812b.tx_done_sem != NULL))
  {
    WS2812B_DataPinIdleLow();
    (void)osSemaphoreRelease(g_ws2812b.tx_done_sem);
  }
}

void HAL_SPI_ErrorCallback(SPI_HandleTypeDef *hspi)
{
  if ((g_ws2812b.initialized != 0U) && (hspi == g_ws2812b.spi) && (g_ws2812b.tx_done_sem != NULL))
  {
    WS2812B_DataPinIdleLow();
    (void)osSemaphoreRelease(g_ws2812b.tx_done_sem);
  }
}
