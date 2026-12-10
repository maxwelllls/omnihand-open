#ifndef WS2812B_H
#define WS2812B_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

HAL_StatusTypeDef WS2812B_Init(SPI_HandleTypeDef *hspi);
HAL_StatusTypeDef WS2812B_SetRGB(uint8_t red, uint8_t green, uint8_t blue);
HAL_StatusTypeDef WS2812B_Off(void);

#ifdef __cplusplus
}
#endif

#endif /* WS2812B_H */
