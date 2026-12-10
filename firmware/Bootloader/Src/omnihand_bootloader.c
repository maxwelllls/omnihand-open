#include "main.h"
#include "usb_device.h"
#include "usbd_core.h"
#include "usbd_cdc_if.h"

#include <stdbool.h>
#include <string.h>

#define BOOT_SERIAL_NODE_ID          0x0001U
#define BOOT_BROADCAST_NODE_ID       0x07FFU

#define BOOT_CMD_GET_MODEL_VERSION   0xCDU
#define BOOT_CMD_OTA_DATA            0xF0U
#define BOOT_CMD_OTA_CONTROL         0xF1U
#define BOOT_CMD_OTA_STATUS          0xF2U

#define BOOT_OTA_SUBCMD_REQUEST      0x01U
#define BOOT_OTA_SUBCMD_BLOCK_BEGIN  0x02U
#define BOOT_OTA_SUBCMD_FINISH       0x03U
#define BOOT_OTA_SUBCMD_REBOOT       0x04U

#define BOOT_APP_ADDR                (FLASH_BASE + 0x11000UL)
#define BOOT_APP_MAX_SIZE            0x37000UL
#define BOOT_VENDOR_STATUS_ADDR      (FLASH_BASE + 0x10800UL)
#define BOOT_VENDOR_STATUS_NORMAL    0x55555555UL
#define BOOT_VENDOR_STATUS_OTA       0xFFFFFFFFUL
#define BOOT_VENDOR_STATUS_CLEAR     0x00000000UL
#define BOOT_OTA_STAGING_ADDR        (FLASH_BASE + 0x48000UL)
#define BOOT_OTA_STAGING_SIZE        0x37000UL
#define BOOT_CONFIG_FLASH_ADDR       (FLASH_BASE + 0x7F000UL)
#define BOOT_APP_STACK_MASK          0x2FFE0000UL
#define BOOT_APP_STACK_BASE          SRAM_BASE
#define BOOT_BLOCK_SIZE              2048U
#define BOOT_CHUNK_SIZE              64U
#define BOOT_CHUNKS_PER_BLOCK        (BOOT_BLOCK_SIZE / BOOT_CHUNK_SIZE)
#define BOOT_MAX_PAYLOAD             80U
#define BOOT_USB_RX_RING_SIZE        4096U
#define BOOT_WAIT_MS                 700U
#define BOOT_NVIC_WORD_COUNT         8U

typedef enum
{
  BOOT_SOURCE_RS485 = 0,
  BOOT_SOURCE_USB = 1
} BootSource_t;

typedef struct
{
  uint8_t stage;
  uint8_t head_index;
  uint8_t payload_len;
  uint8_t payload_index;
  uint8_t crc_l;
  uint16_t node_id;
  uint8_t payload[BOOT_MAX_PAYLOAD];
} BootParser_t;

UART_HandleTypeDef huart1;
extern PCD_HandleTypeDef hpcd_USB_FS;
extern USBD_HandleTypeDef hUsbDeviceFS;

static BootParser_t g_rs485_parser;
static BootParser_t g_usb_parser;
static uint8_t g_usb_rx_ring[BOOT_USB_RX_RING_SIZE];
static volatile uint16_t g_usb_rx_wr;
static volatile uint16_t g_usb_rx_rd;

static uint8_t g_block_buf[BOOT_BLOCK_SIZE];
static uint32_t g_image_size;
static uint16_t g_total_blocks;
static uint16_t g_expected_block;
static uint16_t g_current_block;
static uint16_t g_current_block_crc;
static uint32_t g_padded_image_size;
static uint8_t g_chunk_count;
static uint8_t g_receiving_block;
static uint8_t g_ota_active;
static uint8_t g_ota_committed;

void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART1_UART_Init(void);
static void Boot_ProcessByte(BootParser_t *parser, BootSource_t source, uint8_t byte);
static void Boot_HandleFrame(BootSource_t source, uint8_t cmd, const uint8_t *data, uint8_t len);
static HAL_StatusTypeDef Boot_WriteVendorStatusNormal(void);

static uint16_t Boot_ReadU16Le(const uint8_t *data)
{
  return (uint16_t)((uint16_t)data[0] | ((uint16_t)data[1] << 8U));
}

static uint32_t Boot_ReadU32Le(const uint8_t *data)
{
  return (uint32_t)data[0] |
         ((uint32_t)data[1] << 8U) |
         ((uint32_t)data[2] << 16U) |
         ((uint32_t)data[3] << 24U);
}

static void Boot_WriteU16Le(uint8_t *data, uint16_t value)
{
  data[0] = (uint8_t)(value & 0xFFU);
  data[1] = (uint8_t)((value >> 8U) & 0xFFU);
}

static uint16_t Boot_Crc16Modbus(const uint8_t *data, uint16_t len)
{
  uint16_t crc = 0xFFFFU;

  for (uint16_t i = 0U; i < len; ++i)
  {
    crc ^= data[i];
    for (uint8_t bit = 0U; bit < 8U; ++bit)
    {
      if ((crc & 0x0001U) != 0U)
      {
        crc = (uint16_t)((crc >> 1U) ^ 0xA001U);
      }
      else
      {
        crc >>= 1U;
      }
    }
  }

  return crc;
}

static uint8_t Boot_VendorStatusRequestsOta(void)
{
  return (*(const volatile uint32_t *)BOOT_VENDOR_STATUS_ADDR == BOOT_VENDOR_STATUS_OTA) ? 1U : 0U;
}

static bool Boot_AppIsValid(void)
{
  uint32_t sp = *(const uint32_t *)BOOT_APP_ADDR;
  uint32_t reset = *(const uint32_t *)(BOOT_APP_ADDR + 4U);

  if ((sp & BOOT_APP_STACK_MASK) != BOOT_APP_STACK_BASE)
  {
    return false;
  }
  if ((reset < BOOT_APP_ADDR) || (reset >= (BOOT_APP_ADDR + BOOT_APP_MAX_SIZE)) || ((reset & 1UL) == 0UL))
  {
    return false;
  }
  return true;
}

static void Boot_ClearNvicState(void)
{
  for (uint32_t i = 0U; i < BOOT_NVIC_WORD_COUNT; ++i)
  {
    NVIC->ICER[i] = 0xFFFFFFFFUL;
    NVIC->ICPR[i] = 0xFFFFFFFFUL;
  }
  __DSB();
  __ISB();
}

static void Boot_JumpToApp(void)
{
  uint32_t app_sp = *(const uint32_t *)BOOT_APP_ADDR;
  uint32_t app_reset = *(const uint32_t *)(BOOT_APP_ADDR + 4U);
  void (*app_entry)(void) = (void (*)(void))app_reset;

  __disable_irq();
  (void)USBD_Stop(&hUsbDeviceFS);
  (void)USBD_DeInit(&hUsbDeviceFS);
  Boot_ClearNvicState();
  HAL_RCC_DeInit();
  HAL_DeInit();

  SysTick->CTRL = 0U;
  SysTick->LOAD = 0U;
  SysTick->VAL = 0U;
  SCB->VTOR = BOOT_APP_ADDR;
  __set_MSP(app_sp);
  __DSB();
  __ISB();
  app_entry();
}

static void Boot_ResetParser(BootParser_t *parser)
{
  memset(parser, 0, sizeof(*parser));
}

static void Boot_SendRawSerial(const uint8_t *data, uint16_t len)
{
  HAL_GPIO_WritePin(RS485_DE_GPIO_Port, RS485_DE_Pin, GPIO_PIN_SET);
  (void)HAL_UART_Transmit(&huart1, (uint8_t *)data, len, 100U);
  while (__HAL_UART_GET_FLAG(&huart1, UART_FLAG_TC) == RESET)
  {
  }
  HAL_GPIO_WritePin(RS485_DE_GPIO_Port, RS485_DE_Pin, GPIO_PIN_RESET);
}

static void Boot_SendRawUsb(const uint8_t *data, uint16_t len)
{
  for (uint8_t retry = 0U; retry < 20U; ++retry)
  {
    if (CDC_Transmit_FS((uint8_t *)data, len) == USBD_OK)
    {
      return;
    }
    HAL_Delay(2U);
  }
}

static void Boot_SendFrame(BootSource_t source, uint8_t cmd, const uint8_t *data, uint8_t len)
{
  uint8_t frame[5U + 1U + BOOT_MAX_PAYLOAD + 2U];
  uint16_t payload_len = (uint16_t)len + 1U;
  uint16_t crc;

  if (len > BOOT_MAX_PAYLOAD)
  {
    return;
  }

  frame[0] = 0xEEU;
  frame[1] = 0xAAU;
  frame[2] = (uint8_t)(BOOT_SERIAL_NODE_ID & 0xFFU);
  frame[3] = (uint8_t)((BOOT_SERIAL_NODE_ID >> 8U) & 0xFFU);
  frame[4] = (uint8_t)payload_len;
  frame[5] = cmd;
  if ((data != NULL) && (len > 0U))
  {
    memcpy(&frame[6], data, len);
  }

  crc = Boot_Crc16Modbus(frame, (uint16_t)(5U + payload_len));
  frame[5U + payload_len] = (uint8_t)(crc & 0xFFU);
  frame[6U + payload_len] = (uint8_t)((crc >> 8U) & 0xFFU);

  if (source == BOOT_SOURCE_USB)
  {
    Boot_SendRawUsb(frame, (uint16_t)(7U + payload_len));
  }
  else
  {
    Boot_SendRawSerial(frame, (uint16_t)(7U + payload_len));
  }
}

static void Boot_SendStatus(BootSource_t source, uint8_t subcmd, uint8_t status, uint16_t arg)
{
  uint8_t out[5] = { subcmd, status, 0U, 0U, 0U };

  if (subcmd == 0x1FU)
  {
    out[1] = 0U;
    out[2] = 0U;
    Boot_WriteU16Le(&out[3], arg);
  }
  else
  {
    out[1] = status;
  }
  Boot_SendFrame(source, BOOT_CMD_OTA_STATUS, out, sizeof(out));
}

static void Boot_FlashPageInfo(uint32_t address, uint32_t *bank, uint32_t *page)
{
  *bank = FLASH_BANK_1;
#if defined(FLASH_OPTR_DBANK)
  if (READ_BIT(FLASH->OPTR, FLASH_OPTR_DBANK) != 0U)
  {
    if (address >= (FLASH_BASE + FLASH_BANK_SIZE))
    {
      *bank = FLASH_BANK_2;
      *page = (address - FLASH_BASE - FLASH_BANK_SIZE) / FLASH_PAGE_SIZE;
    }
    else
    {
      *page = (address - FLASH_BASE) / FLASH_PAGE_SIZE;
    }
  }
  else
#endif
  {
    *page = (address - FLASH_BASE) / FLASH_PAGE_SIZE;
  }
}

static bool Boot_StagedImageIsValid(void)
{
  uint32_t sp = *(const uint32_t *)BOOT_OTA_STAGING_ADDR;
  uint32_t reset = *(const uint32_t *)(BOOT_OTA_STAGING_ADDR + 4U);

  if ((g_image_size == 0U) || (g_image_size > BOOT_APP_MAX_SIZE) || (g_padded_image_size > BOOT_OTA_STAGING_SIZE))
  {
    return false;
  }
  if ((sp & BOOT_APP_STACK_MASK) != BOOT_APP_STACK_BASE)
  {
    return false;
  }
  if ((reset < BOOT_APP_ADDR) || (reset >= (BOOT_APP_ADDR + BOOT_APP_MAX_SIZE)) || ((reset & 1UL) == 0UL))
  {
    return false;
  }
  return true;
}

static HAL_StatusTypeDef Boot_EraseFlashArea(uint32_t start_addr, uint32_t padded_len, uint32_t limit_addr)
{
  HAL_StatusTypeDef status;
  uint32_t page_error = 0U;
  uint32_t end = start_addr + padded_len;

  if ((padded_len == 0U) || (end < start_addr) || (end > limit_addr))
  {
    return HAL_ERROR;
  }

  status = HAL_FLASH_Unlock();
  if (status != HAL_OK)
  {
    return status;
  }

  for (uint32_t address = start_addr; address < end; address += FLASH_PAGE_SIZE)
  {
    FLASH_EraseInitTypeDef erase = {0};
    Boot_FlashPageInfo(address, &erase.Banks, &erase.Page);
    erase.TypeErase = FLASH_TYPEERASE_PAGES;
    erase.NbPages = 1U;
    status = HAL_FLASHEx_Erase(&erase, &page_error);
    if (status != HAL_OK)
    {
      break;
    }
  }

  (void)HAL_FLASH_Lock();
  return status;
}

static HAL_StatusTypeDef Boot_WriteFlashRange(uint32_t address, const uint8_t *data, uint32_t len)
{
  HAL_StatusTypeDef status;

  if ((data == NULL) || (len == 0U) || ((len % 8U) != 0U))
  {
    return HAL_ERROR;
  }

  status = HAL_FLASH_Unlock();
  if (status != HAL_OK)
  {
    return status;
  }

  for (uint32_t ofs = 0U; ofs < len; ofs += 8U)
  {
    uint64_t word;
    memcpy(&word, &data[ofs], sizeof(word));
    if (word == 0xFFFFFFFFFFFFFFFFULL)
    {
      continue;
    }
    status = HAL_FLASH_Program(FLASH_TYPEPROGRAM_DOUBLEWORD, address + ofs, word);
    if (status != HAL_OK)
    {
      break;
    }
  }

  (void)HAL_FLASH_Lock();
  return status;
}

static HAL_StatusTypeDef Boot_WriteVendorStatusNormal(void)
{
  uint8_t page_buf[FLASH_PAGE_SIZE];
  uint32_t page_start = BOOT_VENDOR_STATUS_ADDR -
                        ((BOOT_VENDOR_STATUS_ADDR - FLASH_BASE) % FLASH_PAGE_SIZE);
  uint32_t status_ofs = BOOT_VENDOR_STATUS_ADDR - page_start;
  uint64_t status_word = ((uint64_t)BOOT_VENDOR_STATUS_CLEAR << 32U) |
                         BOOT_VENDOR_STATUS_NORMAL;
  uint64_t current_word;

  memcpy(&current_word, (const void *)BOOT_VENDOR_STATUS_ADDR, sizeof(current_word));
  if (current_word == status_word)
  {
    return HAL_OK;
  }

  memcpy(page_buf, (const void *)page_start, sizeof(page_buf));
  memcpy(&page_buf[status_ofs], &status_word, sizeof(status_word));

  if (Boot_EraseFlashArea(page_start, FLASH_PAGE_SIZE, page_start + FLASH_PAGE_SIZE) != HAL_OK)
  {
    return HAL_ERROR;
  }

  return Boot_WriteFlashRange(page_start, page_buf, sizeof(page_buf));
}

static HAL_StatusTypeDef Boot_WriteBlock(uint16_t block_index, const uint8_t *data)
{
  uint32_t address = BOOT_OTA_STAGING_ADDR + ((uint32_t)block_index * BOOT_BLOCK_SIZE);

  if ((address < BOOT_OTA_STAGING_ADDR) || ((address + BOOT_BLOCK_SIZE) > (BOOT_OTA_STAGING_ADDR + BOOT_OTA_STAGING_SIZE)))
  {
    return HAL_ERROR;
  }

  return Boot_WriteFlashRange(address, data, BOOT_BLOCK_SIZE);
}

static bool Boot_FlashEquals(uint32_t address, const uint8_t *data, uint32_t len)
{
  if (data == NULL)
  {
    return false;
  }
  for (uint32_t i = 0U; i < len; ++i)
  {
    if (*(const uint8_t *)(address + i) != data[i])
    {
      return false;
    }
  }
  return true;
}

static HAL_StatusTypeDef Boot_CopyStagingToApp(void)
{
  HAL_StatusTypeDef status;
  uint8_t page_buf[FLASH_PAGE_SIZE];
  uint32_t copied = 0U;

  if ((g_expected_block != g_total_blocks) || !Boot_StagedImageIsValid())
  {
    return HAL_ERROR;
  }

  status = Boot_EraseFlashArea(BOOT_APP_ADDR, g_padded_image_size, BOOT_APP_ADDR + BOOT_APP_MAX_SIZE);
  if (status != HAL_OK)
  {
    return status;
  }

  while (copied < g_padded_image_size)
  {
    uint32_t chunk = g_padded_image_size - copied;
    if (chunk > sizeof(page_buf))
    {
      chunk = sizeof(page_buf);
    }
    memcpy(page_buf, (const void *)(BOOT_OTA_STAGING_ADDR + copied), chunk);
    status = Boot_WriteFlashRange(BOOT_APP_ADDR + copied, page_buf, chunk);
    if (status != HAL_OK)
    {
      return status;
    }
    copied += chunk;
  }

  for (uint32_t i = 0U; i < g_image_size; ++i)
  {
    if (*(const uint8_t *)(BOOT_APP_ADDR + i) != *(const uint8_t *)(BOOT_OTA_STAGING_ADDR + i))
    {
      return HAL_ERROR;
    }
  }

  return Boot_AppIsValid() ? HAL_OK : HAL_ERROR;
}

static void Boot_HandleOtaRequest(BootSource_t source, const uint8_t *data, uint8_t len)
{
  uint32_t image_size;
  uint32_t padded_len;
  uint16_t total_blocks;
  uint8_t status = 0U;

  if (len < 7U)
  {
    Boot_SendStatus(source, BOOT_OTA_SUBCMD_REQUEST, 1U, 0U);
    return;
  }

  image_size = Boot_ReadU32Le(&data[1]);
  total_blocks = Boot_ReadU16Le(&data[5]);
  if (total_blocks == 0U)
  {
    total_blocks = (uint16_t)((image_size + BOOT_BLOCK_SIZE - 1U) / BOOT_BLOCK_SIZE);
  }

  if ((g_ota_active != 0U) && (image_size == g_image_size) && (total_blocks == g_total_blocks))
  {
    Boot_SendStatus(source, BOOT_OTA_SUBCMD_REQUEST, 0U, 0U);
    return;
  }

  padded_len = (uint32_t)total_blocks * BOOT_BLOCK_SIZE;
  if ((image_size == 0U) ||
      (padded_len < image_size) ||
      (padded_len > BOOT_APP_MAX_SIZE) ||
      (padded_len > BOOT_OTA_STAGING_SIZE) ||
      ((BOOT_OTA_STAGING_ADDR + padded_len) > BOOT_CONFIG_FLASH_ADDR) ||
      (Boot_EraseFlashArea(BOOT_OTA_STAGING_ADDR, padded_len, BOOT_OTA_STAGING_ADDR + BOOT_OTA_STAGING_SIZE) != HAL_OK))
  {
    status = 1U;
    g_ota_active = 0U;
    g_ota_committed = 0U;
  }
  else
  {
    g_image_size = image_size;
    g_total_blocks = total_blocks;
    g_padded_image_size = padded_len;
    g_expected_block = 0U;
    g_current_block = 0U;
    g_current_block_crc = 0U;
    g_chunk_count = 0U;
    g_receiving_block = 0U;
    g_ota_active = 1U;
    g_ota_committed = 0U;
  }

  Boot_SendStatus(source, BOOT_OTA_SUBCMD_REQUEST, status, 0U);
}

static void Boot_HandleBlockBegin(BootSource_t source, const uint8_t *data, uint8_t len)
{
  uint16_t block_index;

  if ((len < 5U) || (g_ota_active == 0U))
  {
    Boot_SendStatus(source, BOOT_OTA_SUBCMD_BLOCK_BEGIN, 1U, 0U);
    return;
  }

  block_index = Boot_ReadU16Le(&data[1]);
  if ((block_index != g_expected_block) || (block_index >= g_total_blocks))
  {
    Boot_SendStatus(source, BOOT_OTA_SUBCMD_BLOCK_BEGIN, 2U, block_index);
    return;
  }

  memset(g_block_buf, 0xFF, sizeof(g_block_buf));
  g_current_block = block_index;
  g_current_block_crc = Boot_ReadU16Le(&data[3]);
  g_chunk_count = 0U;
  g_receiving_block = 1U;
}

static void Boot_HandleDataChunk(BootSource_t source, const uint8_t *data, uint8_t len)
{
  uint16_t block_crc;

  if ((g_receiving_block == 0U) || (len != (BOOT_CHUNK_SIZE + 1U)) || (g_chunk_count >= BOOT_CHUNKS_PER_BLOCK))
  {
    Boot_SendStatus(source, BOOT_OTA_SUBCMD_BLOCK_BEGIN, 3U, g_current_block);
    return;
  }

  memcpy(&g_block_buf[(uint16_t)g_chunk_count * BOOT_CHUNK_SIZE], &data[1], BOOT_CHUNK_SIZE);
  g_chunk_count++;
  if (g_chunk_count < BOOT_CHUNKS_PER_BLOCK)
  {
    return;
  }

  g_receiving_block = 0U;
  block_crc = Boot_Crc16Modbus(g_block_buf, sizeof(g_block_buf));
  if ((block_crc != g_current_block_crc) ||
      (Boot_WriteBlock(g_current_block, g_block_buf) != HAL_OK) ||
      (!Boot_FlashEquals(BOOT_OTA_STAGING_ADDR + ((uint32_t)g_current_block * BOOT_BLOCK_SIZE), g_block_buf, sizeof(g_block_buf))))
  {
    Boot_SendStatus(source, BOOT_OTA_SUBCMD_BLOCK_BEGIN, 4U, g_current_block);
    return;
  }

  Boot_SendStatus(source, BOOT_OTA_SUBCMD_BLOCK_BEGIN, 0U, 0U);
  Boot_SendStatus(source, 0x1FU, 0U, g_current_block);
  g_expected_block = (uint16_t)(g_current_block + 1U);
}

static void Boot_HandleFrame(BootSource_t source, uint8_t cmd, const uint8_t *data, uint8_t len)
{
  if (cmd == BOOT_CMD_GET_MODEL_VERSION)
  {
    static const uint8_t boot_version[10] = { 0x01U, 'W', 'L', 1U, 0U, 1U, 0U, 2U, 2U, 0U };
    Boot_SendFrame(source, BOOT_CMD_GET_MODEL_VERSION, boot_version, sizeof(boot_version));
    return;
  }

  if (cmd == BOOT_CMD_OTA_DATA)
  {
    Boot_HandleDataChunk(source, data, len);
    return;
  }

  if ((cmd != BOOT_CMD_OTA_CONTROL) || (len == 0U))
  {
    return;
  }

  switch (data[0])
  {
    case BOOT_OTA_SUBCMD_REQUEST:
      Boot_HandleOtaRequest(source, data, len);
      break;

    case BOOT_OTA_SUBCMD_BLOCK_BEGIN:
      Boot_HandleBlockBegin(source, data, len);
      break;

    case BOOT_OTA_SUBCMD_FINISH:
      if ((g_ota_committed == 0U) && (Boot_CopyStagingToApp() == HAL_OK))
      {
        if (Boot_WriteVendorStatusNormal() == HAL_OK)
        {
          g_ota_committed = 1U;
        }
      }
      Boot_SendStatus(source, BOOT_OTA_SUBCMD_FINISH, (g_ota_committed != 0U) ? 0U : 1U, 0U);
      break;

    case BOOT_OTA_SUBCMD_REBOOT:
      Boot_SendStatus(source, BOOT_OTA_SUBCMD_REBOOT, 0U, 0U);
      HAL_Delay(20U);
      if (g_ota_committed != 0U)
      {
        (void)Boot_WriteVendorStatusNormal();
      }
      __DSB();
      NVIC_SystemReset();
      break;

    default:
      break;
  }
}

static void Boot_ProcessByte(BootParser_t *parser, BootSource_t source, uint8_t byte)
{
  switch (parser->stage)
  {
    case 0U:
      if ((parser->head_index == 0U) && (byte == 0xEEU))
      {
        parser->head_index = 1U;
      }
      else if ((parser->head_index == 1U) && (byte == 0xAAU))
      {
        parser->head_index = 0U;
        parser->stage = 1U;
      }
      else
      {
        parser->head_index = 0U;
      }
      break;

    case 1U:
      parser->node_id = byte;
      parser->stage = 2U;
      break;

    case 2U:
      parser->node_id |= (uint16_t)byte << 8U;
      parser->stage = 3U;
      break;

    case 3U:
      parser->payload_len = byte;
      if ((parser->payload_len == 0U) || (parser->payload_len > BOOT_MAX_PAYLOAD))
      {
        Boot_ResetParser(parser);
      }
      else
      {
        parser->payload_index = 0U;
        parser->stage = 4U;
      }
      break;

    case 4U:
      parser->payload[parser->payload_index++] = byte;
      if (parser->payload_index >= parser->payload_len)
      {
        parser->stage = 5U;
      }
      break;

    case 5U:
      parser->crc_l = byte;
      parser->stage = 6U;
      break;

    case 6U:
    {
      uint8_t frame[5U + BOOT_MAX_PAYLOAD];
      uint16_t frame_crc = (uint16_t)parser->crc_l | ((uint16_t)byte << 8U);
      uint8_t cmd = parser->payload[0];
      bool crc_ok;

      frame[0] = 0xEEU;
      frame[1] = 0xAAU;
      frame[2] = (uint8_t)(parser->node_id & 0xFFU);
      frame[3] = (uint8_t)((parser->node_id >> 8U) & 0xFFU);
      frame[4] = parser->payload_len;
      memcpy(&frame[5], parser->payload, parser->payload_len);

      crc_ok = (Boot_Crc16Modbus(frame, (uint16_t)(parser->payload_len + 5U)) == frame_crc);
      if ((!crc_ok) &&
          (frame_crc == 0x5555U) &&
          ((cmd == BOOT_CMD_GET_MODEL_VERSION) ||
           ((cmd == BOOT_CMD_OTA_CONTROL) && (parser->payload_len >= 2U) && (parser->payload[1] == BOOT_OTA_SUBCMD_REQUEST))))
      {
        crc_ok = true;
      }

      if (crc_ok && ((parser->node_id == BOOT_SERIAL_NODE_ID) || (parser->node_id == BOOT_BROADCAST_NODE_ID)))
      {
        Boot_HandleFrame(source, cmd, &parser->payload[1], (uint8_t)(parser->payload_len - 1U));
      }
      Boot_ResetParser(parser);
      break;
    }

    default:
      Boot_ResetParser(parser);
      break;
  }
}

static void Boot_PollRs485(void)
{
  uint8_t byte;
  while (HAL_UART_Receive(&huart1, &byte, 1U, 0U) == HAL_OK)
  {
    Boot_ProcessByte(&g_rs485_parser, BOOT_SOURCE_RS485, byte);
  }
}

static void Boot_PollUsb(void)
{
  while (g_usb_rx_rd != g_usb_rx_wr)
  {
    uint8_t byte = g_usb_rx_ring[g_usb_rx_rd];
    g_usb_rx_rd = (uint16_t)((g_usb_rx_rd + 1U) % BOOT_USB_RX_RING_SIZE);
    Boot_ProcessByte(&g_usb_parser, BOOT_SOURCE_USB, byte);
  }
}

void OmniHand_BootUsbReceive(const uint8_t *data, uint32_t len)
{
  if (data == NULL)
  {
    return;
  }

  for (uint32_t i = 0U; i < len; ++i)
  {
    uint16_t next = (uint16_t)((g_usb_rx_wr + 1U) % BOOT_USB_RX_RING_SIZE);
    if (next == g_usb_rx_rd)
    {
      break;
    }
    g_usb_rx_ring[g_usb_rx_wr] = data[i];
    g_usb_rx_wr = next;
  }
}

int main(void)
{
  uint32_t start_tick;
  uint8_t forced_ota;

  HAL_Init();
  forced_ota = Boot_VendorStatusRequestsOta();
  SystemClock_Config();
  MX_GPIO_Init();
  MX_USART1_UART_Init();
  MX_USB_Device_Init();

  start_tick = HAL_GetTick();
  for (;;)
  {
    Boot_PollRs485();
    Boot_PollUsb();
    if ((forced_ota == 0U) &&
        (g_ota_active == 0U) &&
        Boot_AppIsValid() &&
        ((HAL_GetTick() - start_tick) > BOOT_WAIT_MS))
    {
      Boot_JumpToApp();
    }
  }
}

void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1_BOOST);

  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI48 | RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSI48State = RCC_HSI48_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = RCC_PLLM_DIV1;
  RCC_OscInitStruct.PLL.PLLN = 40;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV2;
  RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK |
                                RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK)
  {
    Error_Handler();
  }
}

static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  __HAL_RCC_GPIOF_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  HAL_GPIO_WritePin(RS485_DE_GPIO_Port, RS485_DE_Pin, GPIO_PIN_RESET);

  GPIO_InitStruct.Pin = RS485_DE_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(RS485_DE_GPIO_Port, &GPIO_InitStruct);
}

static void MX_USART1_UART_Init(void)
{
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 460800;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  huart1.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart1.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  huart1.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetTxFifoThreshold(&huart1, UART_TXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetRxFifoThreshold(&huart1, UART_RXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_DisableFifoMode(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
}

void HAL_MspInit(void)
{
  __HAL_RCC_SYSCFG_CLK_ENABLE();
  __HAL_RCC_PWR_CLK_ENABLE();
  HAL_NVIC_SetPriority(PendSV_IRQn, 15, 0);
  HAL_PWREx_DisableUCPDDeadBattery();
}

void HAL_UART_MspInit(UART_HandleTypeDef *uart)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  if (uart->Instance != USART1)
  {
    return;
  }

  __HAL_RCC_USART1_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();

  GPIO_InitStruct.Pin = RS485_TX_Pin | RS485_RX_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  GPIO_InitStruct.Alternate = GPIO_AF7_USART1;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
}

void SysTick_Handler(void)
{
  HAL_IncTick();
}

void USB_LP_IRQHandler(void)
{
  HAL_PCD_IRQHandler(&hpcd_USB_FS);
}

void Error_Handler(void)
{
  __disable_irq();
  while (1)
  {
  }
}
