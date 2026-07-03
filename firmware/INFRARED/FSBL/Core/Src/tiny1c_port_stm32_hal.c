#include "tiny1c_port_stm32_hal.h"

#include "main.h"
#include "i2c.h"
#include "spi.h"
#include "usart.h"
#include "xspi.h"
#include "extmem.h"
#include "gpio.h"

#define TINY1C_SPI_CS_PORT GPIOD
#define TINY1C_SPI_CS_PIN  GPIO_PIN_7
#define TINY1C_VSYNC_PORT  GPIOH
#define TINY1C_VSYNC_PIN   GPIO_PIN_7

static uint8_t tiny1c_spi_tx[TINY1C_DEFAULT_SPI_CHUNK_LEN];
static uint8_t tiny1c_spi_rx[TINY1C_DEFAULT_SPI_CHUNK_LEN];
static uint8_t tiny1c_frame[TINY1C_DEFAULT_FRAME_LEN];
static uint8_t tiny1c_flash_frame[TINY1C_DEFAULT_FRAME_LEN];

tiny1c_t g_tiny1c;

static void Tiny1C_STM32_DelayMs(void *ctx, uint32_t ms)
{
  (void)ctx;
  HAL_Delay(ms);
}

static uint32_t Tiny1C_STM32_TickMs(void *ctx)
{
  (void)ctx;
  return HAL_GetTick();
}

static int Tiny1C_STM32_UartWrite(void *ctx, const uint8_t *data, uint32_t len, uint32_t timeout_ms)
{
  (void)ctx;
  return (HAL_UART_Transmit(&huart3, (uint8_t *)data, (uint16_t)len, timeout_ms) == HAL_OK) ? 0 : -1;
}

static int Tiny1C_STM32_I2cReady(void *ctx, uint16_t addr_8bit, uint32_t trials, uint32_t timeout_ms)
{
  (void)ctx;
  return (HAL_I2C_IsDeviceReady(&hi2c2, addr_8bit, trials, timeout_ms) == HAL_OK) ? 0 : -1;
}

static int Tiny1C_STM32_I2cMemRead(void *ctx, uint16_t addr_8bit, uint16_t reg, uint8_t *data, uint16_t len, uint32_t timeout_ms)
{
  (void)ctx;
  return (HAL_I2C_Mem_Read(&hi2c2, addr_8bit, reg, I2C_MEMADD_SIZE_16BIT, data, len, timeout_ms) == HAL_OK) ? 0 : -1;
}

static int Tiny1C_STM32_I2cMemWrite(void *ctx, uint16_t addr_8bit, uint16_t reg, const uint8_t *data, uint16_t len, uint32_t timeout_ms)
{
  (void)ctx;
  return (HAL_I2C_Mem_Write(&hi2c2, addr_8bit, reg, I2C_MEMADD_SIZE_16BIT, (uint8_t *)data, len, timeout_ms) == HAL_OK) ? 0 : -1;
}

static void Tiny1C_STM32_SpiCsWrite(void *ctx, uint8_t high)
{
  (void)ctx;
  HAL_GPIO_WritePin(TINY1C_SPI_CS_PORT, TINY1C_SPI_CS_PIN, (high != 0U) ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

static int Tiny1C_STM32_SpiTxRx(void *ctx, const uint8_t *tx, uint8_t *rx, uint32_t len, uint32_t timeout_ms)
{
  (void)ctx;
  return (HAL_SPI_TransmitReceive(&hspi3, (uint8_t *)tx, rx, (uint16_t)len, timeout_ms) == HAL_OK) ? 0 : -1;
}

static int Tiny1C_STM32_VsyncRead(void *ctx)
{
  (void)ctx;
  return (HAL_GPIO_ReadPin(TINY1C_VSYNC_PORT, TINY1C_VSYNC_PIN) == GPIO_PIN_SET) ? 1 : 0;
}

static int Tiny1C_STM32_FlashInit(void *ctx)
{
  (void)ctx;
  return (EXTMEM_Init(EXTMEMORY_1, HAL_RCCEx_GetPeriphCLKFreq(RCC_PERIPHCLK_XSPI2)) == EXTMEM_OK) ? 0 : -1;
}

static int Tiny1C_STM32_FlashErase(void *ctx, uint32_t addr, uint32_t len)
{
  (void)ctx;
  return (EXTMEM_EraseSector(EXTMEMORY_1, addr, len) == EXTMEM_OK) ? 0 : -1;
}

static int Tiny1C_STM32_FlashWrite(void *ctx, uint32_t addr, const uint8_t *data, uint32_t len)
{
  (void)ctx;
  return (EXTMEM_Write(EXTMEMORY_1, addr, (uint8_t *)data, len) == EXTMEM_OK) ? 0 : -1;
}

static int Tiny1C_STM32_FlashRead(void *ctx, uint32_t addr, uint8_t *data, uint32_t len)
{
  (void)ctx;
  return (EXTMEM_Read(EXTMEMORY_1, addr, data, len) == EXTMEM_OK) ? 0 : -1;
}

void Tiny1C_STM32_GpioInit(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();

  HAL_GPIO_WritePin(TINY1C_SPI_CS_PORT, TINY1C_SPI_CS_PIN, GPIO_PIN_SET);
  GPIO_InitStruct.Pin = TINY1C_SPI_CS_PIN;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(TINY1C_SPI_CS_PORT, &GPIO_InitStruct);

  GPIO_InitStruct.Pin = TINY1C_VSYNC_PIN;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(TINY1C_VSYNC_PORT, &GPIO_InitStruct);
}

tiny1c_status_t Tiny1C_STM32_Init(void)
{
  tiny1c_port_t port = {0};
  tiny1c_buffers_t buffers = {0};

  port.delay_ms = Tiny1C_STM32_DelayMs;
  port.tick_ms = Tiny1C_STM32_TickMs;
  port.uart_write = Tiny1C_STM32_UartWrite;
  port.i2c_is_ready = Tiny1C_STM32_I2cReady;
  port.i2c_mem_read = Tiny1C_STM32_I2cMemRead;
  port.i2c_mem_write = Tiny1C_STM32_I2cMemWrite;
  port.spi_cs_write = Tiny1C_STM32_SpiCsWrite;
  port.spi_txrx = Tiny1C_STM32_SpiTxRx;
  port.vsync_read = Tiny1C_STM32_VsyncRead;
  port.flash_init = Tiny1C_STM32_FlashInit;
  port.flash_erase = Tiny1C_STM32_FlashErase;
  port.flash_write = Tiny1C_STM32_FlashWrite;
  port.flash_read = Tiny1C_STM32_FlashRead;

  buffers.spi_tx = tiny1c_spi_tx;
  buffers.spi_rx = tiny1c_spi_rx;
  buffers.spi_buf_len = sizeof(tiny1c_spi_tx);
  buffers.frame = tiny1c_frame;
  buffers.frame_buf_len = sizeof(tiny1c_frame);
  buffers.flash_frame = tiny1c_flash_frame;
  buffers.flash_frame_buf_len = sizeof(tiny1c_flash_frame);

  Tiny1C_STM32_GpioInit();
  return Tiny1C_Init(&g_tiny1c, NULL, &port, &buffers);
}

tiny1c_status_t Tiny1C_STM32_ProcessCommand(uint8_t command)
{
  return Tiny1C_ProcessCommand(&g_tiny1c, command);
}

void Tiny1C_STM32_PrintBootMessage(void)
{
  const uint8_t boot_msg[] =
    "\r\n[FSBL] Tiny1C high-fps flash package\r\n"
    "[FSBL] send 'i' I2C, 'v' VSYNC, 's' image, 't' temp, 'd' HEX, 'b' RAM binary\r\n"
    "[FSBL] send 'h/j' baseline image/temp FPS, 'k/l' direct image/temp FPS\r\n"
    "[FSBL] send 'w' write current frame, 'a' write image+temp, 'r' read current, 'R' read both\r\n"
    "[FSBL] send 'p' flash current binary, 'P' flash image+temp binary, 'f' flash init\r\n";

  (void)HAL_UART_Transmit(&huart3, (uint8_t *)boot_msg, sizeof(boot_msg) - 1U, HAL_MAX_DELAY);
}
