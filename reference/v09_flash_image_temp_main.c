/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "i2c.h"
#include "spi.h"
#include "usart.h"
#include "xspi.h"
#include "extmem.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define TINY1C_I2C_ADDR    (0x3CU << 1)
#define TINY1C_SPI_CS_PORT GPIOD
#define TINY1C_SPI_CS_PIN  GPIO_PIN_7
#define TINY1C_VSYNC_PORT  GPIOH
#define TINY1C_VSYNC_PIN   GPIO_PIN_7
#define TINY1C_SPI_LEN     4096U
#define TINY1C_DUMMY_LEN   512U
#define TINY1C_FRAME_LEN   (256U * 192U * 2U)
#define TINY1C_FRAME_WIDTH 256U
#define TINY1C_FRAME_HEIGHT 192U
#define TINY1C_UART_BIN_CHUNK 128U
#define TINY1C_CMD_IMAGE 0xAAU
#define TINY1C_CMD_TEMP  0xCCU
#define TINY1C_FLASH_IMAGE_SLOT_ADDR 0x00300000U
#define TINY1C_FLASH_TEMP_SLOT_ADDR  0x00320000U
#define TINY1C_FLASH_HEADER_LEN 256U
#define TINY1C_FLASH_MAGIC 0x46433154U
#define TINY1C_FLASH_VERSION 1U
#define TINY1C_FLASH_TOTAL_LEN (TINY1C_FLASH_HEADER_LEN + TINY1C_FRAME_LEN)
#define TINY1C_WARMUP_DISCARD_FRAMES 2U

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
static uint8_t tiny1c_spi_tx[TINY1C_SPI_LEN];
static uint8_t tiny1c_spi_rx[TINY1C_SPI_LEN];
static uint8_t tiny1c_frame[TINY1C_FRAME_LEN];
static uint8_t tiny1c_flash_frame[TINY1C_FRAME_LEN];
static uint8_t tiny1c_preview_started = 0U;
static uint8_t tiny1c_warmup_discard_pending = 0U;
static uint8_t tiny1c_last_frame_command = 0U;
static uint8_t tiny1c_frame_valid = 0U;
static uint8_t tiny1c_flash_ready = 0U;
static uint8_t tiny1c_last_flash_command = 0U;
static uint8_t tiny1c_flash_frame_valid = 0U;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
static void Debug_Print(const char *msg);
static void Debug_PrintHex8(uint8_t value);
static void Debug_PrintHex16(uint16_t value);
static void Debug_PrintU32(uint32_t value);
static void Debug_PrintHex32(uint32_t value);
static uint32_t Tiny1C_Crc32(const uint8_t *data, uint32_t len);
static HAL_StatusTypeDef Tiny1C_UART_SendBinary(const uint8_t *data, uint32_t len);
static void Tiny1C_PutLe32(uint8_t *data, uint32_t value);
static uint32_t Tiny1C_GetLe32(const uint8_t *data);
static HAL_StatusTypeDef Tiny1C_Flash_EnsureReady(void);
static void Tiny1C_I2C_Test(void);
static void Tiny1C_SPI_CS_Init(void);
static void Tiny1C_SPI_CS_Low(void);
static void Tiny1C_SPI_CS_High(void);
static void Tiny1C_VSYNC_Init(void);
static void Tiny1C_VSYNC_Test(void);
static HAL_StatusTypeDef Tiny1C_WriteMem(uint16_t reg, const uint8_t *data, uint16_t len);
static HAL_StatusTypeDef Tiny1C_SPI_ReadChunk(uint8_t command, uint32_t chunk_len, uint8_t control_cs);
static HAL_StatusTypeDef Tiny1C_PreviewStart(void);
static HAL_StatusTypeDef Tiny1C_EnsurePreviewStarted(void);
static HAL_StatusTypeDef Tiny1C_ReadFrameRaw(uint8_t first_command, uint8_t *frame_buffer);
static void Tiny1C_ReadFrameTest(uint8_t first_command, const char *frame_name);
static void Tiny1C_DumpFrameHex(void);
static void Tiny1C_DumpFrameBinary(void);
static void Tiny1C_DumpFrameBinaryFromBuffer(const uint8_t *data, uint8_t command, const char *tag);
static uint8_t Tiny1C_CommandIsFrame(uint8_t command);
static uint32_t Tiny1C_FlashSlotAddr(uint8_t command);
static const char *Tiny1C_FrameNameByCommand(uint8_t command);
static void Tiny1C_Flash_InitTest(void);
static HAL_StatusTypeDef Tiny1C_Flash_WriteFrame(uint8_t command);
static void Tiny1C_Flash_WriteCurrentFrame(void);
static HAL_StatusTypeDef Tiny1C_Flash_CaptureAndWriteFrame(uint8_t command);
static void Tiny1C_Flash_WriteBothFrames(void);
static void Tiny1C_Flash_ReadBackFrame(uint8_t command);
static void Tiny1C_Flash_ReadBack(void);
static void Tiny1C_Flash_ReadBackBothFrames(void);
static void Tiny1C_Flash_DumpReadBackBinary(uint8_t command);
static void Tiny1C_Flash_DumpBothReadBackBinary(void);
static void Tiny1C_SPI_Test(void);
static void Tiny1C_Temp_Test(void);

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_USART3_UART_Init();
  MX_I2C2_Init();
  Tiny1C_SPI_CS_Init();
  Tiny1C_VSYNC_Init();
  MX_SPI3_Init();
  MX_XSPI2_Init();
  /* USER CODE BEGIN 2 */
  const uint8_t boot_msg[] = "\r\n[FSBL] LED/USART3/I2C2/SPI3/VSYNC/XSPI test start\r\n[FSBL] send 'i' I2C, 'v' VSYNC, 's' image, 't' temp, 'd' HEX, 'b' RAM binary\r\n[FSBL] send 'w' write current frame, 'a' write image+temp, 'r' read current, 'R' read both\r\n[FSBL] send 'p' flash current binary, 'P' flash image+temp binary, 'f' flash init\r\n[FSBL] first image/temp command starts preview once\r\n";
  HAL_UART_Transmit(&huart3, (uint8_t *)boot_msg, sizeof(boot_msg) - 1U, HAL_MAX_DELAY);

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    HAL_GPIO_TogglePin(LED_GPIO_Port, LED_Pin);

    const uint8_t tick_msg[] = "[FSBL] tick\r\n";
    HAL_UART_Transmit(&huart3, (uint8_t *)tick_msg, sizeof(tick_msg) - 1U, 100U);

    for (uint32_t i = 0U; i < 50U; i++)
    {
      uint8_t rx_data;

      if (HAL_UART_Receive(&huart3, &rx_data, 1U, 10U) == HAL_OK)
      {
        const uint8_t rx_prefix[] = "[FSBL] rx: ";
        const uint8_t crlf[] = "\r\n";

        HAL_UART_Transmit(&huart3, (uint8_t *)rx_prefix, sizeof(rx_prefix) - 1U, 100U);
        HAL_UART_Transmit(&huart3, &rx_data, 1U, 100U);
        HAL_UART_Transmit(&huart3, (uint8_t *)crlf, sizeof(crlf) - 1U, 100U);

        if ((rx_data == 'i') || (rx_data == 'I'))
        {
          Tiny1C_I2C_Test();
        }
        else if ((rx_data == 's') || (rx_data == 'S'))
        {
          Tiny1C_SPI_Test();
        }
        else if ((rx_data == 't') || (rx_data == 'T'))
        {
          Tiny1C_Temp_Test();
        }
        else if ((rx_data == 'd') || (rx_data == 'D'))
        {
          Tiny1C_DumpFrameHex();
        }
        else if ((rx_data == 'b') || (rx_data == 'B'))
        {
          Tiny1C_DumpFrameBinary();
        }
        else if ((rx_data == 'f') || (rx_data == 'F'))
        {
          Tiny1C_Flash_InitTest();
        }
        else if (rx_data == 'w')
        {
          Tiny1C_Flash_WriteCurrentFrame();
        }
        else if (rx_data == 'a')
        {
          Tiny1C_Flash_WriteBothFrames();
        }
        else if (rx_data == 'r')
        {
          Tiny1C_Flash_ReadBack();
        }
        else if (rx_data == 'R')
        {
          Tiny1C_Flash_ReadBackBothFrames();
        }
        else if (rx_data == 'p')
        {
          Tiny1C_Flash_DumpReadBackBinary(tiny1c_last_frame_command);
        }
        else if (rx_data == 'P')
        {
          Tiny1C_Flash_DumpBothReadBackBinary();
        }
        else if ((rx_data == 'v') || (rx_data == 'V'))
        {
          Tiny1C_VSYNC_Test();
        }
      }
    }
  }
  /* USER CODE END 3 */
}
/* USER CODE BEGIN CLK 1 */
/* USER CODE END CLK 1 */

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the System Power Supply
  */
  if (HAL_PWREx_ConfigSupply(PWR_EXTERNAL_SOURCE_SUPPLY) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure the main internal regulator output voltage
  */
  if (HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1) != HAL_OK)
  {
    Error_Handler();
  }

  /* Enable HSI */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSIDiv = RCC_HSI_DIV1;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL1.PLLState = RCC_PLL_NONE;
  RCC_OscInitStruct.PLL2.PLLState = RCC_PLL_NONE;
  RCC_OscInitStruct.PLL3.PLLState = RCC_PLL_NONE;
  RCC_OscInitStruct.PLL4.PLLState = RCC_PLL_NONE;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Get current CPU/System buses clocks configuration and if necessary switch
 to intermediate HSI clock to ensure target clock can be set
  */
  HAL_RCC_GetClockConfig(&RCC_ClkInitStruct);
  if ((RCC_ClkInitStruct.CPUCLKSource == RCC_CPUCLKSOURCE_IC1) ||
     (RCC_ClkInitStruct.SYSCLKSource == RCC_SYSCLKSOURCE_IC2_IC6_IC11))
  {
    RCC_ClkInitStruct.ClockType = (RCC_CLOCKTYPE_CPUCLK | RCC_CLOCKTYPE_SYSCLK);
    RCC_ClkInitStruct.CPUCLKSource = RCC_CPUCLKSOURCE_HSI;
    RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
    if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct) != HAL_OK)
    {
      /* Initialization Error */
      Error_Handler();
    }
  }

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_NONE;
  RCC_OscInitStruct.PLL1.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL1.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL1.PLLM = 1;
  RCC_OscInitStruct.PLL1.PLLN = 25;
  RCC_OscInitStruct.PLL1.PLLFractional = 0;
  RCC_OscInitStruct.PLL1.PLLP1 = 1;
  RCC_OscInitStruct.PLL1.PLLP2 = 1;
  RCC_OscInitStruct.PLL2.PLLState = RCC_PLL_NONE;
  RCC_OscInitStruct.PLL3.PLLState = RCC_PLL_NONE;
  RCC_OscInitStruct.PLL4.PLLState = RCC_PLL_NONE;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_CPUCLK|RCC_CLOCKTYPE_HCLK
                              |RCC_CLOCKTYPE_SYSCLK|RCC_CLOCKTYPE_PCLK1
                              |RCC_CLOCKTYPE_PCLK2|RCC_CLOCKTYPE_PCLK5
                              |RCC_CLOCKTYPE_PCLK4;
  RCC_ClkInitStruct.CPUCLKSource = RCC_CPUCLKSOURCE_IC1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_IC2_IC6_IC11;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_APB1_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_APB2_DIV1;
  RCC_ClkInitStruct.APB4CLKDivider = RCC_APB4_DIV1;
  RCC_ClkInitStruct.APB5CLKDivider = RCC_APB5_DIV1;
  RCC_ClkInitStruct.IC1Selection.ClockSelection = RCC_ICCLKSOURCE_PLL1;
  RCC_ClkInitStruct.IC1Selection.ClockDivider = 3;
  RCC_ClkInitStruct.IC2Selection.ClockSelection = RCC_ICCLKSOURCE_PLL1;
  RCC_ClkInitStruct.IC2Selection.ClockDivider = 4;
  RCC_ClkInitStruct.IC6Selection.ClockSelection = RCC_ICCLKSOURCE_PLL1;
  RCC_ClkInitStruct.IC6Selection.ClockDivider = 4;
  RCC_ClkInitStruct.IC11Selection.ClockSelection = RCC_ICCLKSOURCE_PLL1;
  RCC_ClkInitStruct.IC11Selection.ClockDivider = 4;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */
static uint32_t Debug_StrLen(const char *msg)
{
  uint32_t len = 0U;

  while (msg[len] != '\0')
  {
    len++;
  }

  return len;
}

static void Debug_Print(const char *msg)
{
  HAL_UART_Transmit(&huart3, (uint8_t *)msg, Debug_StrLen(msg), 100U);
}

static void Debug_PrintHex8(uint8_t value)
{
  static const char hex[] = "0123456789ABCDEF";
  uint8_t out[2];

  out[0] = (uint8_t)hex[(value >> 4) & 0x0FU];
  out[1] = (uint8_t)hex[value & 0x0FU];
  HAL_UART_Transmit(&huart3, out, sizeof(out), 100U);
}

static void Debug_PrintHex16(uint16_t value)
{
  Debug_PrintHex8((uint8_t)((value >> 8) & 0xFFU));
  Debug_PrintHex8((uint8_t)(value & 0xFFU));
}

static void Debug_PrintHex32(uint32_t value)
{
  Debug_PrintHex16((uint16_t)((value >> 16) & 0xFFFFU));
  Debug_PrintHex16((uint16_t)(value & 0xFFFFU));
}

static void Debug_PrintU32(uint32_t value)
{
  char out[10];
  uint32_t len = 0U;

  if (value == 0U)
  {
    Debug_Print("0");
    return;
  }

  while ((value > 0U) && (len < sizeof(out)))
  {
    out[len] = (char)('0' + (value % 10U));
    value /= 10U;
    len++;
  }

  while (len > 0U)
  {
    len--;
    HAL_UART_Transmit(&huart3, (uint8_t *)&out[len], 1U, 100U);
  }
}

static uint32_t Tiny1C_Crc32(const uint8_t *data, uint32_t len)
{
  uint32_t crc = 0xFFFFFFFFU;

  for (uint32_t i = 0U; i < len; i++)
  {
    crc ^= data[i];
    for (uint32_t bit = 0U; bit < 8U; bit++)
    {
      if ((crc & 1U) != 0U)
      {
        crc = (crc >> 1U) ^ 0xEDB88320U;
      }
      else
      {
        crc >>= 1U;
      }
    }
  }

  return ~crc;
}

static HAL_StatusTypeDef Tiny1C_UART_SendBinary(const uint8_t *data, uint32_t len)
{
  uint32_t offset = 0U;

  while (offset < len)
  {
    uint32_t remain = len - offset;
    uint16_t chunk = (remain > TINY1C_UART_BIN_CHUNK) ? TINY1C_UART_BIN_CHUNK : (uint16_t)remain;

    if (HAL_UART_Transmit(&huart3, (uint8_t *)&data[offset], chunk, 1000U) != HAL_OK)
    {
      return HAL_ERROR;
    }
    offset += chunk;
    HAL_Delay(1U);
  }

  return HAL_OK;
}

static void Tiny1C_PutLe32(uint8_t *data, uint32_t value)
{
  data[0] = (uint8_t)(value & 0xFFU);
  data[1] = (uint8_t)((value >> 8) & 0xFFU);
  data[2] = (uint8_t)((value >> 16) & 0xFFU);
  data[3] = (uint8_t)((value >> 24) & 0xFFU);
}

static uint32_t Tiny1C_GetLe32(const uint8_t *data)
{
  return ((uint32_t)data[0]) |
         ((uint32_t)data[1] << 8) |
         ((uint32_t)data[2] << 16) |
         ((uint32_t)data[3] << 24);
}

static HAL_StatusTypeDef Tiny1C_Flash_EnsureReady(void)
{
  if (tiny1c_flash_ready != 0U)
  {
    return HAL_OK;
  }

  Debug_Print("[Flash] EXTMEM init... ");
  if (EXTMEM_Init(EXTMEMORY_1, HAL_RCCEx_GetPeriphCLKFreq(RCC_PERIPHCLK_XSPI2)) != EXTMEM_OK)
  {
    Debug_Print("FAIL\r\n");
    return HAL_ERROR;
  }

  tiny1c_flash_ready = 1U;
  Debug_Print("OK\r\n");
  return HAL_OK;
}

static void Tiny1C_I2C_Test(void)
{
  uint8_t reg0 = 0U;
  uint8_t reg1 = 0U;

  Debug_Print("[Tiny1C] I2C probe 0x3C... ");
  if (HAL_I2C_IsDeviceReady(&hi2c2, TINY1C_I2C_ADDR, 3U, 100U) == HAL_OK)
  {
    Debug_Print("OK\r\n");
  }
  else
  {
    Debug_Print("FAIL\r\n");
    return;
  }

  Debug_Print("[Tiny1C] read 0x0000/0x0001... ");
  if ((HAL_I2C_Mem_Read(&hi2c2, TINY1C_I2C_ADDR, 0x0000U, I2C_MEMADD_SIZE_16BIT, &reg0, 1U, 100U) == HAL_OK) &&
      (HAL_I2C_Mem_Read(&hi2c2, TINY1C_I2C_ADDR, 0x0001U, I2C_MEMADD_SIZE_16BIT, &reg1, 1U, 100U) == HAL_OK))
  {
    Debug_Print("0x");
    Debug_PrintHex8(reg0);
    Debug_Print(" 0x");
    Debug_PrintHex8(reg1);
    Debug_Print(" (expect 0x53 0x52)\r\n");
  }
  else
  {
    Debug_Print("FAIL\r\n");
  }
}

static void Tiny1C_SPI_CS_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  __HAL_RCC_GPIOD_CLK_ENABLE();
  HAL_GPIO_WritePin(TINY1C_SPI_CS_PORT, TINY1C_SPI_CS_PIN, GPIO_PIN_SET);

  GPIO_InitStruct.Pin = TINY1C_SPI_CS_PIN;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(TINY1C_SPI_CS_PORT, &GPIO_InitStruct);
}

static void Tiny1C_SPI_CS_Low(void)
{
  HAL_GPIO_WritePin(TINY1C_SPI_CS_PORT, TINY1C_SPI_CS_PIN, GPIO_PIN_RESET);
}

static void Tiny1C_SPI_CS_High(void)
{
  HAL_GPIO_WritePin(TINY1C_SPI_CS_PORT, TINY1C_SPI_CS_PIN, GPIO_PIN_SET);
}

static void Tiny1C_VSYNC_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  __HAL_RCC_GPIOH_CLK_ENABLE();

  GPIO_InitStruct.Pin = TINY1C_VSYNC_PIN;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(TINY1C_VSYNC_PORT, &GPIO_InitStruct);
}

static void Tiny1C_VSYNC_Test(void)
{
  uint32_t start_tick = HAL_GetTick();
  uint32_t rising_count = 0U;
  uint32_t falling_count = 0U;
  GPIO_PinState last_state = HAL_GPIO_ReadPin(TINY1C_VSYNC_PORT, TINY1C_VSYNC_PIN);

  Debug_Print("[Tiny1C] VSYNC PH7 sample 1000ms, initial=");
  Debug_Print((last_state == GPIO_PIN_SET) ? "H" : "L");
  Debug_Print("... ");

  while ((HAL_GetTick() - start_tick) < 1000U)
  {
    GPIO_PinState state = HAL_GPIO_ReadPin(TINY1C_VSYNC_PORT, TINY1C_VSYNC_PIN);

    if (state != last_state)
    {
      if (state == GPIO_PIN_SET)
      {
        rising_count++;
      }
      else
      {
        falling_count++;
      }
      last_state = state;
    }
  }

  Debug_Print("rising/falling/final: ");
  Debug_PrintU32(rising_count);
  Debug_Print(" ");
  Debug_PrintU32(falling_count);
  Debug_Print(" ");
  Debug_Print((last_state == GPIO_PIN_SET) ? "H" : "L");
  Debug_Print("\r\n");
}

static HAL_StatusTypeDef Tiny1C_WriteMem(uint16_t reg, const uint8_t *data, uint16_t len)
{
  return HAL_I2C_Mem_Write(&hi2c2, TINY1C_I2C_ADDR, reg, I2C_MEMADD_SIZE_16BIT, (uint8_t *)data, len, 200U);
}

static HAL_StatusTypeDef Tiny1C_SPI_ReadChunk(uint8_t command, uint32_t chunk_len, uint8_t control_cs)
{
  tiny1c_spi_tx[0] = command;

  if (control_cs != 0U)
  {
    Tiny1C_SPI_CS_Low();
  }
  if (HAL_SPI_TransmitReceive(&hspi3, tiny1c_spi_tx, tiny1c_spi_rx, (uint16_t)chunk_len, 1000U) == HAL_OK)
  {
    if (control_cs != 0U)
    {
      Tiny1C_SPI_CS_High();
    }
    return HAL_OK;
  }

  if (control_cs != 0U)
  {
    Tiny1C_SPI_CS_High();
  }
  return HAL_ERROR;
}

static HAL_StatusTypeDef Tiny1C_PreviewStart(void)
{
  const uint8_t stop_preview[] = {0x0FU, 0x02U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U};
  const uint8_t start_preview_0[] = {0x0FU, 0xC1U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x08U};
  const uint8_t start_preview_1[] = {0x00U, 0x00U, 0x01U, 0x00U, 0x01U, 0x80U, 0x19U, 0x08U};

  Debug_Print("[Tiny1C] preview stop... ");
  if (Tiny1C_WriteMem(0x1D00U, stop_preview, sizeof(stop_preview)) == HAL_OK)
  {
    Debug_Print("OK\r\n");
  }
  else
  {
    Debug_Print("FAIL\r\n");
    return HAL_ERROR;
  }

  HAL_Delay(100U);

  Debug_Print("[Tiny1C] preview start SPI 256x384... ");
  if ((Tiny1C_WriteMem(0x9D00U, start_preview_0, sizeof(start_preview_0)) == HAL_OK) &&
      (Tiny1C_WriteMem(0x1D08U, start_preview_1, sizeof(start_preview_1)) == HAL_OK))
  {
    Debug_Print("OK\r\n");
  }
  else
  {
    Debug_Print("FAIL\r\n");
    return HAL_ERROR;
  }

  Debug_Print("[Tiny1C] warmup 5000ms...\r\n");
  HAL_Delay(5000U);

  return HAL_OK;
}

static HAL_StatusTypeDef Tiny1C_EnsurePreviewStarted(void)
{
  if (tiny1c_preview_started != 0U)
  {
    Debug_Print("[Tiny1C] preview already started\r\n");
    return HAL_OK;
  }

  if (Tiny1C_PreviewStart() == HAL_OK)
  {
    tiny1c_preview_started = 1U;
    tiny1c_warmup_discard_pending = TINY1C_WARMUP_DISCARD_FRAMES;
    return HAL_OK;
  }

  return HAL_ERROR;
}

static HAL_StatusTypeDef Tiny1C_ReadFrameRaw(uint8_t first_command, uint8_t *frame_buffer)
{
  uint32_t copied_count = 0U;

  while (copied_count < TINY1C_FRAME_LEN)
  {
    uint8_t command = (copied_count == 0U) ? first_command : 0x55U;
    uint32_t skip_len = (copied_count == 0U) ? TINY1C_DUMMY_LEN : 1U;
    uint32_t available_len = TINY1C_SPI_LEN - skip_len;
    uint32_t remain_len = TINY1C_FRAME_LEN - copied_count;
    uint32_t copy_len = (remain_len < available_len) ? remain_len : available_len;

    if (Tiny1C_SPI_ReadChunk(command, TINY1C_SPI_LEN, 1U) != HAL_OK)
    {
      return HAL_ERROR;
    }

    if (frame_buffer != NULL)
    {
      for (uint32_t i = 0U; i < copy_len; i++)
      {
        frame_buffer[copied_count + i] = tiny1c_spi_rx[skip_len + i];
      }
    }

    copied_count += copy_len;
  }

  return HAL_OK;
}

static void Tiny1C_ReadFrameTest(uint8_t first_command, const char *frame_name)
{
  uint32_t zero_count = 0U;
  uint32_t ff_count = 0U;
  uint32_t other_count = 0U;
  uint32_t pixel_count = 0U;
  uint32_t nonzero_pixel_count = 0U;
  uint16_t min_pixel = 0xFFFFU;
  uint16_t max_pixel = 0x0000U;
  uint8_t first_data[16] = {0};
  uint8_t last_data[16] = {0};

  if (tiny1c_warmup_discard_pending > 0U)
  {
    Debug_Print("[Tiny1C] discard startup frames: ");
    Debug_PrintU32(tiny1c_warmup_discard_pending);
    Debug_Print("\r\n");

    while (tiny1c_warmup_discard_pending > 0U)
    {
      Debug_Print("[Tiny1C] discard frame... ");
      if (Tiny1C_ReadFrameRaw(first_command, NULL) != HAL_OK)
      {
        Debug_Print("FAIL\r\n");
        return;
      }
      tiny1c_warmup_discard_pending--;
      Debug_Print("OK\r\n");
      HAL_Delay(30U);
    }
  }

  Debug_Print("[Tiny1C] SPI3 read ");
  Debug_Print(frame_name);
  Debug_Print(" frame 98304 bytes... ");
  Debug_Print("chunk=");
  Debug_PrintU32(TINY1C_SPI_LEN);
  Debug_Print(", cs=chunk, skip=first512/cont1... ");

  if (Tiny1C_ReadFrameRaw(first_command, tiny1c_frame) != HAL_OK)
  {
    tiny1c_frame_valid = 0U;
    Debug_Print("FAIL\r\n");
    return;
  }

  tiny1c_frame_valid = 1U;

  for (uint32_t frame_idx = 0U; frame_idx < TINY1C_FRAME_LEN; frame_idx++)
  {
    uint8_t value = tiny1c_frame[frame_idx];

    if (frame_idx < sizeof(first_data))
    {
      first_data[frame_idx] = value;
    }
    if (frame_idx >= (TINY1C_FRAME_LEN - sizeof(last_data)))
    {
      last_data[frame_idx - (TINY1C_FRAME_LEN - sizeof(last_data))] = value;
    }

    if (value == 0x00U)
    {
      zero_count++;
    }
    else if (value == 0xFFU)
    {
      ff_count++;
    }
    else
    {
      other_count++;
    }

    if ((frame_idx & 1U) != 0U)
    {
      uint8_t lo = tiny1c_frame[frame_idx - 1U];
      uint8_t hi = value;
      uint16_t pixel = (uint16_t)lo | ((uint16_t)hi << 8);

      if (pixel < min_pixel)
      {
        min_pixel = pixel;
      }
      if (pixel > max_pixel)
      {
        max_pixel = pixel;
      }
      if (pixel != 0U)
      {
        nonzero_pixel_count++;
      }
      pixel_count++;
    }
  }

  tiny1c_last_frame_command = first_command;
  Debug_Print("OK\r\n");

  Debug_Print("[Tiny1C] first 16: ");
  for (uint32_t i = 0U; i < sizeof(first_data); i++)
  {
    Debug_Print("0x");
    Debug_PrintHex8(first_data[i]);
    Debug_Print(" ");
  }
  Debug_Print("\r\n");

  Debug_Print("[Tiny1C] first 8 u16: ");
  for (uint32_t i = 0U; i < sizeof(first_data); i += 2U)
  {
    uint16_t pixel = (uint16_t)first_data[i] | ((uint16_t)first_data[i + 1U] << 8);

    Debug_Print("0x");
    Debug_PrintHex16(pixel);
    Debug_Print(" ");
  }
  Debug_Print("\r\n");

  Debug_Print("[Tiny1C] last 16: ");
  for (uint32_t i = 0U; i < sizeof(last_data); i++)
  {
    Debug_Print("0x");
    Debug_PrintHex8(last_data[i]);
    Debug_Print(" ");
  }
  Debug_Print("\r\n");

  Debug_Print("[Tiny1C] frame bytes: ");
  Debug_PrintU32(TINY1C_FRAME_LEN);
  Debug_Print("\r\n");

  Debug_Print("[Tiny1C] saved frame buffer: tiny1c_frame, command: 0x");
  Debug_PrintHex8(tiny1c_last_frame_command);
  Debug_Print("\r\n");

  Debug_Print("[Tiny1C] u16 pixels/nonzero/min/max: ");
  Debug_PrintU32(pixel_count);
  Debug_Print(" ");
  Debug_PrintU32(nonzero_pixel_count);
  Debug_Print(" 0x");
  Debug_PrintHex16(min_pixel);
  Debug_Print(" 0x");
  Debug_PrintHex16(max_pixel);
  Debug_Print("\r\n");

  Debug_Print("[Tiny1C] zero/ff/other: ");
  Debug_PrintU32(zero_count);
  Debug_Print(" ");
  Debug_PrintU32(ff_count);
  Debug_Print(" ");
  Debug_PrintU32(other_count);
  Debug_Print("\r\n");
}

static void Tiny1C_DumpFrameHex(void)
{
  static const char hex[] = "0123456789ABCDEF";
  char line[(32U * 2U) + 2U];

  if (tiny1c_last_frame_command == 0U)
  {
    Debug_Print("[Tiny1C] no saved frame, send 's' or 't' first\r\n");
    return;
  }

  Debug_Print("[Tiny1C] dump frame begin\r\n");
  Debug_Print("[Tiny1C] command: 0x");
  Debug_PrintHex8(tiny1c_last_frame_command);
  Debug_Print("\r\n");
  Debug_Print("[Tiny1C] bytes: ");
  Debug_PrintU32(TINY1C_FRAME_LEN);
  Debug_Print("\r\n");
  Debug_Print("BEGIN_TINY1C_FRAME\r\n");

  for (uint32_t offset = 0U; offset < TINY1C_FRAME_LEN; offset += 32U)
  {
    for (uint32_t i = 0U; i < 32U; i++)
    {
      uint8_t value = tiny1c_frame[offset + i];

      line[i * 2U] = hex[(value >> 4) & 0x0FU];
      line[(i * 2U) + 1U] = hex[value & 0x0FU];
    }
    line[64] = '\r';
    line[65] = '\n';
    HAL_UART_Transmit(&huart3, (uint8_t *)line, sizeof(line), 1000U);
  }

  Debug_Print("END_TINY1C_FRAME\r\n");
  Debug_Print("[Tiny1C] dump frame end\r\n");
}

static void Tiny1C_DumpFrameBinary(void)
{
  if (tiny1c_last_frame_command == 0U)
  {
    Debug_Print("[Tiny1C] no saved frame, send 's' or 't' first\r\n");
    return;
  }

  Tiny1C_DumpFrameBinaryFromBuffer(tiny1c_frame, tiny1c_last_frame_command, "RAM");
}

static void Tiny1C_DumpFrameBinaryFromBuffer(const uint8_t *data, uint8_t command, const char *tag)
{
  uint32_t crc = Tiny1C_Crc32(data, TINY1C_FRAME_LEN);

  Debug_Print("[Tiny1C] binary frame begin\r\n");
  Debug_Print("TINY1C_BIN V1 CMD=0x");
  Debug_PrintHex8(command);
  Debug_Print(" WIDTH=");
  Debug_PrintU32(TINY1C_FRAME_WIDTH);
  Debug_Print(" HEIGHT=");
  Debug_PrintU32(TINY1C_FRAME_HEIGHT);
  Debug_Print(" BYTES=");
  Debug_PrintU32(TINY1C_FRAME_LEN);
  Debug_Print(" SOURCE=");
  Debug_Print(tag);
  Debug_Print(" CRC32=0x");
  Debug_PrintHex32(crc);
  Debug_Print("\r\n");
  Debug_Print("BEGIN_TINY1C_BINARY\r\n");
  if (Tiny1C_UART_SendBinary(data, TINY1C_FRAME_LEN) != HAL_OK)
  {
    Debug_Print("\r\n[Tiny1C] binary uart TX fail\r\n");
    return;
  }
  Debug_Print("\r\nEND_TINY1C_BINARY\r\n");
  Debug_Print("[Tiny1C] binary frame end\r\n");
}

static void Tiny1C_Flash_InitTest(void)
{
  EXTMEM_NOR_SFDP_FlashInfoTypeDef info = {0};

  if (Tiny1C_Flash_EnsureReady() != HAL_OK)
  {
    return;
  }

  Debug_Print("[Flash] get info... ");
  if (EXTMEM_GetInfo(EXTMEMORY_1, &info) != EXTMEM_OK)
  {
    Debug_Print("FAIL\r\n");
    return;
  }

  Debug_Print("OK\r\n");
  Debug_Print("[Flash] image slot=0x");
  Debug_PrintHex32(TINY1C_FLASH_IMAGE_SLOT_ADDR);
  Debug_Print(" temp slot=0x");
  Debug_PrintHex32(TINY1C_FLASH_TEMP_SLOT_ADDR);
  Debug_Print(" total=");
  Debug_PrintU32(TINY1C_FLASH_TOTAL_LEN);
  Debug_Print("\r\n");
  Debug_Print("[Flash] size_pow2=");
  Debug_PrintU32(info.FlashSize);
  Debug_Print(" page=");
  Debug_PrintU32(info.PageSize);
  Debug_Print(" erase=");
  Debug_PrintU32(info.EraseType1Size);
  Debug_Print("/");
  Debug_PrintU32(info.EraseType2Size);
  Debug_Print("/");
  Debug_PrintU32(info.EraseType3Size);
  Debug_Print("/");
  Debug_PrintU32(info.EraseType4Size);
  Debug_Print("\r\n");
}

static uint8_t Tiny1C_CommandIsFrame(uint8_t command)
{
  return ((command == TINY1C_CMD_IMAGE) || (command == TINY1C_CMD_TEMP)) ? 1U : 0U;
}

static uint32_t Tiny1C_FlashSlotAddr(uint8_t command)
{
  if (command == TINY1C_CMD_TEMP)
  {
    return TINY1C_FLASH_TEMP_SLOT_ADDR;
  }

  return TINY1C_FLASH_IMAGE_SLOT_ADDR;
}

static const char *Tiny1C_FrameNameByCommand(uint8_t command)
{
  return (command == TINY1C_CMD_TEMP) ? "temp" : "image";
}

static HAL_StatusTypeDef Tiny1C_Flash_WriteFrame(uint8_t command)
{
  uint8_t header[TINY1C_FLASH_HEADER_LEN] = {0};
  uint32_t slot_addr;
  uint32_t crc;

  if (Tiny1C_CommandIsFrame(command) == 0U)
  {
    Debug_Print("[Flash] no selected RAM frame, send 's' or 't' first\r\n");
    return HAL_ERROR;
  }

  if ((tiny1c_frame_valid == 0U) || (tiny1c_last_frame_command != command))
  {
    Debug_Print("[Flash] current RAM frame is not ");
    Debug_Print(Tiny1C_FrameNameByCommand(command));
    Debug_Print(" frame, send '");
    Debug_Print((command == TINY1C_CMD_TEMP) ? "t" : "s");
    Debug_Print("' first\r\n");
    return HAL_ERROR;
  }

  if (Tiny1C_Flash_EnsureReady() != HAL_OK)
  {
    return HAL_ERROR;
  }

  slot_addr = Tiny1C_FlashSlotAddr(command);
  crc = Tiny1C_Crc32(tiny1c_frame, TINY1C_FRAME_LEN);
  Tiny1C_PutLe32(&header[0], TINY1C_FLASH_MAGIC);
  Tiny1C_PutLe32(&header[4], TINY1C_FLASH_VERSION);
  Tiny1C_PutLe32(&header[8], TINY1C_FRAME_WIDTH);
  Tiny1C_PutLe32(&header[12], TINY1C_FRAME_HEIGHT);
  Tiny1C_PutLe32(&header[16], TINY1C_FRAME_LEN);
  Tiny1C_PutLe32(&header[20], crc);
  header[24] = command;

  Debug_Print("[Flash] erase ");
  Debug_Print(Tiny1C_FrameNameByCommand(command));
  Debug_Print(" slot 0x");
  Debug_PrintHex32(slot_addr);
  Debug_Print("... ");
  if (EXTMEM_EraseSector(EXTMEMORY_1, slot_addr, TINY1C_FLASH_TOTAL_LEN) != EXTMEM_OK)
  {
    Debug_Print("FAIL\r\n");
    return HAL_ERROR;
  }
  Debug_Print("OK\r\n");

  Debug_Print("[Flash] write header... ");
  if (EXTMEM_Write(EXTMEMORY_1, slot_addr, header, sizeof(header)) != EXTMEM_OK)
  {
    Debug_Print("FAIL\r\n");
    return HAL_ERROR;
  }
  Debug_Print("OK\r\n");

  Debug_Print("[Flash] write frame ");
  Debug_PrintU32(TINY1C_FRAME_LEN);
  Debug_Print(" bytes... ");
  if (EXTMEM_Write(EXTMEMORY_1, slot_addr + TINY1C_FLASH_HEADER_LEN, tiny1c_frame, TINY1C_FRAME_LEN) != EXTMEM_OK)
  {
    Debug_Print("FAIL\r\n");
    return HAL_ERROR;
  }

  Debug_Print("OK CRC32=0x");
  Debug_PrintHex32(crc);
  Debug_Print("\r\n");
  return HAL_OK;
}

static void Tiny1C_Flash_WriteCurrentFrame(void)
{
  (void)Tiny1C_Flash_WriteFrame(tiny1c_last_frame_command);
}

static HAL_StatusTypeDef Tiny1C_Flash_CaptureAndWriteFrame(uint8_t command)
{
  if (Tiny1C_EnsurePreviewStarted() != HAL_OK)
  {
    return HAL_ERROR;
  }

  Tiny1C_ReadFrameTest(command, Tiny1C_FrameNameByCommand(command));
  if ((tiny1c_frame_valid == 0U) || (tiny1c_last_frame_command != command))
  {
    return HAL_ERROR;
  }

  return Tiny1C_Flash_WriteFrame(command);
}

static void Tiny1C_Flash_WriteBothFrames(void)
{
  Debug_Print("[Flash] capture+write image and temp start\r\n");

  if (Tiny1C_Flash_CaptureAndWriteFrame(TINY1C_CMD_IMAGE) != HAL_OK)
  {
    Debug_Print("[Flash] image capture/write failed\r\n");
    return;
  }

  HAL_Delay(30U);

  if (Tiny1C_Flash_CaptureAndWriteFrame(TINY1C_CMD_TEMP) != HAL_OK)
  {
    Debug_Print("[Flash] temp capture/write failed\r\n");
    return;
  }

  Debug_Print("[Flash] capture+write image and temp done\r\n");
}

static void Tiny1C_Flash_ReadBackFrame(uint8_t command)
{
  uint8_t header[TINY1C_FLASH_HEADER_LEN] = {0};
  uint32_t slot_addr;
  uint32_t magic;
  uint32_t version;
  uint32_t width;
  uint32_t height;
  uint32_t bytes;
  uint32_t saved_crc;
  uint32_t read_crc;

  if (Tiny1C_CommandIsFrame(command) == 0U)
  {
    Debug_Print("[Flash] no selected frame, send 's' or 't' first\r\n");
    return;
  }

  if (Tiny1C_Flash_EnsureReady() != HAL_OK)
  {
    return;
  }

  slot_addr = Tiny1C_FlashSlotAddr(command);

  Debug_Print("[Flash] read ");
  Debug_Print(Tiny1C_FrameNameByCommand(command));
  Debug_Print(" header 0x");
  Debug_PrintHex32(slot_addr);
  Debug_Print("... ");
  if (EXTMEM_Read(EXTMEMORY_1, slot_addr, header, sizeof(header)) != EXTMEM_OK)
  {
    Debug_Print("FAIL\r\n");
    return;
  }
  Debug_Print("OK\r\n");

  magic = Tiny1C_GetLe32(&header[0]);
  version = Tiny1C_GetLe32(&header[4]);
  width = Tiny1C_GetLe32(&header[8]);
  height = Tiny1C_GetLe32(&header[12]);
  bytes = Tiny1C_GetLe32(&header[16]);
  saved_crc = Tiny1C_GetLe32(&header[20]);

  Debug_Print("[Flash] header magic=0x");
  Debug_PrintHex32(magic);
  Debug_Print(" ver=");
  Debug_PrintU32(version);
  Debug_Print(" cmd=0x");
  Debug_PrintHex8(header[24]);
  Debug_Print(" ");
  Debug_PrintU32(width);
  Debug_Print("x");
  Debug_PrintU32(height);
  Debug_Print(" bytes=");
  Debug_PrintU32(bytes);
  Debug_Print(" crc=0x");
  Debug_PrintHex32(saved_crc);
  Debug_Print("\r\n");

  if ((magic != TINY1C_FLASH_MAGIC) ||
      (version != TINY1C_FLASH_VERSION) ||
      (width != TINY1C_FRAME_WIDTH) ||
      (height != TINY1C_FRAME_HEIGHT) ||
      (bytes != TINY1C_FRAME_LEN) ||
      (header[24] != command))
  {
    Debug_Print("[Flash] invalid ");
    Debug_Print(Tiny1C_FrameNameByCommand(command));
    Debug_Print(" header\r\n");
    tiny1c_flash_frame_valid = 0U;
    return;
  }

  Debug_Print("[Flash] read frame... ");
  if (EXTMEM_Read(EXTMEMORY_1, slot_addr + TINY1C_FLASH_HEADER_LEN, tiny1c_flash_frame, TINY1C_FRAME_LEN) != EXTMEM_OK)
  {
    Debug_Print("FAIL\r\n");
    tiny1c_flash_frame_valid = 0U;
    return;
  }

  read_crc = Tiny1C_Crc32(tiny1c_flash_frame, TINY1C_FRAME_LEN);
  Debug_Print("OK CRC32=0x");
  Debug_PrintHex32(read_crc);
  Debug_Print((read_crc == saved_crc) ? " MATCH\r\n" : " MISMATCH\r\n");
  tiny1c_last_flash_command = command;
  tiny1c_flash_frame_valid = (read_crc == saved_crc) ? 1U : 0U;
}

static void Tiny1C_Flash_ReadBack(void)
{
  Tiny1C_Flash_ReadBackFrame(tiny1c_last_frame_command);
}

static void Tiny1C_Flash_ReadBackBothFrames(void)
{
  Tiny1C_Flash_ReadBackFrame(TINY1C_CMD_IMAGE);
  Tiny1C_Flash_ReadBackFrame(TINY1C_CMD_TEMP);
}

static void Tiny1C_Flash_DumpReadBackBinary(uint8_t command)
{
  if (Tiny1C_CommandIsFrame(command) == 0U)
  {
    Debug_Print("[Flash] no selected frame, send 's' or 't' first\r\n");
    return;
  }

  if ((tiny1c_flash_frame_valid == 0U) || (tiny1c_last_flash_command != command))
  {
    Debug_Print("[Flash] no valid ");
    Debug_Print(Tiny1C_FrameNameByCommand(command));
    Debug_Print(" readback frame, send 'r' or 'R' first\r\n");
    return;
  }

  Tiny1C_DumpFrameBinaryFromBuffer(tiny1c_flash_frame, command, "FLASH");
}

static void Tiny1C_Flash_DumpBothReadBackBinary(void)
{
  Tiny1C_Flash_ReadBackFrame(TINY1C_CMD_IMAGE);
  Tiny1C_Flash_DumpReadBackBinary(TINY1C_CMD_IMAGE);

  Tiny1C_Flash_ReadBackFrame(TINY1C_CMD_TEMP);
  Tiny1C_Flash_DumpReadBackBinary(TINY1C_CMD_TEMP);
}

static void Tiny1C_SPI_Test(void)
{
  Debug_Print("[Tiny1C] image SPI test start\r\n");

  if (Tiny1C_EnsurePreviewStarted() == HAL_OK)
  {
    Tiny1C_ReadFrameTest(TINY1C_CMD_IMAGE, "image");
  }
}

static void Tiny1C_Temp_Test(void)
{
  Debug_Print("[Tiny1C] temp SPI test start\r\n");

  if (Tiny1C_EnsurePreviewStarted() == HAL_OK)
  {
    Tiny1C_ReadFrameTest(TINY1C_CMD_TEMP, "temp");
  }
}

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
