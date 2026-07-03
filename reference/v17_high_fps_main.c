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
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <string.h>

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
#define TINY1C_FAST_TEST_FRAMES 30U
#define TINY1C_FAST_DISCARD_FRAMES 2U

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
static uint8_t tiny1c_spi_tx[TINY1C_SPI_LEN];
static uint8_t tiny1c_spi_rx[TINY1C_SPI_LEN];
static uint8_t tiny1c_frame[TINY1C_FRAME_LEN];
static uint8_t tiny1c_preview_started = 0U;
static uint8_t tiny1c_last_frame_command = 0U;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
static void Debug_Print(const char *msg);
static void Debug_PrintHex8(uint8_t value);
static void Debug_PrintHex16(uint16_t value);
static void Debug_PrintU32(uint32_t value);
static void Debug_PrintU32Fixed2(uint32_t value_x100);
static void Debug_PrintHex32(uint32_t value);
static uint32_t Tiny1C_Crc32(const uint8_t *data, uint32_t len);
static HAL_StatusTypeDef Tiny1C_UART_SendBinary(const uint8_t *data, uint32_t len);
static void Tiny1C_I2C_Test(void);
static void Tiny1C_SPI_CS_Init(void);
static void Tiny1C_SPI_CS_Low(void);
static void Tiny1C_SPI_CS_High(void);
static void Tiny1C_VSYNC_Init(void);
static void Tiny1C_VSYNC_Test(void);
static HAL_StatusTypeDef Tiny1C_WriteMem(uint16_t reg, const uint8_t *data, uint16_t len);
static HAL_StatusTypeDef Tiny1C_SwitchFps(uint8_t enable_25fps);
static HAL_StatusTypeDef Tiny1C_SPI_ReadChunk(uint8_t command, uint32_t chunk_len, uint8_t control_cs);
static HAL_StatusTypeDef Tiny1C_SPI_ReadInto(uint8_t command, uint8_t *rx_data, uint32_t chunk_len);
static HAL_StatusTypeDef Tiny1C_PreviewStart(void);
static HAL_StatusTypeDef Tiny1C_EnsurePreviewStarted(void);
static HAL_StatusTypeDef Tiny1C_ReadFrameRaw(uint8_t first_command);
static HAL_StatusTypeDef Tiny1C_ReadFrameRawDirect(uint8_t first_command);
static void Tiny1C_ReadFrameTest(uint8_t first_command, const char *frame_name);
static void Tiny1C_FastReadTest(uint8_t first_command, const char *frame_name, uint32_t frame_count, uint8_t direct_mode);
static void Tiny1C_DumpFrameHex(void);
static void Tiny1C_DumpFrameBinary(void);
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
  /* USER CODE BEGIN 2 */
  const uint8_t boot_msg[] =
      "\r\n[FSBL] LED/USART3/I2C2/SPI3/VSYNC test start\r\n"
      "[FSBL] send 'i' I2C, 'v' VSYNC, 's' image, 't' temp, 'd' HEX dump, 'b' binary dump\r\n"
      "[FSBL] send 'h' fast image read, 'j' fast temp read\r\n"
      "[FSBL] send 'k' fast image direct, 'l' fast temp direct\r\n"
      "[FSBL] first image/temp command starts preview once\r\n";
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
        else if ((rx_data == 'h') || (rx_data == 'H'))
        {
          Tiny1C_FastReadTest(0xAAU, "image", TINY1C_FAST_TEST_FRAMES, 0U);
        }
        else if ((rx_data == 'j') || (rx_data == 'J'))
        {
          Tiny1C_FastReadTest(0xCCU, "temp", TINY1C_FAST_TEST_FRAMES, 0U);
        }
        else if ((rx_data == 'k') || (rx_data == 'K'))
        {
          Tiny1C_FastReadTest(0xAAU, "image-direct", TINY1C_FAST_TEST_FRAMES, 1U);
        }
        else if ((rx_data == 'l') || (rx_data == 'L'))
        {
          Tiny1C_FastReadTest(0xCCU, "temp-direct", TINY1C_FAST_TEST_FRAMES, 1U);
        }
        else if ((rx_data == 'd') || (rx_data == 'D'))
        {
          Tiny1C_DumpFrameHex();
        }
        else if ((rx_data == 'b') || (rx_data == 'B'))
        {
          Tiny1C_DumpFrameBinary();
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

static void Debug_PrintU32Fixed2(uint32_t value_x100)
{
  uint32_t whole = value_x100 / 100U;
  uint32_t frac = value_x100 % 100U;

  Debug_PrintU32(whole);
  Debug_Print(".");
  if (frac < 10U)
  {
    Debug_Print("0");
  }
  Debug_PrintU32(frac);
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

static HAL_StatusTypeDef Tiny1C_SwitchFps(uint8_t enable_25fps)
{
  const uint8_t switch_fps_cmd[] = {0x0FU, 0x08U, enable_25fps, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U};

  return Tiny1C_WriteMem(0x1D00U, switch_fps_cmd, sizeof(switch_fps_cmd));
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

static HAL_StatusTypeDef Tiny1C_SPI_ReadInto(uint8_t command, uint8_t *rx_data, uint32_t chunk_len)
{
  tiny1c_spi_tx[0] = command;

  Tiny1C_SPI_CS_Low();
  if (HAL_SPI_TransmitReceive(&hspi3, tiny1c_spi_tx, rx_data, (uint16_t)chunk_len, 1000U) == HAL_OK)
  {
    Tiny1C_SPI_CS_High();
    return HAL_OK;
  }

  Tiny1C_SPI_CS_High();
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

  Debug_Print("[Tiny1C] switch 25fps... ");
  if (Tiny1C_SwitchFps(1U) == HAL_OK)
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
    return HAL_OK;
  }

  return HAL_ERROR;
}

static HAL_StatusTypeDef Tiny1C_ReadFrameRaw(uint8_t first_command)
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

    memcpy(&tiny1c_frame[copied_count], &tiny1c_spi_rx[skip_len], copy_len);
    copied_count += copy_len;
  }

  tiny1c_last_frame_command = first_command;
  return HAL_OK;
}

static HAL_StatusTypeDef Tiny1C_ReadFrameRawDirect(uint8_t first_command)
{
  uint32_t copied_count = 0U;

  while (copied_count < TINY1C_FRAME_LEN)
  {
    uint8_t command = (copied_count == 0U) ? first_command : 0x55U;
    uint32_t skip_len = (copied_count == 0U) ? TINY1C_DUMMY_LEN : 1U;
    uint32_t available_len = TINY1C_SPI_LEN - skip_len;
    uint32_t remain_len = TINY1C_FRAME_LEN - copied_count;
    uint32_t copy_len = (remain_len < available_len) ? remain_len : available_len;
    uint32_t transfer_len = skip_len + copy_len;

    if (copied_count == 0U)
    {
      if (Tiny1C_SPI_ReadInto(command, tiny1c_spi_rx, transfer_len) != HAL_OK)
      {
        return HAL_ERROR;
      }

      memcpy(&tiny1c_frame[copied_count], &tiny1c_spi_rx[skip_len], copy_len);
    }
    else
    {
      uint8_t saved_byte = tiny1c_frame[copied_count - 1U];

      if (Tiny1C_SPI_ReadInto(command, &tiny1c_frame[copied_count - 1U], transfer_len) != HAL_OK)
      {
        tiny1c_frame[copied_count - 1U] = saved_byte;
        return HAL_ERROR;
      }

      tiny1c_frame[copied_count - 1U] = saved_byte;
    }

    copied_count += copy_len;
  }

  tiny1c_last_frame_command = first_command;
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

  Debug_Print("[Tiny1C] SPI3 read ");
  Debug_Print(frame_name);
  Debug_Print(" frame 98304 bytes... ");
  Debug_Print("chunk=");
  Debug_PrintU32(TINY1C_SPI_LEN);
  Debug_Print(", cs=chunk, skip=first512/cont1... ");

  if (Tiny1C_ReadFrameRaw(first_command) != HAL_OK)
  {
    Debug_Print("FAIL\r\n");
    return;
  }

  Debug_Print("OK\r\n");

  memcpy(first_data, tiny1c_frame, sizeof(first_data));
  memcpy(last_data, &tiny1c_frame[TINY1C_FRAME_LEN - sizeof(last_data)], sizeof(last_data));

  for (uint32_t frame_idx = 0U; frame_idx < TINY1C_FRAME_LEN; frame_idx++)
  {
    uint8_t value = tiny1c_frame[frame_idx];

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

static void Tiny1C_FastReadTest(uint8_t first_command, const char *frame_name, uint32_t frame_count, uint8_t direct_mode)
{
  uint32_t ok_count = 0U;
  uint32_t start_tick;
  uint32_t elapsed_ms;
  uint32_t fps_x100;
  uint32_t crc;
  uint32_t pixel_count = 0U;
  uint32_t nonzero_pixel_count = 0U;
  uint16_t min_pixel = 0xFFFFU;
  uint16_t max_pixel = 0x0000U;

  Debug_Print("[Tiny1C] fast ");
  Debug_Print(frame_name);
  Debug_Print(" read start, frames=");
  Debug_PrintU32(frame_count);
  Debug_Print(", bytes/frame=");
  Debug_PrintU32(TINY1C_FRAME_LEN);
  Debug_Print(", mode=");
  Debug_Print((direct_mode != 0U) ? "direct-trim" : "baseline");
  Debug_Print("\r\n");

  if (Tiny1C_EnsurePreviewStarted() != HAL_OK)
  {
    return;
  }

  Debug_Print("[Tiny1C] discard startup frames: ");
  Debug_PrintU32(TINY1C_FAST_DISCARD_FRAMES);
  Debug_Print("\r\n");
  for (uint32_t i = 0U; i < TINY1C_FAST_DISCARD_FRAMES; i++)
  {
    HAL_StatusTypeDef discard_status = (direct_mode != 0U) ?
        Tiny1C_ReadFrameRawDirect(first_command) :
        Tiny1C_ReadFrameRaw(first_command);

    if (discard_status != HAL_OK)
    {
      Debug_Print("[Tiny1C] discard read FAIL\r\n");
      return;
    }
  }

  Debug_Print("[Tiny1C] timed SPI read begin\r\n");
  start_tick = HAL_GetTick();
  for (uint32_t frame = 0U; frame < frame_count; frame++)
  {
    HAL_StatusTypeDef read_status = (direct_mode != 0U) ?
        Tiny1C_ReadFrameRawDirect(first_command) :
        Tiny1C_ReadFrameRaw(first_command);

    if (read_status != HAL_OK)
    {
      break;
    }

    ok_count++;
    if ((frame & 1U) == 0U)
    {
      HAL_GPIO_TogglePin(LED_GPIO_Port, LED_Pin);
    }
  }
  elapsed_ms = HAL_GetTick() - start_tick;

  if (ok_count == 0U)
  {
    Debug_Print("[Tiny1C] fast read FAIL, no complete frame\r\n");
    return;
  }
  if (elapsed_ms == 0U)
  {
    elapsed_ms = 1U;
  }

  fps_x100 = ((ok_count * 100000U) + (elapsed_ms / 2U)) / elapsed_ms;
  Debug_Print("[Tiny1C] fast result frames/elapsed_ms/fps: ");
  Debug_PrintU32(ok_count);
  Debug_Print("/");
  Debug_PrintU32(elapsed_ms);
  Debug_Print("/");
  Debug_PrintU32Fixed2(fps_x100);
  Debug_Print("\r\n");

  if (ok_count != frame_count)
  {
    Debug_Print("[Tiny1C] warning: requested frames not fully read\r\n");
  }

  for (uint32_t frame_idx = 1U; frame_idx < TINY1C_FRAME_LEN; frame_idx += 2U)
  {
    uint16_t pixel = (uint16_t)tiny1c_frame[frame_idx - 1U] | ((uint16_t)tiny1c_frame[frame_idx] << 8);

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

  crc = Tiny1C_Crc32(tiny1c_frame, TINY1C_FRAME_LEN);
  Debug_Print("[Tiny1C] last frame command/crc32: 0x");
  Debug_PrintHex8(tiny1c_last_frame_command);
  Debug_Print("/0x");
  Debug_PrintHex32(crc);
  Debug_Print("\r\n");

  Debug_Print("[Tiny1C] last frame u16 pixels/nonzero/min/max: ");
  Debug_PrintU32(pixel_count);
  Debug_Print(" ");
  Debug_PrintU32(nonzero_pixel_count);
  Debug_Print(" 0x");
  Debug_PrintHex16(min_pixel);
  Debug_Print(" 0x");
  Debug_PrintHex16(max_pixel);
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
  uint32_t crc;

  if (tiny1c_last_frame_command == 0U)
  {
    Debug_Print("[Tiny1C] no saved frame, send 's' or 't' first\r\n");
    return;
  }

  crc = Tiny1C_Crc32(tiny1c_frame, TINY1C_FRAME_LEN);

  Debug_Print("[Tiny1C] binary frame begin\r\n");
  Debug_Print("TINY1C_BIN V1 CMD=0x");
  Debug_PrintHex8(tiny1c_last_frame_command);
  Debug_Print(" WIDTH=");
  Debug_PrintU32(TINY1C_FRAME_WIDTH);
  Debug_Print(" HEIGHT=");
  Debug_PrintU32(TINY1C_FRAME_HEIGHT);
  Debug_Print(" BYTES=");
  Debug_PrintU32(TINY1C_FRAME_LEN);
  Debug_Print(" CRC32=0x");
  Debug_PrintHex32(crc);
  Debug_Print("\r\n");
  Debug_Print("BEGIN_TINY1C_BINARY\r\n");
  if (Tiny1C_UART_SendBinary(tiny1c_frame, TINY1C_FRAME_LEN) != HAL_OK)
  {
    Debug_Print("\r\n[Tiny1C] binary uart TX fail\r\n");
    return;
  }
  Debug_Print("\r\nEND_TINY1C_BINARY\r\n");
  Debug_Print("[Tiny1C] binary frame end\r\n");
}

static void Tiny1C_SPI_Test(void)
{
  Debug_Print("[Tiny1C] image SPI test start\r\n");

  if (Tiny1C_EnsurePreviewStarted() == HAL_OK)
  {
    Tiny1C_ReadFrameTest(0xAAU, "image");
  }
}

static void Tiny1C_Temp_Test(void)
{
  Debug_Print("[Tiny1C] temp SPI test start\r\n");

  if (Tiny1C_EnsurePreviewStarted() == HAL_OK)
  {
    Tiny1C_ReadFrameTest(0xCCU, "temp");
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
