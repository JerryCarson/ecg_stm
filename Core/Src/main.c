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
#include "adc.h"
#include "crc.h"
#include "dac.h"
#include "dma.h"
#include "spi.h"
#include "tim.h"
#include "usb_device.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "uplink_buffer.h"
#include "downlink_parser.h"
#include "adc_handler.h"
#include "cmd_handler.h"
#include "utility_functions.h"
// #include <stdint.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
volatile uint8_t __ALIGNED(4) ADC1_rxbuf[BUFSIZE];
volatile uint8_t __ALIGNED(4) ADC1_txbuf[4] = {0x00, 0x00, 0x00, 0x00};

volatile uint8_t __ALIGNED(4) ADC2_rxbuf[BUFSIZE];
volatile uint8_t __ALIGNED(4) ADC2_txbuf[4] = {0x00, 0x00, 0x00, 0x00};

// __attribute__((aligned(512))) uint32_t ram_vectors[118];

// void reloc_vec(void)
// {
//   uint32_t *flash_vecs = (uint32_t *)SCB->VTOR;
//   for (size_t i = 0; i < 118; i++)
//   {
//     ram_vectors[i] = flash_vecs[i];
//   }
//   __disable_irq();
//   SCB->VTOR = (uint32_t)ram_vectors;
//   __DSB();
//   __ISB();
//   __enable_irq();
// }

ADC_Telemetry adc_telemetry = {0};

/** @brief Массив данных для генерации синуса (DAC1) */
uint16_t __ALIGNED(4) sine_wave[SINE_WAVE_SAMPLES];

/** @brief Буфер значений внутреннего ADC (сигнал ЭКГ) */
static __ALIGNED(4) uint16_t ecg_buffer[ECG_BUF_SIZE];

/** @brief Кольцевой буфер для потока данных с ПК */
Downlink_USB_Stream usbStream;

volatile bool usb_ready = true;

/** @brief Запрошенный режим сбора. Пишет ТОЛЬКО обработчик команд (process_command). */
volatile AcqMode acq_request;
/** @brief Фактический режим сбора. Трогает ТОЛЬКО analog_reconcile(). */
AcqMode acq_active;
/** @brief Запрос на включение DAC. Пишет ТОЛЬКО обработчик команд. */
volatile bool dac_request;
/** @brief Запрос на включение ЭКГ. Пишет ТОЛЬКО обработчик команд. */
volatile bool ecg_request;
/** @brief Факты о состоянии аналогового тракта. */
AnalogStatus analog_status;

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */
  usbStream.head = usbStream.tail = 0U;
  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */
  GenerateSineWave(sine_wave);
  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */
  /* Стартовое состояние: тракт остановлен (аналог прежнего set_latches()).
     Запрос и факт разделены: команды с ПК пишут acq_request/dac_request,
     железо переводит analog_reconcile() в главном цикле. */
  acq_request = ACQ_MODE_OFF;
  acq_active = ACQ_MODE_OFF;
  dac_request = (bool)false;
  ecg_request = (bool)false;
  analog_status.lo_disrupted = (bool)false;
  analog_status.lo_disrupt_ignored = (bool)false;
  analog_status.dac_running = (bool)false;
  analog_status.ecg_running = (bool)false;
  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_DAC1_Init();
  MX_SPI1_Init();
  MX_TIM6_Init();
  MX_ADC1_Init();
  MX_USB_Device_Init();
  MX_TIM7_Init();
  MX_SPI2_Init();
  MX_CRC_Init();
  MX_SPI3_Init();
  /* USER CODE BEGIN 2 */

  // Тракт в ACQ_MODE_OFF (acq_request/acq_active), START-пины — в LOW в MX_GPIO_Init();
  // stop_all() здесь не вызывается: он переводит АЦП в start/stop по SPI, а на старте
  // АЦП и так в reset-конфигурации (start/stop) и не преобразуют.
  HAL_Delay(100);

  ADS127L11_HardwareSync_Init(&adc1_ctx);
  ADS127L11_HardwareSync_Init(&adc2_ctx);
  // Put ADCs into 3-wire mode (CS is held LOW) right after boot so that
  // register access works even before the first EXT_ADC_RST_CFG command.
  ADC_Init3Wire(&adc1_ctx);
  ADC_Init3Wire(&adc2_ctx);
  // ADS127L11_HardwareSync_Init(&adc2_ctx);

  // ADC_setup(&adc1_ctx);
  // ADC_setup(&adc2_ctx);

  /* Старт ADC1 (чтение сигнала ЭКГ по ивенту от TIM6) */
  if (HAL_ADC_Start_DMA(&hadc1, (uint32_t *)(void *)ecg_buffer, ECG_BUF_SIZE) != HAL_OK)
  {
    Error_Handler();
  }

  // HAL_ADC_Start_DMA(&hadc1, (uint32_t *)(void *)ecg_buffer, ECG_BUF_SIZE);

  /* DAC1 включается по команде EN_DAC через analog_reconcile() */

  // HAL_DACEx_SelfCalibrate(&hdac1, DAC1_CHANNEL_1);

  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CYCCNT = 0;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

  analog_status.dac_running = (bool)false;
  analog_status.ecg_running = (bool)false;

  CRC->CR = (CRC->CR & ~CRC_CR_POLYSIZE_Msk) | CRC_CR_POLYSIZE_1;
  CRC->POL = 0x07U;  // Polynomial
  CRC->INIT = 0x00U; // Initial CRC value

  // reloc_vec();
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    parse_downlink_data(&usbStream);

    ADC_ProcessReady(&adc1_ctx);
    ADC_ProcessReady(&adc2_ctx);

    stream_data_uplink(&DIAG_Stream); // диагностика — с приоритетом перед потоками данных
    stream_data_uplink(&EXT_ADC1_Stream);
    stream_data_uplink(&EXT_ADC2_Stream);
    stream_data_uplink(&INT_ADC_Stream);
    analog_reconcile();
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1_BOOST);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI|RCC_OSCILLATORTYPE_HSI48;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.HSI48State = RCC_HSI48_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = RCC_PLLM_DIV4;
  RCC_OscInitStruct.PLL.PLLN = 85;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV2;
  RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

/** @brief CRC-8 пакета (полином 0x07, init 0, MSB-first).
 *  @details Программный аналог аппаратного CRC (совпадает с приложением).
 *           Вычисляется в ISR, поэтому не трогает общий блок CRC (он занят
 *           главным циклом: process_dma_chunk, downlink_parser, cmd_handler). */
static uint8_t ecg_packet_crc(const Uplink_Packet *packet, uint16_t payload_len)
{
  uint8_t crc = 0U;
  const uint8_t *raw = packet->raw;
  for (uint16_t i = 0U; i < (uint16_t)(HEADER_SIZE + payload_len); i++)
  {
    crc ^= raw[i];
    for (uint8_t bit = 0U; bit < 8U; bit++)
    {
      if ((crc & 0x80U) != 0U)
      {
        crc = (uint8_t)((crc << 1U) ^ 0x07U);
      }
      else
      {
        crc = (uint8_t)(crc << 1U);
      }
    }
  }
  return crc;
}

/** @brief Двойная буферизация сигнала ЭКГ. Срабатывает  при заполнении первой половины буфера*/
void HAL_ADC_ConvHalfCpltCallback(ADC_HandleTypeDef *hadc)
{
  if ((hadc->Instance == ADC1)) /* Включение ЭКГ теперь гейтится TIM7 в analog_reconcile(), здесь — только фильтр отрыва электродов */
  {
    if (analog_status.lo_disrupted)
    {
      if (!analog_status.lo_disrupt_ignored)
      {
        return;
      }
    }
    // TODO Перепроверить, возможно схлопнуть в один колбэк

    Uplink_Packet packet = create_packet(DATA_ADC_ECG, (uint16_t)ECG_BUF_SIZE);

    for (uint16_t i = 0; i < ECG_BUF_SIZE / 2U; i++)
    {
      packet.fields.payload[i * 2U] = (uint8_t)(ecg_buffer[i] & 0xFFU);
      packet.fields.payload[i * 2U + 1U] = (uint8_t)((ecg_buffer[i] >> 8U) & 0xFFU);
    }
    packet.raw[HEADER_SIZE + ECG_BUF_SIZE] = ecg_packet_crc(&packet, (uint16_t)ECG_BUF_SIZE);

    pushPacket(&INT_ADC_Stream, &packet);
  }
}

/** @brief Двойная буферизация сигнала ЭКГ. Срабатывает  при заполнении второй половины буфера*/
void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc)
{
  if ((hadc->Instance == ADC1)) /* Включение ЭКГ гейтится TIM7 в analog_reconcile(), здесь — только фильтр отрыва электродов */
  {
    if (analog_status.lo_disrupted)
    {
      if (!analog_status.lo_disrupt_ignored)
      {
        return;
      }
    }
    Uplink_Packet packet = create_packet(DATA_ADC_ECG, (uint16_t)ECG_BUF_SIZE);

    for (uint16_t i = 0U; i < ECG_BUF_SIZE / 2U; i++)
    {
      packet.fields.payload[i * 2U] = (uint8_t)(ecg_buffer[i + ECG_BUF_SIZE / 2U] & 0xFFU);
      packet.fields.payload[i * 2U + 1U] = (uint8_t)((ecg_buffer[i + ECG_BUF_SIZE / 2U] >> 8U) & 0xFFU);
    }
    packet.raw[HEADER_SIZE + ECG_BUF_SIZE] = ecg_packet_crc(&packet, (uint16_t)ECG_BUF_SIZE);

    pushPacket(&INT_ADC_Stream, &packet);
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
