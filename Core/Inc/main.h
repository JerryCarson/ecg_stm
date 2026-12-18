/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * @file           : main.h
 * @brief          : Header for main.c file.
 *                   This file contains the common defines of the application.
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

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "stm32g4xx_hal.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "string.h"
#include <stdbool.h>
#include "compiler_defs.h"
    // #include "ring_buffer.h"

/* USER CODE END Includes */

/* Exported types ------------------------------------------------------------*/
/* USER CODE BEGIN ET */

/* USER CODE END ET */

/* Exported constants --------------------------------------------------------*/
/* USER CODE BEGIN EC */

/* USER CODE END EC */

/* Exported macro ------------------------------------------------------------*/
/* USER CODE BEGIN EM */

/* USER CODE END EM */

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */

/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/
#define LO_P_Pin GPIO_PIN_13
#define LO_P_GPIO_Port GPIOC
#define LO_P_EXTI_IRQn EXTI15_10_IRQn
#define LO_M_Pin GPIO_PIN_14
#define LO_M_GPIO_Port GPIOC
#define LO_M_EXTI_IRQn EXTI15_10_IRQn
#define SWITCH_A2_Pin GPIO_PIN_2
#define SWITCH_A2_GPIO_Port GPIOA
#define SWITCH_A3_Pin GPIO_PIN_3
#define SWITCH_A3_GPIO_Port GPIOA
#define CS_1_Pin GPIO_PIN_4
#define CS_1_GPIO_Port GPIOC
#define START_1_Pin GPIO_PIN_0
#define START_1_GPIO_Port GPIOB
#define DRDY_1_Pin GPIO_PIN_1
#define DRDY_1_GPIO_Port GPIOB
#define CS_2_Pin GPIO_PIN_6
#define CS_2_GPIO_Port GPIOC
#define START_2_Pin GPIO_PIN_8
#define START_2_GPIO_Port GPIOA
#define DRDY_2_Pin GPIO_PIN_9
#define DRDY_2_GPIO_Port GPIOA
#define CS_3_Pin GPIO_PIN_6
#define CS_3_GPIO_Port GPIOB

/* USER CODE BEGIN Private defines */

    typedef struct Peripheral_latch_set
    {
        volatile bool INTERNAL_DAC_IsLocked;
        volatile bool INTERNAL_ADC_IsLocked;
        volatile bool EXTERNAL_ADC_I_IsLocked;
        volatile bool EXTERNAL_ADC_II_IsLocked;
        volatile bool LO_DISRUPTED;
        volatile bool LO_SIGLNAL_USAGE_IsLocked;

    } Peripheral_latch_set;

    extern Peripheral_latch_set Latches;

    /**
     * @brief Типы данных, отправляемых на ПК.
     * Тип данных записывается во второй байт пакета,
     * при желании каждому типу данных можно присвоить
     * пользовательское значение.
     * Список можно редактировать.
     * */
    typedef enum StreamDataType
    {
        DATA_NULL,
        DATA_SPI_1,        /**< Данные от первого внешнего ADC */
        DATA_SPI_2,        /**< Данные от второго внешнего ADC */
        DATA_ADC_ECG,      /**< Отсчеты сигнала ЭКГ с внутреннего ADC */
        DATA_PC_CMD,       /**< Команда контроллеру от ПК. Сама команда содержится в сегменте данных в пакете */
        DATA_PACKET_ERROR, /**< Команда от контроллера к ПК, сигнализирующая об ошибке сравнения контрольных сумм (пакет поврежден) */
        DATA_TM_I_ADC,
        DATA_TM_II_ADC,
        DATA_TM_SWITCHES,  /**< Телеметрия: логические уровни переключателей A2 (PA2) и A3 (PA3) */
        DATA_TM_ERRORS     /**< Телеметрия: счётчики ошибок прошивки (очереди USB, DMA, CDC TX) */
    } StreamDataType;

#define ADC_TM_REGS 16U

    typedef struct ADC_Telemetry
    {
        uint8_t adc1_reg_data[ADC_TM_REGS];
        uint8_t adc2_reg_data[ADC_TM_REGS];
    } ADC_Telemetry;

#define SINE_WAVE_SAMPLES 50U
#define DAC_RESOLUTION 4095.0 // 12-bit DAC

#define ECG_BUF_SIZE 128U /** Задает размер DMA буфера для внутреннего АЦП */

#define CMD_HEADER 0xAAU                              /** Заголовочный байт пакетов */
#define HEADER_SIZE 4U                                /**< Размер заголовка пакета: [SYNC][TYPE][LEN_H][LEN_L] [байт]. */
#define CRC_SIZE 1U                                   /**< Размер контрольной суммы CRC-8 [байт]. */
#define MIN_PACKET_SIZE (HEADER_SIZE + CRC_SIZE + 1U) /**< Минимальный валидный размер пакета [байт]. */

#define MAX_USB_PACKET_SIZE (1024U)
/* 338 отсчётов × 3 байта = 1014 Б; полный пакет 1019 Б ≤ 1024 Б.
   Один CDC_Transmit_FS несёт сразу DMA-половину (2 пакета на половину),
   что поднимает потолок USB FS bulk выше 169 kSPS. */
#define USB_CDC_DATA_SIZE (1014U)

_Static_assert((USB_CDC_DATA_SIZE % 3U) == 0U,
               "USB_CDC_DATA_SIZE must be a multiple of 3 (24-bit samples)");

#define MULTIPLIER 2 // Во сколько раз увеличиваем буфер (например, в 4 раза)
#define BUFSIZE ((USB_CDC_DATA_SIZE) * 2 * MULTIPLIER)
#define HALF_BUFSIZE (BUFSIZE / 2)
#define SAMPLES_PER_HALF (BUFSIZE / 2 / 3)

    extern volatile uint8_t __ALIGNED(4) ADC1_rxbuf[BUFSIZE];
    extern volatile uint8_t __ALIGNED(4) ADC1_txbuf[4];
    extern volatile uint8_t __ALIGNED(4) ADC2_rxbuf[BUFSIZE];
    extern volatile uint8_t __ALIGNED(4) ADC2_txbuf[4];

    extern ADC_Telemetry adc_telemetry;

    extern uint16_t sine_wave[SINE_WAVE_SAMPLES];

    extern bool dac_running;
    extern bool adc_running;

    extern volatile bool usb_ready;

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
