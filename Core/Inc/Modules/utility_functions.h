#ifndef UTILITY_FUNCTIONS_H
#define UTILITY_FUNCTIONS_H

#include "main.h"
#include "adc_handler.h"
#include "uplink_buffer.h"
#include "tim.h"
#include "dac.h"
#include <math.h>

/**
 * @brief Согласователь аналогового тракта: приводит железо к запрошенному состоянию.
 * @details Единственная точка применения acq_request/dac_request, записанных
 *          обработчиками команд. Вызывается в главном цикле; тяжёлые операции
 *          (SPI-сессия ADC_StopStream, старт/стоп TIM/DAC) выполняются только
 *          при смене состояния.
 */
void analog_reconcile(void);
Uplink_Packet create_packet(StreamDataType t, uint16_t len);
RAMFUNC void processAdcBatches1(adc_context *ctx);
void ADS127L11_HardwareSync_Init(adc_context *ctx);

/** @brief Функция для генерации значений синусоидального сигнала перед стартом основного цикла программы */
void GenerateSineWave(uint16_t *array);

#endif