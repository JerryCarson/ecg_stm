/**
 * @file cmd_handler.h
 * @brief Обработчик команд от ПК
 * @addtogroup COMMAND_HANDLER Обработчик команд от ПК
 * @{
 */

#ifndef CMD_HANDLER_H
#define CMD_HANDLER_H

#include "main.h"

/**
 * @def CMD_TABLE_SIZE
 * @brief Размер таблицы команд (количество поддерживаемых команд).
 */
// #define CMD_TABLE_SIZE 12U

/**
 * @enum CommandID
 * @brief Идентификаторы доступных команд.
 * @note Значения должны совпадать с протоколом обмена с ПК.
 */
typedef enum CommandID
{
    EXT_ADC_RST_CFG,      /**< Перепрошивка внешних ADC */
    STOP_ALL_ANALOG,      /**< Остановка всех ADC и DAC */
    EN_DAC,               /**< Включение DAC (генерация синусоидального сигнала) */
    READ_ALL_CHANNELS,    /**< Чтение данных обоих внешних ADC */
    READ_I_CH_ONLY,       /**< Чтение данных только I внешнего ADC */
    READ_II_CH_ONLY,      /**< Чтение данных только II внешнего ADC */
    READ_ECG_ONLY,        /**< Чтение только сигнала ECG  */
    IGNORE_LO_DISRUPT,    /**< Игнорировать отрыв электродов */
    DISIGNORE_LO_DISRUPT, /**< Не игнорировать отрыв электродов */
    RESET_LATCHES,        /**< Включить DAC и ЭКГ (acq_request = ACQ_MODE_ECG, dac_request = true). ID зафиксирован протоколом */
    TEST_SEND_SPI_DATA,   /**< Тестовая команда для отправки данных по SPI */
    EXT_ADC_TM_REQUEST,   /**< Прочитать регистры обоих внешних ADC. Данные отправляются в @ref adc_telemetry */
    CONFIG_EXT_ADC_I,
    CONFIG_EXT_ADC_II,
    FRAME_RESET,
    TOGGLE_A2,            /**< Переключить управляющий пин A2 (PA2) */
    TOGGLE_A3,            /**< Переключить управляющий пин A3 (PA3) */
    SWITCH_TM_REQUEST,    /**< Запросить телеметрию уровней A2/A3 (пакет DATA_TM_SWITCHES) */
    ERRORS_TM_REQUEST,    /**< Запросить счётчики ошибок прошивки (пакет DATA_TM_ERRORS) */
    SET_ANALOG_STATE,     /**< Задать состояние тракта маской (биты: DAC, ЭКГ, ADC I, ADC II) */
    ANALOG_STATUS_TM_REQUEST /**< Запросить факт состояния тракта (пакет DATA_TM_ANALOG_STATUS) */
} CommandID;

/** @brief Биты маски команды SET_ANALOG_STATE */
#define AQ_DAC  (1U << 0) /**< DAC вкл */
#define AQ_ECG  (1U << 1) /**< ЭКГ вкл */
#define AQ_EXT1 (1U << 2) /**< ADC I вкл */
#define AQ_EXT2 (1U << 3) /**< ADC II вкл */

/**
 * @brief Тип указателя на функцию-обработчик команды.
 * @note Все обработчики должны иметь сигнатуру без параметров.
 */
typedef void (*cmd_handler_t)(void);

/** @brief Структура элемента таблицы команд.*/
typedef struct CommandEntry
{
    uint8_t cmd_id;        /**< Идентификатор команды. Должен быть уникальным в рамках таблицы. */
    cmd_handler_t handler; /**< Указатель на обработчик. Вызывается при совпадении cmd_id. */
} CommandEntry;

/**
 * @brief Чтение регистров внешнего ADC.
 * @attention Функция временно отключает прерывания EXTI4 и EXTI15_10.
 *            Блокирует поток данных до завершения чтения регистров.
 */
void ext_adc_TM_request(void);

/** @brief Запросить остановку всей аналоговой периферии (acq_request = ACQ_MODE_OFF, dac_request = false).
 *  Применяется в analog_reconcile(): START в LOW, ADC_StopStream(), остановка TIM7/TIM6,
 *  сброс очередей пакетов. */
void stop_all(void);

/** @brief Включить DAC и внутренний ADC (ЭКГ). Обработчик команды RESET_LATCHES. */
void enable_dac_and_ecg(void);

/** @brief Сбросить и переконфигурировать внешние ADC */
void EXT_ADC_RST_RECONFIG(void);

/** @brief Запросить включение DAC (dac_request = true; применяется в analog_reconcile) */
void enable_internal_DAC(void);

/** @brief Запросить сбор данных с обоих внешних ADC (acq_request = ACQ_MODE_EXT_BOTH) */
void enable_both_external_ADC(void);

/** @brief Запросить сбор данных с I внешнего ADC (acq_request = ACQ_MODE_EXT_I) */
void enable_external_ADC_I(void);

/** @brief Запросить сбор данных с II внешнего ADC (acq_request = ACQ_MODE_EXT_II) */
void enable_external_ADC_II(void);

/** @brief Запросить сбор данных только с внутреннего ADC (acq_request = ACQ_MODE_ECG) */
void read_ecg_only(void);

/** @brief Игнорировать отрыв электрода (analog_status.lo_disrupt_ignored = true) */
void ignore_LO_disrupt(void);

/** @brief Не игнорировать отрыв электрода (analog_status.lo_disrupt_ignored = false) */
void disignore_LO_disrupt(void);

/** @brief Тест отправки данных по SPI */
void test_send_spi_data(void);

void config_ext_adc_I(void);

void config_ext_adc_II(void);

void ADC_FrameReset_3Wire(void);

/** @brief Переключить состояние управляющего пина A2 (PA2) */
void toggle_a2(void);

/** @brief Переключить состояние управляющего пина A3 (PA3) */
void toggle_a3(void);

/** @brief Отправить на ПК телеметрию с логическими уровнями A2 (PA2) и A3 (PA3) */
void switches_TM_request(void);

/** @brief Отправить на ПК счётчики ошибок прошивки (пакет DATA_TM_ERRORS) */
void errors_TM_request(void);

/** @brief Задать состояние тракта из маски (команда SET_ANALOG_STATE) */
void set_analog_state(uint8_t mask);

/** @brief Отправить на ПК факт состояния тракта (пакет DATA_TM_ANALOG_STATUS) */
void analog_status_TM_request(void);

/** @brief Обработчик команд от ПК. Ищет полученный от ПК id команды и исполняет команду
 * с таким id если он будет найден.
 * @param[in] payload Указатель на буфер с данными от ПК.
 * @param[in] len     Длина буфера (в байтах).
 * @note Неизвестная команда игнорируется без ответа.
 */
void process_command(const uint8_t *payload, uint16_t len);

/** @brief Таблица команд (константная, размещается в Flash). */
extern const CommandEntry cmd_table[];

/** @} */
#endif