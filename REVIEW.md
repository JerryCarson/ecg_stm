# Ревью: версия без CS на hardware events (GPIO → DMAMUX)

Дата: 2026-12-10. Код не изменялся — только чтение, статический анализ, сборка и сверка с даташитом
ADS127L11 (SBAS946C), RM0440 и AN5224.

Парная версия (SPI с CS + прерывание по DRDY) лежит в `../ecg_stm_CS_MODE`.

## 1. Идентификация

Это действительно версия на hardware events, без CS:

| Признак | Где |
|---|---|
| CS-пинов для внешних АЦП нет вообще (в `main.h` только `CS_3` от SPI3 — не используется) | [Core/Inc/main.h:76](Core/Inc/main.h#L76) |
| DRDY_1 = PA2 (EXTI2), DRDY_2 = PA3 (EXTI3), только падающий фронт | [Core/Inc/main.h:70-73](Core/Inc/main.h#L70-L73), [Core/Src/gpio.c:66](Core/Src/gpio.c#L66) |
| NVIC для EXTI2/EXTI3 **не** разрешён — прерываний по DRDY нет | [Core/Src/gpio.c:93-97](Core/Src/gpio.c#L93-L97) |
| DMAMUX синхронизирует TX-запросы SPI по EXTI2/EXTI3 | [Core/Src/Modules/utility_functions.c:84](Core/Src/Modules/utility_functions.c#L84) |
| Прерывания только по заполнению половины/полного кольцевого RX-буфера | [Core/Src/stm32g4xx_it.c:274](Core/Src/stm32g4xx_it.c#L274), [:356](Core/Src/stm32g4xx_it.c#L356) |
| 3-wire режим: кадры фиксированной длины 24 бита + frame reset 63×1 + 0 | [Core/Src/Modules/cmd_handler.c:38](Core/Src/Modules/cmd_handler.c#L38) |

Как работает захват (проверено по RM0440 §13.4.4 и Table 95):

- `DMAMUX_CxCR` (для TX-каналов: DMAMUX1_Ch2 = DMA1_Ch3 = SPI1_TX и DMAMUX1_Ch7 = DMA2_Ch2 = SPI2_TX;
  соответствие каналов проверено по CMSIS и `HAL_DMA_Init`) настраивается как
  `DMAREQ_ID = SPI_TX`, `SYNC_ID = EXTI2/EXTI3`, `SPOL = 10b` (спад), `NBREQ = 2` (3 запроса), `SE = 1`.
- Спад DRDY → синхрособытие → DMAMUX пропускает ровно 3 запроса SPI_TX → 3 байта в TX FIFO дают 24
  такта SCLK → 3 принятых байта уходят в кольцевой RX-DMA (`BUFSIZE`, circular).
- Ядро не участвует в сборе: только HT/TC прерывания кольцевого DMA ставят флаги `ht_ready`/`tc_ready`,
  главный цикл режет половину буфера на пакеты по 507 Б и отправляет их по USB.

## 2. Тракт данных

1. `main()`: `stop_all()` (START в ноль) → `ADS127L11_HardwareSync_Init(&adc1_ctx)`, то же для adc2
   ([main.c:157-158](Core/Src/main.c#L157-L158)).
2. `ADS127L11_HardwareSync_Init` ([utility_functions.c:84](Core/Src/Modules/utility_functions.c#L84)):
   SPI в master, mode 1, `DS=7`, `FRXTH`, `TXDMAEN|RXDMAEN`, BR=/16; TX-DMA circular `CNDTR=3`,
   RX-DMA circular `CNDTR=BUFSIZE` с `TCIE|HTIE`; DMAMUX с синхронизацией по EXTI.
3. Поток начинается по команде ПК `READ_ALL_CHANNELS` / `READ_I_CH_ONLY` / `READ_II_CH_ONLY` —
   поднимается START ([cmd_handler.c:359-379](Core/Src/Modules/cmd_handler.c#L359-L379)).
4. Каждый спад DRDY порождает ровно один 24-битный кадр; весь побайтовый приём делает DMA.
5. Главный цикл: `process_dma_chunk()` ([adc_handler.h:118](Core/Inc/Modules/adc_handler.h#L118))
   режет половину буфера (1014 Б = 2 пакета по 507 Б) и сразу считает CRC-8 аппаратным блоком;
   `stream_data_uplink()` ([uplink_buffer.c:84](Core/Src/Modules/uplink_buffer.c#L84)) отдаёт
   `pkt->raw` (512 Б) в `CDC_Transmit_FS`, `usb_ready` снимается/возвращается по `DataIn`.
6. Команды ПК: реконфигурация регистров, frame reset, телеметрия (`ADC_ReadRegisterBlocking`),
   остановка/старт через START, защёлки.

## 3. Что реализовано

- [x] Полностью аппаратный захват: сэмпл не касается ядра, ISR только по HT/TC.
- [x] Кольцевой RX-DMA на 2028 Б (676 сэмплов, две половины по 338).
- [x] Упаковка в пакет 512 Б (507 payload + заголовок + CRC) — одна передача на пакет,
      без промежуточной копии (`pkt->raw`).
- [x] Аппаратный CRC-8 по header+type+len+payload.
- [x] Новый union-буфер пакетов (`Uplink_Packet`) и очередь на 16 пакетов на каждый внешний АЦП.
- [x] Запись регистров АЦП через подкачанный ведущим 0x00 кадр (документированный приём для 3-wire).
- [x] Frame reset 3-wire (63 единицы + 0 на 64-м SCLK) — команда `FRAME_RESET`.
- [x] Даунлинк-парсер, таблица команд, ЭКГ-тракт, DAC-синус, детект отрыва электродов.

## 4. Проблемы (по убыванию важности)

### 4.1. DRDY настроен как прерывание, а не как событие — синхрособытий может не быть вовсе

- `GPIO_MODE_IT_FALLING` в [gpio.c:67](Core/Src/gpio.c#L67) ставит только `EXTI_IMR1`, при этом
  `EXTI_EMR1 = 0` (см. `HAL_GPIO_Init`: для `EXTI_IT` пишется IMR, для `EXTI_EVT` — EMR).
- DMAMUX в качестве sync-входа использует сигнал EXTI-линии (RM0440 Table 95: SYNC_ID 2/3 = EXTI LINE2/3).
  В RM0440 не сказано явно, какая ветка EXTI идёт к периферии (IMR-уровень или EMR-импульс), но по
  Figure 35 к периферии идёт событийная ветка, и для аналогичных схем (SPI DMA по GPIO-фронту)
  на форуме ST рекомендуют event-режим. Если так — синхрособытий не будет вообще, SPI не начнёт
  тактироваться и данных не будет совсем.
- Если же используется IMR-уровень, то после первого фронта `EXTI_PR1` никто не чистит (NVIC для
  EXTI2/3 выключен) — уровень останется высоким, и по спаду будет детектирован ровно один фронт.
  Итог тот же: поток не пойдёт.

Проверка: осциллограф на SCLK после `READ_ALL_CHANNELS`. Лечение — одна из правок:
- `GPIO_MODE_EVT_FALLING` вместо `GPIO_MODE_IT_FALLING`;
- либо `EXTI->EMR1 |= DRDY_x_Pin` в `ADS127L11_HardwareSync_Init`;
- либо (диагностически) разрешить NVIC EXTI2/3 и чистить `EXTI->PR1` в обработчике.

### 4.2. АЦП не конфигурируется при старте

`ADC_setup(&adc1_ctx); ADC_setup(&adc2_ctx);` закомментированы в [main.c:161-162](Core/Src/main.c#L161-L162).
До прихода команды `EXT_ADC_RST_CFG` АЦП работает на значениях после сброса: `SPEED_MODE=0`
(high-speed, fCLK 25.6 МГц) и `FILTER=00000b` (wideband, OSR=32) → **400 kSPS** на каждый АЦП.
Это 1.2 МБ/с на канал, чего не выдержат ни SPI (10.6 МГц ≈ 442 kSPS предельно), ни USB FS, ни
кольцевой DMA (переполнение молчаливое). Обязательный порядок: сначала `EXT_ADC_RST_CFG`, затем
`READ_*`.

### 4.3. `ADC_setup` не останавливает синхронизацию

`config_ext_adc_I/II` ([cmd_handler.c:194](Core/Src/Modules/cmd_handler.c#L194),
[:218](Core/Src/Modules/cmd_handler.c#L218)) корректно гасят `SE`, SPI-DMA и `RXDMAEN`, а `ADC_setup`
([adc_handler.c:100](Core/Src/Modules/adc_handler.c#L100)) вызывает `ADC_SendCommand` без этого.
Во время записи регистров возможен спад DRDY → DMAMUX вклинит 3 байта внутрь командного кадра.
Плюс по даташиту запись регистров 4h…Eh вызывает «conversion restart and loss of synchronization» —
после неё нужен frame reset, а команда `FRAME_RESET` умеет только ADC1.

### 4.4. Канал ЭКГ на ПК не уходит

`stream_data_uplink(&INT_ADC_Stream)` закомментирован в [main.c:229](Core/Src/main.c#L229).
`HAL_ADC_Conv*CpltCallback` продолжает складывать пакеты в очередь INT (2 слота), они переполняются
и выбрасываются — на ПК сигнал ЭКГ не приходит.

### 4.5. Потеря данных не детектируется

`flags.ht_ready` / `flags.tc_ready` — булевы ([main.c:203](Core/Src/main.c#L203), [:215](Core/Src/main.c#L215),
TODO в коде). Половина буфера заполняется за 2.54 мс; если главный цикл опоздал — второй HT не отличим
от первого, данные теряются без счёта. Счётчика переполнения кольцевого DMA и контроля sync overrun
(`SOFx` в `DMAMUX_CSR`) тоже нет.

### 4.6. `pushPacket` копирует на байт больше

`memcpy(qPacket->fields.payload, packet->fields.payload, len+1)`
([uplink_buffer.c:79](Core/Src/Modules/uplink_buffer.c#L79)). При `len = 507` (ровно размер payload)
это попадает в поле `crc` — и работает «по случайности», потому что байт после payload у источника —
это тот же crc, который уже скопирован выше. При любом другом `len` копируется лишний байт.

### 4.7. Защёлки внешних АЦП не работают

`Latches.EXTERNAL_ADC_I_IsLocked` / `II` пишутся командами, но **нигде не читаются** (в CS-версии они
проверялись в ISR). Управление идёт только уровнем START-пина; `stop_all()` не трогает DMA/DMAMUX и
это здесь допустимо, но сама защёлка — мёртвая.

> Обновление (ветка `latches-refactor`): защёлки заменены на модель «запрос → факт» —
> `AcqMode` (`acq_request` / `acq_active`) и `dac_request`, согласователь `analog_reconcile()`
> в главном цикле; `EXTERNAL_ADC_*_IsLocked` удалены, `LO_*` вынесены в `AnalogStatus`
> (статус отдельно от команд). `READ_I_CH_ONLY` / `READ_II_CH_ONLY` / `READ_ECG_ONLY`
> теперь действительно останавливают остальные каналы.

### 4.8. Заглушки и недописанное

- `test_send_spi_data()` пустая — [cmd_handler.c:398](Core/Src/Modules/cmd_handler.c#L398).
- `config_ext_adc_II` — копия I с пометкой TODO.
- `process_command` для `CONFIG_EXT_ADC_II` — TODO; оба ID пишут в общий `ext_adc_configs`, развести
  конфиги двух АЦП нельзя.
- Телеметрия ADC2 не читается (закомментировано «TODO вернуть»).
- `ADC_ReadRegisterBlocking` ([cmd_handler.c:80](Core/Src/Modules/cmd_handler.c#L80)) — набор
  последовательных записей в DR с ручными флашами; читает регистр из следующего (ответного) кадра.
  Работает хрупко, требует проверки на железе.
- `ADC_FrameReset_3Wire` — только ADC1, без сброса RX-FIFO.

### 4.9. Память и USB

- RAM **96.75 %** (31 704 из 32 768 Б): очереди 16 × 512 Б на каждый АЦП + кольцевые буферы
  2 × 2028 Б. На стек остаётся ~1 КБ — риск при росте глубины вызовов.
- `usb_ready` один на оба потока; `ext_adc_TM_request` в конце принудительно ставит его в `true` —
  гонка с реальным `DataIn`.
- Слот пакета освобождается (`consumePacket`) сразу после `USBD_OK`, хотя USB ещё читает буфер;
  при глубине 16 это безопасно на практике, но архитектурно «висит».

### 4.10. Природа метода (не баг, но надо знать)

- Любой лишний/пропущенный байт в RX-DMA навсегда сдвигает нарезку на сэмплы; смещение кратно 3
  сохраняет границу сэмпла, но данные перепутываются. Лечится только frame reset / рестарт.
- Если кадр не прочитан вовремя, по даташиту DRDY «пульсирует» перед следующим спадом — возможен
  повторный вычет того же отсчёта.
- Внутренний генератор (`CLK_SEL=0`) → ADC1 и ADC2 не синхронны по выборкам.

## 5. Соответствие даташиту ADS127L11

| Узел | Проверка |
|---|---|
| Регистры 0x03…0x08 | CONTROL=0x58 (reset), MUX=0, CONFIG1=0, CONFIG2=0x14 (`SDO_MODE=0`, `START_MODE=10b` synchronized, `SPEED_MODE=1` low-speed), CONFIG3=0x08 (sinc4, OSR=12 → 133.333 kSPS), CONFIG4=0 (24 бита, без CRC/STATUS) — всё верно |
| Размер кадра | 24 бита = 3 байта → `NBREQ=2` (3 запроса) и `ADC_BYTES_PER_SAMPLE=3` согласованы с CONFIG4 |
| 3-wire | CS на земле, кадры по счёту SCLK, паддинг команды ведущим 0x00 — документированные приёмы (8.5.6, 8.5.9) |
| Frame reset | 7×0xFF + 0xFE = 63 единицы и 0 на 64-м SCLK — ровно как в 8.5.9.1 |
| DRDY | В synchronized/start-stop режимах DRDY уходит вверх на 8-м SCLK кадра, т.е. один спад = один кадр — соответствует схеме «одно синхрособытие на конверсию» |
| SPI mode | mode 1 (`CPOL=0`, `CPHA=1`) — SDI защёлкивается по спаду SCLK, верно |

## 6. Производительность и ресурсы

- SPI1/SPI2: BR=/16 от 170 МГц → 10.6 МГц; кадр 2.26 мкс при периоде 7.5 мкс — запас больше, чем
  у CS-версии, и без ISR на сэмпл.
- Поток: 2 × 133.3 kSPS × 3 Б ≈ 800 кБ/с + 1 % overhead. Для USB FS (реально ~1.0–1.2 МБ/с) —
  около 70 % канала; при 512-байтных пакетах это 8 транзакций по 64 Б на пакет.
- Сборка: FLASH 59 240 Б / 128 КБ (45 %), RAM 31 704 Б / 32 КБ (**96.75 %**).
- README в этой папке описывает CS/DRDY-вариант (и цифры с имитатора АЦП); про DMAMUX-режим там
  ничего нет. `mems.md` — черновик проектирования новой union-логики, которая как раз здесь и
  реализована.

## 7. Рекомендации по приоритету

1. Проверить EXTI event/interrupt (п. 4.1) и, если нужно, переключить на event-режим — без этого
   потока может не быть вообще.
2. Вызвать `ADC_setup` при старте либо жёстко требовать `EXT_ADC_RST_CFG` первой командой; сделать
   `ADC_setup` безопасным относительно синхронизации (как `config_ext_adc_I`) и добавить frame reset
   для ADC2.
3. Вернуть `stream_data_uplink(&INT_ADC_Stream)`.
4. Заменить булевы HT/TC на счётчики, добавить счётчик переполнения кольцевого DMA и sync overrun.
5. Поправить `len+1` в `pushPacket`; сделать `usb_ready` per-stream; убрать принудительный
   `usb_ready = true` из `ext_adc_TM_request`.
6. Сократить очереди (16 × 512 Б) или вынести их в общий пул — RAM на пределе.
7. Дописать `test_send_spi_data`, `config_ext_adc_II`, телеметрию ADC2, развести конфиги ADC1/ADC2.

## 8. Сборка

```
cmake --preset Debug && cmake --build --preset Debug
```

Проект собирается без ошибок (`arm-none-eabi-gcc 12.3.1` из STM32CubeCLT 1.16.0), линковка выдаёт
только предупреждение `LOAD segment with RWX permissions`.
