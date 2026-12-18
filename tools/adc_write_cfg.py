#!/usr/bin/env python3
"""
Запись конфигурационных регистров внешнего ADC1 (ADS127L11) по USB CDC.

Протокол downlink: [0xAA][DATA_PC_CMD=0x04][len_hi][len_lo][payload][crc8].
Полезная нагрузка для CONFIG_EXT_ADC_I (cid=12): [12] + 13 байт для регистров
0x03..0x0F (байт i <-> регистр 0x03+i). Значение 0xFF = регистр пропустить
(прошивка пишет только регистры != 0xFF).

Примеры:
    # Быстрый тест полярности (п. 8.6 FRONTEND_DEBUG.md): инвертировать входы
    py -3.12 tools/adc_write_cfg.py --port COM15 --set 04:01
    # Вернуть полярность обратно (обязательно после теста!)
    py -3.12 tools/adc_write_cfg.py --port COM15 --set 04:00
    # Несколько регистров сразу
    py -3.12 tools/adc_write_cfg.py --port COM15 --set 04:00 06:00 0B:00

Перед записью скрипт отправляет STOP_ALL_ANALOG, чтобы не мешать потоку.
"""
import argparse
import time

import serial

CMD_HEADER = 0xAA
DATA_PC_CMD = 0x04
STOP_ALL_ANALOG = 1
CONFIG_EXT_ADC_I = 12
FIRST_CONF_REG_ADDR = 0x03
CONF_REGS_AMOUNT = 13


def crc8(data: bytes) -> int:
    crc = 0
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = ((crc << 1) ^ 0x07) & 0xFF if (crc & 0x80) else (crc << 1) & 0xFF
    return crc


def make_cmd(payload: bytes) -> bytes:
    body = bytes([CMD_HEADER, DATA_PC_CMD, 0, len(payload)]) + payload
    return body + bytes([crc8(body)])


def parse_set(spec):
    """'04:01' -> (reg, value) с проверкой диапазонов."""
    reg_s, val_s = spec.split(":")
    reg = int(reg_s, 16)
    val = int(val_s, 16)
    if not (FIRST_CONF_REG_ADDR <= reg < FIRST_CONF_REG_ADDR + CONF_REGS_AMOUNT):
        raise SystemExit(f"регистр 0x{reg:02X} вне диапазона "
                         f"0x{FIRST_CONF_REG_ADDR:02X}..0x{FIRST_CONF_REG_ADDR + CONF_REGS_AMOUNT - 1:02X}")
    if not (0 <= val <= 0xFF):
        raise SystemExit(f"значение 0x{val:02X} не байт")
    return reg, val


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="COM15")
    ap.add_argument("--set", nargs="+", required=True,
                    help="список REG:VAL в hex, напр. 04:01")
    args = ap.parse_args()

    cfg = [0xFF] * CONF_REGS_AMOUNT
    for spec in args.set:
        reg, val = parse_set(spec)
        cfg[reg - FIRST_CONF_REG_ADDR] = val

    ser = serial.Serial(args.port, 115200, timeout=0.2)
    ser.reset_input_buffer()
    ser.write(make_cmd(bytes([STOP_ALL_ANALOG])))
    ser.flush()
    time.sleep(0.05)
    ser.write(make_cmd(bytes([CONFIG_EXT_ADC_I]) + bytes(cfg)))
    ser.flush()
    time.sleep(0.1)
    ser.close()

    written = ", ".join(f"0x{r:02X}=0x{v:02X}" for r, v in
                        [(FIRST_CONF_REG_ADDR + i, cfg[i]) for i in range(CONF_REGS_AMOUNT) if cfg[i] != 0xFF])
    print(f"sent CONFIG_EXT_ADC_I to {args.port}: {written}")


if __name__ == "__main__":
    main()
