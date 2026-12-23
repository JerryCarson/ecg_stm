#!/usr/bin/env python3
"""
Тест полярности входов АЦП (п. 8.6 FRONTEND_DEBUG.md): захват с MUX=00 и MUX=01
в одной сессии с правильным порядком команд.

Почему отдельный скрипт: EXT_ADC_RST_CFG (которую adc_signal_check.py шлёт перед
каждым захватом) пишет в АЦП дефолтную таблицу ADC_setup_regs, включая MUX=0x00,
и затирает любую предварительную запись регистра. Поэтому MUX пишется ПОСЛЕ
RST_CFG, но ДО READ_ALL.

Последовательность: STOP -> RST_CFG -> CONFIG_EXT_ADC_I(MUX=val) -> READ_ALL ->
захват -> STOP -> RST_CFG -> CONFIG_EXT_ADC_I(MUX=00) (восстановление).

Генератор должен быть включён (CW 100 кГц или AM 3 Гц), иначе захват покажет
только сетевую наводку.

Пример:
    py -3.12 tools/adc_mux_test.py --port COM15 --duration 3
"""
import argparse
import os
import sys
import time

import numpy as np
import serial

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import adc_signal_check as asc  # reuse crc8/make_cmd/parse_packets/FFT

STOP_ALL_ANALOG = 1
EXT_ADC_RST_CFG = 0
READ_ALL_CHANNELS = 3
CONFIG_EXT_ADC_I = 12
FIRST_CONF_REG_ADDR = 0x03
CONF_REGS_AMOUNT = 13


def make_payload_cmd(payload: bytes) -> bytes:
    """Downlink-кадр с произвольной полезной нагрузкой: [0xAA][0x04][len][payload][crc8]."""
    body = bytes([0xAA, 0x04, 0, len(payload)]) + payload
    return body + bytes([asc.crc8(body)])


def write_mux(ser, mux: int):
    cfg = [0xFF] * CONF_REGS_AMOUNT
    cfg[0x04 - FIRST_CONF_REG_ADDR] = mux & 0xFF
    ser.write(make_payload_cmd(bytes([CONFIG_EXT_ADC_I]) + bytes(cfg)))
    ser.flush()
    time.sleep(0.2)


def capture(ser, duration: float):
    raw = b""
    t0 = time.time()
    while time.time() - t0 < duration:
        d = ser.read(16384)
        if d:
            raw += d
    dt = time.time() - t0
    pkts = asc.parse_packets(raw)
    types = {}
    for t, _ in pkts:
        types[t] = types.get(t, 0) + 1
    data = b"".join(p for t, p in pkts if t == asc.DATA_SPI_1)
    x = asc.payload_to_samples(data)
    return types, x, dt, len(raw)


def report(label, mux, types, x, dt, nbytes, vref):
    print(f"--- {label} (MUX=0x{mux:02X}) ---")
    print(f"packets: {types}; bytes={nbytes} in {dt:.2f}s")
    if len(x) < 1000:
        print("ERROR: too few samples:", len(x))
        return
    fs = asc.FS_NOMINAL
    xf = x.astype(np.float64)
    mean = xf.mean()
    xd = xf - mean
    vpp = int(x.max() - x.min())
    rms = float(np.sqrt(np.mean(xd ** 2)))
    print(f"samples: {len(x)}; min={int(x.min())} max={int(x.max())} "
          f"mean={mean:.1f} Vpp={vpp} LSB")
    if vref > 0:
        k = vref / float(2 ** 23)
        print(f"mean = {mean*k:.5f} V; Vpp = {vpp*k:.4f} V (VREF={vref} V)")
    n = len(xd)
    nfft = 1 << (n - 1).bit_length()
    w = np.hanning(n)
    X = np.fft.rfft(xd * w, n=nfft)
    mag = np.abs(X) * 2.0 / w.sum()
    freqs = np.fft.rfftfreq(nfft, d=1.0 / fs)
    mag2 = mag.copy()
    mag2[:2] = 0
    peaks = []
    for _ in range(5):
        idx = int(np.argmax(mag2))
        if mag2[idx] <= 0:
            break
        peaks.append((freqs[idx], mag2[idx]))
        lo = max(0, idx - 5)
        hi = min(len(mag2), idx + 6)
        mag2[lo:hi] = 0
    peaks.sort(key=lambda p: -p[1])
    print("TOP spectral peaks (Hz : amplitude LSB peak):")
    for f, a in peaks:
        print(f"  {f:10.2f} Hz : {a:10.1f} LSB")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="COM15")
    ap.add_argument("--duration", type=float, default=3.0)
    ap.add_argument("--vref", type=float, default=2.5)
    ap.add_argument("--skip-mux01", action="store_true",
                    help="только базовый захват MUX=00")
    args = ap.parse_args()

    ser = serial.Serial(args.port, 115200, timeout=0.05)
    ser.reset_input_buffer()
    time.sleep(0.05)
    ser.reset_input_buffer()

    # 1. STOP
    ser.write(asc.make_cmd(STOP_ALL_ANALOG))
    ser.flush()
    time.sleep(0.05)
    # 2. RST_CFG (дефолтная конфигурация, в т.ч. MUX=00)
    ser.write(asc.make_cmd(EXT_ADC_RST_CFG))
    ser.flush()
    time.sleep(0.3)
    asc.drain(ser, 0.2)
    # 3. MUX=00 явно (сброс буфера конфигурации прошивки)
    write_mux(ser, 0x00)
    # 4. READ + захват
    ser.reset_input_buffer()
    ser.write(asc.make_cmd(READ_ALL_CHANNELS))
    ser.flush()
    time.sleep(0.02)
    types0, x0, dt0, nb0 = capture(ser, args.duration)
    ser.write(asc.make_cmd(STOP_ALL_ANALOG))
    ser.flush()
    time.sleep(0.05)

    report("базовый захват", 0x00, types0, x0, dt0, nb0, args.vref)

    if args.skip_mux01:
        ser.close()
        return

    # 5. RST_CFG -> MUX=01 -> READ + захват
    ser.write(asc.make_cmd(EXT_ADC_RST_CFG))
    ser.flush()
    time.sleep(0.3)
    asc.drain(ser, 0.2)
    write_mux(ser, 0x01)
    ser.reset_input_buffer()
    ser.write(asc.make_cmd(READ_ALL_CHANNELS))
    ser.flush()
    time.sleep(0.02)
    types1, x1, dt1, nb1 = capture(ser, args.duration)
    ser.write(asc.make_cmd(STOP_ALL_ANALOG))
    ser.flush()
    time.sleep(0.05)

    # 6. Восстановление: RST_CFG (MUX=00 дефолт) + явный MUX=00 в буфер прошивки
    ser.write(asc.make_cmd(EXT_ADC_RST_CFG))
    ser.flush()
    time.sleep(0.3)
    write_mux(ser, 0x00)
    ser.close()

    report("захват с инверсией", 0x01, types1, x1, dt1, nb1, args.vref)

    if len(x0) >= 1000 and len(x1) >= 1000:
        m0, m1 = float(x0.mean()), float(x1.mean())
        print("--- ИНТЕРПРЕТАЦИЯ ---")
        if m1 > 0 and m0 < 0:
            print("Коды зеркально сменили знак -> инверсия в аналоговом тракте "
                  "(THS4551 / подключение дифф. выходов, п. 8.3)")
        elif m1 < 0 and m0 < 0:
            print("Коды остались отрицательными -> сигнал действительно "
                  "отрицателен на входе АЦП -> смотреть OPA387 (п. 8.1)")
        else:
            print(f"Неоднозначно: mean MUX=00: {m0:.1f}, MUX=01: {m1:.1f} — "
                  f"сравнить вручную")
        print(f"mean(MUX=00)={m0:.1f} LSB, mean(MUX=01)={m1:.1f} LSB, "
              f"sum={m0 + m1:.1f} (ожидание при идеальной инверсии: 0)")


if __name__ == "__main__":
    main()
