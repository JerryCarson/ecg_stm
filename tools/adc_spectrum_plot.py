#!/usr/bin/env python3
"""
Захват потока с внешнего ADC1 (ADS127L11) и построение спектра сигнала.

Последовательность: STOP_ALL_ANALOG -> EXT_ADC_RST_CFG -> READ_I_CH_ONLY ->
непрерывный приём потока (тип 1) -> разбор пакетов -> FFT (Hann) -> PNG.

Пример:
    py -3.12 tools/adc_spectrum_plot.py --port COM15 --duration 4 --png tools/adc_spectrum.png
"""
import argparse
import time

import numpy as np
import serial

FS_NOMINAL = 400000.0 / 3.0  # 133.333 kSPS: low-speed, sinc4 OSR=12
CMD_HEADER = 0xAA
DATA_PC_CMD = 0x04
DATA_SPI_1 = 0x01
VREF = 2.5
LSB_V = VREF / float(2 ** 23)


def crc8(data: bytes) -> int:
    crc = 0
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = ((crc << 1) ^ 0x07) & 0xFF if (crc & 0x80) else (crc << 1) & 0xFF
    return crc


def make_cmd(cid: int) -> bytes:
    payload = bytes([cid])
    body = bytes([CMD_HEADER, DATA_PC_CMD, 0, len(payload)]) + payload
    return body + bytes([crc8(body)])


def parse_packets(raw: bytes):
    pkts = []
    i = 0
    while i + 5 <= len(raw):
        if raw[i] != CMD_HEADER:
            i += 1
            continue
        t = raw[i + 1]
        ln = (raw[i + 2] << 8) | raw[i + 3]
        if t not in (1, 2, 3, 6, 7) or ln > 1014:
            i += 1
            continue
        if i + 5 + ln > len(raw):
            break
        if crc8(raw[i:i + 5 + ln - 1]) == raw[i + 5 + ln - 1]:
            pkts.append((t, raw[i + 4:i + 4 + ln]))
            i += 5 + ln
        else:
            i += 1
    return pkts


def payload_to_samples(data: bytes) -> np.ndarray:
    n = len(data) // 3
    b = np.frombuffer(data[:n * 3], dtype=np.uint8).reshape(n, 3).astype(np.int32)
    v = (b[:, 0] << 16) | (b[:, 1] << 8) | b[:, 2]
    v = np.where(v >= 0x800000, v - 0x1000000, v)
    return v.astype(np.int32)


def capture(ser, duration: float):
    raw = b""
    t0 = time.monotonic()
    first = None
    last = None
    while True:
        now = time.monotonic()
        if now - t0 >= duration:
            break
        d = ser.read(65536)
        if d:
            if first is None:
                first = now
            last = now
            raw += d
    dt = (last - first) if (first and last) else (time.monotonic() - t0)
    return raw, dt


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="COM15")
    ap.add_argument("--duration", type=float, default=4.0)
    ap.add_argument("--png", default="tools/adc_spectrum.png")
    ap.add_argument("--fs", type=float, default=FS_NOMINAL)
    args = ap.parse_args()

    ser = serial.Serial(args.port, 115200, timeout=0.01)
    time.sleep(0.1)
    ser.reset_input_buffer()

    ser.write(make_cmd(1)); ser.flush()   # STOP_ALL_ANALOG
    time.sleep(0.05)
    ser.write(make_cmd(0)); ser.flush()   # EXT_ADC_RST_CFG (3-wire reset + config, 133.33 kSPS)
    time.sleep(0.3)
    # слить накопившееся за фиксированное время (поток после RST_CFG идёт непрерывно)
    t = time.monotonic()
    while time.monotonic() - t < 0.3:
        ser.read(65536)
    ser.write(make_cmd(4)); ser.flush()   # READ_I_CH_ONLY
    time.sleep(0.02)

    raw, dt = capture(ser, args.duration)
    ser.flush()
    ser.close()

    pkts = parse_packets(raw)
    types = {}
    for tp, _ in pkts:
        types[tp] = types.get(tp, 0) + 1
    data = b"".join(p for tp, p in pkts if tp == DATA_SPI_1)
    x = payload_to_samples(data)
    n = len(x)
    if n < 1000:
        raise SystemExit(f"ERROR: too few samples: {n}, types={types}")

    fs = args.fs
    xf = x.astype(np.float64)
    mean = float(xf.mean())
    xd = xf - mean
    vpp = int(x.max() - x.min())
    rms_ac = float(np.sqrt(np.mean(xd ** 2)))

    print(f"packets: {types}; bytes={len(raw)} in {dt:.2f}s ({len(raw) / dt / 1024:.1f} kB/s)")
    print(f"samples: {n}; measured rate ~{n / dt:.0f} SPS (nominal {fs:.1f} SPS)")
    print(f"min={int(x.min())} max={int(x.max())} mean={mean:.1f} LSB "
          f"({mean * LSB_V * 1000:.2f} mV) Vpp={vpp} LSB ({vpp * LSB_V * 1000:.2f} mV), "
          f"AC RMS={rms_ac:.1f} LSB ({rms_ac * LSB_V * 1000:.2f} mV)")
    print(f"1 LSB = {LSB_V * 1e6:.4f} uV (VREF={VREF} V, diff, gain 1x)")

    # Hann-windowed FFT
    w = np.hanning(n)
    X = np.fft.rfft(xd * w)
    amp = 2.0 * np.abs(X) / w.sum()           # peak amplitude, LSB
    amp_mv = amp * LSB_V * 1000.0             # mV
    freqs = np.fft.rfftfreq(n, d=1.0 / fs)
    df = fs / n

    mag2 = amp.copy()
    mag2[: max(2, int(0.5 / df))] = 0.0       # ignore DC and < 0.5 Hz
    peaks = []
    excl = max(3, int(2.0 / df))
    for _ in range(12):
        idx = int(np.argmax(mag2))
        if mag2[idx] <= 0:
            break
        peaks.append((float(freqs[idx]), float(amp[idx]), float(amp_mv[idx])))
        mag2[max(0, idx - excl):min(len(mag2), idx + excl + 1)] = 0.0
    peaks.sort(key=lambda p: -p[1])
    print(f"FFT: N={n}, df={df:.4f} Hz, Hann window, AC-coupled (mean removed)")
    print("TOP spectral peaks (excluding DC):")
    print(f"  {'freq, Hz':>12} {'amp, LSB':>14} {'amp, mV':>12}")
    for f, a, amv in peaks:
        print(f"  {f:12.3f} {a:14.1f} {amv:12.4f}")

    # low-frequency band harmonics check
    print("\nAmplitude around 3 Hz multiples (bin nearest):")
    for k in range(1, 11):
        f0 = 3.0 * k
        idx = int(round(f0 / df))
        lo, hi = max(1, idx - 2), min(len(amp), idx + 3)
        j = lo + int(np.argmax(amp[lo:hi]))
        print(f"  {k * 3:3d} Hz: peak at {freqs[j]:7.3f} Hz -> {amp[j]:10.1f} LSB ({amp[j] * LSB_V * 1000:8.4f} mV)")

    # Plot
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    t_s = np.arange(n) / fs
    fig, axs = plt.subplots(4, 1, figsize=(12, 14))

    # 1) envelope/waveform first 1 s in mV
    m = min(n, int(fs * 1.0))
    axs[0].plot(t_s[:m], xf[:m] * LSB_V * 1000.0, lw=0.4)
    axs[0].set_title("ADC1 waveform, first 1 s (100 kHz AM 3 Hz input, 133.33 kSPS)")
    axs[0].set_xlabel("time, s")
    axs[0].set_ylabel("code, mV")
    axs[0].grid(True, alpha=0.3)

    # 2) low-frequency spectrum 0..30 Hz linear, mV
    lim_low = int(30.0 / df) + 1
    axs[1].plot(freqs[:lim_low], amp_mv[:lim_low], lw=1.0)
    axs[1].set_title("Spectrum 0..30 Hz (Hann, mean removed)")
    axs[1].set_xlabel("frequency, Hz")
    axs[1].set_ylabel("amplitude, mV peak")
    axs[1].grid(True, alpha=0.3)
    for f, a, amv in peaks[:5]:
        if f <= 30.0:
            axs[1].annotate(f"{f:.2f} Hz\n{amv:.3f} mV", (f, a * LSB_V * 1000.0),
                            textcoords="offset points", xytext=(0, 6), ha="center", fontsize=8)

    # 3) spectrum 0..120 Hz linear, mV
    lim_mid = int(120.0 / df) + 1
    axs[2].plot(freqs[:lim_mid], amp_mv[:lim_mid], lw=0.8)
    axs[2].set_title("Spectrum 0..120 Hz (Hann, mean removed)")
    axs[2].set_xlabel("frequency, Hz")
    axs[2].set_ylabel("amplitude, mV peak")
    axs[2].grid(True, alpha=0.3)

    # 4) full band 0..fs/2 log amplitude in LSB
    axs[3].semilogy(freqs[1:], amp[1:], lw=0.5)
    axs[3].set_title("Full spectrum 0..fs/2 (log scale, LSB peak)")
    axs[3].set_xlabel("frequency, Hz")
    axs[3].set_ylabel("amplitude, LSB peak")
    axs[3].grid(True, which="both", alpha=0.3)

    fig.tight_layout()
    fig.savefig(args.png, dpi=130)
    print("saved PNG:", args.png)


if __name__ == "__main__":
    main()
