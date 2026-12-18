#!/usr/bin/env python3
"""
Захват потока с внешнего ADC1 (ADS127L11) по USB CDC и анализ сигнала.

Использование:
    python adc_signal_check.py [--port COM15] [--duration 1.0] [--vref 2.5]
                               [--png tools/adc_capture.png] [--csv tools/adc_capture.csv]

Требует pyserial, numpy, matplotlib.
Перед запуском: плата подключена, COM-порт CDC свободен.
Скрипт сам отправляет STOP_ALL_ANALOG -> EXT_ADC_RST_CFG -> READ_ALL_CHANNELS,
снимает поток и считает амплитуду/частоту/спектр.
"""
import argparse, time, sys
import serial
import numpy as np

FS_NOMINAL = 400000.0 / 3.0  # 133.333 kSPS: fCLK=3.2MHz, fMOD=1.6MHz, sinc4 OSR=12
CMD_HEADER = 0xAA
DATA_PC_CMD = 0x04
DATA_SPI_1 = 0x01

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
        if t not in (DATA_SPI_1, DATA_SPI_1 + 1) or ln > 1014:
            i += 1
            continue
        if i + 5 + ln > len(raw):
            break
        ok = crc8(raw[i:i + 4 + ln]) == raw[i + 4 + ln]
        if ok:
            pkts.append((t, raw[i + 4:i + 4 + ln]))
        i += 5 + ln
    return pkts

def payload_to_samples(data: bytes) -> np.ndarray:
    n = len(data) // 3
    b = np.frombuffer(data[:n * 3], dtype=np.uint8).reshape(n, 3).astype(np.int32)
    v = (b[:, 0] << 16) | (b[:, 1] << 8) | b[:, 2]
    v = np.where(v >= 0x800000, v - 0x1000000, v)
    return v.astype(np.int32)

def drain(ser, dur):
    raw = b""
    t0 = time.time()
    while time.time() - t0 < dur:
        d = ser.read(16384)
        if d:
            raw += d
    return raw

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="COM15")
    ap.add_argument("--duration", type=float, default=1.0)
    ap.add_argument("--vref", type=float, default=2.5, help="VREF in volts (for scaling; 0 to disable)")
    ap.add_argument("--png", default="tools/adc_capture.png")
    ap.add_argument("--csv", default="tools/adc_capture.csv")
    args = ap.parse_args()

    ser = serial.Serial(args.port, 115200, timeout=0.05)
    ser.reset_input_buffer()
    time.sleep(0.05)
    ser.reset_input_buffer()

    ser.write(make_cmd(1)); ser.flush()          # STOP_ALL_ANALOG (START low)
    time.sleep(0.05)
    ser.write(make_cmd(0)); ser.flush()          # EXT_ADC_RST_CFG
    time.sleep(0.3)
    drain(ser, 0.2)                              # drop backlog
    ser.reset_input_buffer()
    ser.write(make_cmd(3)); ser.flush()          # READ_ALL_CHANNELS
    time.sleep(0.02)

    raw = b""
    t0 = time.time()
    while time.time() - t0 < args.duration:
        d = ser.read(16384)
        if d:
            raw += d
    dt = time.time() - t0
    ser.write(make_cmd(1)); ser.flush()
    time.sleep(0.05)
    ser.close()

    pkts = parse_packets(raw)
    types = {}
    for t, _ in pkts:
        types[t] = types.get(t, 0) + 1
    data = b"".join(p for t, p in pkts if t == DATA_SPI_1)
    x = payload_to_samples(data)
    if len(x) < 1000:
        print("ERROR: too few samples:", len(x), "types:", types)
        sys.exit(1)

    fs = FS_NOMINAL
    xf = x.astype(np.float64)
    mean = xf.mean()
    xd = xf - mean
    vpp = int(x.max() - x.min())
    rms = float(np.sqrt(np.mean(xd ** 2)))
    print(f"packets: {types}; bytes={len(raw)} in {dt:.2f}s ({len(raw)/dt/1024:.1f} kB/s)")
    print(f"samples: {len(x)} (~{len(x)/dt:.0f} SPS measured, nominal {fs:.1f} SPS)")
    print(f"min={int(x.min())} max={int(x.max())} mean={mean:.1f} std={xd.std():.1f} rms_ac={rms:.1f} Vpp={vpp} LSB")
    if args.vref > 0:
        k = args.vref / float(2 ** 23)
        print(f"scale (VREF={args.vref} V, diff, 1x): 1 LSB = {k*1e6:.4f} uV; "
              f"Vpp = {vpp*k:.4f} V; mean = {mean*k:.5f} V; AC RMS = {rms*k:.5f} V")

    # FFT with Hann window
    n = len(xd)
    nfft = 1 << (n - 1).bit_length()
    w = np.hanning(n)
    X = np.fft.rfft(xd * w, n=nfft)
    mag = np.abs(X) * 2.0 / w.sum()
    freqs = np.fft.rfftfreq(nfft, d=1.0 / fs)
    # find top peaks (local maxima excluding DC)
    mag2 = mag.copy()
    mag2[:2] = 0
    peaks = []
    for _ in range(6):
        idx = int(np.argmax(mag2))
        if mag2[idx] <= 0:
            break
        peaks.append((freqs[idx], mag2[idx]))
        lo = max(0, idx - 5); hi = min(len(mag2), idx + 6)
        mag2[lo:hi] = 0
    peaks.sort(key=lambda p: -p[1])
    print("TOP spectral peaks (Hz : amplitude LSB peak):")
    k = args.vref / float(2 ** 23) if args.vref > 0 else 0.0
    for f, a in peaks:
        extra = f"  ({a*k:.4f} V)" if k else ""
        print(f"  {f:10.2f} Hz : {a:10.1f} LSB{extra}")

    if args.csv:
        with open(args.csv, "w") as f:
            f.write("sample,code\n")
            for i, v in enumerate(x):
                f.write(f"{i},{int(v)}\n")
        print("saved CSV:", args.csv)

    if args.png:
        try:
            import matplotlib
            matplotlib.use("Agg")
            import matplotlib.pyplot as plt
            fig, ax = plt.subplots(2, 1, figsize=(11, 6))
            # waveform: first ~15 ms (2000 samples)
            m = min(len(x), 2000)
            t = np.arange(m) / fs * 1000.0
            ax[0].plot(t, x[:m], lw=0.8)
            ax[0].set_title("ADC1 waveform (first 15 ms)")
            ax[0].set_xlabel("ms"); ax[0].set_ylabel("code"); ax[0].grid(True)
            # spectrum up to 20 kHz
            lim = int(20000 / (fs / nfft))
            ax[1].plot(freqs[:lim], mag[:lim], lw=0.7)
            ax[1].set_yscale("log")
            ax[1].set_title("Spectrum (Hann, 0..20 kHz)")
            ax[1].set_xlabel("Hz"); ax[1].set_ylabel("LSB"); ax[1].grid(True)
            fig.tight_layout()
            fig.savefig(args.png, dpi=120)
            print("saved PNG:", args.png)
        except Exception as e:
            print("plot skipped:", e)

if __name__ == "__main__":
    main()
