import os
import sys
import wave
import struct
import numpy as np
from PIL import Image, ImageDraw

BANDS = [
    ("40-120 Hz", 40.0, 120.0),
    ("120-250 Hz", 120.0, 250.0),
    ("250-600 Hz", 250.0, 600.0),
    ("600-1500 Hz", 600.0, 1500.0),
    ("1500-4500 Hz", 1500.0, 4500.0),
]

MAGMA_STOPS = np.array([
    [0.00,   0,   0,   4],
    [0.15,  28,  16,  68],
    [0.33,  87,  16, 110],
    [0.50, 146,  43, 110],
    [0.67, 203,  69,  83],
    [0.83, 245, 125,  55],
    [0.94, 254, 198, 134],
    [1.00, 252, 253, 191],
], dtype=np.float32)


def load_wav(path: str):
    with open(path, "rb") as f:
        data = f.read()
    if data[:4] != b"RIFF" or data[8:12] != b"WAVE":
        raise ValueError(f"{path} is not a valid RIFF/WAVE file")
    pos = 12
    fmt_tag = 1
    channels = 1
    sr = 48000
    bits = 16
    pcm_bytes = b""
    while pos + 8 <= len(data):
        cid = data[pos:pos + 4]
        csz = struct.unpack_from("<I", data, pos + 4)[0]
        body = data[pos + 8:pos + 8 + csz]
        if cid == b"fmt ":
            fmt_tag, channels, sr, _, _, bits = struct.unpack_from("<HHIIHH", body, 0)
        elif cid == b"data":
            pcm_bytes = body
            break
        pos += 8 + csz + (csz & 1)

    if fmt_tag == 3 and bits == 32:
        samples = np.frombuffer(pcm_bytes, dtype=np.float32).astype(np.float64)
    elif fmt_tag == 1 and bits == 16:
        samples = np.frombuffer(pcm_bytes, dtype=np.int16).astype(np.float64) / 32768.0
    elif fmt_tag == 1 and bits == 24:
        raw = np.frombuffer(pcm_bytes, dtype=np.uint8).reshape(-1, 3)
        val = raw[:, 0].astype(np.int32) | (raw[:, 1].astype(np.int32) << 8) | (raw[:, 2].astype(np.int32) << 16)
        val = np.where(val & 0x800000, val - 0x1000000, val)
        samples = val.astype(np.float64) / 8388608.0
    elif fmt_tag == 1 and bits == 32:
        samples = np.frombuffer(pcm_bytes, dtype=np.int32).astype(np.float64) / 2147483648.0
    else:
        raise ValueError(f"Unsupported WAV format: tag={fmt_tag}, bits={bits}")

    if channels > 1:
        samples = samples.reshape(-1, channels).mean(axis=1)
    samples = samples - np.mean(samples)
    rms = np.sqrt(np.mean(samples ** 2)) + 1e-12
    peak = np.max(np.abs(samples)) + 1e-12
    crest_lin = peak / rms
    crest_db = 20.0 * np.log10(crest_lin)
    norm = samples * (0.15 / rms)
    return norm, sr, crest_lin, crest_db


def compute_log_spec(samples: np.ndarray, sr: int, f_min: float = 40.0, f_max: float = 12000.0, out_h: int = 440, out_w: int = 680):
    n_fft = 4096
    hop = 256
    max_samples = min(len(samples), int(4.0 * sr))
    sig = samples[:max_samples]
    if len(sig) < n_fft:
        sig = np.pad(sig, (0, n_fft - len(sig)))

    n_frames = 1 + (len(sig) - n_fft) // hop
    win = np.hanning(n_fft)
    frames = np.lib.stride_tricks.sliding_window_view(sig, n_fft)[::hop][:n_frames]
    spec = np.fft.rfft(frames * win, axis=1)
    mag = np.abs(spec) / (np.sum(win) * 0.5)
    power = mag ** 2
    freqs = np.fft.rfftfreq(n_fft, d=1.0 / sr)

    mean_power = np.mean(power, axis=0)
    total_power = np.sum(mean_power) + 1e-18
    band_dbs = {}
    for name, lo, hi in BANDS:
        mask = (freqs >= lo) & (freqs < hi)
        bp = np.sum(mean_power[mask]) + 1e-18
        band_dbs[name] = 10.0 * np.log10(bp / total_power)

    # Map to log-frequency vertical pixels (top = f_max, bottom = f_min)
    log_freqs = np.geomspace(f_max, f_min, out_h)
    idx_f = np.interp(log_freqs, freqs, np.arange(len(freqs)))
    i0 = np.clip(np.floor(idx_f).astype(int), 0, len(freqs) - 2)
    frac = (idx_f - i0)[:, None]

    # Resample time axis to out_w
    t_idx = np.linspace(0, n_frames - 1, out_w).astype(int)
    mag_t = mag[t_idx, :].T  # (n_bins, out_w)
    mag_log = (1.0 - frac) * mag_t[i0, :] + frac * mag_t[i0 + 1, :]
    db = 20.0 * np.log10(np.maximum(mag_log, 1e-7))
    # Normalize relative to global -75..0 dB range (rms=0.15 -> peak ~ -10..0 dB)
    norm_db = np.clip((db + 75.0) / 70.0, 0.0, 1.0)
    return norm_db, band_dbs


def colorize_magma(norm_arr: np.ndarray) -> Image.Image:
    stops = MAGMA_STOPS[:, 0]
    r = np.interp(norm_arr, stops, MAGMA_STOPS[:, 1])
    g = np.interp(norm_arr, stops, MAGMA_STOPS[:, 2])
    b = np.interp(norm_arr, stops, MAGMA_STOPS[:, 3])
    rgb = np.stack([r, g, b], axis=-1).clip(0, 255).astype(np.uint8)
    return Image.fromarray(rgb, mode="RGB")


def render_comparison(real_path: str, sim_path: str, out_png: str):
    has_real = os.path.exists(real_path)
    sim_sig, sim_sr, sim_cl, sim_cdb = load_wav(sim_path)
    sim_spec, sim_bands = compute_log_spec(sim_sig, sim_sr)

    if has_real:
        real_sig, real_sr, real_cl, real_cdb = load_wav(real_path)
        real_spec, real_bands = compute_log_spec(real_sig, real_sr)
    else:
        real_spec, real_bands = None, None
        print(f"WARNING: {real_path} not found. Generating single-panel spectrogram for {sim_path} only.")

    pad_l, pad_r, pad_t, pad_b, gap = 64, 24, 42, 36, 36
    h, w = sim_spec.shape
    total_w = pad_l + (w * 2 + gap if has_real else w) + pad_r
    total_h = pad_t + h + pad_b
    canvas = Image.new("RGB", (total_w, total_h), (14, 14, 18))
    draw = ImageDraw.Draw(canvas)

    panels = []
    if has_real:
        panels.append((pad_l, f"REAL HARLEY EVO ({real_sr} Hz) | Crest={real_cdb:.1f} dB ({real_cl:.2f}x)", real_spec))
        panels.append((pad_l + w + gap, f"VAILE-SIM ({sim_sr} Hz) | Crest={sim_cdb:.1f} dB ({sim_cl:.2f}x)", sim_spec))
    else:
        panels.append((pad_l, f"VAILE-SIM ({sim_sr} Hz) | Crest={sim_cdb:.1f} dB ({sim_cl:.2f}x)", sim_spec))

    ticks = [40, 80, 120, 250, 600, 1500, 3000, 6000, 12000]
    for x0, title, spec in panels:
        img = colorize_magma(spec)
        canvas.paste(img, (x0, pad_t))
        draw.text((x0, 14), title, fill=(235, 235, 240))
        for f in ticks:
            y = int(round(pad_t + (np.log(12000.0 / f) / np.log(12000.0 / 40.0)) * (h - 1)))
            draw.line([(x0, y), (x0 + w - 1, y)], fill=(70, 70, 85), width=1)
            if x0 == pad_l:
                draw.text((8, y - 6), f"{f}Hz", fill=(190, 190, 205))
        draw.rectangle([x0, pad_t, x0 + w - 1, pad_t + h - 1], outline=(90, 90, 110))

    canvas.save(out_png)
    print(f"Saved {out_png}")
    print(f"Sim  Crest Factor: {sim_cdb:.2f} dB ({sim_cl:.2f}x)")
    if has_real:
        print(f"Real Crest Factor: {real_cdb:.2f} dB ({real_cl:.2f}x) | Delta: {sim_cdb - real_cdb:+.2f} dB")
    print("\nBand Energy (dB rel. total RMS):")
    for name, _, _ in BANDS:
        if has_real:
            delta = sim_bands[name] - real_bands[name]
            print(f"  {name:12s}: Real={real_bands[name]:6.2f} dB | Sim={sim_bands[name]:6.2f} dB | Delta(Sim-Real)={delta:+6.2f} dB")
        else:
            print(f"  {name:12s}: Sim={sim_bands[name]:6.2f} dB")


if __name__ == "__main__":
    real_p = sys.argv[1] if len(sys.argv) > 1 else "real_evo.wav"
    sim_p = sys.argv[2] if len(sys.argv) > 2 else "sim_idle.wav"
    out_p = sys.argv[3] if len(sys.argv) > 3 else "spec_compare.png"
    render_comparison(real_p, sim_p, out_p)
