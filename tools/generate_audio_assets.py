"""
TrueWake v5.0 Procedural Aero Audio Asset Generator
Generates seamless looping mono 22050 Hz 16-bit WAV audio assets inside:
  src/apps/lua/TrueWake/audio/wake_buffet.wav
  src/apps/lua/TrueWake/audio/wake_hiss.wav
"""

import os
import wave
import numpy as np


def _bandpass_fft(noise: np.ndarray, sr: int, lo_hz: float, hi_hz: float) -> np.ndarray:
    spec = np.fft.rfft(noise)
    freqs = np.fft.rfftfreq(len(noise), d=1.0 / sr)
    lo_mask = 1.0 / (1.0 + np.exp(-0.25 * (freqs - lo_hz)))
    hi_mask = 1.0 / (1.0 + np.exp(0.012 * (freqs - hi_hz)))
    filt = spec * lo_mask * hi_mask * (freqs > 2.0)
    out = np.fft.irfft(filt, n=len(noise))
    out /= max(1e-6, np.max(np.abs(out)))
    return out


def _make_seamless_loop(samples: np.ndarray, fade_n: int = 2205) -> np.ndarray:
    """Overlap-add crossfade ends for zero-click looping."""
    n = len(samples) - fade_n
    body = samples[:n].copy()
    fade = np.linspace(0.0, 1.0, fade_n, dtype=np.float64)
    body[:fade_n] = body[:fade_n] * fade + samples[n:] * (1.0 - fade)
    body /= max(1e-6, np.max(np.abs(body)))
    return body


def _write_wav_16bit(path: str, samples: np.ndarray, sr: int = 22050, gain: float = 0.72):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    pcm = np.clip(samples * gain * 32767.0, -32767, 32767).astype(np.int16)
    with wave.open(path, "wb") as wf:
        wf.setnchannels(1)
        wf.setsampwidth(2)
        wf.setframerate(sr)
        wf.writeframes(pcm.tobytes())


def generate_all(out_dir: str = None):
    if out_dir is None:
        out_dir = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "src", "apps", "lua", "TrueWake", "audio"))

    sr = 22050
    fade_n = 2205
    total_n = int(sr * 1.5) + fade_n
    rng = np.random.default_rng(5050)

    # 1) wake_buffet.wav: low-frequency turbulent chassis buffeting rumble (28-110 Hz)
    raw1 = rng.standard_normal(total_n)
    t = np.arange(total_n, dtype=np.float64) / sr
    mod = 0.78 + 0.22 * np.sin(2.0 * np.pi * 6.5 * t)
    buffet = _bandpass_fft(raw1 * mod, sr, 28.0, 110.0)
    buffet = _make_seamless_loop(buffet, fade_n)
    p_buffet = os.path.join(out_dir, "wake_buffet.wav")
    _write_wav_16bit(p_buffet, buffet, sr, gain=0.80)

    # 2) wake_hiss.wav: aerodynamic turbulent shear hiss (350-2600 Hz)
    raw2 = rng.standard_normal(total_n)
    hiss = _bandpass_fft(raw2, sr, 350.0, 2600.0)
    hiss = _make_seamless_loop(hiss, fade_n)
    p_hiss = os.path.join(out_dir, "wake_hiss.wav")
    _write_wav_16bit(p_hiss, hiss, sr, gain=0.58)

    print(f"AUDIO_GENERATED=OK buffet={os.path.getsize(p_buffet)}B hiss={os.path.getsize(p_hiss)}B out={out_dir}")
    return p_buffet, p_hiss


if __name__ == "__main__":
    generate_all()
