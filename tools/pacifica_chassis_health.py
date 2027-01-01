#!/usr/bin/env python3
"""On-device 100 Hz IMU FFT Wheel-Balance, Alignment & 12V Chassis Health Analyzer.

Runs directly on the comma four Snapdragon Linux computer (pure Python, zero numpy/scipy
dependencies) against local /data/media/0/realdata/*/rlog.zst logs and persists the latest
report to /data/pacifica_chassis_health.json.
"""
from __future__ import annotations

import argparse
import json
import math
import statistics
import sys
from dataclasses import asdict, dataclass, field
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Iterable

DEFAULT_REALDATA_DIR = Path("/data/media/0/realdata")
DEFAULT_OUT_PATH = Path("/data/pacifica_chassis_health.json")
DEFAULT_TIRE_CIRCUMFERENCE_M = 2.316  # 235/65R17 Pacifica Hybrid
G_ACCEL = 9.80665
MPH_TO_MS = 0.44704
MS_TO_MPH = 2.2369362920544
FFT_WINDOW_N = 1024
MIN_HIGHWAY_SPEED_MS = 55.0 * MPH_TO_MS
MAX_WINDOW_SPEED_SPREAD_MS = 4.0
MIN_FFT_SAMPLE_RATE_HZ = 75.0


@dataclass
class VibrationWindowMetrics:
  speed_mph: float
  sample_rate_hz: float
  f_1x_expected_hz: float
  peak_1x_hz: float
  peak_1x_mg: float
  snr_1x_db: float
  f_2x_expected_hz: float
  peak_2x_hz: float
  peak_2x_mg: float
  snr_2x_db: float
  high_freq_rms_mg: float
  broadband_rms_mg: float
  noise_floor_mg: float


@dataclass
class ChassisHealthReport:
  generated_at: str
  source: str
  segments_analyzed: int = 0
  imu_sample_rate_hz: float = 0.0
  fft_windows_count: int = 0
  wheel_1x_median_mg: float | None = None
  wheel_1x_p90_mg: float | None = None
  wheel_1x_median_snr_db: float | None = None
  wheel_1x_verdict: str = "INSUFFICIENT_DATA"
  harmonic_2x_median_mg: float | None = None
  harmonic_2x_median_snr_db: float | None = None
  harmonic_2x_verdict: str = "INSUFFICIENT_DATA"
  bearing_hf_rms_mg: float | None = None
  bearing_hf_verdict: str = "INSUFFICIENT_DATA"
  ride_broadband_rms_mg: float | None = None
  angle_offset_deg_median: float | None = None
  angle_offset_samples: int = 0
  stiffness_factor_median: float | None = None
  steer_ratio_median: float | None = None
  calib_yaw_deg: float | None = None
  calib_roll_deg: float | None = None
  alignment_verdict: str = "INSUFFICIENT_DATA"
  voltage_resting_min_v: float | None = None
  voltage_resting_median_v: float | None = None
  voltage_driving_median_v: float | None = None
  voltage_driving_min_v: float | None = None
  voltage_driving_max_v: float | None = None
  battery_12v_verdict: str = "INSUFFICIENT_DATA"
  notes: list[str] = field(default_factory=list)
  windows: list[dict[str, Any]] = field(default_factory=list)


def _fft_radix2(x: list[complex]) -> list[complex]:
  n = len(x)
  out = list(x)
  j = 0
  for i in range(1, n):
    bit = n >> 1
    while j & bit:
      j ^= bit
      bit >>= 1
    j ^= bit
    if i < j:
      out[i], out[j] = out[j], out[i]
  length = 2
  while length <= n:
    half = length >> 1
    ang = -2.0 * math.pi / length
    wlen = complex(math.cos(ang), math.sin(ang))
    for start in range(0, n, length):
      w = 1.0 + 0.0j
      for k in range(half):
        u = out[start + k]
        v = out[start + k + half] * w
        out[start + k] = u + v
        out[start + k + half] = u - v
        w *= wlen
    length <<= 1
  return out


def analyze_imu_window(
  samples_ms2: list[float],
  sample_rate_hz: float,
  mean_speed_ms: float,
  tire_circ_m: float = DEFAULT_TIRE_CIRCUMFERENCE_M,
) -> VibrationWindowMetrics:
  n = len(samples_ms2)
  mean_val = sum(samples_ms2) / n
  centered_g = [(s - mean_val) / G_ACCEL for s in samples_ms2]
  broadband_rms_mg = math.sqrt(sum(v * v for v in centered_g) / n) * 1000.0
  win = [0.5 * (1.0 - math.cos(2.0 * math.pi * i / (n - 1))) for i in range(n)]
  win_sum = sum(win)
  spec = _fft_radix2([complex(centered_g[i] * win[i], 0.0) for i in range(n)])
  half = n // 2
  df = sample_rate_hz / n
  freqs = [k * df for k in range(half + 1)]
  scale = 2.0 / win_sum
  amps_mg = [abs(spec[k]) * scale * 1000.0 for k in range(half + 1)]
  amps_mg[0] *= 0.5

  f_1x = mean_speed_ms / tire_circ_m
  f_2x = 2.0 * f_1x

  def band_peak(f_lo: float, f_hi: float) -> tuple[float, float]:
    best_f, best_a = 0.5 * (f_lo + f_hi), 0.0
    for f, a in zip(freqs, amps_mg):
      if f_lo <= f <= f_hi and a > best_a:
        best_f, best_a = f, a
    return best_f, best_a

  p1_hz, p1_mg = band_peak(max(4.0, f_1x - 1.2), f_1x + 1.2)
  p2_hz, p2_mg = band_peak(max(8.0, f_2x - 1.6), min(sample_rate_hz * 0.48, f_2x + 1.6))
  floor_bins = [
    a for f, a in zip(freqs, amps_mg)
    if 6.0 <= f <= min(46.0, sample_rate_hz * 0.46)
    and abs(f - f_1x) > 1.8 and abs(f - f_2x) > 2.2
  ]
  noise_floor = max(0.05, statistics.median(floor_bins)) if floor_bins else 0.5
  snr_1x_db = 20.0 * math.log10(max(p1_mg, 1e-4) / noise_floor)
  snr_2x_db = 20.0 * math.log10(max(p2_mg, 1e-4) / noise_floor)
  hf_bins = [a for f, a in zip(freqs, amps_mg) if 30.0 <= f <= min(48.0, sample_rate_hz * 0.48)]
  hf_rms_mg = math.sqrt(sum(0.5 * a * a for a in hf_bins) / 1.5) if hf_bins else 0.0

  return VibrationWindowMetrics(
    speed_mph=round(mean_speed_ms * MS_TO_MPH, 1),
    sample_rate_hz=round(sample_rate_hz, 1),
    f_1x_expected_hz=round(f_1x, 2),
    peak_1x_hz=round(p1_hz, 2),
    peak_1x_mg=round(p1_mg, 2),
    snr_1x_db=round(snr_1x_db, 1),
    f_2x_expected_hz=round(f_2x, 2),
    peak_2x_hz=round(p2_hz, 2),
    peak_2x_mg=round(p2_mg, 2),
    snr_2x_db=round(snr_2x_db, 1),
    high_freq_rms_mg=round(hf_rms_mg, 2),
    broadband_rms_mg=round(broadband_rms_mg, 2),
    noise_floor_mg=round(noise_floor, 2),
  )


def _open_rlog_events(path: Path) -> Iterable[Any]:
  try:
    from openpilot.tools.lib.logreader import LogReader
    return LogReader(str(path))
  except Exception:
    import zstandard
    from cereal import log as cereal_log
    raw = path.read_bytes()
    if len(raw) >= 4 and raw[:4] == b"\x28\xb5\x2f\xfd":
      with zstandard.ZstdDecompressor().stream_reader(raw) as r:
        raw = r.read()
    return cereal_log.Event.read_multiple_bytes(raw)


def scan_realdata(realdata_dir: Path, max_segments: int = 12) -> ChassisHealthReport:
  candidates: list[Path] = []
  if realdata_dir.is_dir():
    def _safe_mtime(p: Path) -> float:
      try:
        return p.stat().st_mtime
      except OSError:
        return -1.0

    for seg_dir in sorted(realdata_dir.iterdir(), key=_safe_mtime, reverse=True):
      if not seg_dir.is_dir():
        continue
      for fname in ("rlog.zst", "rlog", "qlog.zst", "qlog"):
        f = seg_dir / fname
        try:
          if f.is_file() and f.stat().st_size > 50_000:
            candidates.append(f)
            break
        except OSError:
          continue
      if len(candidates) >= max_segments:
        break

  windows: list[VibrationWindowMetrics] = []
  rates: list[float] = []
  offsets: list[float] = []
  stiffs: list[float] = []
  ratios: list[float] = []
  yaws: list[float] = []
  rolls: list[float] = []
  rest_v: list[float] = []
  drv_v: list[float] = []
  analyzed = 0

  for f in candidates:
    try:
      events = _open_rlog_events(f)
    except Exception:
      continue
    analyzed += 1
    imu_t: list[float] = []
    imu_mag: list[float] = []
    imu_v: list[float] = []
    last_v: float | None = None
    last_standstill = True

    for ev in events:
      try:
        which = ev.which()
      except Exception:
        continue
      t_s = float(getattr(ev, "logMonoTime", 0)) * 1e-9
      if which == "carState":
        last_v = float(ev.carState.vEgo)
        last_standstill = bool(ev.carState.standstill)
      elif which == "accelerometer":
        try:
          vec = ev.accelerometer.acceleration.v
          if len(vec) >= 3:
            imu_t.append(t_s)
            imu_mag.append(math.sqrt(vec[0] ** 2 + vec[1] ** 2 + vec[2] ** 2))
            imu_v.append(last_v if last_v is not None else 0.0)
        except Exception:
          pass
      elif which == "liveParameters":
        lp = ev.liveParameters
        if bool(lp.valid) and (last_v is None or last_v >= 15.0):
          offsets.append(float(lp.angleOffsetDeg))
          if float(lp.stiffnessFactor) > 0.1:
            stiffs.append(float(lp.stiffnessFactor))
          if float(lp.steerRatio) > 5.0:
            ratios.append(float(lp.steerRatio))
      elif which == "liveCalibration":
        rpy = list(getattr(ev.liveCalibration, "rpyCalib", []))
        if len(rpy) >= 3:
          rolls.append(math.degrees(float(rpy[0])))
          yaws.append(math.degrees(float(rpy[2])))
      elif which == "peripheralState":
        v_mv = float(ev.peripheralState.voltage)
        if 7000.0 <= v_mv <= 17000.0:
          volts = v_mv / 1000.0
          if last_standstill and volts < 13.2:
            rest_v.append(volts)
          elif (last_v is not None and last_v > 2.0) or volts >= 13.2:
            drv_v.append(volts)

    if len(imu_t) >= 20:
      dts = [imu_t[i] - imu_t[i - 1] for i in range(1, min(len(imu_t), 400)) if 0.001 < (imu_t[i] - imu_t[i - 1]) < 2.0]
      if dts:
        fs = 1.0 / statistics.median(dts)
        rates.append(fs)
        if fs >= MIN_FFT_SAMPLE_RATE_HZ and len(imu_mag) >= FFT_WINDOW_N:
          for start in range(0, len(imu_mag) - FFT_WINDOW_N + 1, FFT_WINDOW_N // 2):
            wv = imu_v[start : start + FFT_WINDOW_N]
            v_mean = sum(wv) / len(wv)
            if v_mean >= MIN_HIGHWAY_SPEED_MS and (max(wv) - min(wv)) <= MAX_WINDOW_SPEED_SPREAD_MS:
              span = imu_t[start + FFT_WINDOW_N - 1] - imu_t[start]
              exp = (FFT_WINDOW_N - 1) / fs
              if 0.85 * exp <= span <= 1.25 * exp:
                windows.append(analyze_imu_window(imu_mag[start : start + FFT_WINDOW_N], (FFT_WINDOW_N - 1) / span, v_mean))

  rep = ChassisHealthReport(
    generated_at=datetime.now(timezone.utc).isoformat(timespec="seconds"),
    source=f"comma-four-ondevice ({realdata_dir})",
    segments_analyzed=analyzed,
    imu_sample_rate_hz=round(statistics.median(rates), 1) if rates else 0.0,
    fft_windows_count=len(windows),
  )

  if windows:
    p1 = sorted(w.peak_1x_mg for w in windows)
    p1_med = statistics.median(p1)
    snr1_med = statistics.median(w.snr_1x_db for w in windows)
    p2_med = statistics.median(w.peak_2x_mg for w in windows)
    snr2_med = statistics.median(w.snr_2x_db for w in windows)
    hf_med = statistics.median(w.high_freq_rms_mg for w in windows)
    rep.wheel_1x_median_mg = round(p1_med, 2)
    rep.wheel_1x_p90_mg = round(p1[min(len(p1) - 1, int(0.9 * len(p1)))], 2)
    rep.wheel_1x_median_snr_db = round(snr1_med, 1)
    rep.harmonic_2x_median_mg = round(p2_med, 2)
    rep.harmonic_2x_median_snr_db = round(snr2_med, 1)
    rep.bearing_hf_rms_mg = round(hf_med, 2)
    rep.ride_broadband_rms_mg = round(statistics.median(w.broadband_rms_mg for w in windows), 2)
    rep.wheel_1x_verdict = "CHECK" if (p1_med >= 35.0 and snr1_med >= 12.0) else ("WATCH" if (p1_med >= 18.0 and snr1_med >= 10.0) else "PASS")
    rep.harmonic_2x_verdict = "CHECK" if (p2_med >= 30.0 and snr2_med >= 12.0) else ("WATCH" if (p2_med >= 15.0 and snr2_med >= 10.0) else "PASS")
    rep.bearing_hf_verdict = "CHECK" if hf_med >= 40.0 else ("WATCH" if hf_med >= 22.0 else "PASS")
    rep.windows = [asdict(w) for w in windows[:25]]

  if offsets:
    med_off = statistics.median(offsets)
    rep.angle_offset_deg_median = round(med_off, 2)
    rep.angle_offset_samples = len(offsets)
    rep.stiffness_factor_median = round(statistics.median(stiffs), 3) if stiffs else None
    rep.steer_ratio_median = round(statistics.median(ratios), 2) if ratios else None
    rep.calib_yaw_deg = round(statistics.median(yaws), 2) if yaws else None
    rep.calib_roll_deg = round(statistics.median(rolls), 2) if rolls else None
    rep.alignment_verdict = "CHECK" if abs(med_off) > 2.5 else ("WATCH" if abs(med_off) > 1.5 else "PASS")

  if rest_v or drv_v:
    rep.voltage_resting_min_v = round(min(rest_v), 2) if rest_v else None
    rep.voltage_resting_median_v = round(statistics.median(rest_v), 2) if rest_v else None
    rep.voltage_driving_median_v = round(statistics.median(drv_v), 2) if drv_v else None
    rep.voltage_driving_min_v = round(min(drv_v), 2) if drv_v else None
    rep.voltage_driving_max_v = round(max(drv_v), 2) if drv_v else None
    v_state = "PASS"
    if rep.voltage_resting_min_v is not None and rep.voltage_resting_min_v < 11.8:
      v_state = "CHECK"
    elif rep.voltage_resting_min_v is not None and rep.voltage_resting_min_v < 12.15:
      v_state = "WATCH"
    if rep.voltage_driving_median_v is not None and (rep.voltage_driving_median_v < 13.0 or rep.voltage_driving_median_v > 15.2):
      v_state = "CHECK"
    rep.battery_12v_verdict = v_state

  return rep


def main(argv: list[str] | None = None) -> int:
  parser = argparse.ArgumentParser(description="On-device 100 Hz FFT Chassis Health Analyzer")
  parser.add_argument("--realdata", type=Path, default=DEFAULT_REALDATA_DIR)
  parser.add_argument("--max-segments", type=int, default=12)
  parser.add_argument("--out", type=Path, default=DEFAULT_OUT_PATH)
  parser.add_argument("--json", action="store_true")
  args = parser.parse_args(argv)

  rep = scan_realdata(args.realdata, max_segments=args.max_segments)
  payload = json.dumps(asdict(rep), indent=2)
  try:
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(payload, encoding="utf-8")
  except Exception:
    pass
  if args.json:
    print(payload)
  else:
    print(
      f"Segments={rep.segments_analyzed} IMU={rep.imu_sample_rate_hz}Hz Windows={rep.fft_windows_count} "
      f"1x={rep.wheel_1x_verdict}({rep.wheel_1x_median_mg}mg) 2x={rep.harmonic_2x_verdict} "
      f"Align={rep.alignment_verdict}({rep.angle_offset_deg_median}deg) 12V={rep.battery_12v_verdict}"
    )
  return 0


if __name__ == "__main__":
  raise SystemExit(main())
