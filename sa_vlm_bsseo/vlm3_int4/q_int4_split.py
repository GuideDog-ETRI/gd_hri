"""INT4 (AWQ) quantization with a calibration set kept apart from the evaluation frames.
  q_int4_split.py <source checkpoint> <output> <first frame> <last frame+1>
Every calibration frame is used with all three question formats and a varying goal position.
The source checkpoint is only read."""
import sys
from pathlib import Path
from PIL import Image
src, out, lo, hi = sys.argv[1], sys.argv[2], int(sys.argv[3]), int(sys.argv[4])
root = Path.home() / "gdh/sa_vlm_bsseo"
GOALS = ["(0.5, 0.75)", "(0.3, 0.6)", "(0.7, 0.6)", "(0.5, 0.5)", "(0.4, 0.8)", "(0.62, 0.71)"]
FORMATS = [
 "[일반] 이미지를 분석하여 목표 위치 {}를 기반으로 시각 장애인을 위한 간단한 도보 안내를 제공해 주세요.",
 "[상세] 이미지를 분석하여 목표 위치 {}를 기반으로 장애물의 방향과 위치 정보를 포함한 시각 장애인을 위한 간단한 도보 안내를 제공해 주세요.",
 "[요약] 이미지를 분석하여 목표 위치 {}를 기반으로 시각 장애인을 위한 간단한 도보 안내를 제공해 주세요.",
]
samples = [(k, f, GOALS[(k + j) % len(GOALS)]) for k in range(lo, hi) for j, f in enumerate(FORMATS)]
def calib():
    for k, f, g in samples:
        yield Image.open(root / "results/images" / f"640_{k}.png").convert("RGB"), f.format(g)
print("calibration samples:", len(samples), "frames", lo, "to", hi - 1, flush=True)
from tensorrt_edgellm.quantization.quantize import quantize_and_export
quantize_and_export(src, out, quantization="int4_awq", image_dataset=calib, num_samples=len(samples))
print("QUANT_DONE", out, flush=True)
