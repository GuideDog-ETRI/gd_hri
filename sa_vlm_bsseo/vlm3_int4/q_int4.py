"""Speed pre-check, step 1: quantize the v2 original checkpoint to INT4 with the stock Edge-LLM tool.
Source checkpoint is only read. Calibration uses a few of our own frames; this run is for speed only,
not for answer quality."""
import sys
from pathlib import Path
from PIL import Image
src, out, algo, n = sys.argv[1], sys.argv[2], sys.argv[3], int(sys.argv[4])
root = Path.home() / "gdh/sa_vlm_bsseo"
G = "(0.5, 0.75)"
PROMPTS = [
 f"[일반] 이미지를 분석하여 목표 위치 {G}를 기반으로 시각 장애인을 위한 간단한 도보 안내를 제공해 주세요.",
 f"[상세] 이미지를 분석하여 목표 위치 {G}를 기반으로 장애물의 방향과 위치 정보를 포함한 시각 장애인을 위한 간단한 도보 안내를 제공해 주세요.",
 f"[요약] 이미지를 분석하여 목표 위치 {G}를 기반으로 시각 장애인을 위한 간단한 도보 안내를 제공해 주세요.",
]
def calib():
    for k in range(n):
        yield Image.open(root / "results/images" / f"640_{k % 100}.png").convert("RGB"), PROMPTS[k % 3]
from tensorrt_edgellm.quantization.quantize import quantize_and_export
quantize_and_export(src, out, quantization=algo, image_dataset=calib, num_samples=n)
print("QUANT_DONE", out, flush=True)
