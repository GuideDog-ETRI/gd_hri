"""Reference answers of the ORIGINAL checkpoint (FP16, Hugging Face transformers, greedy) for the 100 bench frames.
  ref_fp16.py <checkpoint> <frames.rgb> <out.jsonl> [nosys]
Same frames, questions and goal as bench.py. Nothing is sent anywhere; the checkpoint is only read."""
import json, sys, time
import numpy as np, torch
from PIL import Image
from transformers import AutoProcessor, Qwen2_5_VLForConditionalGeneration
ck, frames, outp = sys.argv[1:4]; nosys = len(sys.argv) > 4
W, H, N = 640, 448, 100
import os
NL = "\n" if os.environ.get("REF_NL") else ""
PROMPTS_RAW = {
    "general": "[일반] 이미지를 분석하여 목표 위치 (0.5, 0.75)를 기반으로 시각 장애인을 위한 간단한 도보 안내를 제공해 주세요.",
    "detail":  "[상세] 이미지를 분석하여 목표 위치 (0.5, 0.75)를 기반으로 장애물의 방향과 위치 정보를 포함한 시각 장애인을 위한 간단한 도보 안내를 제공해 주세요.",
    "brief":   "[요약] 이미지를 분석하여 목표 위치 (0.5, 0.75)를 기반으로 시각 장애인을 위한 간단한 도보 안내를 제공해 주세요.",
}
PROMPTS = {k: NL + v for k, v in PROMPTS_RAW.items()}
raw = np.fromfile(frames, np.uint8).reshape(N, H, W, 3)
proc = AutoProcessor.from_pretrained(ck)
model = Qwen2_5_VLForConditionalGeneration.from_pretrained(ck, dtype=torch.float16).to("cuda").eval()
out = open(outp, "w")
modes = ["general"] if nosys else list(PROMPTS)
for mode in modes:
    for i in range(N):
        img = Image.fromarray(raw[i])
        msg = [{"role": "user", "content": [{"type": "image"}, {"type": "text", "text": PROMPTS[mode]}]}]
        text = proc.apply_chat_template(msg, add_generation_prompt=True, tokenize=False)
        if nosys:
            text = text.split("<|im_end|>\n", 1)[1]
        inp = proc(text=[text], images=[img], return_tensors="pt").to("cuda")
        t0 = time.time()
        with torch.no_grad():
            g = model.generate(**inp, max_new_tokens=300, do_sample=False)
        ans = proc.batch_decode(g[:, inp["input_ids"].shape[1]:], skip_special_tokens=True)[0]
        out.write(json.dumps({"mode": mode, "frame": i, "n_in": int(inp["input_ids"].shape[1]), "text": ans, "sec": time.time() - t0}, ensure_ascii=False) + "\n"); out.flush()
        print(mode, i, inp["input_ids"].shape[1], ans[:80].replace("\n", " "), flush=True)
print("REF_DONE", flush=True)
