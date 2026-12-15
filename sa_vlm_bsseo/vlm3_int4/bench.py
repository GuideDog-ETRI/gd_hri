#!/usr/bin/env python3
"""SA-VLM3 baseline timing. Sends the 100 fixed frames to a separate llama-guidedog-cli
instance over test ports and records when each TTS segment arrives. Touches nothing in operation."""
import sys, os, time, json, struct, zmq

frames_path, log_path, out_path, sub_port, pub_port = sys.argv[1:6]
W, H, N = 640, 448, 100
GOAL = (0.5, 0.75)
PROMPTS = {
    "general": "\n[일반] 이미지를 분석하여 목표 위치 ({}, {})를 기반으로 시각 장애인을 위한 간단한 도보 안내를 제공해 주세요.",
    "detail":  "\n[상세] 이미지를 분석하여 목표 위치 ({}, {})를 기반으로 장애물의 방향과 위치 정보를 포함한 시각 장애인을 위한 간단한 도보 안내를 제공해 주세요.",
    "brief":   "\n[요약] 이미지를 분석하여 목표 위치 ({}, {})를 기반으로 시각 장애인을 위한 간단한 도보 안내를 제공해 주세요.",
}
ctx = zmq.Context()
pub = ctx.socket(zmq.PUB);  pub.bind("tcp://*:%s" % sub_port)
pull = ctx.socket(zmq.PULL); pull.bind("tcp://*:%s" % pub_port)
log = open(log_path, "rb")

def read_log():
    return log.read().decode("utf8", "replace")

def wait_log(word, timeout):
    buf, t = "", time.time()
    while time.time() - t < timeout:
        buf += read_log()
        if word in buf: return buf
        time.sleep(0.002)
    return None

def frame(i):
    rgb = raw[i * W * H * 3:(i + 1) * W * H * 3]
    bgr = bytearray(rgb); bgr[0::3] = rgb[2::3]; bgr[2::3] = rgb[0::3]
    return bytes(bgr)

def ask(i, prompt):
    hdr = bytearray(32)
    struct.pack_into("<iii", hdr, 0, H, W, 3)
    struct.pack_into("<ff", hdr, 24, GOAL[0], GOAL[1])
    img = frame(i)
    read_log()
    while pull.poll(0): pull.recv()
    t0 = time.time()
    pub.send_multipart([bytes(hdr), img, prompt.encode()])
    segs, buf, done = [], "", None
    while time.time() - t0 < 60:
        if pull.poll(1):
            m = pull.recv()
            segs.append({"t": time.time() - t0, "rate": struct.unpack("<f", m[:4])[0], "text": m[4:].decode("utf8", "replace")})
        buf += read_log()
        if "[timing]" in buf and done is None:
            done = time.time() - t0
            dl = time.time() + 0.05
            while time.time() < dl:
                if pull.poll(5):
                    m = pull.recv()
                    segs.append({"t": time.time() - t0, "rate": struct.unpack("<f", m[:4])[0], "text": m[4:].decode("utf8", "replace")})
            break
    return {"frame": i, "done": done, "segments": segs, "log": buf}

raw = open(frames_path, "rb").read()
assert len(raw) == W * H * 3 * N, len(raw)
if wait_log("waiting for frames", 300) is None: sys.exit("model did not load")
time.sleep(1.5)
out = open(out_path, "w")
for mode, tmpl in PROMPTS.items():
    prompt = tmpl.format(*GOAL)
    for k in range(10):                       # warm-up, repeated until the subscriber is joined
        r = ask(0, prompt)
        if r["done"] is not None: break
    for i in range(N):
        r = ask(i, prompt); r["mode"] = mode
        out.write(json.dumps(r, ensure_ascii=False) + "\n"); out.flush()
        print(mode, i, r["done"], len(r["segments"]), flush=True)
print("FINISHED", flush=True)
