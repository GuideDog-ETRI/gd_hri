#!/usr/bin/env python3
"""Guidedog VLM server on TensorRT-Edge-LLM (trial). Same ZMQ wire protocol and speech rules as
on-device-guidedog/VLM3 llama-guidedog-cli, so gd_hri image_ai_node and the robot TTS need no change:
  frames + question : SUB  (header 32 B: h,w,c int32 @0/4/8, goal_x,goal_y float32 @24/28 | BGR bytes | question)
  speech segments   : PUSH (float32 rate + utf-8 text), one per tag text run, tag-free text sentence by sentence
  stop requests     : SUB  ("@quiet")
The operating VLM3 files are not used or changed by this program."""
import argparse, os, re, struct, sys, time
from pathlib import Path
import numpy as np
import zmq
from PIL import Image

ap = argparse.ArgumentParser()
ap.add_argument("--model", required=True)
ap.add_argument("--cache", required=True)
ap.add_argument("--zmq-sub", default="tcp://localhost:5555")
ap.add_argument("--zmq-pub", default="tcp://localhost:4070")
ap.add_argument("--zmq-ctl", default="")
ap.add_argument("--prompt", default="[일반] 이미지를 분석하여 목표 위치 (0.5, 0.5)를 기반으로 시각 장애인을 위한 간단한 도보 안내를 제공해 주세요.")
ap.add_argument("--tag-rate", type=float, default=1.5)
ap.add_argument("--plain-rate", type=float, default=1.5)
ap.add_argument("--goal-decimals", type=int, default=2)
ap.add_argument("--max-tokens", type=int, default=512)
ap.add_argument("--frame-file", default="/dev/shm/savlm_edge_bsseo_frame.png")
a = ap.parse_args()

KNOWN = ("dest_desc", "left_desc", "right_desc", "path_desc", "recommend")
SKIP = {"path_array", "point", "points", "coordinates", "coords", "bbox"}


def log(*s):
    print(*s, flush=True)


def fmt_coord(v, d):
    s = "%.*f" % (max(1, min(d, 6)), v)
    while len(s) > 2 and s[-1] == "0" and s[-2] != ".":
        s = s[:-1]
    return s


def apply_goal(prompt, gx, gy, force, d):
    s = prompt.find("(")
    e = prompt.find(")", s) if s >= 0 else -1
    if s < 0 or e < 0:
        return prompt
    x, y = gx, gy
    if not force:
        m = re.match(r"\s*([-+]?[\d.]+(?:[eE][-+]?\d+)?)\s*,\s*([-+]?[\d.]+(?:[eE][-+]?\d+)?)", prompt[s + 1:e])
        if m:
            x, y = float(m.group(1)), float(m.group(2))
    return prompt[:s + 1] + fmt_coord(x, d) + ", " + fmt_coord(y, d) + prompt[e:]


def meters_to_korean(s):
    out = []
    for i, ch in enumerate(s):
        if ch == "m" and (i + 1 == len(s) or not (s[i + 1].isascii() and s[i + 1].isalpha())):
            j = len(out)
            while j > 0 and out[j - 1] == " ":
                j -= 1
            if j > 0 and out[j - 1].isascii() and out[j - 1].isdigit():
                del out[j:]
                out.append("미터")
                continue
        out.append(ch)
    return "".join(out)


class Parser:
    """Port of speech_parser in guidedog-cli.cpp."""

    def __init__(self, pub, strict):
        self.pub, self.strict = pub, strict
        self.buf, self.pos, self.stack, self.stop, self.sent = "", 0, [], False, 0

    def emit(self, raw):
        text = meters_to_korean(raw.strip(" \t\r\n"))
        if not text:
            return
        where = "<" + self.stack[-1] + ">" if self.stack else "plain"
        if any(t in SKIP for t in self.stack):
            return log(f'\n[parse] {where} -> "{text}" (skipped: data tag)')
        if not any(ord(c) >= 0x80 or (c.isascii() and c.isalpha()) for c in text):
            return log(f'\n[parse] {where} -> "{text}" (skipped: no letters, data not speech)')
        known = any(t in KNOWN for t in self.stack)
        if self.strict and self.stack and not known:
            return log(f'\n[parse] {where} -> "{text}" (skipped: unknown tag, strict mode)')
        rate = a.tag_rate if known else a.plain_rate
        log(f'\n[parse] {where} -> "{text}" (rate={rate:.1f}, zmq=on)')
        self.pub.send(struct.pack("<f", rate) + text.encode("utf-8"))
        self.sent += 1
        log(f"[pub] {where} sent (rate={rate:.1f})")

    def handle_tag(self, raw):
        c = raw.strip(" \t\r\n")
        if not c:
            return
        if c[0] == "/":
            name = c[1:].strip()
            for i in range(len(self.stack) - 1, -1, -1):
                if self.stack[i] == name:
                    del self.stack[i:]
                    break
            if name == "recommend":
                log("[stop] </recommend> parsed, ending generation")
                self.stop = True
            return
        if c[-1] == "/":
            return
        self.stack.append(re.split(r"[ \t/]", c, maxsplit=1)[0])

    def flush_sentences(self, final):
        while True:
            end = -1
            for i in range(self.pos, len(self.buf)):
                ch = self.buf[i]
                if ch == "\n":
                    end = i + 1
                    break
                if ch in ".!?" and i + 1 < len(self.buf) and self.buf[i + 1].isspace():
                    end = i + 1
                    break
            if end < 0:
                if not final or self.pos >= len(self.buf):
                    return
                end = len(self.buf)
            self.emit(self.buf[self.pos:end])
            self.pos = end

    def update(self, final):
        while True:
            lt = self.buf.find("<", self.pos)
            if lt < 0:
                self.flush_sentences(final)
                return self.stop
            gt = self.buf.find(">", lt)
            if gt < 0:
                if final:
                    self.flush_sentences(True)
                elif lt > self.pos:
                    self.emit(self.buf[self.pos:lt])
                    self.pos = lt
                return self.stop
            self.emit(self.buf[self.pos:lt])
            self.handle_tag(self.buf[lt + 1:gt])
            self.pos = gt + 1
            if self.stop:
                return True


def recv_quiet(ctl):
    quiet = False
    while ctl is not None and ctl.poll(0):
        if ctl.recv() == b"@quiet":
            quiet = True
    return quiet


from tensorrt_edgellm.server import LLM, SamplingParams  # noqa: E402
from tensorrt_edgellm.server.config import ContextCacheConfig  # noqa: E402

t0 = time.time()
llm = LLM(model=a.model, cache_dir=a.cache, max_input_len=1024, max_kv_cache_capacity=2048, max_image_tokens=512,
          max_image_tokens_per_image=512, context_cache_config=ContextCacheConfig(enabled=True))
log(f"model loaded in {time.time() - t0:.1f} s")

zctx = zmq.Context()
sub = zctx.socket(zmq.SUB); sub.connect(a.zmq_sub); sub.setsockopt(zmq.SUBSCRIBE, b"")
pub = zctx.socket(zmq.PUSH); pub.connect(a.zmq_pub)
ctl = None
if a.zmq_ctl:
    ctl = zctx.socket(zmq.SUB); ctl.connect(a.zmq_ctl); ctl.setsockopt(zmq.SUBSCRIBE, b"")
log(f"guidedog ZMQ server (Edge-LLM): SUB {a.zmq_sub}  ->  PUB {a.zmq_pub}" + (f"  ctl {a.zmq_ctl}" if ctl else ""))
log("waiting for frames...")

while True:
    parts = sub.recv_multipart()
    t_start = time.perf_counter()
    if len(parts) < 2 or len(parts[0]) < 32:
        log("[zmq] bad message"); continue
    h, w, c = struct.unpack_from("<iii", parts[0], 0)
    gx, gy = struct.unpack_from("<ff", parts[0], 24)
    if h <= 0 or w <= 0 or c < 3 or len(parts[1]) < h * w * c:
        log(f"[zmq] bad frame h={h} w={w} c={c}"); continue
    log(f"\n[frame] {w}x{h}  goal=({gx:.5f}, {gy:.5f})")
    if recv_quiet(ctl):
        log("[quiet] stale stop request discarded")
    custom = parts[2].decode("utf-8", "replace") if len(parts) > 2 and parts[2] else ""
    prompt = apply_goal(custom or a.prompt, gx, gy, not custom, a.goal_decimals)
    log(f"[prompt] ({'zmq' if custom else '-p'}) {prompt}")
    bgr = np.frombuffer(parts[1], np.uint8, h * w * c).reshape(h, w, c)
    Image.fromarray(np.ascontiguousarray(bgr[:, :, 2::-1])).save(a.frame_file, compress_level=0)
    strict = any(k in prompt for k in ("[일반]", "[요약]", "[상세]"))
    log("[mode] " + ("strict: [일반]/[요약]/[상세] question, known tags only" if strict else "free: any tag is spoken"))
    msg = [dict(role="user", content=[dict(type="image", image=a.frame_file), dict(type="text", text=prompt)])]
    parser = Parser(pub, strict)
    n_gen, quiet, t_first = 0, False, None
    stream = llm.generate_stream(msg, SamplingParams(temperature=0, top_k=1, top_p=1, max_tokens=a.max_tokens, reuse_context=True))
    try:
        for d in stream:
            if t_first is None:
                t_first = time.perf_counter()
            if recv_quiet(ctl):
                quiet = True
                break
            n_gen += len(d.token_ids)
            if d.text:
                parser.buf += d.text
                sys.stdout.write(d.text); sys.stdout.flush()
                if parser.update(False):
                    break
    finally:
        stream.close()
    if not quiet:
        parser.update(True)
    t_end = time.perf_counter()
    t_first = t_first or t_end
    ms_pre, ms_gen = (t_first - t_start) * 1e3, (t_end - t_first) * 1e3
    log(f"\n[timing] prefill(image+text) {ms_pre:.0f} ms | generation {n_gen} tok in {ms_gen:.0f} ms "
        f"({n_gen / (ms_gen / 1e3) if ms_gen > 0 else 0:.1f} tok/s) | total {ms_pre + ms_gen:.0f} ms")
    if quiet:
        dropped = 0
        while sub.poll(0):
            sub.recv_multipart(); dropped += 1
        if parser.sent > 0:
            pub.send(struct.pack("<f", 0.0) + b"@quiet")
        log(f"[quiet] generation stopped after {n_gen} token(s): {parser.sent} segment(s) sent, {dropped} queued question(s) dropped")
