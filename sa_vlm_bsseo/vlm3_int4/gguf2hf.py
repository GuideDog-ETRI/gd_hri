#!/usr/bin/env python3
"""Rebuild a Hugging Face Qwen2.5-VL checkpoint from a llama.cpp language-model GGUF.

  gguf2hf.py <lm.gguf> <reference_ckpt_dir> <out_dir>      write the checkpoint
  gguf2hf.py <lm.gguf> <reference_ckpt_dir> --verify       only compare the GGUF with the reference weights

Language weights come from the GGUF (de-quantized to FP16). The vision tower (visual.*) and the tokenizer /
config files come from the reference checkpoint; use this only when the vision GGUF (mmproj) of both models
is byte-identical. --verify is meant for a model whose original AND GGUF both exist (v2): it proves the name
mapping and shows the quantization error. Inputs are only read."""
import json, re, shutil, sys
from pathlib import Path
import numpy as np
import torch
import gguf
from gguf import quants
from safetensors import safe_open
from safetensors.torch import save_file

src, ref = sys.argv[1], Path(sys.argv[2])
verify = sys.argv[3] == "--verify"
out = None if verify else Path(sys.argv[3])
BLK = {"attn_q": "self_attn.q_proj", "attn_k": "self_attn.k_proj", "attn_v": "self_attn.v_proj", "attn_output": "self_attn.o_proj",
       "ffn_gate": "mlp.gate_proj", "ffn_up": "mlp.up_proj", "ffn_down": "mlp.down_proj",
       "attn_norm": "input_layernorm", "ffn_norm": "post_attention_layernorm"}
TOP = {"token_embd.weight": "model.embed_tokens.weight", "output_norm.weight": "model.norm.weight", "output.weight": "lm_head.weight"}


def hf_name(n):
    if n in TOP:
        return TOP[n]
    m = re.fullmatch(r"blk\.(\d+)\.([a-z_]+)\.(weight|bias)", n)
    return f"model.layers.{m.group(1)}.{BLK[m.group(2)]}.{m.group(3)}"


wmap = json.loads((ref / "model.safetensors.index.json").read_text())["weight_map"]
handles = {}


def ref_tensor(k):
    f = wmap[k]
    if f not in handles:
        handles[f] = safe_open(ref / f, "pt")
    return handles[f].get_tensor(k)


reader = gguf.GGUFReader(src)
names = {hf_name(t.name) for t in reader.tensors}
lm_ref = {k for k in wmap if not k.startswith("visual.")}
assert names == lm_ref, (sorted(names - lm_ref)[:5], sorted(lm_ref - names)[:5])
print(f"{len(names)} language tensors, names match the reference", flush=True)

shard, size, n_shard, index, worst = {}, 0, 0, {}, []


def put(k, t):
    global shard, size, n_shard
    shard[k] = t.contiguous(); size += t.numel() * t.element_size()
    if size >= 4 * 2**30:
        flush()


def flush():
    global shard, size, n_shard
    if shard:
        name = f"model-{n_shard:05d}.safetensors"
        save_file(shard, out / name, metadata={"format": "pt"})
        index.update({k: name for k in shard})
        shard, size, n_shard = {}, 0, n_shard + 1


if out:
    out.mkdir(parents=True, exist_ok=False)
    for f in ref.iterdir():
        if f.is_file() and not f.name.startswith("model"):
            shutil.copy2(f, out / f.name)

for i, t in enumerate(reader.tensors):
    k = hf_name(t.name)
    shape = [int(d) for d in reversed(t.shape)]
    w = quants.dequantize(np.asarray(t.data), t.tensor_type).astype(np.float32).reshape(shape)
    x = torch.from_numpy(w)
    if verify:
        r = ref_tensor(k).float()
        assert list(r.shape) == shape, (k, r.shape, shape)
        cos = torch.nn.functional.cosine_similarity(x.flatten(), r.flatten(), dim=0).item()
        rel = ((x - r).norm() / r.norm()).item()
        worst.append((cos, rel, k, t.tensor_type.name))
        if i % 40 == 0:
            print(f"  {k} {t.tensor_type.name} cos {cos:.6f} rel {rel:.4f}", flush=True)
    else:
        put(k, x.to(torch.float16))
        if i % 40 == 0:
            print(f"  {i}/{len(reader.tensors)} {k}", flush=True)

if verify:
    worst.sort()
    for kind in ("F32", "Q6_K", "Q4_K"):
        v = [w for w in worst if w[3] == kind]
        print(f"{kind}: n={len(v)} min cos {min(w[0] for w in v):.6f} max rel err {max(w[1] for w in v):.4f}")
    print("worst:", worst[:3])
    ok = worst[0][0] > 0.99
    print("VERIFY_OK" if ok else "VERIFY_FAILED", flush=True)
    sys.exit(0 if ok else 1)

for k in sorted(wmap):
    if k.startswith("visual."):
        put(k, ref_tensor(k).to(torch.float16))
flush()
(out / "model.safetensors.index.json").write_text(json.dumps({"metadata": {"format": "pt"}, "weight_map": index}, indent=1))
print(f"WROTE {len(index)} tensors -> {out}", flush=True)
