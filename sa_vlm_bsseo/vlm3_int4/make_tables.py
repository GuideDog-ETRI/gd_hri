#!/usr/bin/env python3
"""Markdown sections (model -> format) from six_stat.py results: GDH question, example answer of the original,
one-line Q8/INT4 difference, speed table, and a separate provisional quality table (TO).
  make_tables.py <dir> > tables.md      (needs s_stat_refnl_<model>.json and refnl_<model>.json in <dir>)"""
import json, re, sys, os
D = sys.argv[1]; EX = 40
MODELS = [("v2", "v2", "1. v2 (토르 탑재 이전 모델)"), ("v3", "v3", "2. v3-e6 (토르 탑재 현재 모델)"), ("e10", "e10", "3. v3-e10 (같은 학습의 다른 체크포인트, 토르 미탑재)")]
FMT = [("brief", "요약", "보행 가능해", "\\n[요약] 이미지를 분석하여 목표 위치 ({goal_x}, {goal_y})를 기반으로 시각 장애인을 위한 간단한 도보 안내를 제공해 주세요."),
       ("general", "일반", "지금 상황 어때", "\\n[일반] 이미지를 분석하여 목표 위치 ({goal_x}, {goal_y})를 기반으로 시각 장애인을 위한 간단한 도보 안내를 제공해 주세요."),
       ("detail", "상세", "상황 자세히 알려줘", "\\n[상세] 이미지를 분석하여 목표 위치 ({goal_x}, {goal_y})를 기반으로 장애물의 방향과 위치 정보를 포함한 시각 장애인을 위한 간단한 도보 안내를 제공해 주세요.")]
COLS = [("llama", "llama.cpp Q4 (토르 탑재 방식)"), ("q8", "Edge-LLM Q8"), ("int4", "Edge-LLM INT4")]
def best(vals, low=True):
    b = min(vals) if low else max(vals); return [v == b for v in vals]
def row(label, vals, fmt, low=True, mark=True):
    bs = best(vals, low) if mark and len(set(vals)) > 1 else [False] * len(vals)
    return f"| {label} | " + " | ".join(("**" + fmt.format(v) + "**") if b else fmt.format(v) for v, b in zip(vals, bs)) + " |"
def example(text):
    text = re.sub(r"<path_array>.*", "", text, flags=re.S)
    tags = re.findall(r"<(\w+)>(.*?)</\s*\1>", text, re.S)
    parts = [(f"`<{t}>` ", v.strip()) for t, v in tags] if tags else [("", s.strip()) for s in re.split(r"(?<=[.!?])\s+", text.strip()) if s.strip()]
    return "\n".join(f"{i + 1}. {t}{re.sub(r'(\d)m', r'\1미터', v)}" for i, (t, v) in enumerate(parts))
summary = []
for key, pre, title in MODELS:
    sf = f"{D}/s_stat_refnl_{key}.json"
    if not os.path.exists(sf): continue
    st = json.load(open(sf)); ref = {(x["mode"], x["frame"]): x["text"] for x in map(json.loads, open(f"{D}/refnl_{key}.jsonl"))}
    print(f"\n## {title}\n")
    for i, (m, kor, cmd, q) in enumerate(FMT):
        q3 = [st[f"{pre}_{c}/{m}"] for c, _ in COLS]
        print(f"### {title[0]}-{i + 1} {kor} 양식 — 음성 명령 \"{cmd}\"\n")
        print(f"**GDH 기본 질문**: `{q}`\n")
        print(f"**대표 답** (원본 FP16, 같은 영상):\n{example(ref[(m, EX)])}\n")
        print(f"**Q8과 INT4의 차이**: Q8은 입력 단계를 FP16, 답 생성 단계를 8비트로 계산하고 INT4는 두 단계 모두 4비트로 계산합니다. "
              f"이 양식에서 첫 토큰까지 Q8 {q3[1]['pre']:.0f} ms / INT4 {q3[2]['pre']:.0f} ms, 토큰당 Q8 {q3[1]['mspt']:.1f} ms / INT4 {q3[2]['mspt']:.1f} ms입니다.\n")
        print("**속도** (100건)\n\n| 항목 | " + " | ".join(n for _, n in COLS) + " |\n|---|---|---|---|")
        for k, lab, f in (("first", "첫 문장 전송, 평균(초)", "{:.3f}"), ("p95", "첫 문장, 95% 값(초)", "{:.3f}"), ("pre", "첫 토큰까지, 입력 단계(ms)", "{:.0f}"),
                          ("mspt", "토큰 하나 생성(ms)", "{:.1f}"), ("tok", "답변 길이(토큰)", "{:.1f}"), ("done", "답변 전체 시간(초)", "{:.2f}")):
            print(row(lab, [x[k] for x in q3], f, mark=k != "tok"))
        print(f"\n**품질 — TO (평가 DB 확보 후 재평가). 현재 100장에서 원본 FP16 답과 같은 건수**\n\n| 항목 | " + " | ".join(n for _, n in COLS) + " |\n|---|---|---|---|")
        for k, lab in (("typ", "답변 양식"), ("walk", "보행 판단"), ("rec", "권고 문장" if m != "brief" and q3[0]["refxml"] else "답 전체 문장"), ("clock", "방향 표현"), ("dist", "거리 표현")):
            print(row(lab, [x[k] for x in q3], "{}", low=False))
        print(row("형식이 깨진 답", [x["bad_all"] for x in q3], "{}", low=True, mark=False) + "\n")
    for c, n in COLS:
        s3 = [st[f"{pre}_{c}/{m}"] for m in ("brief", "general", "detail")]
        summary.append((title.split("(")[0][3:].strip(), n, [x["first"] for x in s3], sum(x["first"] for x in s3) / 3, sum(x["done"] for x in s3) / 3,
                        sum(x["walk"] for x in s3), sum(x["rec"] for x in s3), sum(x["bad_all"] for x in s3)))
print("\n## 종합표\n\n| 모델 | 방식 | 첫 문장: 요약 | 일반 | 상세 | 평균 | 답변 전체 | 보행 판단 일치(TO, 300건 중) | 문장 일치(TO, 300건 중) | 형식 깨짐 |\n|---|---|---|---|---|---|---|---|---|---|")
for mdl, n, f3, fa, da, w, r, b in summary:
    print(f"| {mdl} | {n} | {f3[0]:.3f} | {f3[1]:.3f} | {f3[2]:.3f} | {fa:.3f} | {da:.2f} | {w} | {r} | {b} |")
