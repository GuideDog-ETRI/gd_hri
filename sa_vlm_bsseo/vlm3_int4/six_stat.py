#!/usr/bin/env python3
"""Per-format speed and quality table for bench result files, against FP16 reference answers of the original model.
  six_stat.py <dir> <prefix> <ref.jsonl> <config> [<config> ...]      e.g.  six_stat.py . s_ refnl_v3.jsonl v3_llama v3_q8 v3_int4
Quality = agreement with the reference for the same frame and question (it is not a ground-truth score)."""
import json, re, sys, statistics as st
D, PRE, REF = sys.argv[1:4]; names = sys.argv[4:]
KNOWN = {"dest_desc", "left_desc", "right_desc", "path_desc", "recommend"}
ref = {(x["mode"], x["frame"]): x["text"] for x in map(json.loads, open(f"{D}/{REF}"))}
def p95(v): v = sorted(v); return v[int(round(0.95 * (len(v) - 1)))]
def norm(s): return None if s is None else re.sub(r"(\d)\s*m(?![a-zA-Z])", r"\1미터", s).replace(" ", "")
def walk(s):
    if "불가" in s: return "불가"
    if "주의" in s or "어렵" in s: return "주의"
    return "가능" if "가능" in s else "기타"
def ref_parts(a):
    a = re.sub(r"<path_array>.*", "", a, flags=re.S)
    tags = re.findall(r"<(\w+)>(.*?)</\s*\1>", a, re.S)
    if tags: return [(t, v.strip()) for t, v in tags]
    return [("plain", s.strip()) for s in re.split(r"(?<=[.!?])\s+", a.strip()) if s.strip()]
def eng_parts(x):   # what was parsed for speech, in order, with its tag
    return [(m.group(1) if m.group(1) != "plain" else "plain", m.group(2)) for m in
            re.finditer(r'\[parse\] <?(\w+)>? -> "(.*?)" \(rate', x["log"])]
def text_of(parts): return " ".join(v for _, v in parts)
def clock(s): return re.findall(r"(\d+)시 방향|(정면)", s)
def dist(s): return re.findall(r"(\d+(?:\.\d+)?)\s*(?:미터|m)", s)
def answer_raw(log):
    m = re.search(r"\[mode\][^\n]*\n(.*?)\n\[timing\]", log, re.S); t = m.group(1) if m else log
    t = re.sub(r"\[\d\d:\d\d:[^\n]*\n?", "", t); t = re.sub(r"\d{4}-\d\d-\d\d \d\d:[^\n]*", "", t)
    return "\n".join(l for l in t.split("\n") if not l.startswith(("[parse]", "[pub]", "[stop]", "encoding", "image ", "decoding")))
def bad(log):
    a = answer_raw(log)
    return bool(set(re.findall(r"</?\s*([A-Za-z_]\w*)", a)) - KNOWN) or bool(re.search(r"[\u4e00-\u9fff]", a))
rows = {}
for n in names:
    R = [json.loads(l) for l in open(f"{D}/{PRE}{n}.jsonl")]
    for m in ("brief", "general", "detail"):
        r = [x for x in R if x["mode"] == m and x["segments"]]
        rq = [x for x in r if (m, x["frame"]) in ref]; q_n = len(rq)
        tm = [re.search(r"prefill\(image\+text\) (\d+) ms \| generation (\d+) tok in (\d+) ms", x["log"]) for x in r]
        q = dict(n=len(r), first=st.mean(x["segments"][0]["t"] for x in r), p95=p95([x["segments"][0]["t"] for x in r]),
                 done=st.mean(x["done"] for x in r), tok=st.mean(int(t[2]) for t in tm), mspt=st.mean(int(t[3]) / int(t[2]) for t in tm),
                 pre=st.mean(int(t[1]) for t in tm), nq=q_n, xml=0, typ=0, walk=0, rec=0, exact=0, clock=0, dist=0, bad=0, refxml=0)
        q['xml_all'] = sum(any(t == 'dest_desc' for t, _ in eng_parts(x)) for x in r); q['bad_all'] = sum(bad(x['log']) for x in r)
        for x in rq:
            rp, ep = ref_parts(ref[(m, x["frame"])]), eng_parts(x)
            rx, ex = rp[0][0] != "plain", any(t == "dest_desc" for t, _ in ep)
            q["refxml"] += rx; q["xml"] += ex; q["typ"] += rx == ex
            rrec = dict(rp).get("recommend", text_of(rp)); erec = dict(ep).get("recommend", text_of(ep))
            q["walk"] += walk(rrec) == walk(erec); q["rec"] += norm(rrec) == norm(erec)
            q["exact"] += norm(text_of(rp)) == norm(text_of(ep))
            q["clock"] += clock(text_of(rp)) == clock(text_of(ep)); q["dist"] += dist(text_of(rp)) == dist(text_of(ep))
            q["bad"] += bad(x["log"])
        rows[(n, m)] = q
LAB = [("nq", "기준 답이 있는 건수", "{}"), ("xml_all", "태그 5개 답(전체 100건 중)", "{}"), ("bad_all", "형식 깨짐(전체 100건 중)", "{}"), ("first", "첫 문장 전송 평균(초)", "{:.3f}"), ("p95", "첫 문장 95%(초)", "{:.3f}"), ("done", "답변 전체(초)", "{:.2f}"), ("tok", "답변 길이(토큰)", "{:.1f}"),
       ("mspt", "토큰당(ms)", "{:.1f}"), ("pre", "첫 토큰까지(ms)", "{:.0f}"), ("xml", "태그 5개 답 건수", "{}"), ("typ", "양식 일치", "{}"), ("walk", "보행 판단 일치", "{}"),
       ("rec", "권고(요약은 전체) 문장 일치", "{}"), ("exact", "답 전체 일치", "{}"), ("clock", "방향 표현 일치", "{}"), ("dist", "거리 표현 일치", "{}"), ("bad", "형식 깨짐", "{}")]
for m, title in (("brief", "요약"), ("general", "일반"), ("detail", "상세")):
    print(f"\n## {title} (기준 {REF}: 기준 답 {rows[(names[0], m)]['nq']}건 중 태그 답 {rows[(names[0], m)]['refxml']}건)")
    print("| 항목 | " + " | ".join(names) + " |"); print("|---|" + "---|" * len(names))
    for k, lab, f in LAB: print(f"| {lab} | " + " | ".join(f.format(rows[(n, m)][k]) for n in names) + " |")
json.dump({f"{n}/{m}": v for (n, m), v in rows.items()}, open(f"{D}/{PRE}stat_{REF.replace('.jsonl','')}.json", "w"), ensure_ascii=False, indent=1)
