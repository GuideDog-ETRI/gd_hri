import json,sys,statistics as st,re,os
D=sys.argv[1]
def p95(v): v=sorted(v); return v[int(round(0.95*(len(v)-1)))]
names=[n for n in ["v2_llama","v2_q8","v2_int4","e6_llama","e6_q8","e6_int4"] if os.path.exists(f"{D}/m_{n}.jsonl")]
R={n:[json.loads(l) for l in open(f"{D}/m_{n}.jsonl")] for n in names}
print("config      mode     n  first_mean first_p50 first_p95  done_mean  tok  xml  firstseg_chars")
for n in names:
    for mode in ["general","detail","brief","ALL"]:
        r=[x for x in R[n] if (mode=="ALL" or x["mode"]==mode)]
        ok=[x for x in r if x["done"] and x["segments"]]
        f=[x["segments"][0]["t"] for x in ok]; d=[x["done"] for x in ok]
        tok=[int(re.search(r"generation (\d+) tok",x["log"])[1]) for x in ok]
        xml=sum("<dest_desc>" in x["log"] for x in ok)
        ch=st.mean(len(x["segments"][0]["text"]) for x in ok)
        print(f"{n:10s} {mode:8s} {len(ok):3d}  {st.mean(f):.3f}     {st.median(f):.3f}     {p95(f):.3f}     {st.mean(d):.3f}   {st.mean(tok):5.1f} {xml:3d}  {ch:.0f}")
