import os,csv,sys,time,re
from pathlib import Path
from loop import transmit
from tensorrt_edgellm.server import LLM,SamplingParams
from tensorrt_edgellm.server.config import ContextCacheConfig
p=Path(sys.argv[1]);root=Path.cwd(); prompt=(p/'prompt.txt').read_text()
llm=LLM(model=str(root/'hybrid_checkpoint'),cache_dir=str(root/'results/hybrid/cache'),max_input_len=1024,max_kv_cache_capacity=2048,max_image_tokens=512,max_image_tokens_per_image=512,context_cache_config=ContextCacheConfig(enabled=True))
streaming = 'SENTENCE_STREAM' in os.environ
answers = (p/'hybrid.bin').open('wb')
with (p/'hybrid.csv').open('w',buffering=1) as f:
 w=csv.writer(f);w.writerow(['index','first_token_ms','total_ms','tokens','first_send_ms','messages','first_tag','sentence_ms'])
 for i in range(-1,100):
  msg=[dict(role='user',content=[dict(type='image',image=str(root/'results/images'/f'640_{max(0,i)}.png')),dict(type='text',text=prompt)])]
  seen=set();times=[];sent_tags=[];text='';metrics=[];tokens=0;first=None;sentence=-1;start=time.perf_counter()
  def elapsed():return (time.perf_counter()-start)*1000
  parts=[]
  offset=0
  stream=llm.generate_stream(msg,SamplingParams(temperature=0,top_k=1,top_p=1,max_tokens=512,reuse_context=True),on_metrics=metrics.append)
  for d in stream:
   if first is None and (d.token_ids or d.text):first=elapsed()
   tokens+=len(d.token_ids);text+=d.text or ''
   scan_start = offset
   for match in re.finditer(r'[가-힣][.!?]', text[offset:]):
    if sentence < 0:
     sentence = elapsed()
    if streaming:
     part = text[offset:scan_start + match.end()]
     times.append(transmit(part, elapsed))
     parts.append(part)
     offset += len(part)
  if text[offset:].strip():
   times.append(transmit(text[offset:], elapsed))
   parts.append(text[offset:])
  total=elapsed()
  assert times and ''.join(parts).rstrip()==text.rstrip()
  answers.write(text.encode()+bytes(1))
  sent_tags.append('sentence' if streaming else 'fallback')
  stream.close()
  assert first is not None and tokens>0,(i,first,tokens)
  w.writerow([i,first,total,tokens,times[0] if times else -1,len(times),sent_tags[0] if sent_tags else 'none',sentence])
