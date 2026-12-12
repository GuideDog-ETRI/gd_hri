import csv, statistics
from pathlib import Path
with open('comparison.csv','w') as out:
    writer=csv.writer(out)
    writer.writerow(['model','mode','first_send_ms','p95_ms','total_ms','mean_tokens','messages','identical_to_before'])
    for model in ['v2','hybrid']:
        for mode in ['before','after']:
            folder=Path(mode)
            answers=(folder/(model+'.bin')).read_bytes().split(b'\0')[1:-1]
            assert len(answers)==100
            if mode=='before':
                baseline=answers
            rows=[r for r in csv.DictReader((folder/(model+'.csv')).open()) if int(r['index'])>=0]
            assert [int(r['index']) for r in rows]==list(range(100))
            def values(key):
                return [float(r[key]) for r in rows]
            sends=values('first_send_ms')
            assert min(sends)>0
            writer.writerow([model,mode,statistics.mean(sends),sorted(sends)[94],statistics.mean(values('total_ms')),statistics.mean(values('tokens')),sum(values('messages')),sum(a==b for a,b in zip(answers,baseline))])
print(Path('comparison.csv').read_text())
