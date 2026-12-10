import sys
from pathlib import Path
from tempfile import TemporaryDirectory
from collections import deque
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
from history_export import export_history

def run(bad=False):
    n=10003
    meta=f'# HISTORY capacity=1200000 count={n} first=42 next={42+n} frozen=1 bytes=4800000 origin_us=1000'
    q=deque()
    def send(s):
        if s=='p': q.append(meta);return
        _,off,count=s.split();off,count=int(off),int(count)
        q.extend([meta,'time_us,ch1_V,ch2_V'])
        for i in range(count):
            t=1000+(42+off+i)*100
            if bad and off==10000 and i==1:t+=100
            q.append(f'{t},1.0,-2.0')
        q.append('# END_HISTORY')
    with TemporaryDirectory() as d:
        f=Path(d)/'history.csv'
        if bad:
            try:export_history(send,q.popleft,f)
            except RuntimeError:pass
            else:raise AssertionError('missing timestamp not rejected')
            assert not f.exists() and Path(str(f)+'.partial').exists()
        else:
            m=export_history(send,q.popleft,f)
            assert m['count']==n and len(f.read_text().splitlines())==n+1 and not q
run();run(True)
print('PASS chunk export and rejection of missing/out-of-order samples (mock serial)')
