#!/usr/bin/env python3
"""Download a persisted V0.4 archive over USB and optionally decode it."""
import argparse,time
from pathlib import Path
from archive_decode import decode

def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('port');p.add_argument('id',type=int);p.add_argument('--out',type=Path,default=Path('archive_output'));a=p.parse_args()
    if not 1<=a.id<=9999:p.error('id 1..9999')
    import serial
    a.out.mkdir(parents=True,exist_ok=True)
    with serial.Serial(a.port,115200,timeout=120,write_timeout=30) as s:
        time.sleep(2);s.reset_input_buffer()
        def send(x):s.write((x+'\n').encode('ascii'))
        def line():
            b=s.readline()
            if not b.endswith(b'\n'):raise TimeoutError('Incomplete device response')
            x=b.decode('ascii').strip()
            if x.startswith('ERR'):raise RuntimeError(x)
            return x
        send('l');found=None
        while True:
            x=line()
            if x=='# END_FILES':break
            if ',' not in x:continue
            name,size=x.rsplit(',',1);name=name.rsplit('/',1)[-1]
            if name in (f'e{a.id:04d}.pqe',f'e{a.id:04d}.part'):found=(name,int(size))
        if not found:raise FileNotFoundError(f'Archive {a.id}')
        name,size=found;dst=a.out/name;tmp=dst.with_suffix(dst.suffix+'.downloading')
        with tmp.open('wb') as f:
            off=0
            while off<size:
                n=min(2048,size-off);send(f'd {a.id} {off} {n}');head=line()
                if head!=f'DATA {off} {n}':raise ValueError(f'Unexpected header: {head}')
                b=s.read(n)
                if len(b)!=n or s.readline().strip():raise IOError('Truncated or malformed block')
                f.write(b);off+=n
                if off%262144==0:print(f'{off}/{size}',flush=True)
        tmp.replace(dst)
    print('Saved',dst);print(decode(dst,a.out))
if __name__=='__main__':main()
