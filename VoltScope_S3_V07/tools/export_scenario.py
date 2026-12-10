#!/usr/bin/env python3
"""Run V0.3 synthetic test on S3 and export history in the same USB session."""
import argparse
import time
from pathlib import Path
from history_export import export_history

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('port');p.add_argument('--scenario', choices=['6','7'],default='6')
    p.add_argument('--out',type=Path,default=Path('history.csv'))
    a=p.parse_args()
    import serial
    with serial.Serial(a.port,115200,timeout=60,write_timeout=15) as s:
        time.sleep(2);s.reset_input_buffer()
        def send(cmd): s.write((cmd+'\n').encode('ascii'))
        def read():
            line=s.readline()
            if not line or not line.endswith(b'\n'): raise TimeoutError('Incomplete device response')
            return line.decode('utf-8').strip()
        send(a.scenario)
        while True:
            line=read()
            if line.startswith('ERR'): raise RuntimeError(line)
            if line.startswith('# HISTORY '): break
            if line: print(line)
        a.out.parent.mkdir(parents=True,exist_ok=True)
        meta=export_history(send,read,a.out)
        print('Saved',a.out,meta)
if __name__=='__main__':main()
