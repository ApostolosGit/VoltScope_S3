#!/usr/bin/env python3
"""Send previously recorded, uniformly sampled two-channel CSV to the S3 over USB."""
import argparse
import csv
from pathlib import Path
import time

HEADER = 'time_us,ch1_V,ch2_V'


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('port', help='Serial port, e.g. COM5 or /dev/ttyACM0')
    p.add_argument('input', type=Path, help='CSV with time_us,ch1_V,ch2_V')
    p.add_argument('--out', type=Path, default=Path('replay_output'))
    p.add_argument('--history', action='store_true', help='Export current PSRAM history (the archived prehistory is in the PQE file)')
    p.add_argument('--archive', action='store_true', help='Enable flash archive for this session')
    a = p.parse_args()
    try:
        import serial
    except ImportError:
        p.error('Install pyserial: python -m pip install pyserial')
    a.out.mkdir(parents=True, exist_ok=True)
    with a.input.open(encoding='utf-8-sig', newline='') as f, serial.Serial(a.port, 115200, timeout=120, write_timeout=30) as s:
        rows = csv.reader(f)
        if next(rows, None) != HEADER.split(','):
            raise SystemExit('Wrong CSV header: expected '+HEADER)
        time.sleep(2)
        s.reset_input_buffer()
        def send(command):
            b = (command+'\n').encode('ascii')
            if len(b)>128: raise ValueError('Line exceeds firmware input buffer')
            s.write(b)
        def read():
            b = s.readline()
            if not b or not b.endswith(b'\n'): raise TimeoutError('No complete serial response; import not verified')
            return b.decode('utf-8',errors='replace').strip()
        def expect(expected):
            response=read()
            # Ignore boot/comment chatter, never ignore an error or incorrect ACK.
            while not response or response.startswith('#') or response.startswith(('S3 Dual Channel','VoltScope S3')):
                response=read()
            if response!=expected: raise RuntimeError(f'Expected {expected!r}, got {response!r}')
        def collect(command, end, filename):
            send(command)
            result=[]
            while True:
                line=read()
                if line==end: break
                if line.startswith('ERR'): raise RuntimeError(line)
                result.append(line)
            # Keep metadata separate so the CSV is directly readable by spreadsheet tools.
            (a.out / filename).write_text('\n'.join(x for x in result if x and not x.startswith('#'))+'\n',encoding='utf-8')
            (a.out / (filename+'.meta.txt')).write_text('\n'.join(x for x in result if x.startswith('#'))+'\n',encoding='utf-8')
        if a.archive:
            send('a on')
            while True:
                response=read()
                if response.startswith('# ARCHIVE '):
                    if 'mounted=1' not in response: raise RuntimeError('Flash not mounted')
                    break
                if response.startswith('ERR'): raise RuntimeError(response)
        send('i'); expect('READY')
        send(HEADER); expect('HEADER_OK')
        n=0
        for row in rows:
            if len(row)!=3 or any(',' in x or '\n' in x or '\r' in x for x in row):
                raise ValueError(f'Invalid CSV data row {n+1}')
            send(','.join(row)); expect(f'OK {n+1}'); n+=1
            if n%1000==0: print(f'{n} samples accepted',flush=True)
        send('x'); expect('DONE')
        collect('e','# END_EVENTS','events.csv')
        collect('c','# END_TRACE','waveform.csv')
        if a.history:
            from history_export import export_history
            export_history(send,read,a.out / 'history.csv')
        print(f'{n} frames accepted; outputs: {a.out.resolve()}')

if __name__=='__main__': main()
