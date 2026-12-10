#!/usr/bin/env python3
"""Host-only validation. Temporary fixtures; no connection to an ESP32."""
import os, subprocess, sys, tempfile, struct
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'tools'))
from archive_decode import load, verify, decode, unwrap

def main():
    with tempfile.TemporaryDirectory() as tmp:
        work=Path(tmp)
        for name in ('system_test','reliability_test','compression_test'):
            exe=work/name
            subprocess.run([os.environ.get('CXX','g++'),'-std=c++17','-O2','-pthread','-I'+str(ROOT),str(ROOT/'tests'/f'{name}.cpp'),'-o',str(exe)],check=True)
            subprocess.run([str(exe)],cwd=work,check=True)
        for name in ('ideal','noisy'):
            f=work/(name+'.pqe');data,wrapper,_=load(f)
            assert data==(work/(name+'_raw.pqe')).read_bytes() and wrapper=='PACKED_COMPLETE' and verify(f)=='CRC_OK'
            m=decode(f,work/name);assert m['integrity']=='CRC_OK' and m['wrapper']=='PACKED_COMPLETE'
            q=work/'cut.part';q.write_bytes(f.read_bytes()[:-4]);assert load(q)[1]=='PACKED_PARTIAL'
            print('PASS Python roundtrip',name)
        for b in (b'PQZ08LE\0'+struct.pack('<HH',8,3)+bytes([133,0,0]), b'PQZ08LE\0'+struct.pack('<HH',2049,0),b'PQZ08LE\0'+bytes(4)+b'x'):
            try:unwrap(b)
            except ValueError:pass
            else:raise AssertionError('bad wrapper accepted')
        print('PASS malformed wrapper rejection')
if __name__=='__main__':main()
