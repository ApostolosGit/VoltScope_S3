#!/usr/bin/env python3
"""Decode PQE04LE, PQE07LE and PQZ08LE; verify inner CRC before CSV export."""
import argparse, csv, json, struct, zlib, io
from datetime import datetime, timezone
from pathlib import Path
HEADER=struct.Struct('<8sIIIIQII')
REC=struct.Struct('<BBBBIII')
KINDS={1:'GAP',2:'SAG',3:'SWELL',4:'RMS_LOSS'}
REASONS={1:'COMPLETE',2:'INPUT_END',3:'ABORTED'}
def signed(v): return v-65536 if v>=32768 else v
MAX_EXPANDED=32*1024*1024
def unpack_block(data,expected):
    out=bytearray(); i=0
    while i<len(data):
        t=data[i];i+=1;k=(t&127)+(1 if t<128 else 3)
        if len(out)+k>expected:raise ValueError('Block output overflow')
        if t<128:
            if i+k>len(data):raise ValueError('Truncated literal')
            out.extend(data[i:i+k]);i+=k
        else:
            if i+2>len(data):raise ValueError('Truncated match')
            d=data[i]|data[i+1]<<8;i+=2
            if not d or d>len(out):raise ValueError('Invalid backward distance')
            for _ in range(k):out.append(out[-d])
    if len(out)!=expected:raise ValueError('Block length mismatch')
    return out
def unwrap(data):
    if not data.startswith(b'PQZ08LE\0'):return data,'UNPACKED_LEGACY'
    out=bytearray();i=8
    while i+4<=len(data):
        raw,packed=struct.unpack_from('<HH',data,i);i+=4
        if raw==0:
            if packed or i!=len(data):raise ValueError('Invalid wrapper terminator')
            return bytes(out),'PACKED_COMPLETE'
        if raw>2048 or packed>=raw:raise ValueError('Invalid block lengths')
        n=packed or raw
        if len(out)+raw>MAX_EXPANDED:raise ValueError('Expanded archive exceeds 32 MiB')
        if i+n>len(data):break
        b=data[i:i+n];i+=n;out.extend(unpack_block(b,raw) if packed else b)
    return bytes(out),'PACKED_PARTIAL'
def load(src):
    if src.stat().st_size>16*1024*1024:raise ValueError('File exceeds 16 MiB')
    data=src.read_bytes()
    inner,wrapper=unwrap(data)
    return inner,wrapper,len(data)
def verify_bytes(data):
    if len(data)<HEADER.size: raise ValueError('Incomplete header')
    magic,fs,first,count,trigger,origin,flags,reserved=HEADER.unpack_from(data)
    checked=magic==b'PQE07LE\0'
    if magic not in (b'PQE04LE\0',b'PQE07LE\0') or checked!=bool(flags&8) or fs!=10000 or count>1200000 or first+count!=trigger: raise ValueError('Invalid header')
    if not checked: return 'LEGACY_NO_CRC'
    start=HEADER.size+count*4
    for at in range(start,len(data)-REC.size+1,REC.size):
        kind=data[at]
        if kind==4:
            if at+REC.size!=len(data): raise ValueError('CRC archive has trailing data')
            if (zlib.crc32(data[:at+12])&0xffffffff)!=struct.unpack_from('<I',data,at+12)[0]: raise ValueError('CRC32 mismatch')
            return 'CRC_OK'
        if kind not in (1,2,3): raise ValueError('Unknown record type')
    return 'CRC_UNVERIFIED_PARTIAL'
def verify(src):
    data,wrapper,_=load(src)
    integrity=verify_bytes(data)
    if wrapper=='PACKED_COMPLETE' and integrity!='CRC_OK':raise ValueError('Complete wrapper lacks verified PQE07 footer')
    return integrity
def decode(src,out):
    data,wrapper,stored=load(src)
    integrity=verify_bytes(data)
    if wrapper=='PACKED_COMPLETE' and integrity!='CRC_OK':raise ValueError('Complete wrapper lacks verified PQE07 footer')
    out.mkdir(parents=True,exist_ok=True)
    with io.BytesIO(data) as f:
        h=f.read(HEADER.size)
        if len(h)!=HEADER.size: raise ValueError('Incomplete header')
        magic,fs,first,count,trigger,origin,flags,reserved=HEADER.unpack(h)
        if magic not in (b'PQE04LE\0',b'PQE07LE\0') or fs!=10000 or count>1200000 or first+count!=trigger: raise ValueError('Invalid header')
        meta=dict(fs=fs,first=first,pre_pairs_expected=count,pre_pairs_read=0,trigger=trigger,origin_us=origin,source='REPLAY' if flags&1 else 'SIMULATION',status='PARTIAL_NO_FOOTER',raw_post_pairs=0,rms_rows=0,events=0)
        meta.update(integrity=integrity, wrapper=wrapper, stored_bytes=stored, expanded_bytes=len(data), finalized_name=src.suffix.lower()=='.pqe' and wrapper!='PACKED_PARTIAL')
        clock_bits=flags&6
        valid_clock=1577836800<=reserved<=4102444799 and clock_bits in (2,4)
        meta.update(processing_utc=datetime.fromtimestamp(reserved,timezone.utc).isoformat() if valid_clock else None, clock_source={2:'BROWSER',4:'NTP'}[clock_bits] if valid_clock else 'UNKNOWN')
        dt=100
        def stamp(i): return origin+i*dt
        with (out/'waveform.csv').open('w',newline='') as wf,(out/'rms.csv').open('w',newline='') as rf,(out/'events.csv').open('w',newline='') as ef:
            w,r,e=map(csv.writer,(wf,rf,ef));w.writerow(['time_us','relative_trigger_us','ch1_V','ch2_V']);r.writerow(['window_end_us','ch1_rms_V','ch2_rms_V','ch1_state','ch2_state','ch1_gap','ch2_gap']);e.writerow(['channel','kind','status','start_us','end_or_last_us','duration_or_min_us','extreme_rms_V'])
            for i in range(count):
                b=f.read(4)
                if len(b)!=4:break
                a,c=struct.unpack('<hh',b);idx=first+i;w.writerow([stamp(idx),(idx-trigger)*dt,a/10,c/10]);meta['pre_pairs_read']+=1
            if meta['pre_pairs_read']==count:
                while True:
                    b=f.read(REC.size)
                    if len(b)!=REC.size:break
                    t,ch,k,fl,idx,arg,val=REC.unpack(b)
                    if t==1:
                        r.writerow([stamp(idx),(arg&65535)/10,(arg>>16)/10,KINDS.get(ch,'NORMAL'),KINDS.get(k,'NORMAL'),fl&1,(fl>>1)&1]);meta['rms_rows']+=1
                    elif t==2:
                        w.writerow([stamp(idx),(idx-trigger)*dt,signed(arg&65535)/10,signed(arg>>16)/10]);meta['raw_post_pairs']+=1
                    elif t==3:
                        if arg<idx: raise ValueError('Invalid event indices')
                        e.writerow([ch,KINDS.get(k,'UNKNOWN'),'OPEN' if fl&1 else 'CLOSED',stamp(idx),stamp(arg),(arg-idx)*dt,'' if k==1 else val/10]);meta['events']+=1
                    elif t==4:
                        meta.update(status=REASONS.get(fl,'UNKNOWN'),end_frame=idx,quiet_since=arg)
                        if magic==b'PQE07LE\0': meta['crc32']='%08x'%val
                        else: meta['dropped_event_records']=val
                        if f.read(1):meta['status']='INVALID_TRAILING_DATA'
                        break
                    else: raise ValueError(f'Unknown record type {t}')
        (out/'metadata.json').write_text(json.dumps(meta,indent=2)+'\n')
        return meta
if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('file',type=Path);p.add_argument('--out',type=Path,default=Path('decoded'));a=p.parse_args();print(json.dumps(decode(a.file,a.out),indent=2))
