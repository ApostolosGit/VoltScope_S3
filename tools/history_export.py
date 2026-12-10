"""Export V0.3 PSRAM history on an existing, open serial session."""
import csv
from pathlib import Path


def export_history(send, read, output):
    def metadata(line):
        if not line.startswith('# HISTORY '):
            raise RuntimeError('Expected history metadata, got '+line)
        return dict((key,int(value)) for key,value in (item.split('=',1) for item in line.split()[2:]))
    send('p')
    meta=metadata(read())
    if not meta['capacity']:
        raise RuntimeError('PSRAM unavailable')
    if not (0 <= meta['count'] <= meta['capacity'] and meta['next']-meta['first']==meta['count']):
        raise RuntimeError('Invalid history indices')
    output=Path(output)
    partial=output.with_suffix(output.suffix+'.partial')
    with partial.open('w',newline='',encoding='utf-8') as f:
        writer=csv.writer(f)
        writer.writerow(['time_us','ch1_V','ch2_V'])
        for offset in range(0,meta['count'],10000):
            n=min(10000,meta['count']-offset)
            send(f'w {offset} {n}')
            if metadata(read())!=meta: raise RuntimeError('History changed during export')
            if read()!='time_us,ch1_V,ch2_V': raise RuntimeError('Missing CSV header')
            for i in range(n):
                row=next(csv.reader([read()]))
                expected=meta['origin_us']+(meta['first']+offset+i)*100
                if len(row)!=3 or int(row[0])!=expected: raise RuntimeError('History sample missing or out of order')
                writer.writerow(row)
            if read()!='# END_HISTORY': raise RuntimeError('Missing chunk terminator')
            print(f'History: {offset+n}/{meta["count"]}',flush=True)
    partial.replace(output)
    output.with_suffix(output.suffix+'.meta.txt').write_text(str(meta)+'\n',encoding='utf-8')
    return meta
