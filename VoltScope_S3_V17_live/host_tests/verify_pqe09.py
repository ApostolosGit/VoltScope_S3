import struct,zlib,sys,json
path=sys.argv[1] if len(sys.argv)>1 else '/tmp/e0001.pqe'
b=open(path,'rb').read()
assert b[:8]==b'PQZ09LE\0','wrapper magic'
i=8;out=bytearray();complete=False
while i+4<=len(b):
    raw,packed=struct.unpack_from('<HH',b,i);i+=4
    if raw==0: assert packed==0 and i==len(b); complete=True; break
    n=packed or raw;blk=b[i:i+n];i+=n
    if not packed: out+=blk;continue
    p=0;o=bytearray()
    while p<n:
        t=blk[p];p+=1;k=(t&127)+(1 if t<128 else 3)
        if t<128:o+=blk[p:p+k];p+=k
        else:
            d=blk[p]|blk[p+1]<<8;p+=2;assert 0<d<=len(o)
            for _ in range(k):o.append(o[-d])
    assert len(o)==raw;out+=o
d=bytes(out)
magic=d[:8];fs,flags=struct.unpack_from('<II',d,8);first,count,trigger,origin,rev=struct.unpack_from('<QQQQQ',d,16)
g1,o1,g2,o2=struct.unpack_from('<dddd',d,56);reserved,schema=struct.unpack_from('<II',d,88)
print('wrapper complete',complete,'| magic',magic,'| flags',bin(flags),'| first',first,'count',count,'trigger',trigger,'origin',origin)
print('cal fields: rev',rev,'gains/offsets',(g1,o1,g2,o2),'schema',schema)
# Ίδιοι έλεγχοι με τον parser του web UI (parsePQE)
replay=bool(flags&1); nonIdentity=(g1!=1 or o1!=0 or g2!=1 or o2!=0)
assert magic==b'PQE09LE\0' and fs==10000 and flags&8 and first+count==trigger and schema==1
assert replay==(rev>0) and not(not replay and nonIdentity) and bool(flags&64)==(replay and nonIdentity)
print('UI header validation: OK  | LIVE flag:',bool(flags&32),'| REPLAY:',replay)
at=96+count*4
pre=struct.unpack_from('<%dh'%(count*2),d,96)
print('pre-history pairs',count,'invalid sentinels',sum(1 for k in range(0,len(pre),2) if pre[k]==-32768))
names={1:'GAP',2:'SAG',3:'SWELL',4:'RMS_LOSS',5:'DISC'};ev=[];rms=raw=0;ok=False
while at+32<=len(d):
    t,ch,kind,fl,res=struct.unpack_from('<BBBBI',d,at);idx,arg,val=struct.unpack_from('<QQQ',d,at+8)
    assert res==0
    if t==1:rms+=1
    elif t==2:raw+=1
    elif t==3:ev.append((ch,names.get(kind,kind),'OPEN' if fl&1 else 'CLOSED',idx,arg))
    elif t==4:
        crc=zlib.crc32(d[:at+24])&0xffffffff
        print('END reason',{1:'COMPLETE',2:'INPUT_END',3:'ABORTED'}[fl],'CRC stored',hex(val),'computed',hex(crc),'OK' if crc==val else 'MISMATCH','trailing',len(d)-(at+32))
        assert crc==val and at+32==len(d);ok=True;break
    at+=32
assert ok
print('RMS records',rms,'RAW records',raw)
for e in ev:print('  EVENT ch%d %-8s %-6s start=%d end=%d dur=%.1f ms'%(e[0],e[1],e[2],e[3]-trigger,e[4]-trigger,(e[4]-e[3])/10))
gaps=[e for e in ev if e[1]=='GAP' and e[0]==2];disc=[e for e in ev if e[1]=='DISC']
tot=sum(e[4]-e[3] for e in gaps)/10
print('CH2 GAP total %.1f ms (expected ~3000)  DISC %s ms'%(tot,[ (e[4]-e[3])/10 for e in disc]))
assert abs(tot-3000)<20 and disc and (disc[0][4]-disc[0][3])==600
print('ARCHIVE PQE09 VERIFIED')
