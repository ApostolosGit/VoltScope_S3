from pathlib import Path
import tempfile,sys
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
from archive_decode import decode,verify
p=Path(sys.argv[1] if len(sys.argv)>1 else 'fixture.pqe'); data=p.read_bytes()
assert verify(p)=='CRC_OK'
with tempfile.TemporaryDirectory() as d:
 d=Path(d);assert decode(p,d/'decoded')['integrity']=='CRC_OK'
 q=d/'f.part';q.write_bytes(data[:-16]);assert verify(q)=='CRC_UNVERIFIED_PARTIAL';assert decode(q,d/'out')['integrity']=='CRC_UNVERIFIED_PARTIAL'
 def reject(b):
  q.write_bytes(b)
  try:verify(q)
  except ValueError:return
  raise AssertionError('Corruption accepted')
 for i in [24,36,40,52,len(data)-13,len(data)-1]:
  b=bytearray(data);b[i]^=1;reject(b)
 reject(data+b'\x00')
 b=bytearray(data);b[4]=ord('4');b[32]&=~8;q.write_bytes(b);assert verify(q)=='LEGACY_NO_CRC'
print('PASS Python decoder on actual C++ writer fixture, truncation, 6 corruptions, trailing, legacy')
