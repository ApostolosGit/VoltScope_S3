// Run from the repository root: node VoltScope_S3_V07/tests/browser_crc_test.js
const fs=require('node:fs'),assert=require('node:assert/strict');
const script=fs.readFileSync(require('node:path').join(__dirname,'../web_ui.h'),'utf8').split('<script>')[1].split('</script>')[0];
new Function(script);
const fn=script.slice(script.indexOf("function archiveClockInfo("),script.indexOf("async function clockStatus("))+script.slice(script.indexOf("function crc32("),script.indexOf("async function diagnostics("))+script.slice(script.indexOf("function parsePQE("),script.indexOf("function openFile("));
const {parse,crc}=new Function(fn+"\nreturn {parse:parsePQE,crc:crc32};")();
assert.equal(crc(new Uint8Array([49,50,51,52,53,54,55,56,57])),0xcbf43926);
const b=new ArrayBuffer(76),d=new DataView(b);new Uint8Array(b).set([80,81,69,48,55,76,69,0]);d.setUint32(8,10000,true);d.setUint32(16,1,true);d.setUint32(20,1,true);d.setUint32(32,8,true);d.setUint8(44,2);d.setUint32(48,1,true);d.setUint8(60,4);d.setUint8(63,1);d.setUint32(64,2,true);d.setUint32(72,crc(new Uint8Array(b,0,72)),true);
assert.equal(parse(b).integrity,"CRC_OK");assert.equal(parse(b.slice(0,60)).integrity,"CRC_UNVERIFIED_PARTIAL");
for(let i of [24,36,40,52,63,72]){let c=b.slice(0);new Uint8Array(c)[i]^=1;assert.throws(()=>parse(c));}
let legacy=b.slice(0);new Uint8Array(legacy)[4]=52;new DataView(legacy).setUint32(32,0,true);assert.equal(parse(legacy).integrity,"LEGACY_NO_CRC");
let trailing=new Uint8Array(77);trailing.set(new Uint8Array(b));assert.throws(()=>parse(trailing.buffer));
console.log("PASS syntax, canonical CRC, valid, partial, legacy, trailing, 6 corruptions");
