// Run after config_demo_test and async_test, from package root: node tests/browser_parser_test.js
const fs=require('node:fs'),assert=require('node:assert/strict');
const src=fs.readFileSync('VoltScope_S3_V05/web_ui.h','utf8');const fn=src.slice(src.indexOf('function parsePQE('),src.indexOf('function openFile('));
const parse=new Function(fn+'\nreturn parsePQE;')();
function buf(b){return b.buffer.slice(b.byteOffset,b.byteOffset+b.byteLength)}
let b=fs.readFileSync('/tmp/vs05_default.pqe'),d=parse(buf(b));assert.equal(d.status,'COMPLETE');assert.equal(d.count,300000);assert.equal(d.raw.n,310000);assert.equal(d.min,-30);assert(d.events.some(e=>e.ch===2&&e.kind===1&&Math.abs(e.end-e.start-300)<.001));assert(d.rms.t.length>33000);
assert.equal(parse(buf(b.subarray(0,b.length-16))).status,'PARTIAL_NO_FOOTER');assert.equal(parse(buf(b.subarray(0,44))).n,1);let bad=Buffer.from(b);bad[0]=0;assert.throws(()=>parse(buf(bad)));assert.equal(parse(buf(Buffer.concat([b,Buffer.from([1])]))).status,'INVALID_TRAILING_DATA');
let prev=parse(buf(fs.readFileSync('/tmp/v04_archive_fixture.pqe')));assert.equal(prev.status,'COMPLETE');console.log('PASS browser PQE parser: complete, partial, corrupt, trailing data and legacy-format archive');
