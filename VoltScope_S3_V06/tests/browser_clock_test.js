// Run from the repository root: node VoltScope_S3_V06/tests/browser_clock_test.js
const fs=require('node:fs'),assert=require('node:assert/strict');
const script=fs.readFileSync(require('node:path').join(__dirname,'../web_ui.h'),'utf8').split('<script>')[1].split('</script>')[0];
new Function(script);
const fn=script.slice(script.indexOf('function archiveClockInfo('),script.indexOf('async function clockStatus('))+script.slice(script.indexOf('function parsePQE('),script.indexOf('function openFile('));
const parse=new Function(fn+'\nreturn parsePQE;')();
const b=new ArrayBuffer(40),d=new DataView(b);new Uint8Array(b).set([80,81,69,48,52,76,69,0]);d.setUint32(8,10000,true);
for(const [flags,secs,want] of [[0,0,'UNKNOWN'],[1,0,'UNKNOWN'],[3,1780000000,'BROWSER'],[4,1780000000,'NTP'],[6,1780000000,'UNKNOWN'],[2,1,'UNKNOWN']]){d.setUint32(32,flags,true);d.setUint32(36,secs,true);assert.equal(parse(b).clock.source,want);}
console.log('PASS JavaScript syntax and 6 PQE clock metadata cases (including V04/V05 legacy)');
