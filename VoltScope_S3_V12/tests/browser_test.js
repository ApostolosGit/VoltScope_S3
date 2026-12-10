// Host-side tests of the exact embedded JS. node tests/browser_test.js
const fs=require('node:fs'),path=require('node:path');
const s=fs.readFileSync(path.join(__dirname,'..','VoltScope_S3_V12.ino'),'utf8');
const js=s.split("<script>")[1].split("</script>")[0];new Function(js);
const extract=(a,b)=>{const i=js.indexOf(a),j=js.indexOf(b,i);if(i<0||j<0)throw Error(a);return js.slice(i,j)};
const request=extract("async function request(","$('pinForm').onsubmit");
const clock=extract("async function maybeAutoClock(c)","// Ανανεώνει τις ενδείξεις");
const fixture=`
const nodes=new Map();
const $=id=>{if(!nodes.has(id))nodes.set(id,{});return nodes.get(id)};
let accessPin='',unlockPending=false,unlocked=false,busy=false,autoClockPending=false,autoClockRetryAt=0,tick=1;
let requests=[],fail=false,initial=0,lists=0,clocks=0,diags=0;
const performance={now:()=>tick},Date={now:()=>1796900000000};
const URLSearchParams=class{constructor(v){this.values=v}};
const greekTime=t=>String(t);
async function fetch(url,opts){
 requests.push({url,opts});
 if(opts.headers['X-VoltScope-Pin']!=='12134'||fail)return {ok:false,text:async()=> 'Invalid PIN or unavailable'};
 return {ok:true,json:async()=>({utc:1796900000,source:1,ntp:false,browserAllowed:true})}
}
async function status(initialFlag){if(initialFlag)initial++}
async function list(){lists++}
async function clockStatus(){clocks++}
async function diagnostics(){diags++}
`;
const body=`
return (async()=>{
 const assert=(v,m)=>{if(!v)throw Error(m)};
 await unlock('00000');assert(!unlocked&&!accessPin&&initial===0,'wrong PIN');
 await unlock('12134');assert(unlocked&&initial===1&&lists===1&&clocks===1&&diags===1,'correct PIN');
 assert($('pinPanel').hidden&&!$('app').hidden,'UI unlocked');
 await request('/api/file?name=e0001.pqe');assert(requests.at(-1).opts.headers['X-VoltScope-Pin']==='12134','download header');
 assert(requests.every(r=>!r.url.includes('12134')),'PIN in URL');
 let count=requests.length;await maybeAutoClock({utc:1,browserAllowed:true});assert(requests.length===count,'valid UTC overwritten');
 await maybeAutoClock({utc:0,ntp:true,browserAllowed:false});assert(requests.length===count,'active SNTP overwritten');
 busy=true;await maybeAutoClock({utc:0,browserAllowed:true});assert(requests.length===count,'busy clock');busy=false;
 let c=await maybeAutoClock({utc:0,ntp:true,browserAllowed:true});assert(c.utc&&requests.length===count+1&&requests.at(-1).opts.body.values.auto==='1','browser fallback');
 await maybeAutoClock({utc:0,browserAllowed:true});assert(requests.length===count+1,'throttle');
 tick+=11000;fail=true;c=await maybeAutoClock({utc:0,browserAllowed:true});assert(!c.utc&&!autoClockPending,'failure unlock');
 tick+=11000;fail=false;c=await maybeAutoClock({utc:0,browserAllowed:true});assert(c.utc,'retry');
 return ['invalid PIN rejected','correct PIN unlocks','PIN on file requests','PIN not in URL','valid UTC preserved','active SNTP priority','busy clock blocked','browser fallback during NTP retry','retry throttle','sync failure recovery'];
})();
`;
new Function(fixture+request+clock+body)().then(results=>{for(const r of results)console.log('PASS '+r)}).catch(e=>{console.error(e);process.exitCode=1});
