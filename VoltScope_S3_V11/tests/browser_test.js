// Host-side tests of the exact JavaScript embedded in the V1.1 sketch.
// Run with Node.js: node tests/browser_test.js
const fs=require('node:fs'),path=require('node:path');
const src=fs.readFileSync(path.join(__dirname,'..','VoltScope_S3_V11.ino'),'utf8');
const js=src.split('<script>')[1].split('</script>')[0];new Function(js);
const fixture=`
const nodes=new Map();
const $=id=>{if(!nodes.has(id))nodes.set(id,{});return nodes.get(id)};
let busy=false,autoClockPending=false,autoClockRetryAt=0,fileMutationPending=false;
let tick=100,requests=[],notices=[],confirmed=true,fail=false,listing=0,statusCalls=0,buttons=[{disabled:false}];
const performance={now:()=>tick};
const Date={now:()=>1796900000000};
const URLSearchParams=class{constructor(v){this.values=v}};
const document={querySelectorAll:()=>buttons};
const confirm=()=>confirmed,greekTime=t=>String(t);
async function api(path,opts){requests.push({path,opts});if(fail)throw Error('test failure');return path.includes('/clock/')?{utc:1796900000,source:1,ntp:false}: {deleted:true}}
async function list(){listing++}
async function status(){statusCalls++}
`;
const extract=(a,b)=>js.slice(js.indexOf(a),js.indexOf(b,js.indexOf(a)));
const a=extract("async function maybeAutoClock(c)","// Ανανεώνει τις ενδείξεις");
const d=extract("async function deleteArchive(f)","// Εμφανίζει ολοκληρωμένα");
const run=new Function(fixture+a+d+`
return (async()=>{
 const assert=(v,msg)=>{if(!v)throw Error(msg)};
 const unknown={utc:0,ntp:false},known={utc:1796900000,ntp:false};
 assert(await maybeAutoClock(known)===known&&requests.length===0,'known overwritten');
 assert(await maybeAutoClock({utc:0,ntp:true}).then(c=>c.ntp)&&requests.length===0,'NTP overwritten');
 busy=true;await maybeAutoClock(unknown);assert(!requests.length,'busy sync');busy=false;
 let c=await maybeAutoClock(unknown);assert(c.utc===1796900000&&requests.length===1&&requests[0].opts.body.values.auto==='1','auto sync');
 await maybeAutoClock(unknown);assert(requests.length===1,'retry throttle');
 tick+=11000;fail=true;c=await maybeAutoClock(unknown);assert(c===unknown&&!autoClockPending&&requests.length===2,'retry failure');
 tick+=11000;fail=false;c=await maybeAutoClock(unknown);assert(c.utc&&requests.length===3,'retry recovery');
 const f={name:'e0001.pqe',bytes:846};
 confirmed=false;await deleteArchive(f);assert(requests.length===3,'cancel sent request');
 confirmed=true;busy=true;await deleteArchive(f);assert(requests.length===3,'busy deletion');busy=false;
 await deleteArchive(f);assert(requests.length===4&&requests[3].path==='/api/file/delete'&&requests[3].opts.body.values.confirm==='DELETE'&&requests[3].opts.body.values.bytes==='846'&&listing===1&&statusCalls===1&&!fileMutationPending,'delete success');
 fail=true;await deleteArchive({name:'e0002.part',bytes:10});assert(requests.length===5&&listing===2&&!fileMutationPending&&$('fileNotice').textContent.includes('δεν επιβεβαιώθηκε'),'delete failure');
 return ['valid clock untouched','NTP priority','busy sync blocked','automatic browser sync','retry throttle','failed sync recovery','cancel no deletion','busy delete blocked','confirmed file deletion','failed deletion handled'];
})();`);
run().then(results=>{for(const r of results)console.log('PASS '+r)}).catch(e=>{console.error(e);process.exitCode=1});
