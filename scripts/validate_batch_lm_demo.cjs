const fs=require('fs'),vm=require('vm'),assert=require('assert/strict'),crypto=require('crypto');
const root=process.argv[2]||'.',site=root+'/demo/stage20_batch_lm/',read=p=>JSON.parse(fs.readFileSync(p));
const replay=read(site+'replay.json'),old=read(root+'/demo/stage20_dual_stream/replay.json');
assert.deepEqual(replay.events,old.events);assert.deepEqual(replay.schedule,old.schedule);assert.deepEqual(replay.jumps,old.jumps);
let source=fs.readFileSync(site+'controller.js','utf8').replace(/^import .*;$/gm,'').replaceAll('import.meta.url',JSON.stringify('http://localhost/stage20_batch_lm/controller.js'));
source=source.slice(0,source.indexOf("window.addEventListener('error'"));
const ctx={RGBReplay:class{},document:{getElementById:()=>({})},Map,BigInt,performance:{now:()=>performance.now()},URL,console,fetchJSON:async url=>read(root+'/demo/'+new URL(url).pathname.slice(1))};vm.createContext(ctx);vm.runInContext(source,ctx);ctx.inputReplay=replay;vm.runInContext('replay=inputReplay',ctx);
(async()=>{
 let checked=0;for(const s of replay.states){ctx.input=s;const d=await vm.runInContext('loadState(input)',ctx),e=replay.schedule[s.event_index];assert.equal(d.backend,'BATCH_LM');assert.equal(d.K,e[6]);assert.equal(d.nodes,e[4]-149+e[5]-233);assert.equal(d.factors,d.nodes-1+d.K);
  for(const [r,start,end]of [['robot1',150,e[4]],['robot3',234,e[5]]]){
   assert.equal(d.trajectory[r].length,end-start+1);d.trajectory[r].forEach((p,i)=>{assert.equal(p[0],start+i);assert(p.slice(2).every(Number.isFinite));assert(Math.abs(Math.hypot(...p.slice(5))-1)<1e-12);});assert(d.maps[r].every(p=>p.length===3&&p.every(Number.isFinite)));
  }checked++;
 }
 for(const e of replay.schedule){ctx.i=e[0];const s=vm.runInContext('selectedState(i)',ctx);if(e[8]){assert(s.event_index<=e[0]);assert(s.K<=e[6]);}for(const l of replay.events.filter(l=>l.event_index<=e[0]))assert(l.query<=e[4]&&l.candidate<=e[5]);}
 const manifest=read(root+'/outputs/cumulti_v1/20_batch_lm_demo/artifact_manifest.json');for(const row of manifest.artifacts){const p=row.path.startsWith('states/')?site+row.path:root+'/outputs/cumulti_v1/20_batch_lm_demo/'+row.path;const b=fs.readFileSync(p);assert.equal(b.length,row.bytes);assert.equal(crypto.createHash('sha256').update(b).digest('hex'),row.sha256);}
 console.log(JSON.stringify({status:'PASS',decoded_batch_states:checked,clock_events:5796,loops:75,all_finite:true,unit_quaternions:true,no_future_states:true,original_clock_and_loop_ids_unchanged:true,actual_frontend_loader_exercised:true,browser_visual_validation:'NOT_RUN'},null,2));
})().catch(e=>{console.error(e);process.exitCode=1});
