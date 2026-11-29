const fs=require('node:fs'),vm=require('node:vm'),assert=require('node:assert/strict'),crypto=require('node:crypto');
const root=process.argv[2],base=root+'/demo/',dir=base+'stage22a_presentation/',read=p=>JSON.parse(fs.readFileSync(p));
const replay=read(dir+'replay.json'),local=read(base+'stage20_dual_stream/local_maps.json'),receipt=read(root+'/outputs/cumulti_v1/22a_backend_restoration/validation.json');
let source=fs.readFileSync(dir+'controller.js','utf8').replace(/^import .*;$/gm,'').replaceAll('import.meta.url',JSON.stringify('http://localhost/stage22a_presentation/controller.js'));
source=source.slice(0,source.indexOf("window.addEventListener('error'"));
const context={RGBReplay:class{},document:{getElementById:()=>({})},Map,BigInt,Float64Array,performance:{now:()=>performance.now()},console,requestAnimationFrame:()=>{},URL,
fetch:async url=>{const p=base+new URL(url).pathname.slice(1),b=fs.readFileSync(p);return {ok:true,status:200,json:async()=>JSON.parse(b),arrayBuffer:async()=>b.buffer.slice(b.byteOffset,b.byteOffset+b.byteLength)};}};
vm.createContext(context);vm.runInContext(source,context);context.inputReplay=replay;context.inputLocal=local;
vm.runInContext('replay=inputReplay;view={local:inputLocal};',context);
(async()=>{
 assert.equal(receipt.status,'PASS_BITWISE_ORIGINAL_REPRODUCED');assert.equal(replay.states.length,320);
 const results=[];let largestHeader=0,largestBin=0;
 for(const s of replay.states){
  context.input=s;const data=await vm.runInContext('loadState(input)',context),e=replay.schedule[s.event_index];
  assert.equal(data.K,e[6]);assert.equal(data.event_index,e[0]);
  for(const [robot,end,start]of [['robot1',e[4],150],['robot3',e[5],234]]){
   const rows=data.trajectory[robot];assert.equal(rows.length,end-start+1);
   rows.forEach((r,i)=>{assert.equal(r[0],start+i);assert.equal(r[1],local.trajectory[robot][i][1]);assert(r.slice(2).every(Number.isFinite));assert(Math.abs(Math.hypot(...r.slice(5))-1)<1e-12);});
   assert(data.maps[robot].length>0&&data.maps[robot].every(p=>p.length===3&&p.every(Number.isFinite)));
  }
  const admitted=replay.events.filter(l=>l.event_index<=e[0]);assert.equal(admitted.length,data.K);
  for(const l of admitted){assert(l.query<=e[4]&&l.candidate<=e[5]);}
  largestHeader=Math.max(largestHeader,fs.statSync(dir+'states/'+s.file).size);largestBin=Math.max(largestBin,fs.statSync(dir+'states/'+data.binary).size);
  results.push({event:e[0],K:e[6],r1:data.trajectory.robot1.length,r3:data.trajectory.robot3.length});
 }
 for(const e of replay.schedule){context.i=e[0];const s=vm.runInContext('selectedState(i)',context);if(e[8]){assert(s.event_index<=e[0]);assert(s.K<=e[6]);}assert.equal(e[6],replay.events.filter(l=>l.event_index<=e[0]).length);}
 for(const i of [5795,200,0,2800,5795,199,201]){context.i=i;const s=vm.runInContext('selectedState(i)',context);if(replay.schedule[i][8]){context.input=s;const d=await vm.runInContext('loadState(input)',context);assert(d.event_index<=i);}}
 assert(vm.runInContext('cache.size<=3',context));
 context.input=replay.states.at(-1);const final=await vm.runInContext('loadState(input)',context);
 const csv=fs.readFileSync(root+'/outputs/cumulti_v1/22a_backend_restoration/online_incremental_trajectory.csv');
 const digest=crypto.createHash('sha256').update(csv).digest('hex');assert.equal(digest,receipt.original_trajectory_sha256);
 const rows=csv.toString().trim().split('\n').slice(1).map(s=>s.split(','));assert.equal(rows.length,5796);
 for(const r of rows){const actual=final.trajectory[r[0]][Number(r[1])-(r[0]==='robot1'?150:234)];assert.equal(actual[0],Number(r[1]));assert.equal(actual[1],r[2]);for(let j=0;j<7;j++)assert(Math.abs(actual[j+2]-Number(r[j+3]))<1e-12);}
 const manifest=read(root+'/outputs/cumulti_v1/22a_backend_restoration/snapshot_artifact_manifest.json');
 for(const r of manifest.artifacts){const b=fs.readFileSync(dir+r.path);assert.equal(b.length,r.bytes);assert.equal(crypto.createHash('sha256').update(b).digest('hex'),r.sha256);}
 console.log(JSON.stringify({status:'PASS',clock_events_checked:5796,admitted_loops_checked:288,optimized_states_decoded:results.length,trajectory_sha256:digest,final_poses_match_original:true,finite_and_unit_poses:true,no_future_state_or_endpoint:true,rewind_selection_and_cache:true,largest_header_bytes:largestHeader,largest_binary_bytes:largestBin,rendered_browser_validation:'PENDING',checkpoints:results.filter(s=>Object.values(replay.jumps).includes(s.event))},null,2));
})().catch(e=>{console.error(e);process.exitCode=1;});
