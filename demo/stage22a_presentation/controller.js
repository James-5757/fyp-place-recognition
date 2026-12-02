import {DashboardMaps as DualMaps} from '../stage20_gnss/maps.js';
import {SatelliteMap} from '../stage20_gnss/satellite.js?v=20261202-local';
import {RGBReplay} from '../stage20_gnss/rgb_replay.js?v=20261201-retry';
const $=id=>document.getElementById(id),json=async p=>{const r=await fetch(new URL(['local_maps.json','rgb_manifest.json'].includes(p)?'../stage20_dual_stream/'+p:p,import.meta.url));if(!r.ok)throw Error(`${p}: HTTP ${r.status}`);return r.json();};
const perf={webgl_resizes:0,geometry_builds:0,map_state_swaps:0,gpu_render_frames:0,frame_ms:[],state_load_ms:[],startup_ms:0};
let replay,view,rgb,geo,event=0,state,playing=false,busy=false,generation=0,lastFrame=0,replayNs=0n,lastLabel='',lastAudit=0;
const cache=new Map();
function error(e){$('error').hidden=false;$('error').textContent=String(e.stack||e);playing=false;$('play').textContent='Play';}
class DualRGB extends RGBReplay {
 async show(robot,row,ns){await super.show(robot,row,ns,null);const id=robot==='robot1'?'1':'3';if(this.current[robot]?.status==='READY'&&this.current[robot]?.file===row?.file)$('rgb'+id+'time').textContent=`Own-clock RGB ${row.rgb_timestamp_ns} · age ${(Number(ns-BigInt(row.rgb_timestamp_ns))/1e6).toFixed(1)} ms · |Δ LiDAR| ${(Number(row.abs_sync_error_ns)/1e6).toFixed(2)} ms`;}
 updateDual(e){for(const [robot,last]of [['robot1',e[4]],['robot3',e[5]]]){const first=replay.limits[robot][0];if(last<first){this.show(robot,null,BigInt(replay.origins[robot]));continue;}const end=this.manifest.endpoints[robot],ns=BigInt(replay.origins[robot])+BigInt(e[1]);const target=ns>BigInt(end)?BigInt(end):ns,row=this.floor(robot,target);this.show(robot,row,target);if(row&&this.queue.length<3){const rows=this.manifest.frames[robot],j=rows.indexOf(row);for(const v of rows.slice(j+1,j+3))this.load(v).catch(()=>{});}}}
}
async function loadState(s){
 if(cache.has(s.file))return cache.get(s.file);
 const start=performance.now(),data=await json('states/'+s.file);
 if(data.event_index!==s.event_index||data.K!==s.K)throw Error('Snapshot index mismatch');
 const response=await fetch(new URL('states/'+data.binary,import.meta.url));if(!response.ok)throw Error(`Snapshot binary: HTTP ${response.status}`);
 const buffer=await response.arrayBuffer(),values=new Float64Array(buffer);data.trajectory={};data.maps={};
 for(const robot of ['robot1','robot3']){
  const m=data.segments[robot],local=view.local.trajectory[robot],first=replay.limits[robot][0];
  if(m.point_offset+m.point_count*3>values.length)throw Error('Truncated snapshot binary');
  data.trajectory[robot]=Array.from({length:m.trajectory_count},(_,i)=>{
   const k=m.start_keyframe+i,row=local[k-first];if(!row||row[0]!==k)throw Error('Snapshot keyframe mismatch');
   return [k,row[1],...values.subarray(m.trajectory_offset+i*7,m.trajectory_offset+(i+1)*7)];
  });
  data.maps[robot]=Array.from({length:m.point_count},(_,i)=>Array.from(values.subarray(m.point_offset+i*3,m.point_offset+(i+1)*3)));
 }
 cache.set(s.file,data);while(cache.size>3)cache.delete(cache.keys().next().value);
 perf.state_load_ms.push(performance.now()-start);return data;
}
function selectedState(i){let result=replay.states[0];for(const s of replay.states){if(s.event_index>i)break;result=s;}return result;}
async function seek(i,label=''){
 const token=++generation;busy=true;i=Math.max(0,Math.min(5795,i));
 try{const e=replay.schedule[i],s=selectedState(i);let data;
  if(!e[8])data={name:'UNALIGNED',file:'UNALIGNED',K:0,kf:e[4],trajectory:{robot1:[],robot3:[]},maps:{robot1:[],robot3:[]}};
  else data=await loadState(s);
  if(token!==generation)return;event=i;state=data;lastLabel=label;replayNs=BigInt(e[1]);view.update(data,e);if(view.group?.userData.halo){const p=view.group.userData.lookup.robot1.get(250);view.group.userData.halo.visible=!!p&&e[6]>0;if(p)view.group.userData.halo.position.fromArray(p);}rgb.updateDual(e);geo.update(e,$('loopStyle').value);labels(e,s,label);
 }catch(e){error(e);}finally{if(token===generation){busy=false;audit();}}
}
function labels(e,s,label){
 const names={PRE_FIRST_BRIDGE:'Before first loop',FIRST_BRIDGE:'First common place',FIRST_POST_BRIDGE_UPDATE:'First joint update',DUAL_STREAM_K2:'K2',DUAL_STREAM_K5:'K5',DUAL_STREAM_K10:'K10',DUAL_STREAM_K20:'K20',DUAL_STREAM_K40:'K40',DUAL_STREAM_K75:'K75',DUAL_STREAM_K150:'K150',DUAL_STREAM_K288:'K288',ROBOT1_FINISHED:'Robot1 complete',ROBOT3_FINISHED:'Robot3 complete',FINAL:'Final map',RESET:'Start',START:'Start',SEEK:''};
 $('scene').textContent=`${names[label]||(!e[8]?'Independent local maps':e[0]===5795?'Complete global map':'Bidirectional map fusion')} · K ${e[6]}/288`;
 $('status').textContent=`R1 KF${e[4]} · R3 KF${e[5]}`;
 $('r1status').textContent=`KF${e[4]} · ${Math.max(0,e[4]-149).toLocaleString()} keyframes`;
 $('r3status').textContent=`KF${e[5]} · ${Math.max(0,e[5]-233).toLocaleString()} keyframes`;
 $('globalLabel').textContent=e[8]?`${state.K} accepted loops · joint estimate ${Number(s.normalized_ns)/1e9|0}s`:'Awaiting first accepted loop';
 const latest=replay.events.filter(l=>l.event_index<=event).at(-1);
 $('eventTitle').textContent=latest?`Loop ${latest.index} / 288 · ${latest.query_robot==='robot1'?'R1 → R3':'R3 → R1'}`:'Two independent local maps';
 $('eventInfo').textContent=latest?`R1 KF${latest.query} ↔ R3 KF${latest.candidate} · GICP ${latest.quality.toFixed(3)}`:'Searching arrived opposite-robot frames';
 $('clock').textContent=`Replay ${(Number(e[1])/1e9).toFixed(3)}s · original R1 ns ${(BigInt(replay.origins.robot1)+minNs(e,'robot1')).toString()} · R3 ns ${(BigInt(replay.origins.robot3)+minNs(e,'robot3')).toString()}`;
 $('timeline').value=event;$('timeLabel').textContent=`${(Number(e[1])/1e9).toFixed(1)} / ${(Number(replay.schedule.at(-1)[1])/1e9).toFixed(1)}s`;
}
function minNs(e,r){return BigInt(e[1])>BigInt(replay.endNormalized[r])?BigInt(replay.endNormalized[r]):BigInt(e[1]);}
function pause(){playing=false;$('play').textContent='Play';}
function audit(){if(!replay||!view)return;const e=replay.schedule[event];const a={status:'READY',gnss:geo?.audit(),event_index:event,checkpoint:lastLabel,normalized_ns:e[1],robot1_kf:e[4],robot3_kf:e[5],K:e[6],components:e[7],global_initialized:e[8],local1_draw_count:view.parts[0].geometry.drawRange.count,local3_draw_count:view.parts[1].geometry.drawRange.count,local1_visible:view.local1.visible,local3_visible:view.local3.visible,global_visible:view.scene.visible,global_state_event:state?.event_index??null,global_state_file:state?.file,playing,busy,local1_cached_chunks:view.geometryCache.size,local3_cached_chunks:view.r3cache.size,rgb:rgb.current,image_cache:rgb.cache.size,image_active:rgb.active,point_count:view.pointCount(),metrics:{...perf,frame_ms:perf.frame_ms.slice(-120),state_load_ms:perf.state_load_ms.slice(-100)},image_metrics:rgb.metrics};$('audit').textContent=JSON.stringify(a);$('performance').textContent=`Startup ${perf.startup_ms.toFixed(1)} ms · render frames ${perf.gpu_render_frames} · map swaps ${perf.map_state_swaps} · image cache ${rgb.cache.size}/24 · decodes in flight ${rgb.active}/2. Scientific timing is recorded separately on the Linux backend.`;}
function frame(now){requestAnimationFrame(frame);try{const dt=lastFrame?Math.min(now-lastFrame,250):0;lastFrame=now;if(!view)return;if(dt>0){perf.frame_ms.push(dt);if(perf.frame_ms.length>1200)perf.frame_ms.shift();}if(playing&&!busy){replayNs+=BigInt(Math.round(dt*10*Number($('speed').value)*1e6));let j=event;while(j+1<replay.schedule.length&&BigInt(replay.schedule[j+1][1])<=replayNs)j++;if(j!==event){const target=replayNs;seek(j).then(()=>{if(playing)replayNs=target;});}if(j===5795)pause();}view.animate();geo?.draw();if(now-lastAudit>300){lastAudit=now;audit();}}catch(e){error(e);}}
async function init(){const start=performance.now();[replay]=await Promise.all([json('replay.json')]);const [local,bounds,manifest]=await Promise.all([json('local_maps.json'),json('bounds.json'),json('rgb_manifest.json')]);
 replay.states.sort((a,b)=>a.event_index-b.event_index);replay.endNormalized={};manifest.endpoints={};for(const r of ['robot1','robot3']){const e=replay.schedule.filter(e=>e[2]===r).at(-1);replay.endNormalized[r]=e[1];manifest.endpoints[r]=(BigInt(replay.origins[r])+BigInt(e[1])).toString();}
 for(const robot of ['robot1','robot3'])for(const row of manifest.frames[robot])row.file=new URL('../stage20_dual_stream/'+row.file,import.meta.url).href;
 const gr=await fetch('../stage20_gnss/gnss.json');if(!gr.ok)throw Error('GNSS sidecar unavailable');const gd=await gr.json();geo=new SatelliteMap($('satellite'),gd,replay);
 bounds['FINAL_STREAM_END.json']=bounds['FINAL.json'];view=new DualMaps($('worldCanvas'),bounds,perf,local);view.setEvents(replay.events);rgb=new DualRGB(manifest);
 $('play').onclick=()=>{if(playing)pause();else{if(event===5795)seek(0);playing=true;$('play').textContent='Pause';lastFrame=performance.now();}};
 $('reset').onclick=()=>{pause();seek(0,'RESET');};$('timeline').max=5795;$('timeline').oninput=()=>{pause();seek(Number($('timeline').value),'SEEK');};
 for(const name of ['PRE_FIRST_BRIDGE','FIRST_BRIDGE','FIRST_POST_BRIDGE_UPDATE','DUAL_STREAM_K2','DUAL_STREAM_K5','DUAL_STREAM_K10','DUAL_STREAM_K20','DUAL_STREAM_K40','DUAL_STREAM_K75','DUAL_STREAM_K150','DUAL_STREAM_K288','ROBOT1_FINISHED','ROBOT3_FINISHED','FINAL']){const b=document.createElement('button');b.textContent=({PRE_FIRST_BRIDGE:'Before loop',FIRST_BRIDGE:'First loop',FIRST_POST_BRIDGE_UPDATE:'Joint update',DUAL_STREAM_K2:'K2',DUAL_STREAM_K5:'K5',DUAL_STREAM_K10:'K10',DUAL_STREAM_K20:'K20',DUAL_STREAM_K40:'K40',DUAL_STREAM_K75:'K75',DUAL_STREAM_K150:'K150',DUAL_STREAM_K288:'K288',ROBOT1_FINISHED:'R1 end',ROBOT3_FINISHED:'R3 end',FINAL:'Final'})[name];b.onclick=()=>{pause();seek(replay.jumps[name],name);};$('jumps').append(b);}
 document.querySelectorAll('[data-camera]').forEach(b=>b.onclick=()=>view.preset(b.dataset.camera));for(const id of ['local1On','local3On','globalOn','mapR1','mapR3','mapTraj'])$(id).onchange=()=>view.applyVisibility();$('loopStyle').onchange=()=>{view.loopMode=$('loopStyle').value;view.applyVisibility();geo.update(replay.schedule[event],$('loopStyle').value);};
 await seek(1,'START');for(const id of ['play','reset','timeline'])$(id).disabled=false;perf.startup_ms=performance.now()-start;audit();
}
window.addEventListener('error',e=>error(e.error||e.message));window.addEventListener('unhandledrejection',e=>error(e.reason));requestAnimationFrame(frame);init().catch(error);
