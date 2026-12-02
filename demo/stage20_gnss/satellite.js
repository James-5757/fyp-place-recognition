const COLORS={robot1:'#39bbff',robot3:'#ffa43a',loop:'#48ff9f'};
const TILE='https://services.arcgisonline.com/ArcGIS/rest/services/World_Imagery/MapServer/tile';
export function upper(rows,k){let lo=0,hi=rows.length;while(lo<hi){const m=(lo+hi)>>>1;if(rows[m][0]<=k)lo=m+1;else hi=m;}return lo;}
export function geoState(replay,geo,eventIndex){
 const e=replay.schedule[eventIndex];if(!e)throw Error('Invalid Stage20 event');
 const ends={robot1:e[4],robot3:e[5]},counts=Object.fromEntries(Object.keys(ends).map(r=>[r,upper(geo.tracks[r],ends[r])])),loops=replay.events.filter(l=>l.event_index<=e[0]);
 if(loops.length!==e[6]||loops.some(l=>l.query>e[4]||l.candidate>e[5]))throw Error('Loop admission/arrival mismatch');
 return {event_index:e[0],counts,ends,loops,K:e[6]};
}
function mercator(lat,lon,z){const n=256*2**z,s=Math.sin(lat*Math.PI/180);return [(lon+180)/360*n,(.5-Math.log((1+s)/(1-s))/(4*Math.PI))*n];}
export class SatelliteMap {
 constructor(canvas,geo,replay){
  this.canvas=canvas;this.ctx=canvas.getContext('2d');this.geo=geo;this.replay=replay;this.cache=new Map();this.retryTimers=new Set();this.lookup={};this.mode='all';this.offline=new URLSearchParams(location.search).get('tiles')==='off';this.state=geoState(replay,geo,0);this.dirty=true;this.center=null;this.zoom=17;this.ready=0;this.failed=0;
  for(const r of ['robot1','robot3']){this.lookup[r]=new Map(geo.tracks[r].map(v=>[v[0],v]));if(this.lookup[r].size!==geo.tracks[r].length)throw Error('Duplicate geographic keyframe ID');}
  for(const l of replay.events)if(!this.lookup.robot1.has(l.query)||!this.lookup.robot3.has(l.candidate))throw Error('Missing exact geographic loop endpoint');
  this.observer=new ResizeObserver(()=>{this.resize();this.fit();});this.observer.observe(canvas.parentElement);
  document.getElementById('geoFit').onclick=()=>{for(const [key,t]of this.cache)if(t.status==='error'){clearTimeout(t.timer);this.cache.delete(key);}this.fit();};document.getElementById('geoIn').onclick=()=>this.changeZoom(1);document.getElementById('geoOut').onclick=()=>this.changeZoom(-1);
  canvas.addEventListener('wheel',e=>{e.preventDefault();this.changeZoom(e.deltaY<0?1:-1);},{passive:false});
  canvas.addEventListener('pointerdown',e=>{if(e.button!==0&&e.button!==2)return;this.drag=[e.clientX,e.clientY,...this.center];canvas.setPointerCapture(e.pointerId);});
  canvas.addEventListener('pointermove',e=>{if(this.drag){this.center=[this.drag[2]-(e.clientX-this.drag[0]),this.drag[3]-(e.clientY-this.drag[1])];this.dirty=true;}});
  canvas.addEventListener('pointerup',()=>this.drag=null);canvas.addEventListener('pointercancel',()=>this.drag=null);canvas.addEventListener('contextmenu',e=>e.preventDefault());
  this.resize();this.fit();this.localStatus='loading';this.loadLocalImagery();
 }
 async loadLocalImagery(){
  try{
   const response=await fetch(new URL('./satellite_local.json',import.meta.url));if(!response.ok)throw Error('Local imagery metadata unavailable');
   const m=await response.json();if(m.bbox_3857?.length!==4||!m.bbox_3857.every(Number.isFinite))throw Error('Invalid local imagery coordinates');
   const image=new Image();image.src=new URL('./satellite_local.jpg',import.meta.url).href;await image.decode();
   if(image.naturalWidth!==m.width||image.naturalHeight!==m.height)throw Error('Local imagery size mismatch');
   this.localImage=image;this.localMetadata=m;this.localStatus='ready';
   const link=document.querySelector('.attribution');if(link){link.textContent=m.attribution;link.href='https://www.usgs.gov/programs/national-geospatial-program/national-map';}
  }catch(e){this.localStatus='error';}finally{this.dirty=true;}
 }
 resize(){const box=this.canvas.getBoundingClientRect();this.w=Math.max(1,box.width);this.h=Math.max(1,box.height);const ratio=Math.min(devicePixelRatio,2);this.canvas.width=Math.round(this.w*ratio);this.canvas.height=Math.round(this.h*ratio);this.ctx.setTransform(ratio,0,0,ratio,0,0);this.dirty=true;}
 fit(){const b=this.geo.bounds;for(let z=20;z>=3;z--){const nw=mercator(b.north,b.west,z),se=mercator(b.south,b.east,z);if((se[0]-nw[0])<this.w-100&&(se[1]-nw[1])<this.h-110||z===3){this.zoom=z;this.center=[(nw[0]+se[0])/2,(nw[1]+se[1])/2];break;}}this.dirty=true;}
 changeZoom(delta){const next=Math.min(20,Math.max(3,this.zoom+delta)),scale=2**(next-this.zoom);this.center=this.center.map(v=>v*scale);this.zoom=next;this.dirty=true;}
 update(e,loopMode='all'){this.state=geoState(this.replay,this.geo,e[0]);this.mode=loopMode;this.dirty=true;}
 tile(z,x,y){
  const key=`${z}/${x}/${y}`,old=this.cache.get(key);
  if(old&&(old.status!=='error'||old.attempt>=3||this.offline||performance.now()<old.retryAt))return old;
  const entry={status:'loading',image:new Image(),attempt:(old?.attempt||0)+1};this.cache.set(key,entry);
  while(this.cache.size>128){const k=this.cache.keys().next().value,t=this.cache.get(k);clearTimeout(t.timer);t.image.onload=t.image.onerror=null;this.cache.delete(k);}
  if(this.offline){entry.status='error';return entry;}
  const fail=()=>{
   if(entry.status!=='loading')return;
   clearTimeout(entry.timer);entry.image.onload=entry.image.onerror=null;entry.status='error';this.failed++;this.dirty=true;
   entry.retryAt=performance.now()+2000*entry.attempt;
   if(entry.attempt<3){const timer=setTimeout(()=>{this.retryTimers.delete(timer);if(this.cache.get(key)===entry)this.dirty=true;},2000*entry.attempt+10);this.retryTimers.add(timer);}
  };
  entry.timer=setTimeout(fail,12000);
  entry.image.onload=()=>{if(entry.status!=='loading')return;clearTimeout(entry.timer);entry.status='ready';this.ready++;this.dirty=true;};
  entry.image.onerror=fail;entry.image.src=`${TILE}/${z}/${y}/${x}`;return entry;
 }

 draw(){
  if(!this.dirty||!this.center)return;this.dirty=false;const c=this.ctx,w=this.w,h=this.h,z=this.zoom,ox=w/2-this.center[0],oy=h/2-this.center[1],to=p=>{const m=mercator(p[1],p[2],z);return [m[0]+ox,m[1]+oy];};
  c.clearRect(0,0,w,h);c.fillStyle='#10212e';c.fillRect(0,0,w,h);let visibleReady=0,visibleFailed=0,visibleLoading=0;
  if(this.localStatus==='error')for(let x=Math.floor(-ox/256);x<=Math.floor((w-ox)/256);x++)for(let y=Math.floor(-oy/256);y<=Math.floor((h-oy)/256);y++){
   if(y<0||y>=2**z)continue;const t=this.tile(z,(x+2**z)%2**z,y),xx=x*256+ox,yy=y*256+oy;
   if(t.status==='ready'){visibleReady++;c.drawImage(t.image,xx,yy,256,256);}else{t.status==='error'?visibleFailed++:visibleLoading++;c.strokeStyle='#294355';c.strokeRect(xx,yy,256,256);}
  }
  if(this.localStatus==='ready'&&!this.offline){
   const [xmin,ymin,xmax,ymax]=this.localMetadata.bbox_3857,N=256*2**z,W=2*Math.PI*6378137;
   const left=(xmin/W+.5)*N+ox,top=(.5-ymax/W)*N+oy,width=(xmax-xmin)/W*N,height=(ymax-ymin)/W*N;
   if(left<w&&top<h&&left+width>0&&top+height>0){c.drawImage(this.localImage,left,top,width,height);visibleReady++;}
  }
  c.fillStyle='rgba(4,13,20,.18)';c.fillRect(0,0,w,h);
  let loops=this.state.loops;if(this.mode==='off')loops=[];else if(this.mode==='newest')loops=loops.slice(-1);
  for(const l of loops){const a=to(this.lookup.robot1.get(l.query)),b=to(this.lookup.robot3.get(l.candidate)),newest=l===this.state.loops.at(-1);c.strokeStyle=newest?COLORS.loop:'#48ff9f70';c.lineWidth=newest?2.5:1;c.setLineDash(newest?[6,4]:[]);c.beginPath();c.moveTo(...a);c.lineTo(...b);c.stroke();}c.setLineDash([]);
  for(const robot of ['robot1','robot3']){
   const rows=this.geo.tracks[robot],count=this.state.counts[robot];if(!count)continue;
   const path=()=>{c.beginPath();for(let i=0;i<count;i++){const p=to(rows[i]);i?c.lineTo(...p):c.moveTo(...p);}};
   path();c.strokeStyle='#06101dd9';c.lineWidth=6;c.stroke();path();c.strokeStyle=COLORS[robot];c.lineWidth=3;c.stroke();
   const p=to(rows[count-1]);c.fillStyle=COLORS[robot];c.strokeStyle='#06101d';c.lineWidth=2;c.beginPath();c.arc(...p,6,0,Math.PI*2);c.fill();c.stroke();c.font='600 13px system-ui';c.fillStyle='#fff';c.strokeStyle='#06101d';c.lineWidth=4;c.strokeText(robot==='robot1'?'R1':'R3',p[0]+10,p[1]-8);c.fillText(robot==='robot1'?'R1':'R3',p[0]+10,p[1]-8);
  }
  if(loops.length){const last=loops.at(-1);for(const [robot,k] of [['robot1',last.query],['robot3',last.candidate]]){const p=to(this.lookup[robot].get(k));c.strokeStyle=COLORS.loop;c.lineWidth=2;c.beginPath();c.arc(...p,10,0,Math.PI*2);c.stroke();}}
  // Web-Mercator scale at the current map center latitude.
  const latitude=Math.atan(Math.sinh(Math.PI*(1-2*this.center[1]/(256*2**z))))*180/Math.PI,mpp=Math.cos(latitude*Math.PI/180)*2*Math.PI*6378137/(256*2**z),target=90*mpp,exp=10**Math.floor(Math.log10(target)),meters=([1,2,5,10].find(v=>v*exp>=target)||10)*exp,length=meters/mpp;
  c.fillStyle='#07111dcc';c.fillRect(10,h-37,length+24,30);c.strokeStyle='#fff';c.lineWidth=2;c.beginPath();c.moveTo(20,h-15);c.lineTo(20+length,h-15);c.stroke();c.fillStyle='#fff';c.font='12px system-ui';c.fillText(`${meters} m`,20,h-22);
  const fallback=document.getElementById('tileStatus');fallback.hidden=visibleReady>0;fallback.textContent=this.localStatus==='loading'?'Loading local imagery…':this.localStatus==='ready'&&!this.offline?'Outside local imagery · click Fit':'Satellite unavailable · click Fit to retry';
  document.getElementById('satStatus').textContent=`R1 ${this.state.counts.robot1.toLocaleString()} · R3 ${this.state.counts.robot3.toLocaleString()} · ${this.state.K} accepted loops`;
  this.tileState={ready:visibleReady,failed:visibleFailed,loading:visibleLoading,fallback:!visibleReady,source:this.localStatus==='ready'?'USGS_LOCAL':'ESRI_NETWORK'};
 }
 audit(){return {event_index:this.state.event_index,counts:this.state.counts,last_keyframes:Object.fromEntries(['robot1','robot3'].map(r=>[r,this.state.counts[r]?this.geo.tracks[r][this.state.counts[r]-1][0]:null])),admitted_loop_ids:this.state.loops.map(l=>l.frozen_loop_id),admitted_loop_endpoints:this.state.loops.map(l=>[l.query,l.candidate]),K:this.state.K,mode:this.mode,tiles:this.tileState};}
 dispose(){this.observer.disconnect();for(const timer of this.retryTimers)clearTimeout(timer);this.retryTimers.clear();for(const t of this.cache.values()){clearTimeout(t.timer);t.image.onload=t.image.onerror=null;}this.cache.clear();}
}
