const fs=require('fs'),vm=require('vm'),assert=require('assert/strict');let now=0,mode='ok';const nodes={};for(const r of ['1','3'])for(const p of ['rgb','missing','rgb'+r+'time'])nodes[p==='rgb'+r+'time'?p:p+r]={hidden:true,textContent:'',src:''};
class Image{set src(v){this._src=v;}get src(){return this._src;}decode(){return mode==='ok'?Promise.resolve():Promise.reject(Error('decode failed'));}}
const ctx={Image,Map,BigInt,performance:{now:()=>now},document:{getElementById:id=>nodes[id]}};vm.createContext(ctx);vm.runInContext(fs.readFileSync('demo/stage20_gnss/rgb_replay.js','utf8').replace('export class RGBReplay','class RGBReplay')+';this.Player=RGBReplay',ctx);
const row=(t)=>({file:'frame'+t,rgb_timestamp_ns:String(t),header_timestamp_ns:String(t),abs_sync_error_ns:'0',keyframe_id:t});
(async()=>{for(const robot of ['robot1','robot3']){const p=new ctx.Player({}),id=robot==='robot1'?'1':'3';mode='ok';await p.show(robot,row(10),10n,null);assert.equal(nodes['rgb'+id].hidden,false);
 mode='fail';await p.show(robot,row(20),20n,null);assert.equal(nodes['rgb'+id].hidden,false);assert.equal(p.current[robot].status,'HELD_AFTER_ERROR');assert.equal(p.displayed[robot].rgb_timestamp_ns,'10');
 mode='ok';now+=6000;await p.show(robot,row(20),20n,null);assert.equal(p.current[robot].status,'READY');assert.equal(p.displayed[robot].rgb_timestamp_ns,'20');
 mode='fail';await p.show(robot,row(5),5n,null);assert.equal(nodes['rgb'+id].hidden,true);assert.equal(p.displayed[robot],undefined);
 await p.show(robot,null,0n,null);assert.equal(nodes['rgb'+id].hidden,true);assert.equal(p.current[robot].status,'MISSING');}
 // Superseded queued jobs must not be interpreted as missing camera data.
 const p=new ctx.Player({});mode='ok';await p.show('robot1',row(1),1n,null);p.load=()=>Promise.reject(Object.assign(Error('superseded'),{superseded:true}));await p.show('robot1',row(2),2n,null);assert.equal(p.wanted.robot1,null);assert.equal(nodes.rgb1.hidden,false);
 console.log('PASS both robots: hold earlier authentic image on decode failure; retry same frame after backoff; never retain future image on rewind; genuine no-frame remains missing; scheduling cancellation preserves image and retries');
})().catch(e=>{console.error(e);process.exitCode=1});
