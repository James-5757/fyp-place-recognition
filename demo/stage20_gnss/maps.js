import {DualMaps} from '../stage20_dual_stream/dual_maps.js?v=global-controls-20261104';
export class DashboardMaps extends DualMaps {
 constructor(...args){super(...args);this.resize();this.preset('perspective');}
 resize(){super.resize();for(const [id,camera] of [['panel1',this.localCameras[0]],['panel3',this.localCameras[1]],['panelGlobal',this.camera]]){const panel=document.getElementById(id);camera.aspect=Math.max(1,panel.clientWidth)/Math.max(1,panel.clientHeight);camera.updateProjectionMatrix();}}
 animate(){
  if(this.mode==='follow1'||this.mode==='follow3'){const i=this.mode==='follow1'?0:1,target=this.localHeads[i].position,c=this.localCameras[i];c.position.copy(target);c.position.x+=30;c.position.y-=55;c.position.z+=40;this.localControls[i].target.copy(target);if(!this.pre){const v=i?this.reference.position:this.head.position;this.camera.position.copy(v);this.camera.position.x+=30;this.camera.position.y-=55;this.camera.position.z+=40;this.controls.target.copy(v);}}
  if(this.cameraGoal){this.camera.position.lerp(this.cameraGoal.position,.12);this.controls.target.lerp(this.cameraGoal.target,.12);if(this.camera.position.distanceTo(this.cameraGoal.position)<.05)this.cameraGoal=null;}
  this.controls.update();this.localControls.forEach(c=>c.update());
  const host=this.host.getBoundingClientRect();this.renderer.setScissorTest(false);this.renderer.clear();this.renderer.setScissorTest(true);
  for(const [id,scene,camera] of [['panel1',this.local1,this.localCameras[0]],['panel3',this.local3,this.localCameras[1]],['panelGlobal',this.scene,this.camera]]){const box=document.getElementById(id).getBoundingClientRect(),x=Math.round(box.left-host.left),y=Math.round(host.bottom-box.bottom),w=Math.round(box.width),h=Math.round(box.height);this.renderer.setViewport(x,y,w,h);this.renderer.setScissor(x,y,w,h);this.renderer.render(scene,camera);}
  this.renderer.setScissorTest(false);this.metrics.gpu_render_frames++;
 }
}
