#!/usr/bin/env python3
"""Reproduce frozen Stage22A ISAM2 in isolation, validate then export authentic current snapshots."""
import argparse,csv,hashlib,json,time,resource
from pathlib import Path
import gtsam,numpy as np,pandas as pd
from scipy.spatial.transform import Rotation

def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def inv(T):
 v=np.eye(4);v[:3,:3]=T[:3,:3].T;v[:3,3]=-v[:3,:3]@T[:3,3];return v
def pose(T):return gtsam.Pose3(gtsam.Rot3(T[:3,:3]),gtsam.Point3(*T[:3,3]))
def key(n):return gtsam.symbol('a' if n[0]=='robot1' else 'b',n[1])
def write(p,d):p.write_text(json.dumps(d,separators=(',',':'),allow_nan=False)+'\n')

def main():
 a=argparse.ArgumentParser();a.add_argument('--inputs',type=Path,required=True);a.add_argument('--out',type=Path,required=True);z=a.parse_args();src=z.inputs;out=z.out
 if (out/'validation.json').exists():raise RuntimeError('Refusing to overwrite validated restoration')
 out.mkdir(parents=True,exist_ok=True);(out/'states').mkdir(exist_ok=True)
 policy=json.loads((src/'online_backend_policy.json').read_text());params=gtsam.ISAM2Params();assert str(params)==policy['isam2_parameter_text']
 localrows=pd.read_csv(src/'clean_local_trajectory.csv');loops=pd.read_csv(src/'online_verified_loops.csv');schedule=json.loads((src/'replay.json').read_text())['schedule'];display=json.loads((src/'local_maps.json').read_text());selection=json.loads((src/'stable_segment_selection.json').read_text())
 receipts=json.loads((src/'input_hashes.json').read_text())
 for file,digest in receipts.items():assert sha(src/file)==digest,(file,'input hash mismatch')
 local={};timestamps={}
 for r in localrows.itertuples():
  n=(r.robot_id,int(r.keyframe_id));T=np.eye(4);T[:3,:3]=Rotation.from_quat([r.qx,r.qy,r.qz,r.qw]).as_matrix();T[:3,3]=[r.tx,r.ty,r.tz];local[n]=T;timestamps[n]=int(r.timestamp)
 assert len(local)==5796 and len(loops)==288
 groups={int(e):g.sort_values('loop_id').to_dict('records') for e,g in loops.groupby('discovery_event')};first=loops.iloc[0];first_event=int(first.discovery_event);Z=np.array(json.loads(first.canonical_transform));S=local[('robot1',int(first.canonical_robot1_kf))]@Z@inv(local[('robot3',int(first.canonical_robot3_kf))]);frozen_first=json.loads((src/'first_online_bridge.json').read_text());assert np.max(np.abs(S-np.array(frozen_first['common_frame_transform'])))<1e-12
 common=lambda n:local[n] if n[0]=='robot1' else S@local[n]
 noise=gtsam.noiseModel.Diagonal.Sigmas(np.array(policy['noise_sigmas']));robust=gtsam.noiseModel.Robust.Create(gtsam.noiseModel.mEstimator.Huber.Create(policy['Huber']),noise)
 graph=gtsam.NonlinearFactorGraph();seen=set();odom=set();inserted=set();isam=None;index=[];trace=[];start=time.monotonic();next_periodic=60.;named={int(i):name for name,i in json.loads((src/'replay.json').read_text())['jumps'].items()}
 old_res=pd.read_csv(src/'online_loop_residuals.csv').set_index('loop_id')
 def odom_factor(n):
  prev=(n[0],n[1]-1);return gtsam.BetweenFactorPose3(key(prev),key(n),pose(inv(local[prev])@local[n]),noise)
 def snapshot(e,matrices):
  trajectories={};maps={};bounds=[]
  for robot,startid,end in [('robot1',150,e[4]),('robot3',234,e[5])]:
   trajectories[robot]=[[k,str(timestamps[(robot,k)]),*matrices[(robot,k)][:3,3].tolist(),*Rotation.from_matrix(matrices[(robot,k)][:3,:3]).as_quat().tolist()] for k in range(startid,end+1)]
   points=[]
   for chunk in display[robot+'_chunks']:
    k=chunk['kf']
    if k>end:break
    C=matrices[(robot,k)]@inv(local[(robot,k)]);ps=np.array(chunk['points']);points.append(ps@C[:3,:3].T+C[:3,3])
   ps=np.concatenate(points) if points else np.empty((0,3));ps=ps[::max(1,int(np.ceil(len(ps)/10000)))];maps[robot]=ps.tolist();bounds.extend(ps.tolist());bounds.extend([x[2:5] for x in trajectories[robot]])
  name=named.get(e[0],f'EVENT_{e[0]:04d}');file=f'{e[0]:04d}.json';K=len(inserted);state=dict(name=name,file=file,K=K,kf=e[4],r3kf=e[5],event_index=e[0],trajectory=trajectories,maps=maps)
  write(out/'states'/file,state);b=np.asarray(bounds);index.append(dict(name=name,file=file,K=K,kf=e[4],r3kf=e[5],event_index=e[0],normalized_ns=e[1],global_initialized=True,bounds=[*b.min(axis=0).tolist(),*b.max(axis=0).tolist()]))
 for e in schedule:
  i=e[0];n=(e[2],e[3]);assert n not in seen;seen.add(n);arrivals=groups.get(i,[]);new=gtsam.NonlinearFactorGraph();values=gtsam.Values()
  if i==first_event:
   isam=gtsam.ISAM2(params);new.add(gtsam.PriorFactorPose3(key(('robot1',150)),pose(local[('robot1',150)]),gtsam.noiseModel.Diagonal.Sigmas(np.full(6,policy['prior_sigma']))))
   for x in sorted(seen):
    values.insert(key(x),pose(common(x)))
    if x[1]>(150 if x[0]=='robot1' else 234):new.add(odom_factor(x));odom.add(x)
  elif isam is not None:
   f=odom_factor(n);new.add(f);odom.add(n);previous=isam.calculateEstimatePose3(key((n[0],n[1]-1)));values.insert(key(n),previous.compose(f.measured()))
  if isam is not None:
   for row in arrivals:
    q=('robot1',int(row['canonical_robot1_kf']));c=('robot3',int(row['canonical_robot3_kf']));assert q in seen and c in seen
    lid=int(row['loop_id']);assert lid not in inserted;inserted.add(lid);new.add(gtsam.BetweenFactorPose3(key(q),key(c),pose(np.asarray(json.loads(row['canonical_transform']))),robust))
   for j in range(new.size()):graph.add(new.at(j))
   isam.update(new,values);estimate=isam.calculateEstimate();assert estimate.size()==len(seen);assert isam.getFactorsUnsafe().size()==graph.size()==1+len(odom)+len(inserted)
   matrices={x:estimate.atPose3(key(x)).matrix() for x in seen};assert all(np.isfinite(T).all() for T in matrices.values())
   # Preserve the original non-GT catastrophic-step check.
   for robot,startid,end in [('robot1',150,e[4]),('robot3',234,e[5])]:
    post=np.asarray([matrices[(robot,k)][:3,3] for k in range(startid,end+1)]);pre=np.asarray([common((robot,k))[:3,3] for k in range(startid,end+1)]);ds=np.linalg.norm(np.diff(post,axis=0),axis=1);ps=np.linalg.norm(np.diff(pre,axis=0),axis=1);limit=selection['robots'][robot]['frozen_thresholds']['translation_step_xy_m']['threshold'];assert not np.any(((ds>5*limit)&(ps<=5*limit))|((ds>=100)&(ps<100)))
   periodic=int(e[1])/1e9>=next_periodic
   if arrivals or i in named or periodic or i==5795:snapshot(e,matrices)
   if periodic:next_periodic=int(int(e[1])/1e9/60+1)*60.
  trace.append(dict(event_index=i,nodes=len(seen),loops=len(inserted),factors=graph.size()))
  if i%500==0:print('BACKEND',i,'loops',len(inserted),'snapshots',len(index),'elapsed',round(time.monotonic()-start,2),flush=True)
 assert (len(seen),len(odom),len(inserted),graph.size())==(5796,5794,288,6083)
 # Match original trajectory row schema/order and pandas CSV serialization.
 output=[]
 for robot in ['robot1','robot3']:
  for r in localrows[localrows.robot_id.eq(robot)].itertuples():
   T=matrices[(robot,int(r.keyframe_id))];q=Rotation.from_matrix(T[:3,:3]).as_quat();output.append([robot,int(r.keyframe_id),int(r.timestamp),*T[:3,3],*q])
 pd.DataFrame(output,columns=['robot_id','keyframe_id','timestamp','tx','ty','tz','qx','qy','qz','qw']).to_csv(out/'online_incremental_trajectory.csv',index=False)
 residual=[]
 for row in loops.to_dict('records'):
  q=('robot1',int(row['canonical_robot1_kf']));c=('robot3',int(row['canonical_robot3_kf']));E=inv(np.asarray(json.loads(row['canonical_transform'])))@inv(matrices[q])@matrices[c];residual.append(dict(loop_id=int(row['loop_id']),translation_m=float(np.linalg.norm(E[:3,3])),rotation_deg=float(np.rad2deg(Rotation.from_matrix(E[:3,:3]).magnitude()))))
 df=pd.DataFrame(residual);df.to_csv(out/'online_loop_residuals.csv',index=False);diff_t=float(np.max(np.abs(df.translation_m.to_numpy()-old_res.translation_m.to_numpy())));diff_r=float(np.max(np.abs(df.rotation_deg.to_numpy()-old_res.rotation_deg.to_numpy())))
 target=json.loads((src/'historical_targets.json').read_text());actual=sha(out/'online_incremental_trajectory.csv');matched=actual==target['online_incremental_trajectory.csv'];passed=matched and diff_t<1e-10 and diff_r<1e-10
 result=dict(status='PASS_BITWISE_ORIGINAL_REPRODUCED' if passed else 'FAIL_REPRODUCTION_GATE',original_files_found=False,reproduced_in_separate_directory=True,original_trajectory_sha256=target['online_incremental_trajectory.csv'],trajectory_sha256=actual,trajectory_bitwise_match=matched,max_translation_residual_difference_m=diff_t,max_rotation_residual_difference_deg=diff_r,nodes=5796,odom=5794,loops=288,factors=6083,snapshots=len(index),runtime_s=time.monotonic()-start,GT_used=False,SC_or_GICP_rerun=False,parameters_changed=False,original_inputs_sha256=receipts,source_sha256=sha(Path(__file__)),environment='isolated /home/cas/.venvs/fyp_gtsam',peak_rss_mib=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss/1024)
 write(out/'validation.json',result);write(out/'index.json',index);pd.DataFrame(trace).to_csv(out/'structural_trace.csv',index=False);print(json.dumps(result,indent=2),flush=True)
 if not passed:raise RuntimeError('Do not attach snapshots: exact historical reproduction failed')
if __name__=='__main__':main()
