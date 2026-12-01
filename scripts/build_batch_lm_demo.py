#!/usr/bin/env python3
"""Independent Batch LM prefix solves for the frozen Stage20 display clock."""
import argparse,csv,hashlib,json,time
from pathlib import Path
import gtsam,numpy as np,pandas as pd
from scipy.spatial.transform import Rotation

def digest(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def inv(t):
 x=np.eye(4);x[:3,:3]=t[:3,:3].T;x[:3,3]=-x[:3,:3]@t[:3,3];return x
def matrix(r):
 t=np.eye(4);t[:3,:3]=Rotation.from_quat([r.qx,r.qy,r.qz,r.qw]).as_matrix();t[:3,3]=[r.tx,r.ty,r.tz];return t
def pose(t):return gtsam.Pose3(gtsam.Rot3(t[:3,:3]),t[:3,3])
def key(r,k):return gtsam.symbol('a' if r=='robot1' else 'b',int(k))
def save(p,v):p.write_text(json.dumps(v,separators=(',',':'),allow_nan=False)+'\n')
def main():
 a=argparse.ArgumentParser();a.add_argument('--inputs',type=Path,required=True);a.add_argument('--output',type=Path,required=True);z=a.parse_args();src=z.inputs;out=z.output
 assert not out.exists(),'Choose a new output directory';out.mkdir(parents=True);(out/'states').mkdir()
 replay=json.loads((src/'replay.json').read_text());display=json.loads((src/'local_maps.json').read_text());rows=pd.read_csv(src/'clean_local_trajectory.csv');loops=pd.read_csv(src/'loops.csv');policy=json.loads((src/'lm_policy.json').read_text());historical=pd.read_csv(src/'historical_batch.csv')
 params=gtsam.LevenbergMarquardtParams()
 for getter,value in policy['parameters'].items():assert getattr(params,getter)()==value,(getter,value)
 local={(r.robot_id,int(r.keyframe_id)):matrix(r) for r in rows.itertuples()};timestamps={(r.robot_id,int(r.keyframe_id)):str(r.timestamp) for r in rows.itertuples()};measurements={int(r.frozen_loop_id):matrix(r) for r in loops.itertuples()}
 first=replay['events'][0];S=local[('robot1',first['query'])]@measurements[first['frozen_loop_id']]@inv(local[('robot3',first['candidate'])]);common={n:t if n[0]=='robot1' else S@t for n,t in local.items()}
 noise=gtsam.noiseModel.Diagonal.Sigmas(np.array(policy['noise_sigmas_rot_then_trans']));robust=gtsam.noiseModel.Robust.Create(gtsam.noiseModel.mEstimator.Huber.Create(policy['Huber_delta']),noise)
 receipts={p.name:digest(p) for p in src.iterdir() if p.is_file()};save(out/'policy.json',dict(optimizer='Batch LevenbergMarquardt',frozen_settings=policy,initialization='original first-bridge common odometry, independently per prefix',inputs=receipts,GT_used=False,SC_or_GICP_rerun=False,display_point_cap=10000,checkpoint_count=len(replay['states'])))
 statistics=[];bounds={};index=[];start=time.monotonic()
 for s in replay['states']:
  if not s['global_initialized']:continue
  e=replay['schedule'][s['event_index']];admitted=[l for l in replay['events'] if l['event_index']<=e[0]];assert len(admitted)==s['K']
  nodes=[(r,k) for r,firstid,end in [('robot1',150,e[4]),('robot3',234,e[5])] for k in range(firstid,end+1)]
  graph=gtsam.NonlinearFactorGraph();values=gtsam.Values();graph.add(gtsam.PriorFactorPose3(key('robot1',150),pose(local[('robot1',150)]),gtsam.noiseModel.Diagonal.Sigmas(np.full(6,1e-6))))
  for n in nodes:
   r,k=n;values.insert(key(r,k),pose(common[n]));begin=150 if r=='robot1' else 234
   if k>begin:graph.add(gtsam.BetweenFactorPose3(key(r,k-1),key(r,k),pose(inv(local[(r,k-1)])@local[n]),noise))
  for l in admitted:
   assert l['query']<=e[4] and l['candidate']<=e[5]
   graph.add(gtsam.BetweenFactorPose3(key('robot1',l['query']),key('robot3',l['candidate']),pose(measurements[l['frozen_loop_id']]),robust))
  assert graph.size()==len(nodes)-1+len(admitted)
  before=graph.error(values);t=time.monotonic();opt=gtsam.LevenbergMarquardtOptimizer(graph,values,params);result=opt.optimize();runtime=time.monotonic()-t;after=graph.error(result)
  assert np.isfinite([before,after]).all() and after<=before+1e-8
  matrices={n:result.atPose3(key(*n)).matrix() for n in nodes};assert all(np.isfinite(t).all() for t in matrices.values())
  trajectories={r:[[k,timestamps[(r,k)],*matrices[(r,k)][:3,3],*Rotation.from_matrix(matrices[(r,k)][:3,:3]).as_quat()] for rr,k in nodes if rr==r] for r in ['robot1','robot3']};maps={}
  for r,end in [('robot1',e[4]),('robot3',e[5])]:
   clouds=[]
   for chunk in display[r+'_chunks']:
    if chunk['kf']>end:continue
    T=matrices[(r,chunk['kf'])]@inv(local[(r,chunk['kf'])]);ps=np.array(chunk['points']);clouds.append(ps@T[:3,:3].T+T[:3,3])
   points=np.concatenate(clouds);cap=10000 if e[0]==5795 else 2500;maps[r]=points[::max(1,int(np.ceil(len(points)/cap)))].tolist()
  xyz=np.array([row[2:5] for v in trajectories.values() for row in v]);bound=[*xyz.min(0),*xyz.max(0)];bounds[s['file']]={'global':bound}
  state={**s,'trajectory':trajectories,'maps':maps,'backend':'BATCH_LM','nodes':len(nodes),'factors':graph.size()};save(out/'states'/s['file'],state);index.append(s)
  old=historical[historical.checkpoint.eq(s['name'])&historical.robot_id.eq('ALL')];ref=float(old.batch_error.iloc[0]) if len(old) else None
  statistics.append(dict(file=s['file'],event_index=e[0],K=s['K'],nodes=len(nodes),factors=graph.size(),initial_error=before,final_error=after,runtime_s=runtime,iterations=opt.iterations(),iteration_cap_reached=opt.iterations()>=params.getMaxIterations(),historical_batch_error=ref,relative_historical_objective_difference=abs(after-ref)/max(1,abs(ref)) if ref is not None else None))
  if e[0]==5795:
   pd.DataFrame([[r,*v] for r,vs in trajectories.items() for v in vs],columns=['robot_id','keyframe_id','timestamp','tx','ty','tz','qx','qy','qz','qw']).to_csv(out/'final_trajectory.csv',index=False)
  print(s['name'],s['K'],round(runtime,3),'seconds',flush=True)
 replay['states']=index;replay['scientific']='Independent Batch LM prefix solves; frozen Stage20 clock/75 factors; separate recordings; no GT';replay.pop('numerical_batch_agreement_all',None);bounds['FINAL.json']=bounds[index[-1]['file']];bounds['FINAL_STREAM_END.json']=bounds['FINAL.json'];save(out/'replay.json',replay);save(out/'bounds.json',bounds);pd.DataFrame(statistics).to_csv(out/'solver_results.csv',index=False)
 save(out/'validation.json',dict(status='PASS',backend='BATCH_LM',checkpoints=len(index),final_nodes=len(nodes),final_factors=graph.size(),loops=len(admitted),all_finite=True,no_future_endpoints=True,GT_used=False,total_runtime_s=time.monotonic()-start,final_objective=after,iteration_cap_states=sum(r['iteration_cap_reached'] for r in statistics)))
 save(out/'artifact_manifest.json',{'artifacts':[dict(path=str(p.relative_to(out)),bytes=p.stat().st_size,sha256=digest(p)) for p in out.rglob('*') if p.is_file()]})
if __name__=='__main__':main()
