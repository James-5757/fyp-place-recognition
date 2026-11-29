#!/usr/bin/env python3
"""Lossless float64 snapshot packing; deterministic point display subsets only."""
import argparse,json,hashlib,time,sys
from pathlib import Path
import numpy as np

def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def main():
 a=argparse.ArgumentParser();a.add_argument('--source',type=Path,required=True);a.add_argument('--out',type=Path,required=True);z=a.parse_args();src=z.source;out=z.out
 result=json.loads((src/'validation.json').read_text());assert result['status']=='PASS_BITWISE_ORIGINAL_REPRODUCED'
 out.mkdir(parents=True,exist_ok=True);(out/'states').mkdir(exist_ok=True);index=json.loads((src/'index.json').read_text());art=[]
 for info in index:
  p=src/'states'/info['file'];d=json.loads(p.read_text());header={k:v for k,v in d.items() if k not in ('trajectory','maps')};header['binary']=p.stem+'.bin';header['segments']={};parts=[];offset=0
  for robot in ['robot1','robot3']:
   trajectory=np.array([row[2:9] for row in d['trajectory'][robot]],dtype='<f8');assert trajectory.ndim==2 and trajectory.shape[1]==7
   points=np.asarray(d['maps'][robot],dtype='<f8').reshape(-1,3);cap=10000 if info['event_index']==5795 else 2500;points=points[::max(1,int(np.ceil(len(points)/cap)))]
   header['segments'][robot]=dict(start_keyframe=d['trajectory'][robot][0][0],trajectory_offset=offset,trajectory_count=len(trajectory),point_offset=offset+trajectory.size,point_count=len(points));parts.extend([trajectory.ravel(),points.ravel()]);offset+=trajectory.size+points.size
  target=out/'states'/header['binary'];np.concatenate(parts).astype('<f8').tofile(target);headerfile=out/'states'/info['file'];headerfile.write_text(json.dumps(header,separators=(',',':'))+'\n')
  check=np.fromfile(target,dtype='<f8');assert np.isfinite(check).all()
  for robot in ['robot1','robot3']:
   m=header['segments'][robot];assert np.array_equal(check[m['trajectory_offset']:m['point_offset']].reshape(-1,7),np.array([x[2:9] for x in d['trajectory'][robot]]));selected=np.asarray(d['maps'][robot]);cap=10000 if info['event_index']==5795 else 2500;selected=selected[::max(1,int(np.ceil(len(selected)/cap)))];assert np.array_equal(check[m['point_offset']:m['point_offset']+m['point_count']*3].reshape(-1,3),selected)
  art.extend([dict(path='states/'+header['binary'],bytes=target.stat().st_size,sha256=sha(target)),dict(path='states/'+info['file'],bytes=headerfile.stat().st_size,sha256=sha(headerfile))])
 (out/'index.json').write_text(json.dumps(index,separators=(',',':'))+'\n');(out/'validation.json').write_text(json.dumps(result,indent=2)+'\n');(out/'snapshot_artifact_manifest.json').write_text(json.dumps(dict(schema='float64_le_contiguous_pose7_xyz3',snapshots=len(index),lossless_poses=True,point_selection='deterministic stride cap2500 per robot; final cap10000; coordinates unchanged',validation='all320 states decoded and checked against source',artifacts=art),indent=2)+'\n')
 print('PASS packed',len(index),'snapshots',sum(x['bytes'] for x in art)/1024**2,'MiB')
if __name__=='__main__':main()
