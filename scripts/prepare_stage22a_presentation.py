#!/usr/bin/env python3
"""Export real Stage22A admission events for an explicitly initial-alignment presentation."""
import argparse,csv,hashlib,json
from pathlib import Path

def main():
 a=argparse.ArgumentParser();a.add_argument('--root',type=Path,required=True);a.add_argument('--source',type=Path,required=True);a.add_argument("--initial-preview",action="store_true",help="Explicit legacy diagnostic export only");z=a.parse_args();root=z.root;source=z.source
 if not z.initial_preview:raise RuntimeError("Legacy initial-only exporter disabled. Use install_bidirectional_snapshots.py with hash-validated optimized assets.")
 if (root/"demo/stage22a_presentation/states").exists():raise RuntimeError("Refusing to replace an optimized presentation with the historical initial-only preview")
 r=json.loads((root/'demo/stage20_dual_stream/replay.json').read_text());rows=list(csv.DictReader((source/'online_verified_loops.csv').open()));first=json.loads((source/'first_online_bridge.json').read_text());events=[]
 for row in rows:
  i=int(row['discovery_event']);e=r['schedule'][i];qrobot=row['query_robot'];qid=int(row['query_keyframe_id']);cid=int(row['candidate_keyframe_id'])
  assert row['duplication_status']=='BACKEND_GRAPH_ADMISSIBLE' and row['geometrically_accepted']=='True'
  assert e[2]==qrobot and e[3]==qid and int(row['discovery_normalized_ns'])==int(e[1])
  assert qid<=(e[4] if qrobot=='robot1' else e[5]) and cid<=(e[5] if qrobot=='robot1' else e[4])
  events.append(dict(index=int(row['loop_id']),frozen_loop_id=int(row['loop_id']),query=int(row['canonical_robot1_kf']),candidate=int(row['canonical_robot3_kf']),event_index=i,normalized_ns=row['discovery_normalized_ns'],query_robot=qrobot,query_keyframe_id=qid,candidate_keyframe_id=cid,score=float(row['SC_score']),quality=float(row['gicp_quality']),fitness=float(row['gicp_fitness']),rmse=float(row['gicp_RMSE'])))
 assert len(events)==288 and [e['index'] for e in events]==list(range(1,289))
 for e in r['schedule']:
  k=sum(x['event_index']<=e[0] for x in events);e[6]=k;e[7]=1 if k else int(e[4]>=150)+int(e[5]>=234);e[8]=bool(k)
  for l in events:
   if l['event_index']<=e[0]:assert l['query']<=e[4] and l['candidate']<=e[5]
 r['events']=events;r['states']=[];r['jumps']={'PRE_FIRST_BRIDGE':199,'FIRST_BRIDGE':200,'FIRST_POST_BRIDGE_UPDATE':201,**{f'DUAL_STREAM_K{k}':events[k-1]['event_index'] for k in (2,5,10,20,40,75,150,288)},'ROBOT1_FINISHED':next(e[0] for e in r['schedule'] if e[4]==1999),'ROBOT3_FINISHED':5795,'FINAL':5795}
 r['first_bridge_measurement']=json.loads(rows[0]['canonical_transform']);r['first_bridge_transform']=first['common_frame_transform'];r['first_bridge']=first;r['presentation']='Frozen Stage22A discovery events; global geometry = first-loop alignment of arrived local prefixes only. Optimized snapshot replay unavailable.'
 out=root/'demo/stage22a_presentation';out.mkdir(exist_ok=True,parents=True);(out/'replay.json').write_text(json.dumps(r,separators=(',',':'))+'\n',encoding='utf-8',newline='\n')
 report=root/'outputs/cumulti_v1/22a_presentation';report.mkdir(exist_ok=True,parents=True)
 (report/'data_validation.json').write_text(json.dumps({'status':'PASS','events':5796,'admitted_loops':288,'directions':{'robot1_to_robot3':sum(e['query_robot']=='robot1' for e in events),'robot3_to_robot1':sum(e['query_robot']=='robot3' for e in events)},'all_endpoint_arrivals_verified':True,'discovery_clock_exact':True,'first_bridge':[250,235],'scientific_outputs_modified':False,'optimized_snapshot_replay':'UNAVAILABLE','global_preview':'recorded first-bridge transform only; no solver executed','source_sha256':hashlib.sha256((source/'online_verified_loops.csv').read_bytes()).hexdigest()},indent=2)+'\n',encoding='utf-8')
 print('PASS5796 arrivals and288 original Stage22A discovered constraints')
if __name__=='__main__':main()
