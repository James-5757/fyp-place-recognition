#!/usr/bin/env python3
"""Add an ID-exact, presentation-only GNSS sidecar without changing Stage20."""
import argparse,csv,hashlib,json,math,statistics
from pathlib import Path
ROBOTS=('robot1','robot3')
EXPECTED={'robot1':1850,'robot3':3946}
REFERENCE='https://github.com/woshanli351-afk/fyp-lidar-registration/commit/57096023716cbe6258b8dcc736f8c7a24434912a'

def sha(p):
 h=hashlib.sha256()
 with Path(p).open('rb') as f:
  for b in iter(lambda:f.read(1024*1024),b''):h.update(b)
 return h.hexdigest()

def boolean(s):
 if str(s).strip().lower() in ('true','1'):return True
 if str(s).strip().lower() in ('false','0'):return False
 raise ValueError('Missing/invalid GNSS boolean')

def load_track(path,ids,arrivals,origin):
 with path.open(encoding='utf-8-sig',newline='') as f:
  reader=csv.DictReader(f);required={'robot_id','keyframe_id','timestamp_ns','gnss1_latitude','gnss1_longitude','gnss2_latitude','gnss2_longitude','gnss1_match_status','gnss2_match_status','gnss_both_valid'}
  if not required.issubset(reader.fieldnames):raise ValueError(f'Missing GNSS schema in {path}')
  lookup={}
  for row in reader:
   k=int(row['keyframe_id'])
   if k in lookup:raise ValueError(f'Duplicate keyframe ID {k} in {path}')
   lookup[k]=row
 track=[]
 for k in ids:
  if k not in lookup:raise ValueError(f'Missing exact keyframe {k}')
  row=lookup[k]
  if row['gnss1_match_status']!='MATCHED' or row['gnss2_match_status']!='MATCHED' or not boolean(row['gnss_both_valid']):raise ValueError(f'Invalid antenna match KF{k}')
  original=int(row['timestamp_ns'])
  if original!=int(origin)+int(arrivals[k]):raise ValueError(f'Keyframe timestamp mismatch KF{k}')
  values=[float(row[f'gnss{a}_{axis}']) for a in (1,2) for axis in ('latitude','longitude')]
  if not all(math.isfinite(v) for v in values) or any(not(-90<=values[i]<=90 and -180<=values[i+1]<=180) for i in (0,2)):raise ValueError(f'Invalid coordinate KF{k}')
  track.append([k,(values[0]+values[2])/2,(values[1]+values[3])/2,str(original),row.get('gnss1_bag_timestamp_ns'),row.get('gnss2_bag_timestamp_ns'),row.get('gnss1_header_timestamp_ns'),row.get('gnss2_header_timestamp_ns')])
 return track

def main():
 a=argparse.ArgumentParser();a.add_argument('--stage20',type=Path,required=True);a.add_argument('--gnss-root',type=Path,required=True);a.add_argument('--output',type=Path,required=True);a.add_argument('--report',type=Path,required=True);args=a.parse_args()
 replay=json.loads((args.stage20/'replay.json').read_text());local=json.loads((args.stage20/'local_maps.json').read_text())
 assert len(replay['schedule'])==5796 and len(replay['events'])==75
 before={str(p.relative_to(args.stage20)):sha(p) for p in args.stage20.rglob('*') if p.is_file()}
 tracks={};receipts={};checks=0
 for robot in ROBOTS:
  events=[e for e in replay['schedule'] if e[2]==robot];ids=[int(e[3]) for e in events]
  assert ids==[int(v[0]) for v in local['trajectory'][robot]] and len(ids)==EXPECTED[robot]
  assert ids==list(range(*[replay['limits'][robot][0],replay['limits'][robot][1]+1]))
  source=args.gnss_root/f'{robot}_full_ekf_stability.csv'
  tracks[robot]=load_track(source,ids,{int(e[3]):e[1] for e in events},replay['origins'][robot])
  receipts[robot]={'file':source.name,'sha256':sha(source),'count':len(ids),'first_kf':ids[0],'last_kf':ids[-1],'invalid_matches':0,'timestamp_mismatches':0}
 idsets={r:{v[0] for v in tracks[r]} for r in ROBOTS}
 for e in replay['schedule']:
  admitted=[l for l in replay['events'] if l['event_index']<=e[0]]
  assert len(admitted)==e[6]
  for l in admitted:
   assert l['query']<=e[4] and l['candidate']<=e[5]
   for robot,k in [('robot1',l['query']),('robot3',l['candidate'])]:assert k in idsets[robot]
   checks+=1
 allpoints=tracks['robot1']+tracks['robot3']
 sidecar={'schema':1,'columns':['keyframe_id','latitude','longitude','lidar_timestamp_ns','gnss1_bag_timestamp_ns','gnss2_bag_timestamp_ns','gnss1_header_timestamp_ns','gnss2_header_timestamp_ns'],'source':'exact_keyframe_join_dual_antenna_midpoint','usage':'geographic_visualization_only_not_SLAM_GT','tracks':tracks,'bounds':{'south':min(v[1] for v in allpoints),'north':max(v[1] for v in allpoints),'west':min(v[2] for v in allpoints),'east':max(v[2] for v in allpoints)},'sources':receipts,'reference_commit':REFERENCE,'replay_sha256':sha(args.stage20/'replay.json')}
 args.output.parent.mkdir(parents=True,exist_ok=True);args.output.write_text(json.dumps(sidecar,separators=(',',':'))+'\n',encoding='utf-8',newline='\n')
 after={str(p.relative_to(args.stage20)):sha(p) for p in args.stage20.rglob('*') if p.is_file()};assert before==after
 report={'status':'PASS','sources':receipts,'schedule_events':5796,'loops':75,'admitted_loop_state_checks':checks,'all_keyframe_and_timestamp_joins_exact':True,'both_antenna_statuses_checked':True,'gnss_both_valid_strict_boolean':True,'midpoint':'(gnss1 + gnss2) / 2 in latitude/longitude','nearby_timestamp_substitution':False,'new_interpolation':False,'source_association_note':'Reuse existing audited GNSS-to-keyframe associations; no new nearest-time lookup. This is an offline reference overlay, not causal GNSS sensor processing.','schema_incompatibilities':['Reference monolithic trajectories.local bundle differs from split Stage20 replay/local_maps files','Reference fraction-of-playback trajectory growth must be replaced by actual schedule KF limits','Existing three-column WebGL viewports require a 2x2 presentation adapter'],'original_stage20_hashes':before,'original_files_unchanged':True,'sidecar_sha256':sha(args.output)}
 args.report.parent.mkdir(parents=True,exist_ok=True);args.report.write_text(json.dumps(report,indent=2)+'\n',encoding='utf-8',newline='\n');print('PASS exact GNSS joins: R1=1850, R3=3946; loops=75; Stage20 unchanged')
if __name__=='__main__':main()
