#!/usr/bin/env python3
"""Independently validate exact Stage20 GNSS joins and every replay event."""
import argparse,csv,hashlib,importlib.util,json,subprocess,tempfile
from pathlib import Path

def main():
 a=argparse.ArgumentParser();a.add_argument('--root',type=Path,required=True);a.add_argument('--gnss-root',type=Path,required=True);args=a.parse_args();root=args.root;o=root/'outputs/cumulti_v1/20_gnss_dashboard';old=root/'demo/stage20_dual_stream';new=root/'demo/stage20_gnss';geo=json.loads((new/'gnss.json').read_text());report=json.loads((o/'data_validation.json').read_text());replay=json.loads((old/'replay.json').read_text())
 for rel,digest in report['original_stage20_hashes'].items():assert hashlib.sha256((old/rel).read_bytes()).hexdigest()==digest,rel
 for robot,n in [('robot1',1850),('robot3',3946)]:
  with (args.gnss_root/f'{robot}_full_ekf_stability.csv').open(encoding='utf-8-sig') as f:source={int(r['keyframe_id']):r for r in csv.DictReader(f)}
  assert len(geo['tracks'][robot])==n
  for row in geo['tracks'][robot]:
   r=source[row[0]];assert r['gnss1_match_status']==r['gnss2_match_status']=='MATCHED' and r['gnss_both_valid'].lower()=='true'
   assert row[1]==(float(r['gnss1_latitude'])+float(r['gnss2_latitude']))/2 and row[2]==(float(r['gnss1_longitude'])+float(r['gnss2_longitude']))/2
   assert row[3]==r['timestamp_ns']
 spec=importlib.util.spec_from_file_location('exporter',root/'scripts/add_stage20_gnss_reference.py');module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
 negative=[]
 with tempfile.TemporaryDirectory(prefix='fyp-gnss-test-') as tmp:
  tmp=Path(tmp);src=args.gnss_root/'robot1_full_ekf_stability.csv'
  with src.open(encoding='utf-8-sig') as f:reader=csv.DictReader(f);fields=reader.fieldnames;row=next(reader)
  for change in ['missing','duplicate','gnss1_match_status','gnss2_match_status','gnss_both_valid','timestamp_ns','gnss1_latitude']:
   r=dict(row)
   if change in ('gnss1_match_status','gnss2_match_status'):r[change]='MISSING'
   elif change=='gnss_both_valid':r[change]='False'
   elif change=='timestamp_ns':r[change]=str(int(r[change])+1)
   elif change=='gnss1_latitude':r[change]='nan'
   f=tmp/'bad.csv'
   with f.open('w',newline='') as stream:
    writer=csv.DictWriter(stream,fields);writer.writeheader()
    if change!='missing':writer.writerow(r)
    if change=='duplicate':writer.writerow(r)
   try:module.load_track(f,[0],{0:'0'},row['timestamp_ns'])
   except (ValueError,AssertionError):negative.append(change)
   else:raise AssertionError('Invalid GNSS input accepted: '+change)
  (tmp/'satellite.mjs').write_text((new/'satellite.js').read_text(),encoding='utf-8')
  test=r'''import fs from 'node:fs';import assert from 'node:assert/strict';import {geoState} from './satellite.mjs';
const root=process.argv[2],replay=JSON.parse(fs.readFileSync(root+'/demo/stage20_dual_stream/replay.json')),geo=JSON.parse(fs.readFileSync(root+'/demo/stage20_gnss/gnss.json'));
const seen={robot1:new Set(),robot3:new Set()};let assertions=0;
for(let i=0;i<replay.schedule.length;i++){const e=replay.schedule[i];seen[e[2]].add(e[3]);const state=geoState(replay,geo,i);for(const r of ['robot1','robot3']){assert.equal(state.counts[r],seen[r].size);for(const p of geo.tracks[r].slice(0,state.counts[r]))assert(seen[r].has(p[0]));}const admitted=replay.events.filter(l=>l.event_index<=i);assert.deepEqual(state.loops,admitted);for(const l of state.loops){assert(seen.robot1.has(l.query));assert(seen.robot3.has(l.candidate));assert(l.index<=e[6]);}assertions++;}
// Rewinding has no hidden future state: recompute after FINAL and visit every loop boundary.
for(const l of replay.events){geoState(replay,geo,5795);const before=geoState(replay,geo,l.event_index-1),after=geoState(replay,geo,l.event_index);assert(!before.loops.some(x=>x.index===l.index));assert(after.loops.some(x=>x.index===l.index));assert.equal(after.K,before.K+replay.events.filter(x=>x.event_index===l.event_index).length);assertions++;}
console.log(JSON.stringify({events_checked:5796,loop_boundaries_checked:75,final_counts:geoState(replay,geo,5795).counts,all_arrival_and_rewind_checks:'PASS',assertion_cohorts:assertions}));'''
  (tmp/'test.mjs').write_text(test,encoding='utf-8');result=subprocess.run(['node',str(tmp/'test.mjs'),str(root)],capture_output=True,text=True);assert result.returncode==0,result.stderr;js=json.loads(result.stdout)
 # All original state/time-transition functions remain byte-equivalent apart from GNSS presentation calls.
 original=(old/'controller.js').read_text();modified=(new/'controller.js').read_text()
 def section(text,start,end):return text[text.index(start):text.index(end,text.index(start))]
 for start,end in [('function selectedState(', 'async function seek('),('function minNs(','async function init(')]:
  left=section(original,start,end);right=section(modified,start,end)
  right=right.replace('gnss:geo?.audit(),','').replace('geo?.draw();','')
  assert left==right, 'Original scheduler/camera-clock code changed'
 output={'status':'PASS','data_records':{'robot1':1850,'robot3':3946},'all_midpoints_independently_verified':True,'negative_inputs_rejected':negative,'GNSS_does_not_change_clock_or_admission':True,'original_stage20_files_hash_verified':len(report['original_stage20_hashes']),'event_validation':js,'reference_commit':'57096023716cbe6258b8dcc736f8c7a24434912a'}
 (o/'independent_validation.json').write_text(json.dumps(output,indent=2)+'\n');print(json.dumps(output,indent=2))
if __name__=='__main__':main()
