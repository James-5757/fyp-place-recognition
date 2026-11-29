#!/usr/bin/env python3
"""Read-only scientific fidelity audit of the bidirectional presentation."""
import argparse,csv,hashlib,json
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation

def sha(p):return hashlib.sha256(Path(p).read_bytes().replace(b'\r\n',b'\n')).hexdigest()
def stats(a):return dict(median=float(np.median(a)),p95=float(np.percentile(a,95)),max=float(np.max(a)))
def main():
 a=argparse.ArgumentParser();a.add_argument('--root',type=Path,required=True);a.add_argument('--source',type=Path,required=True);z=a.parse_args();root=z.root;source=z.source
 view=root/'demo/stage22a_presentation';r=json.loads((view/'replay.json').read_text());old=json.loads((root/'demo/stage20_dual_stream/replay.json').read_text());local=json.loads((root/'demo/stage20_dual_stream/local_maps.json').read_text());rows=list(csv.DictReader((source/'online_verified_loops.csv').open()));first=json.loads((source/'first_online_bridge.json').read_text());summary=json.loads((source/'bidirectional_retrieval_summary.json').read_text());frozen={int(x['loop_id']):x for x in csv.DictReader((source/'online_loop_residuals.csv').open())};before={p:sha(p) for p in view.rglob('*') if p.is_file()}
 assert len(rows)==len(r['events'])==288 and summary['events']==len(r['schedule'])==5796
 # Canonical pair direction is a storage convention; query direction is preserved separately.
 for v,x in zip(r['events'],rows):
  assert v['index']==int(x['loop_id']) and v['query_robot']==x['query_robot'] and v['query_keyframe_id']==int(x['query_keyframe_id']) and v['candidate_keyframe_id']==int(x['candidate_keyframe_id'])
  assert v['query']==int(x['canonical_robot1_kf']) and v['candidate']==int(x['canonical_robot3_kf'])
  assert v['event_index']==int(x['discovery_event']) and int(v['normalized_ns'])==int(x['discovery_normalized_ns'])
  e=r['schedule'][v['event_index']];assert e[2]==x['query_robot'] and e[3]==int(x['query_keyframe_id'])
  assert int(x['query_original_timestamp_ns'])==int(r['origins'][x['query_robot']])+int(e[1])
  assert int(x['current_R1_database_size'])==e[4]-149-int(x['query_robot']=='robot1')
  assert int(x['current_R3_database_size'])==e[5]-233-int(x['query_robot']=='robot3')
  assert v['query']<=e[4] and v['candidate']<=e[5]
 for e,baseline in zip(r['schedule'],old['schedule']):
  assert e[:6]==baseline[:6]
  assert e[6]==sum(v['event_index']<=e[0] for v in r['events'])
 assert r['first_bridge_transform']==first['common_frame_transform']
 assert r['first_bridge_measurement']==json.loads(rows[0]['canonical_transform'])
 def pose(robot,k):
  i=k-(150 if robot=='robot1' else 234);m=np.eye(4);m[:3,:3]=Rotation.from_quat(local['quaternions'][robot][i]).as_matrix();m[:3,3]=local['trajectory'][robot][i][2:5];return m
 S=np.array(r['first_bridge_transform']);res=[]
 for x in rows:
  Z=np.array(json.loads(x['canonical_transform']));q=int(x['canonical_robot1_kf']);c=int(x['canonical_robot3_kf']);E=np.linalg.inv(Z)@np.linalg.inv(pose('robot1',q))@S@pose('robot3',c);f=frozen[int(x['loop_id'])]
  res.append(dict(loop_id=int(x['loop_id']),query_robot=x['query_robot'],robot1_kf=q,robot3_kf=c,preview_translation_m=float(np.linalg.norm(E[:3,3])),preview_rotation_deg=float(np.rad2deg(Rotation.from_matrix(E[:3,:3]).magnitude())),frozen_optimized_translation_m=float(f['translation_m']),frozen_optimized_rotation_deg=float(f['rotation_deg'])))
 assert res[0]['preview_translation_m']<1e-10
 text=(view/'controller.js').read_text();assert 'else data=initialState(e)' in text and 'await loadState' not in text
 artifact=json.loads((source/'stage22a_artifact_manifest.json').read_text())['artifacts'];expected={Path(x['path']).name:x for x in artifact};receipts={}
 for name in ['online_verified_loops.csv','first_online_bridge.json','online_loop_residuals.csv','bidirectional_retrieval_summary.json']:
  receipts[name]={'canonical_LF_sha256':sha(source/name),'historical_sha256':expected.get(name,{}).get('sha256')}
  if receipts[name]['historical_sha256']:assert receipts[name]['canonical_LF_sha256']==receipts[name]['historical_sha256'],name
 assert before=={p:sha(p) for p in view.rglob('*') if p.is_file()}
 out=root/'outputs/cumulti_v1/22a_presentation/fidelity_audit';out.mkdir(parents=True,exist_ok=True)
 with (out/'loop_residual_comparison.csv').open('w',newline='') as f:w=csv.DictWriter(f,res[0].keys());w.writeheader();w.writerows(res)
 result=dict(status='PARTIAL_SCIENTIFIC_PRESENTATION_NOT_OPTIMIZED_MAP',historical_frontend='BIDIRECTIONAL_CAUSAL_RETRIEVAL_VERIFIED_FROM_SOURCE_AND_FROZEN_RECEIPTS',query_counts=summary['queries'],admitted_loop_directions={robot:sum(x['query_robot']==robot for x in rows) for robot in ['robot1','robot3']},all288_admission_record_fields_verified=True,all5796_arrival_clock_prefixes_verified=True,pre_query_database_sizes_verified=True,source_hash_receipts=receipts,first_alignment_transform_matches_frozen=True,preview_geometry='fixed first-loop alignment for the entire playback; no subsequent PGO pose updates',optimized_snapshot_loading=False,first_loop_preview_residual_m=res[0]['preview_translation_m'],preview_translation_m=stats([x['preview_translation_m'] for x in res]),frozen_optimized_translation_m=stats([x['frozen_optimized_translation_m'] for x in res]),preview_rotation_deg=stats([x['preview_rotation_deg'] for x in res]),frozen_optimized_rotation_deg=stats([x['frozen_optimized_rotation_deg'] for x in res]),GT_used=False,scientific_outputs_or_demo_modified=False,full_candidate_trace_reaudited=False,candidate_trace_limitation='Full17379-row trace is unavailable; candidate causality evidence is frozen audit receipts/source plus independently checked retained288 admitted records, not a new exhaustive retrieval run.',browser_validation='NOT_RUN_BROWSER_UNAVAILABLE')
 (out/'audit.json').write_text(json.dumps(result,indent=2)+'\n')
 report=['# Bidirectional demo scientific fidelity re-audit','',f"Overall: **{result['status']}**.",'','The original experiment really is bidirectional causal retrieval. Each arrival queries only the opposite robot database before insertion into its own database; the two directions use separate growing databases. Frozen receipts record1850 R1→R3 and3946 R3→R1 queries. All288 retained admitted records, original query directions, discovery events, original timestamps and pre-query database sizes match the new presentation.15 admitted representatives originate from R1 queries and273 from R3 queries; these counts must not be confused with query counts. Storing every edge as canonical R1/R3 does not make retrieval one-way.','',
 'The presentation is incomplete as an end-to-end mapping demo: it replays accepted discovery events, not all rejected candidates/verification trials, and it does not apply later iSAM2 updates to the displayed global geometry. The common-frame panel applies only the authentic first bridge transform to arrived local geometry. Its288-line overlay is not evidence of288 corrections being applied to the map. The first bridge is R1 KF250 / R3 KF235, not the older K75 bridge KF283 / KF252. The initial transform is correct, but the full-recording shape cannot be presented as the final optimized global map.','',
 f"First bridge preview residual: {res[0]['preview_translation_m']:.12g}m. Across288 constraints, preview translation median/p95={result['preview_translation_m']['median']:.6f}/{result['preview_translation_m']['p95']:.6f}m, versus frozen optimized residuals={result['frozen_optimized_translation_m']['median']:.6f}/{result['frozen_optimized_translation_m']['p95']:.6f}m. Rotation preview median/p95={result['preview_rotation_deg']['median']:.6f}/{result['preview_rotation_deg']['p95']:.6f}deg, versus frozen optimized={result['frozen_optimized_rotation_deg']['median']:.6f}/{result['frozen_optimized_rotation_deg']['p95']:.6f}deg. Exact per-edge comparison is in loop_residual_comparison.csv. The physical matrix residual definition is shared with the frozen backend; no GT enters this comparison.",'',
 'The screenshots alone do not diagnose a transform-direction bug. The initial SE(3) composition passes against the real measurement. Gauge XYZ should not be interpreted as geographic elevation. The tall structure may include pre-existing local odometry vertical variation; this audit does not establish terrain as its cause.','',
 'Recommendation: retain the mode as a clearly named recorded bidirectional discovery/first-alignment preview. Do not use its final shape as optimized Stage22A map evidence. To complete mapping presentation, recover original optimized trajectories and snapshots, or separately authorize deterministic reconstruction with frozen loops, odometry, extrinsic and solver settings. Do not substitute the75-loop trajectory, rescale/flatten geometry, or fabricate future optimized states.','',
 'Scope: read-only audit of frontend sources, frozen receipts and288 admitted records. The unavailable full candidate trace was not independently rerun or reverified; no live browser rendering PASS is claimed. Demo assets, old experiment outputs and backend parameters are unchanged.']
 (out/'FIDELITY_AUDIT.md').write_text('\n'.join(report)+'\n')
 print(json.dumps(result,indent=2))
if __name__=='__main__':main()
