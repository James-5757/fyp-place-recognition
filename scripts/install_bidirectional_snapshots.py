#!/usr/bin/env python3
"""Attach hash-gated optimized assets to the separate discovery presentation."""
import argparse, json, shutil, hashlib
from pathlib import Path

def main():
    ap=argparse.ArgumentParser();ap.add_argument('--root',type=Path,required=True);ap.add_argument('--assets',type=Path,required=True);a=ap.parse_args()
    receipt=json.loads((a.assets/'validation.json').read_text())
    assert receipt['status']=='PASS_BITWISE_ORIGINAL_REPRODUCED' and receipt['trajectory_bitwise_match']
    index=json.loads((a.assets/'index.json').read_text());assert len(index)==320
    manifest=json.loads((a.assets/'snapshot_artifact_manifest.json').read_text())
    for row in manifest['artifacts']:
        p=a.assets/row['path'];assert p.stat().st_size==row['bytes'] and hashlib.sha256(p.read_bytes()).hexdigest()==row['sha256']
    dest=a.root/'demo/stage22a_presentation';replay=json.loads((dest/'replay.json').read_text())
    assert len(replay['events'])==288
    for s in index:
        e=replay['schedule'][s['event_index']];assert (s['K'],s['kf'],s['r3kf'])==(e[6],e[4],e[5]) and s['normalized_ns']==e[1]
    shutil.copytree(a.assets/'states',dest/'states',dirs_exist_ok=True)
    replay['states']=index;replay['presentation']='Frozen bidirectional discovery; reproduced original persistent iSAM2 trajectory (historical SHA256 match). Saved optimized states are held between recorded checkpoints. No future-state interpolation.'
    bounds={s['file']:{'global':s['bounds']} for s in index};bounds['FINAL.json']=bounds[index[-1]['file']];bounds['FINAL_STREAM_END.json']=bounds['FINAL.json']
    for name,value in [('replay.json',replay),('bounds.json',bounds)]:
        (dest/name).write_text(json.dumps(value,separators=(',',':'))+'\n',encoding='utf-8',newline='\n')
    print('PASS: 320 hash-verified optimized snapshots installed')
if __name__=='__main__':main()
