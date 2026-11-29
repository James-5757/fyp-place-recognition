#!/usr/bin/env python3
"""Collect frozen files and verify historical receipts before isolated replay."""
import argparse,json,hashlib
from pathlib import Path

def main():
    p=argparse.ArgumentParser();p.add_argument('--root',type=Path,required=True);p.add_argument('--destination',type=Path,required=True);a=p.parse_args()
    root=a.root;receipt=root/'outputs/cumulti_v1/22a_backend_restoration'
    sources={
        'clean_local_trajectory.csv':'outputs/cumulti_v1/12d_clean_backend/clean_local_trajectory.csv',
        'stable_segment_selection.json':'outputs/cumulti_v1/12c_dataset_stability/stable_segment_selection.json',
        **{n:'outputs/cumulti_v1/22a_online_frontend/'+n for n in ['first_online_bridge.json','online_backend_policy.json','online_loop_residuals.csv','online_verified_loops.csv']},
        'local_maps.json':'demo/stage20_dual_stream/local_maps.json',
        'replay.json':'demo/stage20_dual_stream/replay.json',
        'historical_targets.json':'outputs/cumulti_v1/22a_backend_restoration/historical_targets.json',
    }
    hashes=json.loads((receipt/'input_hashes.json').read_text());content={}
    for name,rel in sources.items():
        data=(root/rel).read_bytes();expected=hashes[name]
        if hashlib.sha256(data).hexdigest()!=expected:data=data.replace(b'\r\n',b'\n')
        assert hashlib.sha256(data).hexdigest()==expected,(name,'frozen input differs; stop')
        content[name]=data
    a.destination.mkdir(parents=True,exist_ok=False)
    for name,data in content.items():(a.destination/name).write_bytes(data)
    (a.destination/'input_hashes.json').write_bytes((receipt/'input_hashes.json').read_bytes())
    print('PASS: all frozen input hashes match')
if __name__=='__main__':main()
