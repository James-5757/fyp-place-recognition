#!/usr/bin/env python3
"""Collect immutable non-GT inputs for the separate Batch LM presentation."""
import argparse,shutil
from pathlib import Path
a=argparse.ArgumentParser();a.add_argument('--root',type=Path,default=Path('.'));a.add_argument('--output',type=Path,required=True);z=a.parse_args();z.output.mkdir(parents=True,exist_ok=False)
files={'replay.json':'demo/stage20_dual_stream/replay.json','local_maps.json':'demo/stage20_dual_stream/local_maps.json','clean_local_trajectory.csv':'outputs/cumulti_v1/12d_clean_backend/clean_local_trajectory.csv','loops.csv':'outputs/cumulti_v1/12d_clean_backend/ordered_rank1_clean_loops.csv','lm_policy.json':'outputs/cumulti_v1/20_dual_stream/clean_gtsam_solver_policy.json','historical_batch.csv':'outputs/cumulti_v1/20_dual_stream/incremental_vs_batch_diagnostics.csv'}
for dest,src in files.items():shutil.copyfile(z.root/src,z.output/dest)
print('Prepared frozen inputs; runner records their SHA256 before optimization')
