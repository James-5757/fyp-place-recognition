# Frozen75 Batch LM presentation

Independent URL: /stage20_batch_lm/. The existing /stage20_gnss/ iSAM2 and /stage22a_presentation/ bidirectional pages are unchanged. This new desktop dashboard reuses the four-panel LiDAR/GNSS layout, original RGB observations, orbit controls, own-clock timestamps,5796 arrival events and75 archived constraints. It is not new online retrieval or live SLAM.

The original Stage20 saved Batch CSVs were unavailable. A separate prefix-solving runner rebuilt105 initialized checkpoints from the exact Stage20 schedule, Stage12D local LiDAR odometry and frozen75 measurements. Before first bridge, the global map remains unaligned. At every checkpoint, solve all arrived nodes and admitted factors with GTSAM4.2 LevenbergMarquardtOptimizer; initialize from the original first-bridge common-frame odometry (not from iSAM2 or future batch results). Use the frozen default100-iteration limit,1e-5 relative/absolute tolerances, sigma5deg/1m, Huber1.345 for loops, nonrobust odometry and1e-6 Robot1KF150 prior. No GT, SC/GICP rerun, retuning, smoothing, gravity alignment or modifications of historical outputs.

All105 solves returned finite poses and decreasing objectives, with no iteration-cap hits. Final:5796nodes,5794odometry,75loops,1prior=5870factors. Final objective23.840383645478493,7iterations. Total independent solve/export wall time56.973337s; LM-only accumulated26.170941s; final solve0.373690s. These are new presentation-extraction timings, not replacements for historical scientific timings or an accuracy comparison with iSAM2. Historical11-checkpoint objectives match to maximum relative difference1.54321e-14. Final5796 positions agree with the historical Stage12D batch reference to4.92017e-9m maximum, without alignment.

Maps are deterministic display subsets of original local LiDAR chunks reprojected by X_batch(k) inverse(X_local(k)), up to2500points/robot while progressing,10000 at final. This preserves original XYZ/gauge tilt and source colors; it does not claim to recover the missing full-resolution historical PLYs. Every snapshot uses only its arrived prefix. State geometry is held between actual solves, never morphed. Independent local maps remain unchanged. RGB/GNSS stay on the same per-robot normalized recorded timeline. Satellite imagery requires internet; GNSS does not enter graph construction.

Automated validation exercises the actual frontend state decoder for all105states, all5796 event cohorts,75constraint endpoint arrivals, finite/unit quaternions and artifact SHA256. Browser checks through native Chrome confirm initial separate maps and the final complete Batch LM map with RGB and GNSS. final_batch_lm.png is the actual browser screenshot. Full uninterrupted playback, automated browser failure injection and camera drag benchmarking were not run. The user interacted with the browser during the additional rewind check; that check was not claimed as a browser PASS.

## Reproduce

Use the isolated Linux /home/cas/.venvs/fyp_gtsam environment (Python3.10.20, GTSAM4.2, NumPy1.26.4,pandas2.3.3,SciPy1.15.3). Runtime LiDAR/RGB display assets must be present; large states stay server/local only and are distributed in the standalone upload bundle.

```sh
python scripts/prepare_batch_lm_demo_inputs.py --root . --output /scratch/batch-inputs
python scripts/build_batch_lm_demo.py --inputs /scratch/batch-inputs --output /scratch/batch-output
# Copy batch-output/states/, replay.json, bounds.json into demo/stage20_batch_lm/.
# Copy batch-output lightweight receipts into outputs/cumulti_v1/20_batch_lm_demo/.
node scripts/validate_batch_lm_demo.cjs .
python -m http.server 8031 --bind 127.0.0.1 --directory demo
```

Open /stage20_batch_lm/. The standalone deployment/stage20-batch-lm-netlify.zip contains this page and the original iSAM2 page for the top-right comparison link. It does not replace the other ZIPs or publish a new site automatically. Frozen inputs, original outputs and existing demo files are retained. PASS means functional prefix-solve/presentation validation; it is not GT accuracy or live-system certification.
