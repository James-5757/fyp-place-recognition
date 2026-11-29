# Bidirectional optimized-map replay restoration

The missing original runtime files were not recovered. Instead the original frozen Stage22A persistent iSAM2 computation was reproduced in the isolated /home/cas/.venvs/fyp_gtsam environment, without changing parameters or rerunning Scan Context/GICP. The final 5,796-row trajectory is byte-for-byte identical to its historical SHA256: ae33a242fe4e6dfdeb03c05124512f4d6042b8905b6c3e7428d06d7b41f4cc5b. All 288 loop residuals agree within 2.23e-16 in their respective units. This resolves the initial-alignment-only limitation documented at e026165; that historical audit remains intact.

There are 5,796 nodes, 5,794 odometry edges, 288 admitted loops and 6,083 factors including the prior. Reproduction/export took 162.121376 seconds; this is not the historical scientific solver timing. The first bridge is R1 KF250 ↔ R3 KF235, not Stage20's first bridge. The admitted loops comprise 15 R1-triggered and 273 R3-triggered representatives, distinct from the 1,850/3,946 query counts.

The dashboard now loads 320 actual recorded incremental estimates, including every loop-admission event, periodic states and final stream completion. Global geometry is held at the latest saved state no later than the replay event. Local trajectories and original RGB/GNSS observations continue on their own arrived-only clocks. No future poses or morphing are used. Intermediate global states contain deterministic subsets capped at 2,500 points per robot; the final state at 10,000 per robot. The renderer uses float32 GPU coordinates, while saved pose/point arrays preserve float64 source coordinates. Binary packing is lossless except deterministic display point selection.

Map points are existing authentic sampled LiDAR chunks reprojected using X_optimized(k) inverse(X_local(k)). These are presentation samples, not a claim of recovery or bytewise identity of the missing original dense PLY maps. No smoothing, gravity/GT alignment or Stage20 K75 geometry substitution was applied. Scientific gauge tilt and existing numerical/accuracy limitations remain. A correct reproduction does not establish SLAM accuracy or live operation.

Validation: all 320 binary states and 640 artifact hashes checked; all poses finite and unit quaternion, exact original timestamps/keyframe prefixes, all 5,796 event cohorts and 288 endpoint arrivals checked, final poses match original CSV, rewind/cache behavior passes. Native Chrome checks confirm initial independent maps, first loop, K75, final K288, RGB and satellite imagery; playback advanced K75 to K106 and pause/rewind worked. Full-duration uninterrupted browser playback and detailed FPS benchmarking were not run. Screenshots and browser evidence are in this output directory. The original Stage20 runtime asset hashes remain unchanged.

## Reproduce

Use a Linux environment matching Python3.10.20, GTSAM4.2, NumPy1.26.4, pandas2.3.3, SciPy1.15.3. Runtime local LiDAR/RGB presentation assets must be installed separately; large binaries are intentionally excluded from Git.

```sh
python scripts/prepare_bidirectional_restore_inputs.py --root . --destination /scratch/22a-inputs
python scripts/restore_bidirectional_backend.py --inputs /scratch/22a-inputs --out /scratch/22a-reproduced
python scripts/pack_bidirectional_snapshots.py --source /scratch/22a-reproduced --out /scratch/22a-packed
python scripts/install_bidirectional_snapshots.py --root . --assets /scratch/22a-packed
node scripts/validate_stage22a_presentation.cjs .
python -m http.server 8031 --directory demo
```

Open /showcase/ or /stage22a_presentation/. The old initial-only exporter is guarded against overwriting this optimized presentation. Frozen scientific outputs, historical fidelity audit and original Stage20 files are preserved. New receipts are under outputs/cumulti_v1/22a_backend_restoration/. The standalone Stage20 Netlify package is unchanged; the combined showcase package includes the new runtime states. Hosting publication is separate from preparing the upload bundle.
