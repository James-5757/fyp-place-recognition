# Stage20 K75 — GNSS satellite dashboard

The original Stage20 application is preserved. The new entry point is `demo/stage20_gnss/`, served at `http://127.0.0.1:8031/stage20_gnss/`. It reuses the current Stage20 application and saved assets, not progressive_replay_v2.

## Pre-implementation compatibility audit

Reference commit: https://github.com/woshanli351-afk/fyp-lidar-registration/commit/57096023716cbe6258b8dcc736f8c7a24434912a . Inspected `scripts/add_geospatial_replay_data.py` and `demo/progressive_replay_v2/app.js` at that exact commit.

The reference uses a monolithic `trajectories.local` bundle. Stage20 instead has `replay.json`, `local_maps.json`, and saved `states/`. Its5796 schedule rows carry event index, normalized nanoseconds, arriving robot/KF, arrived R1/R3 limits, admitted K, component count and initialization status. Its75 loop events have exact query/candidate IDs and admission event indices. Its original renderer has three horizontal viewports. Those schema/layout differences require an adapter. The reference's percentage-based trajectory growth and nearest-keyframe endpoint search were explicitly not reused.

The source files are `/home/cas/fyp_stage26/outputs/cumulti_v1/12c_dataset_stability/robot1_full_ekf_stability.csv` and the Robot3 equivalent. Source hashes are in `data_validation.json` and `gnss.json`. These existing audit CSVs were read-only; no raw bag processing, new time-nearest search or interpolation was performed.

## Exact GNSS join

Robot1 KF150–1999 yields1850 records. Robot3 KF234–4179 yields3946. All selected IDs exactly match both the Stage20 local trajectory order and arriving event order. Each row's original keyframe timestamp equals that robot's Stage20 origin plus the exact normalized arrival timestamp. Both antenna match statuses must be MATCHED, and gnss_both_valid is parsed strictly rather than using a truthy string conversion. Missing IDs, duplicate IDs, false/missing validity, nonfinite coordinates and clock mismatches are rejected. No invalid match or timestamp mismatch was found.

The reference dual-antenna midpoint is reproduced as the arithmetic mean of the two latitudes/longitudes, retaining floating-point precision. Original keyframe, GNSS bag and header timestamps are retained in the sidecar. Existing audited GNSS-to-keyframe associations are reused; their original nearest-sample offsets are not newly retimed. The overlay is an offline geographic reference, not a claim about online GNSS latency or exact body-frame ground truth.

## Presentation

A separate dashboard adapter positions the unchanged Three.js scenes in a2x2 grid: Robot1 and Robot3 local LiDAR maps above, saved global LiDAR state and satellite reference below. Local poses never inherit GNSS or global corrections. Desktop panel titles use20px text. RGB images, event information and all replay controls remain available with a smaller footprint; technical explanations are collapsed.

The satellite canvas uses Esri World Imagery in Web Mercator, cyan Robot1, orange Robot3, green accepted loop connections, current positions, a metric scale bar and visible linked Esri attribution. Pan, zoom and fit are supported. A128-entry tile cache and8-second stalled-tile fallback keep the reference paths usable when imagery is unavailable; `?tiles=off` provides deterministic offline testing.

The original Stage20 scheduler, selected-state rule, event clock, play rate, availability gating and saved-state loading remain intact. The GNSS view is updated from the successful current seek event: points are prefix-limited by the actual R1/R3 arrived keyframes. Loop lines require the original admission event and both arrived endpoints; endpoint lookup is exact ID only. Rewind replaces the visible prefix and admitted loop list, removing future observations.

K75 is event5792: R1 KF1999 / R3 KF4176,1850/3943 GNSS points. The final three Robot3 frames only appear at FINAL event5795, yielding1850/3946 points. The legacy K10 and K40 jump names correspond to11 and41 actual admitted loops because multiple loops can enter on one event. The dashboard displays actual K and preserves the historical schedule rather than inventing intermediate graph states.

## Validation

`outputs/cumulti_v1/20_gnss_dashboard/data_validation.json` records original hashes for all2129 Stage20 files, including snapshots, replay/local-map data and images. No original file changed. The new folder pins a copy of the installed RGB replay helper because its working-copy bytes differ from the main-branch helper; existing image hold/decode behavior is preserved without editing Stage19 or Stage20. All other reused renderer/controller modules match their committed baseline blobs. `independent_validation.json` independently recomputes every midpoint, tests seven invalid-input cohorts, checks all5796 event arrivals and all75 loop boundaries including rewind, and verifies the unchanged scheduler/clock sections. The generated sidecar is separate from all historical scientific outputs. No retrieval, GICP, loop admission, pose graph, map reconstruction or evaluation was rerun or modified.

`browser_validation.json` records actual UI checks at Before-loop, First-loop, K2, K5, K10, K20, K40, K75 and FINAL, plus Play/Pause, Reset, real RGB decoding, Top/3D, orbit drag, satellite zoom/fit, and forced offline tiles. Esri tiles loaded in the actual browser; fallback retained all final GNSS tracks with tiles disabled. No page error was observed. A1600x1000 desktop breakpoint was tested and the temporary viewport override reset afterward.

LiDAR gauge XYZ and GNSS latitude/longitude are independent views associated by keyframe ID. This work does not georeference the LiDAR cloud or align its axes/heights to GNSS. Existing Stage20 graph/map/evaluation values and historical numerical limitations are unchanged. GNSS is not SLAM ground truth and does not enter Scan Context, GICP, loop admission, initialization or optimization. The robots are separately recorded runs, not a simultaneous physical encounter.

## Reproduce

```powershell
py scripts/add_stage20_gnss_reference.py --stage20 demo/stage20_dual_stream --gnss-root PATH_TO_ORIGINAL_AUDIT_CSVS --output demo/stage20_gnss/gnss.json --report outputs/cumulti_v1/20_gnss_dashboard/data_validation.json
py scripts/validate_stage20_gnss_dashboard.py --root . --gnss-root PATH_TO_ORIGINAL_AUDIT_CSVS
py -m http.server 8031 --bind 127.0.0.1 --directory demo
```

Open `/stage20_gnss/`; the original `/stage20_dual_stream/` remains available. Raw CSVs, satellite tile images, map snapshots and RGB sequences are not duplicated into this change. Use the existing installed Stage20 runtime assets.
