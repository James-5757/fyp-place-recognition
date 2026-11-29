# Bidirectional demo scientific fidelity re-audit

Overall: **PARTIAL_SCIENTIFIC_PRESENTATION_NOT_OPTIMIZED_MAP**.

The original experiment really is bidirectional causal retrieval. Each arrival queries only the opposite robot database before insertion into its own database; the two directions use separate growing databases. Frozen receipts record1850 R1→R3 and3946 R3→R1 queries. All288 retained admitted records, original query directions, discovery events, original timestamps and pre-query database sizes match the new presentation.15 admitted representatives originate from R1 queries and273 from R3 queries; these counts must not be confused with query counts. Storing every edge as canonical R1/R3 does not make retrieval one-way.

The presentation is incomplete as an end-to-end mapping demo: it replays accepted discovery events, not all rejected candidates/verification trials, and it does not apply later iSAM2 updates to the displayed global geometry. The common-frame panel applies only the authentic first bridge transform to arrived local geometry. Its288-line overlay is not evidence of288 corrections being applied to the map. The first bridge is R1 KF250 / R3 KF235, not the older K75 bridge KF283 / KF252. The initial transform is correct, but the full-recording shape cannot be presented as the final optimized global map.

First bridge preview residual: 7.94410929039e-15m. Across288 constraints, preview translation median/p95=45.898339/85.714856m, versus frozen optimized residuals=0.091199/0.287267m. Rotation preview median/p95=46.026839/87.661094deg, versus frozen optimized=0.297010/1.235870deg. Exact per-edge comparison is in loop_residual_comparison.csv. The physical matrix residual definition is shared with the frozen backend; no GT enters this comparison.

The screenshots alone do not diagnose a transform-direction bug. The initial SE(3) composition passes against the real measurement. Gauge XYZ should not be interpreted as geographic elevation. The tall structure may include pre-existing local odometry vertical variation; this audit does not establish terrain as its cause.

Recommendation: retain the mode as a clearly named recorded bidirectional discovery/first-alignment preview. Do not use its final shape as optimized Stage22A map evidence. To complete mapping presentation, recover original optimized trajectories and snapshots, or separately authorize deterministic reconstruction with frozen loops, odometry, extrinsic and solver settings. Do not substitute the75-loop trajectory, rescale/flatten geometry, or fabricate future optimized states.

Scope: read-only audit of frontend sources, frozen receipts and288 admitted records. The unavailable full candidate trace was not independently rerun or reverified; no live browser rendering PASS is claimed. Demo assets, old experiment outputs and backend parameters are unchanged.
