# K75 + GNSS dashboard

Open `/stage20_gnss/` from a server rooted at `demo/`. The original application remains `/stage20_dual_stream/`.

The four panels reuse Stage20 local/global LiDAR assets and add an independent GNSS geographic reference. Headings are20px on desktop; RGB and event details are compact. Play, reset, seek, speed, checkpoint jumps, orbit/pan/zoom, visibility toggles and satellite zoom/fit remain available.

GNSS is strictly display-only. Esri imagery needs network access; failed or timed-out tiles leave the trajectories, scale and attribution visible. `?tiles=off` exercises this fallback without requesting tiles.

Regenerate the sidecar with `scripts/add_stage20_gnss_reference.py`. See `docs/CUMULTI_STAGE20_GNSS_DASHBOARD.md` for exact input, validation and preservation records. Runtime Stage20 map snapshots/RGB are reused by relative URL and are not duplicated.

## Local imagery

Default background is now bundled USGS National Map imagery with exact EPSG3857 bounds in satellite_local.json. No internet required for this background. Fixed coverage/resolution; use Fit after panning beyond it. Original Esri network imagery is a fallback if local assets are unavailable. Attribution reflects the actual provider.
