# Local GNSS imagery (2026-12-02)

Esri tile/export requests returned403 in the current network. Downloaded a1024x1024 public USGS National Map orthoimagery JPEG (345876bytes), after checking the official USGSImageryOnly MapServer metadata. satellite_local.json preserves exact EPSG3857 extent, source export URL, dimensions, SHA256 and provider metadata. The static geographical image is independent of recording time; no current/live or acquisition-date match is claimed.

The shared renderer now loads this same-origin image before attempting network tiles, projects its EPSG3857 bbox into the unchanged Web-Mercator GNSS pixel coordinates, and retains scale bar/pan/zoom and exact arrived-only GNSS/loop logic. Source attribution is USGS, not Esri. The finite cached region has fixed resolution; panning outside it displays an explicit Fit hint. Original Esri tiles remain a fallback only if local assets fail. ?tiles=off still disables imagery. No GNSS/SLAM poses, loop admissions, scientific outputs or optimizer were modified.

Browser observed at FINAL75: USGS_LOCAL,ready1,failed0,loading0,fallback=false;1850 Robot1 and3946 Robot3 points. Actual screenshot confirms image and GNSS overlay. Metadata/image bounds and dimensions validated. External-image failure recovery is no longer required for the normal local-image route.
