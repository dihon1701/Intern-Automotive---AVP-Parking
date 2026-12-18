# NEW_MAP_02 DSU Exporter Reproducibility

## Input
- Model SHA256: 4da00eb7c9c578d16090f0ae2ca430d436a14b2de662e673ace49820319b1051
- Topology SHA256: 89e4014212eb724866f829c000ee7c0eaeff2059e4e53f315fc192f92be190c1

## OSM Output
- SHA256: 22e2dd897d4ec96751543dede8fdff3c516fcbb31da864dc43ecaee519e60acc
- Size: 3,107,098 bytes
- Independent exports: 2
- Byte-identical: PASS

## Export Validation
- Lanelets: 76
- Areas: 8
- DSU tokens: 20,152
- Unique Point3d identities: 19,296
- Expected/actual following edges: 74/74
- Missing/extra edges: 0/0
- Geometry round-trip max error: 7.801529474202983e-07 m
- RoutingGraph validity errors: 0
- Export checks: 10/10 PASS

## Validation Report Comparison
- JSON semantic content: identical
- Differences: metadata absolute paths only
- Validation values: identical

## Conclusion
DSU builder to Lanelet2 exporter integration is reproducible
for NEW_MAP_02. OSM artifacts are byte-identical across
independent runs.

This is an isolated experiment. No Phase6 release candidate
or production pipeline files were modified.
