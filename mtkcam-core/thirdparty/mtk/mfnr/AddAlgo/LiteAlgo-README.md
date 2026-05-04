# MFNRAlgo-lite + RawConditioner

This folder now contains a production-oriented split for MTK MFNR integration:

- `MFNRAlgo-lite`: decision-layer logic before MTK native MFNR/MFB
- `RawConditioner`: lightweight RAW preconditioning before MFNR decision and platform handoff

The design goal is to keep the MTK native multi-frame execution path in charge of the heavy work, while reducing front-half latency and keeping module boundaries clear.

## Files

- `MFNRTypes.h`
  Shared lightweight data types (`RawFrame`, `FrameMetadata`, `FrameInput`) used by both `MFNRAlgo-lite` and `RawConditioner`
- `MFNRAlgoLite.h`
  Public interfaces for the lite decision module
- `MFNRAlgoLite.cpp`
  Frame selection, blend ordering, platform coupling output, low-resolution global alignment, lightweight motion scoring, and debug-only dump support
- `RawConditioner.h`
  Public interfaces for the RAW preconditioning module
- `RawConditioner.cpp`
  Lightweight RAW correction pipeline for row/column noise, stripe suppression, hot pixel repair, black level residual correction, gain-aware normalization, and very light high-frequency anomaly suppression
- `CMakeLists.txt`
  Minimal standalone build file for this folder

## MFNRAlgo-lite responsibilities

Kept:

- frame selection
- blend ordering
- MTK platform control output
- low-resolution global alignment
- lightweight motion scoring
- debug dump, only when debug switch is enabled

Removed:

- tile motion
- full warp for production path
- local temporal fuse
- heavy pre-denoised RAW generation in the front-half path

The intended mapping to MTK platform flow remains at the `MFNRImpl / MFNRCapability` decision layer, not as a raw provider replacement.

Typical output mapping:

- `platform.selectedFrameCount` -> request count / selected frames
- `platform.frameDecisions` -> base/ref/blend order
- `platform.nvramQueryIndex` -> MFNR tuning query index
- `platform.tuningIndexHint` -> tuning hint
- `platform.mfbMode` -> MFB mode
- `platform.frontDummy / postDummy` -> dummy frame settings
- `platform.requirePureRaw` -> RAW type requirement
- `platform.requireRrzo` -> RRZO requirement

## RawConditioner responsibilities

`RawConditioner` is intentionally light. It is not a main denoiser. It should preserve:

- original texture structure
- cross-frame brightness relationship
- overall noise-statistics shape

Enabled operations:

- row noise correction
- column noise correction
- light banding / stripe suppression
- hot pixel / defective pixel repair
- black level residual correction
- gain-aware normalization with limited local effect
- very light high-frequency anomaly suppression
- luma-segmented per-channel noise modeling (dark/bright split + ISO scaling)
- local chroma-ratio consistency constraint (R/G, B/G)
- tile scene grading (texture + brightness + motion)
- persistent defect map for stable hot-pixel handling
- lightweight quality guard loop (dark chroma + edge-loss fallback)
- high-contrast boundary guard to protect black-white transitions
- post dark-chroma stabilization for low-luma color-noise control
- post residual soft-threshold shrink for flat-area noise reduction
- CFA-aware per-channel strength control (R/Gr/Gb/B)
- metadata coupling (black-level + white-balance) for adaptive thresholds
- burst-local temporal consistency (EMA) for post-pass strength
- residual quantile adaptation (P50/P90) for scene-adaptive shrink thresholds
- conservative input-shaper mode with post-pass rollback guard

Recommended pipeline position:

`RAW burst -> RawConditioner -> MFNRAlgo-lite -> MTK native MFNR/MFB -> later refine`

### Conservative gain default (current)

To avoid JPEG regression by default, RawConditioner now starts from a conservative preset:

- keep `HotPixelRepair` as primary active module (high ISO / long exposure gate)
- default off: row/column correction, black residual correction, gain-aware normalization, high-frequency suppression, dark-chroma stabilization, residual shrink
- tighter rewrite guard (`maxRewriteRatio=0.02`, `maxStrongRewriteRatio=0.006`)
- stricter RawConditioner gate (`isoExposureGateMinIso=400`, `isoExposureGateMinExposureMs=10`)

Recommended bring-up order for A/B:

1. hotpixel only (baseline)
2. add one module per run
3. evaluate JPEG first (dark chroma / edge / texture / latency), then check RAW stats

### Bayer pattern source

`RawConditioner` no longer assumes fixed RGGB. Bayer pattern is carried in `FrameMetadata.bayerPattern` and should be filled by platform side with priority:

1. request metadata (`MTK_SENSOR_INFO_COLOR_FILTER_ARRANGEMENT`)
2. sensor static metadata fallback
3. debug property fallback (`vendor.debug.mfnralgo.bayer_pattern`)

### RawConditioner tuning file

`MFNRImpl` supports loading RawConditioner config from a single file (key=value):

- `/data/vendor/camera_dump/rawconditioner_tuning.conf`

Control properties:

- `vendor.debug.rawcond.tuning_enable` (`1` by default)
- `vendor.debug.rawcond.tuning_log` (`1` by default)

Common keys:

- existing: `hotPixelThreshold`, `gainNormalizationStrength`, `highFrequencyStrength`, `maxRewriteRatio`, `maxStrongRewriteRatio`, etc.
- texture-aware: `enableTextureAwareControl`, `lowTextureRatioThreshold`, `highTextureRatioThreshold`, `lowTextureDarkStrengthScale`, `highTextureEdgeProtectBoost`
- debug/dump: `enableDebugDump`, `debugDumpDir`

Full key template:

- `mtkcam-core/thirdparty/mtk/mfnr/AddAlgo/RawConditioner/rawconditioner_tuning.conf.example`

### Runtime stats log

RawConditioner summary log now includes:

- `rewriteRatio`
- `strongRewriteRatio`
- `channelSigma` (R/Gr/Gb/B)
- `tileNoise`
- `darkChromaStab` (pixel count)
- `residualShrink` (pixel count)
- `boundaryScale` (average boundary guard scale)
- `residualP50/P90`
- `temporalScale(dark/res)`
- `postPassRewrite`
- `postPassFallback`

## Build

```bash
cd D:/MFNRAlgo
cmake -S . -B build
cmake --build build
```

## Notes

- `MFNRAlgo-lite` keeps only low-cost alignment and motion reasoning in the front-half path.
- `RawConditioner` should remain conservative. If it becomes a strong denoiser, it may disturb MTK native MFNR alignment and fusion behavior.
- `debugAlignedRaw` in `MFNRAlgo-lite` is generated only for debug use. It is not part of the production handoff contract.
