#pragma once

#include "../MFNRTypes.h"

#include <string>
#include <vector>

namespace mfnr {
namespace precondition {

struct ConditionerConfig {
    bool enableRowColumnCorrection = false;
    float rowCorrectionStrength = 0.18f;
    float columnCorrectionStrength = 0.12f;
    float maxRowOffset = 12.0f;
    float maxColumnOffset = 8.0f;

    bool enableStripeSuppression = true;
    float stripeSuppressionStrength = 0.20f;

    bool enableHotPixelRepair = true;
    float hotPixelThreshold = 112.0f;
    bool enableHotPixelHighIsoOnly = true;
    float hotPixelMinIso = 900.0f;
    float hotPixelMinExposureMs = 10.0f;
    bool hotPixelGateUseAnd = false;
    int hotPixelRepairMaxThreads = 0;    // 0: auto
    int hotPixelRepairRowBlock = 64;     // rows per task block

    bool enableBlackLevelResidualCorrection = false;
    float maxBlackLevelResidual = 8.0f;
    // Cross-frame RAW signal normalization for burst consistency.
    bool enableCrossFrameSignalNormalize = true;
    float signalNormalizeStrength = 0.68f;
    float signalNormalizeDarkPercentile = 0.20f;
    float signalNormalizeMidPercentile = 0.50f;
    float signalNormalizeMaxScaleDelta = 0.12f;
    float signalNormalizeMaxOffset = 12.0f;
    bool signalNormalizeApplyToBase = false;

    bool enableGainAwareNormalization = false;
    float gainAnchor = 4.0f;
    float gainNormalizationStrength = 0.24f;
    float maxGainAdjustment = 22.0f;

    bool enableHighFrequencySuppression = false;
    float highFrequencyThreshold = 52.0f;
    float highFrequencyStrength = 0.23f;
    float maxHighFrequencyAdjustment = 16.0f;
    float highFrequencyMinWritebackDelta = 1.50f;

    // Dark-region protection and channel-consistency controls.
    bool enableDarkRegionProtection = true;
    float darkProtectionSigma = 6.0f;
    float colorConsistencyStrength = 0.7f;  // [0,1], higher preserves RB/G consistency
    bool enableLocalChromaRatioConstraint = true;
    float chromaRatioConstraintStrength = 0.60f;
    float chromaRatioDeltaLimit = 0.12f;
    float chromaRatioMinGreen = 8.0f;

    // Tile-level temporal smoothing for per-frame noise estimation.
    float tileTemporalSmoothing = 0.6f;  // EMA alpha for previous frame tile noise map
    int analysisSampleStep = 2;           // sample stride for coarse noise/texture/luma analysis
    bool enableTileSceneGrading = true;
    float sceneDarkLumaThreshold = 64.0f;
    float sceneDarkLowTextureScale = 0.78f;
    float sceneDarkHighTextureScale = 0.90f;
    float sceneBrightLowTextureScale = 1.05f;
    float sceneBrightHighTextureScale = 0.95f;
    float sceneHighMotionThreshold = 0.35f;
    float sceneHighMotionScale = 0.85f;

    // Luma-segmented noise model.
    float noiseModelLumaPivot = 64.0f;
    float darkChannelSigmaBoost = 1.25f;
    float brightChannelSigmaScale = 0.90f;
    float isoSigmaReference = 800.0f;
    float isoSigmaScaleStrength = 0.20f;

    // Safety fallback when too many pixels are rewritten.
    float maxRewriteRatio = 0.055f;
    float maxStrongRewriteRatio = 0.016f;

    // Texture-aware strength/edge control for dark scenes.
    bool enableTextureAwareControl = true;
    float lowTextureRatioThreshold = 0.70f;
    float highTextureRatioThreshold = 1.40f;
    float lowTextureDarkStrengthScale = 0.55f;
    float highTextureEdgeProtectBoost = 0.35f;

    // CFA-aware per-channel global strength scale (R, Gr, Gb, B).
    float cfaStrengthScaleR = 1.05f;
    float cfaStrengthScaleGr = 0.95f;
    float cfaStrengthScaleGb = 0.95f;
    float cfaStrengthScaleB = 1.05f;

    // Metadata coupling (WB/black-level) weights.
    float wbThresholdInfluence = 0.25f;
    float blackLevelSigmaInfluence = 0.20f;

    // Temporal strength consistency (burst local EMA).
    bool enableTemporalConsistency = true;
    float temporalConsistencyAlpha = 0.65f;
    float temporalDarkChromaMinScale = 0.75f;
    float temporalDarkChromaMaxScale = 1.25f;
    float temporalResidualMinScale = 0.80f;
    float temporalResidualMaxScale = 1.25f;

    bool enableDirectionalHfSuppression = true;
    float directionalHfEdgePreserve = 0.55f;

    // Boundary-guard for high-contrast transitions (e.g. black-white edge).
    bool enableBoundaryGuard = true;
    float boundaryGradientThreshold = 96.0f;
    float boundaryProtectionStrength = 0.65f;
    float boundaryMinScale = 0.25f;

    // Persistent defect map for stable hot-pixel handling.
    bool enablePersistentDefectMap = true;
    int persistentDefectHitThreshold = 3;
    int persistentDefectMaxCount = 15;
    int persistentDefectDecayStep = 1;
    float persistentDefectPullBoost = 0.25f;

    // Lightweight quality guard loop.
    bool enableQualityGuard = true;
    float qualityGuardDarkChromaThreshold = 16.0f;
    float qualityGuardChromaIncreaseThreshold = 0.25f;
    float qualityGuardEdgeLossThreshold = 0.15f;
    float qualityGuardMaxBlendBack = 0.35f;
    float qualityGuardDarkLumaThreshold = 72.0f;

    // Post passes for subjective quality (dark chroma and flat-area noise).
    bool enableDarkChromaStabilization = true;
    float darkChromaStabilizationStrength = 0.52f;
    float darkChromaLumaThreshold = 80.0f;
    float darkChromaMaxAdjustment = 20.0f;
    float darkChromaMinWritebackDelta = 1.40f;

    bool enableResidualShrink = true;
    float residualShrinkStrength = 0.36f;
    float residualShrinkSigmaMul = 1.10f;
    float residualShrinkMaxAdjustment = 18.0f;
    float residualShrinkMinWritebackDelta = 1.35f;
    bool enableResidualQuantileAdaptation = true;
    float residualQuantileP50Scale = 1.10f;
    float residualQuantileSpanInfluence = 0.35f;

    // Direct RAW denoise pass for dark flat regions.
    bool enableDarkFlatDenoise = true;
    float darkFlatDenoiseStrength = 0.45f;
    float darkFlatLumaThreshold = 170.0f;
    float darkFlatGradientThreshold = 38.0f;
    float darkFlatMaxAdjustment = 16.0f;
    float darkFlatMinPull = 1.90f;
    float darkFlatMinWritebackDelta = 1.70f;
    bool darkFlatApplyToRefFrames = false;

    // Lightweight Bayer-domain RAW denoise. It only uses same-color CFA samples,
    // preserves high-contrast edges, and is safe for online capture timing.
    bool enableFastBayerDenoise = true;
    float fastBayerDenoiseStrength = 0.24f;
    float fastBayerDenoiseDarkLumaThreshold = 300.0f;
    float fastBayerDenoiseLumaThreshold = 760.0f;
    float fastBayerDenoiseBrightLumaThreshold = 1250.0f;
    float fastBayerDenoiseDarkStrengthScale = 0.95f;
    float fastBayerDenoiseMidStrengthScale = 0.45f;
    float fastBayerDenoiseBrightStrengthScale = 0.08f;
    float fastBayerDenoiseIsoStart = 400.0f;
    float fastBayerDenoiseIsoFull = 1600.0f;
    float fastBayerDenoiseExposureStartMs = 8.0f;
    float fastBayerDenoiseExposureFullMs = 25.0f;
    float fastBayerDenoiseLowLightMinScale = 0.45f;
    float fastBayerDenoiseLowLightMaxScale = 1.00f;
    float fastBayerDenoiseGradientThreshold = 42.0f;
    float fastBayerDenoiseHardEdgeThreshold = 115.0f;
    float fastBayerDenoiseMaxAdjustment = 10.0f;
    float fastBayerDenoiseMinDelta = 2.80f;
    float fastBayerDenoiseRefStrengthScale = 0.55f;
    float fastBayerDenoiseRedBlueScale = 0.45f;
    int fastBayerDenoiseFrameStride = 1;
    int fastBayerDenoiseMaxFrameMs = 650;
    float fastBayerDenoiseMaxRewriteRatio = 0.120f;
    float fastBayerDenoiseMaxStrongRewriteRatio = 0.030f;

    // Conservative input-shaper mode (safety-first).
    bool enableInputShaperMode = true;
    float inputShaperStrengthScale = 0.75f;
    float inputShaperMinIsoForPostPass = 800.0f;
    float inputShaperEdgeHardThreshold = 140.0f;
    float inputShaperMaxPostPassRewriteRatio = 0.012f;
    float inputShaperMaxPostPassEdgeLoss = 0.08f;
    bool inputShaperLightRefFrames = true;
    bool inputShaperDisablePersistentDefectMap = true;
    // Base-frame fast path in input-shaper mode.
    // Keep lightweight correction, disable heavy denoise-style passes by default.
    bool inputShaperBaseFastPath = true;
    bool inputShaperBaseEnableBlackLevelResidual = false;
    bool inputShaperBaseEnableRowColumn = false;
    bool inputShaperBaseEnableHotPixel = true;
    float inputShaperBaseGainNormalizationScale = 0.72f;
    float inputShaperBaseMaxGainAdjustmentScale = 0.70f;
    float inputShaperBaseHighFrequencyScale = 0.68f;
    float inputShaperBaseMaxHighFrequencyAdjustmentScale = 0.66f;
    float inputShaperBaseDarkFlatStrengthScale = 0.18f;
    float inputShaperBaseDarkFlatMaxAdjustment = 6.0f;
    bool inputShaperBaseEnableDarkChroma = true;
    float inputShaperBaseDarkChromaStrengthScale = 1.15f;
    bool inputShaperBaseEnableResidualShrink = true;
    float inputShaperBaseResidualShrinkStrengthScale = 0.40f;
    float inputShaperBaseResidualShrinkMaxAdjustment = 10.0f;
    float inputShaperBasePostPassRewriteRatio = 0.080f;
    float inputShaperBasePostPassEdgeLoss = 0.18f;

    // Online capture safety controls. These defaults favor stable JPEG output;
    // lab-only slow passes can still be enabled through debug properties.
    bool captureSafeMode = true;
    int captureMaxRunMs = 1800;
    int captureMaxFullFrames = 1;
    int captureMaxLightRefFrames = 0;
    bool enableFastDarkFlatDenoise = true;

    // ISO/exposure gate for enabling RawConditioner processing.
    bool enableIsoExposureGate = true;
    float isoExposureGateMinIso = 400.0f;
    float isoExposureGateMinExposureMs = 10.0f;
    bool isoExposureGateUseAnd = false;

    bool enableDebugDump = false;
    std::string debugDumpDir = "/data/vendor/camera_dump/mfnralgo/rawconditioner";
    // 0 means unlimited.
    int debugDumpMaxFrames = 0;
    int debugDumpFrameStride = 1;
    bool debugDumpPgm = false;
    bool debugDumpRaw = true;
};

struct DebugStats {
    float estimatedBlackResidual = 0.0f;
    float maxAppliedRowOffset = 0.0f;
    float maxAppliedColumnOffset = 0.0f;
    float meanAppliedRowOffset = 0.0f;
    float meanAppliedColumnOffset = 0.0f;
    int repairedHotPixels = 0;
    int suppressedHighFrequencyPixels = 0;
    int hotPixelThreadCount = 0;
    float frameIso = 0.0f;
    float frameExposureMs = 0.0f;
    int rawCondGatePassed = 1;
    int hotPixelGatePassed = 1;
    int rawColorMetadataReady = 1;
    int metadataSafeBypass = 0;
    int signalNormalizeApplied = 0;
    float rewriteRatio = 0.0f;
    float strongRewriteRatio = 0.0f;
    float signalAnchorDark = 0.0f;
    float signalAnchorMid = 0.0f;
    float signalCurrentDark = 0.0f;
    float signalCurrentMid = 0.0f;
    float signalNormalizeScale = 1.0f;
    float signalNormalizeOffset = 0.0f;
    std::array<float, 4> channelSigma = {1.0f, 1.0f, 1.0f, 1.0f};
    float tileNoise = 1.0f;
    float darkChromaBefore = 0.0f;
    float darkChromaAfter = 0.0f;
    float edgeLossRatio = 0.0f;
    float qualityGuardBlendBack = 0.0f;
    float rewriteCapBlendBack = 0.0f;
    int darkChromaStabilizedPixels = 0;
    int residualShrinkPixels = 0;
    int fastBayerDenoisedPixels = 0;
    int fastBayerDenoiseAborted = 0;
    int darkFlatDenoisedPixels = 0;
    float boundaryGuardAvgScale = 1.0f;
    float residualQuantileP50 = 0.0f;
    float residualQuantileP90 = 0.0f;
    float temporalDarkChromaScale = 1.0f;
    float temporalResidualScale = 1.0f;
    int analysisSampleStep = 1;
    long long hotPixelRepairCostMs = 0;
    int postPassFallbackCount = 0;
    float postPassRewriteRatio = 0.0f;
    int postPassDarkChromaFallback = 0;
    int postPassResidualFallback = 0;
    float postPassDarkChromaRewriteRatio = 0.0f;
    float postPassDarkChromaEdgeLoss = 0.0f;
    float postPassResidualRewriteRatio = 0.0f;
    float postPassResidualEdgeLoss = 0.0f;
};

struct RunInput {
    std::vector<mfnr::coupled::FrameInput> frames;
};

struct RunOutput {
    std::vector<mfnr::coupled::RawFrame> conditionedFrames;
    std::vector<DebugStats> debugStats;
};

class RawConditioner {
public:
    RawConditioner();
    explicit RawConditioner(ConditionerConfig config);

    RunOutput run(const RunInput& input) const;

private:
    ConditionerConfig mConfig;
};

}  // namespace precondition
}  // namespace mfnr
