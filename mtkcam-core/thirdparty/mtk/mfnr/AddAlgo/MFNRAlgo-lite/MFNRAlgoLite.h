#pragma once

#include "../MFNRTypes.h"

#include <string>
#include <vector>

namespace mfnr {
namespace coupled {

enum class MfbMode {
    Off = 0,
    Mfll = 1,
    Ais = 2,
};

struct AlignmentConfig {
    int pyramidLevels = 3;
    int searchRadius = 8;
    int patchRadius = 4;
    int sampleStep = 4;
    int motionSampleStep = 2;
};

struct MotionScoreConfig {
    float diffThreshold = 96.0f;
    float motionThreshold = 0.20f;
    float confidenceFloor = 0.08f;
    int motionTileSize = 64;
    float motionHardRejectP90 = 0.95f;
    float severeSaturationRatio = 0.35f;
    float minQualityScore = -0.30f;
    float minQualitySoftFloor = -0.55f;
    float minQualityRelaxMargin = 0.20f;

    float scoreWeightConfidence = 1.0f;
    float scoreWeightMotion = 1.0f;
    float scoreWeightBlur = 0.35f;
    float scoreWeightExposureDiff = 0.30f;
    float scoreWeightSaturation = 0.45f;
    float scoreWeightPrior = 0.18f;
    float scoreWeightNoise = 0.85f;
    float noiseSoftThreshold = 0.10f;
    float noiseHardReject = 0.22f;
    float noiseDarkLumaRatio = 0.16f;
    float noiseFlatGradientThreshold = 96.0f;

    bool enableDynamicTarget = true;
    int dynamicLowLightIso = 1000;
    int dynamicLowLightExposureNs = 12000000;
    float dynamicHighMotionP90 = 0.45f;
    float dynamicVeryHighMotionP90 = 0.70f;
    int dynamicNightTargetMin = 4;
    int dynamicNightTargetMax = 6;
    int dynamicHighMotionTarget = 3;
    int dynamicVeryHighMotionTarget = 2;

    // Quality-first default: avoid force-adding marginal refs in noisy scenes.
    bool enableAggressiveRescue = false;
};

struct PlatformConfig {
    bool enableMFNRAlgo = true;
    int targetFrameCount = 4;
    bool requirePureRaw = true;
    bool requireRrzo = true;
    bool forceMfbMfll = true;
    int frontDummy = 0;
    int postDummy = 0;
    int32_t nvramQueryIndex = -1;
    int64_t tuningIndexHint = -1;
    MfbMode mfbMode = MfbMode::Mfll;

    bool enableDebugDump = false;
    bool enableDebugDumpProperty = true;
    std::string debugDumpPropertyKey = "vendor.debug.mfnralgo.dump";
    bool dumpAlignedRaw = true;
    std::string debugDumpDir = "/data/vendor/camera_dump/mfnralgo/mfnralgoLite";
};

struct EngineConfig {
    AlignmentConfig alignment;
    MotionScoreConfig motion;
    PlatformConfig platform;
};

struct AlignmentResult {
    int frameIndex = -1;
    int dx = 0;
    int dy = 0;
    uint64_t sad = 0;
    float confidence = 0.0f;
    bool valid = false;
};

struct FrameDecision {
    int frameIndex = -1;
    bool selected = false;
    bool isBase = false;
    int blendOrder = -1;
    int dx = 0;
    int dy = 0;
    float confidence = 0.0f;
    float motionRatio = 1.0f;
    float motionP75 = 1.0f;
    float motionP90 = 1.0f;
    float blurPenalty = 1.0f;
    float exposureDiff = 0.0f;
    float saturationRatio = 0.0f;
    float darkNoise = 0.0f;
    float score = 0.0f;
    float scoreConfidence = 0.0f;
    float scoreMotion = 0.0f;
    float scoreBlur = 0.0f;
    float scoreExposure = 0.0f;
    float scoreSaturation = 0.0f;
    float scorePrior = 0.0f;
    float scoreNoise = 0.0f;
    bool hardRejected = false;
    std::string rejectReason;
};

struct PlatformCouplingOutput {
    int baseFrameIndex = 0;
    int selectedFrameCount = 0;
    bool requirePureRaw = true;
    bool requireRrzo = true;
    int frontDummy = 0;
    int postDummy = 0;
    int32_t nvramQueryIndex = -1;
    int64_t tuningIndexHint = -1;
    MfbMode mfbMode = MfbMode::Mfll;
    std::vector<FrameDecision> frameDecisions;
};

struct RunInput {
    std::vector<FrameInput> frames;
    int baseFrameIndex = 0;
};

struct RunOutput {
    std::vector<float> motionScorePerFrame;
    std::vector<AlignmentResult> alignments;
    std::vector<RawFrame> debugAlignedRaw;
    PlatformCouplingOutput platform;
};

class MFNRAlgo {
public:
    MFNRAlgo();
    explicit MFNRAlgo(EngineConfig config);

    RunOutput run(const RunInput& input) const;

private:
    EngineConfig mConfig;
};

}  // namespace coupled
}  // namespace mfnr
