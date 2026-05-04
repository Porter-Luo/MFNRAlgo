#include "RawConditioner.h"

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cerrno>
#include <cmath>
#include <condition_variable>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <deque>
#include <mutex>
#include <string>
#include <sys/stat.h>
#include <sys/types.h>
#include <thread>
#include <utility>
#include <vector>
#ifdef __ANDROID__
#include <android/log.h>
#endif

#include <mtkcam-interfaces/utils/debug/Properties.h>

namespace mfnr {
namespace precondition {

namespace {

using mfnr::coupled::FrameInput;
using mfnr::coupled::RawFrame;
using mfnr::coupled::BayerPattern;
using mfnr::coupled::MetadataSource;

bool dumpRawAsPgm16(const RawFrame& raw, const std::string& path);
bool dumpRawAsRaw16(const RawFrame& raw, const std::string& path);

void rawCondLogI(const char* fmt, ...) {
    va_list args;
    va_start(args, fmt);
#ifdef __ANDROID__
    __android_log_vprint(ANDROID_LOG_INFO, "RawConditioner", fmt, args);
#else
    std::vfprintf(stderr, fmt, args);
#endif
    va_end(args);
}

int clampInt(int value, int minValue, int maxValue) {
    return std::max(minValue, std::min(value, maxValue));
}

float clampFloat(float value, float minValue, float maxValue) {
    return std::max(minValue, std::min(value, maxValue));
}

int getPropertyInt(const char* key, int defaultValue) {
    return NSCam::Utils::Properties::property_get_int32(key, defaultValue);
}

bool isRawCondTraceEnabled() {
    return getPropertyInt("vendor.debug.rawcond.trace_detail", 0) > 0;
}

uint64_t nextDumpSequence() {
    static std::atomic<uint64_t> sDumpSequence{0ULL};
    return sDumpSequence.fetch_add(1ULL, std::memory_order_relaxed) + 1ULL;
}

struct PendingImageDump {
    std::string prefix;
    RawFrame before;
    RawFrame after;
    bool dumpPgm = false;
    bool dumpRaw = false;
};

class RawDumpWorker {
public:
    static RawDumpWorker& instance() {
        static RawDumpWorker worker;
        return worker;
    }

    void enqueue(PendingImageDump task) {
        {
            std::lock_guard<std::mutex> lock(mMutex);
            if (!mStarted) {
                mThread = std::thread(&RawDumpWorker::threadLoop, this);
                mStarted = true;
            }
            mQueue.emplace_back(std::move(task));
        }
        mCondition.notify_one();
    }

private:
    RawDumpWorker() = default;

    ~RawDumpWorker() {
        {
            std::lock_guard<std::mutex> lock(mMutex);
            mStop = true;
        }
        mCondition.notify_one();
        if (mStarted && mThread.joinable()) {
            mThread.join();
        }
    }

    void threadLoop() {
        for (;;) {
            PendingImageDump task;
            {
                std::unique_lock<std::mutex> lock(mMutex);
                mCondition.wait(lock, [this]() { return mStop || !mQueue.empty(); });
                if (mStop && mQueue.empty()) {
                    break;
                }
                task = std::move(mQueue.front());
                mQueue.pop_front();
            }
            if (task.dumpPgm) {
                dumpRawAsPgm16(task.before, task.prefix + "_before.pgm");
                dumpRawAsPgm16(task.after, task.prefix + "_after.pgm");
            }
            if (task.dumpRaw) {
                dumpRawAsRaw16(task.before, task.prefix + "_before.raw");
                dumpRawAsRaw16(task.after, task.prefix + "_after.raw");
            }
        }
    }

    std::mutex mMutex;
    std::condition_variable mCondition;
    std::deque<PendingImageDump> mQueue;
    std::thread mThread;
    bool mStarted = false;
    bool mStop = false;
};

const char* metadataSourceToString(MetadataSource source) {
    switch (source) {
        case MetadataSource::Dynamic:
            return "dynamic";
        case MetadataSource::Hal:
            return "hal";
        case MetadataSource::App:
            return "app";
        case MetadataSource::AePerframe:
            return "ae_perframe";
        case MetadataSource::Static:
            return "static";
        case MetadataSource::AwbPerframe:
            return "awb_perframe";
        case MetadataSource::Property:
            return "property";
        case MetadataSource::ShotInfo:
            return "shotinfo";
        case MetadataSource::None:
        default:
            return "none";
    }
}

std::string makeDumpSessionTag(int64_t timestampNs) {
    const uint64_t sequence = nextDumpSequence();
    if (timestampNs > 0) {
        return "t" + std::to_string(static_cast<unsigned long long>(timestampNs)) +
               "_s" + std::to_string(static_cast<unsigned long long>(sequence));
    }
    const uint64_t nowNs = static_cast<uint64_t>(
        std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::steady_clock::now().time_since_epoch())
            .count());
    return "n" + std::to_string(static_cast<unsigned long long>(nowNs)) +
           "_s" + std::to_string(static_cast<unsigned long long>(sequence));
}

std::string resolveDumpSessionTag(const std::vector<FrameInput>& frames) {
    int64_t timestampNs = 0;
    for (size_t i = 0; i < frames.size(); ++i) {
        if (frames[i].meta.timestampNs > 0) {
            timestampNs = frames[i].meta.timestampNs;
            break;
        }
    }
    return makeDumpSessionTag(timestampNs);
}

bool hasReliableRawColorMetadata(const FrameInput& frame) {
    return frame.meta.bayerPatternSource != MetadataSource::None &&
           frame.meta.whiteBalanceGainSource != MetadataSource::None &&
           frame.meta.blackLevelSource != MetadataSource::None &&
           frame.meta.bayerPattern != static_cast<int32_t>(BayerPattern::Unknown);
}

BayerPattern toBayerPattern(int32_t pattern) {
    switch (pattern) {
        case static_cast<int32_t>(BayerPattern::RGGB):
            return BayerPattern::RGGB;
        case static_cast<int32_t>(BayerPattern::GRBG):
            return BayerPattern::GRBG;
        case static_cast<int32_t>(BayerPattern::GBRG):
            return BayerPattern::GBRG;
        case static_cast<int32_t>(BayerPattern::BGGR):
            return BayerPattern::BGGR;
        default:
            return BayerPattern::RGGB;
    }
}

int cfaChannelIndex(int x, int y, BayerPattern pattern) {
    const int parity = ((y & 1) << 1) | (x & 1);
    // Channel index definition:
    // 0:R, 1:Gr, 2:Gb, 3:B
    switch (pattern) {
        case BayerPattern::RGGB: {
            static constexpr int map[4] = {0, 1, 2, 3};
            return map[parity];
        }
        case BayerPattern::GRBG: {
            static constexpr int map[4] = {1, 0, 3, 2};
            return map[parity];
        }
        case BayerPattern::GBRG: {
            static constexpr int map[4] = {2, 3, 0, 1};
            return map[parity];
        }
        case BayerPattern::BGGR: {
            static constexpr int map[4] = {3, 2, 1, 0};
            return map[parity];
        }
        default: {
            static constexpr int map[4] = {0, 1, 2, 3};
            return map[parity];
        }
    }
}

float cfaStrengthScale(const ConditionerConfig& config, int channel) {
    switch (channel) {
        case 0:
            return std::max(0.5f, config.cfaStrengthScaleR);
        case 1:
            return std::max(0.5f, config.cfaStrengthScaleGr);
        case 2:
            return std::max(0.5f, config.cfaStrengthScaleGb);
        case 3:
            return std::max(0.5f, config.cfaStrengthScaleB);
        default:
            return 1.0f;
    }
}

float sameColorMean8(const RawFrame& src, int x, int y) {
    float sum = 0.0f;
    sum += static_cast<float>(src.getClamped(x - 2, y));
    sum += static_cast<float>(src.getClamped(x + 2, y));
    sum += static_cast<float>(src.getClamped(x, y - 2));
    sum += static_cast<float>(src.getClamped(x, y + 2));
    sum += static_cast<float>(src.getClamped(x - 2, y - 2));
    sum += static_cast<float>(src.getClamped(x + 2, y + 2));
    sum += static_cast<float>(src.getClamped(x - 2, y + 2));
    sum += static_cast<float>(src.getClamped(x + 2, y - 2));
    return sum / 8.0f;
}

std::array<float, 8> sameColorSamples8(const RawFrame& src, int x, int y) {
    return {{
        static_cast<float>(src.getClamped(x - 2, y)),
        static_cast<float>(src.getClamped(x + 2, y)),
        static_cast<float>(src.getClamped(x, y - 2)),
        static_cast<float>(src.getClamped(x, y + 2)),
        static_cast<float>(src.getClamped(x - 2, y - 2)),
        static_cast<float>(src.getClamped(x + 2, y + 2)),
        static_cast<float>(src.getClamped(x - 2, y + 2)),
        static_cast<float>(src.getClamped(x + 2, y - 2)),
    }};
}

std::array<float, 16> sameColorSamples16Wide(const RawFrame& src, int x, int y) {
    return {{
        static_cast<float>(src.getClamped(x - 4, y)),
        static_cast<float>(src.getClamped(x + 4, y)),
        static_cast<float>(src.getClamped(x, y - 4)),
        static_cast<float>(src.getClamped(x, y + 4)),
        static_cast<float>(src.getClamped(x - 4, y - 4)),
        static_cast<float>(src.getClamped(x + 4, y + 4)),
        static_cast<float>(src.getClamped(x - 4, y + 4)),
        static_cast<float>(src.getClamped(x + 4, y - 4)),
        static_cast<float>(src.getClamped(x - 2, y - 4)),
        static_cast<float>(src.getClamped(x + 2, y - 4)),
        static_cast<float>(src.getClamped(x - 2, y + 4)),
        static_cast<float>(src.getClamped(x + 2, y + 4)),
        static_cast<float>(src.getClamped(x - 4, y - 2)),
        static_cast<float>(src.getClamped(x - 4, y + 2)),
        static_cast<float>(src.getClamped(x + 4, y - 2)),
        static_cast<float>(src.getClamped(x + 4, y + 2)),
    }};
}

float medianOf8(std::array<float, 8> samples) {
    std::sort(samples.begin(), samples.end());
    return 0.5f * (samples[3] + samples[4]);
}

float medianOf16(std::array<float, 16> samples) {
    std::sort(samples.begin(), samples.end());
    return 0.5f * (samples[7] + samples[8]);
}

float sameColorMedian8(const RawFrame& src, int x, int y) {
    return medianOf8(sameColorSamples8(src, x, y));
}

float sameColorMad8(const RawFrame& src, int x, int y) {
    const float median = sameColorMedian8(src, x, y);
    auto samples = sameColorSamples8(src, x, y);
    for (float& sample : samples) {
        sample = std::fabs(sample - median);
    }
    return medianOf8(samples);
}

float sameColorWideMedian16(const RawFrame& src, int x, int y) {
    return medianOf16(sameColorSamples16Wide(src, x, y));
}

float sameColorWideMad16(const RawFrame& src, int x, int y) {
    const float median = sameColorWideMedian16(src, x, y);
    auto samples = sameColorSamples16Wide(src, x, y);
    for (float& sample : samples) {
        sample = std::fabs(sample - median);
    }
    return medianOf16(samples);
}

float greenCrossMedian4(const RawFrame& src, int x, int y) {
    std::array<float, 4> samples = {{
        static_cast<float>(src.getClamped(x - 1, y)),
        static_cast<float>(src.getClamped(x + 1, y)),
        static_cast<float>(src.getClamped(x, y - 1)),
        static_cast<float>(src.getClamped(x, y + 1)),
    }};
    std::sort(samples.begin(), samples.end());
    return 0.5f * (samples[1] + samples[2]);
}

float sameColorEdgeMetric2(const RawFrame& src, int x, int y) {
    const float h = std::fabs(static_cast<float>(src.getClamped(x - 2, y)) -
                              static_cast<float>(src.getClamped(x + 2, y)));
    const float v = std::fabs(static_cast<float>(src.getClamped(x, y - 2)) -
                              static_cast<float>(src.getClamped(x, y + 2)));
    return std::max(h, v);
}

float tukeyKeepWeight(float normalizedDelta, float c) {
    if (normalizedDelta >= c) {
        return 0.0f;
    }
    const float r = normalizedDelta / std::max(0.1f, c);
    const float t = 1.0f - r * r;
    return t * t;
}

float huberKeepWeight(float normalizedDelta) {
    if (normalizedDelta <= 1.0f) {
        return 1.0f;
    }
    return 1.0f / normalizedDelta;
}

float robustOutlierBoost(float normalizedDelta, float tukeyC) {
    const float keepHuber = huberKeepWeight(normalizedDelta);
    const float keepTukey = tukeyKeepWeight(normalizedDelta, tukeyC);
    const float keep = std::min(keepHuber, keepTukey);
    return clampFloat(1.0f - keep, 0.0f, 1.0f);
}

struct ChannelNoiseModel {
    std::array<float, 4> sigma = {1.0f, 1.0f, 1.0f, 1.0f};
    std::array<float, 4> sigmaDark = {1.0f, 1.0f, 1.0f, 1.0f};
    std::array<float, 4> sigmaBright = {1.0f, 1.0f, 1.0f, 1.0f};
    float globalSigma = 1.0f;
};

struct AdaptiveTuning {
    float hotThresholdScale = 1.0f;
    float gainNormScale = 1.0f;
    float hfStrengthScale = 1.0f;
    float robustTukeyC = 4.5f;
    float maxAdjustmentScale = 1.0f;
    float darkSpanScale = 1.0f;
    float temporalAlpha = 0.6f;
    float motion = 0.0f;
};

struct LocalReference {
    float blendedMean = 0.0f;
    float edgeMetric = 0.0f;
    float directionalConfidence = 0.0f;
};

LocalReference computeLocalReference(const RawFrame& src, int x, int y) {
    const float mean8 = sameColorMean8(src, x, y);
    const float left = static_cast<float>(src.getClamped(x - 2, y));
    const float right = static_cast<float>(src.getClamped(x + 2, y));
    const float up = static_cast<float>(src.getClamped(x, y - 2));
    const float down = static_cast<float>(src.getClamped(x, y + 2));
    const float hGrad = std::fabs(left - right);
    const float vGrad = std::fabs(up - down);
    const float dirMean = (hGrad < vGrad) ? (0.5f * (left + right))
                                          : (0.5f * (up + down));
    const float dirConf =
        clampFloat(std::fabs(hGrad - vGrad) / (std::max(hGrad, vGrad) + 1.0f), 0.0f, 1.0f);
    LocalReference ref;
    ref.blendedMean = mean8 * (1.0f - dirConf) + dirMean * dirConf;
    ref.edgeMetric = std::max(hGrad, vGrad);
    ref.directionalConfidence = dirConf;
    return ref;
}

struct TileNoiseMap {
    int tileSize = 64;
    int cols = 0;
    int rows = 0;
    float globalNoise = 1.0f;
    std::vector<float> noise;
};

struct TileTextureMap {
    int tileSize = 64;
    int cols = 0;
    int rows = 0;
    float globalTexture = 1.0f;
    std::vector<float> texture;
};

struct TileLumaMap {
    int tileSize = 64;
    int cols = 0;
    int rows = 0;
    float globalLuma = 1.0f;
    std::vector<float> luma;
};

struct PersistentDefectMap {
    int width = 0;
    int height = 0;
    std::vector<uint8_t> scores;
};

PersistentDefectMap gPersistentDefectMap;
std::mutex gPersistentDefectMapMutex;

float robustSigmaFromResiduals(std::vector<float>* residuals) {
    if (residuals == nullptr || residuals->empty()) {
        return 1.0f;
    }
    auto& vec = *residuals;
    std::nth_element(vec.begin(), vec.begin() + vec.size() / 2, vec.end());
    const float median = vec[vec.size() / 2];
    std::vector<float> absDev(vec.size(), 0.0f);
    for (size_t i = 0; i < vec.size(); ++i) {
        absDev[i] = std::fabs(vec[i] - median);
    }
    std::nth_element(absDev.begin(), absDev.begin() + absDev.size() / 2, absDev.end());
    const float mad = absDev[absDev.size() / 2];
    return std::max(1.0f, 1.4826f * mad);
}

ChannelNoiseModel estimateChannelNoiseModel(const RawFrame& raw,
                                            BayerPattern bayerPattern,
                                            float blackLevel,
                                            const ConditionerConfig& config,
                                            int sampleStep) {
    ChannelNoiseModel model;
    if (!raw.isValid() || raw.width < 5 || raw.height < 5) {
        return model;
    }
    const int blockStep = std::max(2, sampleStep + (sampleStep & 1));

    std::array<std::vector<float>, 4> residuals;
    std::array<std::vector<float>, 4> residualsDark;
    std::array<std::vector<float>, 4> residualsBright;
    const size_t reservePerChannel =
        static_cast<size_t>(std::max(
            1, (raw.width * raw.height) / std::max(32, blockStep * blockStep * 8)));
    for (auto& vec : residuals) {
        vec.reserve(reservePerChannel);
    }
    for (auto& vec : residualsDark) {
        vec.reserve(reservePerChannel / 2);
    }
    for (auto& vec : residualsBright) {
        vec.reserve(reservePerChannel / 2);
    }
    const float lumaPivot = std::max(8.0f, config.noiseModelLumaPivot);
    const auto sampleResidual = [&](int px, int py) {
        const int c = cfaChannelIndex(px, py, bayerPattern);
        const float center = static_cast<float>(raw.getClamped(px, py));
        const float local = sameColorMean8(raw, px, py);
        const float residual = std::fabs(center - local);
        residuals[static_cast<size_t>(c)].push_back(residual);
        if (center <= blackLevel + lumaPivot) {
            residualsDark[static_cast<size_t>(c)].push_back(residual);
        } else {
            residualsBright[static_cast<size_t>(c)].push_back(residual);
        }
    };

    for (int y = 2; y < raw.height - 2; y += blockStep) {
        for (int x = 2; x < raw.width - 2; x += blockStep) {
            sampleResidual(x, y);
            // Sample other parity in the same iteration to avoid channel bias.
            if (x + 1 < raw.width - 2) sampleResidual(x + 1, y);
            if (y + 1 < raw.height - 2) {
                sampleResidual(x, y + 1);
                if (x + 1 < raw.width - 2) sampleResidual(x + 1, y + 1);
            }
        }
    }

    float sigmaSum = 0.0f;
    int sigmaCount = 0;
    for (size_t c = 0; c < residuals.size(); ++c) {
        if (residuals[c].empty()) {
            model.sigma[c] = 1.0f;
            model.sigmaDark[c] = 1.0f;
            model.sigmaBright[c] = 1.0f;
            continue;
        }
        model.sigma[c] = robustSigmaFromResiduals(&residuals[c]);
        const float sigmaDark = robustSigmaFromResiduals(&residualsDark[c]);
        const float sigmaBright = robustSigmaFromResiduals(&residualsBright[c]);
        model.sigmaDark[c] =
            std::max(1.0f, std::max(model.sigma[c], sigmaDark) * config.darkChannelSigmaBoost);
        model.sigmaBright[c] =
            std::max(1.0f, std::min(model.sigma[c], sigmaBright) * config.brightChannelSigmaScale);
        sigmaSum += model.sigma[c];
        sigmaCount += 1;
    }
    model.globalSigma = (sigmaCount > 0) ? std::max(1.0f, sigmaSum / sigmaCount) : 1.0f;
    return model;
}

AdaptiveTuning buildAdaptiveTuning(const FrameInput& frame, float gain, const ConditionerConfig& config) {
    AdaptiveTuning tuning;
    const float iso = static_cast<float>(std::max(0, frame.meta.iso));
    const float expMs = static_cast<float>(std::max(0, frame.meta.exposureNs)) / 1.0e6f;
    const float motion = clampFloat(
        frame.meta.gyroMotion < 0.0f ? 0.0f : frame.meta.gyroMotion, 0.0f, 1.0f);
    const float isoFactor = clampFloat((iso - 400.0f) / 1600.0f, 0.0f, 1.5f);
    const float expFactor = clampFloat((expMs - 8.0f) / 20.0f, 0.0f, 1.5f);
    const float lowLight = std::max(isoFactor, expFactor);
    const float gainNorm = std::max(1.0f, gain / std::max(1.0f, config.gainAnchor));

    tuning.hotThresholdScale = clampFloat(1.0f + 0.45f * lowLight, 0.9f, 1.9f);
    tuning.gainNormScale = clampFloat(1.0f - 0.35f * lowLight - 0.20f * motion, 0.35f, 1.0f);
    tuning.hfStrengthScale = clampFloat(1.0f - 0.30f * lowLight - 0.20f * motion, 0.40f, 1.0f);
    tuning.robustTukeyC = clampFloat(4.5f + 2.0f * lowLight + 0.5f * (gainNorm - 1.0f), 3.5f, 8.0f);
    tuning.maxAdjustmentScale = clampFloat(1.0f - 0.25f * lowLight, 0.55f, 1.0f);
    tuning.darkSpanScale = clampFloat(1.0f + 0.8f * lowLight, 1.0f, 2.4f);
    tuning.temporalAlpha = clampFloat(
        config.tileTemporalSmoothing + 0.15f * motion, 0.0f, 0.9f);
    tuning.motion = motion;
    return tuning;
}

TileNoiseMap buildTileNoiseMap(const RawFrame& raw, int tileSize, int sampleStep) {
    TileNoiseMap map;
    if (!raw.isValid() || raw.width < 5 || raw.height < 5) {
        return map;
    }
    const int blockStep = std::max(2, sampleStep + (sampleStep & 1));
    map.tileSize = std::max(16, tileSize);
    map.cols = (raw.width + map.tileSize - 1) / map.tileSize;
    map.rows = (raw.height + map.tileSize - 1) / map.tileSize;
    map.noise.assign(static_cast<size_t>(map.cols * map.rows), 0.0f);

    std::vector<double> sum(static_cast<size_t>(map.cols * map.rows), 0.0);
    std::vector<int> count(static_cast<size_t>(map.cols * map.rows), 0);
    double globalSum = 0.0;
    int globalCount = 0;

    const auto accumulateSample = [&](int x, int y) {
        const float center = static_cast<float>(raw.getClamped(x, y));
        const float localMean = computeLocalReference(raw, x, y).blendedMean;
        const float residual = std::fabs(center - localMean);
        const int tx = std::min(map.cols - 1, std::max(0, x / map.tileSize));
        const int ty = std::min(map.rows - 1, std::max(0, y / map.tileSize));
        const size_t idx = static_cast<size_t>(ty * map.cols + tx);
        sum[idx] += residual;
        count[idx] += 1;
        globalSum += residual;
        globalCount += 1;
    };

    for (int y = 2; y < raw.height - 2; y += blockStep) {
        for (int x = 2; x < raw.width - 2; x += blockStep) {
            accumulateSample(x, y);
            if (x + 1 < raw.width - 2) {
                accumulateSample(x + 1, y);
            }
            if (y + 1 < raw.height - 2) {
                accumulateSample(x, y + 1);
                if (x + 1 < raw.width - 2) {
                    accumulateSample(x + 1, y + 1);
                }
            }
        }
    }

    map.globalNoise = (globalCount > 0)
                          ? std::max(1.0f, static_cast<float>(globalSum / globalCount))
                          : 1.0f;
    for (size_t i = 0; i < map.noise.size(); ++i) {
        map.noise[i] = (count[i] > 0)
                           ? static_cast<float>(sum[i] / static_cast<double>(count[i]))
                           : map.globalNoise;
    }
    return map;
}

TileNoiseMap blendTileNoiseMap(const TileNoiseMap* prev,
                               const TileNoiseMap& current,
                               float alpha) {
    if (prev == nullptr || prev->noise.empty() ||
        prev->cols != current.cols || prev->rows != current.rows ||
        prev->tileSize != current.tileSize) {
        return current;
    }
    TileNoiseMap blended = current;
    const float a = clampFloat(alpha, 0.0f, 0.95f);
    const float b = 1.0f - a;
    blended.globalNoise = a * prev->globalNoise + b * current.globalNoise;
    for (size_t i = 0; i < blended.noise.size(); ++i) {
        blended.noise[i] = a * prev->noise[i] + b * current.noise[i];
    }
    return blended;
}

float sampleTileNoise(const TileNoiseMap* map, int x, int y) {
    if (map == nullptr || map->noise.empty() || map->cols <= 0 || map->rows <= 0) {
        return 1.0f;
    }
    const int tx = std::min(map->cols - 1, std::max(0, x / std::max(1, map->tileSize)));
    const int ty = std::min(map->rows - 1, std::max(0, y / std::max(1, map->tileSize)));
    return map->noise[static_cast<size_t>(ty * map->cols + tx)];
}

TileTextureMap buildTileTextureMap(const RawFrame& raw, int tileSize, int sampleStep) {
    TileTextureMap map;
    if (!raw.isValid() || raw.width < 5 || raw.height < 5) {
        return map;
    }
    const int blockStep = std::max(2, sampleStep + (sampleStep & 1));
    map.tileSize = std::max(16, tileSize);
    map.cols = (raw.width + map.tileSize - 1) / map.tileSize;
    map.rows = (raw.height + map.tileSize - 1) / map.tileSize;
    map.texture.assign(static_cast<size_t>(map.cols * map.rows), 0.0f);

    std::vector<double> sum(static_cast<size_t>(map.cols * map.rows), 0.0);
    std::vector<int> count(static_cast<size_t>(map.cols * map.rows), 0);
    double globalSum = 0.0;
    int globalCount = 0;

    const auto accumulateSample = [&](int x, int y) {
        const float texture = sameColorEdgeMetric2(raw, x, y);
        const int tx = std::min(map.cols - 1, std::max(0, x / map.tileSize));
        const int ty = std::min(map.rows - 1, std::max(0, y / map.tileSize));
        const size_t idx = static_cast<size_t>(ty * map.cols + tx);
        sum[idx] += texture;
        count[idx] += 1;
        globalSum += texture;
        globalCount += 1;
    };

    for (int y = 2; y < raw.height - 2; y += blockStep) {
        for (int x = 2; x < raw.width - 2; x += blockStep) {
            accumulateSample(x, y);
            if (x + 1 < raw.width - 2) {
                accumulateSample(x + 1, y);
            }
            if (y + 1 < raw.height - 2) {
                accumulateSample(x, y + 1);
                if (x + 1 < raw.width - 2) {
                    accumulateSample(x + 1, y + 1);
                }
            }
        }
    }

    map.globalTexture = (globalCount > 0)
                            ? std::max(1.0f, static_cast<float>(globalSum / globalCount))
                            : 1.0f;
    for (size_t i = 0; i < map.texture.size(); ++i) {
        map.texture[i] = (count[i] > 0)
                             ? static_cast<float>(sum[i] / static_cast<double>(count[i]))
                             : map.globalTexture;
    }
    return map;
}

float sampleTileTexture(const TileTextureMap* map, int x, int y) {
    if (map == nullptr || map->texture.empty() || map->cols <= 0 || map->rows <= 0) {
        return 1.0f;
    }
    const int tx = std::min(map->cols - 1, std::max(0, x / std::max(1, map->tileSize)));
    const int ty = std::min(map->rows - 1, std::max(0, y / std::max(1, map->tileSize)));
    return map->texture[static_cast<size_t>(ty * map->cols + tx)];
}

TileLumaMap buildTileLumaMap(const RawFrame& raw, int tileSize, int sampleStep) {
    TileLumaMap map;
    if (!raw.isValid() || raw.width < 5 || raw.height < 5) {
        return map;
    }
    const int blockStep = std::max(2, sampleStep + (sampleStep & 1));
    map.tileSize = std::max(16, tileSize);
    map.cols = (raw.width + map.tileSize - 1) / map.tileSize;
    map.rows = (raw.height + map.tileSize - 1) / map.tileSize;
    map.luma.assign(static_cast<size_t>(map.cols * map.rows), 0.0f);

    std::vector<double> sum(static_cast<size_t>(map.cols * map.rows), 0.0);
    std::vector<int> count(static_cast<size_t>(map.cols * map.rows), 0);
    double globalSum = 0.0;
    int globalCount = 0;

    const auto accumulateSample = [&](int x, int y) {
        const float value = static_cast<float>(raw.getClamped(x, y));
        const int tx = std::min(map.cols - 1, std::max(0, x / map.tileSize));
        const int ty = std::min(map.rows - 1, std::max(0, y / map.tileSize));
        const size_t idx = static_cast<size_t>(ty * map.cols + tx);
        sum[idx] += value;
        count[idx] += 1;
        globalSum += value;
        globalCount += 1;
    };

    for (int y = 0; y < raw.height; y += blockStep) {
        for (int x = 0; x < raw.width; x += blockStep) {
            accumulateSample(x, y);
            if (x + 1 < raw.width) {
                accumulateSample(x + 1, y);
            }
            if (y + 1 < raw.height) {
                accumulateSample(x, y + 1);
                if (x + 1 < raw.width) {
                    accumulateSample(x + 1, y + 1);
                }
            }
        }
    }
    map.globalLuma =
        (globalCount > 0) ? std::max(1.0f, static_cast<float>(globalSum / globalCount)) : 1.0f;
    for (size_t i = 0; i < map.luma.size(); ++i) {
        map.luma[i] = (count[i] > 0)
                          ? static_cast<float>(sum[i] / static_cast<double>(count[i]))
                          : map.globalLuma;
    }
    return map;
}

float sampleTileLuma(const TileLumaMap* map, int x, int y) {
    if (map == nullptr || map->luma.empty() || map->cols <= 0 || map->rows <= 0) {
        return 1.0f;
    }
    const int tx = std::min(map->cols - 1, std::max(0, x / std::max(1, map->tileSize)));
    const int ty = std::min(map->rows - 1, std::max(0, y / std::max(1, map->tileSize)));
    return map->luma[static_cast<size_t>(ty * map->cols + tx)];
}

float textureRatio(const TileTextureMap* map, int x, int y) {
    if (map == nullptr || map->texture.empty()) {
        return 1.0f;
    }
    const float local = sampleTileTexture(map, x, y);
    return local / std::max(1.0f, map->globalTexture);
}

float channelSigmaAt(const ChannelNoiseModel& noise,
                     int channel,
                     float value,
                     float blackLevel,
                     float iso,
                     const ConditionerConfig& config) {
    const float pivot = std::max(8.0f, config.noiseModelLumaPivot);
    const float t = clampFloat((value - blackLevel) / (pivot * 4.0f), 0.0f, 1.0f);
    const float sigmaLuma = noise.sigmaDark[static_cast<size_t>(channel)] * (1.0f - t) +
                            noise.sigmaBright[static_cast<size_t>(channel)] * t;
    const float isoRef = std::max(100.0f, config.isoSigmaReference);
    const float isoRatio = std::max(0.5f, iso / isoRef);
    const float isoScale = clampFloat(
        1.0f + config.isoSigmaScaleStrength * (std::sqrt(isoRatio) - 1.0f), 0.6f, 2.0f);
    const float blackLift = clampFloat(
        1.0f + config.blackLevelSigmaInfluence *
                   clampFloat((blackLevel - 16.0f) / 48.0f, -0.5f, 2.0f),
        0.6f, 1.8f);
    return std::max(1.0f, sigmaLuma * isoScale * blackLift);
}

float highTextureEdgeScale(float texRatio, const ConditionerConfig& config) {
    if (!config.enableTextureAwareControl ||
        texRatio <= config.highTextureRatioThreshold) {
        return 1.0f;
    }
    const float denom = std::max(0.1f, config.highTextureRatioThreshold);
    const float t = clampFloat((texRatio - config.highTextureRatioThreshold) / denom, 0.0f, 1.0f);
    return clampFloat(1.0f - config.highTextureEdgeProtectBoost * t, 0.20f, 1.0f);
}

float tileSceneScale(const ConditionerConfig& config,
                     const TileLumaMap* lumaMap,
                     const TileTextureMap* textureMap,
                     int x,
                     int y,
                     float blackLevel,
                     float motion) {
    if (!config.enableTileSceneGrading) {
        return 1.0f;
    }
    const float tileLuma = sampleTileLuma(lumaMap, x, y);
    const float texRatio = textureRatio(textureMap, x, y);
    const bool darkTile = tileLuma <= (blackLevel + config.sceneDarkLumaThreshold);
    const bool lowTexture = texRatio < config.lowTextureRatioThreshold;
    float scale = 1.0f;
    if (darkTile && lowTexture) {
        scale *= config.sceneDarkLowTextureScale;
    } else if (darkTile && !lowTexture) {
        scale *= config.sceneDarkHighTextureScale;
    } else if (!darkTile && lowTexture) {
        scale *= config.sceneBrightLowTextureScale;
    } else {
        scale *= config.sceneBrightHighTextureScale;
    }
    if (motion > config.sceneHighMotionThreshold) {
        scale *= config.sceneHighMotionScale;
    }
    return clampFloat(scale, 0.40f, 1.30f);
}

float darkLowTextureScale(float texRatio,
                          float darkGate,
                          const ConditionerConfig& config) {
    if (!config.enableTextureAwareControl ||
        darkGate > 0.35f ||
        texRatio >= config.lowTextureRatioThreshold) {
        return 1.0f;
    }
    const float denom = std::max(0.05f, config.lowTextureRatioThreshold);
    const float t = clampFloat((config.lowTextureRatioThreshold - texRatio) / denom, 0.0f, 1.0f);
    return clampFloat(
        1.0f - (1.0f - config.lowTextureDarkStrengthScale) * t,
        config.lowTextureDarkStrengthScale,
        1.0f);
}

float directionalHfScale(const RawFrame& src,
                         int x,
                         int y,
                         const ConditionerConfig& config) {
    if (!config.enableDirectionalHfSuppression) {
        return 1.0f;
    }
    const float h = std::fabs(static_cast<float>(src.getClamped(x - 2, y)) -
                              static_cast<float>(src.getClamped(x + 2, y)));
    const float v = std::fabs(static_cast<float>(src.getClamped(x, y - 2)) -
                              static_cast<float>(src.getClamped(x, y + 2)));
    const float maxGrad = std::max(h, v);
    if (maxGrad < 1.0f) {
        return 1.0f;
    }
    const float anisotropy = 1.0f - (std::min(h, v) / maxGrad);
    return clampFloat(1.0f - anisotropy * config.directionalHfEdgePreserve, 0.30f, 1.0f);
}

float boundaryGuardScale(const RawFrame& src,
                         int x,
                         int y,
                         const ConditionerConfig& config) {
    if (!config.enableBoundaryGuard) {
        return 1.0f;
    }
    const float gx1 = std::fabs(static_cast<float>(src.getClamped(x - 1, y)) -
                                static_cast<float>(src.getClamped(x + 1, y)));
    const float gy1 = std::fabs(static_cast<float>(src.getClamped(x, y - 1)) -
                                static_cast<float>(src.getClamped(x, y + 1)));
    const float gx2 = std::fabs(static_cast<float>(src.getClamped(x - 2, y)) -
                                static_cast<float>(src.getClamped(x + 2, y)));
    const float gy2 = std::fabs(static_cast<float>(src.getClamped(x, y - 2)) -
                                static_cast<float>(src.getClamped(x, y + 2)));
    const float gd1 = std::fabs(static_cast<float>(src.getClamped(x - 1, y - 1)) -
                                static_cast<float>(src.getClamped(x + 1, y + 1)));
    const float gd2 = std::fabs(static_cast<float>(src.getClamped(x - 1, y + 1)) -
                                static_cast<float>(src.getClamped(x + 1, y - 1)));
    const float g1 = std::max(gx1, gy1);
    const float g2 = std::max(gx2, gy2);
    const float gd = std::max(gd1, gd2);
    const float th = std::max(1.0f, config.boundaryGradientThreshold);
    const float n1 = clampFloat((g1 - th) / (th + 1.0f), 0.0f, 1.0f);
    const float n2 = clampFloat((g2 - th * 0.85f) / (th * 1.6f + 1.0f), 0.0f, 1.0f);
    const float nd = clampFloat((gd - th * 0.75f) / (th * 1.8f + 1.0f), 0.0f, 1.0f);
    const float consistency = 1.0f - clampFloat(std::fabs(n1 - n2), 0.0f, 1.0f);
    const float edgeConfidence =
        clampFloat(0.50f * n1 + 0.30f * n2 + 0.15f * nd + 0.05f * consistency, 0.0f, 1.0f);
    if (edgeConfidence <= 0.01f) {
        return 1.0f;
    }
    return clampFloat(1.0f - edgeConfidence * config.boundaryProtectionStrength,
                      config.boundaryMinScale,
                      1.0f);
}

float darkChromaNoiseIndex(const RawFrame& raw,
                           BayerPattern bayerPattern,
                           float blackLevel,
                           const ConditionerConfig& config) {
    if (!raw.isValid() || raw.width < 3 || raw.height < 3) {
        return 0.0f;
    }
    const float darkTh = blackLevel + config.qualityGuardDarkLumaThreshold;
    double sum = 0.0;
    int cnt = 0;
    for (int y = 1; y < raw.height - 1; y += 2) {
        for (int x = 1; x < raw.width - 1; x += 2) {
            const int c = cfaChannelIndex(x, y, bayerPattern);
            if (c == 1 || c == 2) {
                continue;
            }
            const float center = static_cast<float>(raw.getClamped(x, y));
            if (center > darkTh) {
                continue;
            }
            const float gMean = 0.25f * (
                static_cast<float>(raw.getClamped(x - 1, y)) +
                static_cast<float>(raw.getClamped(x + 1, y)) +
                static_cast<float>(raw.getClamped(x, y - 1)) +
                static_cast<float>(raw.getClamped(x, y + 1)));
            sum += std::fabs(center - gMean);
            cnt += 1;
        }
    }
    return (cnt > 0) ? static_cast<float>(sum / static_cast<double>(cnt)) : 0.0f;
}

float edgeEnergyIndex(const RawFrame& raw) {
    if (!raw.isValid() || raw.width < 5 || raw.height < 5) {
        return 0.0f;
    }
    double sum = 0.0;
    int cnt = 0;
    for (int y = 2; y < raw.height - 2; y += 2) {
        for (int x = 2; x < raw.width - 2; x += 2) {
            sum += static_cast<double>(sameColorEdgeMetric2(raw, x, y));
            cnt += 1;
        }
    }
    return (cnt > 0) ? static_cast<float>(sum / static_cast<double>(cnt)) : 0.0f;
}

std::pair<float, float> estimateResidualQuantiles(const RawFrame& raw) {
    if (!raw.isValid() || raw.width < 5 || raw.height < 5) {
        return {1.0f, 2.0f};
    }
    std::vector<float> residuals;
    residuals.reserve(static_cast<size_t>(std::max(1, raw.width * raw.height / 16)));
    for (int y = 2; y < raw.height - 2; y += 2) {
        for (int x = 2; x < raw.width - 2; x += 2) {
            const float center = static_cast<float>(raw.getClamped(x, y));
            const float ref = computeLocalReference(raw, x, y).blendedMean;
            residuals.push_back(std::fabs(center - ref));
        }
    }
    if (residuals.empty()) {
        return {1.0f, 2.0f};
    }
    std::sort(residuals.begin(), residuals.end());
    const size_t idx50 = std::min(residuals.size() - 1, residuals.size() / 2);
    const size_t idx90 = std::min(residuals.size() - 1, residuals.size() * 9 / 10);
    const float p50 = std::max(1.0f, residuals[idx50]);
    const float p90 = std::max(p50 + 0.1f, residuals[idx90]);
    return {p50, p90};
}

float updateTemporalScale(float signal,
                          float alpha,
                          float minScale,
                          float maxScale,
                          bool* hasPrev,
                          float* emaState) {
    if (hasPrev == nullptr || emaState == nullptr) {
        return 1.0f;
    }
    const float a = clampFloat(alpha, 0.0f, 0.95f);
    if (!*hasPrev) {
        *emaState = signal;
        *hasPrev = true;
    } else {
        *emaState = a * (*emaState) + (1.0f - a) * signal;
    }
    const float ref = std::max(0.1f, *emaState);
    const float scale = clampFloat(signal / ref, minScale, maxScale);
    return scale;
}

float darkRegionGate(float value,
                     float blackLevel,
                     float sigma,
                     const ConditionerConfig& config,
                     const AdaptiveTuning& tuning) {
    if (!config.enableDarkRegionProtection) {
        return 1.0f;
    }
    const float base = blackLevel + 1.5f * sigma;
    const float span = std::max(1.0f, config.darkProtectionSigma * sigma * tuning.darkSpanScale);
    return clampFloat((value - base) / span, 0.0f, 1.0f);
}

float enforceColorConsistency(const RawFrame& src,
                              int x,
                              int y,
                              float candidateValue,
                              float strength,
                              BayerPattern bayerPattern,
                              const ConditionerConfig& config) {
    const float s = clampFloat(strength, 0.0f, 1.0f);
    if (s <= 0.0f) {
        return candidateValue;
    }
    const int c = cfaChannelIndex(x, y, bayerPattern);
    if (c == 1 || c == 2) {
        return candidateValue;  // keep green unchanged
    }
    const float center = static_cast<float>(src.getClamped(x, y));
    const float gMean = 0.25f * (
        static_cast<float>(src.getClamped(x - 1, y)) +
        static_cast<float>(src.getClamped(x + 1, y)) +
        static_cast<float>(src.getClamped(x, y - 1)) +
        static_cast<float>(src.getClamped(x, y + 1)));
    if (config.enableLocalChromaRatioConstraint) {
        const float gFloor = std::max(1.0f, config.chromaRatioMinGreen);
        const float baseRatio = center / std::max(gFloor, gMean);
        const float candRatio = candidateValue / std::max(gFloor, gMean);

        std::array<float, 8> neighRatio = {};
        const std::array<std::pair<int, int>, 8> offsets = {{
            {-2, 0}, {2, 0}, {0, -2}, {0, 2},
            {-2, -2}, {2, 2}, {-2, 2}, {2, -2}
        }};
        for (size_t i = 0; i < offsets.size(); ++i) {
            const int nx = x + offsets[i].first;
            const int ny = y + offsets[i].second;
            const float n = static_cast<float>(src.getClamped(nx, ny));
            const float ng = 0.25f * (
                static_cast<float>(src.getClamped(nx - 1, ny)) +
                static_cast<float>(src.getClamped(nx + 1, ny)) +
                static_cast<float>(src.getClamped(nx, ny - 1)) +
                static_cast<float>(src.getClamped(nx, ny + 1)));
            neighRatio[i] = n / std::max(gFloor, ng);
        }
        std::sort(neighRatio.begin(), neighRatio.end());
        const float medRatio = 0.5f * (neighRatio[3] + neighRatio[4]);
        const float targetRatio =
            baseRatio * (1.0f - config.chromaRatioConstraintStrength * s) +
            medRatio * (config.chromaRatioConstraintStrength * s);
        const float ratioDelta = std::fabs(targetRatio) * config.chromaRatioDeltaLimit + 0.02f;
        const float constrainedRatio = targetRatio + clampFloat(
            candRatio - targetRatio, -ratioDelta, ratioDelta);
        candidateValue = constrainedRatio * gMean;
    }
    const float origChroma = center - gMean;
    const float newChroma = candidateValue - gMean;
    const float maxDelta = (std::fabs(origChroma) * 0.25f + 8.0f) * s;
    const float limitedChroma = origChroma + clampFloat(
        newChroma - origChroma, -maxDelta, maxDelta);
    return gMean + limitedChroma;
}

float averageBlackLevel(const mfnr::coupled::FrameMetadata& meta) {
    return 0.25f * (meta.blackLevel[0] + meta.blackLevel[1] + meta.blackLevel[2] + meta.blackLevel[3]);
}

float averageGain(const mfnr::coupled::FrameMetadata& meta) {
    return 0.25f * (meta.whiteBalanceGain[0] + meta.whiteBalanceGain[1] +
                    meta.whiteBalanceGain[2] + meta.whiteBalanceGain[3]);
}

bool ensureDirectoryExists(const std::string& dir) {
    if (dir.empty()) {
        return false;
    }

    std::string current;
    size_t index = 0;
    if (dir[0] == '/') {
        current = "/";
        index = 1;
    }

    while (index <= dir.size()) {
        const size_t slash = dir.find('/', index);
        const std::string part =
            (slash == std::string::npos) ? dir.substr(index) : dir.substr(index, slash - index);
        if (!part.empty()) {
            if (!current.empty() && current[current.size() - 1] != '/') {
                current += "/";
            }
            current += part;
            if (::mkdir(current.c_str(), 0755) != 0 && errno != EEXIST) {
                return false;
            }
        }
        if (slash == std::string::npos) {
            break;
        }
        index = slash + 1;
    }
    return true;
}

std::string resolveDumpSubDir(const std::string& baseDir, const char* subDir) {
    const std::string target = (subDir == nullptr) ? "" : std::string(subDir);
    if (target.empty()) {
        return baseDir;
    }
    std::string dir = baseDir;
    if (dir.empty()) {
        return target;
    }
    while (dir.size() > 1 && dir[dir.size() - 1] == '/') {
        dir.resize(dir.size() - 1);
    }
    if (dir.size() >= target.size()) {
        const size_t pos = dir.size() - target.size();
        if (dir.compare(pos, target.size(), target) == 0 &&
            (pos == 0 || dir[pos - 1] == '/')) {
            return dir;
        }
    }
    if (!dir.empty() && dir[dir.size() - 1] != '/') {
        dir += "/";
    }
    dir += target;
    return dir;
}

bool dumpRawAsPgm16(const RawFrame& raw, const std::string& path) {
    if (!raw.isValid()) {
        return false;
    }
    FILE* fp = std::fopen(path.c_str(), "wb");
    if (fp == nullptr) {
        return false;
    }

    std::fprintf(fp, "P5\n%d %d\n65535\n", raw.width, raw.height);
    for (int y = 0; y < raw.height; ++y) {
        for (int x = 0; x < raw.width; ++x) {
            const uint16_t v = raw.getClamped(x, y);
            const unsigned char bytes[2] = {
                static_cast<unsigned char>((v >> 8) & 0xFF),
                static_cast<unsigned char>(v & 0xFF)};
            if (std::fwrite(bytes, 1, 2, fp) != 2) {
                std::fclose(fp);
                return false;
            }
        }
    }
    std::fclose(fp);
    return true;
}

bool dumpRawAsRaw16(const RawFrame& raw, const std::string& path) {
    if (!raw.isValid()) {
        return false;
    }
    FILE* fp = std::fopen(path.c_str(), "wb");
    if (fp == nullptr) {
        return false;
    }

    for (int y = 0; y < raw.height; ++y) {
        for (int x = 0; x < raw.width; ++x) {
            const uint16_t v = raw.getClamped(x, y);
            const unsigned char bytes[2] = {
                static_cast<unsigned char>(v & 0xFF),
                static_cast<unsigned char>((v >> 8) & 0xFF)};
            if (std::fwrite(bytes, 1, 2, fp) != 2) {
                std::fclose(fp);
                return false;
            }
        }
    }

    std::fclose(fp);
    return true;
}

float estimateBlackResidual(const RawFrame& raw,
                            float metadataBlackLevel,
                            float maxResidual) {
    std::vector<float> samples;
    samples.reserve(static_cast<size_t>((raw.width / 16 + 1) * (raw.height / 16 + 1)));
    for (int y = 0; y < raw.height; y += 16) {
        for (int x = 0; x < raw.width; x += 16) {
            samples.push_back(static_cast<float>(raw.getClamped(x, y)));
        }
    }
    if (samples.empty()) {
        return 0.0f;
    }

    std::sort(samples.begin(), samples.end());
    const size_t tailCount = std::max<size_t>(1, samples.size() / 20);
    float sum = 0.0f;
    for (size_t i = 0; i < tailCount; ++i) {
        sum += samples[i];
    }
    const float lowTailMean = sum / static_cast<float>(tailCount);
    const float residual = lowTailMean - metadataBlackLevel;
    return clampFloat(residual, -maxResidual, maxResidual);
}

float percentileNth(std::vector<float>* values, float q) {
    if (values == nullptr || values->empty()) {
        return 0.0f;
    }
    const float qq = clampFloat(q, 0.0f, 1.0f);
    const size_t n = values->size();
    const size_t idx = static_cast<size_t>(std::lround(qq * static_cast<float>(n - 1)));
    std::nth_element(values->begin(),
                     values->begin() + static_cast<std::ptrdiff_t>(idx),
                     values->end());
    return (*values)[idx];
}

bool estimateSignalPercentiles(const RawFrame& raw,
                               float darkQ,
                               float midQ,
                               float* darkOut,
                               float* midOut) {
    if (!raw.isValid() || darkOut == nullptr || midOut == nullptr) {
        return false;
    }
    std::vector<float> samples;
    samples.reserve(static_cast<size_t>(std::max(1, raw.width * raw.height / 16)));
    const int step = 4;
    for (int y = 0; y < raw.height; y += step) {
        for (int x = 0; x < raw.width; x += step) {
            samples.push_back(static_cast<float>(raw.getClamped(x, y)));
        }
    }
    if (samples.empty()) {
        return false;
    }
    std::vector<float> darkVec = samples;
    std::vector<float> midVec = std::move(samples);
    const float dq = clampFloat(darkQ, 0.02f, 0.60f);
    const float mq = clampFloat(midQ, 0.20f, 0.90f);
    *darkOut = percentileNth(&darkVec, dq);
    *midOut = percentileNth(&midVec, mq);
    if (*midOut < *darkOut) {
        std::swap(*midOut, *darkOut);
    }
    return true;
}

struct SignalNormalizeResult {
    bool applied = false;
    float currentDark = 0.0f;
    float currentMid = 0.0f;
    float appliedScale = 1.0f;
    float appliedOffset = 0.0f;
};

SignalNormalizeResult applyCrossFrameSignalNormalize(
    RawFrame* raw,
    float blackLevel,
    float anchorDark,
    float anchorMid,
    const ConditionerConfig& config) {
    SignalNormalizeResult result;
    if (raw == nullptr || !raw->isValid() ||
        !config.enableCrossFrameSignalNormalize ||
        raw->width < 4 || raw->height < 4) {
        return result;
    }
    if (!estimateSignalPercentiles(*raw,
                                   config.signalNormalizeDarkPercentile,
                                   config.signalNormalizeMidPercentile,
                                   &result.currentDark,
                                   &result.currentMid)) {
        return result;
    }
    const float black = std::max(0.0f, blackLevel);
    const float curDark = std::max(black, result.currentDark);
    const float curMid = std::max(curDark + 1.0f, result.currentMid);
    const float tgtDark = std::max(black, anchorDark);
    const float tgtMid = std::max(tgtDark + 1.0f, anchorMid);
    const float curSpan = std::max(8.0f, curMid - curDark);
    const float tgtSpan = std::max(8.0f, tgtMid - tgtDark);
    const float maxScaleDelta = std::max(0.0f, config.signalNormalizeMaxScaleDelta);
    const float rawScale = tgtSpan / curSpan;
    const float scale = clampFloat(rawScale, 1.0f - maxScaleDelta, 1.0f + maxScaleDelta);
    const float mappedDark = black + (curDark - black) * scale;
    const float rawOffset = tgtDark - mappedDark;
    const float offset = clampFloat(
        rawOffset, -config.signalNormalizeMaxOffset, config.signalNormalizeMaxOffset);
    const float strength = clampFloat(config.signalNormalizeStrength, 0.0f, 1.0f);
    const float appliedScale = 1.0f + (scale - 1.0f) * strength;
    const float appliedOffset = offset * strength;
    result.appliedScale = appliedScale;
    result.appliedOffset = appliedOffset;
    if (std::fabs(appliedScale - 1.0f) < 0.001f &&
        std::fabs(appliedOffset) < 0.10f) {
        return result;
    }
    for (int y = 0; y < raw->height; ++y) {
        for (int x = 0; x < raw->width; ++x) {
            const size_t idx = static_cast<size_t>(y * raw->stride + x);
            const float v = static_cast<float>(raw->pixels[idx]);
            const float vn =
                black + (v - black) * appliedScale + appliedOffset;
            raw->pixels[idx] = static_cast<uint16_t>(clampInt(
                static_cast<int>(std::lround(vn)), 0, 65535));
        }
    }
    result.applied = true;
    return result;
}

std::vector<float> estimateAxisOffsets(const RawFrame& raw,
                                       float globalMean,
                                       bool rowAxis,
                                       float strength,
                                       float maxOffset) {
    const int count = rowAxis ? raw.height : raw.width;
    if (count <= 0) {
        return {};
    }
    std::vector<float> offsets(static_cast<size_t>(count), 0.0f);
    std::vector<float> robustAxisMean(static_cast<size_t>(count), globalMean);
    std::vector<float> lineSpread(static_cast<size_t>(count), 0.0f);
    std::vector<float> lineSamples;
    lineSamples.reserve(static_cast<size_t>((rowAxis ? raw.width : raw.height) / 4 + 1));

    for (int index = 0; index < count; ++index) {
        lineSamples.clear();
        if (rowAxis) {
            for (int x = 0; x < raw.width; x += 4) {
                lineSamples.push_back(static_cast<float>(raw.getClamped(x, index)));
            }
        } else {
            for (int y = 0; y < raw.height; y += 4) {
                lineSamples.push_back(static_cast<float>(raw.getClamped(index, y)));
            }
        }

        if (lineSamples.empty()) {
            continue;
        }
        float robustMean = globalMean;
        float spread = 0.0f;
        if (lineSamples.size() < 8) {
            double sum = 0.0;
            for (float v : lineSamples) {
                sum += v;
            }
            robustMean = static_cast<float>(sum / static_cast<double>(lineSamples.size()));
        } else {
            const float p20 = percentileNth(&lineSamples, 0.20f);
            const float p80 = percentileNth(&lineSamples, 0.80f);
            const float low = std::min(p20, p80);
            const float high = std::max(p20, p80);
            spread = std::max(0.0f, high - low);
            double sum = 0.0;
            int valid = 0;
            for (float v : lineSamples) {
                if (v >= low && v <= high) {
                    sum += v;
                    ++valid;
                }
            }
            if (valid > 0) {
                robustMean = static_cast<float>(sum / static_cast<double>(valid));
            } else {
                robustMean = 0.5f * (low + high);
            }
        }
        robustAxisMean[static_cast<size_t>(index)] = robustMean;
        lineSpread[static_cast<size_t>(index)] = spread;
    }

    // Build local trend baseline to avoid treating large scene structures
    // (e.g. black object spans) as row/column fixed-pattern offsets.
    const int trendRadius = std::max(4, std::min(64, count / 64));
    std::vector<double> prefix(static_cast<size_t>(count + 1), 0.0);
    for (int i = 0; i < count; ++i) {
        prefix[static_cast<size_t>(i + 1)] =
            prefix[static_cast<size_t>(i)] +
            static_cast<double>(robustAxisMean[static_cast<size_t>(i)]);
    }
    std::vector<float> trend(static_cast<size_t>(count), globalMean);
    for (int i = 0; i < count; ++i) {
        const int l = std::max(0, i - trendRadius);
        const int r = std::min(count - 1, i + trendRadius);
        const double sum = prefix[static_cast<size_t>(r + 1)] -
                           prefix[static_cast<size_t>(l)];
        const int n = r - l + 1;
        trend[static_cast<size_t>(i)] =
            (n > 0) ? static_cast<float>(sum / static_cast<double>(n)) : globalMean;
    }

    std::vector<float> rawOffsets(static_cast<size_t>(count), 0.0f);
    std::vector<float> trendDeviation(static_cast<size_t>(count), 0.0f);
    for (int i = 0; i < count; ++i) {
        const float baseline =
            0.85f * trend[static_cast<size_t>(i)] + 0.15f * globalMean;
        rawOffsets[static_cast<size_t>(i)] =
            (robustAxisMean[static_cast<size_t>(i)] - baseline) * strength;
        trendDeviation[static_cast<size_t>(i)] =
            std::fabs(robustAxisMean[static_cast<size_t>(i)] -
                      trend[static_cast<size_t>(i)]);
    }

    std::vector<float> rawForMedian = rawOffsets;
    const float rawMedian = percentileNth(&rawForMedian, 0.50f);
    for (int i = 0; i < count; ++i) {
        rawOffsets[static_cast<size_t>(i)] -= rawMedian;
    }

    std::vector<float> offsetsForMedian = rawOffsets;
    const float offsetMedian = percentileNth(&offsetsForMedian, 0.50f);
    std::vector<float> absDev(static_cast<size_t>(count), 0.0f);
    for (int i = 0; i < count; ++i) {
        absDev[static_cast<size_t>(i)] =
            std::fabs(rawOffsets[static_cast<size_t>(i)] - offsetMedian);
    }
    const float mad = percentileNth(&absDev, 0.50f);
    const float abnormalGate = std::max(0.25f, 2.8f * mad + 0.05f * maxOffset);

    std::vector<float> spreadForMedian = lineSpread;
    const float spreadMedian = percentileNth(&spreadForMedian, 0.50f);
    const float spreadGate = std::max(6.0f, 2.0f * spreadMedian);
    std::vector<float> devForPercentile = trendDeviation;
    const float devP75 = percentileNth(&devForPercentile, 0.75f);
    const float structureGate = std::max(3.0f, 1.8f * devP75);

    for (int i = 0; i < count; ++i) {
        float candidate = rawOffsets[static_cast<size_t>(i)];
        const float dev = std::fabs(candidate - offsetMedian);
        if (dev > abnormalGate) {
            const float left =
                (i > 0) ? rawOffsets[static_cast<size_t>(i - 1)] : offsetMedian;
            const float right =
                (i + 1 < count) ? rawOffsets[static_cast<size_t>(i + 1)] : offsetMedian;
            const float neigh = 0.5f * (left + right);
            const float pull = clampFloat(
                (dev - abnormalGate) / std::max(0.5f, abnormalGate),
                0.0f, 1.0f);
            candidate = candidate * (1.0f - 0.85f * pull) + neigh * (0.85f * pull);
        }

        if (lineSpread[static_cast<size_t>(i)] > spreadGate) {
            // Suppress line correction on strong scene transitions to avoid drag artifacts.
            candidate = candidate * 0.25f + offsetMedian * 0.75f;
        }

        if (trendDeviation[static_cast<size_t>(i)] > structureGate) {
            // Additional suppression when a line/column deviates from local trend
            // due to large scene object instead of fixed-pattern bias.
            candidate = candidate * (rowAxis ? 0.20f : 0.35f) +
                        offsetMedian * (rowAxis ? 0.80f : 0.65f);
        }

        offsets[static_cast<size_t>(i)] =
            clampFloat(candidate, -maxOffset, maxOffset);
    }

    return offsets;
}

void smoothOffsets(std::vector<float>* offsets, float strength) {
    if (offsets == nullptr || offsets->size() < 3 || strength <= 0.0f) {
        return;
    }
    std::vector<float> smoothed = *offsets;
    for (size_t i = 1; i + 1 < offsets->size(); ++i) {
        const float localMean = ((*offsets)[i - 1] + (*offsets)[i] + (*offsets)[i + 1]) / 3.0f;
        smoothed[i] = (*offsets)[i] * (1.0f - strength) + localMean * strength;
    }
    *offsets = std::move(smoothed);
}

void applyOffsets(RawFrame* raw,
                  const std::vector<float>& rowOffsets,
                  const std::vector<float>& columnOffsets,
                  DebugStats* stats) {
    if (raw == nullptr) {
        return;
    }
    float meanRow = 0.0f;
    float meanCol = 0.0f;
    if (!rowOffsets.empty()) {
        double sum = 0.0;
        for (float offset : rowOffsets) {
            sum += offset;
        }
        meanRow = static_cast<float>(sum / static_cast<double>(rowOffsets.size()));
    }
    if (!columnOffsets.empty()) {
        double sum = 0.0;
        for (float offset : columnOffsets) {
            sum += offset;
        }
        meanCol = static_cast<float>(sum / static_cast<double>(columnOffsets.size()));
    }
    float maxRow = 0.0f;
    float maxCol = 0.0f;
    for (int y = 0; y < raw->height; ++y) {
        for (int x = 0; x < raw->width; ++x) {
            const float rowOffset = rowOffsets.empty()
                                        ? 0.0f
                                        : (rowOffsets[static_cast<size_t>(y)] - meanRow);
            const float colOffset = columnOffsets.empty()
                                        ? 0.0f
                                        : (columnOffsets[static_cast<size_t>(x)] - meanCol);
            const float corrected = static_cast<float>(raw->pixels[y * raw->stride + x]) - rowOffset - colOffset;
            raw->pixels[y * raw->stride + x] = static_cast<uint16_t>(clampInt(
                static_cast<int>(std::lround(corrected)), 0, 65535));
            maxRow = std::max(maxRow, std::fabs(rowOffset));
            maxCol = std::max(maxCol, std::fabs(colOffset));
        }
    }
    if (stats != nullptr) {
        stats->maxAppliedRowOffset = maxRow;
        stats->maxAppliedColumnOffset = maxCol;
        stats->meanAppliedRowOffset = meanRow;
        stats->meanAppliedColumnOffset = meanCol;
    }
}

void repairHotPixels(RawFrame* raw,
                     float threshold,
                     const ConditionerConfig& config,
                     const std::array<float, 4>& blackLevelByChannel,
                     const std::array<float, 4>& wbScaleByChannel,
                     float isoValue,
                     const TileNoiseMap* noiseMap,
                     const TileTextureMap* textureMap,
                     const TileLumaMap* lumaMap,
                     const ChannelNoiseModel& channelNoise,
                     const AdaptiveTuning& adaptive,
                     float colorConsistencyStrength,
                     BayerPattern bayerPattern,
                     int* rewriteCount,
                     int* strongRewriteCount,
                     float* boundaryScaleSum,
                     int* boundaryScaleCount,
                     DebugStats* stats) {
    if (raw == nullptr || raw->width < 5 || raw->height < 5) {
        return;
    }
    constexpr std::array<float, 4> kChannelThresholdScale = {
        1.15f, 1.00f, 1.00f, 1.15f};
    const float globalNoise =
        (noiseMap != nullptr) ? std::max(1.0f, noiseMap->globalNoise) : 1.0f;
    std::vector<uint8_t> localPersistentScores;
    bool usePersistentMap = false;
    if (config.enablePersistentDefectMap) {
        {
            std::lock_guard<std::mutex> lock(gPersistentDefectMapMutex);
            if (gPersistentDefectMap.width != raw->width ||
                gPersistentDefectMap.height != raw->height ||
                gPersistentDefectMap.scores.size() !=
                    static_cast<size_t>(raw->width * raw->height)) {
                gPersistentDefectMap.width = raw->width;
                gPersistentDefectMap.height = raw->height;
                gPersistentDefectMap.scores.assign(
                    static_cast<size_t>(raw->width * raw->height), 0);
            }
            if (config.persistentDefectDecayStep > 0) {
                const uint8_t decay = static_cast<uint8_t>(
                    std::min(15, config.persistentDefectDecayStep));
                for (auto& score : gPersistentDefectMap.scores) {
                    score = (score > decay) ? static_cast<uint8_t>(score - decay) : 0;
                }
            }
            localPersistentScores = gPersistentDefectMap.scores;
        }
        usePersistentMap = !localPersistentScores.empty();
    }
    RawFrame src = *raw;
    const int width = raw->width;
    const int height = raw->height;
    const int srcStride = src.stride;
    const int dstStride = raw->stride;
    const uint16_t* srcPixels = src.pixels.data();
    uint16_t* dstPixels = raw->pixels.data();
    if (srcPixels == nullptr || dstPixels == nullptr) {
        return;
    }

    // Stage-1 tile candidate screening: skip tiles without hot-pixel-like outliers.
    constexpr int kHotTileSize = 64;
    const int tileCols = (width + kHotTileSize - 1) / kHotTileSize;
    const int tileRows = (height + kHotTileSize - 1) / kHotTileSize;
    std::vector<uint8_t> tileCandidate(
        static_cast<size_t>(tileCols * tileRows), 0);
    bool hasAnyCandidateTile = false;
    for (int ty = 0; ty < tileRows; ++ty) {
        const int y0 = std::max(2, ty * kHotTileSize);
        const int y1 = std::min(height - 2, (ty + 1) * kHotTileSize);
        if (y1 <= y0) {
            continue;
        }
        for (int tx = 0; tx < tileCols; ++tx) {
            const int x0 = std::max(2, tx * kHotTileSize);
            const int x1 = std::min(width - 2, (tx + 1) * kHotTileSize);
            if (x1 <= x0) {
                continue;
            }
            float maxVal = 0.0f;
            double sumVal = 0.0;
            int cnt = 0;
            for (int y = y0; y < y1; y += 4) {
                const int row = y * srcStride;
                for (int x = x0; x < x1; x += 4) {
                    const float v = static_cast<float>(srcPixels[row + x]);
                    maxVal = std::max(maxVal, v);
                    sumVal += v;
                    ++cnt;
                }
            }
            if (cnt <= 0) {
                continue;
            }
            const float meanVal = static_cast<float>(sumVal / std::max(1, cnt));
            const int cx = (x0 + x1) >> 1;
            const int cy = (y0 + y1) >> 1;
            const float tileNoise = sampleTileNoise(noiseMap, cx, cy);
            const float noiseScale =
                clampFloat(0.8f + 0.4f * (tileNoise / std::max(1.0f, globalNoise)),
                           0.7f, 1.4f);
            const float tileGate =
                threshold * adaptive.hotThresholdScale * noiseScale * 0.95f;
            if (maxVal > meanVal + tileGate) {
                tileCandidate[static_cast<size_t>(ty * tileCols + tx)] = 1;
                hasAnyCandidateTile = true;
            }
        }
    }
    if (!hasAnyCandidateTile) {
        return;
    }

    struct WorkerStats {
        int repaired = 0;
        int rewrite = 0;
        int strongRewrite = 0;
        float boundarySum = 0.0f;
        int boundaryCount = 0;
    };

    const auto processRows = [&](int yBegin, int yEnd, WorkerStats* outStats) {
        if (outStats == nullptr) {
            return;
        }
        for (int y = yBegin; y < yEnd; ++y) {
            const int tileY = y / kHotTileSize;
            const int tileRowBase = tileY * tileCols;
            const size_t srcRow = static_cast<size_t>(y * srcStride);
            const size_t dstRow = static_cast<size_t>(y * dstStride);
            const size_t mapRow = static_cast<size_t>(y * width);
            const size_t rowM2 = static_cast<size_t>((y - 2) * srcStride);
            const size_t rowP2 = static_cast<size_t>((y + 2) * srcStride);
            for (int x = 2; x < width - 2; ++x) {
                if (tileCandidate[static_cast<size_t>(
                        tileRowBase + (x / kHotTileSize))] == 0) {
                    continue;
                }

                const size_t srcIdx = srcRow + static_cast<size_t>(x);
                const size_t dstIdx = dstRow + static_cast<size_t>(x);
                const size_t mapIdx = mapRow + static_cast<size_t>(x);
                const float center = static_cast<float>(srcPixels[srcIdx]);

                // Same-color 8-neighborhood (in-bounds by loop constraints).
                const float s0 = static_cast<float>(srcPixels[srcRow + static_cast<size_t>(x - 2)]);
                const float s1 = static_cast<float>(srcPixels[srcRow + static_cast<size_t>(x + 2)]);
                const float s2 = static_cast<float>(srcPixels[rowM2 + x]);
                const float s3 = static_cast<float>(srcPixels[rowP2 + x]);
                const float s4 = static_cast<float>(srcPixels[rowM2 + static_cast<size_t>(x - 2)]);
                const float s5 = static_cast<float>(srcPixels[rowP2 + static_cast<size_t>(x + 2)]);
                const float s6 = static_cast<float>(srcPixels[rowP2 + static_cast<size_t>(x - 2)]);
                const float s7 = static_cast<float>(srcPixels[rowM2 + static_cast<size_t>(x + 2)]);

                const float sum = s0 + s1 + s2 + s3 + s4 + s5 + s6 + s7;
                const float mean = sum * 0.125f;
                const float minV = std::min(std::min(std::min(s0, s1), std::min(s2, s3)),
                                            std::min(std::min(s4, s5), std::min(s6, s7)));
                const float maxV = std::max(std::max(std::max(s0, s1), std::max(s2, s3)),
                                            std::max(std::max(s4, s5), std::max(s6, s7)));
                const float robustCenter = (sum - minV - maxV) / 6.0f;
                const float d0 = std::fabs(s0 - robustCenter);
                const float d1 = std::fabs(s1 - robustCenter);
                const float d2 = std::fabs(s2 - robustCenter);
                const float d3 = std::fabs(s3 - robustCenter);
                const float d4 = std::fabs(s4 - robustCenter);
                const float d5 = std::fabs(s5 - robustCenter);
                const float d6 = std::fabs(s6 - robustCenter);
                const float d7 = std::fabs(s7 - robustCenter);
                const float mad = (d0 + d1 + d2 + d3 + d4 + d5 + d6 + d7) * 0.125f;
                const float spread = std::max(
                    std::max(std::max(d0, d1), std::max(d2, d3)),
                    std::max(std::max(d4, d5), std::max(d6, d7)));

                const int channel = cfaChannelIndex(x, y, bayerPattern);
                const float tileNoise = sampleTileNoise(noiseMap, x, y);
                const float noiseRatio = tileNoise / std::max(1.0f, globalNoise);
                const float texRatio = textureRatio(textureMap, x, y);
                const float sigmaLocal = channelSigmaAt(
                    channelNoise, channel, center,
                    blackLevelByChannel[static_cast<size_t>(channel)],
                    isoValue, config);
                const float cfaScale = cfaStrengthScale(config, channel);
                const float wbScale = clampFloat(
                    1.0f + config.wbThresholdInfluence *
                               (wbScaleByChannel[static_cast<size_t>(channel)] - 1.0f),
                    0.70f, 1.50f);
                const float thresholdLocal = threshold *
                                             kChannelThresholdScale[static_cast<size_t>(channel)] *
                                             cfaScale * wbScale *
                                             clampFloat(0.8f + 0.45f * noiseRatio, 0.70f, 1.45f) *
                                             adaptive.hotThresholdScale *
                                             clampFloat(
                                                 sigmaLocal /
                                                     std::max(1.0f, channelNoise.globalSigma),
                                                 0.70f, 1.40f);
                const float dynamicGate = thresholdLocal + 2.0f * std::max(1.0f, mad);
                const float edgeMetric = std::max(std::fabs(s0 - s1), std::fabs(s2 - s3));
                const bool isBrightOutlier =
                    (center > robustCenter + dynamicGate) &&
                    (center > mean + thresholdLocal);
                const bool stableNeighborhood = spread < dynamicGate * 0.8f;
                const float edgeScale = highTextureEdgeScale(texRatio, config);
                const bool edgeSafe = edgeMetric < dynamicGate * 1.8f * edgeScale;
                if (!(isBrightOutlier && stableNeighborhood && edgeSafe)) {
                    continue;
                }

                const float normalizedDelta =
                    (center - robustCenter) / std::max(1.0f, thresholdLocal);
                const float outlierBoost =
                    robustOutlierBoost(normalizedDelta, adaptive.robustTukeyC);
                const float darkGate = darkRegionGate(
                    center, blackLevelByChannel[static_cast<size_t>(channel)],
                    sigmaLocal,
                    config, adaptive);
                const float sceneScale = tileSceneScale(
                    config, lumaMap, textureMap, x, y,
                    blackLevelByChannel[static_cast<size_t>(channel)],
                    adaptive.motion);
                const float darkLowTexScale =
                    darkLowTextureScale(texRatio, darkGate, config);
                const int persistentScore =
                    usePersistentMap ? static_cast<int>(localPersistentScores[mapIdx]) : 0;
                const float persistentBoost =
                    (persistentScore >= config.persistentDefectHitThreshold)
                        ? config.persistentDefectPullBoost
                        : 0.0f;
                const float pull = clampFloat(
                    (0.25f + 0.75f * outlierBoost) * darkGate * darkLowTexScale *
                        sceneScale * (1.0f + persistentBoost),
                    0.0f, 1.0f);
                float corrected = center + (robustCenter - center) * pull;
                const float boundaryScale = boundaryGuardScale(src, x, y, config);
                corrected = center + (corrected - center) * boundaryScale;
                corrected = enforceColorConsistency(
                    src, x, y, corrected, colorConsistencyStrength,
                    bayerPattern, config);
                const int oldValue = static_cast<int>(std::lround(center));
                const int newValue =
                    clampInt(static_cast<int>(std::lround(corrected)), 0, 65535);
                dstPixels[dstIdx] = static_cast<uint16_t>(newValue);
                outStats->boundarySum += boundaryScale;
                outStats->boundaryCount += 1;
                const int absChange = std::abs(newValue - oldValue);
                if (absChange > 0) {
                    outStats->rewrite += 1;
                }
                if (absChange > static_cast<int>(thresholdLocal * 0.8f)) {
                    outStats->strongRewrite += 1;
                }
                if (usePersistentMap) {
                    const uint8_t next = static_cast<uint8_t>(std::min(
                        config.persistentDefectMaxCount, persistentScore + 1));
                    localPersistentScores[mapIdx] = next;
                }
                outStats->repaired += 1;
            }
        }
    };

    const int yBegin = 2;
    const int yEnd = height - 2;
    const int rowCount = std::max(0, yEnd - yBegin);
    const int rowBlock = std::max(16, std::min(256, config.hotPixelRepairRowBlock));
    const int blockCount = (rowCount + rowBlock - 1) / rowBlock;
    const unsigned hw = std::max(1u, std::thread::hardware_concurrency());
    const unsigned threadCap =
        static_cast<unsigned>(config.hotPixelRepairMaxThreads > 0
                                  ? std::max(1, config.hotPixelRepairMaxThreads)
                                  : 4);
    const int threadCount =
        std::max(1, std::min(blockCount, static_cast<int>(std::min(hw, threadCap))));
    if (stats != nullptr) {
        stats->hotPixelThreadCount = threadCount;
    }

    int repaired = 0;
    int rewriteAccum = 0;
    int strongRewriteAccum = 0;
    float boundaryAccum = 0.0f;
    int boundaryCountAccum = 0;
    if (threadCount <= 1 || blockCount <= 1) {
        WorkerStats one;
        processRows(yBegin, yEnd, &one);
        repaired = one.repaired;
        rewriteAccum = one.rewrite;
        strongRewriteAccum = one.strongRewrite;
        boundaryAccum = one.boundarySum;
        boundaryCountAccum = one.boundaryCount;
    } else {
        std::atomic<int> nextBlock(0);
        std::vector<WorkerStats> workerStats(
            static_cast<size_t>(threadCount));
        std::vector<std::thread> workers;
        workers.reserve(static_cast<size_t>(threadCount));
        for (int t = 0; t < threadCount; ++t) {
            workers.emplace_back([&, t]() {
                while (true) {
                    const int block = nextBlock.fetch_add(1, std::memory_order_relaxed);
                    if (block >= blockCount) {
                        break;
                    }
                    const int by = yBegin + block * rowBlock;
                    const int ey = std::min(yEnd, by + rowBlock);
                    processRows(by, ey, &workerStats[static_cast<size_t>(t)]);
                }
            });
        }
        for (std::thread& worker : workers) {
            worker.join();
        }
        for (const WorkerStats& ws : workerStats) {
            repaired += ws.repaired;
            rewriteAccum += ws.rewrite;
            strongRewriteAccum += ws.strongRewrite;
            boundaryAccum += ws.boundarySum;
            boundaryCountAccum += ws.boundaryCount;
        }
    }

    if (rewriteCount != nullptr) {
        *rewriteCount += rewriteAccum;
    }
    if (strongRewriteCount != nullptr) {
        *strongRewriteCount += strongRewriteAccum;
    }
    if (boundaryScaleSum != nullptr && boundaryScaleCount != nullptr) {
        *boundaryScaleSum += boundaryAccum;
        *boundaryScaleCount += boundaryCountAccum;
    }

    if (usePersistentMap) {
        std::lock_guard<std::mutex> lock(gPersistentDefectMapMutex);
        if (gPersistentDefectMap.width == raw->width &&
            gPersistentDefectMap.height == raw->height &&
            gPersistentDefectMap.scores.size() == localPersistentScores.size()) {
            for (size_t i = 0; i < localPersistentScores.size(); ++i) {
                gPersistentDefectMap.scores[i] = std::max(
                    gPersistentDefectMap.scores[i], localPersistentScores[i]);
            }
        }
    }
    if (stats != nullptr) {
        stats->repairedHotPixels = repaired;
    }
}

bool hasHotPixelCandidateTileFast(const RawFrame& raw,
                                  float threshold,
                                  const AdaptiveTuning& adaptive) {
    if (!raw.isValid() || raw.width < 5 || raw.height < 5) {
        return false;
    }
    constexpr int kHotTileSize = 64;
    const int width = raw.width;
    const int height = raw.height;
    const int stride = raw.stride;
    const uint16_t* pixels = raw.pixels.data();
    if (pixels == nullptr) {
        return false;
    }
    const int tileCols = (width + kHotTileSize - 1) / kHotTileSize;
    const int tileRows = (height + kHotTileSize - 1) / kHotTileSize;
    const float preGate =
        std::max(1.0f, threshold * adaptive.hotThresholdScale * 0.60f);
    for (int ty = 0; ty < tileRows; ++ty) {
        const int y0 = std::max(2, ty * kHotTileSize);
        const int y1 = std::min(height - 2, (ty + 1) * kHotTileSize);
        if (y1 <= y0) {
            continue;
        }
        for (int tx = 0; tx < tileCols; ++tx) {
            const int x0 = std::max(2, tx * kHotTileSize);
            const int x1 = std::min(width - 2, (tx + 1) * kHotTileSize);
            if (x1 <= x0) {
                continue;
            }
            float maxVal = 0.0f;
            double sumVal = 0.0;
            int cnt = 0;
            for (int y = y0; y < y1; y += 4) {
                const int row = y * stride;
                for (int x = x0; x < x1; x += 4) {
                    const float v = static_cast<float>(pixels[row + x]);
                    maxVal = std::max(maxVal, v);
                    sumVal += v;
                    ++cnt;
                }
            }
            if (cnt <= 0) {
                continue;
            }
            const float meanVal = static_cast<float>(sumVal / std::max(1, cnt));
            if (maxVal > meanVal + preGate) {
                return true;
            }
        }
    }
    return false;
}

void applyGainAwareNormalization(RawFrame* raw,
                                 float gain,
                                 const ConditionerConfig& config,
                                 const std::array<float, 4>& blackLevelByChannel,
                                 const std::array<float, 4>& wbScaleByChannel,
                                 float isoValue,
                                 const TileNoiseMap* noiseMap,
                                 const TileTextureMap* textureMap,
                                 const TileLumaMap* lumaMap,
                                 const ChannelNoiseModel& channelNoise,
                                 const AdaptiveTuning& adaptive,
                                 float colorConsistencyStrength,
                                 BayerPattern bayerPattern,
                                 int* rewriteCount,
                                 int* strongRewriteCount,
                                 float* boundaryScaleSum,
                                 int* boundaryScaleCount) {
    if (raw == nullptr || !config.enableGainAwareNormalization || raw->width < 5 || raw->height < 5) {
        return;
    }

    const float normalizedGain = std::max(1.0f, gain) / std::max(1.0f, config.gainAnchor);
    const float blend = clampFloat(
        (normalizedGain - 1.0f) * config.gainNormalizationStrength,
        0.0f,
        0.18f) * adaptive.gainNormScale;
    if (blend <= 0.0f) {
        return;
    }

    RawFrame src = *raw;
    const float noiseFloor = 6.0f + 2.0f * normalizedGain;
    const float globalNoise =
        (noiseMap != nullptr) ? std::max(1.0f, noiseMap->globalNoise) : 1.0f;
    constexpr std::array<float, 4> kChannelBlendScale = {
        1.10f, 0.95f, 0.95f, 1.10f};
    for (int y = 2; y < raw->height - 2; ++y) {
        for (int x = 2; x < raw->width - 2; ++x) {
            const float center = static_cast<float>(src.getClamped(x, y));
            const LocalReference ref = computeLocalReference(src, x, y);
            const float localMean = ref.blendedMean;
            const float residual = center - localMean;
            const int channel = cfaChannelIndex(x, y, bayerPattern);
            const float tileNoise = sampleTileNoise(noiseMap, x, y);
            const float noiseRatio = tileNoise / std::max(1.0f, globalNoise);
            const float texRatio = textureRatio(textureMap, x, y);
            const float sigmaLocal = channelSigmaAt(
                channelNoise, channel, center,
                blackLevelByChannel[static_cast<size_t>(channel)], isoValue, config);
            const float cfaScale = cfaStrengthScale(config, channel);
            const float wbScale = clampFloat(
                1.0f + config.wbThresholdInfluence *
                           (wbScaleByChannel[static_cast<size_t>(channel)] - 1.0f),
                0.70f, 1.50f);
            const float noiseFloorLocal =
                noiseFloor * cfaScale * wbScale *
                clampFloat(0.8f + 0.6f * noiseRatio, 0.7f, 1.8f) *
                clampFloat(
                    sigmaLocal /
                        std::max(1.0f, channelNoise.globalSigma),
                    0.65f, 1.60f);
            const float edgeNorm = std::max(1.0f, noiseFloorLocal * 6.0f);
            const float edgeMetric = ref.edgeMetric;
            const float edgeProtect = clampFloat(
                (1.0f - edgeMetric / edgeNorm) * highTextureEdgeScale(texRatio, config),
                0.0f,
                1.0f);
            if (edgeProtect <= 0.05f) {
                continue;
            }
            const float darkGate = darkRegionGate(
                center, blackLevelByChannel[static_cast<size_t>(channel)],
                sigmaLocal,
                config, adaptive);
            if (darkGate <= 0.02f) {
                continue;
            }

            const float absResidual = std::fabs(residual);
            if (absResidual <= noiseFloorLocal) {
                continue;
            }
            const float normalizedDelta = absResidual / std::max(1.0f, noiseFloorLocal);
            const float outlierBoost = robustOutlierBoost(normalizedDelta, adaptive.robustTukeyC);
            const float detailPreserve = clampFloat(
                (absResidual - noiseFloorLocal) / std::max(1.0f, noiseFloorLocal * 10.0f),
                0.0f,
                1.0f);
            const float darkLowTexScale = darkLowTextureScale(texRatio, darkGate, config);
            const float sceneScale = tileSceneScale(
                config, lumaMap, textureMap, x, y,
                blackLevelByChannel[static_cast<size_t>(channel)], adaptive.motion);
            const float localBlend = blend *
                                     kChannelBlendScale[static_cast<size_t>(channel)] *
                                     edgeProtect *
                                     (0.25f + 0.75f * outlierBoost) *
                                     (1.0f - 0.75f * detailPreserve) *
                                     darkGate *
                                     darkLowTexScale *
                                     sceneScale;
            if (localBlend <= 0.001f) {
                continue;
            }
            const float targetResidual = residual * (1.0f - localBlend);
            const float adjustment = clampFloat(
                targetResidual - residual,
                -config.maxGainAdjustment * adaptive.maxAdjustmentScale,
                config.maxGainAdjustment * adaptive.maxAdjustmentScale);
            float corrected = center + adjustment;
            const float boundaryScale = boundaryGuardScale(src, x, y, config);
            corrected = center + (corrected - center) * boundaryScale;
            corrected = enforceColorConsistency(
                src, x, y, corrected, colorConsistencyStrength, bayerPattern, config);
            if (std::fabs(corrected - center) < config.highFrequencyMinWritebackDelta) {
                continue;
            }
            const int oldValue = static_cast<int>(std::lround(center));
            const int newValue = clampInt(static_cast<int>(std::lround(corrected)), 0, 65535);
            raw->pixels[y * raw->stride + x] = static_cast<uint16_t>(newValue);
            if (boundaryScaleSum != nullptr && boundaryScaleCount != nullptr) {
                *boundaryScaleSum += boundaryScale;
                *boundaryScaleCount += 1;
            }
            const int absChange = std::abs(newValue - oldValue);
            if (absChange > 0 && rewriteCount != nullptr) {
                *rewriteCount += 1;
            }
            if (absChange > static_cast<int>(noiseFloorLocal) && strongRewriteCount != nullptr) {
                *strongRewriteCount += 1;
            }
        }
    }
}

void suppressHighFrequencyAnomalies(RawFrame* raw,
                                    float threshold,
                                    float strength,
                                    float maxAdjustment,
                                    const ConditionerConfig& config,
                                    const std::array<float, 4>& blackLevelByChannel,
                                    const std::array<float, 4>& wbScaleByChannel,
                                    float isoValue,
                                    const TileNoiseMap* noiseMap,
                                    const TileTextureMap* textureMap,
                                    const TileLumaMap* lumaMap,
                                    const ChannelNoiseModel& channelNoise,
                                    const AdaptiveTuning& adaptive,
                                    float colorConsistencyStrength,
                                    BayerPattern bayerPattern,
                                    int* rewriteCount,
                                    int* strongRewriteCount,
                                    float* boundaryScaleSum,
                                    int* boundaryScaleCount,
                                    DebugStats* stats) {
    if (raw == nullptr || raw->width < 5 || raw->height < 5 || strength <= 0.0f) {
        return;
    }

    RawFrame src = *raw;
    int suppressed = 0;
    const float globalNoise =
        (noiseMap != nullptr) ? std::max(1.0f, noiseMap->globalNoise) : 1.0f;
    constexpr std::array<float, 4> kChannelThresholdScale = {
        0.90f, 1.00f, 1.00f, 0.90f};
    constexpr std::array<float, 4> kChannelStrengthScale = {
        1.15f, 1.00f, 1.00f, 1.15f};
    for (int y = 2; y < raw->height - 2; ++y) {
        for (int x = 2; x < raw->width - 2; ++x) {
            const float center = static_cast<float>(src.getClamped(x, y));
            const LocalReference ref = computeLocalReference(src, x, y);
            const float localMean = ref.blendedMean;
            const float delta = center - localMean;
            const int channel = cfaChannelIndex(x, y, bayerPattern);
            const float tileNoise = sampleTileNoise(noiseMap, x, y);
            const float noiseRatio = tileNoise / std::max(1.0f, globalNoise);
            const float texRatio = textureRatio(textureMap, x, y);
            const float sigmaLocal = channelSigmaAt(
                channelNoise, channel, center,
                blackLevelByChannel[static_cast<size_t>(channel)], isoValue, config);
            const float cfaScale = cfaStrengthScale(config, channel);
            const float wbScale = clampFloat(
                1.0f + config.wbThresholdInfluence *
                           (wbScaleByChannel[static_cast<size_t>(channel)] - 1.0f),
                0.70f, 1.50f);
            const float thresholdLocal = threshold *
                                         kChannelThresholdScale[static_cast<size_t>(channel)] *
                                         cfaScale * wbScale *
                                         clampFloat(0.8f + 0.7f * noiseRatio, 0.7f, 1.8f) *
                                         clampFloat(
                                             sigmaLocal /
                                                 std::max(1.0f, channelNoise.globalSigma),
                                             0.65f, 1.60f);
            const float absDelta = std::fabs(delta);
            if (absDelta <= thresholdLocal) {
                continue;
            }
            const float edgeMetric = ref.edgeMetric;
            const float edgeNorm = std::max(1.0f, thresholdLocal * 3.5f);
            const float edgeProtect = clampFloat(
                (1.0f - edgeMetric / edgeNorm) * highTextureEdgeScale(texRatio, config),
                0.0f,
                1.0f);
            if (edgeProtect <= 0.05f) {
                continue;
            }
            const float darkGate = darkRegionGate(
                center, blackLevelByChannel[static_cast<size_t>(channel)],
                sigmaLocal,
                config, adaptive);
            if (darkGate <= 0.02f) {
                continue;
            }
            const float normalizedDelta = absDelta / std::max(1.0f, thresholdLocal);
            const float outlierBoost = robustOutlierBoost(normalizedDelta, adaptive.robustTukeyC);
            const float darkLowTexScale = darkLowTextureScale(texRatio, darkGate, config);
            const float directionalScale = directionalHfScale(src, x, y, config);
            const float sceneScale = tileSceneScale(
                config, lumaMap, textureMap, x, y,
                blackLevelByChannel[static_cast<size_t>(channel)], adaptive.motion);
            const float localStrength = strength *
                                        kChannelStrengthScale[static_cast<size_t>(channel)] *
                                        edgeProtect *
                                        (0.2f + 0.8f * outlierBoost) *
                                        adaptive.hfStrengthScale *
                                        darkGate *
                                        darkLowTexScale *
                                        directionalScale *
                                        sceneScale;
            if (localStrength <= 0.001f) {
                continue;
            }
            const float clippedDelta = delta * (1.0f - localStrength);
            const float adjustment = clampFloat(
                clippedDelta - delta,
                -maxAdjustment * adaptive.maxAdjustmentScale,
                maxAdjustment * adaptive.maxAdjustmentScale);
            float corrected = center + adjustment;
            const float boundaryScale = boundaryGuardScale(src, x, y, config);
            corrected = center + (corrected - center) * boundaryScale;
            corrected = enforceColorConsistency(
                src, x, y, corrected, colorConsistencyStrength, bayerPattern, config);
            if (std::fabs(corrected - center) < 1.50f) {
                continue;
            }
            const int oldValue = static_cast<int>(std::lround(center));
            const int newValue = clampInt(static_cast<int>(std::lround(corrected)), 0, 65535);
            raw->pixels[y * raw->stride + x] = static_cast<uint16_t>(newValue);
            if (boundaryScaleSum != nullptr && boundaryScaleCount != nullptr) {
                *boundaryScaleSum += boundaryScale;
                *boundaryScaleCount += 1;
            }
            const int absChange = std::abs(newValue - oldValue);
            if (absChange > 0 && rewriteCount != nullptr) {
                *rewriteCount += 1;
            }
            if (absChange > static_cast<int>(thresholdLocal) && strongRewriteCount != nullptr) {
                *strongRewriteCount += 1;
            }
            if (absChange >= 1) {
                ++suppressed;
            }
        }
    }
    if (stats != nullptr) {
        stats->suppressedHighFrequencyPixels = suppressed;
    }
}

void applyDarkChromaStabilization(RawFrame* raw,
                                  const ConditionerConfig& config,
                                  const std::array<float, 4>& blackLevelByChannel,
                                  const std::array<float, 4>& wbScaleByChannel,
                                  BayerPattern bayerPattern,
                                  float temporalStrengthScale,
                                  int* rewriteCount,
                                  int* strongRewriteCount,
                                  int* stabilizedPixels,
                                  float* boundaryScaleSum,
                                  int* boundaryScaleCount) {
    if (raw == nullptr || !config.enableDarkChromaStabilization ||
        raw->width < 5 || raw->height < 5) {
        return;
    }
    RawFrame src = *raw;
    const float darkThBase =
        0.25f * (blackLevelByChannel[0] + blackLevelByChannel[1] +
                 blackLevelByChannel[2] + blackLevelByChannel[3]) +
        config.darkChromaLumaThreshold;
    const float ratioPull = clampFloat(
        config.darkChromaStabilizationStrength * temporalStrengthScale, 0.0f, 1.0f);
    const float gFloor = std::max(1.0f, config.chromaRatioMinGreen);
    int changed = 0;
    for (int y = 2; y < raw->height - 2; ++y) {
        for (int x = 2; x < raw->width - 2; ++x) {
            const int channel = cfaChannelIndex(x, y, bayerPattern);
            if (channel == 1 || channel == 2) {
                continue;
            }
            const float center = static_cast<float>(src.getClamped(x, y));
            const float darkTh = darkThBase +
                                 config.blackLevelSigmaInfluence *
                                     (blackLevelByChannel[static_cast<size_t>(channel)] -
                                      blackLevelByChannel[1]);
            const float edge = sameColorEdgeMetric2(src, x, y);
            if (edge > config.boundaryGradientThreshold * 1.2f) {
                continue;
            }
            const auto sameColorSamples = sameColorSamples8(src, x, y);
            const float sameColorMedian = medianOf8(sameColorSamples);
            auto sameColorAbsDev = sameColorSamples;
            for (float& sample : sameColorAbsDev) {
                sample = std::fabs(sample - sameColorMedian);
            }
            const float localMad = medianOf8(sameColorAbsDev);
            const float wideSameColorMedian = sameColorWideMedian16(src, x, y);
            const float wideSameColorMad = sameColorWideMad16(src, x, y);
            const float localFlatGate = clampFloat(
                1.0f - localMad /
                           std::max(2.0f, config.boundaryGradientThreshold * 0.12f),
                0.0f,
                1.0f);
            const float broadFlatGate = clampFloat(
                1.0f - wideSameColorMad /
                           std::max(2.0f, config.boundaryGradientThreshold * 0.22f),
                0.0f,
                1.0f);
            const float flatGate = std::max(localFlatGate, broadFlatGate * 0.90f);
            if (localFlatGate <= 0.02f && broadFlatGate <= 0.02f) {
                continue;
            }
            const float darkGate = clampFloat(
                (darkTh + config.darkChromaLumaThreshold *
                              (0.55f + 0.35f * broadFlatGate) -
                 center) /
                    std::max(12.0f, darkTh + config.darkChromaLumaThreshold * 0.75f),
                0.0f,
                1.0f);
            if (center > darkTh +
                              config.darkChromaLumaThreshold *
                                  (0.70f + 0.35f * broadFlatGate) &&
                flatGate < 0.30f) {
                continue;
            }
            const float centerResidual = center - sameColorMedian;
            const float clusterResidual = sameColorMedian - wideSameColorMedian;
            const float sampleSupportThreshold =
                std::max(1.0f, localMad * (1.20f - 0.35f * flatGate));
            int sampleSupport = 0;
            for (float sample : sameColorSamples) {
                const float dev = sample - sameColorMedian;
                if (std::fabs(dev) < sampleSupportThreshold * 0.80f) {
                    continue;
                }
                if (dev * centerResidual > 0.0f) {
                    ++sampleSupport;
                }
            }
            const float sampleIsolateConf = clampFloat(
                1.0f - static_cast<float>(sampleSupport) / 6.0f,
                0.0f,
                1.0f);
            const float gMean = greenCrossMedian4(src, x, y);
            const float baseRatio = center / std::max(gFloor, gMean);
            std::array<float, 8> ratios = {};
            const std::array<std::pair<int, int>, 8> offsets = {{
                {-2, 0}, {2, 0}, {0, -2}, {0, 2},
                {-2, -2}, {2, 2}, {-2, 2}, {2, -2}
            }};
            for (size_t i = 0; i < offsets.size(); ++i) {
                const int nx = x + offsets[i].first;
                const int ny = y + offsets[i].second;
                const float n = static_cast<float>(src.getClamped(nx, ny));
                const float ng = greenCrossMedian4(src, nx, ny);
                ratios[i] = n / std::max(gFloor, ng);
            }
            std::sort(ratios.begin(), ratios.end());
            const float medianRatio = 0.5f * (ratios[3] + ratios[4]);
            auto ratioAbsDev = ratios;
            for (float& ratio : ratioAbsDev) {
                ratio = std::fabs(ratio - medianRatio);
            }
            const float ratioMad = medianOf8(ratioAbsDev);
            const float ratioConf = clampFloat(
                1.0f - ratioMad /
                           std::max(0.02f, std::fabs(medianRatio) * 0.10f + 0.02f),
                0.0f,
                1.0f);
            if (ratioConf <= 0.05f) {
                continue;
            }
            const float ratioResidual = baseRatio - medianRatio;
            const float ratioSupportThreshold =
                std::max(0.015f, ratioMad * (1.35f - 0.25f * flatGate));
            int coherentSupport = 0;
            for (float ratio : ratios) {
                const float dev = ratio - medianRatio;
                if (std::fabs(dev) < ratioSupportThreshold) {
                    continue;
                }
                if (dev * ratioResidual > 0.0f) {
                    ++coherentSupport;
                }
            }
            const float ratioIsolateConf = clampFloat(
                1.0f - static_cast<float>(coherentSupport) / 6.0f,
                0.0f,
                1.0f);
            const float ratioOutlier =
                std::max(0.0f, std::fabs(ratioResidual) - ratioSupportThreshold);
            const float ratioOutlierConf = clampFloat(
                ratioOutlier /
                    std::max(0.02f, std::fabs(medianRatio) * 0.08f + 0.02f),
                0.0f,
                1.0f);
            const float centerOutlierConf = clampFloat(
                (std::fabs(centerResidual) - sampleSupportThreshold * 0.65f) /
                    std::max(1.0f, sampleSupportThreshold * 1.8f),
                0.0f,
                1.0f);
            const float clusterThreshold = std::max(
                1.0f,
                wideSameColorMad * (0.95f - 0.20f * flatGate) +
                    localMad * (0.55f - 0.10f * flatGate));
            const float clusterOutlier = std::max(
                0.0f, std::fabs(clusterResidual) - clusterThreshold);
            const float clusterOutlierConf = clampFloat(
                clusterOutlier /
                    std::max(1.0f, clusterThreshold * (0.95f - 0.15f * darkGate)),
                0.0f,
                1.0f);
            const float isolateConf = clampFloat(
                0.22f * sampleIsolateConf +
                    0.16f * ratioIsolateConf +
                    0.16f * ratioOutlierConf +
                    0.18f * centerOutlierConf +
                    0.28f * clusterOutlierConf,
                0.0f,
                1.0f);
            const float activation = clampFloat(
                0.26f * isolateConf +
                    0.16f * centerOutlierConf +
                    0.28f * clusterOutlierConf +
                    0.20f * flatGate +
                    0.10f * darkGate,
                0.0f,
                1.0f);
            if (activation <= 0.10f &&
                ratioOutlierConf <= 0.08f &&
                centerOutlierConf <= 0.08f &&
                clusterOutlierConf <= 0.08f) {
                continue;
            }
            const float effectiveOutlier =
                std::max(
                    std::max(isolateConf, ratioOutlierConf),
                    std::max(centerOutlierConf, clusterOutlierConf));
            const float localPull = clampFloat(
                ratioPull *
                    (0.90f + 0.60f * flatGate + 0.25f * darkGate) *
                    (0.16f + 0.12f * ratioConf + 1.20f * effectiveOutlier +
                     1.15f * clusterOutlierConf),
                0.0f,
                1.0f);
            const float centerLambda =
                std::max(
                    0.35f,
                    (localMad + 0.45f) *
                        (0.38f - 0.08f * flatGate - 0.04f * clusterOutlierConf));
            const float shrunkCenterResidual =
                (centerResidual >= 0.0f ? 1.0f : -1.0f) *
                std::max(
                    0.0f,
                    std::fabs(centerResidual) -
                        centerLambda *
                            (1.15f + 1.70f * effectiveOutlier +
                             0.80f * clusterOutlierConf + 0.22f * darkGate) *
                            localPull);
            const float clusterClamp =
                std::max(1.10f, wideSameColorMad * (1.90f + 0.70f * flatGate) + 0.55f);
            const float clusterTarget =
                sameColorMedian +
                clampFloat(wideSameColorMedian - sameColorMedian,
                           -clusterClamp,
                           clusterClamp) *
                    clampFloat(
                        0.16f + 0.68f * clusterOutlierConf + 0.22f * flatGate,
                        0.10f,
                        0.82f);
            float medianTarget = sameColorMedian + shrunkCenterResidual;
            const float clusterBlend = clampFloat(
                0.18f + 0.62f * clusterOutlierConf + 0.10f * broadFlatGate,
                0.18f,
                0.88f);
            medianTarget = medianTarget * (1.0f - clusterBlend) +
                           clusterTarget * clusterBlend;
            const float ratioLimit =
                (std::fabs(medianRatio) * config.chromaRatioDeltaLimit + 0.02f) *
                clampFloat(
                    0.34f + 0.08f * flatGate + 0.04f * darkGate +
                        0.06f * ratioConf + 0.04f * effectiveOutlier,
                    0.18f,
                    0.38f);
            const float constrainedRatio =
                medianRatio + clampFloat(ratioResidual, -ratioLimit, ratioLimit);
            const float ratioAnchor = constrainedRatio * gMean;
            const float ratioNudgeLimit =
                std::max(
                    0.65f,
                    (localMad + 0.50f) *
                        (0.18f + 0.12f * ratioConf + 0.10f * clusterOutlierConf));
            const float ratioWeight = clampFloat(
                0.01f + 0.02f * ratioConf + 0.03f * ratioOutlierConf +
                    0.02f * darkGate,
                0.01f,
                0.04f);
            float corrected =
                medianTarget +
                clampFloat(ratioAnchor - medianTarget, -ratioNudgeLimit, ratioNudgeLimit) *
                    ratioWeight;
            const float medianSnap = clampFloat(
                0.12f + 0.28f * activation + 0.18f * clusterOutlierConf +
                    0.08f * darkGate,
                0.08f,
                0.58f);
            corrected = corrected * (1.0f - medianSnap) + sameColorMedian * medianSnap;
            const float medianClamp =
                std::max(
                    1.20f,
                    localMad * (0.90f + 0.22f * darkGate) +
                        wideSameColorMad * (0.34f + 0.46f * clusterOutlierConf) + 0.45f);
            corrected = sameColorMedian + clampFloat(
                corrected - sameColorMedian, -medianClamp, medianClamp);
            const float wbScale = clampFloat(
                1.0f + config.wbThresholdInfluence *
                           (wbScaleByChannel[static_cast<size_t>(channel)] - 1.0f),
                0.70f, 1.50f);
            corrected = center + clampFloat(corrected - center,
                                            -config.darkChromaMaxAdjustment * wbScale,
                                            config.darkChromaMaxAdjustment * wbScale);
            const float boundaryScale = boundaryGuardScale(src, x, y, config);
            corrected = center + (corrected - center) * boundaryScale;
            corrected = enforceColorConsistency(src,
                                                x,
                                                y,
                                                corrected,
                                                config.colorConsistencyStrength,
                                                bayerPattern,
                                                config);
            if (std::fabs(corrected - center) < config.darkChromaMinWritebackDelta) {
                continue;
            }
            const int oldValue = static_cast<int>(std::lround(center));
            const int newValue = clampInt(static_cast<int>(std::lround(corrected)), 0, 65535);
            raw->pixels[y * raw->stride + x] = static_cast<uint16_t>(newValue);
            const int absChange = std::abs(newValue - oldValue);
            if (absChange > 0 && rewriteCount != nullptr) {
                *rewriteCount += 1;
                ++changed;
            }
            if (absChange > static_cast<int>(config.darkChromaMaxAdjustment * 0.5f) &&
                strongRewriteCount != nullptr) {
                *strongRewriteCount += 1;
            }
            if (boundaryScaleSum != nullptr && boundaryScaleCount != nullptr) {
                *boundaryScaleSum += boundaryScale;
                *boundaryScaleCount += 1;
            }
        }
    }
    if (stabilizedPixels != nullptr) {
        *stabilizedPixels = changed;
    }
}

void applyResidualShrink(RawFrame* raw,
                         const ConditionerConfig& config,
                         const std::array<float, 4>& blackLevelByChannel,
                         const std::array<float, 4>& wbScaleByChannel,
                         float isoValue,
                         const TileTextureMap* textureMap,
                         const TileLumaMap* lumaMap,
                         const ChannelNoiseModel& channelNoise,
                         const AdaptiveTuning& adaptive,
                         BayerPattern bayerPattern,
                         float temporalStrengthScale,
                         float residualP50,
                         float residualP90,
                         int* rewriteCount,
                         int* strongRewriteCount,
                         int* shrinkPixels,
                         float* boundaryScaleSum,
                         int* boundaryScaleCount) {
    if (raw == nullptr || !config.enableResidualShrink || raw->width < 5 || raw->height < 5) {
        return;
    }
    RawFrame src = *raw;
    const float strength =
        clampFloat(config.residualShrinkStrength * temporalStrengthScale, 0.0f, 1.0f);
    if (strength <= 0.001f) {
        return;
    }
    int changed = 0;
    for (int y = 2; y < raw->height - 2; ++y) {
        for (int x = 2; x < raw->width - 2; ++x) {
            const float center = static_cast<float>(src.getClamped(x, y));
            const LocalReference ref = computeLocalReference(src, x, y);
            const float residual = center - ref.blendedMean;
            const float absResidual = std::fabs(residual);
            const int channel = cfaChannelIndex(x, y, bayerPattern);
            const float sigmaLocal = channelSigmaAt(
                channelNoise, channel, center,
                blackLevelByChannel[static_cast<size_t>(channel)], isoValue, config);
            const float cfaScale = cfaStrengthScale(config, channel);
            const float wbScale = clampFloat(
                1.0f + config.wbThresholdInfluence *
                           (wbScaleByChannel[static_cast<size_t>(channel)] - 1.0f),
                0.70f, 1.50f);
            float lambda = std::max(1.0f, sigmaLocal * config.residualShrinkSigmaMul *
                                              cfaScale * wbScale);
            if (config.enableResidualQuantileAdaptation) {
                const float p50Base = std::max(1.0f, residualP50 * config.residualQuantileP50Scale);
                const float span = std::max(1.0f, residualP90 - residualP50);
                const float spanLift = 1.0f +
                    config.residualQuantileSpanInfluence *
                        clampFloat((absResidual - residualP50) / span, 0.0f, 1.0f);
                lambda = std::max(lambda, p50Base * spanLift);
            }
            if (absResidual <= lambda * 0.5f) {
                continue;
            }
            const float darkGate = darkRegionGate(
                center, blackLevelByChannel[static_cast<size_t>(channel)], sigmaLocal, config, adaptive);
            const float localMad = sameColorMad8(src, x, y);
            const float flatGate = clampFloat(
                1.0f - localMad /
                           std::max(2.0f, config.boundaryGradientThreshold * 0.16f),
                0.0f,
                1.0f);
            const float edge = sameColorEdgeMetric2(src, x, y);
            const float edgeFlatGate = clampFloat(
                1.0f - edge / std::max(8.0f, config.boundaryGradientThreshold * 0.85f),
                0.0f,
                1.0f);
            const float darkFlatBoost = flatGate * edgeFlatGate * darkGate;
            const float texRatio = textureRatio(textureMap, x, y);
            const float edgeProtect = highTextureEdgeScale(texRatio, config);
            const float sceneScale =
                tileSceneScale(config, lumaMap, textureMap, x, y,
                               blackLevelByChannel[static_cast<size_t>(channel)], adaptive.motion);
            lambda *= clampFloat(1.0f - 0.45f * darkFlatBoost, 0.45f, 1.0f);
            const float shrink =
                strength * (0.25f + 0.75f * darkGate) *
                (1.0f + 0.70f * darkFlatBoost) * edgeProtect * sceneScale;
            if (shrink <= 0.001f) {
                continue;
            }
            const float soft = std::max(0.0f, absResidual - lambda * shrink);
            const float targetResidual = (residual >= 0.0f) ? soft : -soft;
            float corrected = ref.blendedMean + targetResidual;
            corrected = center + clampFloat(corrected - center,
                                            -config.residualShrinkMaxAdjustment,
                                            config.residualShrinkMaxAdjustment);
            const float boundaryScale = boundaryGuardScale(src, x, y, config);
            corrected = center + (corrected - center) * boundaryScale;
            corrected = enforceColorConsistency(src,
                                                x,
                                                y,
                                                corrected,
                                                config.colorConsistencyStrength * 0.6f,
                                                bayerPattern,
                                                config);
            if (std::fabs(corrected - center) < config.residualShrinkMinWritebackDelta) {
                continue;
            }
            const int oldValue = static_cast<int>(std::lround(center));
            const int newValue = clampInt(static_cast<int>(std::lround(corrected)), 0, 65535);
            raw->pixels[y * raw->stride + x] = static_cast<uint16_t>(newValue);
            const int absChange = std::abs(newValue - oldValue);
            if (absChange > 0 && rewriteCount != nullptr) {
                *rewriteCount += 1;
                ++changed;
            }
            if (absChange > static_cast<int>(lambda) && strongRewriteCount != nullptr) {
                *strongRewriteCount += 1;
            }
            if (boundaryScaleSum != nullptr && boundaryScaleCount != nullptr) {
                *boundaryScaleSum += boundaryScale;
                *boundaryScaleCount += 1;
            }
        }
    }
    if (shrinkPixels != nullptr) {
        *shrinkPixels = changed;
    }
}

void applyDarkFlatDenoise(RawFrame* raw,
                          const ConditionerConfig& config,
                          BayerPattern bayerPattern,
                          float metadataBlack,
                          float temporalStrengthScale,
                          int* rewriteCount,
                          int* strongRewriteCount,
                          int* denoisedPixels,
                          float* boundaryScaleSum,
                          int* boundaryScaleCount) {
    if (raw == nullptr || !config.enableDarkFlatDenoise ||
        raw->width < 5 || raw->height < 5) {
        return;
    }
    RawFrame src = *raw;
    const float strength = clampFloat(
        config.darkFlatDenoiseStrength * temporalStrengthScale, 0.0f, 1.0f);
    if (strength <= 0.001f) {
        return;
    }
    const float darkThreshold =
        std::max(16.0f, metadataBlack + config.darkFlatLumaThreshold);
    const float edgeThreshold = std::max(4.0f, config.darkFlatGradientThreshold);
    int changed = 0;
    for (int y = 2; y < raw->height - 2; ++y) {
        for (int x = 2; x < raw->width - 2; ++x) {
            const float center = static_cast<float>(src.getClamped(x, y));
            if (center > darkThreshold) {
                continue;
            }
            const float edge = sameColorEdgeMetric2(src, x, y);
            if (edge > edgeThreshold) {
                continue;
            }
            const float meanSameColor = sameColorMean8(src, x, y);
            const float medianSameColor = sameColorMedian8(src, x, y);
            const float localMad = sameColorMad8(src, x, y);
            const float flatGate = clampFloat(
                1.0f - localMad / std::max(2.0f, edgeThreshold * 0.18f),
                0.0f,
                1.0f);
            if (flatGate <= 0.05f) {
                continue;
            }
            const float darkGate = clampFloat(
                (darkThreshold - center) / std::max(16.0f, darkThreshold - metadataBlack),
                0.0f,
                1.0f);
            const float target = medianSameColor * (0.75f + 0.20f * flatGate) +
                                 meanSameColor * (0.25f - 0.20f * flatGate);
            const float residual = center - target;
            const float absResidual = std::fabs(residual);
            const float localLambda = std::max(0.75f, localMad * (0.85f - 0.25f * flatGate));
            if (absResidual <= std::max(config.darkFlatMinPull, localLambda)) {
                continue;
            }
            const float localStrength = clampFloat(
                strength * (0.55f + 0.45f * flatGate) * (0.65f + 0.35f * darkGate),
                0.0f,
                1.0f);
            float keptResidual = absResidual * (1.0f - localStrength);
            keptResidual = std::max(keptResidual, localMad * (0.20f + 0.20f * (1.0f - flatGate)));
            float corrected = target + ((residual >= 0.0f) ? keptResidual : -keptResidual);
            corrected = center + clampFloat(
                corrected - center, -config.darkFlatMaxAdjustment, config.darkFlatMaxAdjustment);
            const float boundaryScale = boundaryGuardScale(src, x, y, config);
            corrected = center + (corrected - center) * boundaryScale;
            corrected = enforceColorConsistency(src,
                                                x,
                                                y,
                                                corrected,
                                                config.colorConsistencyStrength,
                                                bayerPattern,
                                                config);
            if (std::fabs(corrected - center) < config.darkFlatMinWritebackDelta) {
                continue;
            }
            const int oldValue = static_cast<int>(std::lround(center));
            const int newValue = clampInt(
                static_cast<int>(std::lround(corrected)), 0, 65535);
            raw->pixels[y * raw->stride + x] = static_cast<uint16_t>(newValue);
            const int absChange = std::abs(newValue - oldValue);
            if (absChange > 0) {
                ++changed;
                if (rewriteCount != nullptr) {
                    *rewriteCount += 1;
                }
            }
            if (absChange > static_cast<int>(config.darkFlatMaxAdjustment * 0.5f) &&
                strongRewriteCount != nullptr) {
                *strongRewriteCount += 1;
            }
            if (boundaryScaleSum != nullptr && boundaryScaleCount != nullptr) {
                *boundaryScaleSum += boundaryScale;
                *boundaryScaleCount += 1;
            }
        }
    }
    if (denoisedPixels != nullptr) {
        *denoisedPixels = changed;
    }
}

void applyFastDarkFlatDenoise(RawFrame* raw,
                              const ConditionerConfig& config,
                              BayerPattern bayerPattern,
                              float metadataBlack,
                              float temporalStrengthScale,
                              int* rewriteCount,
                              int* strongRewriteCount,
                              int* denoisedPixels,
                              float* boundaryScaleSum,
                              int* boundaryScaleCount) {
    if (raw == nullptr || !config.enableDarkFlatDenoise ||
        raw->width < 5 || raw->height < 5) {
        return;
    }
    RawFrame src = *raw;
    const float strength = clampFloat(
        config.darkFlatDenoiseStrength * temporalStrengthScale, 0.0f, 1.0f);
    if (strength <= 0.001f) {
        return;
    }
    const float darkThreshold =
        std::max(16.0f, metadataBlack + config.darkFlatLumaThreshold);
    const float edgeThreshold = std::max(4.0f, config.darkFlatGradientThreshold);
    int changed = 0;
    for (int y = 2; y < raw->height - 2; ++y) {
        const int row = y * raw->stride;
        for (int x = 2; x < raw->width - 2; ++x) {
            const float center = static_cast<float>(src.pixels[row + x]);
            if (center > darkThreshold) {
                continue;
            }

            const float left = static_cast<float>(src.pixels[row + x - 2]);
            const float right = static_cast<float>(src.pixels[row + x + 2]);
            const float up = static_cast<float>(src.pixels[row - 2 * src.stride + x]);
            const float down = static_cast<float>(src.pixels[row + 2 * src.stride + x]);
            const float h = std::fabs(left - right);
            const float v = std::fabs(up - down);
            const float edge = std::max(h, v);
            if (edge > edgeThreshold) {
                continue;
            }

            const float diag1 =
                static_cast<float>(src.pixels[(y - 2) * src.stride + x - 2]);
            const float diag2 =
                static_cast<float>(src.pixels[(y - 2) * src.stride + x + 2]);
            const float diag3 =
                static_cast<float>(src.pixels[(y + 2) * src.stride + x - 2]);
            const float diag4 =
                static_cast<float>(src.pixels[(y + 2) * src.stride + x + 2]);
            const float meanSameColor =
                (left + right + up + down + diag1 + diag2 + diag3 + diag4) * 0.125f;
            const float residual = center - meanSameColor;
            const float absResidual = std::fabs(residual);
            const float flatGate =
                clampFloat(1.0f - edge / edgeThreshold, 0.0f, 1.0f);
            if (flatGate <= 0.05f ||
                absResidual <= std::max(config.darkFlatMinPull, 1.0f + edge * 0.08f)) {
                continue;
            }

            const float darkGate = clampFloat(
                (darkThreshold - center) / std::max(16.0f, darkThreshold - metadataBlack),
                0.0f,
                1.0f);
            float localStrength =
                strength * (0.42f + 0.38f * flatGate) * (0.70f + 0.30f * darkGate);
            const int channel = cfaChannelIndex(x, y, bayerPattern);
            if (channel == 0 || channel == 3) {
                localStrength *= 0.72f;
            }
            localStrength = clampFloat(localStrength, 0.0f, 0.82f);

            float corrected = center - residual * localStrength;
            corrected = center + clampFloat(
                corrected - center, -config.darkFlatMaxAdjustment, config.darkFlatMaxAdjustment);
            if (std::fabs(corrected - center) < config.darkFlatMinWritebackDelta) {
                continue;
            }
            const int oldValue = static_cast<int>(std::lround(center));
            const int newValue = clampInt(
                static_cast<int>(std::lround(corrected)), 0, 65535);
            raw->pixels[static_cast<size_t>(row + x)] = static_cast<uint16_t>(newValue);
            const int absChange = std::abs(newValue - oldValue);
            if (absChange > 0) {
                ++changed;
                if (rewriteCount != nullptr) {
                    *rewriteCount += 1;
                }
            }
            if (absChange > static_cast<int>(config.darkFlatMaxAdjustment * 0.5f) &&
                strongRewriteCount != nullptr) {
                *strongRewriteCount += 1;
            }
            if (boundaryScaleSum != nullptr && boundaryScaleCount != nullptr) {
                *boundaryScaleSum += 1.0f;
                *boundaryScaleCount += 1;
            }
        }
    }
    if (denoisedPixels != nullptr) {
        *denoisedPixels = changed;
    }
}

void applyFastBayerDenoise(RawFrame* raw,
                           const ConditionerConfig& config,
                           BayerPattern bayerPattern,
                           float metadataBlack,
                           float isoValue,
                           float expMs,
                           float temporalStrengthScale,
                           int* rewriteCount,
                           int* strongRewriteCount,
                           int* denoisedPixels,
                           int* aborted,
                           float* boundaryScaleSum,
                           int* boundaryScaleCount) {
    if (raw == nullptr || !config.enableFastBayerDenoise ||
        raw->width < 5 || raw->height < 5) {
        return;
    }
    if (aborted != nullptr) {
        *aborted = 0;
    }
    const float strength = clampFloat(
        config.fastBayerDenoiseStrength * temporalStrengthScale, 0.0f, 1.0f);
    if (strength <= 0.001f) {
        return;
    }

    const auto passStart = std::chrono::steady_clock::now();
    RawFrame src = *raw;
    const int width = raw->width;
    const int height = raw->height;
    const int srcStride = src.stride;
    const int dstStride = raw->stride;
    const uint16_t* srcPixels = src.pixels.data();
    uint16_t* dstPixels = raw->pixels.data();
    if (srcPixels == nullptr || dstPixels == nullptr) {
        return;
    }
    const float darkRel =
        std::max(16.0f, config.fastBayerDenoiseDarkLumaThreshold);
    const float midRel =
        std::max(darkRel + 1.0f, config.fastBayerDenoiseLumaThreshold);
    const float brightRel =
        std::max(midRel + 1.0f, config.fastBayerDenoiseBrightLumaThreshold);
    const float brightLimit = metadataBlack + brightRel;
    const float edgeThreshold =
        std::max(8.0f, config.fastBayerDenoiseGradientThreshold);
    const float hardEdgeThreshold =
        std::max(edgeThreshold + 1.0f, config.fastBayerDenoiseHardEdgeThreshold);
    const float maxAdjustment =
        std::max(1.0f, config.fastBayerDenoiseMaxAdjustment);
    const float minDelta = std::max(0.0f, config.fastBayerDenoiseMinDelta);
    const float rbScale = clampFloat(config.fastBayerDenoiseRedBlueScale, 0.0f, 1.2f);
    const float isoRamp = clampFloat(
        (isoValue - config.fastBayerDenoiseIsoStart) /
            std::max(1.0f, config.fastBayerDenoiseIsoFull -
                               config.fastBayerDenoiseIsoStart),
        0.0f,
        1.0f);
    const float expRamp = clampFloat(
        (expMs - config.fastBayerDenoiseExposureStartMs) /
            std::max(1.0f, config.fastBayerDenoiseExposureFullMs -
                               config.fastBayerDenoiseExposureStartMs),
        0.0f,
        1.0f);
    const float lowLight = std::max(isoRamp, expRamp);
    const float lowLightScale =
        clampFloat(config.fastBayerDenoiseLowLightMinScale +
                       (config.fastBayerDenoiseLowLightMaxScale -
                        config.fastBayerDenoiseLowLightMinScale) *
                           lowLight,
                   0.0f,
                   2.0f);
    const int maxFrameMs = std::max(0, config.fastBayerDenoiseMaxFrameMs);

    struct FastBayerWorkerStats {
        int changed = 0;
        int rewrite = 0;
        int strongRewrite = 0;
        float boundarySum = 0.0f;
        int boundaryCount = 0;
    };

    const auto processRows = [&](int yBegin, int yEnd, FastBayerWorkerStats* outStats) {
        if (outStats == nullptr) {
            return;
        }
        for (int y = yBegin; y < yEnd; ++y) {
            const int srcRow = y * srcStride;
            const int dstRow = y * dstStride;
            const int rowUp = srcRow - 2 * srcStride;
            const int rowDown = srcRow + 2 * srcStride;
            for (int x = 2; x < width - 2; ++x) {
                const float center = static_cast<float>(srcPixels[srcRow + x]);
                if (center > brightLimit) {
                    continue;
                }

                const float left = static_cast<float>(srcPixels[srcRow + x - 2]);
                const float right = static_cast<float>(srcPixels[srcRow + x + 2]);
                const float up = static_cast<float>(srcPixels[rowUp + x]);
                const float down = static_cast<float>(srcPixels[rowDown + x]);
                const float diag1 = static_cast<float>(srcPixels[rowUp + x - 2]);
                const float diag2 = static_cast<float>(srcPixels[rowUp + x + 2]);
                const float diag3 = static_cast<float>(srcPixels[rowDown + x - 2]);
                const float diag4 = static_cast<float>(srcPixels[rowDown + x + 2]);

                const float crossMean = (left + right + up + down) * 0.25f;
                const float diagMean = (diag1 + diag2 + diag3 + diag4) * 0.25f;
                const float target = crossMean * 0.68f + diagMean * 0.32f;

                const float edge = std::max(
                    std::max(std::fabs(left - right), std::fabs(up - down)),
                    std::max(std::fabs(diag1 - diag4), std::fabs(diag2 - diag3)));
                if (edge >= hardEdgeThreshold) {
                    continue;
                }
                const float edgeGate =
                    (edge <= edgeThreshold)
                        ? 1.0f
                        : clampFloat((hardEdgeThreshold - edge) /
                                         std::max(1.0f, hardEdgeThreshold - edgeThreshold),
                                     0.0f,
                                     1.0f);
                if (edgeGate <= 0.08f) {
                    continue;
                }

                const float residual = center - target;
                const float absResidual = std::fabs(residual);
                const float adaptiveMinDelta = minDelta + edge * 0.040f;
                if (absResidual <= adaptiveMinDelta) {
                    continue;
                }

                const float relativeLuma = std::max(0.0f, center - metadataBlack);
                float lumaZoneScale = config.fastBayerDenoiseBrightStrengthScale;
                if (relativeLuma <= darkRel) {
                    lumaZoneScale = config.fastBayerDenoiseDarkStrengthScale;
                } else if (relativeLuma <= midRel) {
                    const float t = clampFloat((relativeLuma - darkRel) /
                                                   std::max(1.0f, midRel - darkRel),
                                               0.0f,
                                               1.0f);
                    lumaZoneScale = config.fastBayerDenoiseDarkStrengthScale * (1.0f - t) +
                                    config.fastBayerDenoiseMidStrengthScale * t;
                } else {
                    const float t = clampFloat((relativeLuma - midRel) /
                                                   std::max(1.0f, brightRel - midRel),
                                               0.0f,
                                               1.0f);
                    lumaZoneScale = config.fastBayerDenoiseMidStrengthScale * (1.0f - t) +
                                    config.fastBayerDenoiseBrightStrengthScale * t;
                }
                lumaZoneScale = clampFloat(lumaZoneScale, 0.0f, 2.0f);
                float localStrength =
                    strength * lowLightScale * lumaZoneScale *
                    (0.25f + 0.75f * edgeGate);
                const int channel = cfaChannelIndex(x, y, bayerPattern);
                localStrength *= clampFloat(cfaStrengthScale(config, channel), 0.5f, 1.5f);
                if (channel == 0 || channel == 3) {
                    localStrength *= rbScale;
                }
                localStrength = clampFloat(localStrength, 0.0f, 0.78f);
                if (localStrength <= 0.001f) {
                    continue;
                }

                const float boundaryScale = boundaryGuardScale(src, x, y, config);
                float corrected = center - residual * localStrength * boundaryScale;
                corrected = center + clampFloat(corrected - center, -maxAdjustment, maxAdjustment);
                if (std::fabs(corrected - center) < minDelta) {
                    continue;
                }

                const int oldValue = static_cast<int>(std::lround(center));
                const int newValue = clampInt(
                    static_cast<int>(std::lround(corrected)), 0, 65535);
                dstPixels[static_cast<size_t>(dstRow + x)] = static_cast<uint16_t>(newValue);
                const int absChange = std::abs(newValue - oldValue);
                if (absChange > 0) {
                    outStats->changed += 1;
                    outStats->rewrite += 1;
                }
                if (absChange > static_cast<int>(maxAdjustment * 0.5f)) {
                    outStats->strongRewrite += 1;
                }
                outStats->boundarySum += boundaryScale;
                outStats->boundaryCount += 1;
            }
        }
    };

    const int yBegin = 2;
    const int yEnd = height - 2;
    const int rowCount = std::max(0, yEnd - yBegin);
    const int rowBlock = 96;
    const int blockCount = (rowCount + rowBlock - 1) / rowBlock;
    const unsigned hw = std::max(1u, std::thread::hardware_concurrency());
    const unsigned threadCap =
        static_cast<unsigned>(config.hotPixelRepairMaxThreads > 0
                                  ? std::max(1, config.hotPixelRepairMaxThreads)
                                  : 4);
    const int threadCount =
        std::max(1, std::min(blockCount, static_cast<int>(std::min(hw, threadCap))));

    int changed = 0;
    int localRewriteCount = 0;
    int localStrongRewriteCount = 0;
    float localBoundaryScaleSum = 0.0f;
    int localBoundaryScaleCount = 0;
    if (threadCount <= 1 || blockCount <= 1) {
        FastBayerWorkerStats one;
        processRows(yBegin, yEnd, &one);
        changed = one.changed;
        localRewriteCount = one.rewrite;
        localStrongRewriteCount = one.strongRewrite;
        localBoundaryScaleSum = one.boundarySum;
        localBoundaryScaleCount = one.boundaryCount;
    } else {
        std::atomic<int> nextBlock(0);
        std::vector<FastBayerWorkerStats> workerStats(
            static_cast<size_t>(threadCount));
        std::vector<std::thread> workers;
        workers.reserve(static_cast<size_t>(threadCount));
        for (int t = 0; t < threadCount; ++t) {
            workers.emplace_back([&, t]() {
                while (true) {
                    const int block = nextBlock.fetch_add(1, std::memory_order_relaxed);
                    if (block >= blockCount) {
                        break;
                    }
                    const int by = yBegin + block * rowBlock;
                    const int ey = std::min(yEnd, by + rowBlock);
                    processRows(by, ey, &workerStats[static_cast<size_t>(t)]);
                }
            });
        }
        for (std::thread& worker : workers) {
            worker.join();
        }
        for (const FastBayerWorkerStats& ws : workerStats) {
            changed += ws.changed;
            localRewriteCount += ws.rewrite;
            localStrongRewriteCount += ws.strongRewrite;
            localBoundaryScaleSum += ws.boundarySum;
            localBoundaryScaleCount += ws.boundaryCount;
        }
    }

    const long long elapsedMs =
        static_cast<long long>(std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::steady_clock::now() - passStart)
                                   .count());
    if (maxFrameMs > 0 && elapsedMs > maxFrameMs) {
        *raw = std::move(src);
        if (denoisedPixels != nullptr) {
            *denoisedPixels = 0;
        }
        if (aborted != nullptr) {
            *aborted = 1;
        }
        return;
    }

    if (rewriteCount != nullptr) {
        *rewriteCount += localRewriteCount;
    }
    if (strongRewriteCount != nullptr) {
        *strongRewriteCount += localStrongRewriteCount;
    }
    if (boundaryScaleSum != nullptr && boundaryScaleCount != nullptr) {
        *boundaryScaleSum += localBoundaryScaleSum;
        *boundaryScaleCount += localBoundaryScaleCount;
    }
    if (denoisedPixels != nullptr) {
        *denoisedPixels = changed;
    }
}

float applyRewriteCapBlendBack(RawFrame* conditioned,
                               const RawFrame& original,
                               const ConditionerConfig& config,
                               float rewriteRatio,
                               float strongRewriteRatio) {
    if (conditioned == nullptr ||
        (rewriteRatio <= config.maxRewriteRatio &&
         strongRewriteRatio <= config.maxStrongRewriteRatio)) {
        return 0.0f;
    }
    const float rewriteSeverity =
        rewriteRatio / std::max(1e-6f, config.maxRewriteRatio);
    const float strongSeverity =
        strongRewriteRatio / std::max(1e-6f, config.maxStrongRewriteRatio);
    const float severity = std::max(rewriteSeverity, strongSeverity);
    const float keepOriginal =
        clampFloat(0.45f + 0.08f * std::max(0.0f, severity - 1.0f),
                   0.45f,
                   0.72f);
    const float useConditioned = 1.0f - keepOriginal;
    for (int y = 0; y < conditioned->height; ++y) {
        for (int x = 0; x < conditioned->width; ++x) {
            const size_t idx = static_cast<size_t>(y * conditioned->stride + x);
            const float o = static_cast<float>(original.pixels[idx]);
            const float c = static_cast<float>(conditioned->pixels[idx]);
            conditioned->pixels[idx] = static_cast<uint16_t>(clampInt(
                static_cast<int>(std::lround(o * keepOriginal + c * useConditioned)),
                0,
                65535));
        }
    }
    return keepOriginal;
}

void dumpConditionedRawIfNeeded(const ConditionerConfig& config,
                                const FrameInput& frame,
                                const RawFrame& conditioned,
                                size_t index,
                                const std::string& dumpSessionTag,
                                const DebugStats* stats,
                                int* dumpedCount) {
    const std::string dumpDir = resolveDumpSubDir(config.debugDumpDir, "rawconditioner");
    if (!config.enableDebugDump || !ensureDirectoryExists(dumpDir)) {
        return;
    }
    const size_t dumpStride = static_cast<size_t>(std::max(1, config.debugDumpFrameStride));
    if ((index % dumpStride) != 0U) {
        return;
    }
    if (dumpedCount != nullptr && config.debugDumpMaxFrames > 0 &&
        *dumpedCount >= config.debugDumpMaxFrames) {
        return;
    }
    const bool dumpPgm = config.debugDumpPgm;
    const bool dumpRaw = config.debugDumpRaw || !dumpPgm;
    const std::string prefix =
        dumpDir + "/rawcond_" + dumpSessionTag + "_frame" +
        std::to_string(static_cast<unsigned long long>(index));
    if (stats != nullptr) {
        FILE* fp = std::fopen((prefix + "_stats.txt").c_str(), "wb");
        if (fp != nullptr) {
            std::fprintf(fp, "frame=%zu\n", index);
            std::fprintf(fp, "hasAppMetadataHandle=%d\n",
                         frame.meta.hasAppMetadataHandle ? 1 : 0);
            std::fprintf(fp, "hasHalMetadataHandle=%d\n",
                         frame.meta.hasHalMetadataHandle ? 1 : 0);
            std::fprintf(fp, "hasDynamicMetadataHandle=%d\n",
                         frame.meta.hasDynamicMetadataHandle ? 1 : 0);
            std::fprintf(fp, "hasAppMetadata=%d\n", frame.meta.hasAppMetadata ? 1 : 0);
            std::fprintf(fp, "hasHalMetadata=%d\n", frame.meta.hasHalMetadata ? 1 : 0);
            std::fprintf(fp, "hasDynamicMetadata=%d\n", frame.meta.hasDynamicMetadata ? 1 : 0);
            std::fprintf(fp, "hasAePerframeResult=%d\n",
                         frame.meta.hasAePerframeResult ? 1 : 0);
            std::fprintf(fp, "aePerframeParsed=%d\n",
                         frame.meta.aePerframeParsed ? 1 : 0);
            std::fprintf(fp, "aePerframeResultSize=%d\n",
                         frame.meta.aePerframeResultSize);
            std::fprintf(fp, "aePerframeIso=%d\n", frame.meta.aePerframeIso);
            std::fprintf(fp, "aePerframeExposureUs=%lld\n",
                         static_cast<long long>(frame.meta.aePerframeExposureUs));
            std::fprintf(fp, "timestampNs=%lld\n",
                         static_cast<long long>(frame.meta.timestampNs));
            std::fprintf(fp, "timestampSource=%s\n",
                         metadataSourceToString(frame.meta.timestampSource));
            std::fprintf(fp, "sensorMode=%d\n", frame.meta.sensorMode);
            std::fprintf(fp, "sensorModeSource=%s\n",
                         metadataSourceToString(frame.meta.sensorModeSource));
            std::fprintf(fp, "iso=%.2f\n", stats->frameIso);
            std::fprintf(fp, "isoSource=%s\n",
                         metadataSourceToString(frame.meta.isoSource));
            std::fprintf(fp, "exposureMs=%.4f\n", stats->frameExposureMs);
            std::fprintf(fp, "exposureNs=%d\n", frame.meta.exposureNs);
            std::fprintf(fp, "exposureSource=%s\n",
                         metadataSourceToString(frame.meta.exposureSource));
            std::fprintf(fp, "bayerPattern=%d\n", frame.meta.bayerPattern);
            std::fprintf(fp, "bayerPatternSource=%s\n",
                         metadataSourceToString(frame.meta.bayerPatternSource));
            std::fprintf(fp, "whiteBalanceGainSource=%s\n",
                         metadataSourceToString(frame.meta.whiteBalanceGainSource));
            std::fprintf(fp, "whiteBalanceGain=%.6f,%.6f,%.6f,%.6f\n",
                         frame.meta.whiteBalanceGain[0],
                         frame.meta.whiteBalanceGain[1],
                         frame.meta.whiteBalanceGain[2],
                         frame.meta.whiteBalanceGain[3]);
            std::fprintf(fp, "blackLevelSource=%s\n",
                         metadataSourceToString(frame.meta.blackLevelSource));
            std::fprintf(fp, "blackLevel=%.6f,%.6f,%.6f,%.6f\n",
                         frame.meta.blackLevel[0],
                         frame.meta.blackLevel[1],
                         frame.meta.blackLevel[2],
                         frame.meta.blackLevel[3]);
            std::fprintf(fp, "rawCondGatePassed=%d\n", stats->rawCondGatePassed);
            std::fprintf(fp, "hotPixelGatePassed=%d\n", stats->hotPixelGatePassed);
            std::fprintf(fp, "rawColorMetadataReady=%d\n", stats->rawColorMetadataReady);
            std::fprintf(fp, "metadataSafeBypass=%d\n", stats->metadataSafeBypass);
            std::fprintf(fp, "signalNormalizeApplied=%d\n", stats->signalNormalizeApplied);
            std::fprintf(fp, "signalAnchorDark=%.6f\n", stats->signalAnchorDark);
            std::fprintf(fp, "signalAnchorMid=%.6f\n", stats->signalAnchorMid);
            std::fprintf(fp, "signalCurrentDark=%.6f\n", stats->signalCurrentDark);
            std::fprintf(fp, "signalCurrentMid=%.6f\n", stats->signalCurrentMid);
            std::fprintf(fp, "signalNormalizeScale=%.6f\n", stats->signalNormalizeScale);
            std::fprintf(fp, "signalNormalizeOffset=%.6f\n", stats->signalNormalizeOffset);
            std::fprintf(fp, "estimatedBlackResidual=%.6f\n", stats->estimatedBlackResidual);
            std::fprintf(fp, "meanAppliedRowOffset=%.6f\n", stats->meanAppliedRowOffset);
            std::fprintf(fp, "meanAppliedColumnOffset=%.6f\n", stats->meanAppliedColumnOffset);
            std::fprintf(fp, "maxAppliedRowOffset=%.6f\n", stats->maxAppliedRowOffset);
            std::fprintf(fp, "maxAppliedColumnOffset=%.6f\n", stats->maxAppliedColumnOffset);
            std::fprintf(fp, "rewriteRatio=%.6f\n", stats->rewriteRatio);
            std::fprintf(fp, "strongRewriteRatio=%.6f\n", stats->strongRewriteRatio);
            std::fprintf(fp, "repairedHotPixels=%d\n", stats->repairedHotPixels);
            std::fprintf(fp, "analysisSampleStep=%d\n", stats->analysisSampleStep);
            std::fprintf(fp, "hotPixelRepairCostMs=%lld\n", stats->hotPixelRepairCostMs);
            std::fprintf(fp, "suppressedHighFrequencyPixels=%d\n", stats->suppressedHighFrequencyPixels);
            std::fprintf(fp, "fastBayerDenoisedPixels=%d\n", stats->fastBayerDenoisedPixels);
            std::fprintf(fp, "fastBayerDenoiseAborted=%d\n", stats->fastBayerDenoiseAborted);
            std::fprintf(fp, "darkFlatDenoisedPixels=%d\n", stats->darkFlatDenoisedPixels);
            std::fprintf(fp, "darkChromaStabilizedPixels=%d\n", stats->darkChromaStabilizedPixels);
            std::fprintf(fp, "residualShrinkPixels=%d\n", stats->residualShrinkPixels);
            std::fprintf(fp, "postPassFallbackCount=%d\n", stats->postPassFallbackCount);
            std::fprintf(fp, "postPassRewriteRatio=%.6f\n", stats->postPassRewriteRatio);
            std::fprintf(fp, "postPassDarkChromaFallback=%d\n", stats->postPassDarkChromaFallback);
            std::fprintf(fp, "postPassResidualFallback=%d\n", stats->postPassResidualFallback);
            std::fprintf(fp, "postPassDarkChromaRewriteRatio=%.6f\n",
                         stats->postPassDarkChromaRewriteRatio);
            std::fprintf(fp, "postPassDarkChromaEdgeLoss=%.6f\n",
                         stats->postPassDarkChromaEdgeLoss);
            std::fprintf(fp, "postPassResidualRewriteRatio=%.6f\n",
                         stats->postPassResidualRewriteRatio);
            std::fprintf(fp, "postPassResidualEdgeLoss=%.6f\n",
                         stats->postPassResidualEdgeLoss);
            std::fprintf(fp, "qualityGuardBlendBack=%.6f\n", stats->qualityGuardBlendBack);
            std::fprintf(fp, "rewriteCapBlendBack=%.6f\n", stats->rewriteCapBlendBack);
            std::fprintf(fp, "edgeLossRatio=%.6f\n", stats->edgeLossRatio);
            std::fprintf(fp, "boundaryGuardAvgScale=%.6f\n", stats->boundaryGuardAvgScale);
            std::fclose(fp);
        }
    }
    if (dumpPgm || dumpRaw) {
        PendingImageDump task;
        task.prefix = prefix;
        task.before = frame.raw;
        task.after = conditioned;
        task.dumpPgm = dumpPgm;
        task.dumpRaw = dumpRaw;
        RawDumpWorker::instance().enqueue(std::move(task));
    }
    if (dumpedCount != nullptr) {
        *dumpedCount += 1;
    }
}

bool validateInput(const RunInput& input) {
    if (input.frames.empty()) {
        return false;
    }
    for (const FrameInput& frame : input.frames) {
        if (!frame.raw.isValid()) {
            return false;
        }
    }
    return true;
}

}  // namespace

/**
 * @brief RawConditioner 默认构造函数
 *
 * 使用默认的 ConditionerConfig 配置初始化 RawConditioner 对象。
 * 该构造函数通过委托构造函数的方式，调用带参数的构造函数来完成初始化。
 *
 * @see RawConditioner::RawConditioner(ConditionerConfig)
 */
RawConditioner::RawConditioner() : RawConditioner(ConditionerConfig{}) {}

RawConditioner::RawConditioner(ConditionerConfig config) : mConfig(std::move(config)) {}

/**
 * @brief 执行原始图像帧的条件化处理流程
 *
 * 该函数对输入的原始图像帧序列进行多级条件化处理，包括黑电平校正、行列偏移校正、
 * 坏点修复、增益归一化和高频抑制等处理步骤。每个输入帧都会经过配置中启用的所有
 * 处理模块，最终输出处理后的帧序列和调试统计信息。
 *
 * @param input 输入参数，包含待处理的原始图像帧序列及其元数据
 *              - frames: 输入帧数组，每个帧包含原始像素数据和元数据
 *              - 其他可能的输入参数由 RunInput 结构体定义
 *
 * @return RunOutput 处理结果，包含：
 *         - conditionedFrames: 处理后的原始图像帧序列
 *         - debugStats: 每帧的调试统计信息
 *         - 如果输入验证失败，返回空的 output 对象
 */
RunOutput RawConditioner::run(const RunInput& input) const {
    RunOutput output;
    if (!validateInput(input)) {
        return output;
    }

    const bool traceSummary =
        getPropertyInt("vendor.debug.rawcond.trace_summary", 1) > 0;
    const auto runStart = std::chrono::steady_clock::now();
    if (traceSummary) {
        rawCondLogI("[RawCond] run start: frames=%zu\n", input.frames.size());
    }

    output.conditionedFrames.resize(input.frames.size());
    output.debugStats.resize(input.frames.size());
    TileNoiseMap prevTileNoiseMap;
    bool hasPrevTileNoise = false;
    bool hasDarkChromaTemporal = false;
    bool hasResidualTemporal = false;
    bool hasSignalAnchor = false;
    float darkChromaTemporalEma = 1.0f;
    float residualTemporalEma = 1.0f;
    float signalAnchorDark = 0.0f;
    float signalAnchorMid = 0.0f;
    int dumpedFrames = 0;
    int fullFramesProcessed = 0;
    int lightRefFramesProcessed = 0;
    const std::string dumpSessionTag = resolveDumpSessionTag(input.frames);

    for (size_t i = 0; i < input.frames.size(); ++i) {
        const auto frameStart = std::chrono::steady_clock::now();
        const FrameInput& frame = input.frames[i];
        RawFrame conditioned = frame.raw;
        DebugStats stats;
        const bool isBaseFrame = (i == 0);
        const bool rawColorMetadataReady = hasReliableRawColorMetadata(frame);
        const BayerPattern bayerPattern = toBayerPattern(frame.meta.bayerPattern);

        const float metadataBlack = averageBlackLevel(frame.meta);
        const float gain = averageGain(frame.meta);
        const float isoValue = static_cast<float>(std::max(0, frame.meta.iso));
        const float expMs =
            static_cast<float>(std::max<int64_t>(0, frame.meta.exposureNs)) / 1.0e6f;
        ConditionerConfig cfg = mConfig;
        if (cfg.captureSafeMode) {
            cfg.captureMaxFullFrames = std::max(1, cfg.captureMaxFullFrames);
            cfg.darkFlatApplyToRefFrames =
                cfg.darkFlatApplyToRefFrames && cfg.captureMaxLightRefFrames > 0;
            cfg.enableFastDarkFlatDenoise = true;
            cfg.enableGainAwareNormalization = false;
            cfg.enableHighFrequencySuppression = false;
            cfg.enableDarkChromaStabilization = false;
            cfg.enableResidualShrink = false;
            cfg.enableQualityGuard = false;
            cfg.enableCrossFrameSignalNormalize = false;
        }
        stats.frameIso = isoValue;
        stats.frameExposureMs = expMs;
        stats.rawColorMetadataReady = rawColorMetadataReady ? 1 : 0;
        if (cfg.enableInputShaperMode) {
            const float s = clampFloat(cfg.inputShaperStrengthScale, 0.3f, 1.0f);
            cfg.gainNormalizationStrength *= s;
            cfg.highFrequencyStrength *= s;
            cfg.darkChromaStabilizationStrength *= s;
            cfg.residualShrinkStrength *= s;
            cfg.persistentDefectPullBoost *= s;
            if (cfg.enableFastBayerDenoise) {
                const float baseRewriteCap = clampFloat(
                    cfg.fastBayerDenoiseMaxRewriteRatio, 0.020f, 0.300f);
                const float baseStrongCap = clampFloat(
                    cfg.fastBayerDenoiseMaxStrongRewriteRatio, 0.005f, 0.080f);
                const float minRewriteCap = isBaseFrame ? 0.085f : 0.035f;
                const float minStrongCap = isBaseFrame ? 0.022f : 0.012f;
                cfg.maxRewriteRatio = std::min(
                    std::max(cfg.maxRewriteRatio, minRewriteCap),
                    isBaseFrame ? baseRewriteCap : std::min(baseRewriteCap, 0.100f));
                cfg.maxStrongRewriteRatio = std::min(
                    std::max(cfg.maxStrongRewriteRatio, minStrongCap),
                    isBaseFrame ? baseStrongCap : std::min(baseStrongCap, 0.030f));
            } else {
                cfg.maxRewriteRatio =
                    std::min(cfg.maxRewriteRatio, isBaseFrame ? 0.085f : 0.035f);
                cfg.maxStrongRewriteRatio =
                    std::min(cfg.maxStrongRewriteRatio, isBaseFrame ? 0.022f : 0.012f);
            }
            if (cfg.inputShaperDisablePersistentDefectMap) {
                cfg.enablePersistentDefectMap = false;
            }
            if (cfg.inputShaperLightRefFrames && !isBaseFrame) {
                cfg.enableBlackLevelResidualCorrection = false;
                cfg.enableRowColumnCorrection = false;
                cfg.enableHotPixelRepair = false;
                cfg.enableGainAwareNormalization = false;
                cfg.enableHighFrequencySuppression = false;
                cfg.enableDarkChromaStabilization = false;
                cfg.enableResidualShrink = false;
                cfg.enableQualityGuard = false;
                cfg.enablePersistentDefectMap = false;
            }
            if (isBaseFrame && cfg.inputShaperBaseFastPath) {
                // Base fast path keeps only the lightweight passes enabled by
                // the active tuning source.
                cfg.enableBlackLevelResidualCorrection =
                    cfg.enableBlackLevelResidualCorrection &&
                    cfg.inputShaperBaseEnableBlackLevelResidual;
                cfg.enableRowColumnCorrection =
                    cfg.enableRowColumnCorrection &&
                    cfg.inputShaperBaseEnableRowColumn;
                cfg.enableHotPixelRepair =
                    cfg.enableHotPixelRepair &&
                    cfg.inputShaperBaseEnableHotPixel;
                // Keep the lightweight signal-shaping passes alive for the base
                // frame so RAW improvement is still meaningful before YUV.
                // The quality guard remains enabled to cap over-processing risk.
                cfg.gainNormalizationStrength *= cfg.inputShaperBaseGainNormalizationScale;
                cfg.maxGainAdjustment *= cfg.inputShaperBaseMaxGainAdjustmentScale;
                cfg.highFrequencyStrength *= cfg.inputShaperBaseHighFrequencyScale;
                cfg.maxHighFrequencyAdjustment *=
                    cfg.inputShaperBaseMaxHighFrequencyAdjustmentScale;
                cfg.darkFlatDenoiseStrength *= cfg.inputShaperBaseDarkFlatStrengthScale;
                cfg.darkFlatMaxAdjustment =
                    std::min(cfg.darkFlatMaxAdjustment, cfg.inputShaperBaseDarkFlatMaxAdjustment);
                // Shift the base-frame gain away from diffuse +/-1 nudges and
                // toward more selective dark-chroma cleanup that can survive
                // the post-pass guard.
                cfg.enableDarkChromaStabilization =
                    cfg.enableDarkChromaStabilization &&
                    cfg.inputShaperBaseEnableDarkChroma &&
                    rawColorMetadataReady;
                cfg.darkChromaStabilizationStrength *=
                    cfg.inputShaperBaseDarkChromaStrengthScale;
                cfg.enableResidualShrink =
                    cfg.enableResidualShrink &&
                    cfg.inputShaperBaseEnableResidualShrink &&
                    rawColorMetadataReady;
                cfg.residualShrinkStrength *=
                    cfg.inputShaperBaseResidualShrinkStrengthScale;
                cfg.residualShrinkMaxAdjustment =
                    std::min(cfg.residualShrinkMaxAdjustment,
                             cfg.inputShaperBaseResidualShrinkMaxAdjustment);
                cfg.inputShaperMaxPostPassRewriteRatio =
                    std::max(cfg.inputShaperMaxPostPassRewriteRatio,
                             cfg.inputShaperBasePostPassRewriteRatio);
                cfg.inputShaperMaxPostPassEdgeLoss =
                    std::max(cfg.inputShaperMaxPostPassEdgeLoss,
                             cfg.inputShaperBasePostPassEdgeLoss);
                cfg.enablePersistentDefectMap = false;
            }
        }
        const bool isoGatePass = (isoValue >= cfg.isoExposureGateMinIso);
        const bool expGatePass = (expMs >= cfg.isoExposureGateMinExposureMs);
        const bool rawCondGatePass =
            !cfg.enableIsoExposureGate ||
            (cfg.isoExposureGateUseAnd ? (isoGatePass && expGatePass)
                                       : (isoGatePass || expGatePass));
        stats.rawCondGatePassed = rawCondGatePass ? 1 : 0;
        const bool lightRefBypass = cfg.enableInputShaperMode &&
                                    cfg.inputShaperLightRefFrames &&
                                    !isBaseFrame;
        const bool traceDetail = isRawCondTraceEnabled();
        const long long runElapsedBeforeFrameMs =
            static_cast<long long>(std::chrono::duration_cast<std::chrono::milliseconds>(
                std::chrono::steady_clock::now() - runStart)
                                       .count());
        const bool runBudgetExhausted =
            cfg.captureSafeMode && cfg.captureMaxRunMs > 0 &&
            runElapsedBeforeFrameMs >= cfg.captureMaxRunMs;
        if (cfg.captureSafeMode && !isBaseFrame &&
            ((!lightRefBypass &&
              fullFramesProcessed >= std::max(1, cfg.captureMaxFullFrames)) ||
             runBudgetExhausted)) {
            output.conditionedFrames[i] = conditioned;
            output.debugStats[i] = stats;
            dumpConditionedRawIfNeeded(
                cfg, frame, conditioned, i, dumpSessionTag, &stats, &dumpedFrames);
            if (traceSummary) {
                const auto costMs =
                    std::chrono::duration_cast<std::chrono::milliseconds>(
                        std::chrono::steady_clock::now() - frameStart)
                        .count();
                rawCondLogI(
                    "[RawCond] frame=%zu done mode=captureSafeSkip costMs=%lld runCostMs=%lld budget=%d fullDone=%d maxFull=%d gate=%d rawMeta=%d\n",
                    i, static_cast<long long>(costMs), runElapsedBeforeFrameMs,
                    cfg.captureMaxRunMs, fullFramesProcessed, cfg.captureMaxFullFrames,
                    rawCondGatePass ? 1 : 0, rawColorMetadataReady ? 1 : 0);
            }
            continue;
        }
        if (lightRefBypass) {
            if (traceDetail) {
                rawCondLogI(
                    "[RawCond] frame=%zu base=%d lightRefBypass=1 gate=%d rawMeta=%d "
                    "iso=%.1f expMs=%.3f bayer=%d(%s) wb=%s black=%s\n",
                    i, isBaseFrame ? 1 : 0, rawCondGatePass ? 1 : 0,
                    rawColorMetadataReady ? 1 : 0, isoValue, expMs,
                    frame.meta.bayerPattern,
                    metadataSourceToString(frame.meta.bayerPatternSource),
                    metadataSourceToString(frame.meta.whiteBalanceGainSource),
                    metadataSourceToString(frame.meta.blackLevelSource));
            }
            int rewriteCount = 0;
            int strongRewriteCount = 0;
            float boundaryScaleSum = 0.0f;
            int boundaryScaleCount = 0;
            int fastBayerDenoisedPixels = 0;
            int fastBayerDenoiseAborted = 0;
            int darkFlatDenoisedPixels = 0;
            if (hasSignalAnchor) {
                stats.signalAnchorDark = signalAnchorDark;
                stats.signalAnchorMid = signalAnchorMid;
            }
            const int refBudgetReserveMs =
                (cfg.enableFastBayerDenoise && cfg.fastBayerDenoiseMaxFrameMs > 0)
                    ? std::min(450, cfg.fastBayerDenoiseMaxFrameMs)
                    : 0;
            const bool hasLightRefBudget =
                (!cfg.captureSafeMode) || cfg.captureMaxRunMs <= 0 ||
                refBudgetReserveMs <= 0 ||
                (runElapsedBeforeFrameMs + refBudgetReserveMs <= cfg.captureMaxRunMs);
            const bool allowLightRefWork =
                (!cfg.captureSafeMode) ||
                (lightRefFramesProcessed < std::max(0, cfg.captureMaxLightRefFrames) &&
                 !runBudgetExhausted && hasLightRefBudget);
            const int refFrameStride = std::max(1, cfg.fastBayerDenoiseFrameStride);
            const bool fastBayerFrameAllowed =
                ((static_cast<int>(i) - 1) % refFrameStride) == 0;
            bool attemptedLightRefWork = false;
            if (rawCondGatePass && cfg.enableCrossFrameSignalNormalize && hasSignalAnchor) {
                const SignalNormalizeResult sn = applyCrossFrameSignalNormalize(
                    &conditioned,
                    metadataBlack,
                    signalAnchorDark,
                    signalAnchorMid,
                    cfg);
                stats.signalCurrentDark = sn.currentDark;
                stats.signalCurrentMid = sn.currentMid;
                stats.signalNormalizeScale = sn.appliedScale;
                stats.signalNormalizeOffset = sn.appliedOffset;
                if (sn.applied) {
                    stats.signalNormalizeApplied = 1;
                }
            }
            if (rawCondGatePass && cfg.enableFastBayerDenoise &&
                allowLightRefWork && fastBayerFrameAllowed) {
                attemptedLightRefWork = true;
                applyFastBayerDenoise(&conditioned,
                                      cfg,
                                      bayerPattern,
                                      metadataBlack,
                                      isoValue,
                                      expMs,
                                      cfg.fastBayerDenoiseRefStrengthScale,
                                      &rewriteCount,
                                      &strongRewriteCount,
                                      &fastBayerDenoisedPixels,
                                      &fastBayerDenoiseAborted,
                                      &boundaryScaleSum,
                                      &boundaryScaleCount);
            }
            if (rawCondGatePass && cfg.enableDarkFlatDenoise &&
                cfg.darkFlatApplyToRefFrames && allowLightRefWork) {
                attemptedLightRefWork = true;
                if (cfg.enableFastDarkFlatDenoise) {
                    applyFastDarkFlatDenoise(&conditioned,
                                             cfg,
                                             bayerPattern,
                                             metadataBlack,
                                             1.0f,
                                             &rewriteCount,
                                             &strongRewriteCount,
                                             &darkFlatDenoisedPixels,
                                             &boundaryScaleSum,
                                             &boundaryScaleCount);
                } else {
                    applyDarkFlatDenoise(&conditioned,
                                         cfg,
                                         bayerPattern,
                                         metadataBlack,
                                         1.0f,
                                         &rewriteCount,
                                         &strongRewriteCount,
                                         &darkFlatDenoisedPixels,
                                         &boundaryScaleSum,
                                         &boundaryScaleCount);
                }
            }
            if (attemptedLightRefWork) {
                ++lightRefFramesProcessed;
            }
            const int pixelCount = std::max(1, conditioned.width * conditioned.height);
            stats.rewriteRatio = static_cast<float>(rewriteCount) /
                                 static_cast<float>(pixelCount);
            stats.strongRewriteRatio = static_cast<float>(strongRewriteCount) /
                                       static_cast<float>(pixelCount);
            stats.fastBayerDenoisedPixels = fastBayerDenoisedPixels;
            stats.fastBayerDenoiseAborted = fastBayerDenoiseAborted;
            stats.darkFlatDenoisedPixels = darkFlatDenoisedPixels;
            stats.boundaryGuardAvgScale = (boundaryScaleCount > 0)
                                              ? (boundaryScaleSum / boundaryScaleCount)
                                              : 1.0f;
            stats.rewriteCapBlendBack =
                applyRewriteCapBlendBack(&conditioned,
                                         frame.raw,
                                         cfg,
                                         stats.rewriteRatio,
                                         stats.strongRewriteRatio);
            output.conditionedFrames[i] = conditioned;
            output.debugStats[i] = stats;
            dumpConditionedRawIfNeeded(
                cfg, frame, conditioned, i, dumpSessionTag, &stats, &dumpedFrames);
            if (traceSummary) {
                const auto costMs =
                    std::chrono::duration_cast<std::chrono::milliseconds>(
                        std::chrono::steady_clock::now() - frameStart)
                        .count();
                rawCondLogI(
                    "[RawCond] frame=%zu done mode=lightRef costMs=%lld gate=%d rawMeta=%d refWork=%d rewrite=%.6f strong=%.6f rawDn=%d rawAbort=%d darkFlat=%d capBlend=%.4f\n",
                    i, static_cast<long long>(costMs), rawCondGatePass ? 1 : 0,
                    rawColorMetadataReady ? 1 : 0,
                    (attemptedLightRefWork || stats.signalNormalizeApplied) ? 1 : 0,
                    stats.rewriteRatio, stats.strongRewriteRatio,
                    stats.fastBayerDenoisedPixels, stats.fastBayerDenoiseAborted,
                    stats.darkFlatDenoisedPixels, stats.rewriteCapBlendBack);
            }
            continue;
        }

        if (!rawCondGatePass) {
            if (traceDetail) {
                rawCondLogI(
                    "[RawCond] frame=%zu base=%d gatePass=0 iso=%.1f(min=%.1f pass=%d) "
                    "expMs=%.3f(min=%.3f pass=%d) rawMeta=%d\n",
                    i, isBaseFrame ? 1 : 0, isoValue, cfg.isoExposureGateMinIso,
                    isoGatePass ? 1 : 0, expMs, cfg.isoExposureGateMinExposureMs,
                    expGatePass ? 1 : 0, rawColorMetadataReady ? 1 : 0);
            }
            output.conditionedFrames[i] = conditioned;
            output.debugStats[i] = stats;
            dumpConditionedRawIfNeeded(
                cfg, frame, conditioned, i, dumpSessionTag, &stats, &dumpedFrames);
            if (traceSummary) {
                const auto costMs =
                    std::chrono::duration_cast<std::chrono::milliseconds>(
                        std::chrono::steady_clock::now() - frameStart)
                        .count();
                rawCondLogI(
                    "[RawCond] frame=%zu done mode=gateOff costMs=%lld gate=0 rawMeta=%d rewrite=%.6f strong=%.6f\n",
                    i, static_cast<long long>(costMs),
                    rawColorMetadataReady ? 1 : 0, stats.rewriteRatio,
                    stats.strongRewriteRatio);
            }
            continue;
        }

        const bool metadataSafeBypass = cfg.enableInputShaperMode && !rawColorMetadataReady;
        if (metadataSafeBypass) {
            stats.metadataSafeBypass = 1;
            if (traceDetail) {
                rawCondLogI(
                    "[RawCond] frame=%zu base=%d metadataSafeBypass=1 gate=%d rawMeta=%d "
                    "iso=%.1f(%s) expMs=%.3f(%s) bayer=%d(%s) wb=%s black=%s\n",
                    i, isBaseFrame ? 1 : 0, rawCondGatePass ? 1 : 0,
                    rawColorMetadataReady ? 1 : 0, isoValue,
                    metadataSourceToString(frame.meta.isoSource), expMs,
                    metadataSourceToString(frame.meta.exposureSource),
                    frame.meta.bayerPattern,
                    metadataSourceToString(frame.meta.bayerPatternSource),
                    metadataSourceToString(frame.meta.whiteBalanceGainSource),
                    metadataSourceToString(frame.meta.blackLevelSource));
            }
            if (cfg.enableCrossFrameSignalNormalize) {
                if (!hasSignalAnchor) {
                    float anchorDarkCandidate = 0.0f;
                    float anchorMidCandidate = 0.0f;
                    if (estimateSignalPercentiles(conditioned,
                                                  cfg.signalNormalizeDarkPercentile,
                                                  cfg.signalNormalizeMidPercentile,
                                                  &anchorDarkCandidate,
                                                  &anchorMidCandidate)) {
                        signalAnchorDark = anchorDarkCandidate;
                        signalAnchorMid = anchorMidCandidate;
                        hasSignalAnchor = true;
                    }
                }
                if (hasSignalAnchor) {
                    stats.signalAnchorDark = signalAnchorDark;
                    stats.signalAnchorMid = signalAnchorMid;
                    const bool applySignalNormalize =
                        (!isBaseFrame) || cfg.signalNormalizeApplyToBase;
                    if (applySignalNormalize) {
                        const SignalNormalizeResult sn = applyCrossFrameSignalNormalize(
                            &conditioned,
                            metadataBlack,
                            signalAnchorDark,
                            signalAnchorMid,
                            cfg);
                        stats.signalCurrentDark = sn.currentDark;
                        stats.signalCurrentMid = sn.currentMid;
                        stats.signalNormalizeScale = sn.appliedScale;
                        stats.signalNormalizeOffset = sn.appliedOffset;
                        if (sn.applied) {
                            stats.signalNormalizeApplied = 1;
                        }
                    } else {
                        estimateSignalPercentiles(conditioned,
                                                  cfg.signalNormalizeDarkPercentile,
                                                  cfg.signalNormalizeMidPercentile,
                                                  &stats.signalCurrentDark,
                                                  &stats.signalCurrentMid);
                    }
                }
            }
            output.conditionedFrames[i] = conditioned;
            output.debugStats[i] = stats;
            dumpConditionedRawIfNeeded(
                cfg, frame, conditioned, i, dumpSessionTag, &stats, &dumpedFrames);
            if (traceSummary) {
                const auto costMs =
                    std::chrono::duration_cast<std::chrono::milliseconds>(
                        std::chrono::steady_clock::now() - frameStart)
                        .count();
                rawCondLogI(
                    "[RawCond] frame=%zu done mode=metadataSafe costMs=%lld gate=%d rawMeta=0 rewrite=%.6f strong=%.6f signalApplied=%d\n",
                    i, static_cast<long long>(costMs), rawCondGatePass ? 1 : 0,
                    stats.rewriteRatio, stats.strongRewriteRatio,
                    stats.signalNormalizeApplied);
            }
            continue;
        }

        std::array<float, 4> blackLevelByChannel = {
            frame.meta.blackLevel[0],
            frame.meta.blackLevel[1],
            frame.meta.blackLevel[2],
            frame.meta.blackLevel[3]};
        const float gRef = std::max(0.1f, 0.5f * (frame.meta.whiteBalanceGain[1] +
                                                  frame.meta.whiteBalanceGain[2]));
        std::array<float, 4> wbScaleByChannel = {
            clampFloat(frame.meta.whiteBalanceGain[0] / gRef, 0.5f, 2.5f),
            1.0f,
            1.0f,
            clampFloat(frame.meta.whiteBalanceGain[3] / gRef, 0.5f, 2.5f)};

        // 黑电平残差校正：估计并去除传感器黑电平偏差
        if (cfg.enableBlackLevelResidualCorrection) {
            const float residual = estimateBlackResidual(
                conditioned,
                metadataBlack,
                cfg.maxBlackLevelResidual);
            stats.estimatedBlackResidual = residual;
            if (std::fabs(residual) > 0.0f) {
                for (int y = 0; y < conditioned.height; ++y) {
                    for (int x = 0; x < conditioned.width; ++x) {
                        const float corrected =
                            static_cast<float>(conditioned.pixels[y * conditioned.stride + x]) - residual;
                        conditioned.pixels[y * conditioned.stride + x] =
                            static_cast<uint16_t>(clampInt(static_cast<int>(std::lround(corrected)), 0, 65535));
                    }
                }
                for (float& level : blackLevelByChannel) {
                    level = std::max(0.0f, level - residual);
                }
            }
        }

        // 行列偏移校正：计算并应用行和列方向的偏移量，消除条纹噪声
        if (cfg.enableRowColumnCorrection) {
            double sum = 0.0;
            int count = 0;
            for (int y = 0; y < conditioned.height; y += 4) {
                for (int x = 0; x < conditioned.width; x += 4) {
                    sum += conditioned.getClamped(x, y);
                    ++count;
                }
            }
            const float globalMean = (count > 0) ? static_cast<float>(sum / count) : 0.0f;
            std::vector<float> rowOffsets = estimateAxisOffsets(
                conditioned,
                globalMean,
                true,
                cfg.rowCorrectionStrength,
                cfg.maxRowOffset);
            std::vector<float> columnOffsets = estimateAxisOffsets(
                conditioned,
                globalMean,
                false,
                cfg.columnCorrectionStrength,
                cfg.maxColumnOffset);
            if (cfg.enableStripeSuppression) {
                smoothOffsets(&rowOffsets, cfg.stripeSuppressionStrength);
                smoothOffsets(&columnOffsets, cfg.stripeSuppressionStrength);
            }
            applyOffsets(&conditioned, rowOffsets, columnOffsets, &stats);
        }

        if (cfg.enableCrossFrameSignalNormalize) {
            if (!hasSignalAnchor) {
                float anchorDarkCandidate = 0.0f;
                float anchorMidCandidate = 0.0f;
                if (estimateSignalPercentiles(conditioned,
                                              cfg.signalNormalizeDarkPercentile,
                                              cfg.signalNormalizeMidPercentile,
                                              &anchorDarkCandidate,
                                              &anchorMidCandidate)) {
                    signalAnchorDark = anchorDarkCandidate;
                    signalAnchorMid = anchorMidCandidate;
                    hasSignalAnchor = true;
                }
            }
            if (hasSignalAnchor) {
                stats.signalAnchorDark = signalAnchorDark;
                stats.signalAnchorMid = signalAnchorMid;
                const bool applySignalNormalize =
                    (!isBaseFrame) || cfg.signalNormalizeApplyToBase;
                if (applySignalNormalize) {
                    const SignalNormalizeResult sn = applyCrossFrameSignalNormalize(
                        &conditioned,
                        metadataBlack,
                        signalAnchorDark,
                        signalAnchorMid,
                        cfg);
                    stats.signalCurrentDark = sn.currentDark;
                    stats.signalCurrentMid = sn.currentMid;
                    stats.signalNormalizeScale = sn.appliedScale;
                    stats.signalNormalizeOffset = sn.appliedOffset;
                    if (sn.applied) {
                        stats.signalNormalizeApplied = 1;
                        for (float& level : blackLevelByChannel) {
                            level = std::max(0.0f, level + sn.appliedOffset);
                        }
                    }
                } else {
                    estimateSignalPercentiles(conditioned,
                                              cfg.signalNormalizeDarkPercentile,
                                              cfg.signalNormalizeMidPercentile,
                                              &stats.signalCurrentDark,
                                              &stats.signalCurrentMid);
                }
            }
        }

        const int analysisSampleStep = std::max(1, cfg.analysisSampleStep);
        const AdaptiveTuning adaptive = buildAdaptiveTuning(frame, gain, cfg);
        const bool hotIsoPass = (isoValue >= cfg.hotPixelMinIso);
        const bool hotExpPass = (expMs >= cfg.hotPixelMinExposureMs);
        const bool hotPixelGatePass =
            !cfg.enableHotPixelHighIsoOnly ||
            (cfg.hotPixelGateUseAnd ? (hotIsoPass && hotExpPass)
                                    : (hotIsoPass || hotExpPass));
        const bool wantsHotPixelRepair = cfg.enableHotPixelRepair && hotPixelGatePass;
        const bool postPassMayNeedAnalysis =
            (cfg.enableDarkChromaStabilization || cfg.enableResidualShrink) &&
            ((!cfg.enableInputShaperMode) || (isoValue >= cfg.inputShaperMinIsoForPostPass));
        const bool fastDarkFlatDenoiseActive =
            cfg.enableDarkFlatDenoise && cfg.enableFastDarkFlatDenoise &&
            (isBaseFrame || cfg.darkFlatApplyToRefFrames);
        const bool slowDarkFlatNeedsAnalysis =
            cfg.enableDarkFlatDenoise && !cfg.enableFastDarkFlatDenoise &&
            (isBaseFrame || cfg.darkFlatApplyToRefFrames);
        const bool needsAnalysisForEnabledPass =
            cfg.enableGainAwareNormalization || cfg.enableHighFrequencySuppression ||
            slowDarkFlatNeedsAnalysis || postPassMayNeedAnalysis ||
            cfg.enableQualityGuard || cfg.enableDebugDump || traceDetail;
        stats.hotPixelGatePassed = hotPixelGatePass ? 1 : 0;
        stats.analysisSampleStep = analysisSampleStep;
        int rewriteCount = 0;
        int strongRewriteCount = 0;
        float boundaryScaleSum = 0.0f;
        int boundaryScaleCount = 0;
        int fastBayerDenoisedPixels = 0;
        int fastBayerDenoiseAborted = 0;
        int darkChromaStabilizedPixels = 0;
        int residualShrinkPixels = 0;
        int darkFlatDenoisedPixels = 0;
        bool hotCandidateForFullRepair = wantsHotPixelRepair;
        if (wantsHotPixelRepair && !needsAnalysisForEnabledPass) {
            const float gainScale = std::max(1.0f, gain / std::max(1.0f, cfg.gainAnchor));
            const float threshold = std::max(
                24.0f,
                cfg.hotPixelThreshold / std::sqrt(gainScale));
            const auto hotProbeStart = std::chrono::steady_clock::now();
            const bool hasHotCandidate =
                hasHotPixelCandidateTileFast(conditioned, threshold, adaptive);
            stats.hotPixelRepairCostMs =
                static_cast<long long>(std::chrono::duration_cast<std::chrono::milliseconds>(
                    std::chrono::steady_clock::now() - hotProbeStart)
                                           .count());
            hotCandidateForFullRepair = hasHotCandidate;
        }
        if (!needsAnalysisForEnabledPass && !hotCandidateForFullRepair) {
            if (cfg.enableFastBayerDenoise) {
                applyFastBayerDenoise(&conditioned,
                                      cfg,
                                      bayerPattern,
                                      metadataBlack,
                                      isoValue,
                                      expMs,
                                      1.0f,
                                      &rewriteCount,
                                      &strongRewriteCount,
                                      &fastBayerDenoisedPixels,
                                      &fastBayerDenoiseAborted,
                                      &boundaryScaleSum,
                                      &boundaryScaleCount);
            }
            if (fastDarkFlatDenoiseActive) {
                applyFastDarkFlatDenoise(&conditioned,
                                         cfg,
                                         bayerPattern,
                                         metadataBlack,
                                         1.0f,
                                         &rewriteCount,
                                         &strongRewriteCount,
                                         &darkFlatDenoisedPixels,
                                         &boundaryScaleSum,
                                         &boundaryScaleCount);
            }
            const int pixelCount = std::max(1, conditioned.width * conditioned.height);
            stats.rewriteRatio =
                static_cast<float>(rewriteCount) / static_cast<float>(pixelCount);
            stats.strongRewriteRatio =
                static_cast<float>(strongRewriteCount) / static_cast<float>(pixelCount);
            stats.fastBayerDenoisedPixels = fastBayerDenoisedPixels;
            stats.fastBayerDenoiseAborted = fastBayerDenoiseAborted;
            stats.darkFlatDenoisedPixels = darkFlatDenoisedPixels;
            stats.boundaryGuardAvgScale = (boundaryScaleCount > 0)
                                              ? (boundaryScaleSum / boundaryScaleCount)
                                              : 1.0f;
            stats.rewriteCapBlendBack =
                applyRewriteCapBlendBack(&conditioned,
                                         frame.raw,
                                         cfg,
                                         stats.rewriteRatio,
                                         stats.strongRewriteRatio);
            output.conditionedFrames[i] = conditioned;
            output.debugStats[i] = stats;
            ++fullFramesProcessed;
            dumpConditionedRawIfNeeded(
                cfg, frame, conditioned, i, dumpSessionTag, &stats, &dumpedFrames);
            if (traceSummary) {
                const auto costMs =
                    std::chrono::duration_cast<std::chrono::milliseconds>(
                        std::chrono::steady_clock::now() - frameStart)
                    .count();
                rawCondLogI(
                    "[RawCond] frame=%zu done mode=fastRaw costMs=%lld gate=1 rawMeta=%d analysis=0 sampleStep=%d hotCost=%lld rewrite=%.6f strong=%.6f rawDn=%d rawAbort=%d darkFlat=%d guardBlend=%.4f capBlend=%.4f\n",
                    i, static_cast<long long>(costMs),
                    rawColorMetadataReady ? 1 : 0, stats.analysisSampleStep,
                    stats.hotPixelRepairCostMs, stats.rewriteRatio,
                    stats.strongRewriteRatio, stats.fastBayerDenoisedPixels,
                    stats.fastBayerDenoiseAborted, stats.darkFlatDenoisedPixels,
                    stats.qualityGuardBlendBack, stats.rewriteCapBlendBack);
            }
            continue;
        }

        const auto analysisStart = std::chrono::steady_clock::now();
        const ChannelNoiseModel channelNoise = estimateChannelNoiseModel(
            conditioned, bayerPattern, metadataBlack, cfg, analysisSampleStep);
        const TileNoiseMap currentNoiseMap =
            buildTileNoiseMap(conditioned, 64, analysisSampleStep);
        const TileNoiseMap noiseMap = blendTileNoiseMap(
            hasPrevTileNoise ? &prevTileNoiseMap : nullptr,
            currentNoiseMap,
            adaptive.temporalAlpha);
        const TileTextureMap textureMap =
            buildTileTextureMap(conditioned, 64, analysisSampleStep);
        const TileLumaMap lumaMap =
            buildTileLumaMap(conditioned, 64, analysisSampleStep);
        const long long analysisCostMs =
            static_cast<long long>(std::chrono::duration_cast<std::chrono::milliseconds>(
                std::chrono::steady_clock::now() - analysisStart)
                                       .count());
        stats.analysisSampleStep = analysisSampleStep;
        prevTileNoiseMap = noiseMap;
        hasPrevTileNoise = true;
        const float isoFactor = clampFloat((isoValue - 400.0f) / 1600.0f, 0.0f, 1.5f);
        const float expFactor = clampFloat((expMs - 8.0f) / 20.0f, 0.0f, 1.5f);
        const float noiseFactor =
            clampFloat((noiseMap.globalNoise - 24.0f) / 64.0f, 0.0f, 1.0f);
        const float lowLightSignal = std::max(isoFactor, expFactor) + 0.25f * noiseFactor;
        const float darkSignal =
            1.0f + 0.35f * lowLightSignal - 0.25f * adaptive.motion;
        const float residualSignal =
            1.0f + 0.25f * lowLightSignal - 0.20f * adaptive.motion;
        const float temporalDarkScale = cfg.enableTemporalConsistency
                                            ? updateTemporalScale(
                                                  darkSignal,
                                                  cfg.temporalConsistencyAlpha,
                                                  cfg.temporalDarkChromaMinScale,
                                                  cfg.temporalDarkChromaMaxScale,
                                                  &hasDarkChromaTemporal,
                                                  &darkChromaTemporalEma)
                                            : 1.0f;
        const float temporalResidualScale = cfg.enableTemporalConsistency
                                                ? updateTemporalScale(
                                                      residualSignal,
                                                      cfg.temporalConsistencyAlpha,
                                                      cfg.temporalResidualMinScale,
                                                      cfg.temporalResidualMaxScale,
                                                      &hasResidualTemporal,
                                                      &residualTemporalEma)
                                                : 1.0f;
        stats.channelSigma = channelNoise.sigma;
        stats.tileNoise = noiseMap.globalNoise;
        stats.temporalDarkChromaScale = temporalDarkScale;
        stats.temporalResidualScale = temporalResidualScale;

        // 坏点修复：检测并修复高增益下的亮像素缺陷
        if (wantsHotPixelRepair) {
            const float gainScale = std::max(1.0f, gain / std::max(1.0f, cfg.gainAnchor));
            const float threshold = std::max(
                24.0f,
                cfg.hotPixelThreshold / std::sqrt(gainScale));
            const auto hotRepairStart = std::chrono::steady_clock::now();
            repairHotPixels(&conditioned,
                            threshold,
                            cfg,
                            blackLevelByChannel,
                            wbScaleByChannel,
                            isoValue,
                            &noiseMap,
                            &textureMap,
                            &lumaMap,
                            channelNoise,
                            adaptive,
                            cfg.colorConsistencyStrength,
                            bayerPattern,
                            &rewriteCount,
                            &strongRewriteCount,
                            &boundaryScaleSum,
                            &boundaryScaleCount,
                            &stats);
            stats.hotPixelRepairCostMs =
                static_cast<long long>(std::chrono::duration_cast<std::chrono::milliseconds>(
                    std::chrono::steady_clock::now() - hotRepairStart)
                                           .count());
        }

        // 增益感知归一化：根据增益值对像素值进行归一化处理
        applyGainAwareNormalization(&conditioned,
                                    gain,
                                    cfg,
                                    blackLevelByChannel,
                                    wbScaleByChannel,
                                    isoValue,
                                    &noiseMap,
                                    &textureMap,
                                    &lumaMap,
                                    channelNoise,
                                    adaptive,
                                    cfg.colorConsistencyStrength,
                                    bayerPattern,
                                    &rewriteCount,
                                    &strongRewriteCount,
                                    &boundaryScaleSum,
                                    &boundaryScaleCount);

        // 高频异常抑制：根据增益缩放阈值，抑制高频噪声和异常值
        if (cfg.enableHighFrequencySuppression) {
            const float gainScale = std::max(1.0f, gain / std::max(1.0f, cfg.gainAnchor));
            const float hfThreshold = std::max(
                24.0f,
                cfg.highFrequencyThreshold / std::sqrt(gainScale));
            suppressHighFrequencyAnomalies(
                &conditioned,
                hfThreshold,
                cfg.highFrequencyStrength,
                cfg.maxHighFrequencyAdjustment,
                cfg,
                blackLevelByChannel,
                wbScaleByChannel,
                isoValue,
                &noiseMap,
                &textureMap,
                &lumaMap,
                channelNoise,
                adaptive,
                cfg.colorConsistencyStrength,
                bayerPattern,
                &rewriteCount,
                &strongRewriteCount,
                &boundaryScaleSum,
                &boundaryScaleCount,
                &stats);
        }
        if (cfg.enableFastBayerDenoise &&
            (isBaseFrame || !cfg.captureSafeMode)) {
            applyFastBayerDenoise(&conditioned,
                                  cfg,
                                  bayerPattern,
                                  metadataBlack,
                                  isoValue,
                                  expMs,
                                  temporalDarkScale,
                                  &rewriteCount,
                                  &strongRewriteCount,
                                  &fastBayerDenoisedPixels,
                                  &fastBayerDenoiseAborted,
                                  &boundaryScaleSum,
                                  &boundaryScaleCount);
        }
        if (cfg.enableDarkFlatDenoise &&
            (isBaseFrame || cfg.darkFlatApplyToRefFrames)) {
            if (cfg.enableFastDarkFlatDenoise) {
                applyFastDarkFlatDenoise(&conditioned,
                                         cfg,
                                         bayerPattern,
                                         metadataBlack,
                                         temporalDarkScale,
                                         &rewriteCount,
                                         &strongRewriteCount,
                                         &darkFlatDenoisedPixels,
                                         &boundaryScaleSum,
                                         &boundaryScaleCount);
            } else {
                applyDarkFlatDenoise(&conditioned,
                                     cfg,
                                     bayerPattern,
                                     metadataBlack,
                                     temporalDarkScale,
                                     &rewriteCount,
                                     &strongRewriteCount,
                                     &darkFlatDenoisedPixels,
                                     &boundaryScaleSum,
                                     &boundaryScaleCount);
            }
        }

        const bool hasActivePostPass =
            cfg.enableDarkChromaStabilization || cfg.enableResidualShrink;
        const bool postPassIsoOk =
            (!cfg.enableInputShaperMode) || (isoValue >= cfg.inputShaperMinIsoForPostPass);
        const bool postPassEdgeOk =
            (!cfg.enableInputShaperMode) || (textureMap.globalTexture <= cfg.inputShaperEdgeHardThreshold);
        const bool allowPostPass = hasActivePostPass && postPassIsoOk && postPassEdgeOk;
        int postPassFallbackCount = 0;
        float postPassRewriteRatio = 0.0f;
        if (allowPostPass) {
            const RawFrame postPassBefore = conditioned;
            const int rewriteBeforePost = rewriteCount;
            const int strongRewriteBeforePost = strongRewriteCount;
            const float edgeBeforePost = edgeEnergyIndex(postPassBefore);
            const int pixelCountPost = std::max(1, conditioned.width * conditioned.height);

            applyDarkChromaStabilization(&conditioned,
                                         cfg,
                                         blackLevelByChannel,
                                         wbScaleByChannel,
                                         bayerPattern,
                                         temporalDarkScale,
                                         &rewriteCount,
                                         &strongRewriteCount,
                                         &darkChromaStabilizedPixels,
                                         &boundaryScaleSum,
                                         &boundaryScaleCount);

            const int darkChromaRewrite = std::max(0, rewriteCount - rewriteBeforePost);
            const float darkChromaRewriteRatio =
                static_cast<float>(darkChromaRewrite) / static_cast<float>(pixelCountPost);
            const float edgeAfterDarkChroma = edgeEnergyIndex(conditioned);
            const float darkChromaEdgeLoss = (edgeBeforePost > 1.0f)
                                                 ? clampFloat((edgeBeforePost - edgeAfterDarkChroma) /
                                                                  edgeBeforePost,
                                                              0.0f, 1.0f)
                                                 : 0.0f;
            stats.postPassDarkChromaRewriteRatio = darkChromaRewriteRatio;
            stats.postPassDarkChromaEdgeLoss = darkChromaEdgeLoss;

            if (cfg.enableInputShaperMode &&
                (darkChromaRewriteRatio > cfg.inputShaperMaxPostPassRewriteRatio ||
                 darkChromaEdgeLoss > cfg.inputShaperMaxPostPassEdgeLoss)) {
                conditioned = postPassBefore;
                rewriteCount = rewriteBeforePost;
                strongRewriteCount = strongRewriteBeforePost;
                darkChromaStabilizedPixels = 0;
                stats.postPassDarkChromaFallback = 1;
                ++postPassFallbackCount;
            } else {
                const RawFrame residualBefore = conditioned;
                const int rewriteBeforeResidual = rewriteCount;
                const int strongRewriteBeforeResidual = strongRewriteCount;
                const float edgeBeforeResidual = edgeEnergyIndex(residualBefore);

                const std::pair<float, float> residualQuantiles =
                    estimateResidualQuantiles(conditioned);
                stats.residualQuantileP50 = residualQuantiles.first;
                stats.residualQuantileP90 = residualQuantiles.second;

                applyResidualShrink(&conditioned,
                                    cfg,
                                    blackLevelByChannel,
                                    wbScaleByChannel,
                                    isoValue,
                                    &textureMap,
                                    &lumaMap,
                                    channelNoise,
                                    adaptive,
                                    bayerPattern,
                                    temporalResidualScale,
                                    residualQuantiles.first,
                                    residualQuantiles.second,
                                    &rewriteCount,
                                    &strongRewriteCount,
                                    &residualShrinkPixels,
                                    &boundaryScaleSum,
                                    &boundaryScaleCount);

                const int residualRewrite = std::max(0, rewriteCount - rewriteBeforeResidual);
                const float residualRewriteRatio =
                    static_cast<float>(residualRewrite) / static_cast<float>(pixelCountPost);
                const float edgeAfterResidual = edgeEnergyIndex(conditioned);
                const float residualEdgeLoss = (edgeBeforeResidual > 1.0f)
                                                   ? clampFloat((edgeBeforeResidual - edgeAfterResidual) /
                                                                    edgeBeforeResidual,
                                                                0.0f, 1.0f)
                                                   : 0.0f;
                stats.postPassResidualRewriteRatio = residualRewriteRatio;
                stats.postPassResidualEdgeLoss = residualEdgeLoss;

                if (cfg.enableInputShaperMode &&
                    (residualRewriteRatio > cfg.inputShaperMaxPostPassRewriteRatio ||
                     residualEdgeLoss > cfg.inputShaperMaxPostPassEdgeLoss)) {
                    conditioned = residualBefore;
                    rewriteCount = rewriteBeforeResidual;
                    strongRewriteCount = strongRewriteBeforeResidual;
                    residualShrinkPixels = 0;
                    stats.postPassResidualFallback = 1;
                    ++postPassFallbackCount;
                }
            }

            const int postRewrite = std::max(0, rewriteCount - rewriteBeforePost);
            postPassRewriteRatio = static_cast<float>(postRewrite) /
                                   static_cast<float>(pixelCountPost);
        }
        stats.postPassFallbackCount = postPassFallbackCount;
        stats.postPassRewriteRatio = postPassRewriteRatio;

        const int pixelCount = std::max(1, conditioned.width * conditioned.height);
        const float rewriteRatio = static_cast<float>(rewriteCount) / static_cast<float>(pixelCount);
        const float strongRewriteRatio =
            static_cast<float>(strongRewriteCount) / static_cast<float>(pixelCount);
        stats.rewriteRatio = rewriteRatio;
        stats.strongRewriteRatio = strongRewriteRatio;
        stats.darkChromaStabilizedPixels = darkChromaStabilizedPixels;
        stats.residualShrinkPixels = residualShrinkPixels;
        stats.fastBayerDenoisedPixels = fastBayerDenoisedPixels;
        stats.fastBayerDenoiseAborted = fastBayerDenoiseAborted;
        stats.darkFlatDenoisedPixels = darkFlatDenoisedPixels;
        stats.boundaryGuardAvgScale = (boundaryScaleCount > 0)
                                          ? (boundaryScaleSum / boundaryScaleCount)
                                          : 1.0f;
        const bool needQualityMetrics =
            cfg.enableQualityGuard || cfg.enableDebugDump || traceDetail;
        float darkChromaBefore = 0.0f;
        float darkChromaAfterPre = 0.0f;
        float edgeEnergyBefore = 0.0f;
        float edgeEnergyAfterPre = 0.0f;
        float edgeLossRatio = 0.0f;
        if (needQualityMetrics) {
            darkChromaBefore =
                darkChromaNoiseIndex(frame.raw, bayerPattern, metadataBlack, mConfig);
            darkChromaAfterPre =
                darkChromaNoiseIndex(conditioned, bayerPattern, metadataBlack, mConfig);
            edgeEnergyBefore = edgeEnergyIndex(frame.raw);
            edgeEnergyAfterPre = edgeEnergyIndex(conditioned);
            edgeLossRatio = (edgeEnergyBefore > 1.0f)
                            ? clampFloat((edgeEnergyBefore - edgeEnergyAfterPre) /
                                             edgeEnergyBefore,
                                         0.0f, 1.0f)
                            : 0.0f;
            stats.darkChromaBefore = darkChromaBefore;
            stats.darkChromaAfter = darkChromaAfterPre;
            stats.edgeLossRatio = edgeLossRatio;
        }
        if (cfg.enableQualityGuard) {
            const float chromaIncreaseRatio =
                (darkChromaBefore > 1.0f)
                    ? (darkChromaAfterPre - darkChromaBefore) / darkChromaBefore
                    : 0.0f;
            const float chromaAbsExcess =
                clampFloat((darkChromaAfterPre - cfg.qualityGuardDarkChromaThreshold) /
                               std::max(1.0f, cfg.qualityGuardDarkChromaThreshold),
                           0.0f, 1.0f);
            const float chromaIncExcess = clampFloat(
                (chromaIncreaseRatio - cfg.qualityGuardChromaIncreaseThreshold) / 0.5f,
                0.0f,
                1.0f);
            const float edgeLossExcess = clampFloat(
                (edgeLossRatio - cfg.qualityGuardEdgeLossThreshold) / 0.5f,
                0.0f,
                1.0f);
            const float guardScore = std::max(chromaAbsExcess, chromaIncExcess) * 0.6f +
                                     edgeLossExcess * 0.4f;
            const float blendBack = clampFloat(
                guardScore * cfg.qualityGuardMaxBlendBack, 0.0f,
                cfg.qualityGuardMaxBlendBack);
            if (blendBack > 0.001f) {
                for (int y = 0; y < conditioned.height; ++y) {
                    for (int x = 0; x < conditioned.width; ++x) {
                        const size_t idx = static_cast<size_t>(y * conditioned.stride + x);
                        const float o = static_cast<float>(frame.raw.pixels[idx]);
                        const float c = static_cast<float>(conditioned.pixels[idx]);
                        conditioned.pixels[idx] = static_cast<uint16_t>(clampInt(
                            static_cast<int>(std::lround(c * (1.0f - blendBack) + o * blendBack)),
                            0,
                            65535));
                    }
                }
                stats.darkChromaAfter =
                    darkChromaNoiseIndex(conditioned, bayerPattern, metadataBlack, mConfig);
                const float edgeEnergyAfterFinal = edgeEnergyIndex(conditioned);
                stats.edgeLossRatio = (edgeEnergyBefore > 1.0f)
                                          ? clampFloat((edgeEnergyBefore - edgeEnergyAfterFinal) /
                                                           edgeEnergyBefore,
                                                       0.0f, 1.0f)
                                          : 0.0f;
            }
            stats.qualityGuardBlendBack = blendBack;
        }
        stats.rewriteCapBlendBack =
            applyRewriteCapBlendBack(&conditioned,
                                     frame.raw,
                                     cfg,
                                     rewriteRatio,
                                     strongRewriteRatio);

        output.conditionedFrames[i] = conditioned;
        output.debugStats[i] = stats;
        ++fullFramesProcessed;
        dumpConditionedRawIfNeeded(
            cfg, frame, conditioned, i, dumpSessionTag, &stats, &dumpedFrames);
        if (traceSummary) {
            const auto costMs =
                std::chrono::duration_cast<std::chrono::milliseconds>(
                    std::chrono::steady_clock::now() - frameStart)
                    .count();
            rawCondLogI(
                "[RawCond] frame=%zu done mode=full costMs=%lld gate=1 rawMeta=%d analysis=%lld sampleStep=%d hotCost=%lld rewrite=%.6f strong=%.6f hot=%d rawDn=%d rawAbort=%d darkFlat=%d darkChroma=%d residual=%d guardBlend=%.4f capBlend=%.4f\n",
                i, static_cast<long long>(costMs),
                rawColorMetadataReady ? 1 : 0, analysisCostMs,
                stats.analysisSampleStep, stats.hotPixelRepairCostMs,
                stats.rewriteRatio, stats.strongRewriteRatio, stats.repairedHotPixels,
                stats.fastBayerDenoisedPixels, stats.fastBayerDenoiseAborted,
                stats.darkFlatDenoisedPixels, stats.darkChromaStabilizedPixels,
                stats.residualShrinkPixels, stats.qualityGuardBlendBack,
                stats.rewriteCapBlendBack);
        }
    }

    if (traceSummary) {
        const auto costMs =
            std::chrono::duration_cast<std::chrono::milliseconds>(
                std::chrono::steady_clock::now() - runStart)
                .count();
        rawCondLogI("[RawCond] run done: frames=%zu costMs=%lld\n",
                    input.frames.size(), static_cast<long long>(costMs));
    }

    return output;
}

}  // namespace precondition
}  // namespace mfnr
