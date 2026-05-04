#include "MFNRAlgoLite.h"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <math.h>
#include <cctype>
#include <cerrno>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <limits>
#include <string>
#include <sys/stat.h>
#include <sys/types.h>
#include <utility>
#ifdef __ANDROID__
#include <android/log.h>
#endif

namespace mfnr {
namespace coupled {

namespace {

using Pyramid = std::vector<RawFrame>;
constexpr const char* kAlgoLogPrefix = "[MFNRAlgo-lite]";

void algoLogI(const char* fmt, ...) {
    va_list args;
    va_start(args, fmt);
#ifdef __ANDROID__
    __android_log_vprint(ANDROID_LOG_INFO, "MFNRAlgo", fmt, args);
#else
    std::vfprintf(stderr, fmt, args);
#endif
    va_end(args);
}

const char* toMfbModeString(MfbMode mode) {
    switch (mode) {
    case MfbMode::Off:
        return "off";
    case MfbMode::Mfll:
        return "mfll(mfb:1)";
    case MfbMode::Ais:
        return "ais";
    default:
        return "unknown";
    }
}

std::string trimCopy(const std::string& in) {
    size_t begin = 0;
    while (begin < in.size() && std::isspace(static_cast<unsigned char>(in[begin]))) {
        ++begin;
    }
    size_t end = in.size();
    while (end > begin && std::isspace(static_cast<unsigned char>(in[end - 1]))) {
        --end;
    }
    return in.substr(begin, end - begin);
}

std::string toLowerCopy(std::string in) {
    for (size_t i = 0; i < in.size(); ++i) {
        in[i] = static_cast<char>(std::tolower(static_cast<unsigned char>(in[i])));
    }
    return in;
}

std::string normalizePropertyKeyAsEnv(const std::string& key) {
    std::string out = key;
    for (size_t i = 0; i < out.size(); ++i) {
        if (out[i] == '.' || out[i] == '-') {
            out[i] = '_';
        } else {
            out[i] = static_cast<char>(std::toupper(static_cast<unsigned char>(out[i])));
        }
    }
    return out;
}

bool parseBoolString(const std::string& raw, bool* value) {
    const std::string v = toLowerCopy(trimCopy(raw));
    if (v.empty()) {
        return false;
    }
    if (v == "1" || v == "true" || v == "on" || v == "yes" || v == "enable" || v == "enabled") {
        *value = true;
        return true;
    }
    if (v == "0" || v == "false" || v == "off" || v == "no" || v == "disable" || v == "disabled") {
        *value = false;
        return true;
    }
    return false;
}

std::string readPropertyLikeValue(const std::string& key) {
    if (key.empty()) {
        return "";
    }

    if (const char* env = std::getenv(key.c_str())) {
        return trimCopy(env);
    }
    const std::string envKey = normalizePropertyKeyAsEnv(key);
    if (const char* env = std::getenv(envKey.c_str())) {
        return trimCopy(env);
    }

    const std::string cmd = "getprop " + key;
    FILE* pipe = popen(cmd.c_str(), "r");
    if (pipe == nullptr) {
        return "";
    }
    char buffer[128] = {0};
    std::string value;
    while (std::fgets(buffer, sizeof(buffer), pipe) != nullptr) {
        value += buffer;
    }
    pclose(pipe);
    return trimCopy(value);
}

bool resolveBoolSwitch(bool defaultValue,
                       bool enableProperty,
                       const std::string& propertyKey,
                       bool* hasPropertyOverride,
                       bool* propertyValue,
                       std::string* propertyRaw) {
    bool effectiveValue = defaultValue;
    *hasPropertyOverride = false;
    *propertyValue = false;
    propertyRaw->clear();

    if (!enableProperty || propertyKey.empty()) {
        return effectiveValue;
    }

    *propertyRaw = readPropertyLikeValue(propertyKey);
    bool parsedValue = false;
    if (parseBoolString(*propertyRaw, &parsedValue)) {
        *hasPropertyOverride = true;
        *propertyValue = parsedValue;
        effectiveValue = parsedValue;
    }
    return effectiveValue;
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

int clampInt(int value, int minValue, int maxValue) {
    return std::max(minValue, std::min(value, maxValue));
}

float clampFloat(float value, float minValue, float maxValue) {
    return std::max(minValue, std::min(value, maxValue));
}

size_t roundToSizeT(float value) {
    if (value <= 0.0f) {
        return 0U;
    }
    return static_cast<size_t>(value + 0.5f);
}

double absCompat(double value) {
    return (value >= 0.0) ? value : -value;
}

double log2Compat(double value) {
    if (value <= 0.0) {
        return 0.0;
    }
    return ::log(value) / ::log(2.0);
}

float safeQuantile(std::vector<float> values, float q) {
    if (values.empty()) {
        return 1.0f;
    }
    const float clampedQ = clampFloat(q, 0.0f, 1.0f);
    std::sort(values.begin(), values.end());
    const size_t index = roundToSizeT(
        clampedQ * static_cast<float>(values.size() - 1));
    return values[std::min(index, values.size() - 1)];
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

uint64_t nextDumpSequence() {
    static std::atomic<uint64_t> sDumpSequence{0ULL};
    return sDumpSequence.fetch_add(1ULL, std::memory_order_relaxed) + 1ULL;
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

std::string resolveDumpSessionTag(const RunInput& input) {
    int64_t timestampNs = 0;
    if (!input.frames.empty() && input.baseFrameIndex >= 0 &&
        input.baseFrameIndex < static_cast<int>(input.frames.size())) {
        timestampNs = input.frames[input.baseFrameIndex].meta.timestampNs;
    }
    if (timestampNs <= 0) {
        for (size_t i = 0; i < input.frames.size(); ++i) {
            if (input.frames[i].meta.timestampNs > 0) {
                timestampNs = input.frames[i].meta.timestampNs;
                break;
            }
        }
    }
    return makeDumpSessionTag(timestampNs);
}

struct FrameDeltaStats {
    uint64_t changedPixels = 0;
    float meanAbsDiff = 0.0f;
    uint16_t maxAbsDiff = 0;
};

FrameDeltaStats computeFrameDeltaStats(const RawFrame& before,
                                       const RawFrame& after) {
    FrameDeltaStats stats;
    if (!before.isValid() || !after.isValid() ||
        before.width != after.width || before.height != after.height) {
        return stats;
    }
    const int width = before.width;
    const int height = before.height;
    const int beforeStride = before.stride;
    const int afterStride = after.stride;
    uint64_t sumAbsDiff = 0;
    for (int y = 0; y < height; ++y) {
        for (int x = 0; x < width; ++x) {
            const int b = static_cast<int>(before.pixels[y * beforeStride + x]);
            const int a = static_cast<int>(after.pixels[y * afterStride + x]);
            const int diff = std::abs(a - b);
            if (diff > 0) {
                stats.changedPixels += 1;
                if (diff > static_cast<int>(stats.maxAbsDiff)) {
                    stats.maxAbsDiff = static_cast<uint16_t>(std::min(diff, 65535));
                }
            }
            sumAbsDiff += static_cast<uint64_t>(diff);
        }
    }
    const uint64_t pixelCount = static_cast<uint64_t>(width) *
                                static_cast<uint64_t>(height);
    if (pixelCount > 0) {
        stats.meanAbsDiff = static_cast<float>(
            static_cast<double>(sumAbsDiff) /
            static_cast<double>(pixelCount));
    }
    return stats;
}

void dumpDecisionReport(const PlatformConfig& platformConfig,
                        const RunInput& input,
                        const RunOutput& output,
                        bool debugDumpEnabled,
                        bool algoEnabled) {
    const std::string dumpDir = resolveDumpSubDir(platformConfig.debugDumpDir, "mfnralgoLite");
    if (!debugDumpEnabled || !ensureDirectoryExists(dumpDir)) {
        return;
    }

    const std::string dumpSessionTag = resolveDumpSessionTag(input);
    const std::string prefix = dumpDir +
                               "/mfnralgo_" + dumpSessionTag +
                               (algoEnabled ? "_algoOn" : "_algoOff");
    const std::string reportPath = prefix + "_decision.txt";
    FILE* fp = std::fopen(reportPath.c_str(), "wb");
    if (fp == nullptr) {
        return;
    }

    std::fprintf(fp, "baseFrameIndex=%d\n", output.platform.baseFrameIndex);
    std::fprintf(fp, "selectedFrameCount=%d\n", output.platform.selectedFrameCount);
    std::fprintf(fp, "requirePureRaw=%d\n", output.platform.requirePureRaw ? 1 : 0);
    std::fprintf(fp, "requireRrzo=%d\n", output.platform.requireRrzo ? 1 : 0);
    std::fprintf(fp, "nvramQueryIndex=%d\n", output.platform.nvramQueryIndex);
    std::fprintf(fp, "tuningIndexHint=%lld\n", static_cast<long long>(output.platform.tuningIndexHint));
    std::fprintf(fp, "mfbMode=%s\n", toMfbModeString(output.platform.mfbMode));

    for (size_t i = 0; i < output.platform.frameDecisions.size(); ++i) {
        const FrameDecision& decision = output.platform.frameDecisions[i];
        const AlignmentResult& alignment = output.alignments[i];
        FrameDeltaStats delta;
        if (i < input.frames.size() &&
            i < output.debugAlignedRaw.size() &&
            output.debugAlignedRaw[i].isValid()) {
            delta = computeFrameDeltaStats(input.frames[i].raw,
                                           output.debugAlignedRaw[i]);
        }
        std::fprintf(fp,
                     "frame=%zu selected=%d isBase=%d blendOrder=%d hardReject=%d reason=%s "
                     "dx=%d dy=%d confidence=%.4f motionRatio=%.4f motionP75=%.4f motionP90=%.4f "
                     "blur=%.4f exposureDiff=%.4f saturation=%.4f darkNoise=%.4f score=%.4f "
                     "scoreComponents(conf=%.4f motion=%.4f blur=%.4f exp=%.4f sat=%.4f prior=%.4f noise=%.4f) "
                     "sad=%llu valid=%d changedPixels=%llu meanAbsDiff=%.6f maxAbsDiff=%u\n",
                     i,
                     decision.selected ? 1 : 0,
                     decision.isBase ? 1 : 0,
                     decision.blendOrder,
                     decision.hardRejected ? 1 : 0,
                     decision.rejectReason.empty() ? "none" : decision.rejectReason.c_str(),
                     decision.dx,
                     decision.dy,
                     decision.confidence,
                     decision.motionRatio,
                     decision.motionP75,
                     decision.motionP90,
                     decision.blurPenalty,
                     decision.exposureDiff,
                     decision.saturationRatio,
                     decision.darkNoise,
                     decision.score,
                     decision.scoreConfidence,
                     decision.scoreMotion,
                     decision.scoreBlur,
                     decision.scoreExposure,
                     decision.scoreSaturation,
                     decision.scorePrior,
                     decision.scoreNoise,
                     static_cast<unsigned long long>(alignment.sad),
                     alignment.valid ? 1 : 0,
                     static_cast<unsigned long long>(delta.changedPixels),
                     delta.meanAbsDiff,
                     static_cast<unsigned>(delta.maxAbsDiff));
    }
    std::fclose(fp);

    for (size_t i = 0; i < input.frames.size(); ++i) {
        const std::string framePrefix =
            prefix + "_frame" + std::to_string(static_cast<unsigned long long>(i));
        dumpRawAsRaw16(input.frames[i].raw, framePrefix + "_before.raw");
        if (platformConfig.dumpAlignedRaw) {
            dumpRawAsPgm16(input.frames[i].raw, framePrefix + "_before.pgm");
        }

        if (i < output.debugAlignedRaw.size() && output.debugAlignedRaw[i].isValid()) {
            dumpRawAsRaw16(output.debugAlignedRaw[i], framePrefix + "_after.raw");
            if (platformConfig.dumpAlignedRaw) {
                dumpRawAsPgm16(output.debugAlignedRaw[i], framePrefix + "_after.pgm");
                dumpRawAsPgm16(output.debugAlignedRaw[i], framePrefix + "_aligned.pgm");
            }
        }
    }
}

RawFrame downsample2x(const RawFrame& src) {
    const int dstWidth = std::max(1, src.width / 2);
    const int dstHeight = std::max(1, src.height / 2);
    RawFrame dst;
    dst.resize(dstWidth, dstHeight);

    for (int y = 0; y < dstHeight; ++y) {
        for (int x = 0; x < dstWidth; ++x) {
            const int sx = x * 2;
            const int sy = y * 2;
            uint32_t sum = 0;
            sum += src.getClamped(sx, sy);
            sum += src.getClamped(sx + 1, sy);
            sum += src.getClamped(sx, sy + 1);
            sum += src.getClamped(sx + 1, sy + 1);
            dst.pixels[y * dst.stride + x] = static_cast<uint16_t>(sum / 4U);
        }
    }
    return dst;
}

Pyramid buildPyramid(const RawFrame& input, int levels) {
    Pyramid pyramid;
    pyramid.reserve(std::max(1, levels));
    pyramid.push_back(input);
    for (int level = 1; level < std::max(1, levels); ++level) {
        pyramid.push_back(downsample2x(pyramid.back()));
    }
    return pyramid;
}

uint64_t computeSad(const RawFrame& reference,
                    const RawFrame& candidate,
                    int dx,
                    int dy,
                    int patchRadius,
                    int sampleStep) {
    const int xBegin = patchRadius;
    const int yBegin = patchRadius;
    const int xEnd = std::max(patchRadius + 1, reference.width - patchRadius);
    const int yEnd = std::max(patchRadius + 1, reference.height - patchRadius);

    uint64_t sad = 0;
    for (int y = yBegin; y < yEnd; y += std::max(1, sampleStep)) {
        for (int x = xBegin; x < xEnd; x += std::max(1, sampleStep)) {
            const uint16_t ref = reference.getClamped(x, y);
            const uint16_t cur = candidate.getClamped(x + dx, y + dy);
            sad += static_cast<uint64_t>(std::abs(static_cast<int>(ref) - static_cast<int>(cur)));
        }
    }
    return sad;
}

AlignmentResult makeAlignmentResult(int frameIndex,
                                    int dx,
                                    int dy,
                                    uint64_t sad,
                                    float confidence,
                                    bool valid) {
    AlignmentResult result;
    result.frameIndex = frameIndex;
    result.dx = dx;
    result.dy = dy;
    result.sad = sad;
    result.confidence = confidence;
    result.valid = valid;
    return result;
}

AlignmentResult estimateTranslation(const Pyramid& referencePyramid,
                                    const Pyramid& candidatePyramid,
                                    int frameIndex,
                                    const AlignmentConfig& config) {
    AlignmentResult result;
    result.frameIndex = frameIndex;
    result.valid = true;

    int dx = 0;
    int dy = 0;
    uint64_t bestSad = 0;
    uint64_t secondSad = std::numeric_limits<uint64_t>::max();

    const int levelCount = std::min(
        static_cast<int>(referencePyramid.size()),
        static_cast<int>(candidatePyramid.size()));
    for (int level = levelCount - 1; level >= 0; --level) {
        if (level != levelCount - 1) {
            dx *= 2;
            dy *= 2;
        }

        const RawFrame& ref = referencePyramid[level];
        const RawFrame& cur = candidatePyramid[level];
        const bool isCoarsestLevel = (level == levelCount - 1);
        const int coarseRadius = std::max(1, config.searchRadius >> level);
        const int radius = isCoarsestLevel
                               ? coarseRadius
                               : std::max(1, std::min(2, (config.patchRadius + 1) / 2));
        const int sadSampleStep = isCoarsestLevel
                                      ? std::max(1, config.sampleStep)
                                      : std::max(std::max(1, config.sampleStep), 4);
        uint64_t localBestSad = std::numeric_limits<uint64_t>::max();
        uint64_t localSecondSad = std::numeric_limits<uint64_t>::max();
        int bestDx = dx;
        int bestDy = dy;

        for (int offsetY = -radius; offsetY <= radius; ++offsetY) {
            for (int offsetX = -radius; offsetX <= radius; ++offsetX) {
                const int candidateDx = dx + offsetX;
                const int candidateDy = dy + offsetY;
                const uint64_t sad = computeSad(ref, cur, candidateDx, candidateDy,
                                                config.patchRadius, sadSampleStep);
                if (sad < localBestSad) {
                    localSecondSad = localBestSad;
                    localBestSad = sad;
                    bestDx = candidateDx;
                    bestDy = candidateDy;
                } else if (sad < localSecondSad) {
                    localSecondSad = sad;
                }
            }
        }

        dx = bestDx;
        dy = bestDy;
        bestSad = localBestSad;
        secondSad = localSecondSad;
    }

    result.dx = dx;
    result.dy = dy;
    result.sad = bestSad;
    if (secondSad == std::numeric_limits<uint64_t>::max() || secondSad <= bestSad) {
        result.confidence = 0.5f;
    } else {
        const float ratio = static_cast<float>(bestSad) / static_cast<float>(secondSad);
        result.confidence = clampFloat(1.0f - ratio, 0.0f, 1.0f);
    }
    return result;
}

RawFrame shiftFrame(const RawFrame& src, int dx, int dy) {
    RawFrame dst;
    dst.resize(src.width, src.height);
    for (int y = 0; y < src.height; ++y) {
        for (int x = 0; x < src.width; ++x) {
            dst.pixels[y * dst.stride + x] = src.getClamped(x + dx, y + dy);
        }
    }
    return dst;
}

struct MotionQuantileStats {
    float meanRatio = 1.0f;
    float p75 = 1.0f;
    float p90 = 1.0f;
};

MotionQuantileStats computeMotionTileQuantilesWithShift(const RawFrame& reference,
                                                        const RawFrame& candidate,
                                                        int dx,
                                                        int dy,
                                                        float diffThreshold,
                                                        int sampleStep,
                                                        int tileSize) {
    const int ss = std::max(1, sampleStep);
    const int ts = std::max(16, tileSize);
    const int tileCountX = std::max(1, (reference.width + ts - 1) / ts);
    const int tileCountY = std::max(1, (reference.height + ts - 1) / ts);
    const size_t tileCount = static_cast<size_t>(tileCountX * tileCountY);
    std::vector<uint32_t> moving(tileCount, 0U);
    std::vector<uint32_t> total(tileCount, 0U);
    uint64_t movingAll = 0;
    uint64_t totalAll = 0;

    for (int y = 0; y < reference.height; y += ss) {
        for (int x = 0; x < reference.width; x += ss) {
            const int diff = std::abs(
                static_cast<int>(reference.getClamped(x, y)) -
                static_cast<int>(candidate.getClamped(x + dx, y + dy)));
            const bool motion = (diff > diffThreshold);
            const int tx = std::min(tileCountX - 1, x / ts);
            const int ty = std::min(tileCountY - 1, y / ts);
            const size_t idx = static_cast<size_t>(ty * tileCountX + tx);
            moving[idx] += motion ? 1U : 0U;
            total[idx] += 1U;
            movingAll += motion ? 1U : 0U;
            totalAll += 1U;
        }
    }

    MotionQuantileStats stats;
    if (totalAll == 0) {
        return stats;
    }
    stats.meanRatio = static_cast<float>(movingAll) / static_cast<float>(totalAll);

    std::vector<float> ratios;
    ratios.reserve(tileCount);
    for (size_t i = 0; i < tileCount; ++i) {
        if (total[i] == 0U) {
            continue;
        }
        ratios.push_back(static_cast<float>(moving[i]) / static_cast<float>(total[i]));
    }
    if (!ratios.empty()) {
        stats.p75 = safeQuantile(ratios, 0.75f);
        stats.p90 = safeQuantile(ratios, 0.90f);
    }
    return stats;
}

float computeTextureEnergy(const RawFrame& raw, int sampleStep) {
    const int ss = std::max(1, sampleStep);
    double sum = 0.0;
    uint64_t cnt = 0;
    for (int y = 1; y + 1 < raw.height; y += ss) {
        for (int x = 1; x + 1 < raw.width; x += ss) {
            const int gx = std::abs(static_cast<int>(raw.getClamped(x + 1, y)) -
                                    static_cast<int>(raw.getClamped(x - 1, y)));
            const int gy = std::abs(static_cast<int>(raw.getClamped(x, y + 1)) -
                                    static_cast<int>(raw.getClamped(x, y - 1)));
            sum += static_cast<double>(gx + gy);
            ++cnt;
        }
    }
    if (cnt == 0) {
        return 0.0f;
    }
    return static_cast<float>(sum / static_cast<double>(cnt));
}

uint16_t sampleShiftedRaw(const RawFrame& raw, int x, int y, int dx, int dy) {
    return raw.getClamped(x + dx, y + dy);
}

float computeTextureEnergyShifted(const RawFrame& raw, int dx, int dy, int sampleStep) {
    const int ss = std::max(1, sampleStep);
    double sum = 0.0;
    uint64_t cnt = 0;
    for (int y = 1; y + 1 < raw.height; y += ss) {
        for (int x = 1; x + 1 < raw.width; x += ss) {
            const int gx = std::abs(static_cast<int>(sampleShiftedRaw(raw, x + 1, y, dx, dy)) -
                                    static_cast<int>(sampleShiftedRaw(raw, x - 1, y, dx, dy)));
            const int gy = std::abs(static_cast<int>(sampleShiftedRaw(raw, x, y + 1, dx, dy)) -
                                    static_cast<int>(sampleShiftedRaw(raw, x, y - 1, dx, dy)));
            sum += static_cast<double>(gx + gy);
            ++cnt;
        }
    }
    if (cnt == 0) {
        return 0.0f;
    }
    return static_cast<float>(sum / static_cast<double>(cnt));
}

float computeTextureCoverage(const RawFrame& raw, int sampleStep, float threshold) {
    const int ss = std::max(1, sampleStep);
    uint64_t textured = 0;
    uint64_t total = 0;
    for (int y = 1; y + 1 < raw.height; y += ss) {
        for (int x = 1; x + 1 < raw.width; x += ss) {
            const int gx = std::abs(static_cast<int>(raw.getClamped(x + 1, y)) -
                                    static_cast<int>(raw.getClamped(x - 1, y)));
            const int gy = std::abs(static_cast<int>(raw.getClamped(x, y + 1)) -
                                    static_cast<int>(raw.getClamped(x, y - 1)));
            const float g = static_cast<float>(gx + gy);
            textured += (g > threshold) ? 1U : 0U;
            ++total;
        }
    }
    if (total == 0U) {
        return 0.0f;
    }
    return static_cast<float>(textured) / static_cast<float>(total);
}

float computeTextureCoverageShifted(const RawFrame& raw,
                                    int dx,
                                    int dy,
                                    int sampleStep,
                                    float threshold) {
    const int ss = std::max(1, sampleStep);
    uint64_t textured = 0;
    uint64_t total = 0;
    for (int y = 1; y + 1 < raw.height; y += ss) {
        for (int x = 1; x + 1 < raw.width; x += ss) {
            const int gx = std::abs(static_cast<int>(sampleShiftedRaw(raw, x + 1, y, dx, dy)) -
                                    static_cast<int>(sampleShiftedRaw(raw, x - 1, y, dx, dy)));
            const int gy = std::abs(static_cast<int>(sampleShiftedRaw(raw, x, y + 1, dx, dy)) -
                                    static_cast<int>(sampleShiftedRaw(raw, x, y - 1, dx, dy)));
            const float g = static_cast<float>(gx + gy);
            textured += (g > threshold) ? 1U : 0U;
            ++total;
        }
    }
    if (total == 0U) {
        return 0.0f;
    }
    return static_cast<float>(textured) / static_cast<float>(total);
}

float computeSaturationRatio(const RawFrame& raw, int sampleStep) {
    const int ss = std::max(1, sampleStep);
    uint64_t sat = 0;
    uint64_t total = 0;
    constexpr int kSatHigh = 65535 - 512;
    for (int y = 0; y < raw.height; y += ss) {
        for (int x = 0; x < raw.width; x += ss) {
            sat += (raw.getClamped(x, y) >= kSatHigh) ? 1U : 0U;
            ++total;
        }
    }
    if (total == 0U) {
        return 0.0f;
    }
    return static_cast<float>(sat) / static_cast<float>(total);
}

float computeSaturationRatioShifted(const RawFrame& raw, int dx, int dy, int sampleStep) {
    const int ss = std::max(1, sampleStep);
    uint64_t sat = 0;
    uint64_t total = 0;
    constexpr int kSatHigh = 65535 - 512;
    for (int y = 0; y < raw.height; y += ss) {
        for (int x = 0; x < raw.width; x += ss) {
            sat += (sampleShiftedRaw(raw, x, y, dx, dy) >= kSatHigh) ? 1U : 0U;
            ++total;
        }
    }
    if (total == 0U) {
        return 0.0f;
    }
    return static_cast<float>(sat) / static_cast<float>(total);
}

float computeDarkNoiseIndex(const RawFrame& raw,
                            int sampleStep,
                            float darkLumaRatio,
                            float flatGradientThreshold) {
    const int ss = std::max(1, sampleStep);
    const int darkThreshold = clampInt(
        static_cast<int>(65535.0f * clampFloat(darkLumaRatio, 0.01f, 0.80f)),
        64, 52428);
    const float gradThreshold = std::max(8.0f, flatGradientThreshold);
    double residualSum = 0.0;
    uint64_t count = 0;
    for (int y = 1; y + 1 < raw.height; y += ss) {
        for (int x = 1; x + 1 < raw.width; x += ss) {
            const int center = static_cast<int>(raw.getClamped(x, y));
            if (center > darkThreshold) {
                continue;
            }
            const int gx = std::abs(static_cast<int>(raw.getClamped(x + 1, y)) -
                                    static_cast<int>(raw.getClamped(x - 1, y)));
            const int gy = std::abs(static_cast<int>(raw.getClamped(x, y + 1)) -
                                    static_cast<int>(raw.getClamped(x, y - 1)));
            const float grad = static_cast<float>(gx + gy);
            if (grad > gradThreshold) {
                continue;
            }
            const float localMean = 0.25f * (
                static_cast<float>(raw.getClamped(x - 1, y)) +
                static_cast<float>(raw.getClamped(x + 1, y)) +
                static_cast<float>(raw.getClamped(x, y - 1)) +
                static_cast<float>(raw.getClamped(x, y + 1)));
            const float residual = std::fabs(static_cast<float>(center) - localMean);
            residualSum += static_cast<double>(clampFloat(residual / (gradThreshold + 1.0f), 0.0f, 3.0f));
            ++count;
        }
    }
    if (count < 64U) {
        return 0.0f;
    }
    return clampFloat(static_cast<float>(residualSum / static_cast<double>(count)), 0.0f, 1.0f);
}

float computeDarkNoiseIndexShifted(const RawFrame& raw,
                                   int dx,
                                   int dy,
                                   int sampleStep,
                                   float darkLumaRatio,
                                   float flatGradientThreshold) {
    const int ss = std::max(1, sampleStep);
    const int darkThreshold = clampInt(
        static_cast<int>(65535.0f * clampFloat(darkLumaRatio, 0.01f, 0.80f)),
        64, 52428);
    const float gradThreshold = std::max(8.0f, flatGradientThreshold);
    double residualSum = 0.0;
    uint64_t count = 0;
    for (int y = 1; y + 1 < raw.height; y += ss) {
        for (int x = 1; x + 1 < raw.width; x += ss) {
            const int center = static_cast<int>(sampleShiftedRaw(raw, x, y, dx, dy));
            if (center > darkThreshold) {
                continue;
            }
            const int gx = std::abs(static_cast<int>(sampleShiftedRaw(raw, x + 1, y, dx, dy)) -
                                    static_cast<int>(sampleShiftedRaw(raw, x - 1, y, dx, dy)));
            const int gy = std::abs(static_cast<int>(sampleShiftedRaw(raw, x, y + 1, dx, dy)) -
                                    static_cast<int>(sampleShiftedRaw(raw, x, y - 1, dx, dy)));
            const float grad = static_cast<float>(gx + gy);
            if (grad > gradThreshold) {
                continue;
            }
            const float localMean = 0.25f * (
                static_cast<float>(sampleShiftedRaw(raw, x - 1, y, dx, dy)) +
                static_cast<float>(sampleShiftedRaw(raw, x + 1, y, dx, dy)) +
                static_cast<float>(sampleShiftedRaw(raw, x, y - 1, dx, dy)) +
                static_cast<float>(sampleShiftedRaw(raw, x, y + 1, dx, dy)));
            const float residual = std::fabs(static_cast<float>(center) - localMean);
            residualSum += static_cast<double>(clampFloat(residual / (gradThreshold + 1.0f), 0.0f, 3.0f));
            ++count;
        }
    }
    if (count < 64U) {
        return 0.0f;
    }
    return clampFloat(static_cast<float>(residualSum / static_cast<double>(count)), 0.0f, 1.0f);
}

float computeExposureDiff(const FrameMetadata& base, const FrameMetadata& cur) {
    if (base.iso <= 0 || cur.iso <= 0 ||
        base.exposureNs <= 0 || cur.exposureNs <= 0) {
        return 0.0f;
    }
    const double sBase = static_cast<double>(base.iso) * static_cast<double>(base.exposureNs);
    const double sCur = static_cast<double>(cur.iso) * static_cast<double>(cur.exposureNs);
    if (sBase <= 0.0 || sCur <= 0.0) {
        return 0.0f;
    }
    const double ratio = sCur / sBase;
    const double diffStops = absCompat(log2Compat(ratio));
    return clampFloat(static_cast<float>(diffStops / 3.0), 0.0f, 1.0f);
}

float computePriorRawScore(const FrameMetadata& baseMeta,
                           const FrameMetadata& curMeta,
                           int frameCount) {
    float score = 0.0f;
    if (curMeta.bssRank >= 0 && frameCount > 1) {
        const float rankNorm = clampFloat(
            static_cast<float>(curMeta.bssRank) / static_cast<float>(frameCount - 1),
            0.0f, 1.0f);
        score += 0.08f * (1.0f - rankNorm);
    }
    if (curMeta.aeStable) {
        score += 0.05f;
    }
    if (curMeta.afStable) {
        score += 0.03f;
    }
    if (curMeta.gyroMotion >= 0.0f) {
        score -= 0.10f * clampFloat(curMeta.gyroMotion, 0.0f, 1.0f);
    }
    score += curMeta.eisStable ? 0.02f : -0.01f;
    if (curMeta.flashOn != baseMeta.flashOn) {
        score -= 0.08f;
    }
    return score;
}

float computeEnhancedConfidence(const AlignmentResult& alignment,
                                float textureCoverage,
                                float motionP75,
                                float exposureDiff) {
    const float residualQuality = 1.0f - clampFloat(0.70f * motionP75 + 0.30f * exposureDiff, 0.0f, 1.0f);
    const float confidence = 0.55f * clampFloat(alignment.confidence, 0.0f, 1.0f) +
                             0.20f * clampFloat(textureCoverage, 0.0f, 1.0f) +
                             0.25f * residualQuality;
    return clampFloat(confidence, 0.0f, 1.0f);
}

struct AdaptiveSceneConfig {
    float scoreWeightConfidence = 1.0f;
    float scoreWeightMotion = 1.0f;
    float scoreWeightBlur = 0.35f;
    float scoreWeightExposure = 0.30f;
    float scoreWeightSaturation = 0.45f;
    float scoreWeightPrior = 0.18f;
    float scoreWeightNoise = 0.85f;
    float minQualityScore = -0.30f;
    float minQualitySoftFloor = -0.55f;
    float minQualityRelaxMargin = 0.20f;
    float motionHardRejectP90 = 0.95f;
    float severeSaturationRatio = 0.35f;
    float noiseSoftThreshold = 0.10f;
    float noiseHardReject = 0.22f;
    const char* profile = "default";
};

AdaptiveSceneConfig buildAdaptiveSceneConfig(const MotionScoreConfig& config,
                                             const FrameMetadata& baseMeta,
                                             float sceneMotionP90,
                                             float baseTextureCoverage,
                                             float baseSaturationRatio) {
    AdaptiveSceneConfig adaptive;
    adaptive.scoreWeightConfidence = config.scoreWeightConfidence;
    adaptive.scoreWeightMotion = config.scoreWeightMotion;
    adaptive.scoreWeightBlur = config.scoreWeightBlur;
    adaptive.scoreWeightExposure = config.scoreWeightExposureDiff;
    adaptive.scoreWeightSaturation = config.scoreWeightSaturation;
    adaptive.scoreWeightPrior = config.scoreWeightPrior;
    adaptive.scoreWeightNoise = config.scoreWeightNoise;
    adaptive.minQualityScore = config.minQualityScore;
    adaptive.minQualitySoftFloor = config.minQualitySoftFloor;
    adaptive.minQualityRelaxMargin = config.minQualityRelaxMargin;
    adaptive.motionHardRejectP90 = config.motionHardRejectP90;
    adaptive.severeSaturationRatio = config.severeSaturationRatio;
    adaptive.noiseSoftThreshold = config.noiseSoftThreshold;
    adaptive.noiseHardReject = config.noiseHardReject;

    const bool lowLight =
        (baseMeta.iso >= config.dynamicLowLightIso) ||
        (baseMeta.exposureNs >= config.dynamicLowLightExposureNs);
    const int64_t highNoiseIsoGate = std::max<int64_t>(
        1, static_cast<int64_t>(config.dynamicLowLightIso) * 2);
    const int64_t highNoiseExposureGate = std::max<int64_t>(
        1, static_cast<int64_t>(config.dynamicLowLightExposureNs) * 2);
    const bool highNoise =
        (static_cast<int64_t>(baseMeta.iso) >= highNoiseIsoGate) ||
        (static_cast<int64_t>(baseMeta.exposureNs) >= highNoiseExposureGate);
    const bool veryHighMotion = sceneMotionP90 >= config.dynamicVeryHighMotionP90;
    const bool highMotion = sceneMotionP90 >= config.dynamicHighMotionP90;
    const bool lowTexture = baseTextureCoverage < 0.15f;
    const bool highlightHeavy = baseSaturationRatio > 0.10f;

    if (veryHighMotion) {
        adaptive.profile = lowLight ? "night_very_high_motion" : "very_high_motion";
        adaptive.scoreWeightMotion *= 1.55f;
        adaptive.scoreWeightExposure *= 1.20f;
        adaptive.scoreWeightBlur *= 1.10f;
        adaptive.scoreWeightPrior *= 0.85f;
        adaptive.noiseSoftThreshold += 0.03f;
        adaptive.noiseHardReject += 0.03f;
        adaptive.minQualityScore -= lowLight ? 0.10f : 0.05f;
        adaptive.minQualitySoftFloor -= lowLight ? 0.12f : 0.06f;
        adaptive.minQualityRelaxMargin += lowLight ? 0.20f : 0.12f;
        adaptive.motionHardRejectP90 = std::min(
            adaptive.motionHardRejectP90, lowLight ? 0.92f : 0.88f);
    } else if (highMotion) {
        adaptive.profile = lowLight ? "night_high_motion" : "high_motion";
        adaptive.scoreWeightMotion *= 1.30f;
        adaptive.scoreWeightExposure *= 1.15f;
        adaptive.scoreWeightConfidence *= 1.10f;
        adaptive.noiseSoftThreshold += 0.02f;
        adaptive.noiseHardReject += 0.02f;
        adaptive.minQualityScore -= lowLight ? 0.06f : 0.02f;
        adaptive.minQualitySoftFloor -= lowLight ? 0.08f : 0.04f;
        adaptive.minQualityRelaxMargin += lowLight ? 0.14f : 0.08f;
        adaptive.motionHardRejectP90 = std::min(
            adaptive.motionHardRejectP90, lowLight ? 0.94f : 0.91f);
    } else if (lowLight) {
        adaptive.profile = "night_static";
        adaptive.scoreWeightConfidence *= 1.20f;
        adaptive.scoreWeightMotion *= 0.90f;
        adaptive.scoreWeightBlur *= 0.75f;
        adaptive.scoreWeightPrior *= 1.20f;
        // Night static is exactly where MFNR should keep more refs alive.
        // Over-tightening the noise hard reject here collapses the burst to
        // base-only on high-ISO scenes, which defeats the MFNR stage.
        adaptive.scoreWeightNoise *= 1.20f;
        adaptive.noiseSoftThreshold -= 0.01f;
        adaptive.noiseHardReject -= 0.01f;
        adaptive.minQualityScore -= 0.10f;
        adaptive.minQualitySoftFloor -= 0.10f;
        adaptive.minQualityRelaxMargin += 0.12f;
    } else {
        adaptive.profile = "normal_static";
    }

    if (highNoise && (highMotion || veryHighMotion)) {
        adaptive.scoreWeightNoise *= 1.20f;
        adaptive.minQualityScore -= 0.08f;
        adaptive.minQualitySoftFloor -= 0.08f;
        adaptive.minQualityRelaxMargin += 0.12f;
        adaptive.profile =
            veryHighMotion ? "night_noisy_very_high_motion_relaxed"
                           : "night_noisy_high_motion_relaxed";
    }

    if (lowTexture) {
        adaptive.scoreWeightConfidence *= 0.92f;
        adaptive.scoreWeightPrior *= 1.12f;
        adaptive.minQualitySoftFloor -= 0.03f;
    }
    if (highlightHeavy) {
        adaptive.scoreWeightSaturation *= 1.25f;
        adaptive.severeSaturationRatio = std::min(adaptive.severeSaturationRatio, 0.30f);
    }

    adaptive.scoreWeightConfidence = clampFloat(adaptive.scoreWeightConfidence, 0.0f, 4.0f);
    adaptive.scoreWeightMotion = clampFloat(adaptive.scoreWeightMotion, 0.0f, 4.0f);
    adaptive.scoreWeightBlur = clampFloat(adaptive.scoreWeightBlur, 0.0f, 4.0f);
    adaptive.scoreWeightExposure = clampFloat(adaptive.scoreWeightExposure, 0.0f, 4.0f);
    adaptive.scoreWeightSaturation = clampFloat(adaptive.scoreWeightSaturation, 0.0f, 4.0f);
    adaptive.scoreWeightPrior = clampFloat(adaptive.scoreWeightPrior, 0.0f, 4.0f);
    adaptive.scoreWeightNoise = clampFloat(adaptive.scoreWeightNoise, 0.0f, 4.0f);
    adaptive.minQualityScore = clampFloat(adaptive.minQualityScore, -2.0f, 2.0f);
    adaptive.minQualitySoftFloor = clampFloat(adaptive.minQualitySoftFloor, -2.0f, 2.0f);
    adaptive.minQualityRelaxMargin = clampFloat(adaptive.minQualityRelaxMargin, 0.0f, 2.0f);
    if (adaptive.minQualitySoftFloor > adaptive.minQualityScore) {
        adaptive.minQualitySoftFloor = adaptive.minQualityScore;
    }
    adaptive.motionHardRejectP90 = clampFloat(adaptive.motionHardRejectP90, 0.10f, 1.0f);
    adaptive.severeSaturationRatio = clampFloat(adaptive.severeSaturationRatio, 0.01f, 1.0f);
    adaptive.noiseSoftThreshold = clampFloat(adaptive.noiseSoftThreshold, 0.0f, 1.0f);
    adaptive.noiseHardReject = clampFloat(adaptive.noiseHardReject, 0.02f, 1.0f);
    if (adaptive.noiseHardReject < adaptive.noiseSoftThreshold + 0.02f) {
        adaptive.noiseHardReject = adaptive.noiseSoftThreshold + 0.02f;
    }
    return adaptive;
}

bool validateInput(const RunInput& input, std::string* errorMessage) {
    if (input.frames.empty()) {
        if (errorMessage != nullptr) {
            *errorMessage = "MFNRAlgo-lite requires at least one frame";
        }
        return false;
    }
    if (input.baseFrameIndex < 0 || input.baseFrameIndex >= static_cast<int>(input.frames.size())) {
        if (errorMessage != nullptr) {
            *errorMessage = "baseFrameIndex is out of range";
        }
        return false;
    }

    const int width = input.frames.front().raw.width;
    const int height = input.frames.front().raw.height;
    for (const FrameInput& frame : input.frames) {
        if (!frame.raw.isValid()) {
            if (errorMessage != nullptr) {
                *errorMessage = "MFNRAlgo-lite received an invalid frame";
            }
            return false;
        }
        if (frame.raw.width != width || frame.raw.height != height) {
            if (errorMessage != nullptr) {
                *errorMessage = "all MFNR input frames must have the same geometry";
            }
            return false;
        }
    }
    return true;
}

void logDecisionStats(const RunOutput& output) {
    int selectedCount = 0;
    int hardRejectedCount = 0;
    double confidenceSum = 0.0;
    double motionSum = 0.0;
    double noiseSum = 0.0;
    double scoreSum = 0.0;
    for (const FrameDecision& decision : output.platform.frameDecisions) {
        if (decision.hardRejected && !decision.isBase) {
            ++hardRejectedCount;
        }
        if (!decision.selected || decision.isBase) {
            continue;
        }
        ++selectedCount;
        confidenceSum += decision.confidence;
        motionSum += decision.motionRatio;
        noiseSum += decision.darkNoise;
        scoreSum += decision.score;
    }
    const double avgConfidence = (selectedCount > 0) ? (confidenceSum / selectedCount) : 0.0;
    const double avgMotion = (selectedCount > 0) ? (motionSum / selectedCount) : 0.0;
    const double avgNoise = (selectedCount > 0) ? (noiseSum / selectedCount) : 0.0;
    const double avgScore = (selectedCount > 0) ? (scoreSum / selectedCount) : 0.0;
    algoLogI("%s decision stats: selectedRefs=%d hardRejected=%d avgConfidence=%.4f avgMotionRatio=%.4f avgDarkNoise=%.4f avgScore=%.4f\n",
             kAlgoLogPrefix,
             selectedCount,
             hardRejectedCount,
             avgConfidence,
             avgMotion,
             avgNoise,
             avgScore);
}

}  // namespace

bool RawFrame::isValid() const {
    return width > 0 && height > 0 && stride >= width &&
           pixels.size() >= static_cast<size_t>(stride * height);
}

uint16_t RawFrame::getClamped(int x, int y) const {
    const int clampedX = clampInt(x, 0, std::max(0, width - 1));
    const int clampedY = clampInt(y, 0, std::max(0, height - 1));
    return pixels[clampedY * stride + clampedX];
}

void RawFrame::resize(int newWidth, int newHeight) {
    width = newWidth;
    height = newHeight;
    stride = newWidth;
    pixels.assign(static_cast<size_t>(stride * height), 0);
}

MFNRAlgo::MFNRAlgo() : MFNRAlgo(EngineConfig{}) {}

MFNRAlgo::MFNRAlgo(EngineConfig config) : mConfig(std::move(config)) {}

RunOutput MFNRAlgo::run(const RunInput& input) const {
    std::string validateError;
    if (!validateInput(input, &validateError)) {
        algoLogI("%s invalid input: %s\n", kAlgoLogPrefix, validateError.c_str());
        return RunOutput{};
    }

    RunOutput output;
    output.motionScorePerFrame.assign(input.frames.size(), 1.0f);
    output.alignments.resize(input.frames.size());
    output.platform.baseFrameIndex = input.baseFrameIndex;
    output.platform.requirePureRaw = mConfig.platform.requirePureRaw;
    output.platform.requireRrzo = mConfig.platform.requireRrzo;
    output.platform.frontDummy = mConfig.platform.frontDummy;
    output.platform.postDummy = mConfig.platform.postDummy;
    output.platform.nvramQueryIndex = mConfig.platform.nvramQueryIndex;
    output.platform.tuningIndexHint = mConfig.platform.tuningIndexHint;
    output.platform.mfbMode =
        mConfig.platform.forceMfbMfll ? MfbMode::Mfll : mConfig.platform.mfbMode;
    output.platform.frameDecisions.resize(input.frames.size());

    const bool algoEnabled = mConfig.platform.enableMFNRAlgo;

    bool debugPropertyOverride = false;
    bool debugPropertyValue = false;
    std::string debugPropertyRaw;
    const bool debugDumpEnabled = resolveBoolSwitch(
        mConfig.platform.enableDebugDump,
        mConfig.platform.enableDebugDumpProperty,
        mConfig.platform.debugDumpPropertyKey,
        &debugPropertyOverride,
        &debugPropertyValue,
        &debugPropertyRaw);

    if (debugDumpEnabled) {
        output.debugAlignedRaw.resize(input.frames.size());
    }

    algoLogI("%s start: frames=%zu base=%d enable=%d enableSource=config debugDump=%d debugProperty=%s targetFrameCount=%d finalMfbMode=%s requirePureRaw=%d requireRrzo=%d\n",
             kAlgoLogPrefix,
             input.frames.size(),
             input.baseFrameIndex,
             algoEnabled ? 1 : 0,
             debugDumpEnabled ? 1 : 0,
             debugPropertyRaw.empty() ? "<empty>" : debugPropertyRaw.c_str(),
             mConfig.platform.targetFrameCount,
             toMfbModeString(output.platform.mfbMode),
             output.platform.requirePureRaw ? 1 : 0,
             output.platform.requireRrzo ? 1 : 0);
    algoLogI("%s scoring config: w(conf/motion/blur/exp/sat/prior/noise)=%.3f/%.3f/%.3f/%.3f/%.3f/%.3f/%.3f "
             "motionTh=%.3f confFloor=%.3f minQ=%.3f softFloor=%.3f relax=%.3f "
             "hardMotionP90=%.3f severeSat=%.3f noiseSoft=%.3f noiseHard=%.3f dynTarget=%d\n",
             kAlgoLogPrefix,
             mConfig.motion.scoreWeightConfidence,
             mConfig.motion.scoreWeightMotion,
             mConfig.motion.scoreWeightBlur,
             mConfig.motion.scoreWeightExposureDiff,
             mConfig.motion.scoreWeightSaturation,
             mConfig.motion.scoreWeightPrior,
             mConfig.motion.scoreWeightNoise,
             mConfig.motion.motionThreshold,
             mConfig.motion.confidenceFloor,
             mConfig.motion.minQualityScore,
             mConfig.motion.minQualitySoftFloor,
             mConfig.motion.minQualityRelaxMargin,
             mConfig.motion.motionHardRejectP90,
             mConfig.motion.severeSaturationRatio,
             mConfig.motion.noiseSoftThreshold,
             mConfig.motion.noiseHardReject,
             mConfig.motion.enableDynamicTarget ? 1 : 0);

    if (!algoEnabled) {
        for (size_t i = 0; i < input.frames.size(); ++i) {
            FrameDecision bypassDecision;
            bypassDecision.frameIndex = static_cast<int>(i);
            bypassDecision.isBase = (static_cast<int>(i) == input.baseFrameIndex);
            output.platform.frameDecisions[i] = bypassDecision;
            output.alignments[i] = makeAlignmentResult(static_cast<int>(i), 0, 0, 0, 0.0f, false);
            if (!output.debugAlignedRaw.empty()) {
                output.debugAlignedRaw[i] = input.frames[i].raw;
            }
        }
        dumpDecisionReport(mConfig.platform, input, output, debugDumpEnabled, false);
        return output;
    }

    const RawFrame& baseFrame = input.frames[input.baseFrameIndex].raw;
    const FrameMetadata& baseMeta = input.frames[input.baseFrameIndex].meta;
    const Pyramid basePyramid = buildPyramid(baseFrame, mConfig.alignment.pyramidLevels);
    const float baseTextureEnergy = std::max(1.0f, computeTextureEnergy(
        baseFrame, std::max(1, mConfig.alignment.sampleStep)));
    const int textureSampleStep = std::max(1, mConfig.alignment.sampleStep);
    const float textureThreshold = std::max(8.0f, mConfig.motion.diffThreshold * 0.5f);
    const float baseTextureCoverage =
        computeTextureCoverage(baseFrame, textureSampleStep, textureThreshold);
    const float baseSaturationRatio = computeSaturationRatio(baseFrame, textureSampleStep);
    const float baseDarkNoise = computeDarkNoiseIndex(
        baseFrame,
        textureSampleStep,
        mConfig.motion.noiseDarkLumaRatio,
        mConfig.motion.noiseFlatGradientThreshold);

    struct CandidateRank {
        size_t index = 0;
        float score = -9999.0f;
    };
    std::vector<CandidateRank> rankCandidates;
    rankCandidates.reserve(input.frames.size());
    std::vector<size_t> candidateIndices;
    candidateIndices.reserve(input.frames.size());
    std::vector<float> sceneMotionP90List;
    sceneMotionP90List.reserve(input.frames.size());
    std::vector<float> priorRawPerFrame(input.frames.size(), 0.0f);
    long long candidatePyramidCostMs = 0;
    long long alignmentCostMs = 0;
    long long motionCostMs = 0;
    long long shiftCostMs = 0;
    long long metricCostMs = 0;

    for (size_t i = 0; i < input.frames.size(); ++i) {
        FrameDecision decision;
        decision.frameIndex = static_cast<int>(i);
        decision.isBase = (static_cast<int>(i) == input.baseFrameIndex);

        if (decision.isBase) {
            output.alignments[i] = makeAlignmentResult(static_cast<int>(i), 0, 0, 0, 1.0f, true);
            output.motionScorePerFrame[i] = 0.0f;
            decision.selected = true;
            decision.blendOrder = 0;
            decision.confidence = 1.0f;
            decision.motionRatio = 0.0f;
            decision.motionP75 = 0.0f;
            decision.motionP90 = 0.0f;
            decision.blurPenalty = 0.0f;
            decision.exposureDiff = 0.0f;
            decision.saturationRatio = baseSaturationRatio;
            decision.darkNoise = baseDarkNoise;
            decision.score = 1.0f;
            decision.scoreConfidence = 1.0f;
            decision.rejectReason = "base";
            if (!output.debugAlignedRaw.empty()) {
                output.debugAlignedRaw[i] = baseFrame;
            }
        } else {
            const auto framePyramidStart = std::chrono::steady_clock::now();
            const Pyramid framePyramid =
                buildPyramid(input.frames[i].raw, mConfig.alignment.pyramidLevels);
            candidatePyramidCostMs +=
                std::chrono::duration_cast<std::chrono::milliseconds>(
                    std::chrono::steady_clock::now() - framePyramidStart)
                    .count();
            const auto alignmentStart = std::chrono::steady_clock::now();
            const AlignmentResult alignment =
                estimateTranslation(basePyramid, framePyramid, static_cast<int>(i), mConfig.alignment);
            alignmentCostMs +=
                std::chrono::duration_cast<std::chrono::milliseconds>(
                    std::chrono::steady_clock::now() - alignmentStart)
                    .count();
            const auto motionStart = std::chrono::steady_clock::now();
            const MotionQuantileStats motionStats = computeMotionTileQuantilesWithShift(
                baseFrame,
                input.frames[i].raw,
                alignment.dx,
                alignment.dy,
                mConfig.motion.diffThreshold,
                std::max(1, mConfig.alignment.motionSampleStep),
                mConfig.motion.motionTileSize);
            motionCostMs +=
                std::chrono::duration_cast<std::chrono::milliseconds>(
                    std::chrono::steady_clock::now() - motionStart)
                    .count();
            const float motionRatio = clampFloat(
                0.55f * motionStats.p75 + 0.45f * motionStats.p90, 0.0f, 1.0f);
            const auto metricStart = std::chrono::steady_clock::now();
            const float textureCoverage =
                computeTextureCoverageShifted(input.frames[i].raw,
                                              alignment.dx,
                                              alignment.dy,
                                              textureSampleStep,
                                              textureThreshold);
            const float enhancedConfidence =
                computeEnhancedConfidence(alignment, textureCoverage, motionStats.p75,
                                          computeExposureDiff(baseMeta, input.frames[i].meta));
            const float alignedTextureEnergy =
                computeTextureEnergyShifted(input.frames[i].raw,
                                            alignment.dx,
                                            alignment.dy,
                                            textureSampleStep);
            const float blurPenalty = clampFloat(
                (baseTextureEnergy - alignedTextureEnergy) / baseTextureEnergy, 0.0f, 1.0f);
            const float exposureDiff = computeExposureDiff(baseMeta, input.frames[i].meta);
            const float saturationRatio =
                computeSaturationRatioShifted(input.frames[i].raw,
                                              alignment.dx,
                                              alignment.dy,
                                              textureSampleStep);
            const float darkNoise = computeDarkNoiseIndexShifted(
                input.frames[i].raw,
                alignment.dx,
                alignment.dy,
                textureSampleStep,
                mConfig.motion.noiseDarkLumaRatio,
                mConfig.motion.noiseFlatGradientThreshold);
            const float priorRaw = computePriorRawScore(
                baseMeta, input.frames[i].meta, static_cast<int>(input.frames.size()));
            priorRawPerFrame[i] = priorRaw;
            metricCostMs +=
                std::chrono::duration_cast<std::chrono::milliseconds>(
                    std::chrono::steady_clock::now() - metricStart)
                    .count();

            output.alignments[i] = alignment;
            output.motionScorePerFrame[i] = motionRatio;

            decision.dx = alignment.dx;
            decision.dy = alignment.dy;
            decision.confidence = enhancedConfidence;
            decision.motionRatio = motionRatio;
            decision.motionP75 = motionStats.p75;
            decision.motionP90 = motionStats.p90;
            decision.blurPenalty = blurPenalty;
            decision.exposureDiff = exposureDiff;
            decision.saturationRatio = saturationRatio;
            decision.darkNoise = darkNoise;
            decision.score = 0.0f;
            decision.scoreConfidence = 0.0f;
            decision.scoreMotion = 0.0f;
            decision.scoreBlur = 0.0f;
            decision.scoreExposure = 0.0f;
            decision.scoreSaturation = 0.0f;
            decision.scorePrior = 0.0f;
            decision.scoreNoise = 0.0f;
            decision.selected = false;

            if (!alignment.valid) {
                decision.hardRejected = true;
                decision.rejectReason = "align_invalid";
            } else {
                decision.hardRejected = false;
                decision.rejectReason = "candidate";
                sceneMotionP90List.push_back(motionStats.p90);
                candidateIndices.push_back(i);
            }

            if (!output.debugAlignedRaw.empty()) {
                const auto shiftStart = std::chrono::steady_clock::now();
                const RawFrame alignedFrame =
                    shiftFrame(input.frames[i].raw, alignment.dx, alignment.dy);
                shiftCostMs +=
                    std::chrono::duration_cast<std::chrono::milliseconds>(
                        std::chrono::steady_clock::now() - shiftStart)
                        .count();
                output.debugAlignedRaw[i] = alignedFrame;
            }
        }

        output.platform.frameDecisions[i] = decision;
    }
    const float sceneMotionP90 =
        sceneMotionP90List.empty() ? 0.0f : safeQuantile(sceneMotionP90List, 0.90f);
    const bool lowLightScene =
        (baseMeta.iso >= mConfig.motion.dynamicLowLightIso) ||
        (baseMeta.exposureNs >= mConfig.motion.dynamicLowLightExposureNs);
    const int64_t highNoiseIsoGate = std::max<int64_t>(
        1, static_cast<int64_t>(mConfig.motion.dynamicLowLightIso) * 2);
    const int64_t highNoiseExposureGate = std::max<int64_t>(
        1, static_cast<int64_t>(mConfig.motion.dynamicLowLightExposureNs) * 2);
    const bool highNoiseScene =
        (static_cast<int64_t>(baseMeta.iso) >= highNoiseIsoGate) ||
        (static_cast<int64_t>(baseMeta.exposureNs) >= highNoiseExposureGate);
    const bool highMotionScene =
        sceneMotionP90 >= mConfig.motion.dynamicHighMotionP90;
    const bool veryHighMotionScene =
        sceneMotionP90 >= mConfig.motion.dynamicVeryHighMotionP90;
    const bool allowAggressiveRescue =
        mConfig.motion.enableAggressiveRescue &&
        (highNoiseScene || highMotionScene) && !veryHighMotionScene;
    AdaptiveSceneConfig adaptive = buildAdaptiveSceneConfig(
        mConfig.motion, baseMeta, sceneMotionP90, baseTextureCoverage, baseSaturationRatio);
    if (!mConfig.motion.enableDynamicTarget) {
        adaptive.scoreWeightConfidence = mConfig.motion.scoreWeightConfidence;
        adaptive.scoreWeightMotion = mConfig.motion.scoreWeightMotion;
        adaptive.scoreWeightBlur = mConfig.motion.scoreWeightBlur;
        adaptive.scoreWeightExposure = mConfig.motion.scoreWeightExposureDiff;
        adaptive.scoreWeightSaturation = mConfig.motion.scoreWeightSaturation;
        adaptive.scoreWeightPrior = mConfig.motion.scoreWeightPrior;
        adaptive.scoreWeightNoise = mConfig.motion.scoreWeightNoise;
        adaptive.minQualityScore = mConfig.motion.minQualityScore;
        adaptive.minQualitySoftFloor = mConfig.motion.minQualitySoftFloor;
        adaptive.minQualityRelaxMargin = mConfig.motion.minQualityRelaxMargin;
        adaptive.motionHardRejectP90 = mConfig.motion.motionHardRejectP90;
        adaptive.severeSaturationRatio = mConfig.motion.severeSaturationRatio;
        adaptive.noiseSoftThreshold = mConfig.motion.noiseSoftThreshold;
        adaptive.noiseHardReject = mConfig.motion.noiseHardReject;
        adaptive.profile = "global_constant";
    }
    algoLogI(
        "%s adaptive scene: profile=%s lowLight=%d sceneMotionP90=%.4f baseTextureCoverage=%.4f "
        "baseSaturation=%.4f baseDarkNoise=%.4f highNoise=%d highMotion=%d rescue=%d "
        "w(conf/motion/blur/exp/sat/prior/noise)=%.3f/%.3f/%.3f/%.3f/%.3f/%.3f/%.3f "
        "minQ=%.3f softFloor=%.3f relax=%.3f hardMotionP90=%.3f severeSat=%.3f "
        "noiseSoft=%.3f noiseHard=%.3f\n",
        kAlgoLogPrefix, adaptive.profile, lowLightScene ? 1 : 0, sceneMotionP90,
        baseTextureCoverage, baseSaturationRatio, baseDarkNoise, highNoiseScene ? 1 : 0,
        highMotionScene ? 1 : 0, allowAggressiveRescue ? 1 : 0,
        adaptive.scoreWeightConfidence,
        adaptive.scoreWeightMotion, adaptive.scoreWeightBlur, adaptive.scoreWeightExposure,
        adaptive.scoreWeightSaturation, adaptive.scoreWeightPrior, adaptive.scoreWeightNoise,
        adaptive.minQualityScore,
        adaptive.minQualitySoftFloor, adaptive.minQualityRelaxMargin,
        adaptive.motionHardRejectP90, adaptive.severeSaturationRatio,
        adaptive.noiseSoftThreshold, adaptive.noiseHardReject);

    for (size_t j = 0; j < candidateIndices.size(); ++j) {
        const size_t i = candidateIndices[j];
        FrameDecision& decision = output.platform.frameDecisions[i];
        if (decision.saturationRatio >= adaptive.severeSaturationRatio) {
            decision.hardRejected = true;
            decision.rejectReason = "saturation_severe";
        } else if (decision.motionP90 >= adaptive.motionHardRejectP90) {
            decision.hardRejected = true;
            decision.rejectReason = "motion_extreme";
        } else if ((lowLightScene || highNoiseScene) &&
                   decision.darkNoise >= adaptive.noiseHardReject) {
            const float noiseOvershoot = decision.darkNoise - adaptive.noiseHardReject;
            const bool allowLowLightNoiseSoftCandidate =
                lowLightScene &&
                !veryHighMotionScene &&
                decision.confidence >= std::max(0.16f, mConfig.motion.confidenceFloor * 1.6f) &&
                decision.motionP90 <= std::min(0.44f, adaptive.motionHardRejectP90 * 0.72f) &&
                noiseOvershoot <= 0.065f;
            if (allowLowLightNoiseSoftCandidate) {
                decision.hardRejected = false;
                decision.rejectReason = "noise_soft_candidate";
            } else {
                decision.hardRejected = true;
                decision.rejectReason = "noise_extreme";
            }
        } else {
            decision.hardRejected = false;
            decision.rejectReason = "candidate";
        }

        const float scoreConfidence = adaptive.scoreWeightConfidence * decision.confidence;
        const float scoreMotion = adaptive.scoreWeightMotion * decision.motionRatio;
        const float scoreBlur = adaptive.scoreWeightBlur * decision.blurPenalty;
        const float scoreExposure = adaptive.scoreWeightExposure * decision.exposureDiff;
        const float scoreSaturation = adaptive.scoreWeightSaturation * decision.saturationRatio;
        const float scorePrior = adaptive.scoreWeightPrior * priorRawPerFrame[i];
        const float noiseExcess = std::max(0.0f, decision.darkNoise - adaptive.noiseSoftThreshold);
        const float scoreNoise = adaptive.scoreWeightNoise * noiseExcess;
        float gatePenalty = 0.0f;
        if (decision.confidence < mConfig.motion.confidenceFloor) {
            gatePenalty += adaptive.scoreWeightConfidence *
                           (mConfig.motion.confidenceFloor - decision.confidence);
        }
        if (decision.motionRatio > mConfig.motion.motionThreshold) {
            gatePenalty += adaptive.scoreWeightMotion *
                           (decision.motionRatio - mConfig.motion.motionThreshold);
        }
        const float score = scoreConfidence - scoreMotion - scoreBlur -
                            scoreExposure - scoreSaturation + scorePrior - scoreNoise -
                            gatePenalty;
        decision.score = score;
        decision.scoreConfidence = scoreConfidence;
        decision.scoreMotion = scoreMotion;
        decision.scoreBlur = scoreBlur;
        decision.scoreExposure = scoreExposure;
        decision.scoreSaturation = scoreSaturation;
        decision.scorePrior = scorePrior;
        decision.scoreNoise = scoreNoise;
        if (!decision.hardRejected) {
            rankCandidates.push_back({i, score});
        }
    }

    int effectiveTargetCount = std::min(
        std::max(1, mConfig.platform.targetFrameCount),
        static_cast<int>(input.frames.size()));
    if (mConfig.motion.enableDynamicTarget && !sceneMotionP90List.empty()) {
        int dynamicTarget = effectiveTargetCount;
        if (sceneMotionP90 >= mConfig.motion.dynamicVeryHighMotionP90) {
            dynamicTarget = mConfig.motion.dynamicVeryHighMotionTarget;
        } else if (sceneMotionP90 >= mConfig.motion.dynamicHighMotionP90) {
            dynamicTarget = mConfig.motion.dynamicHighMotionTarget;
        } else if (lowLightScene) {
            dynamicTarget = mConfig.motion.dynamicNightTargetMax;
        }
        if (lowLightScene && sceneMotionP90 < mConfig.motion.dynamicHighMotionP90) {
            dynamicTarget = std::max(dynamicTarget, mConfig.motion.dynamicNightTargetMin);
        }
        effectiveTargetCount = std::max(1, std::min(
            static_cast<int>(input.frames.size()), dynamicTarget));
        algoLogI(
            "%s dynamic target: lowLight=%d sceneMotionP90=%.4f baseTarget=%d effectiveTarget=%d\n",
            kAlgoLogPrefix, lowLightScene ? 1 : 0, sceneMotionP90,
            mConfig.platform.targetFrameCount, effectiveTargetCount);
    }

    std::sort(rankCandidates.begin(), rankCandidates.end(),
              [](const CandidateRank& lhs, const CandidateRank& rhs) {
                  if (lhs.score != rhs.score) {
                      return lhs.score > rhs.score;
                  }
                  return lhs.index < rhs.index;
              });

    const int refTargetCount = std::max(0, effectiveTargetCount - 1);
    const float relaxedScoreFloor = std::max(
        adaptive.minQualitySoftFloor,
        adaptive.minQualityScore - adaptive.minQualityRelaxMargin);
    float adaptiveSoftFloor = relaxedScoreFloor;
    if (!rankCandidates.empty()) {
        const size_t anchorIndex = std::min(
            rankCandidates.size() - 1,
            static_cast<size_t>(std::max(0, refTargetCount - 1)));
        adaptiveSoftFloor = std::max(
            relaxedScoreFloor,
            std::min(adaptive.minQualityScore,
                     rankCandidates[anchorIndex].score - 0.02f));
    }

    int selectedRefCount = 0;
    for (size_t i = 0; i < rankCandidates.size(); ++i) {
        if (selectedRefCount >= refTargetCount) {
            break;
        }
        FrameDecision& decision = output.platform.frameDecisions[rankCandidates[i].index];
        if (decision.hardRejected) {
            continue;
        }
        if (decision.score < adaptive.minQualityScore) {
            decision.rejectReason = "score_below_floor";
            continue;
        }
        decision.selected = true;
        decision.rejectReason = "selected_topk";
        ++selectedRefCount;
    }

    if (selectedRefCount < refTargetCount) {
        for (size_t i = 0; i < rankCandidates.size(); ++i) {
            if (selectedRefCount >= refTargetCount) {
                break;
            }
            FrameDecision& decision = output.platform.frameDecisions[rankCandidates[i].index];
            if (decision.selected || decision.hardRejected) {
                continue;
            }
            if (decision.score < adaptiveSoftFloor) {
                continue;
            }
            decision.selected = true;
            decision.rejectReason = "selected_softfill";
            ++selectedRefCount;
        }
    }

    if (lowLightScene && !veryHighMotionScene && selectedRefCount < refTargetCount) {
        struct RescueCandidateRank {
            size_t index = 0;
            float score = -9999.0f;
            float noiseOvershoot = 0.0f;
            float motionP90 = 1.0f;
        };

        const int lowLightRescueTarget = std::min(
            refTargetCount,
            std::max(2, mConfig.motion.dynamicHighMotionTarget));
        const float rescueConfidenceFloor = std::max(
            0.12f, mConfig.motion.confidenceFloor * 1.5f);
        const float rescueMotionP90Cap = std::min(
            0.46f, adaptive.motionHardRejectP90 + 0.06f);
        const float rescueNoiseCap = adaptive.noiseHardReject +
                                     (highNoiseScene ? 0.09f : 0.07f);
        const float rescueScoreFloor = std::max(
            -1.00f,
            adaptive.minQualitySoftFloor -
                std::max(0.18f, adaptive.minQualityRelaxMargin * 0.90f));

        std::vector<RescueCandidateRank> lowLightRescueRanks;
        lowLightRescueRanks.reserve(candidateIndices.size());
        for (size_t k = 0; k < candidateIndices.size(); ++k) {
            const size_t index = candidateIndices[k];
            FrameDecision& decision = output.platform.frameDecisions[index];
            if (decision.selected) {
                continue;
            }
            if (decision.saturationRatio >= adaptive.severeSaturationRatio) {
                continue;
            }
            if (decision.confidence < rescueConfidenceFloor) {
                continue;
            }
            if (decision.motionP90 > rescueMotionP90Cap) {
                continue;
            }
            if (decision.darkNoise > rescueNoiseCap) {
                continue;
            }
            if (decision.score < rescueScoreFloor) {
                continue;
            }
            lowLightRescueRanks.push_back({
                index,
                decision.score,
                std::max(0.0f, decision.darkNoise - adaptive.noiseHardReject),
                decision.motionP90,
            });
        }

        std::sort(lowLightRescueRanks.begin(), lowLightRescueRanks.end(),
                  [](const RescueCandidateRank& lhs, const RescueCandidateRank& rhs) {
                      if (lhs.score != rhs.score) {
                          return lhs.score > rhs.score;
                      }
                      if (lhs.noiseOvershoot != rhs.noiseOvershoot) {
                          return lhs.noiseOvershoot < rhs.noiseOvershoot;
                      }
                      if (lhs.motionP90 != rhs.motionP90) {
                          return lhs.motionP90 < rhs.motionP90;
                      }
                      return lhs.index < rhs.index;
                  });

        for (size_t k = 0; k < lowLightRescueRanks.size(); ++k) {
            if (selectedRefCount >= lowLightRescueTarget ||
                selectedRefCount >= refTargetCount) {
                break;
            }
            FrameDecision& decision =
                output.platform.frameDecisions[lowLightRescueRanks[k].index];
            if (decision.selected) {
                continue;
            }
            decision.selected = true;
            decision.hardRejected = false;
            decision.rejectReason = "selected_lowlight_rescue";
            ++selectedRefCount;
        }

        algoLogI("%s lowLight rescue selection: enabled=%d confFloor=%.4f motionP90Cap=%.4f "
                 "noiseCap=%.4f rescueFloor=%.4f selectedRef=%d rescueTarget=%d targetRef=%d "
                 "candidateCount=%zu\n",
                 kAlgoLogPrefix,
                 lowLightScene ? 1 : 0,
                 rescueConfidenceFloor,
                 rescueMotionP90Cap,
                 rescueNoiseCap,
                 rescueScoreFloor,
                 selectedRefCount,
                 lowLightRescueTarget,
                 refTargetCount,
                 lowLightRescueRanks.size());
    }

    if (allowAggressiveRescue &&
        selectedRefCount == 0 &&
        refTargetCount > 0 &&
        !rankCandidates.empty()) {
        const float rescueConfidenceFloor = std::max(
            0.05f, mConfig.motion.confidenceFloor * 0.75f);
        const float rescueMotionP90Cap = std::min(
            0.88f, adaptive.motionHardRejectP90 + 0.03f);
        const float rescueFloor = std::max(
            adaptive.minQualitySoftFloor,
            adaptiveSoftFloor -
                std::max(0.06f, adaptive.minQualityRelaxMargin * 0.35f));
        for (size_t i = 0; i < rankCandidates.size(); ++i) {
            if (selectedRefCount >= refTargetCount) {
                break;
            }
            FrameDecision& decision = output.platform.frameDecisions[rankCandidates[i].index];
            if (decision.selected || decision.hardRejected) {
                continue;
            }
            if (decision.confidence < rescueConfidenceFloor) {
                continue;
            }
            if (decision.motionP90 > rescueMotionP90Cap) {
                continue;
            }
            if (decision.score < rescueFloor) {
                continue;
            }
            decision.selected = true;
            decision.rejectReason = "selected_rescue_relaxed";
            ++selectedRefCount;
        }

        algoLogI("%s rescue selection: enabled=%d confFloor=%.4f motionP90Cap=%.4f "
                 "rescueFloor=%.4f selectedRef=%d targetRef=%d\n",
                 kAlgoLogPrefix,
                 allowAggressiveRescue ? 1 : 0,
                 rescueConfidenceFloor,
                 rescueMotionP90Cap,
                 rescueFloor,
                 selectedRefCount,
                 refTargetCount);
    }

    algoLogI("%s selection floor: hardFloor=%.4f relaxedFloor=%.4f adaptiveSoftFloor=%.4f "
             "selectedRef=%d targetRef=%d\n",
             kAlgoLogPrefix,
             adaptive.minQualityScore,
             relaxedScoreFloor,
             adaptiveSoftFloor,
             selectedRefCount,
             refTargetCount);

    int selectedFrameCount = 0;
    int blendOrder = 1;
    for (FrameDecision& decision : output.platform.frameDecisions) {
        if (!decision.selected) {
            decision.blendOrder = -1;
            continue;
        }
        if (!decision.isBase) {
            decision.blendOrder = blendOrder++;
        }
        ++selectedFrameCount;
    }
    output.platform.selectedFrameCount = selectedFrameCount;

    logDecisionStats(output);
    algoLogI("%s perf: candidatePyramidMs=%lld alignmentMs=%lld motionMs=%lld "
             "shiftMs=%lld metricMs=%lld selected=%d/%zu\n",
             kAlgoLogPrefix,
             candidatePyramidCostMs,
             alignmentCostMs,
             motionCostMs,
             shiftCostMs,
             metricCostMs,
             output.platform.selectedFrameCount,
             input.frames.size());
    dumpDecisionReport(mConfig.platform, input, output, debugDumpEnabled, true);
    return output;
}

}  // namespace coupled
}  // namespace mfnr
