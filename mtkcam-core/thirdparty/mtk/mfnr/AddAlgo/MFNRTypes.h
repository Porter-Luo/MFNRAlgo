#pragma once

#include <array>
#include <cstdint>
#include <vector>

namespace mfnr {
namespace coupled {

enum class BayerPattern : int32_t {
    Unknown = 0,
    RGGB = 1,
    GRBG = 2,
    GBRG = 3,
    BGGR = 4,
};

enum class MetadataSource : int32_t {
    None = 0,
    Dynamic = 1,
    Hal = 2,
    App = 3,
    AePerframe = 4,
    Static = 5,
    AwbPerframe = 6,
    Property = 7,
    ShotInfo = 8,
};

struct RawFrame {
    int width = 0;
    int height = 0;
    int stride = 0;
    std::vector<uint16_t> pixels;

    bool isValid() const;
    uint16_t getClamped(int x, int y) const;
    void resize(int newWidth, int newHeight);
};

struct FrameMetadata {
    bool hasAppMetadataHandle = false;
    bool hasHalMetadataHandle = false;
    bool hasDynamicMetadataHandle = false;
    bool hasAppMetadata = false;
    bool hasHalMetadata = false;
    bool hasDynamicMetadata = false;
    bool hasAePerframeResult = false;
    bool aePerframeParsed = false;
    int32_t aePerframeResultSize = 0;
    int32_t aePerframeIso = 0;
    int64_t aePerframeExposureUs = 0;
    int64_t timestampNs = 0;
    MetadataSource timestampSource = MetadataSource::None;
    int32_t iso = 0;
    MetadataSource isoSource = MetadataSource::None;
    int32_t exposureNs = 0;
    MetadataSource exposureSource = MetadataSource::None;
    int32_t sensorMode = 0;
    MetadataSource sensorModeSource = MetadataSource::None;
    bool flashOn = false;
    std::array<float, 4> blackLevel = {0.f, 0.f, 0.f, 0.f};
    MetadataSource blackLevelSource = MetadataSource::None;
    std::array<float, 4> whiteBalanceGain = {1.f, 1.f, 1.f, 1.f};
    MetadataSource whiteBalanceGainSource = MetadataSource::None;
    int32_t bssRank = -1;
    bool aeStable = false;
    bool afStable = false;
    bool eisStable = false;
    float gyroMotion = -1.0f;
    int32_t bayerPattern = static_cast<int32_t>(BayerPattern::Unknown);
    MetadataSource bayerPatternSource = MetadataSource::None;
};

struct FrameInput {
    RawFrame raw;
    FrameMetadata meta;
};

}  // namespace coupled
}  // namespace mfnr
