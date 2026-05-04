/*
 * Copyright (C) 2021 MediaTek Inc.
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *      http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

#ifndef HW_CAMSYS_PIPE_MGR_ISP7SP_INCLUDE_INTERNAL_MTKCAM_CORE_HW_CAMSYS_PIPE_MGR_ISP7SP_PIPELINEDEPLOYMENT_H_
#define HW_CAMSYS_PIPE_MGR_ISP7SP_INCLUDE_INTERNAL_MTKCAM_CORE_HW_CAMSYS_PIPE_MGR_ISP7SP_PIPELINEDEPLOYMENT_H_

#include <mtk_cam-meta.h>
#include <mtkcam-core/hw/camsys/pipe_mgr/isp7/IPipelineDeployment.h>
#include <video/mtk_camera-v4l2-controls-7sp.h>

#include <memory>
#include <utility>
#include <vector>

namespace NSCam {
namespace camsys {
namespace pipemgr {
namespace isp7 {

class PipelineDeployment final
    : public std::enable_shared_from_this<PipelineDeployment>,
      public virtual IPipelineDeployment {
 public:
  PipelineDeployment() = default;
  ~PipelineDeployment() = default;

  uint32_t getUid() const override;
  int32_t getM2mId() const override;
  uint32_t getSensorId() const override;

  ChannelId getChannelId() const override;
  SensorInfo& getSensorInfo() override;
  SensorInfo& getSourceSensorInfo() override;
  std::vector<StreamInfo>& getStreamInfo() override;
  EngineType getEngineType() const override;
  std::pair<uint8_t, uint8_t> getRawNum() const override;
  uint8_t getRawUsedNum() const override;
  int getBinSwitch() const override;
  uint32_t getFrzRatio() const override;
  PDEInfo& getPDEUsage() override;
  uint32_t getM2mFps() const override;
  RawResourceV2 getRawResourceV2() const override;
  ResourceStrategy getResourceStrategy() const override;
  PixelMode getPixelMode() const override;
  uint64_t getBufferedPixelRate() const override;
  uint32_t getPipelineSchema() const override;
  uint64_t getKernelWorkingBufferSize() const override;
  DynamicMetaParams& getDynamicMetaParams() override;

  void setSensor(const SensorInfo& info) override;
  void setSourceSensor(const SensorInfo& info) override;
  void setChannelId(ChannelId channelId) override;
  void setStream(const std::vector<StreamInfo>& info) override;
  void setEngine(EngineType type) override;
  void setRawNum(uint8_t min = 0, uint8_t max = 0) override;
  void setBinSwitch(int sw) override;
  void setFrzRatio(uint32_t ratio) override;
  void setPDEUsage(PDEInfo pdeInfo) override;
  void setM2mFps(uint32_t fps) override;

  void setM2mId(int32_t mid);
  void setUid(uint32_t uid);
  void setResourceStrategy(const ResourceStrategy policy) override;
  void setPixelMode(PixelMode mode) override;
  void setBufferedPixelRate(const uint64_t rate) override;
  void setPipelineSchema(uint32_t schema) override;
  void setRawResourceV2(const RawResourceV2& resource) override;
  void setKernelWorkingBufferSize(const uint64_t size) override;
  void setDynamicMetaParams(const DynamicMetaParams& params) override;

  bool isKeep() override;
  void keep() override;

  std::shared_ptr<PipelineDeployment> dyna_cast() override;

  void dump() override;

 private:
  friend class PipeMgr;

  uint32_t uniqueId_{0};
  int32_t m2mId_{-1};
  uint32_t sensorId_{NO_SENSOR};
  ChannelId channelId_{CHANNEL_ID_UNKNOWN};
  std::vector<StreamInfo> streamInfo_;
  uint32_t pipelineSchema_{ SENSOR_RAW_PIPELINE };
  EngineType engineType_{RAW};  // bit shift mask
  SensorInfo sensorInfo_;
  SensorInfo sourceSensorInfo_;  // RawPipe source sensor
  PDEInfo pdeInfo_;
  int binSwitch_{BIN_AUTO};
  bool keepNoConfig_{false};
  uint32_t m2mFps_{30};
  uint64_t kernelWorkingBufferSize_{0};
  DynamicMetaParams dynamicMetaParams_ = {};
  RawResourceV2 rawResourceV2_ {
    { MWFormat::MTK_CAM_SCEN_NORMAL, {}, {} },
    static_cast<int32_t>(MTK_CAM_UAPI_MAX_CORE_NUM) == 3 ?
      (HardwareRaw::RAW_A | HardwareRaw::RAW_B | HardwareRaw::RAW_C)
      : static_cast<int32_t>(MTK_CAM_UAPI_MAX_CORE_NUM) == 2 ?
        (HardwareRaw::RAW_A | HardwareRaw::RAW_B)
        : HardwareRaw::RAW_A,
    HARDWARE_RAW_NONE,
    HARDWARE_RAW_MAX_NUM_DEFAULT,
    BinSwitch::BIN_AUTO,
    PixelMode::ONE,
    0,
    HARDWARE_MODE_DEFAULT,
    0,
    MTK_CAM_RESOURCE_DEFAULT,
    MTK_CAM_RESOURCE_DEFAULT,
    0,
  };
};  // class PipelineDeployment

}  // namespace isp7
}  // namespace pipemgr
}  // namespace camsys
}  // namespace NSCam

#endif  // HW_CAMSYS_PIPE_MGR_ISP7SP_INCLUDE_INTERNAL_MTKCAM_CORE_HW_CAMSYS_PIPE_MGR_ISP7SP_PIPELINEDEPLOYMENT_H_
