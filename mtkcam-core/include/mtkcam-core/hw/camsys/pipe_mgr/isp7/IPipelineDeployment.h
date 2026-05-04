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

#ifndef INCLUDE_MTKCAM_CORE_HW_CAMSYS_PIPE_MGR_ISP7_IPIPELINEDEPLOYMENT_H_
#define INCLUDE_MTKCAM_CORE_HW_CAMSYS_PIPE_MGR_ISP7_IPIPELINEDEPLOYMENT_H_

#include <mtkcam-core/hw/camsys/pipe_mgr/isp7/PipeConfig.h>

#include <memory>
#include <utility>
#include <vector>

namespace NSCam {
namespace camsys {
namespace pipemgr {
namespace isp7 {

class PipelineDeployment;

class IPipelineDeployment {
 public:
  virtual ~IPipelineDeployment() = default;

  virtual uint32_t getUid() const = 0;
  virtual int32_t getM2mId() const = 0;
  virtual uint32_t getSensorId() const = 0;
  virtual ChannelId getChannelId(void) const = 0;
  virtual SensorInfo& getSensorInfo() = 0;
  virtual SensorInfo& getSourceSensorInfo() = 0;
  virtual std::vector<StreamInfo>& getStreamInfo() = 0;
  virtual EngineType getEngineType() const = 0;
  // @deprecated since ISP7S
  virtual std::pair<uint8_t, uint8_t> getRawNum() const = 0;
  // @deprecated since ISP7S
  virtual uint8_t getRawUsedNum() const = 0;
  virtual int getBinSwitch() const = 0;
  // @deprecated since ISP7
  virtual uint32_t getFrzRatio() const = 0;
  virtual PDEInfo& getPDEUsage() = 0;
  virtual uint32_t getM2mFps() const = 0;
  virtual RawResourceV2 getRawResourceV2() const = 0;
  /**
   * Retrieve current resource strategy of the pipeline deployment
   *
   * @return the current resource strategy
   * @since ISP7
   * @deprecated since ISP7S
   */
  virtual ResourceStrategy getResourceStrategy() const = 0;
  /**
   * Retrieve current pixel mode of the pipeline deployment
   *
   * @return current pixel mode
   * @since ISP7
   */
  virtual PixelMode getPixelMode() const = 0;
  /**
   * Retrieve current buffered pixel rate of the pipeline deployment
   *
   * @return current buffered pixel rate
   * @since ISP7
   * @deprecated since ISP7S
   */
  virtual uint64_t getBufferedPixelRate() const = 0;
  virtual uint32_t getPipelineSchema() const = 0;
  virtual uint64_t getKernelWorkingBufferSize() const = 0;
  virtual DynamicMetaParams& getDynamicMetaParams() = 0;

  virtual void setSensor(const SensorInfo& info) = 0;
  virtual void setSourceSensor(const SensorInfo& info) = 0;
  virtual void setChannelId(ChannelId channelId) = 0;
  virtual void setStream(const std::vector<StreamInfo>& info) = 0;
  virtual void setEngine(EngineType type) = 0;
  // @deprecated since ISP7S
  virtual void setRawNum(uint8_t min, uint8_t max) = 0;
  virtual void setBinSwitch(int sw) = 0;
  // @deprecated since ISP7S
  virtual void setFrzRatio(uint32_t ratio) = 0;
  virtual void setPDEUsage(PDEInfo pdeInfo) = 0;
  virtual void setM2mFps(uint32_t fps) = 0;
  /**
   * Setup the resource strategy of this pipeline deployment (optional)
   *
   * @note The default stragety is RESOURCE_STRATEGY_QRP.
   * @param[in] strategy: resource strategy
   * @since ISP7
   * @deprecated since ISP7S
   */
  virtual void setResourceStrategy(const ResourceStrategy policy) = 0;
  /**
   * Setup the pixel mode of this pipeline deployment (optional)
   * NOTE: The default pixel mode is PixelMode::ONE.
   *
   * @param[in] mode: pixel mode
   * @since ISP7
   */
  virtual void setPixelMode(PixelMode mode) = 0;
  /**
   * Setup the buffered pixel rate of this pipeline deployment (optional)
   * NOTE: The default buffered pixel rate is 0.
   *
   * @param[in] mode: buffered pixel rate
   * @since ISP7
   * @deprecated since ISP7S
   */
  virtual void setBufferedPixelRate(const uint64_t rate) = 0;
  virtual void setPipelineSchema(uint32_t schema) = 0;
  /**
   * Setup camsys's kernel driver mainstream working buffer to the pipeline
   * deployment (must for RAW switch case)
   *
   * NOTE: The size from IPipeMgr::tryBuild() MUST be set explicitly for
   * IPipeMgr::configure() from the user to reflect
   * the largest mainstream working buffer size of all imagers.
   *
   * @param[in] size: the mainstream working buffer size
   * @since ISP7
   */
  virtual void setRawResourceV2(const RawResourceV2& resource) = 0;
  virtual void setKernelWorkingBufferSize(const uint64_t size) = 0;
  virtual void setDynamicMetaParams(const DynamicMetaParams& params) = 0;

  virtual bool isKeep() = 0;
  virtual void keep() = 0;

  virtual std::shared_ptr<PipelineDeployment> dyna_cast() = 0;

  virtual void dump() = 0;
};  // class IPipelineDeployment

}  // namespace isp7
}  // namespace pipemgr
}  // namespace camsys
}  // namespace NSCam

#endif  // INCLUDE_MTKCAM_CORE_HW_CAMSYS_PIPE_MGR_ISP7_IPIPELINEDEPLOYMENT_H_
