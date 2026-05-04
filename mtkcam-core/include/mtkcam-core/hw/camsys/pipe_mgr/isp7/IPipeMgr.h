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

#ifndef INCLUDE_MTKCAM_CORE_HW_CAMSYS_PIPE_MGR_ISP7_IPIPEMGR_H_
#define INCLUDE_MTKCAM_CORE_HW_CAMSYS_PIPE_MGR_ISP7_IPIPEMGR_H_

#include <mtkcam-core/hw/camsys/pipe_mgr/isp7/Error.h>
#include <mtkcam-core/hw/camsys/pipe_mgr/isp7/ICamsysDeployment.h>
#include <mtkcam-core/hw/camsys/pipe_mgr/isp7/IPipelineDeployment.h>
#include <mtkcam-core/hw/camsys/pipe_mgr/isp7/IPipeStream.h>
#include <mtkcam-core/hw/camsys/pipe_mgr/isp7/IRequestLicense.h>
#include <mtkcam-core/hw/camsys/pipe_mgr/isp7/ISensorPipe.h>
#include <mtkcam-core/hw/camsys/pipe_mgr/isp7/IRawPipe.h>
#include <mtkcam-core/hw/camsys/pipe_mgr/isp7/IRequestLicenseOperator.h>
#include <mtkcam-core/hw/camsys/pipe_mgr/isp7/PipeConfig.h>

#include <mtkcam-interfaces/hw/camsys/pipe_mgr/PipeMgrDefs.h>
#include <mtkcam-interfaces/hw/camsys/pipe_mgr/ChannelId.h>

#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <tuple>
#include <vector>

namespace NSCam {
namespace camsys {
namespace pipemgr {
namespace isp7 {

/* Interfaces */
class IPipeCapability {
 public:
  virtual ~IPipeCapability() = default;
  virtual std::vector<uint32_t> queryFormat(NodeId nodeId) = 0;
  virtual uint32_t queryMaxWidth(NodeId nodeId, uint32_t imageFormat) = 0;
  virtual uint8_t queryMaxRawNum() = 0;

  /**
   * @param[in] nodeId: statistic DMA node
   * @param[in] imageFormat: specific image format to query (since ISP7s)
   *   NOTE: only the following image formats are supported per node
   *   1. NODE_ID_META_STATS_CFG (meta setting)
   *      eImgFmt_HW_META_CFG (Bayer)
   *      eImgFmt_HW_META_CFG_RGBW (RGBW)
   *   2. NODE_ID_META_STATS_0 (AA statistics)
   *      eImgFmt_HW_STT_0 (Bayer)
   *      eImgFmt_HW_STT_0_RGBW (RGBW)
   *   3. NODE_ID_META_STATS_1 (AF statistics)
   *      eImgFmt_HW_STT_1 (Bayer)
   *      eImgFmt_HW_STT_1_RGBW (RGBW)
   *   4. eImgFmt_IMPLEMENTATION_DEFINED is the default image format
   *      which means that the CAMSYS driver's current setting is preferred.
   * @return a valid MetaFormat if success;
   * otherwise an empty MetaFormat is returned.
   */
  virtual std::shared_ptr<MetaFormat> queryMetaFormat(
    NodeId nodeId,
    uint32_t imageFormat = EImageFormat::eImgFmt_IMPLEMENTATION_DEFINED) = 0;
  virtual void queryRrzRatioLimit(uint32_t& max, uint32_t& min) = 0;
  virtual void queryFrzRatioLimit(uint32_t& max, uint32_t& min) = 0;
  virtual bool isBayerFormat(uint32_t imageFormat) = 0;
  virtual std::vector<uint32_t> querySensorFormat(
    uint32_t sensorId,
    uint32_t pipelineSchema = SENSOR_RAW_PIPELINE) = 0;
  virtual uint32_t querySensorExtMetaSize(
    uint32_t sensorId,
    uint32_t sensorScenario,
    uint32_t pipelineSchema) = 0;
  virtual uint32_t queryBufferDepth() = 0;
  virtual void queryPDESize(PDESize& pdeSize) = 0;
};  // class IPipeCapability

class ICamsysDeploymentBuilder {
 public:
  virtual ~ICamsysDeploymentBuilder() = default;
  virtual std::shared_ptr<ICamsysDeployment> createCamsysDeployment() = 0;
};  // class ICamsysDeploymentBuilder

class PipeMgr;
class IPipeMgr : public virtual IRequestLicenseOperator {
 public:
  static std::shared_ptr<IPipeMgr> getInstance();
  virtual ~IPipeMgr() = default;
  virtual void cleanInstance() = 0;
  virtual void reset() = 0;
  virtual uint32_t getSupportStreamAmount() = 0;
  virtual std::shared_ptr<ICamsysDeployment> getCurrentDeployment() = 0;
  virtual std::tuple<uint32_t, uint32_t> getCurrentSensorFrameLengthInfo(
      uint32_t sensorId, uint32_t pipelineSchema = SENSOR_RAW_PIPELINE) = 0;

  using PipelineDeployStatus = std::map<uint32_t,
                          std::tuple<uint32_t, int32_t, int32_t>>;
  virtual PipelineDeployStatus tryBuild(
      std::shared_ptr<ICamsysDeployment> const& deployment,
      std::shared_ptr<ICamsysDeployment>& resultDeployment) = 0;
  virtual PipelineDeployStatus configure(
      std::shared_ptr<ICamsysDeployment> const& deployment,
      std::unique_ptr<IRequestLicense> const& reqLicense) = 0;
  virtual std::shared_ptr<ICamsysDeploymentBuilder> getDeploymentBuilder(
      void) = 0;
  virtual std::shared_ptr<ISensorPipeProvider> getSensorPipeProvider() = 0;
  virtual std::shared_ptr<IRawPipeProvider> getRawPipeProvider() = 0;
  virtual std::shared_ptr<IPipeCapability> getCapabilityConsultant() = 0;
  virtual std::vector<std::shared_ptr<IPipeStream>> getRAWPipeStreams() = 0;

  virtual EPipeMgr allocateKernelWorkingBuffer(const uint64_t size,
                                               int32_t& fd) = 0;
  virtual EPipeMgr allocateKernelWorkingBufferBySensor(
      const uint32_t sensorId, const uint64_t size) = 0;
  virtual EPipeMgr freeKernelWorkingBuffer(const int32_t fd) = 0;
  virtual EPipeMgr freeKernelWorkingBufferBySensor(const uint32_t sensorId) = 0;
  virtual void dumpKernelWorkingBuffers() = 0;
  //
  virtual EPipeMgr allocateSLB() = 0;
  virtual EPipeMgr freeSLB() = 0;
};  // class IPipeMgr

}  // namespace isp7
}  // namespace pipemgr
}  // namespace camsys
}  // namespace NSCam

#endif  // INCLUDE_MTKCAM_CORE_HW_CAMSYS_PIPE_MGR_ISP7_IPIPEMGR_H_
