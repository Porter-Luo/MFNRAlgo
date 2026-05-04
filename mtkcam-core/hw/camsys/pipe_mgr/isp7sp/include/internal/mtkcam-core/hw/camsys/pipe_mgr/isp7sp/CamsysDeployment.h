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

#ifndef HW_CAMSYS_PIPE_MGR_ISP7SP_INCLUDE_INTERNAL_MTKCAM_CORE_HW_CAMSYS_PIPE_MGR_ISP7SP_CAMSYSDEPLOYMENT_H_
#define HW_CAMSYS_PIPE_MGR_ISP7SP_INCLUDE_INTERNAL_MTKCAM_CORE_HW_CAMSYS_PIPE_MGR_ISP7SP_CAMSYSDEPLOYMENT_H_

#include <mtkcam-core/hw/camsys/pipe_mgr/isp7/ICamsysDeployment.h>

#include <atomic>
#include <memory>
#include <string>
#include <vector>
#include <cstdint>

namespace NSCam {
namespace camsys {
namespace pipemgr {
namespace isp7 {

class PipeMgr;
class IPipelineDeployment;
class PipelineDeployment;

class CamsysDeployment final
    : public std::enable_shared_from_this<CamsysDeployment>,
      public virtual ICamsysDeployment {
 public:
  explicit CamsysDeployment(uint32_t sensorAmount);
  ~CamsysDeployment();

  std::shared_ptr<IPipelineDeployment> getM2mPipeline(uint32_t mid) override;
  std::shared_ptr<IPipelineDeployment> tryGetM2mPipeline(
    uint32_t mid) const override;
  std::shared_ptr<IPipelineDeployment> getPipeline(uint32_t sensorId,
                                                   uint32_t channelId) override;
  std::shared_ptr<IPipelineDeployment> tryGetPipeline(
    uint32_t sensorId, uint32_t channelId) const override;
  uint32_t getSensorAmount() const override;
  uint32_t getPipelineAmount() const override;
  std::vector<uint32_t> getConfigureSensor() override;
  std::shared_ptr<CamsysDeployment> dyna_cast() override;

  void dump() override;
  void sort();

 private:
  friend class PipeMgr;

  void addPipeline(std::shared_ptr<PipelineDeployment> const& pipeline);
  std::vector<std::shared_ptr<PipelineDeployment>>& getPipelines();
  std::string briefDump();
  std::shared_ptr<PipelineDeployment> searchM2mPipeline(uint32_t mid) const;
  std::shared_ptr<PipelineDeployment> searchPipeline(uint32_t sensorId,
                                                     uint32_t channelId) const;

  const uint32_t sensorAmount_;
  uint32_t uid_;
  // TODO(MTK): use hash table
  std::vector<std::shared_ptr<PipelineDeployment>> pipelineDeployment_;
  std::vector<uint32_t> sensorSet_;

  std::atomic<uint32_t> userTid_ = {0};
};  // class CamsysDeployment

}  // namespace isp7
}  // namespace pipemgr
}  // namespace camsys
}  // namespace NSCam

#endif  // HW_CAMSYS_PIPE_MGR_ISP7SP_INCLUDE_INTERNAL_MTKCAM_CORE_HW_CAMSYS_PIPE_MGR_ISP7SP_CAMSYSDEPLOYMENT_H_
