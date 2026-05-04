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

#ifndef INCLUDE_MTKCAM_CORE_HW_CAMSYS_PIPE_MGR_ISP7_ICAMSYSDEPLOYMENT_H_
#define INCLUDE_MTKCAM_CORE_HW_CAMSYS_PIPE_MGR_ISP7_ICAMSYSDEPLOYMENT_H_

#include <mtkcam-core/hw/camsys/pipe_mgr/isp7/PipeConfig.h>

#include <memory>
#include <vector>

namespace NSCam {
namespace camsys {
namespace pipemgr {
namespace isp7 {

class IPipelineDeployment;
class CamsysDeployment;

class ICamsysDeployment {
 public:
  virtual ~ICamsysDeployment() = default;

  virtual std::shared_ptr<IPipelineDeployment> getM2mPipeline(
      uint32_t mid) = 0;
  virtual std::shared_ptr<IPipelineDeployment> tryGetM2mPipeline(
      uint32_t mid) const = 0;
  virtual std::shared_ptr<IPipelineDeployment> getPipeline(
      uint32_t sensorId = NO_SENSOR, uint32_t channelId = CHANNEL_ID_IMG0) = 0;
  virtual std::shared_ptr<IPipelineDeployment> tryGetPipeline(
      uint32_t sensorId = NO_SENSOR,
      uint32_t channelId = CHANNEL_ID_IMG0) const = 0;
  virtual uint32_t getSensorAmount() const = 0;
  virtual uint32_t getPipelineAmount() const = 0;
  virtual std::vector<uint32_t> getConfigureSensor() = 0;
  virtual std::shared_ptr<CamsysDeployment> dyna_cast() = 0;
  virtual void dump() = 0;
};  // class ICamsysDeployment

}  // namespace isp7
}  // namespace pipemgr
}  // namespace camsys
}  // namespace NSCam

#endif  // INCLUDE_MTKCAM_CORE_HW_CAMSYS_PIPE_MGR_ISP7_ICAMSYSDEPLOYMENT_H_
