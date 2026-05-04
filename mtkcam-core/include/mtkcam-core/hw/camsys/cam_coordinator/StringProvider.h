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

#ifndef INCLUDE_MTKCAM_CORE_HW_CAMSYS_CAM_COORDINATOR_STRINGPROVIDER_H_
#define INCLUDE_MTKCAM_CORE_HW_CAMSYS_CAM_COORDINATOR_STRINGPROVIDER_H_

#include <mtkcam-interfaces/hw/camsys/cam_coordinator/types.h>
#include <mtkcam-interfaces/hw/camsys/pipe_mgr/PipeMgrDefs.h>
#include <mtkcam-core/hw/camsys/dma_map/private_dma.h>

#include <string>

namespace NSCam {
namespace camsys {
namespace camcoordinator {

class StringProvider final {
 public:
  static std::string toString(
      const uint16_t nodeId);

  static std::string toString(
      const NSCam::camsys::pipemgr::isp7::NodeId nodeId);

  static std::string toString(
      const NSCam::camsys::camcoordinator::PrivateDma nodeId);

  static std::string toString(
      const Bin bin);

  static std::string toString(
      const HardwareMode hwMode);

  static std::string toString(
      const TryBuildState state);

  static std::string toString(
      const CamsysDeploymentType type);
};  // class StringProvider

}  // namespace camcoordinator
}  // namespace camsys
}  // namespace NSCam

#endif  // INCLUDE_MTKCAM_CORE_HW_CAMSYS_CAM_COORDINATOR_STRINGPROVIDER_H_
