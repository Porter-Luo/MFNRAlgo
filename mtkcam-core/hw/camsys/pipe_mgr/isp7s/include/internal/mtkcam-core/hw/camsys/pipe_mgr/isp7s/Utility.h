/*
 * Copyright (C) 2022 MediaTek Inc.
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

#ifndef HW_CAMSYS_PIPE_MGR_ISP7S_INCLUDE_INTERNAL_MTKCAM_CORE_HW_CAMSYS_PIPE_MGR_ISP7S_UTILITY_H_
#define HW_CAMSYS_PIPE_MGR_ISP7S_INCLUDE_INTERNAL_MTKCAM_CORE_HW_CAMSYS_PIPE_MGR_ISP7S_UTILITY_H_

#include <mtkcam-core/hw/camsys/pipe_mgr/isp7/RawResourceV2.h>

#include <video/mtk_camera-v4l2-controls.h>

namespace NSCam {
namespace camsys {
namespace pipemgr {
namespace isp7 {

class SceneUtil {
 public:
  static bool isHdrScene(const struct mtk_cam_scen& scen);
  static bool isMstream(const struct mtk_cam_scen& scen);
  static bool isSlowMotion(const struct mtk_cam_scen& scen);
  static bool isODT(const struct mtk_cam_scen& scen);
  static bool isFusOnly(const struct mtk_cam_scen& scen);
  static bool isRGBW(const struct mtk_cam_scen& scen);
  static bool isMstream2ExpNotODT(const struct mtk_cam_scen& scen);
  static bool isNormalScene(const struct mtk_cam_scen& scen);
  static bool isMstreamScene(const struct mtk_cam_scen& scen);
  static bool isM2M(const struct mtk_cam_scen& scen);
  static int32_t sensorHdrExposureAmount(const struct mtk_cam_scen& scen);
};

}  // namespace isp7
}  // namespace pipemgr
}  // namespace camsys
}  // namespace NSCam

#endif  // HW_CAMSYS_PIPE_MGR_ISP7S_INCLUDE_INTERNAL_MTKCAM_CORE_HW_CAMSYS_PIPE_MGR_ISP7S_UTILITY_H_
