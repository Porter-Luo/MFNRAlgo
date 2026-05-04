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

#ifndef HW_CAMSYS_PIPE_MGR_ISP7SP_INCLUDE_INTERNAL_MTKCAM_CORE_HW_CAMSYS_PIPE_MGR_ISP7SP_UTILITY_H_
#define HW_CAMSYS_PIPE_MGR_ISP7SP_INCLUDE_INTERNAL_MTKCAM_CORE_HW_CAMSYS_PIPE_MGR_ISP7SP_UTILITY_H_

#include <mtkcam-core/hw/camsys/pipe_mgr/isp7/RawResourceV2.h>
#include <mtkcam-core/hw/camsys/pipe_mgr/isp7/PipeConfig.h>
#include <video/mtk_camera-v4l2-controls-7sp.h>

#include <utility>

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
  static bool isRGBW(const struct mtk_cam_scen& scen);
  static bool isMstream2ExpNotODT(const struct mtk_cam_scen& scen);
  static bool isNormalScene(const struct mtk_cam_scen& scen);
  static bool isMstreamScene(const struct mtk_cam_scen& scen);
  static bool isM2M(const struct mtk_cam_scen& scen);

  /**
   * Check if mtk_cam_scen is DCG-sensor-merge
   */
  static bool isDCGSensorMerge(const struct mtk_cam_scen& scen) {
    return (scen.id == mtk_cam_scen_id(ScenarioId::CAMSYS_SCEN_NORMAL) ||
            scen.id == mtk_cam_scen_id(ScenarioId::CAMSYS_SCEN_ODT_NORMAL)) &&
            (scen.scen.normal.stagger_type ==
                 mtk_cam_stagger_type::MTK_CAM_STAGGER_DCG_SENSOR_MERGE);
  }
  static int32_t sensorHdrExposureAmount(const struct mtk_cam_scen& scen);
};


using metaCfgSize = std::pair<uint32_t, uint32_t>;
struct coreInputVal {
  uint32_t h;
  uint32_t w;
  uint32_t size;
};
class HWInfoUtil final {
 public:
    static struct coreInputVal queryCoreInputSize(const uint32_t bin,
                                                  const uint32_t w,
                                                  const uint32_t h);
    static uint32_t queryMetaCfgSize(const uint32_t caci_size,
                                     const uint32_t pdi_tbl_size,
                                     const bool isRGBW);
    static uint32_t queryMeta0Size(const uint32_t h,
                                   const uint32_t pdo_tbl_size,
                                   const bool isRGBW);
    static uint32_t queryMeta1Size(const bool isRGBW);
};  // class HWInfoUtil

}  // namespace isp7
}  // namespace pipemgr
}  // namespace camsys
}  // namespace NSCam

#endif  // HW_CAMSYS_PIPE_MGR_ISP7SP_INCLUDE_INTERNAL_MTKCAM_CORE_HW_CAMSYS_PIPE_MGR_ISP7SP_UTILITY_H_
