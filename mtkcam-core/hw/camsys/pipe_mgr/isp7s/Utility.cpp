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

#include <internal/mtkcam-core/hw/camsys/pipe_mgr/isp7s/Utility.h>

namespace NSCam {
namespace camsys {
namespace pipemgr {
namespace isp7 {

/**
 * Check if underlying scen id is stagger or mstream
 *
 */
bool SceneUtil::isHdrScene(const struct mtk_cam_scen& scen) {
  return (scen.id == mtk_cam_scen_id(ScenarioId::CAMSYS_SCEN_MSTREAM)) ||
         (scen.id == mtk_cam_scen_id(ScenarioId::CAMSYS_SCEN_NORMAL) &&
          scen.scen.normal.max_exp_num > 1);
}

/**
 * Check if underlying sensorpipe feature is m-stream mode (multi-exposure)
 *
 */
bool SceneUtil::isMstream(const struct mtk_cam_scen& scen) {
  return ((scen.id == mtk_cam_scen_id(ScenarioId::CAMSYS_SCEN_MSTREAM) ||
           scen.id == mtk_cam_scen_id(ScenarioId::CAMSYS_SCEN_ODT_MSTREAM)) &&
          (scen.scen.mstream.type !=
           mtk_cam_mstream_type(MStreamType::CAMSYS_MSTREAM_1_EXPOSURE)));
}

/**
 * Check if underlying sensorpipe feature is slow motion
 *
 */
bool SceneUtil::isSlowMotion(const struct mtk_cam_scen& scen) {
  return (scen.id == mtk_cam_scen_id(ScenarioId::CAMSYS_SCEN_SMVR));
}

/**
 * Check if underlying sensorpipe feature is m2m (ODT mode)
 *
 */
bool SceneUtil::isODT(const struct mtk_cam_scen& scen) {
  return (scen.id == mtk_cam_scen_id(ScenarioId::CAMSYS_SCEN_ODT_NORMAL) ||
          scen.id == mtk_cam_scen_id(ScenarioId::CAMSYS_SCEN_ODT_MSTREAM));
}

/**
 * Check if underlying sensorpipe feature is memory-saving on
 *
 */
bool SceneUtil::isFusOnly(const struct mtk_cam_scen& scen) {
  // stagger
  if ((scen.id == mtk_cam_scen_id(ScenarioId::CAMSYS_SCEN_NORMAL) ||
       scen.id == mtk_cam_scen_id(ScenarioId::CAMSYS_SCEN_ODT_NORMAL)) &&
       (scen.scen.normal.max_exp_num > 1) ) {
    return scen.scen.normal.mem_saving == 1;
  }

  // mstream
  if (scen.id == mtk_cam_scen_id(ScenarioId::CAMSYS_SCEN_MSTREAM) ||
      scen.id == mtk_cam_scen_id(ScenarioId::CAMSYS_SCEN_ODT_MSTREAM)) {
    return scen.scen.mstream.mem_saving == 1;
  }
  return false;
}

/**
 * Check if underlying sensorpipe feature is RGBW on
 *
 */
bool SceneUtil::isRGBW(const struct mtk_cam_scen& scen) {
  return (scen.id == mtk_cam_scen_id(ScenarioId::CAMSYS_SCEN_NORMAL) ||
          scen.id == mtk_cam_scen_id(ScenarioId::CAMSYS_SCEN_ODT_NORMAL)) &&
         (scen.scen.normal.w_chn_supported > 0) &&
         (scen.scen.normal.w_chn_enabled > 0);
}

/**
 * Check if underlying sensorpipe is Mstream-2Exposure but not On-Device-Tuning
 *
 */
bool SceneUtil::isMstream2ExpNotODT(const struct mtk_cam_scen& scen) {
  return (scen.id == mtk_cam_scen_id(ScenarioId::CAMSYS_SCEN_MSTREAM)) &&
          (scen.scen.mstream.type !=
               mtk_cam_mstream_type(MStreamType::CAMSYS_MSTREAM_1_EXPOSURE));
}

/**
 * Check if mtk_cam_scen is using normal structure
 *
 */
bool SceneUtil::isNormalScene(const struct mtk_cam_scen& scen) {
  return scen.id == mtk_cam_scen_id(ScenarioId::CAMSYS_SCEN_NORMAL) ||
         scen.id == mtk_cam_scen_id(ScenarioId::CAMSYS_SCEN_ODT_NORMAL);
}

/**
 * Check if mtk_cam_scen is using mstream structure
 *
 */
bool SceneUtil::isMstreamScene(const struct mtk_cam_scen& scen) {
  return scen.id == mtk_cam_scen_id(ScenarioId::CAMSYS_SCEN_MSTREAM) ||
         scen.id == mtk_cam_scen_id(ScenarioId::CAMSYS_SCEN_ODT_MSTREAM);
}

/**
 * Check if mtk_cam_scen is using m2m scene id
 *
 */
bool SceneUtil::isM2M(const struct mtk_cam_scen& scen) {
  return scen.id == mtk_cam_scen_id(ScenarioId::CAMSYS_SCEN_M2M_NORMAL);
}

/**
 * Query current sensor HDR exposure configuration
 *
 * @return exposure amount
 */
int32_t SceneUtil::sensorHdrExposureAmount(const struct mtk_cam_scen& scen) {
  // stagger
  if ((scen.id == mtk_cam_scen_id(ScenarioId::CAMSYS_SCEN_NORMAL) ||
       scen.id == mtk_cam_scen_id(ScenarioId::CAMSYS_SCEN_ODT_NORMAL)) &&
       (scen.scen.normal.max_exp_num > 1)) {
      return scen.scen.normal.exp_num;
  }

  // mstream
  if (scen.id == mtk_cam_scen_id(ScenarioId::CAMSYS_SCEN_MSTREAM) ||
      scen.id == mtk_cam_scen_id(ScenarioId::CAMSYS_SCEN_ODT_MSTREAM)) {
    if (scen.scen.mstream.type ==
            mtk_cam_mstream_type(MStreamType::CAMSYS_MSTREAM_2_MSTREAM_NE_SE) ||
        scen.scen.mstream.type ==
            mtk_cam_mstream_type(MStreamType::CAMSYS_MSTREAM_2_MSTREAM_SE_NE))
      return 2;
  }

  return 1;
}

}  // namespace isp7
}  // namespace pipemgr
}  // namespace camsys
}  // namespace NSCam
