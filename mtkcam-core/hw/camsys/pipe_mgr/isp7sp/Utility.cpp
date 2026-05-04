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
#include <internal/mtkcam-core/hw/camsys/pipe_mgr/isp7sp/Utility.h>
#include <mtk_cam-meta.h>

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
  // stagger/LBMF/DCG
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

/**
 * Alignment function
 *
 * @param[in] x the value to be aligned
 * @param[in] a alignment
 * @return aligned x
 */
static inline uint32_t align(uint32_t x, uint32_t a) {
  uint32_t r = x % a;
  return r ? x + (a - r) : x;
}

// PAGESIZE should always align with driver
#define PAGESIZE 0x00001000

/**
 * Query core input size.
 *
 * @param[in] bin binary split preference
 * @param[in] w sensor width
 * @param[in] h sensor height
 * @return size of cac width, cac height, cac size
 */
struct coreInputVal HWInfoUtil::queryCoreInputSize(const uint32_t bin,
                                                   const uint32_t w,
                                                   const uint32_t h) {
  struct coreInputVal coreInput = {};

  if (bin == BIN_ON || bin == CBN_2X2_ON) {
    coreInput.w = w >> 1;
    coreInput.h = h >> 1;
  } else if (bin == CBN_3X3_ON) {
    coreInput.w = w / 3 & ~1;
    coreInput.h = h / 3 & ~1;
  } else if (bin == CBN_4X4_ON) {
    coreInput.w = w >> 2;
    coreInput.h = h >> 2;
  } else {
    coreInput.w = w;
    coreInput.h = h;
  }

  // core input size = ceil(cac_w / MTK_CAM_CAC_BLK_SIZE) *
  //                   ceil(cac_h / MTK_CAM_CAC_BLK_SIZE) * 4
  #if ENABLE_CAC
    coreInput.size = ((coreInput.w + MTK_CAM_CAC_BLK_SIZE - 1) /
                      MTK_CAM_CAC_BLK_SIZE) *
                     ((coreInput.h + MTK_CAM_CAC_BLK_SIZE - 1) /
                      MTK_CAM_CAC_BLK_SIZE) * 4;
  #else
    coreInput.size = 0;
  #endif

  return coreInput;
}

/**
 * Query dynamic size of meta cfg buffer.
 *
 * @param[in] caci_size cac size (0 if cac is disabled)
 * @param[in] pdi_tbl_size pdi table size in bytes (0 if PD is disabled)
 * @param[in] isRGBW is RGBW enable
 * @return size of meta cfg
 */
uint32_t HWInfoUtil::queryMetaCfgSize(const uint32_t caci_size,
                                      const uint32_t pdi_tbl_size,
                                      const bool isRGBW) {
  uint32_t staticSize = 0;
  #if ENABLE_RGBW
    staticSize = isRGBW ?
        align(sizeof(struct mtk_cam_uapi_meta_raw_stats_rgbw_cfg), PAGESIZE) :
        align(sizeof(struct mtk_cam_uapi_meta_raw_stats_cfg), PAGESIZE);
  #else
    staticSize = align(sizeof(struct mtk_cam_uapi_meta_raw_stats_cfg),
                       PAGESIZE);
  #endif

  return staticSize + caci_size + pdi_tbl_size;
}

/**
 * Query dynamic size of meta0 buffer
 *
 * @param[in] h sensor height
 * @param[in] pdo_tbl_size pdo table size in bytes (0 if PD is disabled)
 * @param[in] isRGBW is RGBW enable
 * @return size of meta0
 */
uint32_t HWInfoUtil::queryMeta0Size(const uint32_t h,
                                    const uint32_t pdo_tbl_size,
                                    const bool isRGBW) {
  int ls = isRGBW ? 1 : 0;
  uint32_t staticSize = align(sizeof(struct mtk_cam_uapi_meta_raw_stats_0),
                              PAGESIZE) +
                        (MTK_CAM_UAPI_AAO_MAX_BUF_SIZE << ls) +
                        (MTK_CAM_UAPI_AAHO_MAX_BUF_SIZE << ls) +
                        (MTK_CAM_UAPI_LTMSO_SIZE << ls) +
                        (MTK_CAM_UAPI_LTMSHO_SIZE << ls) +
                        (MTK_CAM_UAPI_TSFSO_SIZE << ls) +
                        (MTK_CAM_UAPI_TCYSO_SIZE << ls);

  uint32_t flkSize = MTK_CAM_UAPI_FLK_BLK_SIZE *
                     MTK_CAM_UAPI_FLK_MAX_STAT_BLK_NUM *
                     h;

  return staticSize + flkSize + pdo_tbl_size;
}

/**
 * Query dynamic size of meta1 buffer
 *
 * @return params size of meta1
 */
uint32_t HWInfoUtil::queryMeta1Size(const bool isRGBW) {
  uint32_t staticSize = align(sizeof(struct mtk_cam_uapi_meta_raw_stats_1),
                              PAGESIZE);
  uint32_t afoSize = MTK_CAM_UAPI_AFO_BLK_SIZ * MTK_CAM_UAPI_AFO_MAX_BLK_NUM;

  return isRGBW ? (staticSize + afoSize * 2) : (staticSize + afoSize);
}

}  // namespace isp7
}  // namespace pipemgr
}  // namespace camsys
}  // namespace NSCam
