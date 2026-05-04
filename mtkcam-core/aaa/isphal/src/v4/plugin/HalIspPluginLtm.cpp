/* Copyright Statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein
 * is confidential and proprietary to MediaTek Inc. and/or its licensors.
 * Without the prior written permission of MediaTek inc. and/or its licensors,
 * any reproduction, modification, use or disclosure of MediaTek Software,
 * and information contained herein, in whole or in part, shall be strictly
 * prohibited.
 */
/* MediaTek Inc. (C) 2020. All rights reserved.
 *
 * BY OPENING THIS FILE, RECEIVER HEREBY UNEQUIVOCALLY ACKNOWLEDGES AND AGREES
 * THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK SOFTWARE")
 * RECEIVED FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO RECEIVER ON
 * AN "AS-IS" BASIS ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL WARRANTIES,
 * EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE IMPLIED WARRANTIES OF
 * MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE OR NONINFRINGEMENT.
 * NEITHER DOES MEDIATEK PROVIDE ANY WARRANTY WHATSOEVER WITH RESPECT TO THE
 * SOFTWARE OF ANY THIRD PARTY WHICH MAY BE USED BY, INCORPORATED IN, OR
 * SUPPLIED WITH THE MEDIATEK SOFTWARE, AND RECEIVER AGREES TO LOOK ONLY TO SUCH
 * THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO. RECEIVER EXPRESSLY
 * ACKNOWLEDGES THAT IT IS RECEIVER'S SOLE RESPONSIBILITY TO OBTAIN FROM ANY
 * THIRD PARTY ALL PROPER LICENSES CONTAINED IN MEDIATEK SOFTWARE. MEDIATEK
 * SHALL ALSO NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE RELEASES MADE TO
 * RECEIVER'S SPECIFICATION OR TO CONFORM TO A PARTICULAR STANDARD OR OPEN
 * FORUM. RECEIVER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND
 * CUMULATIVE LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER
 * WILL BE, AT MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT
 * ISSUE, OR REFUND ANY SOFTWARE LICENSE FEES OR SERVICE CHARGE PAID BY RECEIVER
 * TO MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 * The following software/firmware and/or related documentation ("MediaTek
 * Software") have been modified by MediaTek Inc. All revisions are subject to
 * any receiver's applicable license agreements with MediaTek Inc.
 */

// For Metadata
#include <mtkcam-interfaces/utils/metadata/client/mtk_metadata_tag.h>
#include <mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h>
#include <mtkcam-interfaces/utils/TuningUtils/FileDumpNamingRule.h>

// metadata helper
#include <metadata_helper/MetadataHelper.h>
#include <public/aaa_hal_common.h>

// For systrace
#include <mtkcam-interfaces/utils/std/Trace.h>
#include <aaa_trace.h>

// v4l2 header
#define LOG_TAG "HalIspPluginLtm"
#include <isphalimp/utils/Log.h>         // MTKISPHAL_LOGE
#include <Log_util.h>
#include <isphalimp/utils/ExifSwTag.h>
#include <isphalimp/utils/Properties.h>  // mtk::isphal::GET_PROP
#include <HalIspPluginLtm.h>

// feature stage
#include <tuning_mapping/cam_idx_struct_ext.h>

// std c++
#include <algorithm>      // std max
#include <memory>         // std make_unique
#include <mutex>          // std mutex
#include <utility>        // std pair
#include <tuple>          // std tuple
#include <vector>         // std vector
#include <string>         // std string
#include <set>            // std set


// init static member of plugin
mtk_img_uapi_regmap_raw_ltm
mtk::ispcf::HalIspPluginLtm::m_ltm_reg({});

static mtk::ispcf::HalIspPluginLtm g_plugin_main(0);
static mtk::ispcf::HalIspPluginLtm g_plugin_sub(1);
static mtk::ispcf::HalIspPluginLtm g_plugin_main2(2);

static std::set<mtk::ispcf::Tup>
  g_select_method = {
    std::make_tuple(NSIspTuning::EFeature_Preview_vsdof_bayerbayer,
                    NSIspTuning::EStage_TR_R2Y),
};

mtk::ispcf::HalIspPluginLtm::
HalIspPluginLtm(MINT32 const i4SensorIdx)
  : HalIspPluginBase(i4SensorIdx, &g_select_method, LOG_TAG) {
}

bool
mtk::ispcf::HalIspPluginLtm::
isMatchPluginImgSys(
  const std::tuple<int, int>& method,
  const mtk_halisp_metaset& /* control_from_camsys */,
  const mtk_halisp_metaset& /* control_imgsys */,
  const mtk::isphal::IspTuningControl& tuning_control) {
  bool isCapture =
    (tuning_control.action == NSIspTuning::EAction_Capture)?
    true : false;
  if (!isCapture)
    return false;
  auto it = m_select_method->find(method);
  return (it == m_select_method->end()) ? false : true;
}

bool
mtk::ispcf::HalIspPluginLtm::doImgSysPreProc(
  const mtk_halisp_metaset& control_from_camsys,
  const mtk_halisp_metaset& control_imgsys,
  const mtk::isphal::IspTuningControl& tuning_control,
  const mtk::isphal::IspTuningStatisticsP2& tuning_statistics,
  const mtk::isphal::IspTuningBufferP2& tuning_data,
  std::pair<std::string,
      std::vector<
        std::pair<kISPPLUGIN_BUF_T, mtk::isphal::Buffer>>>* result
  ) {
  HAL_LLD1("do imsys preproc ltm");

  MBOOL bSync2AMode;
  MBOOL bSlave_P1 = MFALSE;
  mtk::hal3a::QUERY_ENTRY_SINGLE(*control_from_camsys.halMeta,
                                 MTK_MULTI_CAM_SYNC2A_MODE,
                                 &bSync2AMode);

  if (bSync2AMode == MFALSE)
    return true;

  MINT32 StereoData[2] = {0};
  if (mtk::hal3a::GET_ENTRY_ARRAY(*control_from_camsys.halMeta,
                                  MTK_MULTI_CAM_SYNC2A_MASTER_SLAVE,
                                  StereoData, 2)) {
    // Slave Sensor IDX
    if (m_sensor_idx == StereoData[1]) {
      bSlave_P1 = MTRUE;
    }
  }

  result->first  = LOG_TAG;

  if (bSlave_P1 == MTRUE) {
    std::pair<kISPPLUGIN_BUF_T, mtk::isphal::Buffer>
      replace_buffer1 = {
        kISPPLUGIN_LTM_BUF,
        mtk::isphal::Buffer((intptr_t)&m_ltm_reg,
        0, 0, sizeof(mtk_img_uapi_regmap_raw_ltm))
      };

    result->second.push_back(replace_buffer1);
  }

  return true;
}

bool
mtk::ispcf::HalIspPluginLtm::doImgSysPostProc(
  const mtk_halisp_metaset& control_from_camsys,
  const mtk_halisp_metaset& control_imgsys,
  const mtk::isphal::IspTuningControl& tuning_control,
  const mtk::isphal::IspTuningStatisticsP2& tuning_statistics,
  const mtk::isphal::IspTuningBufferP2& tuning_data,
  mtk::isphal::v1_0::ExifInfoP2& exif,
  const mtk::isphal::v1_0::IspImgSysControl& imgsys_info) {
  HAL_LLD1("do imsys postproc ltm");

  MBOOL bSync2AMode = MFALSE;
  MBOOL bSlave_P1 = MFALSE;
  mtk::hal3a::QUERY_ENTRY_SINGLE(*control_from_camsys.halMeta,
                                 MTK_MULTI_CAM_SYNC2A_MODE,
                                 &bSync2AMode);

  if (bSync2AMode == MFALSE)
    return true;

  MINT32 StereoData[2] = {0};
  if (mtk::hal3a::GET_ENTRY_ARRAY(*control_from_camsys.halMeta,
                                  MTK_MULTI_CAM_SYNC2A_MASTER_SLAVE,
                                  StereoData, 2)) {
    // Slave Sensor IDX
    if (m_sensor_idx == StereoData[1]) {
      bSlave_P1 = MTRUE;
    }
  }

  if (bSlave_P1 == MFALSE) {
    mtk_img_uapi_meta_raw_stats_cfg* reg_out =
        reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
        tuning_data.p2_meta_buffer.getVa());

    HAL_LLD1("store ltm register !");

    memcpy(&m_ltm_reg, &reg_out->prot.ltm_t1,
      sizeof(mtk_img_uapi_regmap_raw_ltm));
  }

  return true;
}

