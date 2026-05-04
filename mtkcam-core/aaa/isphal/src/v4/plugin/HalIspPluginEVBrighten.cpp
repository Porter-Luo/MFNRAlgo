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
/* MediaTek Inc. (C) 2021. All rights reserved.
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

#define LOG_TAG "HalIspPluginEVBrighten"

// For Metadata
#include <mtkcam-interfaces/utils/metadata/client/mtk_metadata_tag.h>
#include <mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h>
#include <mtkcam-interfaces/utils/TuningUtils/FileDumpNamingRule.h>
#include <mtkcam-android/utils/metastore/IMetadataProvider.h>
#include <mtkcam-interfaces/utils/cat/CamAutoTestLogger.h>
#include <mtkcam-custom/include/mtkcam-custom/metadata_tag/custom_metadata_tag.h>

// metadata helper
#include <metadata_helper/MetadataHelper.h>
#include <public/aaa_hal_common.h>

// For systrace
#include <mtkcam-interfaces/utils/std/Trace.h>
#include <aaa_trace.h>

// v4l2 header
#include <isphalimp/utils/Log.h>         // MTKISPHAL_LOGE
#include <isphalimp/utils/Properties.h>  // mtk::isphal::GET_PROP
#include <HalIspPluginEVBrighten.h>
#include <isphal/IspControls.h>          // IspPerframeControl
#include <isphalimp/utils/HalIspUtil.h>
#include <Log_util.h>
#include <isphalimp/utils/ExifSwTag.h>

// feature stage
#include <tuning_mapping/cam_idx_struct_ext.h>

#include <ITuningDataProvider.h>
#include <BasicModule/auto/isp/isp_db_Type.h>

// std c++
#include <algorithm>      // std max
#include <memory>         // std make_unique
#include <mutex>          // std mutex
#include <utility>        // std pair
#include <set>            // std set
#include <tuple>          // std tuple
#include <vector>         // std vector
#include <string>         // std string
#include <unordered_set>  // std unordered_set

using mtk::isphal::v1_0::IspPerframeControl;
using mtk::isphal::v1::ITuningDataProvider;

static mtk::ispcf::HalIspPluginEVBrightenFactory pluginFactory;

static std::set<mtk::ispcf::Tup>
  g_select_method = {
    // no need to provide normal select method,
    // MW provide a special hint to recognize this scenario
};

mtk::ispcf::HalIspPluginEVBrighten::
HalIspPluginEVBrighten(MINT32 const i4SensorIdx)
  : HalIspPluginBase(i4SensorIdx, &g_select_method, LOG_TAG) {
}

std::shared_ptr<mtk::ispcf::IHalIspPlugin>
mtk::ispcf::HalIspPluginEVBrightenFactory::
createPlugin(int32_t sensor_idx) {
  return std::make_shared<mtk::ispcf::HalIspPluginEVBrighten>(sensor_idx);
}

bool
mtk::ispcf::HalIspPluginEVBrighten::isMatchPluginImgSys(
  const std::tuple<int, int>& /* method */,
  const mtk_halisp_metaset& control_from_camsys,
  const mtk_halisp_metaset& /* control_imgsys */,
  const mtk::isphal::IspTuningControl& tuning_control
  ) {
  bool logEn = mtk::isphal::GET_PROP("vendor.debug.plugin.EV.log", 0);
  if (control_from_camsys.appMeta == nullptr) {
    HAL_LLD2_IF(logEn, "camsys app meta is nullptr");
    return false;
  }

  int32_t expComp = 0;
  MBOOL isExpComp = mtk::hal3a::QUERY_ENTRY_SINGLE(*control_from_camsys.appMeta,
    MTK_CONTROL_CAPTURE_EXPOSURE_COMPENSATION, &expComp);
  if (isExpComp && tuning_control.stage == NSIspTuning::EStage_TR_R2Y) {
    HAL_LLD2_IF(logEn, "Matching because of isExpComp(%d), expComp(%d), "
      "stage(%d)", isExpComp, expComp, tuning_control.stage);
    return true;
  }

  HAL_LLD2_IF(logEn, "Not matching because of isExpComp(%d), expComp(%d), "
      "stage(%d)", isExpComp, expComp, tuning_control.stage);
  return false;
}

bool
mtk::ispcf::HalIspPluginEVBrighten::doImgSysPreProc(
  const mtk_halisp_metaset& control_from_camsys,
  const mtk_halisp_metaset& /* control_imgsys */,
  const mtk::isphal::IspTuningControl& /* tuning_control */,
  const mtk::isphal::IspTuningStatisticsP2& /* tuning_statistics */,
  const mtk::isphal::IspTuningBufferP2& /* tuning_data */,
  std::pair<std::string, std::vector<std::pair<kISPPLUGIN_BUF_T,
      mtk::isphal::Buffer>>>* /* result */
  ) {
  auto appMeta = control_from_camsys.appMeta;
  auto halMeta = control_from_camsys.halMeta;

  MINT32 expComp = 0;
  if (!NSCam::IMetadata::getEntry<MINT32>(appMeta,
      MTK_CONTROL_CAPTURE_EXPOSURE_COMPENSATION, expComp)) {
    MTKISPHAL_LOGE("cannot parse expComp");
    return false;
  } else {
    MTKISPHAL_LOGD("get expComp(%d)", expComp);
  }

  // query aecomp step size
  NSCam::IMetadataProvider* pMetadataProvider =
      NSCam::NSMetadataProviderManager::valueFor(m_sensor_idx);

  float evCompStepSize = 0.0;
  MRational compStep;
  if (pMetadataProvider) {
    IMetadata static_meta = pMetadataProvider->getMtkStaticCharacteristics();
    if (!NSCam::IMetadata::getEntry<MRational>(&static_meta,
              MTK_CONTROL_AE_COMPENSATION_STEP, compStep)) {
      MTKISPHAL_LOGE("cannot parse comp step");
      return false;
    }
    evCompStepSize =
                  static_cast<float>(compStep.numerator) / compStep.denominator;
  } else {
    MTKISPHAL_LOGE("no static meta");
    return false;
  }
  float swEvComp = evCompStepSize * expComp;
  MTKISPHAL_LOGD("get sensorId:%d compStepSize:(%d/%d) = %f swEvComp:%f",
                  m_sensor_idx, compStep.numerator, compStep.denominator,
                  evCompStepSize, swEvComp);

  // query iso
  IMetadata::Memory memory;
  if (!NSCam::IMetadata::getEntry<IMetadata::Memory>(halMeta,
              MTK_PROCESSOR_CAMINFO, memory)) {
    MTKISPHAL_LOGD("cannot parse caminfo");
    return false;
  }

  auto camInfo = reinterpret_cast<IspPerframeControl*>(memory.editArray());
  auto aeComp = camInfo->ae_info.isp_data.i4AEComp;
  MTKISPHAL_LOGD("get old aecomp (%d)", aeComp);

  float specian_gain = 1.0f;
  specian_gain = 1 / (pow(2.0f, ((aeComp/1000.0) - swEvComp)));
  MTKISPHAL_LOGD("get special_gain:%f", specian_gain);

  auto isoValue =
                camInfo->ae_info.exp_table.table[AE_EXP_MODE_NE_T].iso;

  MTKISPHAL_LOGD("get old iso (%d)", isoValue);
  camInfo->ae_info.exp_table.table[AE_EXP_MODE_NE_T].iso =
                              isoValue * specian_gain;
  MTKISPHAL_LOGD("set new iso (%d)",
               camInfo->ae_info.exp_table.table[AE_EXP_MODE_NE_T].iso);

  NSCam::IMetadata::setEntry<IMetadata::Memory>(halMeta,
         MTK_PROCESSOR_CAMINFO, memory);

  return true;
}

bool
mtk::ispcf::HalIspPluginEVBrighten::doImgSysPostProc(
  const mtk_halisp_metaset& control_from_camsys,
  const mtk_halisp_metaset& /* control_imgsys */,
  const mtk::isphal::IspTuningControl& /* tuning_control */,
  const mtk::isphal::IspTuningStatisticsP2& /* tuning_statistics */,
  const mtk::isphal::IspTuningBufferP2& tuning_data,
  mtk::isphal::v1_0::ExifInfoP2& /* exif */,
  const mtk::isphal::v1_0::IspImgSysControl& /* imgsys_info */) {
  auto appMeta = control_from_camsys.appMeta;
  auto halMeta = control_from_camsys.halMeta;

  MINT32 expComp = 0;
  if (!NSCam::IMetadata::getEntry<MINT32>(appMeta,
      MTK_CONTROL_CAPTURE_EXPOSURE_COMPENSATION, expComp)) {
    MTKISPHAL_LOGE("cannot parse expComp");
    return false;
  } else {
    MTKISPHAL_LOGD("get expComp(%d)", expComp);
  }

  // query aecomp step size
  NSCam::IMetadataProvider* pMetadataProvider =
      NSCam::NSMetadataProviderManager::valueFor(m_sensor_idx);

  float evCompStepSize = 0.0;
  MRational compStep;
  if (pMetadataProvider) {
    IMetadata static_meta = pMetadataProvider->getMtkStaticCharacteristics();
    if (!NSCam::IMetadata::getEntry<MRational>(&static_meta,
              MTK_CONTROL_AE_COMPENSATION_STEP, compStep)) {
      MTKISPHAL_LOGE("cannot parse comp step");
      return false;
    }
    evCompStepSize =
                  static_cast<float>(compStep.numerator) / compStep.denominator;
  } else {
    MTKISPHAL_LOGE("no static meta");
    return false;
  }
  float swEvComp = evCompStepSize * expComp;
  MTKISPHAL_LOGD("get sensorId:%d compStepSize:(%d/%d) = %f swEvComp:%f",
                  m_sensor_idx, compStep.numerator, compStep.denominator,
                  evCompStepSize, swEvComp);

  // query old aecomp
  IMetadata::Memory memory;
  if (!NSCam::IMetadata::getEntry<IMetadata::Memory>(halMeta,
              MTK_PROCESSOR_CAMINFO, memory)) {
    MTKISPHAL_LOGD("cannot parse caminfo");
    return false;
  }
  auto camInfo = reinterpret_cast<const IspPerframeControl*>(memory.array());
  auto aeComp = camInfo->ae_info.isp_data.i4AEComp;
  MTKISPHAL_LOGD("get old aecomp (%d)", aeComp);

  float specian_gain = 1.0f;
  specian_gain = 1/ (pow(2.0f, ((aeComp/1000.0) - swEvComp)));

  // set DGN gain as AE_GAIN / 2^(EV/1000)
  auto reg_out = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
                                  tuning_data.p2_meta_buffer.getVa());
  MTKISPHAL_LOGD("%s, before dgn gain:%d", __FUNCTION__,
                  reg_out->dgn_param.gain);
  reg_out->dgn_param.gain = specian_gain * reg_out->dgn_param.gain;
  MTKISPHAL_LOGD("%s, after dgn gain:%d", __FUNCTION__,
                  reg_out->dgn_param.gain);
  return true;
}
