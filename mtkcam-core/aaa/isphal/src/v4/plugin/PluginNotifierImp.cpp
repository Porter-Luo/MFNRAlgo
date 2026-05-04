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
#include <public/aaa_hal_common.h>
#include <metadata_helper/MetadataHelper.h>

// For systrace
#include <mtkcam-interfaces/utils/std/Trace.h>
#include <aaa_trace.h>

// v4l2 header
#define LOG_TAG "PluginNotifierImp"
#include <isphalimp/utils/Log.h>         // MTKISPHAL_LOGE
#include <Log_util.h>
#include <isphalimp/utils/Properties.h>  // mtk::isphal::GET_PROP
#include <PluginNotifierImp.h>

// std c++
#include <deque>      // std: queue
#include <algorithm>  // std max
#include <memory>     // std make_unique
#include <mutex>      // std mutex
#include <utility>    // std pair
#include <vector>     // std vector
#include <string>     // std string

template <typename T>
struct INST_FOR_ISP_T {
  std::weak_ptr<T> instance;
};

#define MY_INST_NOTIFIER_IMP INST_FOR_ISP_T<mtk::ispcf::IPluginNotifier>

static std::array<MY_INST_NOTIFIER_IMP, SENSOR_IDX_MAX> gMultitonHalIspImp;

static std::mutex g_multiton_lock;

static std::deque<mtk::ispcf::IHalIspPluginFactory *> g_plugin_factories;

std::shared_ptr<mtk::ispcf::IPluginNotifier>
mtk::ispcf::IPluginNotifier::createInstance(size_t sensor_idx) {
  std::lock_guard<std::mutex> lock(g_multiton_lock);
  HAL_LLD1("idx %zu", sensor_idx);


  auto rSingleton =
      gMultitonHalIspImp[sensor_idx].instance.lock();

  if (rSingleton.get() == nullptr) {
    rSingleton = std::make_shared<mtk::ispcf::PluginNotifierImp>(sensor_idx);

    gMultitonHalIspImp[sensor_idx].instance = rSingleton;

    HAL_LLD0("allocate instance for idx %lu, addr (%p)",
             sensor_idx, rSingleton.get());
  }

  return rSingleton;
}

bool
mtk::ispcf::IPluginNotifier::registerPluginFactory(
  IHalIspPluginFactory* plugin) {
  g_plugin_factories.push_back(plugin);

  return 0;
}

mtk::ispcf::PluginNotifierImp::PluginNotifierImp(MINT32 const i4SensorIdx)
  : m_sensor_idx(i4SensorIdx) {
  for (auto factory : g_plugin_factories) {
    auto plugin = factory->createPlugin(i4SensorIdx);
    m_plugin_list.push_back(plugin);
  }
}

bool mtk::ispcf::PluginNotifierImp::doAllImgSysPreproc(
  const mtk_halisp_metaset& control_from_camsys,
  const mtk_halisp_metaset& control_imgsys,
  const mtk::isphal::IspTuningControl& tuning_control,
  const mtk::isphal::IspTuningStatisticsP2& tuning_statistics,
  const mtk::isphal::IspTuningBufferP2& tuning_data,
  std::vector<std::pair<std::string,
    std::vector<std::pair<kISPPLUGIN_BUF_T, mtk::isphal::Buffer>>>>& result,
  const int32_t feature) {
  bool ret = false;

  const auto search_set = std::make_tuple(
          static_cast<int>(feature),
          static_cast<int>(tuning_control.stage));

  for (auto plugin : m_plugin_list) {
    if (plugin->isMatchPluginImgSys(
      search_set, control_from_camsys, control_imgsys, tuning_control)) {
      std::pair<std::string,
        std::vector<std::pair<kISPPLUGIN_BUF_T, mtk::isphal::Buffer>>>
          tmpBuf;

      ret |= plugin->doImgSysPreProc(
               control_from_camsys, control_imgsys,
               tuning_control, tuning_statistics,
               tuning_data, &tmpBuf);
      result.push_back(tmpBuf);
    }
  }
  return ret;
}

bool mtk::ispcf::PluginNotifierImp::doAllImgSysPostProc(
  const mtk_halisp_metaset& control_from_camsys,
  const mtk_halisp_metaset& control_imgsys,
  const mtk::isphal::IspTuningControl& tuning_control,
  const mtk::isphal::IspTuningStatisticsP2& tuning_statistics,
  const mtk::isphal::IspTuningBufferP2& tuning_data,
  mtk::isphal::v1_0::ExifInfoP2& exif,
  const mtk::isphal::v1_0::IspImgSysControl& imgsys_info) {
  bool ret = false;

  int32_t feature =
    imgsys_info.rMapping_Info_with_sys_info.mapping_info.eFeature;

  const auto search_set = std::make_tuple(
          static_cast<int>(feature),
          static_cast<int>(tuning_control.stage));

  for (auto plugin : m_plugin_list) {
    if (plugin->isMatchPluginImgSys(
      search_set, control_from_camsys, control_imgsys, tuning_control)) {
      ret |= plugin->doImgSysPostProc(
               control_from_camsys, control_imgsys,
               tuning_control, tuning_statistics,
               tuning_data, exif, imgsys_info);
    }
  }
  return ret;
}

bool mtk::ispcf::PluginNotifierImp::updateAllCamsysResult(
    uint64_t frmId,
    const mtk_frame_info& frame_info,
    ISP_CAMERA_INFO& ispCameraInfo,
    mtk_hal3a_metaset* result) {
  bool ret = false;

  int32_t feature =
    ispCameraInfo.cam_info->rMapping_Info_with_sys_info.mapping_info.eFeature;

  const auto search_set = std::make_tuple(
          static_cast<int>(feature),
          static_cast<int>(NSIspTuning::EStage_P1));

  for (auto plugin : m_plugin_list) {
    if (plugin->isMatchPluginCamSys(search_set, *result)) {
      ret |= plugin->updateCamsysResult(
               frmId, frame_info, ispCameraInfo, result);
    }
  }
  return ret;
}

bool mtk::ispcf::PluginNotifierImp::doAllCamSysPostProc(
    uint64_t frmId,
    const std::vector<mtk::hal3a::v1_0::mtk_hal3a_metaset*>& requestQ,
    const isphal::IspTuningCamsysControl& tuning_control,
    isphal::IspTuningBufferP1& tuning_data,
    const int32_t feature) {
  bool ret = false;
  mtk_hal3a_metaset* it = requestQ[0];
  const auto search_set = std::make_tuple(
          feature,
          static_cast<int>(NSIspTuning::EStage_P1));

  for (auto plugin : m_plugin_list) {
    if (plugin->isMatchPluginCamSys(search_set, *it)) {
      ret |= plugin->doCamSysPostProc(
               frmId, requestQ, tuning_control, tuning_data);
    }
  }
  return ret;
}

bool mtk::ispcf::PluginNotifierImp::doAllCamSysReprocPostProc(
    const mtk_halisp_metaset& control_from_camsys,
    const mtk_halisp_metaset& control_imgsys,
    const mtk::isphal::IspTuningControl& tuning_control,
    mtk::isphal::IspTuningBufferP1& tuning_data,
    const int32_t feature) {
  bool ret = false;

  const auto search_set = std::make_tuple(
          static_cast<int>(feature),
          static_cast<int>(tuning_control.stage));

  for (auto plugin : m_plugin_list) {
    if (plugin->isMatchPluginCamSysReproc(search_set,
        control_from_camsys, control_imgsys, tuning_control)) {
      ret |= plugin->doCamSysReprocPostProc(
               control_from_camsys, control_imgsys,
               tuning_control, tuning_data);
    }
  }
  return ret;
}

