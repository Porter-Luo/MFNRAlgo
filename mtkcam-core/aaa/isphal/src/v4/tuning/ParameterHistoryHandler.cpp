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
 * ACKNOWLEDGES
 * THAT IT IS RECEIVER'S SOLE RESPONSIBILITY TO OBTAIN FROM ANY THIRD PARTY ALL
 * PROPER LICENSES
 * CONTAINED IN MEDIATEK SOFTWARE. MEDIATEK SHALL ALSO NOT BE RESPONSIBLE FOR
 * ANY MEDIATEK
 * SOFTWARE RELEASES MADE TO RECEIVER'S SPECIFICATION OR TO CONFORM TO A
 * PARTICULAR
 * STANDARD OR OPEN FORUM. RECEIVER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S
 * ENTIRE AND
 * CUMULATIVE LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER
 * WILL BE,
 * AT MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT ISSUE,
 * OR REFUND ANY SOFTWARE LICENSE FEES OR SERVICE CHARGE PAID BY RECEIVER TO
 * MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 * The following software/firmware and/or related documentation ("MediaTek
 * Software")
 * have been modified by MediaTek Inc. All revisions are subject to any
 * receiver's
 * applicable license agreements with MediaTek Inc.
 */
#define LOG_TAG "ParameterHistoryHandler"
#include <isphalimp/utils/Log.h>
#include <Log_util.h>
#include <tuning/ParameterHistoryHandler.h>

#include <isphal/utils/PropertyStrings.h>
#include <isphalimp/utils/Properties.h>  // mtk::isphal::GET_PROP

#include <MappinginfoConverter/MappinginfoConverter.h>

#include <temporal_smooth_history.h>
#include <fw_tripod_detection/fw_tripod_detect.h>

// stl
#include <stdlib.h>
#include <array>
#include <memory>
#include <string>
#include <map>
#include <shared_mutex>
#include <unordered_map>
#include <utility>

namespace mtk {
namespace isphal {
namespace v1_0 {

template <typename T>
struct INST_FOR_DP_T {
  std::once_flag onceFlag;
  std::weak_ptr<T> instance;
};

typedef std::pair<size_t, uint64_t> instance_key;

struct paraHistoryHash {
  std::size_t operator()(const instance_key& ins) const {
    return ins.first ^ ins.second;
  }
};

#define MY_INST_DP_IMP INST_FOR_DP_T<mtk::isphal::v1_0::ParameterHistoryHandler>
static std::unordered_map<instance_key, MY_INST_DP_IMP, paraHistoryHash>
  gMultitonParameterHistoryHandler;
static std::mutex g_multiton_lock_hh;

std::shared_ptr<mtk::isphal::v1_0::ParameterHistoryHandler>
ParameterHistoryHandler::createInstance(size_t sensor_index,
                                   size_t sensor_dev_id,
                                   uint64_t user_id) {
  std::lock_guard<std::mutex> lock(g_multiton_lock_hh);

  std::shared_ptr<mtk::isphal::v1_0::ParameterHistoryHandler> singleton =
      gMultitonParameterHistoryHandler[
        std::make_pair(sensor_index, user_id)].instance.lock();

  if (singleton.get() == nullptr) {
    singleton = std::make_shared<mtk::isphal::v1_0::ParameterHistoryHandler>(
        (int32_t const)sensor_index, sensor_dev_id, user_id);
    gMultitonParameterHistoryHandler[
      std::make_pair(sensor_index, user_id)].instance = singleton;

    HAL_LLD0(
        "allocate instance for idx %lu, user id %lu, addr (%p)",
        sensor_index, user_id, singleton.get());
  }

  return singleton;
}

ParameterHistoryHandler::ParameterHistoryHandler(size_t sensor_index,
                                                 size_t sensor_dev_id,
                                                 uint64_t user_id)
  : m_sensorid(sensor_dev_id),
    m_sensor_index(sensor_index),
    m_user_id(user_id) {
  this->init();
}

ParameterHistoryHandler::~ParameterHistoryHandler() {}
void ParameterHistoryHandler::init() {
  HAL_LLSUD0("m_sensorid(%lu), EModuleDB_NUM(%d), m_user_id(%lu)",
             m_sensorid, EModuleDB_NUM, m_user_id);;

  m_debugEnable = mtk::isphal::GET_PROP("vendor.paramHistory.debug.enable", 0);

  for (int module = 0; module < EModuleDB_NUM; module++) {
    std::map<uint64_t, std::shared_ptr<void>> historyMap;
    m_historyMapDeque.push_back(historyMap);
  }
  HAL_LLSUD0("m_historyMapDeque.size(%lu)", m_historyMapDeque.size());

  return;
}

/* Target dimension
  EAction_T eAction;
  ESensorMode_T eSensorMode;
  EFeature_T eFeature;
  ECustom_T eCustom;
  EStage_T eStage;
  EApp_T eApp;
  ECustomFeature_T eCustomFeature;
  EYUVSize_T eYUVSize;
  EStandard_T eStandard;
*/
uint64_t ParameterHistoryHandler::getTemporalSmoothKey(
    const NSIspTuning::CAM_IDX_QRY_COMB_ISP7& qry) {
  uint64_t key = 0;
  key += qry.eAction;
  key *= ESensorMode_NUM;
  key += qry.eSensorMode;
  key *= EFeature_NUM;
  key += qry.eFeature;
  key *= ECustom_NUM;
  key += qry.eCustom;
  key *= EStage_NUM;
  key += qry.eStage;
  key *= EApp_NUM;
  key += qry.eApp;
  key *= ECustomFeature_NUM;
  key += qry.eCustomFeature;
  key *= EYUVSize_NUM;
  key += qry.eYUVSize;
  key *= EStandard_NUM;
  key += qry.eStandard;
  if (m_debugEnable) {
    HAL_LLSUD1("key(%" PRIu64 "), eAction(%d), eSensorMode(%d), "
      "eFeature(%d), eCustom(%d), eStage(%d), eApp(%d), eCustomFeature(%d), "
      "eYUVSize(%d), eStandard(%d)",
      key, qry.eAction, qry.eSensorMode, qry.eFeature, qry.eCustom, qry.eStage,
      qry.eApp, qry.eCustomFeature, qry.eYUVSize, qry.eStandard);
  }
  return key;
}

};  // namespace v1_0
};  // namespace isphal
};  // namespace mtk
