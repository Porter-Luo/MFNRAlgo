/* Copyright Statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein is
 * confidential and proprietary to MediaTek Inc. and/or its licensors. Without
 * the prior written permission of MediaTek inc. and/or its licensors, any
 * reproduction, modification, use or disclosure of MediaTek Software, and
 * information contained herein, in whole or in part, shall be strictly
 * prohibited.
 *
 * MediaTek Inc. (C) 2010. All rights reserved.
 *
 * BY OPENING THIS FILE, RECEIVER HEREBY UNEQUIVOCALLY ACKNOWLEDGES AND AGREES
 * THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK SOFTWARE")
 * RECEIVED FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO RECEIVER
 * ON AN "AS-IS" BASIS ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL
 * WARRANTIES, EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE IMPLIED
 * WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE OR
 * NONINFRINGEMENT. NEITHER DOES MEDIATEK PROVIDE ANY WARRANTY WHATSOEVER WITH
 * RESPECT TO THE SOFTWARE OF ANY THIRD PARTY WHICH MAY BE USED BY,
 * INCORPORATED IN, OR SUPPLIED WITH THE MEDIATEK SOFTWARE, AND RECEIVER AGREES
 * TO LOOK ONLY TO SUCH THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO.
 * RECEIVER EXPRESSLY ACKNOWLEDGES THAT IT IS RECEIVER'S SOLE RESPONSIBILITY TO
 * OBTAIN FROM ANY THIRD PARTY ALL PROPER LICENSES CONTAINED IN MEDIATEK
 * SOFTWARE. MEDIATEK SHALL ALSO NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE
 * RELEASES MADE TO RECEIVER'S SPECIFICATION OR TO CONFORM TO A PARTICULAR
 * STANDARD OR OPEN FORUM. RECEIVER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S
 * ENTIRE AND CUMULATIVE LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE
 * RELEASED HEREUNDER WILL BE, AT MEDIATEK'S OPTION, TO REVISE OR REPLACE THE
 * MEDIATEK SOFTWARE AT ISSUE, OR REFUND ANY SOFTWARE LICENSE FEES OR SERVICE
 * CHARGE PAID BY RECEIVER TO MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 * The following software/firmware and/or related documentation ("MediaTek
 * Software") have been modified by MediaTek Inc. All revisions are subject to
 * any receiver's applicable license agreements with MediaTek Inc.
 */

#ifndef INCLUDE_MTKCAM_INTERFACES_FEATUREPOLICY_FEATURE_DB_HANDLER_H_
#define INCLUDE_MTKCAM_INTERFACES_FEATUREPOLICY_FEATURE_DB_HANDLER_H_

#define LOG_TAG "FeaturePolicy_DBHandler"

#include "mtkcam-interfaces/feature/featurepolicy/db_handler.h"

#include "mtkcam-interfaces/def/common.h"
#include "mtkcam-interfaces/utils/std/Log.h"
#include "mtkcam-interfaces/utils/std/Trace.h"
#include "mtkcam-interfaces/utils/std/ULog.h"
#include "BasicModule/db_Type.h"
#include "SQLiteModule/sqlitemod_Function.h"
#include "isp_tuning/ver1/isp_tuning_custom.h"
#include "tuning_mapping/cam_idx_struct_ext.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_FEATURE_SETTING_POLICY);

#define FSPS_DO(cmd) \
  do {               \
    cmd;             \
  } while (0)

#define FSPS_LOG(lv, fmt, arg...) CAM_ULOGM##lv("[%s]" fmt, __FUNCTION__, ##arg)

#define MY_LOGV(fmt, arg...) FSPS_DO(FSPS_LOG(V, fmt, ##arg))
#define MY_LOGD(fmt, arg...) FSPS_DO(FSPS_LOG(D, fmt, ##arg))
#define MY_LOGI(fmt, arg...) FSPS_DO(FSPS_LOG(I, fmt, ##arg))
#define MY_LOGW(fmt, arg...) FSPS_DO(FSPS_LOG(W, fmt, ##arg))
#define MY_LOGE(fmt, arg...) FSPS_DO(FSPS_LOG(E, fmt, ##arg))
#define MY_LOGA(fmt, arg...) FSPS_DO(FSPS_LOG(_FATAL, fmt, ##arg))
#define MY_LOGF(fmt, arg...) FSPS_DO(FSPS_LOG(_FATAL, fmt, ##arg))

#define MY_LOGD_IF(c, fmt, arg...) FSPS_DO(if (c) FSPS_LOG(D, fmt, ##arg))
#define MY_LOGI_IF(c, fmt, arg...) FSPS_DO(if (c) FSPS_LOG(I, fmt, ##arg))
#define MY_LOGW_IF(c, fmt, arg...) FSPS_DO(if (c) FSPS_LOG(W, fmt, ##arg))
#define MY_LOGE_IF(c, fmt, arg...) FSPS_DO(if (c) FSPS_LOG(E, fmt, ##arg))
#define MY_LOGF_IF(c, fmt, arg...) FSPS_DO(if (c) FSPS_LOG(_FATAL, fmt, ##arg))

#define MY_TRACE_API_LIFE() CAM_ULOGM_APILIFE()
#define MY_TRACE_FUNC_LIFE() CAM_ULOGM_FUNCLIFE()
#define MY_TRACE_TAG_LIFE(name) CAM_ULOGM_TAGLIFE(name)

/*******************************************************************************
 *
 ********************************************************************************/

namespace NSCam {
namespace FeaturePolicy {

std::mutex DBHandler::mMutex;

DBHandler* DBHandler::create() {
  MY_TRACE_API_LIFE();

  std::lock_guard<std::mutex> lock(mMutex);

  static DBHandler dbHandler;

  return &dbHandler;
}

DBHandler::DBHandler() {
  MY_TRACE_API_LIFE();
  if (mHandle == nullptr) {
    FeaturePolicy_FuncSet funcSet = {0, 0, 0};
    pipeline_db_config dbConfig = {0};
    const char* pathInstall = IspTuningCustom::GET_CAMERA_DB_PATH();
    dbConfig.map_db_path = sqlitemod::getDBPathFromInstall(pathInstall);
    dbConfig.param_db_path =
        sqlitemod::getDBPathFromInstall<db_kIdx_pipeline>(pathInstall);
    mHandle = FeaturePolicy_Create(&funcSet, &dbConfig,
                                   const_cast<char*>(mName.c_str()));
  }
}

DBHandler::~DBHandler() {
  MY_TRACE_API_LIFE();

  std::lock_guard<std::mutex> lock(mMutex);

  if (mHandle != nullptr) {
    FeaturePolicy_Destory(mHandle);
  }
}

void* DBHandler::loadData(const pipeline_db_ParamMap& in,
                          pipeline_db_query_enum entry) {
  MY_TRACE_API_LIFE();

  std::lock_guard<std::mutex> lock(mMutex);

  if (mHandle != nullptr) {
    return FeaturePolicy_DB_LoadData(mHandle, &in, sizeof(in), entry);
  }
  return nullptr;
}

};  // namespace FeaturePolicy
};  // namespace NSCam

#endif  // INCLUDE_MTKCAM_INTERFACES_FEATUREPOLICY_FEATURE_DB_HANDLER_H_
