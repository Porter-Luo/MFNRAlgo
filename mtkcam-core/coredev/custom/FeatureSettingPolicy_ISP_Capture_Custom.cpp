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
 * MediaTek Inc. (C) 2020. All rights reserved.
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
#define LOG_TAG "mtkcam-FeatureSettingPolicy_ISP"

#include <memory>
#include <vector>

#include "coredev/FeatureSettingPolicy_ISP.h"
#include "MyUtils.h"
#include "mtkcam-interfaces/utils/std/Log.h"
#include "mtkcam-interfaces/utils/std/Trace.h"
#include "mtkcam-interfaces/utils/std/ULog.h"
#include "isp_tuning/ver1/isp_tuning_custom.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_FEATURE_SETTING_POLICY);

#define likely(exp) (__builtin_expect(!!(exp), true))
#define unlikely(exp) (__builtin_expect(!!(exp), false))

/******************************************************************************
 *
 ******************************************************************************/
#define MY_LOGV(fmt, arg...) CAM_ULOGMV("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGD(fmt, arg...) CAM_ULOGMD("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGI(fmt, arg...) CAM_ULOGMI("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGW(fmt, arg...) CAM_ULOGMW("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGE(fmt, arg...) CAM_ULOGME("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGF(fmt, arg...) CAM_ULOGM_FATAL("[%s] " fmt, __FUNCTION__, ##arg)
//
#define MY_LOGD_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGD(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGI_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGI(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGW_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGW(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGE_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGE(__VA_ARGS__);   \
    }                         \
  } while (0)

#define SENSOR_INDEX_MAIN (0)
#define SENSOR_INDEX_SUB1 (1)

// disable thsi flag before MP
#define DEBUG_FEATURE_SETTING_POLICY (0)

using NSCam::TuningUtils::scenariorecorder::ExecResultInput;
using NSCam::TuningUtils::scenariorecorder::IScenarioRecorder;
using NSCam::TuningUtils::scenariorecorder::DECISION_FEATURE;

#define WRITE_SCENARIO_RECORDER_RESULT(out, toHeadline, fmt, arg...) \
{                                                                    \
    char log[1024];                                                  \
    snprintf(log, sizeof(log), fmt, ##arg);                          \
    writeScenarioRecorderResult(out, log, toHeadline);               \
}

#define WRITE_SCENARIO_RESULT_DEFAULT(out, fmt, arg...) \
  WRITE_SCENARIO_RECORDER_RESULT(out, false, fmt, ##arg)

#define WRITE_SCENARIO_RESULT_HEADLINE(out, fmt, arg...) \
  WRITE_SCENARIO_RECORDER_RESULT(out, true, fmt, ##arg)

/******************************************************************************
 *
 ******************************************************************************/
namespace NSCam {
namespace v3 {
namespace pipeline {
namespace policy {
namespace featuresetting_isp {

auto FeatureSettingPolicy_ISP::getCaptureCustomDBSetting(
                        RequestParams* requestParams) -> bool {
  CAM_ULOGM_APILIFE();
  MY_LOGD_IF(mbDebug, "set custom db setting");

  IMetadata* pAppControl = requestParams->pRequest_AppControl;
  IMetadata* pAppResult = requestParams->pRequest_AppResult;
  IMetadata* pHalResult = requestParams->pRequest_HalResult;

  auto pOutAppMetadata = std::make_shared<IMetadata>();
  auto pOutHalMetadata = std::make_shared<IMetadata>();

/*
    auto isp_tuning_cust =
                          NSIspTuning::IspTuningCustom::createInstance(0, 0, 0);
    isp_tuning_cust->mtk_db_key_metadata_remapping(
                                  pHalResult, pAppControl,
                                  pOutHalMetadata.get(), pOutAppMetadata.get());
    // add output result to input
    MY_LOGI("origin app metasize(%u), additonal app metasize(%u)"
            "origin hal metasize(%u), additonal hal metasize(%u)",
             pAppControl->count(), pOutAppMetadata->count(),
             pHalResult->count(), pOutHalMetadata->count());
    *pAppControl += *pOutAppMetadata;
    *pHalResult += *pOutHalMetadata;
*/
  return true;
}

};  // namespace featuresetting_isp
};  // namespace policy
};  // namespace pipeline
};  // namespace v3
};  // namespace NSCam
