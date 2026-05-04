/* Copyright Statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein
 * is confidential and proprietary to MediaTek Inc. and/or its licensors.
 * Without the prior written permission of MediaTek inc. and/or its licensors,
 * any reproduction, modification, use or disclosure of MediaTek Software,
 * and information contained herein, in whole or in part, shall be strictly
 * prohibited.
 *
 * MediaTek Inc. (C) 2022. All rights reserved.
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
#define LOG_TAG "LPNRCore"
// c style
#include <memory>
// c++ style
#include <cmath>
#include "mtkcam-core/feature/lpnr/isp7sp/ILpnr.h"
#include "mtkcam-interfaces/utils/debug/Properties.h"
#include "mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h"
#include "mtkcam-interfaces/utils/metadata/client/mtk_metadata_tag.h"
#include "mtkcam-interfaces/utils/metadata/IMetadata.h"
#include "mtkcam-interfaces/utils/ScenarioRecorder/IScenarioRecorder.h"
#include "mtkcam-interfaces/utils/std/Log.h"
#include "mtkcam-interfaces/utils/std/ULog.h"
#include "mtkcam-interfaces/hw/sensor/IHalSensor.h"
#include "mtkcam-core/utils/mapping_mgr/cam_idx_mgr.h"
#include "mtkcam-interfaces/thirdparty/customer/customer_feature_type.h"

// Sandbox IPC
#include <NvBufIPCClient.h>
#include "mtkcam-core/feature/featurePipe/CaptureTuningProvider.h"
#include "BasicModule/auto/isp/isp_db_Type.h"
// ----------------------------------------------------------------------------
// MY_LOG
// ----------------------------------------------------------------------------
CAM_ULOG_DECLARE_MODULE_ID(MOD_P2_CAPTURE_LIB_LPNR);
#define MY_LOGV(fmt, arg...) \
  CAM_ULOGMV("(%d)[%s] " fmt, ::gettid(), __FUNCTION__, ##arg)
#define MY_LOGD(fmt, arg...) \
  CAM_ULOGMD("(%d)[%s] " fmt, ::gettid(), __FUNCTION__, ##arg)
#define MY_LOGI(fmt, arg...) \
  CAM_ULOGMI("(%d)[%s] " fmt, ::gettid(), __FUNCTION__, ##arg)
#define MY_LOGW(fmt, arg...) \
  CAM_ULOGMW("(%d)[%s] " fmt, ::gettid(), __FUNCTION__, ##arg)
#define MY_LOGE(fmt, arg...) \
  CAM_ULOGME("(%d)[%s] " fmt, ::gettid(), __FUNCTION__, ##arg)
#define MY_LOGF(fmt, arg...) CAM_ULOGM_FATAL("[%s] " fmt, __FUNCTION__, ##arg)

#if (MTKCAM_HAVE_AEE_FEATURE == 1)
#include "mtkcam-interfaces/utils/std/Aee.h"

#define MY_LOGA(fmt, arg...)                                            \
  do {                                                                  \
    MY_LOGE("ASSERT(" fmt ")", ##arg);                                  \
    NSCam::Utils::Aee::triggerAeeException(LOG_TAG, NULL, fmt, ##arg);  \
    int err = raise(SIGKILL);                                           \
    if (err != 0) {                                                     \
      MY_LOGE("raise SIGKILL fail! err:%d(%s)", err, ::strerror(-err)); \
    }                                                                   \
  } while (0)
#else
#define MY_LOGA(fmt, arg...)           \
  do {                                 \
    MY_LOGE("ASSERT(" fmt ")", ##arg); \
  } while (0)
#endif

//
#define MY_LOGV_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGV(__VA_ARGS__);   \
    }                         \
  } while (0)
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
#define MY_LOGA_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGA(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGF_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGF(__VA_ARGS__);   \
    }                         \
  } while (0)
//
using NSCam::IMetadata;
using NSCam::TuningUtils::scenariorecorder::DebugSerialNumInfo;
using NSCam::TuningUtils::scenariorecorder::DecisionInput;
using NSCam::TuningUtils::scenariorecorder::DecisionParam;
using NSCam::TuningUtils::scenariorecorder::ExecResultInput;
using NSCam::TuningUtils::scenariorecorder::DecisionType;
using NSCam::TuningUtils::scenariorecorder::ResultParam;
using NSCam::TuningUtils::scenariorecorder::UserStaticInfo;
using NSCam::TuningUtils::scenariorecorder::DecisionType::DECISION_ATMS;
using NSCam::TuningUtils::scenariorecorder::DecisionType::DECISION_FEATURE;
using NSCam::TuningUtils::scenariorecorder::DecisionType::DECISION_ISP_FLOW;
using NSCam::IHalSensorList;
using NSCam::NSCamFeature::NSFeaturePipe::NSCapture::CaptureTuningProvider;
using NSCam::NSPipelinePlugin::TP_FEATURE_HDR;
using NSCam::NSPipelinePlugin::TP_FEATURE_HDR_DC;

#define LIKELY(exp) (__builtin_expect(!!(exp), true))
#define UNLIKELY(exp) (__builtin_expect(!!(exp), false))

#define IF_WRITE_DECISION_RECORD_INTO_FILE(cond, _Param, Meta, type, _fmt, \
                                           _args...)                       \
  do {                                                                     \
    if ((cond)) {                                                          \
      auto cpy_Param = _Param;                                             \
      cpy_Param.decisionType = type;                                       \
      WRITE_DECISION_LOG_INTO_FILE(Meta, cpy_Param, _fmt, ##_args);        \
    }                                                                      \
  } while (0)

#define IF_WRITE_RESULT_RECORD_INTO_FILE(cond, tohead, _Param, Meta, type, \
                                        _fmt, _args...)                    \
  do {                                                                     \
    if ((cond)) {                                                          \
      auto cpy_Param = _Param;                                             \
      cpy_Param.decisionType = type;                                       \
      cpy_Param.writeToHeadline = tohead;                                  \
      WRITE_EXECUTION_LOG_INTO_FILE(Meta, cpy_Param, _fmt, ##_args);       \
    }                                                                      \
  } while (0)

auto isLPNRenable(enum LPNRMODE mode) -> bool {
  return (LPNRMODE_HIGH_ISO >= mode && mode > LPNRMODE_OFF);
}

auto initDecisionInput(const MINT32& openId,
                       const IMetadata& halMeta,
                       DecisionInput* decInput) -> void {
  MINT32 MagicNo = 0;
  if (!IMetadata::getEntry<MINT32>(&halMeta, MTK_P1NODE_PROCESSOR_MAGICNUM,
                                   MagicNo)) {
    MY_LOGD("cannot get MagicNo");
  }

  UserStaticInfo& staticInfo = decInput->staticInfo;
  staticInfo.sensorId = openId;
  staticInfo.moduleId = NSCam::Utils::ULog::MOD_P2_CAPTURE_LIB_LPNR;
  decInput->magicNum = MagicNo;
  decInput->decisionType = DECISION_FEATURE;
  decInput->isCapture = true;
  return;
}

auto initExecResultInput(const MINT32& openId,
                         const IMetadata& halMeta,
                         ExecResultInput* ResInput) -> void {
  MINT32 MagicNo = 0;
  if (!IMetadata::getEntry<MINT32>(&halMeta, MTK_P1NODE_PROCESSOR_MAGICNUM,
                                   MagicNo)) {
    MY_LOGD("cannot get MagicNo");
  }

  UserStaticInfo& staticInfo = ResInput->staticInfo;
  staticInfo.sensorId = openId;
  staticInfo.moduleId = NSCam::Utils::ULog::MOD_P2_CAPTURE_LIB_LPNR;
  ResInput->magicNum = MagicNo;
  ResInput->decisionType = DECISION_FEATURE;
  ResInput->writeToHeadline = false;
  ResInput->isCapture = true;
  return;
}

auto getLPNRMode(LPNRModeParam param) -> struct LPNRModeResult {
  LPNRModeResult lpnrModeRes {};
  LPNRMODE lpnrmode = LPNRMODE_OFF;
  MUINT32 scaleLayer = 4;
  MUINT32 subScaleLayer = 4;
  bool bNeedRecorder = param.isNeedRecorder;
  bool bWriteToHeadline = true;
  MSize inImgSize = param.inImgSize;
  MSize inSubImgSize = param.inSubImgSize;
  bool isRgbwIn = param.isRgbwIn;
  bool isRawIn = param.inputType == 0;
  bool isYuvRep = param.inputType == 1;
  bool isRgbIn = param.inputType == 2;
  bool isFR = param.isFR;


  IMetadata* pAppMeta = param.pAppMeta;
  IMetadata* pHalMeta = param.pHalMeta;
  IMetadata* pDynMeta = param.pDynMeta;
  IMetadata* pHalMeta2 = param.pHalMeta2;
  IMetadata* pDynMeta2 = param.pDynMeta2;
  DecisionInput decInput = {};
  initDecisionInput(param.openId, *pHalMeta, &decInput);
  ExecResultInput resInput = {};
  initExecResultInput(param.openId, *pHalMeta, &resInput);

  int low_threshold = 0;
  int high_threshold = 0;
  MINT32 iso = 0;
  MINT32 magic = 0;
  IMetadata::getEntry<MINT32>(pDynMeta, MTK_SENSOR_SENSITIVITY, iso);
  IMetadata::getEntry<MINT32>(pHalMeta, MTK_P1NODE_PROCESSOR_MAGICNUM, magic);

  auto tuningProvider = std::make_shared<CaptureTuningProvider>(param.openId);
  if (UNLIKELY(tuningProvider == nullptr || tuningProvider.get() == nullptr)) {
    MY_LOGA("Cannot get capture tuning provider");
    return lpnrModeRes;
  }
  auto tuningLpnrParam =
    tuningProvider->query<isp_lpnrthres_Param>(pHalMeta, EStage_TR_R2Y, false,
        pAppMeta);

  if (tuningLpnrParam.get() != nullptr) {
    low_threshold = tuningLpnrParam->LPNR_ISO_LOW_TH;
    high_threshold = tuningLpnrParam->LPNR_ISO_HIGH_TH;

    MY_LOGD("low threshold:%d high threshold:%d iso:%d, magic:%d",
                                                    low_threshold,
                                                    high_threshold,
                                                    iso, magic);
    if (iso < low_threshold) {
      MY_LOGD("Disable LPNR because iso is not greater than low threshold");
      lpnrmode = LPNRMODE_OFF;
      IF_WRITE_DECISION_RECORD_INTO_FILE(
        bNeedRecorder, decInput, pHalMeta, DECISION_FEATURE,
        "iso(%d) < %d, LPNR is OFF", iso, low_threshold);
    } else if (iso < high_threshold) {
      MY_LOGD("Low ISO LPNR because iso is not greater than high threshold");
      lpnrmode = LPNRMODE_LOW_ISO;
      IF_WRITE_DECISION_RECORD_INTO_FILE(
        bNeedRecorder, decInput, pHalMeta, DECISION_FEATURE,
        "iso(%d) < %d, LPNR is LOW ISO", iso, high_threshold);
    } else {
      MY_LOGD("High ISO LPNR because iso is greater than high threshold");
      lpnrmode = LPNRMODE_HIGH_ISO;
      IF_WRITE_DECISION_RECORD_INTO_FILE(
        bNeedRecorder, decInput, pHalMeta, DECISION_FEATURE,
        "iso(%d) >= %d, LPNR is HIGH ISO", iso, high_threshold);
    }
  } else {
    MY_LOGE("Disable LPNR because of DB pointer is null");
    lpnrmode = LPNRMODE_OFF;
    IF_WRITE_DECISION_RECORD_INTO_FILE(
      bNeedRecorder, decInput, pHalMeta, DECISION_FEATURE,
      "Disable LPNR because of DB pointer is null");
  }

  MINT32 hintForSigleYuvNr = -1;
  if (IMetadata::getEntry<MINT32>(pAppMeta,
                                  MTK_CONTROL_CAPTURE_SINGLE_YUV_NR,
                                  hintForSigleYuvNr)) {
    MY_LOGD("get single YUV NR Mode(%d)", hintForSigleYuvNr);
    // 0: off / 1: on(low iso mode or high iso mode) / 2: off or low iso mode
    if (hintForSigleYuvNr == 0) {
      // disable NR
      lpnrmode = LPNRMODE_OFF;
      MY_LOGD("Disable LPNR because NR tag is off");
      IF_WRITE_DECISION_RECORD_INTO_FILE(
        bNeedRecorder, decInput, pHalMeta, DECISION_FEATURE,
        "APP metadata asks LPNR to be off, LPNR is OFF");
    } else if (hintForSigleYuvNr == 1) {
      // not to disable NR, if previous condition is off,
      // then force to be low iso mode
      if (lpnrmode == LPNRMODE_OFF) {
        lpnrmode = LPNRMODE_LOW_ISO;
      }
      MY_LOGD("Keep LPNR ON because NR tag is ON");
      IF_WRITE_DECISION_RECORD_INTO_FILE(
        bNeedRecorder, decInput, pHalMeta, DECISION_FEATURE,
        "APP metadata asks LPNR to be on, LPNR is ON");
    } else if (hintForSigleYuvNr == 2) {
      // performance mode, if previous condition is high iso mode,
      // then force to be low iso mode
      if (lpnrmode == LPNRMODE_HIGH_ISO) {
        lpnrmode = LPNRMODE_LOW_ISO;
      }
      MY_LOGD("LPNR mode is %d because NR tag is performance mode",
               static_cast<int>(lpnrmode));
      IF_WRITE_DECISION_RECORD_INTO_FILE(
        bNeedRecorder, decInput, pHalMeta, DECISION_FEATURE,
        "APP metadata asks LPNR to be performance mode, LPNR is %s",
        lpnrmode == LPNRMODE_LOW_ISO ? "LOW ISO":"OFF");
    }
  }
  if (isYuvRep && (hintForSigleYuvNr >= 1 || !param.isISPHidl)) {
    // yuv reprocess with single nr process
    MY_LOGD("LPNR mode is %d because it is yuv reprocess lpnr mode",
            static_cast<int>(lpnrmode));
    IF_WRITE_DECISION_RECORD_INTO_FILE(
      bNeedRecorder, decInput, pHalMeta, DECISION_FEATURE,
      "It is Yuv Reprocess, LPNR is YUV mode");
  } else if (isYuvRep) {
    // default yuv reprocess without single nr process
    lpnrmode = LPNRMODE_OFF;
    MY_LOGD("LPNR mode is %d because it is yuv reprocess default mode",
            static_cast<int>(lpnrmode));
    IF_WRITE_DECISION_RECORD_INTO_FILE(
      bNeedRecorder, decInput, pHalMeta, DECISION_FEATURE,
      "It is default Yuv Reprocess, LPNR is OFF mode");
  }

  MINT64 feature = 0;
  IMetadata::getEntry<MINT64>(pHalMeta, MTK_FEATURE_CAPTURE, feature);
  if (feature & TP_FEATURE_HDR || feature & TP_FEATURE_HDR_DC) {
    // temporarily fix tp hdr to simple cap
    lpnrmode = LPNRMODE_OFF;
    MY_LOGD("LPNR mode is %d because it is hdr mode",
            static_cast<int>(lpnrmode));
  }

  MUINT8 captureIntent = 0;
  IMetadata::getEntry<MUINT8>(pAppMeta,
                              MTK_CONTROL_CAPTURE_INTENT, captureIntent);
  if (captureIntent == MTK_CONTROL_CAPTURE_INTENT_MANUAL) {
    // basic processing for manual intent
    lpnrmode = LPNRMODE_LOW_ISO;
    MY_LOGD("LPNR mode is %d because it is manual mode",
            static_cast<int>(lpnrmode));
  }

  // -1: auto 0: simple capture 1:low iso mode 2: high iso mode
  int debugR2YLpnrMode = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.camera.lpnr.mode", -1);
  // -1: auto 0: simple capture 1:low iso mode
  int debugYuvRepLpnrMode = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.camera.lpnr.yuvrep.mode", -1);

  int debugLpnrMode = isYuvRep ? debugYuvRepLpnrMode : debugR2YLpnrMode;
  if (debugLpnrMode != -1) {
    MY_LOGD("set debug LPNR to mode(%d)", debugLpnrMode);
    lpnrmode = static_cast<LPNRMODE>(debugLpnrMode);
    IF_WRITE_DECISION_RECORD_INTO_FILE(
      bNeedRecorder, decInput, pHalMeta, DECISION_FEATURE,
      "set debug LPNR to mode(%d)", debugLpnrMode);
  }

  if (lpnrmode == LPNRMODE_OFF) {
    IF_WRITE_RESULT_RECORD_INTO_FILE(
                        bNeedRecorder,
                        bWriteToHeadline,
                        resInput,
                        pHalMeta,
                        DECISION_FEATURE,
                        "mode: lpnr_off-none");
    IF_WRITE_DECISION_RECORD_INTO_FILE(
                        bNeedRecorder,
                        decInput,
                        pHalMeta,
                        DECISION_FEATURE,
                        "LPNR is disable, current mode is simple capture");
  } else if (isRgbwIn == true) {
    IF_WRITE_RESULT_RECORD_INTO_FILE(
                        bNeedRecorder,
                        bWriteToHeadline,
                        resInput,
                        pHalMeta,
                        DECISION_FEATURE,
                        "mode: rgbwm-%s", (lpnrmode == LPNRMODE_LOW_ISO) ?
                                          "low_iso" : "high_iso");
    IF_WRITE_DECISION_RECORD_INTO_FILE(
      bNeedRecorder, decInput, pHalMeta, DECISION_FEATURE,
      "LPNR is enable, current mode is rgbw in lpnr");
  } else if (isYuvRep == true) {
    IF_WRITE_RESULT_RECORD_INTO_FILE(
                        bNeedRecorder,
                        bWriteToHeadline,
                        resInput,
                        pHalMeta,
                        DECISION_FEATURE,
                        "mode: yuv-%s", (lpnrmode == LPNRMODE_LOW_ISO) ?
                                        "low_iso" : "high_iso");
    IF_WRITE_DECISION_RECORD_INTO_FILE(
      bNeedRecorder, decInput, pHalMeta, DECISION_FEATURE,
      "LPNR is enable, current mode is yuv in lpnr");
  }  else if (isRgbIn == true) {
    IF_WRITE_RESULT_RECORD_INTO_FILE(
                        bNeedRecorder,
                        bWriteToHeadline,
                        resInput,
                        pHalMeta,
                        DECISION_FEATURE,
                        "mode: rgb-%s", (lpnrmode == LPNRMODE_LOW_ISO) ?
                                        "low_iso" : "high_iso");
    IF_WRITE_DECISION_RECORD_INTO_FILE(
      bNeedRecorder, decInput, pHalMeta, DECISION_FEATURE,
      "LPNR is enable, current mode is rgb in lpnr");
  } else if (isRawIn == true) {
    IF_WRITE_RESULT_RECORD_INTO_FILE(
                        bNeedRecorder,
                        bWriteToHeadline,
                        resInput,
                        pHalMeta,
                        DECISION_FEATURE,
                        "mode: raw%s-%s", (isFR) ? "_FR" : ""
                                        , (lpnrmode == LPNRMODE_LOW_ISO) ?
                                          "low_iso" : "high_iso");
    IF_WRITE_DECISION_RECORD_INTO_FILE(
      bNeedRecorder, decInput, pHalMeta, DECISION_FEATURE,
      "LPNR is enable, current mode is raw in lpnr");
  }

  // get main/sub cam scaleLayer
  auto checkScaleLayer = [](MUINT32 scale, const MSize &size) -> MUINT32 {
    // HW limit: W and H must > 20, or decrease the scaleLayer
    if (size.w == 0 || size.h == 0) {
      MY_LOGI("Input image size is 0. Set scaleLayer: 4");
      return 4;
    }
    int tmpW = size.w;
    int tmpH = size.h;
    for (int i = 1; i <= scale; i++) {
      tmpW /= 4;
      tmpH /= 4;
      if (tmpW <20 || tmpH <20) {
        return (i == 1 ? 4 : i);
      }
    }
    return scale;
  };

  scaleLayer = tuningLpnrParam->LPNR_TOTAL_SCALE_NUM;
  MUINT32 oldScaleLayer = scaleLayer;
  scaleLayer = checkScaleLayer(scaleLayer, inImgSize);
  MY_LOGI("old scaleLayer: %u, new scaleLayer: %u", oldScaleLayer, scaleLayer);

  if (param.subOpenId >= 0) {
    auto subTuningProvider =
        std::make_shared<CaptureTuningProvider>(param.subOpenId);
    if (UNLIKELY(subTuningProvider == nullptr ||
        subTuningProvider.get() == nullptr)) {
      MY_LOGA("Cannot get capture subTuningProvider");
      return lpnrModeRes;
    }
    auto subTuningLpnrParam =
      subTuningProvider->query<isp_lpnrthres_Param>(pHalMeta2, EStage_TR_R2Y,
          false, pAppMeta);
    subScaleLayer = subTuningLpnrParam->LPNR_TOTAL_SCALE_NUM;
    MUINT32 oldSubScaleLayer = subScaleLayer;
    subScaleLayer = checkScaleLayer(subScaleLayer, inSubImgSize);
    lpnrModeRes.subScaleLayer = subScaleLayer;
    MY_LOGI("old scaleLayer: %u, new scaleLayer: %u", oldSubScaleLayer,
        subScaleLayer);
  }

  lpnrModeRes.lpnrMode = lpnrmode;
  lpnrModeRes.scaleLayer = scaleLayer;
  lpnrModeRes.low_threshold = low_threshold;
  lpnrModeRes.high_threshold = high_threshold;

  return lpnrModeRes;
}

auto getScaledSize(int size) -> int {
  size = ceil(static_cast<float>(size) / 4);
  if (size % 2 != 0)
    size += 1;
  return size;
}
