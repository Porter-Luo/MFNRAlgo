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
 * MediaTek Inc. (C) 2018. All rights reserved.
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
#include <2.0/BssCore.h>

#define LOG_TAG "BssCore"

#include <mtkcam-interfaces/utils/std/ULog.h>

#include <custom/debug_exif/dbg_exif_param.h>
#include <custom/feature/mfnr/camera_custom_mfll.h>
#include <mtkcam-interfaces/feature/lmv/lmv_ext.h>
#include <mtkcam-interfaces/utils/debug/Properties.h>

#include <MTKBss.h>
#include <mtkcam-interfaces/utils/TuningUtils/CommonRule.h>
#include <mtkcam-interfaces/utils/TuningUtils/FileDumpNamingRule.h>
#include <mtkcam-interfaces/utils/TuningUtils/FileReadRule.h>
#include <mtkcam-interfaces/utils/cat/CamAutoTestLogger.h>
#include <mtkcam-interfaces/utils/ndd/INdd.h>
#include <mtkcam-interfaces/utils/std/Misc.h>
#include <mtkcam-interfaces/utils/std/Trace.h>

#include <mtkcam-interfaces/aaahal/aaa_hal_ctrl/IHal3ACommon.h>

// ISP7sp
#include <mtkcam-core/feature/aicapture/76/type.h>

#include <string>
#include <tuple>
#include <algorithm>
#include <fstream>
#include <sstream>
#include <utility>

#include "./mtk_sub_feature_type.h"

using NSCam::NSCamFeature::NSFeaturePipe::NSCapture::CaptureTuningProvider;
using mtk::hal3a::mtk_hal3a_ae_info;

#if (MTKCAM_HAVE_AEE_FEATURE == 1)
#include <mtkcam-interfaces/utils/std/Aee.h>
#define AEE_WARNING_BSSCORE(error_log)                              \
  do {                                                              \
    NSCam::Utils::Aee::triggerAeeWarning(LOG_TAG, NULL, error_log); \
  } while (0)
#else  // MTKCAM_HAVE_AEE_FEATURE != 1
#define AEE_WARNING_BSSCORE(error_log)             \
  do {                                             \
    CAM_ULOGME("%s: %s", __FUNCTION__, error_log); \
  } while (0)
#endif  // MTKCAM_HAVE_AEE_FEATURE
//
#define MFLLBSS_FILE_PATH_LEN_MAX 512
//
#define MFLLBSS_DUMP_PATH "/data/vendor/camera_dump/"
#define MFLLBSS_DUMP_FD_FILENAME "fd-data.log"
#define MFLLBSS_DUMP_BSS_PARAM_FILENAME "bss-param.bin"
#define MFLLBSS_DUMP_BSS_IN_FILENAME "bss-in.bin"
#define MFLLBSS_DUMP_BSS_OUT_FILENAME "bss-out.bin"

// describes that how many frames we update to exif,
#define MFLLBSS_FD_RECT0_FRAME_COUNT 8
// describes that how many fd rect0 info we need at a frame,
#define MFLLBSS_FD_RECT0_PER_FRAME 4

#ifndef MFLL_ALGO_THREADS_PRIORITY
#define MFLL_ALGO_THREADS_PRIORITY 0
#endif

/*
 *  Tuning Param for BSS ALG.
 *  Should not be configure by customer
 */

static const int MF_BSS_VER = 2;
static const int MF_BSS_ON = 1;
static const int MF_BSS_ROI_PERCENTAGE = 95;

CAM_ULOG_DECLARE_MODULE_ID(MOD_P2_CAPTURE_LIB_BSS);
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

#define __DEBUG  // enable debug
#ifdef __DEBUG
#define FUNCTION_SCOPE                                                       \
  auto __scope_logger__ = [](char const* f) -> std::shared_ptr<const char> { \
    MY_LOGD("(%d)[%s] + ", ::gettid(), f);                                   \
    return std::shared_ptr<const char>(                                      \
        f, [](char const* p) { MY_LOGD("(%d)[%s] -", ::gettid(), p); });     \
  }(__FUNCTION__)
#else
#define FUNCTION_SCOPE
#endif  // __DEBUG

#ifdef MY_LIKELY
#undef MY_LIKELY
#endif
#define MY_LIKELY(x) __builtin_expect(!!(x), 1)

#ifdef MY_UNLIKELY
#undef MY_UNLIKELY
#endif
#define MY_UNLIKELY(x) __builtin_expect(!!(x), 0)

#define MY_DBG_COND(level) __builtin_expect(mDebugLevel >= level, false)
#define MY_LOGD3(...)       \
  do {                      \
    if (MY_DBG_COND(3))     \
      MY_LOGD(__VA_ARGS__); \
  } while (0)

#include <mtkcam-interfaces/thirdparty/plugin/PipelinePluginType.h>

#define CHECK_OBJECT(x)              \
  do {                               \
    if (x == nullptr) {              \
      MY_LOGE("Null %s Object", #x); \
      return -MFALSE;                \
    }                                \
  } while (0)

MINT32 gAIHDRBssEv = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.camera.aihdr.bss.ev", -1);

template <typename T>
inline MBOOL tryGetMetadata(const NSCam::IMetadata* pMetadata,
                            MUINT32 const tag,
                            T& rVal) {
  if (pMetadata == NULL) {
    MY_LOGW("pMetadata == NULL");
    return MFALSE;
  }
  //
  NSCam::IMetadata::IEntry entry = pMetadata->entryFor(tag);
  if (!entry.isEmpty()) {
    rVal = entry.itemAt(0, NSCam::Type2Type<T>());
    return MTRUE;
  }
  return MFALSE;
}

std::mutex BSScore::IBssCore::m_doBssMx;

std::shared_ptr<BSScore::IBssCore> BSScore::IBssCore::createInstance(void) {
  std::shared_ptr<BSScore::IBssCore> pBssCore =
      std::make_shared<BSScore::BssCore>();
  return pBssCore;
}

MVOID BSScore::BssCore::Init(MINT32 SensorIndex) {
  mSensorIndex = SensorIndex;
  mPerfCtrler = CapturePerfCtrler::createInstance("bss",
          CapturePerfCtrler::kBoostCPU | CapturePerfCtrler::kBoostDRAM);
  MY_LOGD("BssCore init with openID: %d", mSensorIndex);
  mbssTuningUtils = BSScore::IBssTuningUtils::createInstance(mSensorIndex,
      mbssMode);
}

BSScore::BssCore::BssCore()
    : mDebugLevel(0),
      mMfnrQueryIndex(1),
      mMfnrDecisionIso(-1),
      mSensorIndex(-1),
      mbssMode(BSScore::BssMode_Normal) {
  mDebugDump = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.camera.bss.dump", 0);
  mEnableBSSOrdering = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.camera.bss.enable", 1);
  mDebugDrop = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.camera.bss.drop", -1);
  mDebugLoadIn = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.camera.dumpin.en", -1);
  mDebugLevel =
      NSCam::Utils::Properties::property_get_int32("vendor.mfll.log_level", -1);
  mDebugLevel = std::max(NSCam::Utils::Properties::property_get_int32(
                             "vendor.debug.camera.bss.log", mDebugLevel),
                         mDebugLevel);
  mEnableZipwithBss = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.camera.bss.zip.left", -1);

  mIsDownSample = MFALSE;
  MY_LOGD("BssCore 2.0, DebugDump=%d EnableBSSOrdering=%d "
          "DebugDrop=%d DebugLoadIn=%d",
          mDebugDump, mEnableBSSOrdering, mDebugDrop, mDebugLoadIn);
}

BSScore::BssCore::~BssCore() {
  MY_LOGD("Bss Destructor");
}

MBOOL BSScore::BssCore::doBss(std::vector<RequestPtr>& rvReadyRequests,
                              std::vector<MUINT32>& BSSOrder,
                              int& frameNumToSkip) {
  FUNCTION_SCOPE;

  /* prepare */
  mPerfCtrler->perfBoost();
  MBOOL ret = MTRUE;

  MINT32 uniqueKey = 0;
  if (!NSCam::IMetadata::getEntry<MINT32>(rvReadyRequests[0]->pHalMeta,
                                          MTK_FEATURE_MULTIFRAME_UNIQUE_KEY,
                                          uniqueKey)) {
    MY_LOGW("get MTK_FEATURE_MULTIFRAME_UNIQUE_KEY failed");
  }

  auto bssReader = NSCam::IBssContainer::createInstance(
                  LOG_TAG, NSCam::IBssContainer::eBssContainer_Opt_Read);
  MY_LOGD("%s:query bss container(%d) for read", __FUNCTION__,
          uniqueKey);
  mpBssData = bssReader->queryLock(uniqueKey);

  /* decide */
  if (mbssTuningUtils->queryIsOdt()) {
    MY_LOGI("%s: Bss Mode is Odt", __FUNCTION__);
    mbssMode = BSScore::BssMode_Odt;
  }

  if (mpBssData != nullptr && mpBssData->isValid != MFALSE) {
    MY_LOGI("%s: Bss Mode is Restore", __FUNCTION__);
    mbssMode = BSScore::BssMode_Restore;
    ret = restoreResult(rvReadyRequests, BSSOrder, frameNumToSkip, mpBssData);
    bssReader->queryUnlock(mpBssData);
  } else {
    MY_LOGD("%s:no result in BssContainer or invalid, goes executeBss()",
      __FUNCTION__);
    MY_LOGD("%s:query bss container(%d) for write", __FUNCTION__,
        uniqueKey);

    std::lock_guard<std::mutex> lk(m_doBssMx);
    auto bssProducer = NSCam::IBssContainer::createInstance(
        LOG_TAG, NSCam::IBssContainer::eBssContainer_Opt_Write);
    mpBssData = bssProducer->editLock(uniqueKey);

    if (mpBssData != nullptr) {
      MY_LOGI("%s: Bss Mode is Normal", __FUNCTION__);
      mbssMode = BSScore::BssMode_Normal;
      mpBssData->init();
      ret = executeBss(rvReadyRequests, BSSOrder, frameNumToSkip);
      mpBssData->isValid = ret;
      bssProducer->editUnlock(mpBssData);
    } else {
      MY_LOGE("%s:BssContainer element is null!!", __FUNCTION__);
      ret = MFALSE;
    }
  }

  mPerfCtrler->perfRelease();
  return ret;
}

MVOID BSScore::BssCore::prepareRequests(
                      std::vector<RequestPtr>& rvReadyRequests,
                      std::vector<RequestPtr> &doBssRequests,
                      vector<int> &doBssIndex,
                      vector<int> &noBssIndex) {
  // AIHDR need to check SE or NE based.
  handleAihdr(rvReadyRequests);

  for (int i = 0; i < rvReadyRequests.size(); i++) {
    NSCam::IMetadata* pHalMeta = rvReadyRequests[i]->pHalMeta;
    MINT32 is_enable = MTK_FEATURE_BSS_PROCESS_ENABLE;
    if (tryGetMetadata<MINT32>(pHalMeta, MTK_FEATURE_BSS_PROCESS,
                                is_enable)) {
      NSCam::IMetadata::setEntry<MBOOL>(pHalMeta,
                                 MTK_FEATURE_BSS_ISGOLDEN, MFALSE);
      if (is_enable == MTK_FEATURE_BSS_PROCESS_ENABLE) {
        doBssRequests.push_back(rvReadyRequests[i]);
        doBssIndex.push_back(i);
        MY_LOGD3("add request[%d] to do BSS", i);
      } else {
        noBssIndex.push_back(i);
        MY_LOGD3("request[%d] do not need to do BSS", i);
        continue;
      }
    } else {
      doBssRequests.push_back(rvReadyRequests[i]);
      MY_LOGW(
          "request[%d] can not get MTK_FEATURE_BSS_PROCESS, do BSS as "
          "default", i);
    }
  }
}

int BSScore::BssCore::updateDroppedFrameNum(
                          int frameNumToSkip,
                          NSCam::IMetadata* pHalMeta,
                          MINT32 doBssRequestsNum
                          ) {
  // update dropped frame number and write info into Tuning log
  ExecResultInput resultParam;
  mbssTuningUtils->setScenarioInfo(pHalMeta, resultParam);

  // From metadata hint
  MINT32 forceDropNum = -1;
  std::string mode{mbssMode == BSScore::BssMode_Restore ?
                    "RestoreBss" : ""};
  if (NSCam::IMetadata::getEntry<MINT32>(
          pHalMeta, MTK_FEATURE_BSS_FORCE_DROP_NUM, forceDropNum)) {
    if (MY_UNLIKELY(forceDropNum > -1)) {
      MY_LOGD(
          "%s: metadata force drop frame count = %d, original bss drop "
          "frame = %d",
          __FUNCTION__, forceDropNum, frameNumToSkip);
      WRITE_EXECUTION_LOG_INTO_FILE(pHalMeta, resultParam,
                                    "%s metadata force BSS drop frame count = "
                                    "%d, original drop frame = %d",
                                    mode.c_str(), forceDropNum, frameNumToSkip);
      frameNumToSkip = static_cast<size_t>(forceDropNum);
    }
  }

  // From adb property
  forceDropNum = NSCam::Utils::Properties::property_get_int32(
      "vendor.mfll.drop_num", -1);
  if (MY_UNLIKELY(forceDropNum > -1)) {
    MY_LOGD(
        "%s: adb force drop frame count = %d, original bss drop frame = %d",
        __FUNCTION__, forceDropNum, frameNumToSkip);
    WRITE_EXECUTION_LOG_INTO_FILE(
        pHalMeta, resultParam,
        "%s adb force BSS drop frame count = %d, original drop frame = %d",
        mode.c_str(), forceDropNum, frameNumToSkip);
    frameNumToSkip = static_cast<size_t>(forceDropNum);
  }

  // due to capture M and blend N
  MINT32 selectedBssCount = doBssRequestsNum;
  if (MY_LIKELY(NSCam::IMetadata::getEntry<MINT32>(
          pHalMeta, MTK_FEATURE_BSS_SELECTED_FRAME_COUNT,
          selectedBssCount))) {
    int frameNumToSkipBase = static_cast<int>(doBssRequestsNum) -
                              static_cast<int>(selectedBssCount);
    if (MY_UNLIKELY(frameNumToSkip < frameNumToSkipBase)) {
      MY_LOGD("%s: update drop frame count = %d, original drop frame = %d",
              __FUNCTION__, frameNumToSkipBase, frameNumToSkip);
      WRITE_EXECUTION_LOG_INTO_FILE(
          pHalMeta, resultParam,
          "%s due to blend num, update BSS drop frame count = %d, original "
          "drop frame = %d",
          mode.c_str(), forceDropNum, frameNumToSkip);
      frameNumToSkip = static_cast<size_t>(frameNumToSkipBase);
    }
  }

  return frameNumToSkip;
}

MVOID BSScore::BssCore::postPrepareRequests(
                          const std::vector<RequestPtr>& rvReadyRequests,
                          const IBSS_OUTPUT_DATA& bssOutData,
                          const std::vector<int> &doBssIndex,
                          const std::vector<int> &noBssIndex,
                          const std::vector<RequestPtr> &doBssRequests,
                          std::vector<MINT32> &vNewOrdering,
                          std::vector<MUINT32>& BSSOrder) {
  MUINT32 order = 0;
  for (size_t i = 0, bss_idx = 0, non_bss_idx = 0; i < rvReadyRequests.size();
        i++) {
    NSCam::IMetadata* pHalMeta = rvReadyRequests[i]->pHalMeta;
    MINT32 is_enable = MTK_FEATURE_BSS_PROCESS_ENABLE;
    if (tryGetMetadata<MINT32>(pHalMeta, MTK_FEATURE_BSS_PROCESS,
                                is_enable)) {  // for AIHDR only
      if (is_enable == MTK_FEATURE_BSS_PROCESS_ENABLE) {
        MINT32 newOrder = (mEnableBSSOrdering == 0)
                              ? bss_idx
                              : bssOutData.originalOrder[bss_idx];
        vNewOrdering.push_back(newOrder);
        order = (mEnableBSSOrdering == 0)
                    ? i
                    : doBssIndex[bssOutData.originalOrder[bss_idx]];
        if (bss_idx == 0) {
          NSCam::IMetadata* pHalMeta =
              doBssRequests[bssOutData.originalOrder[bss_idx]]->pHalMeta;
          NSCam::IMetadata::setEntry<MBOOL>(pHalMeta,
                                            MTK_FEATURE_BSS_ISGOLDEN, MTRUE);
          MY_LOGD3("set doBssRequests[%d] as Golden, frame no:%d",
                    bssOutData.originalOrder[bss_idx],
                    doBssRequests[bssOutData.originalOrder[bss_idx]]->frameNo);
        }
        bss_idx++;
      } else {
        order = (mEnableBSSOrdering == 0) ? i : noBssIndex[non_bss_idx++];
      }
      BSSOrder.push_back(order);
      MY_LOGD(
          "MTK_FEATURE_BSS_PROCESS = %d, BSS output(enable bss:%d) - "
          "order(%d)",
          is_enable, mEnableBSSOrdering, order);
    } else {  // for other features, such as MFNR, AINR...
      order =
          (mEnableBSSOrdering == 0) ? bss_idx++ : bssOutData.originalOrder[i];
      MY_LOGD(
          "did not get MTK_FEATURE_BSS_PROCESS, BSS output(enable bss:%d) - "
          "order(%d)",
          mEnableBSSOrdering, order);
      BSSOrder.push_back(order);
      // record BSS order
      vNewOrdering.push_back(order);
    }
  }
}

MVOID BSScore::BssCore::storeDataToBssContainer(
    const std::vector<RequestPtr>& rvReadyRequests,
    const IBSS_OUTPUT_DATA& bss_output,
    IBSS_PARAM_STRUCT& bss_param,
    IBSS_INPUT_DATA_G& bss_input) {
  MINT32 reqId = rvReadyRequests[0]->requestNo;
  /* copy to bss container */
  {
    if (mpBssData != nullptr) {
      void* res =
        memcpy(&(mpBssData->bssOutputData), &bss_output, sizeof(bss_output));

      for (size_t idx = 0; idx < rvReadyRequests.size() && idx < MAX_FRAME_NUM;
           idx++) {
        const RequestPtr& request = rvReadyRequests[idx];

        NSCam::IMetadata* pHalMeta = request->pHalMeta;
        NSCam::IMetadata* pAppMeta = request->pAppMeta;
        MY_LOGD3("idx(%zu) reqNo(%d))", idx, request->requestNo);

        struct T {
          int64_t val;
          MBOOL result;
          T() : val(-1), result(MFALSE) {}
        } timestamp;

#if MTK_CAM_DISPAY_FRAME_CONTROL_ON
        timestamp.result = NSCam::IMetadata::getEntry<int64_t>(
            pHalMeta, MTK_P1NODE_FRAME_START_TIMESTAMP, timestamp.val);
#else
        timestamp.result = NSCam::IMetadata::getEntry<int64_t>(
            pAppMeta, MTK_SENSOR_TIMESTAMP, timestamp.val);
#endif

        MY_LOGD3("%s:=========================", __FUNCTION__);
        MY_LOGD3("%s: Get timestamp -> %d, timestamp->: %" PRIi64, __FUNCTION__,
                 timestamp.result, timestamp.val);
        MY_LOGD3("%s:=========================", __FUNCTION__);

        mpBssData->timestamps.push_back(timestamp.val);
        MY_LOGD("mpBssData->timestamps[%zu]: %" PRIi64, idx,
                mpBssData->timestamps[idx]);
      }
    }
  }

  /* bss result score */
  for (size_t i = 0; i < rvReadyRequests.size(); i++) {
    MY_LOGD3("%s: SharpScore[%zu]  = %lld", __FUNCTION__, i,
             bss_output.SharpScore[i]);
    MY_LOGD3("%s: adj1_score[%zu]  = %lld", __FUNCTION__, i,
             bss_output.adj1_score[i]);
    MY_LOGD3("%s: adj2_score[%zu]  = %lld", __FUNCTION__, i,
             bss_output.adj2_score[i]);
    MY_LOGD3("%s: adj3_score[%zu]  = %lld", __FUNCTION__, i,
             bss_output.adj3_score[i]);
    MY_LOGD("%s: final_score[%zu] = %lld", __FUNCTION__, i,
            bss_output.final_score[i]);
  }

  // push isp_bss_Param, IBSS_PARAM_STRUCT, IBSS_INPUT_DATA_G to BssContainer
  {
    MY_LOGD("Write BSS param/DB tuning/inputdataG to BssContainerInfo");
    if (mpBssData != nullptr) {
      mpBssData->pDbParam = mDbParam;
      void* res =
            memcpy(&(mpBssData->bssInputParam), &bss_param, sizeof(bss_param));
      res = memcpy(&(mpBssData->bssInputData), &bss_input, sizeof(bss_input));
    } else {
      MY_LOGE("%s: bssData is nullptr", __FUNCTION__);
    }
  }

  if (mpBssData != nullptr) {
    mpBssData->exifData = mExifData;
  }
}

MBOOL BSScore::BssCore::restoreResult(std::vector<RequestPtr>& rvReadyRequests,
                                      std::vector<MUINT32>& BSSOrder,
                                      int& frameNumToSkip,
                                      BSS_DATATYPE* bssData) {
  FUNCTION_SCOPE;
  /* prepare */
  auto startTime = std::chrono::system_clock::now();
  MBOOL ret = MFALSE;
  std::vector<RequestPtr> doBssRequests;
  vector<int> doBssIndex, noBssIndex;

  prepareRequests(rvReadyRequests, doBssRequests, doBssIndex, noBssIndex);

  MY_LOGD("rvReadyRequests size:%zu, doBssRequests size:%zu",
          rvReadyRequests.size(), doBssRequests.size());

  if (doBssRequests.size() == 0) {
    MY_LOGE("no Request to do Bss!!");
    return MFALSE;
  }
  MINT32 frameNum = doBssRequests.size();
  auto& pMainRequest = doBssRequests[0];

  NSCam::IMetadata* pHalMeta = pMainRequest->pHalMeta;

  NSCam::IMetadata::getEntry<MBOOL>(pHalMeta, MTK_FEATURE_BSS_DOWNSAMPLE,
                                    mIsDownSample);

  if (!tryGetMetadata<MBOOL>(pHalMeta, MTK_FEATURE_BSS_REORDER,
                             mEnableBSSOrdering)) {
    MY_LOGW("MTK_FEATURE_BSS_REORDER is empty");
  }
  MY_LOGD3("is enable reorder:%d", mEnableBSSOrdering);

  /* process */
  IBSS_PARAM_STRUCT bss_param;

  // main frame's input, rrzo
  mcam::IImageBuffer* pInBufRsz = pMainRequest->pInBufRsz;

  // 1. Create MTK BSS Algo
  MINT64 featureCombination = 0;
  IBss* pIBss = nullptr;
  void* res = nullptr;
  NSCam::IMetadata::getEntry<MINT64>(pHalMeta, MTK_FEATURE_CAPTURE,
                                     featureCombination);
  if (featureCombination & NSCam::NSPipelinePlugin::MTK_FEATURE_AISHUTTER2) {
    pIBss = IBss::createInstance(IDRV_BSS_OBJ_SW, BSS_AIS2);
  } else {
    pIBss = IBss::createInstance(IDRV_BSS_OBJ_SW, BSS_MFNR);
  }

  if (pIBss == NULL) {
    MY_LOGE("%s: create BSS instance failed", __FUNCTION__);
    return MFALSE;
  }
  if (pIBss->BssInit(NULL, NULL) != S_BSS_OK) {
    MY_LOGE("%s: init MTKBss failed", __FUNCTION__);
    goto lbExit;
  }

  res =
    memcpy(&bss_param, &bssData->bssInputParam, sizeof(IBSS_PARAM_STRUCT));

  if (bssData->pDbParam != nullptr) {
    mDbParam = bssData->pDbParam;
  } else {
    MY_LOGE("%s:restore fail, pDbParam is nullptr", __FUNCTION__);
    return false;
  }

  if (mDebugLevel > 2) {
    std::stringstream sstream;
    sstream << "\n======= updateBssProcInfo start ======\n";
    sstream << "ON(" << (MINT32)bss_param.BSS_ON << ") VER("
            << ") ROI(" << bss_param.BSS_ROI_X0 << "," << bss_param.BSS_ROI_Y0
            << ", " << bss_param.BSS_ROI_WIDTH << "x"
            << bss_param.BSS_ROI_HEIGHT << ")\n";
    sstream << "FRAME_NUM(" << bss_param.BSS_FRAME_NUM << ")\n";
    sstream << "GAIN0(" << bss_param.BSS_GAIN_TH0 << ") GAIN1("
            << bss_param.BSS_GAIN_TH1 << ") MIN_ISP_GAIN("
            << bss_param.BSS_MIN_ISP_GAIN << ") LCSO_SIZE("
            << bss_param.BSS_LCSO_SIZE << ")\n";
    sstream << "AEVC: EN("
            << (MINT32)bss_param.BSS_AEVC_EN
            // << ") DCNT(" << bss_param.BSS_AEVC_DCNT
            << (MINT32)bss_param.BSS_AEVC_DCNT << ")\n";
    sstream << "======= updateBssProcInfo end ======\n";
    MY_LOGD("%s", sstream.str().c_str());
  }

  /* process */
  {
    IBSS_INPUT_DATA_G bssInData;
    IBSS_OUTPUT_DATA bssOutData;

    void* res = memset(&bssInData, 0, sizeof(bssInData));
    res = memset(&bssOutData, 0, sizeof(bssOutData));

    // reload FD data from BSSContainer for restore.
    auto bssInputHelper =
      BSScore::IBssInputHelper::createInstance(mSensorIndex);
    bssInputHelper->reloadFdDataForRestore(doBssRequests, bssInData, bssData);
    // reloadFdData(doBssRequests, bssInData, bssData);

    // load BSS_DATAG from BSScontainer
    IBSS_INPUT_DATA_G temp_data = bssInData;
    res =
      memcpy(&bssInData, &bssData->bssInputData, sizeof(IBSS_INPUT_DATA_G));
    for (int i = 0; i < MAX_FRAME_NUM; i++)
      bssInData.Face[i] = temp_data.Face[i];

    {
      isp_bss_Param* pBssDB =
          reinterpret_cast<isp_bss_Param*>(bss_param.pBSSNvram);
      // load EXIF map from BssContainer
      mExifData = bssData->exifData;
      if (pBssDB != nullptr) {
        CAT_LOGD("[CAT][MFNR] MF_BSS_ON:%d", bss_param.BSS_ON);
        CAT_LOGD("[CAT][MFNR] MF_BSS_VER:%d", pBssDB->bss_ver);
        CAT_LOGD("[CAT][MFNR] MF_BSS_SCALE_FACTOR:%d", pBssDB->scale_factor);
        CAT_LOGD("[CAT][MFNR] MF_BSS_FD_FNUM:%d", pBssDB->fd_fnum);
        CAT_LOGD("[CAT][MFNR] MF_BSS_FRAME_NUM:%d", bss_param.BSS_FRAME_NUM);
      } else {
        MY_LOGE("%s:pBssDB nullptr", __FUNCTION__);
      }
      MY_LOGD(
          "Exif data size: %zu after Restore Bss. bssData->exifData size(%zu)",
          mExifData.size(), bssData->exifData.size());
    }

    // load BSS_OUT from BSScontainer
    res =
      memcpy(&bssOutData, &bssData->bssOutputData, sizeof(IBSS_OUTPUT_DATA));

    // Update number of dropped frame
    frameNumToSkip = bssOutData.i4SkipFrmCnt;
    frameNumToSkip = updateDroppedFrameNum(frameNumToSkip,
                                          pHalMeta,
                                          doBssRequests.size());
    MY_LOGD("BSS frameNumToSkip: %d", frameNumToSkip);

    std::vector<MINT32> vNewOrdering;
    postPrepareRequests(rvReadyRequests, bssOutData, doBssIndex, noBssIndex,
                        doBssRequests, vNewOrdering, BSSOrder);

    auto endTime = std::chrono::system_clock::now();
    auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(
        endTime - startTime);

    mbssTuningUtils->writeTuningLog(doBssRequests, bssOutData, frameNumToSkip,
                                    vNewOrdering, pHalMeta, duration);
  }

  ret = MTRUE;
lbExit:
  pIBss->destroyInstance();
  pIBss = nullptr;

  return MTRUE;
}

MBOOL BSScore::BssCore::executeBss(std::vector<RequestPtr>& rvReadyRequests,
                                    std::vector<MUINT32>& BSSOrder,
                                    int& frameNumToSkip) {
  FUNCTION_SCOPE;
  /* prepare */
  auto startTime = std::chrono::system_clock::now();
  MBOOL ret = MFALSE;
  std::vector<RequestPtr> doBssRequests;
  vector<int> doBssIndex, noBssIndex;

  prepareRequests(rvReadyRequests, doBssRequests, doBssIndex, noBssIndex);

  MY_LOGD("rvReadyRequests size:%zu, doBssRequests size:%zu",
          rvReadyRequests.size(), doBssRequests.size());

  if (doBssRequests.size() == 0) {
    MY_LOGE("no Request to do Bss!!");
    return MFALSE;
  }
  MINT32 frameNum = doBssRequests.size();
  auto& pMainRequest = doBssRequests[0];

  NSCam::IMetadata* pHalMeta = pMainRequest->pHalMeta;
  NSCam::IMetadata* pAppMeta = pMainRequest->pAppMeta;

  if (!tryGetMetadata<MBOOL>(pHalMeta, MTK_FEATURE_BSS_REORDER,
                             mEnableBSSOrdering)) {
    MY_LOGW("MTK_FEATURE_BSS_REORDER is empty");
  }
  MY_LOGD3("is need reorder:%d", mEnableBSSOrdering);

  /* process */
  IBSS_PARAM_STRUCT bss_param;
  IBSS_WB_STRUCT workingBufferInfo;
  std::unique_ptr<MUINT8[]> bss_working_buffer;

  // main frame's input, rrzo
  mcam::IImageBuffer* pInBufRsz = pMainRequest->pInBufRsz;

  CHECK_OBJECT(pInBufRsz);
  mZipData.imgWidth = pInBufRsz->getImgSize().w;
  mZipData.imgHeight = pInBufRsz->getImgSize().h;
  mZipData.imgFormat = pInBufRsz->getImgFormat();
  mZipData.imgStride[0] = pInBufRsz->getBufStridesInBytes(0);
  MY_LOGD3("mZipData size(%d, %d), total size:[%d, %d, %d]",
            mZipData.imgWidth, mZipData.imgHeight, mZipData.imgSize[0],
            mZipData.imgSize[1], mZipData.imgSize[2]);
  MY_LOGD3("format:0x%x, stride:[%d, %d, %d]", mZipData.imgFormat,
            mZipData.imgStride[0], mZipData.imgStride[1],
            mZipData.imgStride[2]);

  NSCam::IMetadata::getEntry<MBOOL>(pHalMeta, MTK_FEATURE_BSS_DOWNSAMPLE,
                                    mIsDownSample);
  if (mIsDownSample) {
    NSCam::IMetadata::Memory dataInfo;
    if (tryGetMetadata<NSCam::IMetadata::Memory>(
            pHalMeta, MTK_FEATURE_BSS_RRZO_DATA, dataInfo)) {
      if (dataInfo.editArray())
        void* res = memcpy(reinterpret_cast<void*>(&mZipData),
             reinterpret_cast<void*>(dataInfo.editArray()), sizeof(mZipData));
      MY_LOGD3("original img size:(%d, %d), stride:%d", mZipData.imgWidth,
               mZipData.imgHeight, mZipData.imgStride[0]);
    } else {
      MY_LOGD("cannot get MTK_FEATURE_BSS_RRZO_DATA");
    }
  }

  // 1. Create MTK BSS Algo
  MINT64 featureCombination = 0;
  IBss* pIBss = nullptr;
  NSCam::IMetadata::getEntry<MINT64>(pHalMeta, MTK_FEATURE_CAPTURE,
                                     featureCombination);
  if (featureCombination & NSCam::NSPipelinePlugin::MTK_FEATURE_AISHUTTER2) {
    pIBss = IBss::createInstance(IDRV_BSS_OBJ_SW, BSS_AIS2);
  } else {
    pIBss = IBss::createInstance(IDRV_BSS_OBJ_SW, BSS_MFNR);
  }

  if (pIBss == NULL) {
    MY_LOGE("%s: create BSS instance failed", __FUNCTION__);
    return MFALSE;
  }

  // 2. pIBss->Init
  {
    // thread priority usage
    int _priority = 0;
    int _oripriority = 0;
    int _result = 0;

    // change the current thread's priority, the algorithm threads will inherits
    // this value.
    _priority = NSCam::Utils::Properties::property_get_int32(
        "vendor.mfll.algo_priority", MFLL_ALGO_THREADS_PRIORITY);
    _oripriority = 0;
    _result = NSCam::Utils::setThreadPriority(_priority, _oripriority);
    if (MY_UNLIKELY(_result != true)) {
      MY_LOGW("set algo threads priority failed(err=%d)", _result);
    } else {
      MY_LOGD3("set algo threads priority to %d", _priority);
    }

    if (pIBss->BssInit(NULL, NULL) != S_BSS_OK) {
      MY_LOGE("%s: init MTKBss failed", __FUNCTION__);
      goto lbExit;
    }

    // algorithm threads have been forked,
    // if priority set OK, reset it back to the original one
    if (MY_LIKELY(_result == true)) {
      _result = NSCam::Utils::setThreadPriority(_oripriority, _oripriority);
      if (MY_UNLIKELY(_result != true)) {
        MY_LOGE("set priority back failed, weird!");
      }
    }
  }

  // 3. pIBss->BssFeatureCtrl Setup working buffer
  {
    workingBufferInfo.rProcId = IBSS_PROC3;
    workingBufferInfo.u4Width = mZipData.imgWidth;
    workingBufferInfo.u4Height = mZipData.imgHeight;
    workingBufferInfo.u4FrameNum = frameNum;
    workingBufferInfo.u4WKSize =
        0;  // it will return working buffer require size
    workingBufferInfo.pu1BW = nullptr;  // assign working buffer latrer.

    auto b = pIBss->BssFeatureCtrl(IBSS_FTCTRL_GET_WB_SIZE,
                                   reinterpret_cast<void*>(&workingBufferInfo),
                                   NULL);
    if (b != S_BSS_OK) {
      MY_LOGE("get working buffer size from MTKBss failed (%d)", (int)b);
      goto lbExit;
    }
    if (workingBufferInfo.u4WKSize <= 0) {
      MY_LOGE("unexpected bss working buffer size: %u",
              workingBufferInfo.u4WKSize);
      goto lbExit;
    }

    bss_working_buffer =
        std::unique_ptr<MUINT8[]>(new MUINT8[workingBufferInfo.u4WKSize]{0});
    workingBufferInfo.pu1BW =
        bss_working_buffer.get();  // assign working buffer for bss algo.

    /* print out bss working buffer information */
    MY_LOGD3("%s: rProcId    = %d", __FUNCTION__, workingBufferInfo.rProcId);
    MY_LOGD3("%s: u4Width    = %u", __FUNCTION__, workingBufferInfo.u4Width);
    MY_LOGD3("%s: u4Height   = %u", __FUNCTION__, workingBufferInfo.u4Height);
    MY_LOGD3("%s: u4FrameNum = %u", __FUNCTION__, workingBufferInfo.u4FrameNum);
    MY_LOGD3("%s: u4WKSize   = %u", __FUNCTION__, workingBufferInfo.u4WKSize);
    MY_LOGD3("%s: pu1BW      = %p", __FUNCTION__, workingBufferInfo.pu1BW);

    b = pIBss->BssFeatureCtrl(IBSS_FTCTRL_SET_WB_SIZE,
                              reinterpret_cast<void*>(&workingBufferInfo),
                              NULL);
    if (b != S_BSS_OK) {
      MY_LOGE("set working buffer to MTKBss failed, size=%d (%u)", (int)b,
              workingBufferInfo.u4WKSize);
      goto lbExit;
    }
  }
  {
    // Odt:BSS_TUNING & PARAM
    updateBssProcInfo(pHalMeta, pAppMeta, bss_param, frameNum);

    auto b = pIBss->BssFeatureCtrl(IBSS_FTCTRL_SET_PROC_INFO,
                                   reinterpret_cast<void*>(&bss_param), NULL);
    if (b != S_BSS_OK) {
      MY_LOGE("Set info to MTKBss failed (%d)", (int)b);
      goto lbExit;
    }
  }

  {
    IBSS_INPUT_DATA_G bssInData;
    IBSS_OUTPUT_DATA bssOutData;
    vector<MTKBSSFDInfo> bssFdData;

    void* res = memset(&bssInData, 0, sizeof(bssInData));
    res = memset(&bssOutData, 0, sizeof(bssOutData));

    updateBssIOInfo(pInBufRsz, bssInData);

    auto bssInputHelper =
        BSScore::IBssInputHelper::createInstance(mSensorIndex);
    bssInputHelper->prepareInputDataForExecute(
        doBssRequests, bssInData, bssFdData, mpBssData);  // Odt: BSS_FD_MAIN
    // appendBSSInput(doBssRequests, bssInData, bssFdData); //Odt: BSS_FD_MAIN

    if (NSCam::isHalRawFormat((NSCam::EImageFormat)mZipData.imgFormat)) {
      bssInData.eType = IBSS_TYPE_PACK_RAW10;
    } else if ((NSCam::EImageFormat)mZipData.imgFormat ==
        NSCam::EImageFormat::eImgFmt_NV21) {
      bssInData.eType = IBSS_TYPE_UNPACK_NV21;
    } else {
      bssInData.eType = IBSS_TYPE_PACK_Y10;
    }
    MY_LOGD("bssInData.eType = 0x%x", bssInData.eType);

    bssInData.InputZip = mIsDownSample;
    auto bssProvider = BSSCore::IBssProvider::createInstance();
    auto bssFlow = BSSCore::BssFlow_Normal;
    if (bssProvider != nullptr) {
      bssFlow = bssProvider->queryBssFlow(pMainRequest->pAppMeta);
    } else {
      MY_LOGE("Creating bssProvider failed.");
    }
    if (bssFlow == BSSCore::BssFlow_Isp_Hidl_Left ||
        bssFlow == BSSCore::BssFlow_Engine) {
      MY_LOGI("flow(%d) is doBss left or Bss engine flow, set inputzip=0",
        bssFlow);
      bssInData.InputZip = MFALSE;
    }
    MY_LOGD("bssInData.InputZip = %d", bssInData.InputZip);

    /* ODT BSS_DATAG and it's member */
    if (mbssTuningUtils->queryIsOdt()) {
      IBSS_INPUT_DATA_G temp_data = bssInData;
      // memcpy(&temp_data, &bssInData, sizeof(bssInData));
      for (int i = 0; i < frameNum; i++) {
        if (i > 0)
          MY_LOGW("load BSS_DATAG failed, re-try with other index:%d", i);
        if (mbssTuningUtils->loadBinaryFromOdt(
                              reinterpret_cast<void*>(&bssInData),
                              sizeof(IBSS_INPUT_DATA_G), EStage_T::EStage_BSS,
                              eModule::kBSS_DATAG, "BSS_DATAG", i)) {
          break;
        }
      }
      for (int i = 0; i < MAX_FRAME_NUM; i++) {
        bssInData.apbyBssInImg[i] = temp_data.apbyBssInImg[i];
        bssInData.Face[i] = temp_data.Face[i];
        bssInData.u2Lcso[i] = temp_data.u2Lcso[i];
        bssInData.act_hist_buf[i] = temp_data.act_hist_buf[i];
      }
      bssInData.prGyroInfo = temp_data.prGyroInfo;

      //-------------------------------------------------------------
      bssFdData.resize(doBssRequests.size());
      for (int i = 0; i < doBssRequests.size(); i++) {
        mbssTuningUtils->loadBinaryFromOdt(
                          reinterpret_cast<void*>(&bssFdData[i].facedata),
                          sizeof(IBssFaceMetadata), EStage_T::EStage_BSS,
                          eModule::kBSS_FD_INFO, "BSS_FD_INFO", i);
        bssInData.Face[i] = &bssFdData[i].facedata;

        mbssTuningUtils->loadBinaryFromOdt(
                          reinterpret_cast<void*>(&bssFdData[i].faces),
                          sizeof(IBssFace) * 15, EStage_T::EStage_BSS,
                          eModule::kBSS_FACES, "BSS_FACES", i);
        bssInData.Face[i]->faces = &(bssFdData[i].faces[0]);

        mbssTuningUtils->loadBinaryFromOdt(
                          reinterpret_cast<void*>(&bssFdData[i].posInfo),
                          sizeof(IBssFaceInfo) * 15, EStage_T::EStage_BSS,
                          eModule::kBSS_POS, "BSS_POS", i);
        bssInData.Face[i]->posInfo = &(bssFdData[i].posInfo[0]);

        mbssTuningUtils->loadImageFromOdt(
                          doBssRequests[i]->pInBufRsz, EStage_T::EStage_BSS,
                          eModule::kBSS_IN, i);
        MY_LOGD("doBssRequests[%d] va:%p", i,
          reinterpret_cast<void*>(doBssRequests[i]->pInBufRsz->getBufVA(0)));
      }
    }

    auto bssExifInfo = IBssExifInfo::createInstance();
    bssExifInfo->collectPreBssExifData(doBssRequests, bss_param,
                                       bssInData, mExifData);

    auto b = pIBss->BssMain(IBSS_PROC3, &bssInData, &bssOutData);

    // dump bss input info to text file for bss simulation
    mbssTuningUtils->dumpBssInputData2File(pMainRequest, bss_param, bssInData,
                                    bssOutData, mDbParam, doBssRequests, pIBss);

    if (b != S_BSS_OK) {
      MY_LOGE("MTKBss::Main returns failed (%d)", (int)b);
      goto lbExit;
    }

    // Update number of dropped frame
    frameNumToSkip = bssOutData.i4SkipFrmCnt;
    frameNumToSkip = updateDroppedFrameNum(frameNumToSkip,
                                          pHalMeta,
                                          doBssRequests.size());
    MY_LOGD("BSS frameNumToSkip: %d", frameNumToSkip);

    std::vector<MINT32> vNewOrdering;
    postPrepareRequests(rvReadyRequests, bssOutData, doBssIndex, noBssIndex,
                        doBssRequests, vNewOrdering, BSSOrder);

    bssExifInfo->collectPostBssExifData(vNewOrdering, mExifData);

    storeDataToBssContainer(doBssRequests, bssOutData, bss_param, bssInData);

    auto endTime = std::chrono::system_clock::now();
    auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(
        endTime - startTime);

    mbssTuningUtils->writeTuningLog(doBssRequests, bssOutData, frameNumToSkip,
                                    vNewOrdering, pHalMeta, duration);
  }

  ret = MTRUE;

lbExit:
  pIBss->destroyInstance();
  pIBss = nullptr;

  return ret;
}

MVOID BSScore::BssCore::updateBssProcInfo(NSCam::IMetadata* pHalMeta,
                                          NSCam::IMetadata* pAppMeta,
                                          IBSS_PARAM_STRUCT& p,
                                          MINT32 frameNum) {
  FUNCTION_SCOPE;

  NSCam::MSize srcSize(mZipData.imgWidth, mZipData.imgHeight);

  MINT32 roiPercentage = MF_BSS_ROI_PERCENTAGE;
  MINT32 w = (srcSize.w * roiPercentage + 5) / 100;
  MINT32 h = (srcSize.h * roiPercentage + 5) / 100;
  MINT32 x = (srcSize.w - w) / 2;
  MINT32 y = (srcSize.h - h) / 2;

#define MAKE_TAG(prefix, tag, id) prefix##tag##id
#define MAKE_TUPLE(tag, id) std::make_tuple(#tag, id)
#define DECLARE_BSS_ENUM_MAP() \
  std::map<std::tuple<std::string, int>, MUINT32> enumMap
#define BUILD_BSS_ENUM_MAP(tag)                                                \
  do {                                                                         \
    if (enumMap[MAKE_TUPLE(tag, -1)] == 1)                                     \
      break;                                                                   \
    enumMap[MAKE_TUPLE(tag, -1)] = 1;                                          \
    enumMap[MAKE_TUPLE(tag, 0)] = (MUINT32)MAKE_TAG(CUST_MFLL_BSS_, tag, _00); \
    enumMap[MAKE_TUPLE(tag, 1)] = (MUINT32)MAKE_TAG(CUST_MFLL_BSS_, tag, _01); \
    enumMap[MAKE_TUPLE(tag, 2)] = (MUINT32)MAKE_TAG(CUST_MFLL_BSS_, tag, _02); \
    enumMap[MAKE_TUPLE(tag, 3)] = (MUINT32)MAKE_TAG(CUST_MFLL_BSS_, tag, _03); \
    enumMap[MAKE_TUPLE(tag, 4)] = (MUINT32)MAKE_TAG(CUST_MFLL_BSS_, tag, _04); \
    enumMap[MAKE_TUPLE(tag, 5)] = (MUINT32)MAKE_TAG(CUST_MFLL_BSS_, tag, _05); \
    enumMap[MAKE_TUPLE(tag, 6)] = (MUINT32)MAKE_TAG(CUST_MFLL_BSS_, tag, _06); \
    enumMap[MAKE_TUPLE(tag, 7)] = (MUINT32)MAKE_TAG(CUST_MFLL_BSS_, tag, _07); \
  } while (0)
#define SET_CUST_MFLL_BSS(tag, idx, value)          \
  do {                                              \
    BUILD_BSS_ENUM_MAP(tag);                        \
    enumMap[MAKE_TUPLE(tag, idx)] = (MUINT32)value; \
  } while (0)
#define GET_CUST_MFLL_BSS(tag)                     \
  [&, this]() {                                    \
    BUILD_BSS_ENUM_MAP(tag);                       \
    return enumMap[MAKE_TUPLE(tag, mSensorIndex)]; \
  }()

  DECLARE_BSS_ENUM_MAP();

  std::shared_ptr<CaptureTuningProvider> tuning_provider =
      std::make_shared<CaptureTuningProvider>(mSensorIndex);

  MY_LOGD3("query BSS DB use meta:%p", reinterpret_cast<void*>(pHalMeta));

  mDbParam = tuning_provider->query<isp_bss_Param>(
      pHalMeta, NSIspTuning::EStage_T::EStage_BSS, MFALSE, pAppMeta);

  /* ODT BSS_TUNING */
  if (mbssTuningUtils->queryIsOdt() && mDbParam != nullptr) {
    for (int i = 0; i < frameNum; i++) {
      if (i > 0)
        MY_LOGW("load BSS_TUNING failed, re-try with other index:%d", i);
      if (mbssTuningUtils->loadBinaryFromOdt(
                            reinterpret_cast<void*>(mDbParam.get()),
                            sizeof(isp_bss_Param), EStage_T::EStage_BSS,
                            eModule::kBSS_TUNING, "BSS_TUNING", i))
        break;
    }
  } else {
    MY_LOGD("OdtUtils is not enable or mDbParam is nullptr(%d)",
            mDbParam == nullptr);
  }

  p.pBSSNvram = mDbParam.get();

  MY_LOGD3("pBSSNvram:%p", reinterpret_cast<void*>(p.pBSSNvram));
  // using BSS_PARAM_STRUCT default value if not set.
#if 1
  p.BSS_ON = MF_BSS_ON;
  p.BSS_ROI_WIDTH = w;
  p.BSS_ROI_HEIGHT = h;
  p.BSS_ROI_X0 = x;
  p.BSS_ROI_Y0 = y;

  p.BSS_FRAME_NUM = frameNum;
  // p.BSS_GAIN_TH0 = GET_CUST_MFLL_BSS(GAIN_TH0);
  // p.BSS_GAIN_TH1 = GET_CUST_MFLL_BSS(GAIN_TH1);
  // p.BSS_MIN_ISP_GAIN = GET_CUST_MFLL_BSS(MIN_ISP_GAIN);
  // p.BSS_LCSO_SIZE = 0;

  // p.BSS_AEVC_EN = GET_CUST_MFLL_BSS(AEVC_EN);
  // p.BSS_AEVC_DCNT = GET_CUST_MFLL_BSS(AEVC_DCNT);

  if (MY_UNLIKELY(getForceBss(reinterpret_cast<void*>(&p),
                              sizeof(IBSS_PARAM_STRUCT)))) {
    MY_LOGI("%s: force set BSS param as manual setting", __FUNCTION__);
  }

  /* ODT IBSS_PARAM_STRUCT */
  if (mbssTuningUtils->queryIsOdt()) {
    for (int i = 0; i < frameNum; i++) {
      if (i > 0)
        MY_LOGW("load BSS_PARAM failed, re-try with other index:%d", i);
      if (mbssTuningUtils->loadBinaryFromOdt(reinterpret_cast<void*>(&p),
                            sizeof(IBSS_PARAM_STRUCT), EStage_T::EStage_BSS,
                            eModule::kBSS_PARAM, "BSS_PARAM", i))
        break;
    }
    p.pBSSNvram = mDbParam.get();
  }

  if (mDebugLevel > 2) {
    std::stringstream sstream;

    sstream << "\n======= updateBssProcInfo start ======\n";

    sstream << "ON(" << (MINT32)p.BSS_ON << ") VER("
            << ") ROI(" << p.BSS_ROI_X0 << "," << p.BSS_ROI_Y0 << ", "
            << p.BSS_ROI_WIDTH << "x" << p.BSS_ROI_HEIGHT << ")\n";

    sstream << "FRAME_NUM(" << p.BSS_FRAME_NUM << ")\n";
    sstream << "GAIN0(" << p.BSS_GAIN_TH0 << ") GAIN1(" << p.BSS_GAIN_TH1
            << ") MIN_ISP_GAIN(" << p.BSS_MIN_ISP_GAIN << ") LCSO_SIZE("
            << p.BSS_LCSO_SIZE << ")\n";

    sstream << "AEVC: EN("
            << (MINT32)p.BSS_AEVC_EN
            // << ") DCNT(" << p.BSS_AEVC_DCNT
            << ")\n";

    sstream << "======= updateBssProcInfo end ======\n";
    MY_LOGD("%s", sstream.str().c_str());
  }
#endif
}

MVOID BSScore::BssCore::updateBssIOInfo(mcam::IImageBuffer* pBuf,
                                        IBSS_INPUT_DATA_G& bss_input) const {
  FUNCTION_SCOPE;

  void* res = memset(&bss_input, 0, sizeof(bss_input));

  NSCam::IHalSensorList* sensorList = NSCam::IHalSensorList::get();
  if (sensorList == NULL) {
    MY_LOGE("get sensor std::vector failed");
    return;
  } else {
    int sensorDev = sensorList->querySensorDevIdx(mSensorIndex);

    NSCam::SensorStaticInfo sensorStaticInfo;
    sensorList->querySensorStaticInfo(sensorDev, &sensorStaticInfo);

    bss_input.BayerOrder = sensorStaticInfo.sensorFormatOrder;
    bss_input.Bitnum = [&]() -> MUINT32 {
      switch (sensorStaticInfo.rawSensorBit) {
        case NSCam::RAW_SENSOR_8BIT:
          return 8;
        case NSCam::RAW_SENSOR_10BIT:
          return 10;
        case NSCam::RAW_SENSOR_12BIT:
          return 12;
        case NSCam::RAW_SENSOR_14BIT:
          return 14;
        default:
          MY_LOGE("get sensor raw bitnum failed");
          return 0xFF;
      }
    }();
  }

  bss_input.Stride = mZipData.imgStride[0];
  bss_input.inWidth = mZipData.imgWidth;
  bss_input.inHeight = mZipData.imgHeight;

  if (mDebugLevel > 2) {
    std::stringstream sstream;
    sstream << "\n======= updateBssIOInfo start ======\n";

    sstream << "BayerOrder(" << bss_input.BayerOrder << ") Bitnum("
            << bss_input.Bitnum << ") Stride(" << bss_input.Stride << ") Size("
            << bss_input.inWidth << "x" << bss_input.inHeight << ")\n";

    sstream << "======= updateBssIOInfo end ======\n";
    MY_LOGD("%s", sstream.str().c_str());
  }
}

MBOOL BSScore::BssCore::getForceBss(void* param_addr, size_t param_size) const {
  FUNCTION_SCOPE;

  if (param_size != sizeof(IBSS_PARAM_STRUCT)) {
    MY_LOGE(
        "%s: invalid sizeof param, param_size:%zu, "
        "sizeof(IBSS_PARAM_STRUCT):%zu",
        __FUNCTION__, param_size, sizeof(IBSS_PARAM_STRUCT));
    return false;
  }

  int r = 0;
  bool isForceBssSetting = false;
#if 1
  IBSS_PARAM_STRUCT* param = reinterpret_cast<IBSS_PARAM_STRUCT*>(param_addr);

  r = NSCam::Utils::Properties::property_get_int32("vendor.mfll.bss_on", -1);
  if (r != -1) {
    MY_LOGI("%s: Force BSS_ON = %d (original:%d)", __FUNCTION__, r,
            param->BSS_ON);
    param->BSS_ON = r;
    isForceBssSetting = true;
  }

  r = NSCam::Utils::Properties::property_get_int32("vendor.mfll.bss_roi_width",
                                                   -1);
  if (r != -1) {
    MY_LOGI("%s: Force BSS_ROI_WIDTH = %d (original:%d)", __FUNCTION__, r,
            param->BSS_ROI_WIDTH);
    param->BSS_ROI_WIDTH = r;
    isForceBssSetting = true;
  }

  r = NSCam::Utils::Properties::property_get_int32("vendor.mfll.bss_roi_height",
                                                   -1);
  if (r != -1) {
    MY_LOGI("%s: Force BSS_ROI_HEIGHT = %d (original:%d)", __FUNCTION__, r,
            param->BSS_ROI_HEIGHT);
    param->BSS_ROI_HEIGHT = r;
    isForceBssSetting = true;
  }

  r = NSCam::Utils::Properties::property_get_int32("vendor.mfll.bss_roi_x0",
                                                   -1);
  if (r != -1) {
    MY_LOGI("%s: Force BSS_ROI_X0 = %d (original:%d)", __FUNCTION__, r,
            param->BSS_ROI_X0);
    param->BSS_ROI_X0 = r;
    isForceBssSetting = true;
  }

  r = NSCam::Utils::Properties::property_get_int32("vendor.mfll.bss_roi_y0",
                                                   -1);
  if (r != -1) {
    MY_LOGI("%s: Force BSS_ROI_Y0 = %d (original:%d)", __FUNCTION__, r,
            param->BSS_ROI_Y0);
    param->BSS_ROI_Y0 = r;
    isForceBssSetting = true;
  }

#endif
  return isForceBssSetting;
}

const std::map<MINT32, MINT32>& BSScore::BssCore::getExifDataMap() {
  return mExifData;
}

MUINT32 BSScore::BssCore::getZipOutSize(mcam::IImageBuffer* input,
                                        NSCam::IMetadata* pHalMeta) {
  MY_LOGD("%s: +", __FUNCTION__);
  IBSS_CONFIG_ZIP_IN_STRUCT rConfig_Zip_In;
  IBSS_CONFIG_ZIP_OUT_STRUCT rConfig_Zip_Out;

  if (input == NULL) {
    MY_LOGE("input buffer is NULL!!!");
    return 0;
  }
  if (pHalMeta == NULL) {
    MY_LOGE("input meta is NULL!!!");
    return 0;
  }
  rConfig_Zip_In.u4Width = input->getImgSize().w;
  rConfig_Zip_In.u4Height = input->getImgSize().h;
  MY_LOGD("rConfig_Zip_In.u4Width,u4Height: (%d,%d), format:0x%x",
          rConfig_Zip_In.u4Width, rConfig_Zip_In.u4Height,
          input->getImgFormat());
  if (NSCam::isHalRawFormat((NSCam::EImageFormat)input->getImgFormat())) {
    rConfig_Zip_In.eType = IBSS_TYPE_PACK_RAW10;
  } else if ((NSCam::EImageFormat)input->getImgFormat() ==
        NSCam::EImageFormat::eImgFmt_NV21) {
    rConfig_Zip_In.eType = IBSS_TYPE_UNPACK_NV21;
  } else {
    rConfig_Zip_In.eType = IBSS_TYPE_PACK_Y10;
  }
  NSCam::MSize srcSize(input->getImgSize());
  MINT32 roiPercentage = MF_BSS_ROI_PERCENTAGE;
  MINT32 w = (srcSize.w * roiPercentage + 5) / 100;
  MINT32 h = (srcSize.h * roiPercentage + 5) / 100;
  rConfig_Zip_In.u4ROI_X0 = (srcSize.w - w) / 2;
  rConfig_Zip_In.u4ROI_Y0 = (srcSize.h - h) / 2;
  rConfig_Zip_In.u4ROI_WIDTH = w;
  rConfig_Zip_In.u4ROI_HEIGHT = h;

  {
    // get DB and put it into IBSS_CONFIG_ZIP_IN_STRUCT
    std::shared_ptr<CaptureTuningProvider> tuning_provider =
        std::make_shared<CaptureTuningProvider>(mSensorIndex);

    MY_LOGD3("query BSS DB use meta:%p", reinterpret_cast<void*>(pHalMeta));

    mDbParam = tuning_provider->query<isp_bss_Param>(
        pHalMeta, NSIspTuning::EStage_T::EStage_BSS);

    rConfig_Zip_In.pBSSNvram = mDbParam.get();
  }

  MY_LOGD3("rConfig_Zip_In.u4Width: %d, rConfig_Zip_In.u4Height: %d",
           rConfig_Zip_In.u4Width, rConfig_Zip_In.u4Height);
  MY_LOGD3("rConfig_Zip_In.eType: %d", rConfig_Zip_In.eType);
  MY_LOGD3("rConfig_Zip_In.u4ROI_X0: %d, rConfig_Zip_In.u4ROI_Y0: %d",
           rConfig_Zip_In.u4ROI_X0, rConfig_Zip_In.u4ROI_Y0);
  MY_LOGD3("rConfig_Zip_In.u4ROI_WIDTH: %d, rConfig_Zip_In.u4ROI_HEIGHT: %d",
           rConfig_Zip_In.u4ROI_WIDTH, rConfig_Zip_In.u4ROI_HEIGHT);

  IBss* pIBss = IBss::createInstance(IDRV_BSS_OBJ_SW, BSS_MFNR);
  pIBss->BssInit(NULL, NULL);
  pIBss->BssFeatureCtrl(IBSS_FTCTRL_CONFIG_ZIP, &rConfig_Zip_In,
                        &rConfig_Zip_Out);
  pIBss->destroyInstance();
  pIBss = nullptr;

  MY_LOGD("%s: output size: %d", __FUNCTION__, rConfig_Zip_Out.u4ZipBufferSize);
  return rConfig_Zip_Out.u4ZipBufferSize;
}

MVOID BSScore::BssCore::doZip(mcam::IImageBuffer* input,
                              mcam::IImageBuffer* output,
                              MUINT32 ImgOutSize,
                              NSCam::IMetadata* pHalMeta,
                              MBOOL isFirst) {
  MY_LOGD("%s: +", __FUNCTION__);

  if (input == NULL) {
    MY_LOGE("input buffer is NULL!!!");
    return;
  }
  if (output == NULL) {
    MY_LOGE("output buffer is NULL!!!");
    return;
  }
  if (pHalMeta == NULL) {
    MY_LOGE("input meta is NULL!!!");
    return;
  }

  IBSS_CONFIG_ZIP_IN_STRUCT rConfig_Zip_In;
  IBSS_CONFIG_ZIP_OUT_STRUCT rConfig_Zip_Out;

  rConfig_Zip_In.u4Width = input->getImgSize().w;
  rConfig_Zip_In.u4Height = input->getImgSize().h;
  MY_LOGD("rConfig_Zip_In.u4Width,u4Height: (%d,%d), format:0x%x",
          rConfig_Zip_In.u4Width, rConfig_Zip_In.u4Height,
          input->getImgFormat());
  if (NSCam::isHalRawFormat((NSCam::EImageFormat)input->getImgFormat())) {
    MY_LOGD3("rConfig_Zip_In.eType = IBSS_TYPE_PACK_RAW10");
    rConfig_Zip_In.eType = IBSS_TYPE_PACK_RAW10;
  } else if ((NSCam::EImageFormat)input->getImgFormat() ==
        NSCam::EImageFormat::eImgFmt_NV21) {
    rConfig_Zip_In.eType = IBSS_TYPE_UNPACK_NV21;
  } else {
    rConfig_Zip_In.eType = IBSS_TYPE_PACK_Y10;
  }
  NSCam::MSize srcSize(input->getImgSize());
  MINT32 roiPercentage = MF_BSS_ROI_PERCENTAGE;
  MINT32 w = (srcSize.w * roiPercentage + 5) / 100;
  MINT32 h = (srcSize.h * roiPercentage + 5) / 100;
  rConfig_Zip_In.u4ROI_X0 = (srcSize.w - w) / 2;
  rConfig_Zip_In.u4ROI_Y0 = (srcSize.h - h) / 2;
  rConfig_Zip_In.u4ROI_WIDTH = w;
  rConfig_Zip_In.u4ROI_HEIGHT = h;

  {
    // get DB and put it into IBSS_CONFIG_ZIP_IN_STRUCT
    std::shared_ptr<CaptureTuningProvider> tuning_provider =
        std::make_shared<CaptureTuningProvider>(mSensorIndex);

    MY_LOGD3("query BSS DB use meta:%p", reinterpret_cast<void*>(pHalMeta));

    mDbParam = tuning_provider->query<isp_bss_Param>(
        pHalMeta, NSIspTuning::EStage_T::EStage_BSS);

    rConfig_Zip_In.pBSSNvram = mDbParam.get();
  }

  IBss* pIBss = IBss::createInstance(IDRV_BSS_OBJ_SW, BSS_MFNR);
  pIBss->BssInit(NULL, NULL);
  pIBss->BssFeatureCtrl(IBSS_FTCTRL_CONFIG_ZIP, &rConfig_Zip_In,
                        &rConfig_Zip_Out);

  IBSS_PROC_ZIP_STRUCT rProcZip;
  rProcZip.pu8InImg = reinterpret_cast<MUINT8*>(input->getBufVA(0));
  rProcZip.u4ImgInStride = input->getBufStridesInBytes(0);
  rProcZip.u4ImgInSize = input->getBufSizeInBytes(0);
  rProcZip.u4ImgInBayerOrder = input->getColorArrangement();
  rProcZip.pu8OutImg = reinterpret_cast<MUINT8*>(output->getBufVA(0));
  rProcZip.u4ImgOutSize = ImgOutSize;

  MY_LOGD3("input addr:%p, stride:%u, size:%u, Bayer:%d", rProcZip.pu8InImg,
           rProcZip.u4ImgInStride, rProcZip.u4ImgInSize,
           rProcZip.u4ImgInBayerOrder);
  MY_LOGD3("input addr:%p, stride:%zu, size:%zu", rProcZip.pu8OutImg,
           output->getBufStridesInBytes(0), output->getBufSizeInBytes(0));

  MY_LOGD3("%s: bss zip start", __FUNCTION__);
  pIBss->BssFeatureCtrl(IBSS_FTCTRL_PROC_ZIP, &rProcZip, NULL);
  MY_LOGD3("%s: bss zip done", __FUNCTION__);

  pIBss->destroyInstance();
  pIBss = nullptr;
  MY_LOGD("%s: -", __FUNCTION__);
}

MVOID BSScore::BssCore::handleAihdr(std::vector<RequestPtr>& rvReadyRequests) {
  // check if MTK_FEATURE_BSS_AIHDR_LATE_DETERMINE
  if (rvReadyRequests.size() == 0) {
    AEE_WARNING_BSSCORE("rvReadyRequests size = 0");
    return;
  } else {
    auto meta = rvReadyRequests[0]->pHalMeta;
    MINT32 en = MTK_FEATURE_BSS_PROCESS_ENABLE;
    tryGetMetadata<MINT32>(meta, MTK_FEATURE_BSS_PROCESS, en);
    if (en != MTK_FEATURE_BSS_AIHDR_LATE_DETERMINE) {
      return;
    }
  }

  // Check SE or NE based by SE ISO and DB
  MY_LOGD("Check SE or NE based AIHDR");

  MINT32 bssEvType = MTK_3A_FEATURE_AE_EXPOSURE_LEVEL_NONE;
  for (auto&& req : rvReadyRequests) {
    auto meta = req->pHalMeta;
    MINT32 evType = 0;
    if (tryGetMetadata<MINT32>(meta,
                MTK_3A_FEATURE_AE_EXPOSURE_LEVEL, evType) &&
      evType == MTK_3A_FEATURE_AE_EXPOSURE_LEVEL_SHORT) {
      MINT32 iso = 0;
      NSCam::IMetadata::Memory aeInfo;
      if (NSCam::IMetadata::getEntry<NSCam::IMetadata::Memory>(meta,
                  MTK_3A_AE_PERFRAME_RESULT, aeInfo)) {
        auto info = reinterpret_cast<const struct mtk_hal3a_ae_info*>(
                aeInfo.array());
        if (info)
          iso = info->ae_iso;
      } else {
        AEE_WARNING_BSSCORE("cannot parse AE info");
        return;
      }

      // determine SE or NE base
      auto provider = std::make_shared<CaptureTuningProvider>(mSensorIndex);
      auto tuning = provider->query<isp_aiispev_Param>(meta,
              NSIspTuning::EStage_BSSYUV_PRE);
      MINT32 bssEv =
          ((gAIHDRBssEv >= 0) ? gAIHDRBssEv : tuning->AIISP_EV_Sel_BSS);
      if (bssEv >= 100) {
        auto th = bssEv / 100;
        if (iso < th) {
          bssEv = (bssEv % 10);
        } else {
          bssEv = ((bssEv / 10) % 10);
        }
      }
      bssEvType = ((bssEv == NSCam::aicapture::kNE)
              ? MTK_3A_FEATURE_AE_EXPOSURE_LEVEL_NORMAL :
              MTK_3A_FEATURE_AE_EXPOSURE_LEVEL_SHORT);
      MY_LOGD("SE iso:%d, AIISP_EV_Sel_BSS:%d, bssEvType:%d",
              iso, tuning->AIISP_EV_Sel_BSS, bssEvType);

      break;
    }
  }
  if (bssEvType == MTK_3A_FEATURE_AE_EXPOSURE_LEVEL_NONE) {
    AEE_WARNING_BSSCORE("invalid bssEvType");
    return;
  }

  // overwrite metadata
  for (auto&& req : rvReadyRequests) {
    auto meta = req->pHalMeta;
    MINT32 evType = 0;
    if (tryGetMetadata<MINT32>(meta,
                MTK_3A_FEATURE_AE_EXPOSURE_LEVEL, evType)) {
      if (evType == bssEvType) {
        NSCam::IMetadata::setEntry<MINT32>(meta, MTK_FEATURE_BSS_PROCESS,
                MTK_FEATURE_BSS_PROCESS_ENABLE);
      } else {
        NSCam::IMetadata::setEntry<MINT32>(meta, MTK_FEATURE_BSS_PROCESS,
                MTK_FEATURE_BSS_PROCESS_DISABLE);
      }
    } else {
      AEE_WARNING_BSSCORE("cannot parse ev type");
    }

    if (bssEvType == MTK_3A_FEATURE_AE_EXPOSURE_LEVEL_NORMAL) {
      NSCam::IMetadata::setEntry<MINT64>(
          meta, MTK_FEATURE_CAPTURE_SUB,
          NSCam::NSPipelinePlugin::MTK_SUB_FEATURE_NE);
    }
  }
}
