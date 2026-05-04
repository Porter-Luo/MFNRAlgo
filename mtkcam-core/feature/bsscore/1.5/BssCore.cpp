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
#include <1.5/BssCore.h>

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

#if(MTKCAM_OPT_ISP_VER == 70)
#include <mtkcam-core/feature/aicapture/70/type.h>
#elif(MTKCAM_OPT_ISP_VER == 75)
#include <mtkcam-core/feature/aicapture/75/type.h>
#endif

#if (MFLL_MF_TAG_VERSION > 0)
#include <string>
#include <tuple>
#endif
#include <algorithm>
#include <fstream>
#include <map>
#include <memory>
#include <sstream>
#include <utility>
#include <vector>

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

#define BSS_GET_DATA_FROM_META 0

#define __TRANS_FD_TO_NOR(value, max) \
  (((value * 2000) + (max / 2)) / max - 1000)
#define FUNC_TRANS_FD_TO_NOR(value, max) (value = __TRANS_FD_TO_NOR(value, max))

#define FD_TOLERENCE 600000000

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

#define BUFFER_USAGE                                                       \
  mcam::eBUFFER_USAGE_SW_READ_OFTEN | mcam::eBUFFER_USAGE_SW_WRITE_OFTEN | \
      mcam::eBUFFER_USAGE_HW_CAMERA_READWRITE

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
  mOdtUtils = NSCam::TuningUtils::IOdtUtils::getInstance(mSensorIndex);
  mPerfCtrler = CapturePerfCtrler::createInstance("bss",
          CapturePerfCtrler::kBoostCPU | CapturePerfCtrler::kBoostDRAM);
  MY_LOGD("BssCore init with openID: %d", mSensorIndex);
}

static void generateNDDHintFromMetadata(
    NSCam::TuningUtils::FILE_DUMP_NAMING_HINT& hint,
    const NSCam::IMetadata* pMetadata) {
  // dump info
  MINT32 uniqueKey = 0;
  MINT32 frameNum = 0;
  MINT32 requestNo = 0;

  if (!NSCam::IMetadata::getEntry<MINT32>(
          pMetadata, MTK_FEATURE_MULTIFRAME_UNIQUE_KEY, uniqueKey)) {
    MY_LOGW("get MTK_FEATURE_MULTIFRAME_UNIQUE_KEY failed, set to 0");
  }
  if (!NSCam::IMetadata::getEntry<MINT32>(pMetadata, MTK_PIPELINE_FRAME_NUMBER,
                                          frameNum)) {
    MY_LOGW("get MTK_PIPELINE_FRAME_NUMBER failed, set to 0");
  }
  if (!NSCam::IMetadata::getEntry<MINT32>(
          pMetadata, MTK_PIPELINE_REQUEST_NUMBER, requestNo)) {
    MY_LOGW("get MTK_PIPELINE_REQUEST_NUMBER failed, set to 0");
  }
  if (NSCam::IMetadata::getEntry<MINT32>(
          pMetadata, MTK_PIPELINE_DUMP_UNIQUE_KEY, uniqueKey)) {
    MY_LOGD("get MTK_PIPELINE_DUMP_UNIQUE_KEY, update uniqueKey to %d",
            uniqueKey);
    if (NSCam::IMetadata::getEntry<MINT32>(
            pMetadata, MTK_PIPELINE_DUMP_FRAME_NUMBER, frameNum)) {
      MY_LOGD("get MTK_PIPELINE_DUMP_FRAME_NUMBER, update frameNum to %d",
              frameNum);
    }
    if (NSCam::IMetadata::getEntry<MINT32>(
            pMetadata, MTK_PIPELINE_DUMP_REQUEST_NUMBER, requestNo)) {
      MY_LOGD("get MTK_PIPELINE_DUMP_REQUEST_NUMBER, update requestNo to %d",
              requestNo);
    }
  }

  hint.UniqueKey = uniqueKey;
  hint.RequestNo = requestNo;
  hint.FrameNo = frameNum;
}

BSScore::BssCore::BssCore()
    : mDebugLevel(0),
      mMfnrQueryIndex(1),
      mMfnrDecisionIso(-1),
      mSensorIndex(-1) {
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

  mIsPackData = MFALSE;
  mIsDownSample = MFALSE;
  MY_LOGD("mDebugDump=%d mEnableBSSOrdering=%d mDebugDrop=%d mDebugLoadIn=%d",
          mDebugDump, mEnableBSSOrdering, mDebugDrop, mDebugLoadIn);
}

BSScore::BssCore::~BssCore() {
  MY_LOGD("Bss Destructor");
}

MBOOL BSScore::BssCore::doBss(std::vector<RequestPtr>& rvReadyRequests,
                              std::vector<MUINT32>& BSSOrder,
                              int& frameNumToSkip) {
  FUNCTION_SCOPE;
  mPerfCtrler->perfBoost();
  MINT32 zipwithbss = 0;
  if (NSCam::IMetadata::getEntry<MINT32>(rvReadyRequests[0]->pAppMeta,
                                         MTK_MFNR_FEATURE_DO_ZIP_WITH_BSS,
                                         zipwithbss)) {
    MY_LOGD("%s: MTK_MFNR_FEATURE_DO_ZIP_WITH_BSS:%d", __FUNCTION__,
            zipwithbss);
  } else {
    MY_LOGD3("%s: cannot get MTK_MFNR_FEATURE_DO_ZIP_WITH_BSS", __FUNCTION__);
  }
  if (zipwithbss == 1 && mOdtUtils && mOdtUtils->is_enable()) {
    MY_LOGI("%s: disable ZipwithBss due to ODT is enable", __FUNCTION__);
    mEnableZipwithBss = 0;
  }

  if (mEnableZipwithBss == 0) {
    MY_LOGI("%s: directly return due to ZipwithBss is disable", __FUNCTION__);
    mPerfCtrler->perfRelease();
    return MFALSE;
  }

  MINT32 uniqueKey = 0;
  if (!NSCam::IMetadata::getEntry<MINT32>(rvReadyRequests[0]->pHalMeta,
                                          MTK_FEATURE_MULTIFRAME_UNIQUE_KEY,
                                          uniqueKey)) {
    MY_LOGW("get MTK_FEATURE_MULTIFRAME_UNIQUE_KEY failed");
  } else {
    auto bssReader = NSCam::IBssContainer::createInstance(
        LOG_TAG, NSCam::IBssContainer::eBssContainer_Opt_Read);
    MY_LOGD("%s:query bss container(%d) for read", __FUNCTION__, uniqueKey);
    mpBssData = bssReader->queryLock(uniqueKey);

    if (mpBssData != nullptr) {
      if (doBss_Restore(rvReadyRequests, BSSOrder, frameNumToSkip, mpBssData)) {
        bssReader->queryUnlock(mpBssData);
        mPerfCtrler->perfRelease();
        return true;
      }
    } else {
      MY_LOGD("%s:no result in BssContainer, goes doBss_Exec", __FUNCTION__);
    }
  }

  MY_LOGD("%s:query bss container(%d) for write", __FUNCTION__, uniqueKey);
  MBOOL ret = false;
  {
    std::lock_guard<std::mutex> lk(m_doBssMx);
    auto bssProducer = NSCam::IBssContainer::createInstance(
        LOG_TAG, NSCam::IBssContainer::eBssContainer_Opt_Write);
    mpBssData = bssProducer->editLock(uniqueKey);

    if (mpBssData == nullptr) {
      MY_LOGE("%s:BssContainer element is null!!, directly return",
              __FUNCTION__);
      mPerfCtrler->perfRelease();
      return false;
    }
    mpBssData->init();

    ret = doBss_Exec(rvReadyRequests, BSSOrder, frameNumToSkip);

    bssProducer->editUnlock(mpBssData);
  }
  mPerfCtrler->perfRelease();
  return ret;
}

MBOOL BSScore::BssCore::doBss_Exec(std::vector<RequestPtr>& rvReadyRequests,
                                   std::vector<MUINT32>& BSSOrder,
                                   int& frameNumToSkip) {
  FUNCTION_SCOPE;
  auto startTime = std::chrono::system_clock::now();
  MBOOL ret = MFALSE;
  std::vector<RequestPtr> doBssRequests;
  vector<int> doBssIndex, noBssIndex;

  // AIHDR need to check SE or NE based.
  handleAihdr(rvReadyRequests);

  {
    for (int i = 0; i < rvReadyRequests.size(); i++) {
      NSCam::IMetadata* pHalMeta = rvReadyRequests[i]->pHalMeta;

      MINT32 is_enable = MTK_FEATURE_BSS_PROCESS_ENABLE;
      if (tryGetMetadata<MINT32>(pHalMeta, MTK_FEATURE_BSS_PROCESS,
                                 is_enable)) {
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
            "default",
            i);
      }
#if BSS_GET_DATA_FROM_META
      NSCam::IMetadata::Memory dataInfo;
      if (!tryGetMetadata<NSCam::IMetadata::Memory>(
              pHalMeta, MTK_FEATURE_BSS_RRZO_DATA, dataInfo)) {
        MY_LOGW("MTK_FEATURE_BSS_RRZO_DATA is empty, use data from buffer");
        continue;
      }
      mvZipMemory.push_back(dataInfo);
      // first get packed RRZO data, keep it's size, format, stride
      if (!mIsPackData) {
        mIsPackData = MTRUE;
        memcpy(reinterpret_cast<void*>(&mZipData),
               reinterpret_cast<void*>(dataInfo.editArray()), sizeof(mZipData));
        MY_LOGD("mZipData size(%d, %d), total size:[%d, %d, %d]",
                mZipData.imgWidth, mZipData.imgHeight, mZipData.imgSize[0],
                mZipData.imgSize[1], mZipData.imgSize[2]);
        MY_LOGD("format:0x%x, stride:[%d, %d, %d]", mZipData.imgFormat,
                mZipData.imgStride[0], mZipData.imgStride[1],
                mZipData.imgStride[2]);
      }
#endif
    }
  }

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

  IBSS_PARAM_STRUCT bss_param;
  IBSS_WB_STRUCT workingBufferInfo;
  std::unique_ptr<MUINT8[]> bss_working_buffer;

  // main frame's input, rrzo
  mcam::IImageBuffer* pInBufRsz = pMainRequest->pInBufRsz;

  if (!mIsPackData) {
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
  }

  NSCam::IMetadata::getEntry<MBOOL>(pHalMeta, MTK_FEATURE_BSS_DOWNSAMPLE,
                                    mIsDownSample);
  if (mIsDownSample) {
    NSCam::IMetadata::Memory dataInfo;
    if (tryGetMetadata<NSCam::IMetadata::Memory>(
            pHalMeta, MTK_FEATURE_BSS_RRZO_DATA, dataInfo)) {
      memcpy(reinterpret_cast<void*>(&mZipData),
             reinterpret_cast<void*>(dataInfo.editArray()), sizeof(mZipData));
      MY_LOGD3("original img size:(%d, %d), stride:%d", mZipData.imgWidth,
               mZipData.imgHeight, mZipData.imgStride[0]);
    } else {
      MY_LOGD("cannot get MTK_FEATURE_BSS_RRZO_DATA");
    }
  }

  ExecResultInput resultParam;
  setScenarioInfo(pHalMeta, resultParam);

  // 1. Create MTK BSS Algo
  MINT64 featureCombination = 0;
  IBss* pIBss = nullptr;
  NSCam::IMetadata::getEntry<MINT64>(pHalMeta, MTK_FEATURE_CAPTURE,
                                     featureCombination);
  if (featureCombination & NSCam::NSPipelinePlugin::MTK_FEATURE_AISHUTTER2) {
    pIBss = IBss::createInstance(IDRV_BSS_OBJ_SW, BSS_AIS2);
  } else {
    pIBss = IBss::createInstance(IDRV_BSS_OBJ_SW, BSS_MFNR);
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

    memset(&bssInData, 0, sizeof(bssInData));
    memset(&bssOutData, 0, sizeof(bssOutData));

    updateBssIOInfo(pInBufRsz, bssInData);
    appendBSSInput(doBssRequests, bssInData, bssFdData);

    if (NSCam::isHalRawFormat((NSCam::EImageFormat)mZipData.imgFormat)) {
      bssInData.eType = IBSS_TYPE_PACK_RAW10;
    } else if ((NSCam::EImageFormat)mZipData.imgFormat ==
        NSCam::EImageFormat::eImgFmt_NV21) {
      bssInData.eType = IBSS_TYPE_UNPACK_NV21;
    } else {
      bssInData.eType = IBSS_TYPE_PACK_Y10;
    }
    MY_LOGD("bssInData.eType = 0x%x", bssInData.eType);

    MINT32 zipwithbss = 0;
    if (NSCam::IMetadata::getEntry<MINT32>(doBssRequests[0]->pAppMeta,
                                           MTK_MFNR_FEATURE_DO_ZIP_WITH_BSS,
                                           zipwithbss)) {
      MY_LOGD("%s: MTK_MFNR_FEATURE_DO_ZIP_WITH_BSS:%d", __FUNCTION__,
              zipwithbss);
    }
    bssInData.InputZip = zipwithbss ? MFALSE : mIsDownSample;
    MY_LOGD("bssInData.InputZip = %d", bssInData.InputZip);

    /* ODT BSS_DATAG and it's member */
    if (mOdtUtils && mOdtUtils->is_enable()) {
      IBSS_INPUT_DATA_G temp_data = bssInData;
      // memcpy(&temp_data, &bssInData, sizeof(bssInData));
      for (int i = 0; i < frameNum; i++) {
        if (i > 0)
          MY_LOGW("load BSS_DATAG failed, re-try with other index:%d", i);
        if (loadBinaryFromOdt(reinterpret_cast<void*>(&bssInData),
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

      MINT32 hint = 0;
      if (NSCam::IMetadata::getEntry<MINT32>(
              doBssRequests[0]->pAppMeta,
              MTK_CONTROL_CAPTURE_HINT_FOR_ISP_TUNING, hint)) {
        MY_LOGD("%s: MTK_CONTROL_CAPTURE_HINT_FOR_ISP_TUNING:%d", __FUNCTION__,
                hint);
      }
      if (hint > 0) {
        bssInData.InputZip = MTRUE;
        MY_LOGI("set bssInData.InputZip = %d because it's isphidl ODT",
                bssInData.InputZip);
      }

      //-------------------------------------------------------------
      bssFdData.resize(doBssRequests.size());
      for (int i = 0; i < doBssRequests.size(); i++) {
        loadBinaryFromOdt(reinterpret_cast<void*>(&bssFdData[i].facedata),
                          sizeof(IBssFaceMetadata), EStage_T::EStage_BSS,
                          eModule::kBSS_FD_INFO, "BSS_FD_INFO", i);
        bssInData.Face[i] = &bssFdData[i].facedata;

        loadBinaryFromOdt(reinterpret_cast<void*>(&bssFdData[i].faces),
                          sizeof(IBssFace) * 15, EStage_T::EStage_BSS,
                          eModule::kBSS_FACES, "BSS_FACES", i);
        bssInData.Face[i]->faces = &(bssFdData[i].faces[0]);

        loadBinaryFromOdt(reinterpret_cast<void*>(&bssFdData[i].posInfo),
                          sizeof(IBssFaceInfo) * 15, EStage_T::EStage_BSS,
                          eModule::kBSS_POS, "BSS_POS", i);
        bssInData.Face[i]->posInfo = &(bssFdData[i].posInfo[0]);

        loadImageFromOdt(doBssRequests[i]->pInBufRsz, EStage_T::EStage_BSS,
                         eModule::kBSS_IN, i);
        MY_LOGD("doBssRequests[%d] va:%p", i,
          reinterpret_cast<void*>(doBssRequests[i]->pInBufRsz->getBufVA(0)));
      }
    }
    collectPreBSSExifData(doBssRequests, bss_param, bssInData);

    auto b = pIBss->BssMain(IBSS_PROC3, &bssInData, &bssOutData);

    /* ODT BSS_OUT */
    if (mOdtUtils && mOdtUtils->is_enable()) {
      loadBinaryFromOdt(reinterpret_cast<void*>(&bssOutData),
                        sizeof(IBSS_OUTPUT_DATA), EStage_T::EStage_BSS,
                        eModule::kBSS_OUT, "BSS_OUT");
    }

    // dump bss input info to text file for bss simulation
    dumpBssInputData2File(pMainRequest, bss_param, bssInData, bssOutData,
                          doBssRequests, pIBss);

    if (b != S_BSS_OK) {
      MY_LOGE("MTKBss::Main returns failed (%d)", (int)b);
      goto lbExit;
    }

    // Update number of dropped frame
    {
      frameNumToSkip = bssOutData.i4SkipFrmCnt;

      NSCam::IMetadata* pInHalMeta = pMainRequest->pHalMeta;
      // From metadata hint
      MINT32 forceDropNum = -1;
      if (NSCam::IMetadata::getEntry<MINT32>(
              pInHalMeta, MTK_FEATURE_BSS_FORCE_DROP_NUM, forceDropNum)) {
        if (MY_UNLIKELY(forceDropNum > -1)) {
          MY_LOGD(
              "%s: metadata force drop frame count = %d, original bss drop "
              "frame = %zu",
              __FUNCTION__, forceDropNum, frameNumToSkip);
          WRITE_EXECUTION_LOG_INTO_FILE(pInHalMeta, resultParam,
                                        "metadata force BSS drop frame count = "
                                        "%d, original drop frame = %d",
                                        forceDropNum, frameNumToSkip);
          frameNumToSkip = static_cast<size_t>(forceDropNum);
        }
      }

      // From adb property
      forceDropNum = NSCam::Utils::Properties::property_get_int32(
          "vendor.mfll.drop_num", -1);
      if (MY_UNLIKELY(forceDropNum > -1)) {
        MY_LOGD(
            "%s: adb force drop frame count = %d, original bss drop frame = "
            "%d",
            __FUNCTION__, forceDropNum, frameNumToSkip);
        WRITE_EXECUTION_LOG_INTO_FILE(
            pInHalMeta, resultParam,
            "adb force BSS drop frame count = %d, original drop frame = %d",
            forceDropNum, frameNumToSkip);
        frameNumToSkip = static_cast<size_t>(forceDropNum);
      }

      // due to capture M and blend N
      MINT32 selectedBssCount = doBssRequests.size();
      if (MY_LIKELY(NSCam::IMetadata::getEntry<MINT32>(
              pInHalMeta, MTK_FEATURE_BSS_SELECTED_FRAME_COUNT,
              selectedBssCount))) {
        int frameNumToSkipBase = static_cast<int>(doBssRequests.size()) -
                                 static_cast<int>(selectedBssCount);
        if (MY_UNLIKELY(frameNumToSkip < frameNumToSkipBase)) {
          MY_LOGD("%s: update drop frame count = %d, original drop frame = %d",
                  __FUNCTION__, frameNumToSkipBase, frameNumToSkip);
          WRITE_EXECUTION_LOG_INTO_FILE(
              pInHalMeta, resultParam,
              "due to blend num, update BSS drop frame count = %d, original "
              "drop frame = %d",
              forceDropNum, frameNumToSkip);
          frameNumToSkip = static_cast<size_t>(frameNumToSkipBase);
        }
      }
    }

    std::vector<MINT32> vNewOrdering;
    MUINT32 order = 0;
    for (size_t i = 0, bss_idx = 0, non_bss_idx = 0; i < rvReadyRequests.size();
         i++) {
      NSCam::IMetadata* pHalMeta = rvReadyRequests[i]->pHalMeta;
      MINT32 is_enable = MTK_FEATURE_BSS_PROCESS_ENABLE;
      if (tryGetMetadata<MINT32>(pHalMeta, MTK_FEATURE_BSS_PROCESS,
                                 is_enable)) {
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
      } else {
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

    MY_LOGD("BSS frameNumToSkip: %d", frameNumToSkip);
    collectPostBSSExifData(doBssRequests, vNewOrdering, bssOutData);

    auto endTime = std::chrono::system_clock::now();
    auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(
        endTime - startTime);

    std::stringstream sstream;
    sstream << "BSS execute time: " << duration.count() << "ms, frame order: ";
    for (int i = 0; (i + frameNumToSkip) < doBssRequests.size(); i++) {
      sstream << "F" << doBssRequests[bssOutData.originalOrder[i]]->frameNo
              << " ";
    }
    if (frameNumToSkip > 0) {
      sstream << ",Skip Frame: ";

      for (int i = vNewOrdering.size() - frameNumToSkip;
           i < doBssRequests.size(); i++) {
        sstream << "F" << doBssRequests[bssOutData.originalOrder[i]]->frameNo
                << " ";
      }
    }
    MY_LOGI("%s", sstream.str().c_str());
    WRITE_EXECUTION_LOG_INTO_FILE(pHalMeta, resultParam, "%s",
                                  sstream.str().c_str());
    if (mEnableBSSOrdering == 0) {
      WRITE_EXECUTION_LOG_INTO_FILE(
          pHalMeta, resultParam, "DisEnable BSS order, golden frame:%d",
          doBssRequests[bssOutData.originalOrder[0]]->frameNo);
    }
    if (doBssRequests.size() - frameNumToSkip < 2) {
      WRITE_EXECUTION_LOG_INTO_FILE(
          pHalMeta, resultParam,
          "Drop to 1 after BSS!! go to Single Capture!!");
    }
  }

  ret = MTRUE;

lbExit:
  pIBss->destroyInstance();
  pIBss = nullptr;

  return ret;
}

MBOOL BSScore::BssCore::doBss_Restore(std::vector<RequestPtr>& rvReadyRequests,
                                      std::vector<MUINT32>& BSSOrder,
                                      int& frameNumToSkip,
                                      BSS_DATATYPE* bssData) {
  FUNCTION_SCOPE;
  auto startTime = std::chrono::system_clock::now();
  MBOOL ret = MFALSE;
  std::vector<RequestPtr> doBssRequests;
  vector<int> doBssIndex, noBssIndex;

  {
    for (int i = 0; i < rvReadyRequests.size(); i++) {
      NSCam::IMetadata* pHalMeta = rvReadyRequests[i]->pHalMeta;

      MINT32 is_enable = MTK_FEATURE_BSS_PROCESS_ENABLE;
      if (tryGetMetadata<MINT32>(pHalMeta, MTK_FEATURE_BSS_PROCESS,
                                 is_enable)) {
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
            "default",
            i);
      }
    }
  }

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

  IBSS_PARAM_STRUCT bss_param;

  // main frame's input, rrzo
  mcam::IImageBuffer* pInBufRsz = pMainRequest->pInBufRsz;

  ExecResultInput resultParam;
  setScenarioInfo(pHalMeta, resultParam);

  MINT64 featureCombination = 0;
  IBss* pIBss = nullptr;
  NSCam::IMetadata::getEntry<MINT64>(pHalMeta, MTK_FEATURE_CAPTURE,
                                     featureCombination);
  if (featureCombination & NSCam::NSPipelinePlugin::MTK_FEATURE_AISHUTTER2) {
    pIBss = IBss::createInstance(IDRV_BSS_OBJ_SW, BSS_AIS2);
  } else {
    pIBss = IBss::createInstance(IDRV_BSS_OBJ_SW, BSS_MFNR);
  }

  if (pIBss == NULL) {
    MY_LOGE("%s: create BSS instance failed", __FUNCTION__);
    return MFALSE;
  }

  if (pIBss->BssInit(NULL, NULL) != S_BSS_OK) {
    MY_LOGE("%s: init MTKBss failed", __FUNCTION__);
    goto lbExit;
  }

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

  {
    IBSS_INPUT_DATA_G bssInData;
    IBSS_OUTPUT_DATA bssOutData;
    vector<MTKBSSFDInfo> bssFdData;

    memset(&bssInData, 0, sizeof(bssInData));
    memset(&bssOutData, 0, sizeof(bssOutData));

    // reload FD data from BSSContainer for restore.
    {
      vector<int64_t> timestamps(doBssRequests.size(), 0);
      NSCam::MSize imgSize;

      struct T {
        int64_t val;
        MBOOL result;
        T() : val(-1), result(MFALSE) {}
      } timestamp;

      struct R {
        NSCam::MRect val;
        MBOOL result;
        R() : val(0, 0), result(MFALSE) {}
      } p1ScalarRgn;

      for (size_t idx = 0; idx < doBssRequests.size(); idx++) {
        NSCam::IMetadata* pAppMeta = doBssRequests[idx]->pAppMeta;
        NSCam::IMetadata* pHalMeta = doBssRequests[idx]->pHalMeta;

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

        timestamps[idx] = timestamp.val;

        p1ScalarRgn.result = NSCam::IMetadata::getEntry<NSCam::MRect>(
            pHalMeta, MTK_P1NODE_SCALAR_CROP_REGION, p1ScalarRgn.val);

        MY_LOGD3("%s:=========================", __FUNCTION__);
        MY_LOGD3("%s: Get p1ScalarRgn -> %d, p1ScalarRgn->: (%d, %d)",
                 __FUNCTION__, p1ScalarRgn.result, p1ScalarRgn.val.s.w,
                 p1ScalarRgn.val.s.h);
        MY_LOGD3("%s:=========================", __FUNCTION__);

        imgSize = p1ScalarRgn.val.s;
      }

      /* set fd info */
      // 1.1 create IFDContainer instance
      MINT32 ISP_tuningHint =
          MTK_CONTROL_CAPTURE_HINT_FOR_ISP_TUNING_DEFAULT_NONE;
      if (doBssRequests.size() > 0) {
        NSCam::IMetadata* pAppMeta = doBssRequests[0]->pAppMeta;
        if (!tryGetMetadata<MINT32>(pAppMeta,
                                    MTK_CONTROL_CAPTURE_HINT_FOR_ISP_TUNING,
                                    ISP_tuningHint)) {
          MY_LOGW(
              "can not get tag MTK_CONTROL_CAPTURE_HINT_FOR_ISP_TUNING"
              " from metadata, addr:%p. assume not isp hidl",
              pAppMeta);
        }
      }

      NSCam::IFDContainer::eFDContainer_Opt fdOPT =
          NSCam::IFDContainer::eFDContainer_Opt_Read;
      MY_LOGD("fdOPT:0x%d", fdOPT);

      // 2.1 query fd info by timestamps, fdData must be return after use
      auto fdReader = NSCam::IFDContainer::createInstance(LOG_TAG, fdOPT);
      vector<FD_DATATYPE> fdData_clone;
      fdData_clone.resize(timestamps.size());
      vector<FD_DATATYPE*> fdData;
      fdData.resize(timestamps.size());

      for (size_t i = 0; i < fdData.size(); i++) {
        auto data =
            fdReader->queryLock(timestamps[i] - FD_TOLERENCE, timestamps[i]);
        MY_LOGD3("query timestamp:%" PRId64 " to %" PRId64 "",
                timestamps[i] - FD_TOLERENCE, timestamps[i]);
        if (!data.empty()) {
          for (int k = 0; k < data.size(); k++)
            MY_LOGD3("timestamp[%d]:%" PRId64 "", k,
                    data[k]->facedata.timestamp);

          fdData_clone[i] = *data.back();
          fdData[i] = &fdData_clone[i];
        }
        if (NSCam::Utils::Properties::property_get_int32(
                "vendor.mfll.bss_fd_dump", -1) == 1)
          fdReader->dumpInfo();
        fdReader->queryUnlock(data);
      }

      // 2.2 NDD face data
      {
        if (MY_LIKELY(fdData.size() == doBssRequests.size())) {
          // dump fd binary for each frame
          for (size_t idx = 0; idx < doBssRequests.size(); idx++) {
            RequestPtr& request = doBssRequests[idx];
            NSCam::IMetadata* pHalMeta = request->pHalMeta;

            if (pHalMeta == nullptr) {
              MY_LOGE("HalMeta is not found");
              continue;
            }

            {
              NSCam::TuningUtils::NddData data;
              NSCam::TuningUtils::INdd* ins =
                  NSCam::TuningUtils::INdd::getInstance();
              NSCam::TuningUtils::eCategory category;
              ins->query_ndd_info(*pHalMeta, category, data);
              data.stage = NSIspTuning::EStage_T::EStage_BSS;
              data.sensorId =
                  static_cast<NSCam::TuningUtils::eSensorId>(mSensorIndex);

              eModule port = eModule::kBSS_FD_MAIN;
              FD_DATATYPE dummyFd;

              MY_LOGD3(
                  "NDD2.0: BSS_FD_MAIN port(%d) feature(%d) ts(%d) Req(%d) "
                  "Frame(%d) stage(%d)",
                  port, data.feature, data.timestamp, data.requestNo,
                  data.frameNo, data.stage);
              NDD_DUMP(
                  NSCam::TuningUtils::eCategory::kCAPTURE, port, data,
                  reinterpret_cast<void*>(fdData[idx] ? fdData[idx] : &dummyFd),
                  sizeof(FD_DATATYPE));
            }
          }
        } else {
          MY_LOGE(
              "%s: query fdData size is not sync. input_ts(%zu), query(%zu), "
              "expect(%zu)",
              __FUNCTION__, timestamps.size(), fdData.size(),
              doBssRequests.size());
        }
      }

      // 3. fill fd info to bss fd info
      {
        if (MY_LIKELY(fdData.size() == doBssRequests.size())) {
          bssFdData.resize(fdData.size());
          for (size_t idx = 0; idx < fdData.size(); idx++) {
            if (fdData[idx] != nullptr && imgSize.w > 0 && imgSize.h > 0) {
              bssFdData[idx].parser(*fdData[idx]);
              bssInData.Face[idx] = &bssFdData[idx].facedata;
              MY_LOGD("bssInData.Face[idx].number_of_faces: %d",
                      bssInData.Face[idx]->number_of_faces);
              MY_LOGD("face rect (%d, %d) (%d, %d)",
                      bssInData.Face[idx]->faces->rect[0],
                      bssInData.Face[idx]->faces->rect[1],
                      bssInData.Face[idx]->faces->rect[2],
                      bssInData.Face[idx]->faces->rect[3]);
              FUNC_TRANS_FD_TO_NOR(bssInData.Face[idx]->faces->rect[0],
                                   imgSize.w);
              FUNC_TRANS_FD_TO_NOR(bssInData.Face[idx]->faces->rect[1],
                                   imgSize.h);
              FUNC_TRANS_FD_TO_NOR(bssInData.Face[idx]->faces->rect[2],
                                   imgSize.w);
              FUNC_TRANS_FD_TO_NOR(bssInData.Face[idx]->faces->rect[3],
                                   imgSize.h);
              for (int i = 0;
                   i < bssInData.Face[idx]->number_of_faces && i < 15; i++) {
                FUNC_TRANS_FD_TO_NOR(bssInData.Face[idx]->leyex0[i], imgSize.w);
                FUNC_TRANS_FD_TO_NOR(bssInData.Face[idx]->leyey0[i], imgSize.h);
                FUNC_TRANS_FD_TO_NOR(bssInData.Face[idx]->leyex1[i], imgSize.w);
                FUNC_TRANS_FD_TO_NOR(bssInData.Face[idx]->leyey1[i], imgSize.h);
                FUNC_TRANS_FD_TO_NOR(bssInData.Face[idx]->reyex0[i], imgSize.w);
                FUNC_TRANS_FD_TO_NOR(bssInData.Face[idx]->reyey0[i], imgSize.h);
                FUNC_TRANS_FD_TO_NOR(bssInData.Face[idx]->reyex1[i], imgSize.w);
                FUNC_TRANS_FD_TO_NOR(bssInData.Face[idx]->reyey1[i], imgSize.h);
                FUNC_TRANS_FD_TO_NOR(bssInData.Face[idx]->nosex[i], imgSize.w);
                FUNC_TRANS_FD_TO_NOR(bssInData.Face[idx]->nosey[i], imgSize.h);
                FUNC_TRANS_FD_TO_NOR(bssInData.Face[idx]->mouthx0[i],
                                     imgSize.w);
                FUNC_TRANS_FD_TO_NOR(bssInData.Face[idx]->mouthy0[i],
                                     imgSize.h);
                FUNC_TRANS_FD_TO_NOR(bssInData.Face[idx]->mouthx1[i],
                                     imgSize.w);
                FUNC_TRANS_FD_TO_NOR(bssInData.Face[idx]->mouthy1[i],
                                     imgSize.h);
                FUNC_TRANS_FD_TO_NOR(bssInData.Face[idx]->leyeux[i], imgSize.w);
                FUNC_TRANS_FD_TO_NOR(bssInData.Face[idx]->leyeuy[i], imgSize.h);
                FUNC_TRANS_FD_TO_NOR(bssInData.Face[idx]->leyedx[i], imgSize.w);
                FUNC_TRANS_FD_TO_NOR(bssInData.Face[idx]->leyedy[i], imgSize.h);
                FUNC_TRANS_FD_TO_NOR(bssInData.Face[idx]->reyeux[i], imgSize.w);
                FUNC_TRANS_FD_TO_NOR(bssInData.Face[idx]->reyeuy[i], imgSize.h);
                FUNC_TRANS_FD_TO_NOR(bssInData.Face[idx]->reyedx[i], imgSize.w);
                FUNC_TRANS_FD_TO_NOR(bssInData.Face[idx]->reyedy[i], imgSize.h);
              }
            } else {
              bssInData.Face[idx] = nullptr;
              MY_LOGD("%s: fdData query from FDcontainer is null",
                      __FUNCTION__);
            }
          }
        } else {
          MY_LOGE(
              "%s: query fdData size is not sync. input_ts(%zu), query(%zu), "
              "expect(%zu)",
              __FUNCTION__, timestamps.size(), fdData.size(),
              doBssRequests.size());
        }
      }
    }

    // load BSS_DATAG from BSScontainer
    IBSS_INPUT_DATA_G temp_data = bssInData;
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
    memcpy(&bssOutData, &bssData->bssOutputData, sizeof(IBSS_OUTPUT_DATA));

    // dump bss input info to text file for bss simulation
    dumpBssInputData2File(pMainRequest, bss_param, bssInData, bssOutData,
                          doBssRequests, pIBss);

    // Update number of dropped frame
    {
      frameNumToSkip = bssOutData.i4SkipFrmCnt;
      NSCam::IMetadata* pInHalMeta = pMainRequest->pHalMeta;
      // From metadata hint
      MINT32 forceDropNum = -1;
      if (NSCam::IMetadata::getEntry<MINT32>(
              pInHalMeta, MTK_FEATURE_BSS_FORCE_DROP_NUM, forceDropNum)) {
        if (MY_UNLIKELY(forceDropNum > -1)) {
          MY_LOGD(
              "%s: metadata force drop frame count = %d, original bss drop "
              "frame = %d",
              __FUNCTION__, forceDropNum, frameNumToSkip);
          WRITE_EXECUTION_LOG_INTO_FILE(
              pInHalMeta, resultParam,
              "RestoreBss metadata force BSS drop frame count = %d, original "
              "drop frame = %d",
              forceDropNum, frameNumToSkip);
          frameNumToSkip = static_cast<size_t>(forceDropNum);
        }
      }

      // From adb property
      forceDropNum = NSCam::Utils::Properties::property_get_int32(
          "vendor.mfll.drop_num", -1);
      if (MY_UNLIKELY(forceDropNum > -1)) {
        MY_LOGD(
            "%s: adb force drop frame count = %d, original bss drop frame = "
            "%d",
            __FUNCTION__, forceDropNum, frameNumToSkip);
        WRITE_EXECUTION_LOG_INTO_FILE(pInHalMeta, resultParam,
                                      "RestoreBss adb force BSS drop frame "
                                      "count = %d, original drop frame = %d",
                                      forceDropNum, frameNumToSkip);
        frameNumToSkip = static_cast<size_t>(forceDropNum);
      }

      // due to capture M and blend N
      MINT32 selectedBssCount = doBssRequests.size();
      if (MY_LIKELY(NSCam::IMetadata::getEntry<MINT32>(
              pInHalMeta, MTK_FEATURE_BSS_SELECTED_FRAME_COUNT,
              selectedBssCount))) {
        int frameNumToSkipBase = static_cast<int>(doBssRequests.size()) -
                                 static_cast<int>(selectedBssCount);
        if (MY_UNLIKELY(frameNumToSkip < frameNumToSkipBase)) {
          MY_LOGD("%s: update drop frame count = %d, original drop frame = %d",
                  __FUNCTION__, frameNumToSkipBase, frameNumToSkip);
          WRITE_EXECUTION_LOG_INTO_FILE(
              pInHalMeta, resultParam,
              "RestoreBss due to blend num, update BSS drop frame count = %d, "
              "original drop frame = %d",
              forceDropNum, frameNumToSkip);
          frameNumToSkip = static_cast<size_t>(frameNumToSkipBase);
        }
      }
    }

    std::vector<MINT32> vNewOrdering;
    MUINT32 order = 0;

    for (size_t i = 0, bss_idx = 0, non_bss_idx = 0; i < rvReadyRequests.size();
         i++) {
      NSCam::IMetadata* pHalMeta = rvReadyRequests[i]->pHalMeta;
      MINT32 is_enable = MTK_FEATURE_BSS_PROCESS_ENABLE;
      if (tryGetMetadata<MINT32>(pHalMeta, MTK_FEATURE_BSS_PROCESS,
                                 is_enable)) {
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
      } else {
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

    MY_LOGD("BSS frameNumToSkip: %d", frameNumToSkip);

    auto endTime = std::chrono::system_clock::now();
    auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(
        endTime - startTime);

    std::stringstream sstream;
    sstream << "BSS Restore time: " << duration.count() << "ms, frame order: ";

    for (int i = 0; (i + frameNumToSkip) < doBssRequests.size(); i++) {
      sstream << "F" << doBssRequests[bssOutData.originalOrder[i]]->frameNo
              << " ";
    }

    if (frameNumToSkip > 0) {
      sstream << ",Skip Frame: ";

      for (int i = vNewOrdering.size() - frameNumToSkip;
           i < doBssRequests.size(); i++) {
        sstream << "F" << doBssRequests[bssOutData.originalOrder[i]]->frameNo
                << " ";
      }
    }

    MY_LOGI("%s", sstream.str().c_str());
    WRITE_EXECUTION_LOG_INTO_FILE(pHalMeta, resultParam, "%s",
                                  sstream.str().c_str());
    if (mEnableBSSOrdering == 0) {
      WRITE_EXECUTION_LOG_INTO_FILE(
          pHalMeta, resultParam,
          "RestoreBss DisEnable BSS order, golden frame:%d",
          doBssRequests[bssOutData.originalOrder[0]]->frameNo);
    }
    if (doBssRequests.size() - frameNumToSkip < 2) {
      WRITE_EXECUTION_LOG_INTO_FILE(
          pHalMeta, resultParam,
          "RestoreBss Drop to 1 after BSS!! go to Single Capture!!");
    }
  }

  ret = MTRUE;
lbExit:
  pIBss->destroyInstance();
  pIBss = nullptr;

  return ret;
}

MBOOL BSScore::BssCore::retrieveGmvInfo(NSCam::IMetadata* pMetadata,
                                        int& x,
                                        int& y,
                                        NSCam::MSize& size) const {
  MBOOL ret = MTRUE;
  NSCam::MSize rrzoSize;
  NSCam::IMetadata::IEntry entry;
  struct __confidence {
    MINT32 x;
    MINT32 y;
    __confidence() : x(0), y(0) {}
  } confidence;

  /* get size first */
  ret = tryGetMetadata<NSCam::MSize>(pMetadata, MTK_P1NODE_RESIZER_SIZE,
                                     rrzoSize);
  if (ret != MTRUE) {
    MY_LOGE("%s: cannot get rzo size", __FUNCTION__);
    goto lbExit;
  }

  entry = pMetadata->entryFor(MTK_EIS_REGION);

  /* check if a valid EIS_REGION */
  if (entry.count() < LMV_REGION_INDEX_SIZE) {
    MY_LOGW("%s: entry is not a valid LMV_REGION, size = %d", __FUNCTION__,
            entry.count());
    ret = MFALSE;
    goto lbExit;
  }

  /* read confidence */
  confidence.x = static_cast<MINT32>(
      entry.itemAt(LMV_REGION_INDEX_CONFX, NSCam::Type2Type<MINT32>()));
  confidence.y = static_cast<MINT32>(
      (MINT32)entry.itemAt(LMV_REGION_INDEX_CONFY, NSCam::Type2Type<MINT32>()));

  /* to read GMV if confidence is enough */
  if (confidence.x > MFC_GMV_CONFX_TH) {
    x = entry.itemAt(LMV_REGION_INDEX_GMVX, NSCam::Type2Type<MINT32>());
  }

  if (confidence.y > MFC_GMV_CONFY_TH) {
    y = entry.itemAt(LMV_REGION_INDEX_GMVY, NSCam::Type2Type<MINT32>());
  }

  size = rrzoSize;

  MY_LOGD("LMV info conf(x,y) = (%d, %d), gmv(x, y) = (%d, %d)", confidence.x,
          confidence.y, x, y);

lbExit:
  return ret;
}

BSScore::GMV BSScore::BssCore::calMotionVector(NSCam::IMetadata* pMetadata,
                                               MBOOL isMain) const {
  BSScore::GMV mv;
  NSCam::MSize rrzoSize;
  NSCam::MRect p1ScalarRgn;
  MBOOL ret = MTRUE;

  /* to get GMV info and the working resolution */
  ret = retrieveGmvInfo(pMetadata, mv.x, mv.y, rrzoSize);
  if (ret == MTRUE) {
    ret = tryGetMetadata<NSCam::MRect>(pMetadata, MTK_P1NODE_SCALAR_CROP_REGION,
                                       p1ScalarRgn);
  }

  /* if works, mapping it from rzoDomain to MfllCore domain */
  if (ret == MTRUE) {
    /* the first frame, set GMV as zero */
    if (isMain) {
      mv.x = 0;
      mv.y = 0;
    }

    MY_LOGD("GMV(x,y)=(%d,%d), unit based on resized RAW", mv.x, mv.y);

    MY_LOGD("p1node scalar crop rgion (width): %d, gmv domain(width): %d",
            p1ScalarRgn.s.w, rrzoSize.w);
    /**
     *  the cropping crops height only, not for width. Hence, just
     *  simply uses width to calculate the ratio.
     */
    float ratio =
        static_cast<float>(p1ScalarRgn.s.w) / static_cast<float>(rrzoSize.w);
    MY_LOGD("%s: ratio = %f", __FUNCTION__, ratio);

    // we don't need floating computing because GMV is formated
    // with 8 bits floating point
    mv.x *= ratio;
    mv.y *= ratio;

    /* normalization */
    mv.x = mv.x >> 8;
    mv.y = mv.y >> 8;

    // assume the ability of EIS algo, which may seach near by
    // N pixels only, so if the GMV is more than N pixels,
    // we clip it

    auto CLIP = [](int x, const int n) -> int {
      if (x < -n)
        return -n;
      else if (x > n)
        return n;
      else
        return x;
    };

    // Hence we've already known that search region is 32 by 32
    // pixel based on RRZO domain, we can map it to full size
    // domain and makes clip if it's out-of-boundary.
    int c = static_cast<int>(ratio * 32.0f);
    mv.x = CLIP(mv.x, c);
    mv.y = CLIP(mv.y, c);

    MY_LOGI("GMV'(x,y)=(%d,%d), unit: Mfll domain", mv.x, mv.y);
  }
  return mv;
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
  if (mOdtUtils && mOdtUtils->is_enable() && mDbParam != nullptr) {
    for (int i = 0; i < frameNum; i++) {
      if (i > 0)
        MY_LOGW("load BSS_TUNING failed, re-try with other index:%d", i);
      if (loadBinaryFromOdt(reinterpret_cast<void*>(mDbParam.get()),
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
  if (mOdtUtils && mOdtUtils->is_enable()) {
    for (int i = 0; i < frameNum; i++) {
      if (i > 0)
        MY_LOGW("load BSS_PARAM failed, re-try with other index:%d", i);
      if (loadBinaryFromOdt(reinterpret_cast<void*>(&p),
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

  memset(&bss_input, 0, sizeof(bss_input));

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

MBOOL BSScore::BssCore::appendBSSInput(std::vector<RequestPtr>& rvRequests,
                                       IBSS_INPUT_DATA_G& bss_input,
                                       vector<MTKBSSFDInfo>& bss_fddata) {
  FUNCTION_SCOPE;

  MINT32 idx = 0;
  vector<int64_t> timestamps(rvRequests.size(), 0);
  NSCam::MSize imgSize;

  MY_LOGD("appendBSSInput for (%zu) frames", rvRequests.size());
  for (size_t idx = 0; idx < rvRequests.size(); idx++) {
    RequestPtr& request = rvRequests[idx];

    MY_LOGD("idx(%zu) reqNo(%d) frameNo(%d)", idx, request->requestNo,
            request->frameNo);

    NSCam::IMetadata* pHalMeta = request->pHalMeta;
    NSCam::IMetadata* pAppMeta = request->pAppMeta;

    {
      struct T {
        int64_t val;
        MBOOL result;
        T() : val(-1), result(MFALSE) {}
      } timestamp;

      struct R {
        NSCam::MRect val;
        MBOOL result;
        R() : val(0, 0), result(MFALSE) {}
      } p1ScalarRgn;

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

      timestamps[idx] = timestamp.val;

      p1ScalarRgn.result = NSCam::IMetadata::getEntry<NSCam::MRect>(
          pHalMeta, MTK_P1NODE_SCALAR_CROP_REGION, p1ScalarRgn.val);

      MY_LOGD3("%s:=========================", __FUNCTION__);
      MY_LOGD3("%s: Get p1ScalarRgn -> %d, p1ScalarRgn->: (%d, %d)",
               __FUNCTION__, p1ScalarRgn.result, p1ScalarRgn.val.s.w,
               p1ScalarRgn.val.s.h);
      MY_LOGD3("%s:=========================", __FUNCTION__);

      imgSize = p1ScalarRgn.val.s;
    }

    auto pInBufRsz = request->pInBufRsz;

    if (mIsPackData) {
      bss_input.apbyBssInImg[idx] = reinterpret_cast<MUINT8*>(
          (MINTPTR)mvZipMemory[idx].editArray() + sizeof(ZipOutData));
    } else if (pInBufRsz != NULL) {
      bss_input.apbyBssInImg[idx] =
          reinterpret_cast<MUINT8*>(pInBufRsz->getBufVA(0));
    } else {
      CHECK_OBJECT(pInBufRsz);
    }

    MY_LOGD("gmv(%d,%d) pBuf(%p) ts(%lld)", bss_input.gmv[idx].x,
            bss_input.gmv[idx].y, bss_input.apbyBssInImg[idx], timestamps[idx]);
  }

  /* set fd info */
  {
    // 1.1 create IFDContainer instance
    MINT32 ISP_tuningHint =
        MTK_CONTROL_CAPTURE_HINT_FOR_ISP_TUNING_DEFAULT_NONE;
    MINT32 zipwithbss = 0;

    if (rvRequests.size() > 0) {
      NSCam::IMetadata* pAppMeta = rvRequests[0]->pAppMeta;

      if (!tryGetMetadata<MINT32>(pAppMeta,
                                  MTK_CONTROL_CAPTURE_HINT_FOR_ISP_TUNING,
                                  ISP_tuningHint)) {
        MY_LOGW(
            "can not get tag MTK_CONTROL_CAPTURE_HINT_FOR_ISP_TUNING"
            " from metadata, addr:%p. assume not isp hidl",
            pAppMeta);
      }

      if (NSCam::IMetadata::getEntry<MINT32>(
              pAppMeta, MTK_MFNR_FEATURE_DO_ZIP_WITH_BSS, zipwithbss)) {
        MY_LOGD("%s: MTK_MFNR_FEATURE_DO_ZIP_WITH_BSS:%d", __FUNCTION__,
                zipwithbss);
      } else {
        MY_LOGD3("%s: cannot get MTK_MFNR_FEATURE_DO_ZIP_WITH_BSS",
                 __FUNCTION__);
      }
    }

    // 1.2 reload face data for on-device tuning
    if (mDebugLoadIn == 2 && !timestamps.empty()) {
      NSCam::IFDContainer::eFDContainer_Opt fdOPT =
          NSCam::IFDContainer::eFDContainer_Opt_Write;
      auto fdWriter = NSCam::IFDContainer::createInstance(LOG_TAG, fdOPT);

      MY_LOGD("Face data load in: fdOPT:0x%d", fdOPT);

      // read in each faceinfo and write to FD container
      for (size_t idx = 0; idx < timestamps.size(); idx++) {
        MY_LOGD("Load face(%zu)", idx);

        FD_DATATYPE loadIn;
        // reload from file
        {
          NSCam::TuningUtils::FileReadRule rule;
          char filepath[MFLLBSS_FILE_PATH_LEN_MAX] = {0};

          // load
          rule.getFile_FD_DATA(idx, "EIspProfile_MFNR_Before_Blend", filepath,
                               sizeof(filepath) - 1, "BssCore");

          MY_LOGD("Load face info file path: %s", filepath);
          if (!readFromBinary(filepath, reinterpret_cast<char*>(&loadIn),
                              sizeof(FD_DATATYPE))) {
            MY_LOGE("Load face(%zu) fail", idx);
            continue;
          }

          // validate
          if (loadIn.sensorId < 0) {
            MY_LOGD("Load face(%zu) is invalid, original face info is null",
                    idx);
            continue;
          }
          // pre-processing
          loadIn.facedata.timestamp = timestamps[idx];
          loadIn.facedata.gmData = nullptr;  // don't use it
        }
        FD_DATATYPE* fdData = fdWriter->editLock(timestamps[idx]);
        if (fdData != NULL) {
          memcpy(fdData, &loadIn, sizeof(FD_DATATYPE));

          fdWriter->editUnlock(fdData);
        } else {
          MY_LOGE("%s: get container FD buffer null", __FUNCTION__);
        }
      }
    }

    // 1.3 reload face data with ODT
    if (mOdtUtils && mOdtUtils->is_enable() && !timestamps.empty()) {
      NSCam::IFDContainer::eFDContainer_Opt fdOPT =
          NSCam::IFDContainer::eFDContainer_Opt_Write;
      auto fdWriter = NSCam::IFDContainer::createInstance(LOG_TAG, fdOPT);

      MY_LOGD("Face data load in: fdOPT:0x%d", fdOPT);

      // read in each faceinfo and write to FD container
      for (size_t idx = 0; idx < timestamps.size(); idx++) {
        MY_LOGD("Load face(%zu)", idx);

        FD_DATATYPE loadIn;
        /* ODT BSS_FD_MAIN */
        {
          if (loadBinaryFromOdt(reinterpret_cast<void*>(&loadIn),
                                sizeof(FD_DATATYPE), EStage_T::EStage_BSS,
                                eModule::kBSS_FD_MAIN, "BSS_FD_MAIN", idx)) {
            // validate
            if (loadIn.sensorId < 0) {
              MY_LOGD("Load face(%zu) is invalid, original face info is null",
                      idx);
              continue;
            }
            // pre-processing
            loadIn.facedata.timestamp = timestamps[idx];
            loadIn.facedata.gmData = nullptr;  // don't use it
          }
        }
        FD_DATATYPE* fdData = fdWriter->editLock(timestamps[idx]);
        if (fdData != NULL) {
          memcpy(fdData, &loadIn, sizeof(FD_DATATYPE));

          fdWriter->editUnlock(fdData);
        } else {
          MY_LOGE("%s: get container FD buffer null", __FUNCTION__);
        }
      }
    }

    // read FD data from FDContainer
    NSCam::IFDContainer::eFDContainer_Opt fdOPT =
        NSCam::IFDContainer::eFDContainer_Opt_Read;
    MY_LOGD("fdOPT:0x%d", fdOPT);

    // 2.1 query fd info by timestamps, fdData must be return after use
    auto fdReader = NSCam::IFDContainer::createInstance(LOG_TAG, fdOPT);
    vector<FD_DATATYPE> fdData_clone;
    fdData_clone.resize(timestamps.size());
    vector<FD_DATATYPE*> fdData;
    fdData.resize(timestamps.size());

    for (size_t i = 0; i < fdData.size(); i++) {
      auto data =
          fdReader->queryLock(timestamps[i] - FD_TOLERENCE, timestamps[i]);
      MY_LOGD3("query timestamp:%" PRId64 " to %" PRId64 "",
              timestamps[i] - FD_TOLERENCE, timestamps[i]);
      if (!data.empty()) {
        for (int k = 0; k < data.size(); k++)
          MY_LOGD3("timestamp[%d]:%" PRId64 "", k,
                  data[k]->facedata.timestamp);

        fdData_clone[i] = *data.back();
        fdData[i] = &fdData_clone[i];
      }
      if (NSCam::Utils::Properties::property_get_int32(
              "vendor.mfll.bss_fd_dump", -1) == 1)
        fdReader->dumpInfo();
      fdReader->queryUnlock(data);
    }

    // 2.2 dump face data for on-device tuning
    {
      if (MY_LIKELY(fdData.size() == rvRequests.size())) {
        // lambda: dump binary
        auto dump2Binary = [this](const char* filepath, const char* buf,
                                  size_t size) -> bool {
          std::ofstream ofs(filepath, std::ofstream::binary);
          if (!ofs.is_open()) {
            MY_LOGW("dump2Binary: open file(%s) fail", filepath);
            return false;
          }
          ofs.write(buf, size);
          ofs.close();
          return true;
        };

        // dump fd binary for each frame
        for (size_t idx = 0; idx < rvRequests.size(); idx++) {
          RequestPtr& request = rvRequests[idx];
          NSCam::IMetadata* pHalMeta = request->pHalMeta;

          if (pHalMeta == nullptr) {
            MY_LOGE("HalMeta is not found");
            continue;
          }

          if (NSCam::Utils::Properties::property_get_int32(
                  "vendor.mfll.dump.raw", -1) == 1 ||
              NSCam::Utils::Properties::property_get_int32(
                  "vendor.mfll.dump.sim", -1) == 1) {
            // hint for NDD
            NSCam::TuningUtils::FILE_DUMP_NAMING_HINT hint;
            memset(&hint, 0, sizeof(NSCam::TuningUtils::FILE_DUMP_NAMING_HINT));
            generateNDDHintFromMetadata(hint, pHalMeta);
            hint.IspProfile = EIspProfile_MFNR_Before_Blend;
            extract_by_SensorOpenId(&hint, mSensorIndex);

            // filename for NDD
            char filepath[MFLLBSS_FILE_PATH_LEN_MAX] = {0};
            genFileName_FD_data(filepath, sizeof(filepath), &hint, LOG_TAG);
            MY_LOGD("Face data dump(%zu) to %s", idx, filepath);

            // dump fd if fdinfo exist or dump dummy one
            FD_DATATYPE dummyFd;
            if (fdData[idx])
              dump2Binary(filepath, (const char*)(fdData[idx]),
                          sizeof(FD_DATATYPE));
            else
              dump2Binary(filepath, (const char*)(&dummyFd),
                          sizeof(FD_DATATYPE));
          }

          if (zipwithbss != 1) {
            NSCam::TuningUtils::NddData data;
            NSCam::TuningUtils::INdd* ins =
                NSCam::TuningUtils::INdd::getInstance();
            NSCam::TuningUtils::eCategory category;
            ins->query_ndd_info(*pHalMeta, category, data);
            data.stage = NSIspTuning::EStage_T::EStage_BSS;
            data.sensorId =
                static_cast<NSCam::TuningUtils::eSensorId>(mSensorIndex);

            eModule port = eModule::kBSS_FD_MAIN;
            FD_DATATYPE dummyFd;

            MY_LOGD3(
                "NDD2.0: BSS_FD_MAIN port(%d) feature(%d) ts(%d) Req(%d) "
                "Frame(%d) stage(%d)",
                port, data.feature, data.timestamp, data.requestNo,
                data.frameNo, data.stage);
            NDD_DUMP(
                NSCam::TuningUtils::eCategory::kCAPTURE, port, data,
                reinterpret_cast<void*>(fdData[idx] ? fdData[idx] : &dummyFd),
                sizeof(FD_DATATYPE));
          }
        }
      } else {
        MY_LOGE(
            "%s: query fdData size is not sync. input_ts(%zu), query(%zu), "
            "expect(%zu)",
            __FUNCTION__, timestamps.size(), fdData.size(), rvRequests.size());
      }
    }

    // 3. fill fd info to MTKBssFDInfo
    {
      if (MY_LIKELY(fdData.size() == rvRequests.size())) {
        bss_fddata.resize(fdData.size());
        for (size_t idx = 0; idx < fdData.size(); idx++) {
          if (fdData[idx] != nullptr && imgSize.w > 0 && imgSize.h > 0) {
            bss_fddata[idx].parser(*fdData[idx]);
            bss_input.Face[idx] = &bss_fddata[idx].facedata;
            MY_LOGD("bss_input.Face[%zu].number_of_faces: %d", idx,
                    bss_input.Face[idx]->number_of_faces);
            MY_LOGD("face rect (%d, %d) (%d, %d)",
                    bss_input.Face[idx]->faces->rect[0],
                    bss_input.Face[idx]->faces->rect[1],
                    bss_input.Face[idx]->faces->rect[2],
                    bss_input.Face[idx]->faces->rect[3]);
            FUNC_TRANS_FD_TO_NOR(bss_input.Face[idx]->faces->rect[0],
                                 imgSize.w);
            FUNC_TRANS_FD_TO_NOR(bss_input.Face[idx]->faces->rect[1],
                                 imgSize.h);
            FUNC_TRANS_FD_TO_NOR(bss_input.Face[idx]->faces->rect[2],
                                 imgSize.w);
            FUNC_TRANS_FD_TO_NOR(bss_input.Face[idx]->faces->rect[3],
                                 imgSize.h);
            for (int i = 0; i < bss_input.Face[idx]->number_of_faces && i < 15;
                 i++) {
              FUNC_TRANS_FD_TO_NOR(bss_input.Face[idx]->leyex0[i], imgSize.w);
              FUNC_TRANS_FD_TO_NOR(bss_input.Face[idx]->leyey0[i], imgSize.h);
              FUNC_TRANS_FD_TO_NOR(bss_input.Face[idx]->leyex1[i], imgSize.w);
              FUNC_TRANS_FD_TO_NOR(bss_input.Face[idx]->leyey1[i], imgSize.h);
              FUNC_TRANS_FD_TO_NOR(bss_input.Face[idx]->reyex0[i], imgSize.w);
              FUNC_TRANS_FD_TO_NOR(bss_input.Face[idx]->reyey0[i], imgSize.h);
              FUNC_TRANS_FD_TO_NOR(bss_input.Face[idx]->reyex1[i], imgSize.w);
              FUNC_TRANS_FD_TO_NOR(bss_input.Face[idx]->reyey1[i], imgSize.h);
              FUNC_TRANS_FD_TO_NOR(bss_input.Face[idx]->nosex[i], imgSize.w);
              FUNC_TRANS_FD_TO_NOR(bss_input.Face[idx]->nosey[i], imgSize.h);
              FUNC_TRANS_FD_TO_NOR(bss_input.Face[idx]->mouthx0[i], imgSize.w);
              FUNC_TRANS_FD_TO_NOR(bss_input.Face[idx]->mouthy0[i], imgSize.h);
              FUNC_TRANS_FD_TO_NOR(bss_input.Face[idx]->mouthx1[i], imgSize.w);
              FUNC_TRANS_FD_TO_NOR(bss_input.Face[idx]->mouthy1[i], imgSize.h);
              FUNC_TRANS_FD_TO_NOR(bss_input.Face[idx]->leyeux[i], imgSize.w);
              FUNC_TRANS_FD_TO_NOR(bss_input.Face[idx]->leyeuy[i], imgSize.h);
              FUNC_TRANS_FD_TO_NOR(bss_input.Face[idx]->leyedx[i], imgSize.w);
              FUNC_TRANS_FD_TO_NOR(bss_input.Face[idx]->leyedy[i], imgSize.h);
              FUNC_TRANS_FD_TO_NOR(bss_input.Face[idx]->reyeux[i], imgSize.w);
              FUNC_TRANS_FD_TO_NOR(bss_input.Face[idx]->reyeuy[i], imgSize.h);
              FUNC_TRANS_FD_TO_NOR(bss_input.Face[idx]->reyedx[i], imgSize.w);
              FUNC_TRANS_FD_TO_NOR(bss_input.Face[idx]->reyedy[i], imgSize.h);
            }
          } else {
            bss_input.Face[idx] = nullptr;
            MY_LOGD("fdData query from FDcontainer is null");
          }
        }
      } else {
        MY_LOGE(
            "%s: query fdData size is not sync. input_ts(%zu), query(%zu), "
            "expect(%zu)",
            __FUNCTION__, timestamps.size(), fdData.size(), rvRequests.size());
      }
    }

    // push FD_DATATYPE to BssContainer
    // 4.1 push FD_DATATYPE to bss container
    {
      MY_LOGD("Write FD_DATATYPE to BssContainerInfo");
      if (mpBssData != nullptr) {
        for (size_t idx = 0; idx < fdData.size() && idx < MAX_FRAME_NUM;
             idx++) {
          // bssData->fdData[idx] = *fdData[idx];
          if (fdData[idx] != nullptr) {
            mpBssData->fdData.push_back(*fdData[idx]);
          } else {
            FD_DATATYPE dummyFd;
            mpBssData->fdData.push_back(dummyFd);
          }
        }
      }
    }
  }

  return MTRUE;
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

MVOID BSScore::BssCore::dumpBssInputData2File(
    RequestPtr& firstRequest,
    IBSS_PARAM_STRUCT& bss_param,
    IBSS_INPUT_DATA_G& bss_input,
    IBSS_OUTPUT_DATA& bssOutData,
    std::vector<RequestPtr>& doBssRequests,
    IBss* pIBss) const {
  FUNCTION_SCOPE;

  NSCam::IMetadata* pHalMeta = firstRequest->pHalMeta;
  NSCam::IMetadata* pAppMeta = firstRequest->pAppMeta;

  // dump info
  MINT32 uniqueKey = 0;
  if (!NSCam::IMetadata::getEntry<MINT32>(pHalMeta, MTK_PIPELINE_UNIQUE_KEY,
                                          uniqueKey)) {
    MY_LOGW("get MTK_PIPELINE_UNIQUE_KEY failed, set to 0");
  }

  // lambda: dump binary
  auto dump2Binary = [this](MINT32 uniqueKey, const char* buf, size_t size,
                            std::string fn) -> bool {
    char filepath[MFLLBSS_FILE_PATH_LEN_MAX] = {0};
    int err = snprintf(filepath, sizeof(filepath) - 1,
             "%s/%09d-%04d-%04d-"
             "%s",
             MFLLBSS_DUMP_PATH, uniqueKey, 0, 0, fn.c_str());
    if (err < 0) {
      MY_LOGW("dump2Binary: snprintf fail");
      return false;
    }
    std::ofstream ofs(filepath, std::ofstream::binary);
    if (!ofs.is_open()) {
      MY_LOGW("dump2Binary: open file(%s) fail", filepath);
      return false;
    }
    ofs.write(buf, size);
    ofs.close();
    return true;
  };

  if (NSCam::Utils::Properties::property_get_int32("vendor.mfll.dump.raw",
                                                   -1) == 1 ||
      NSCam::Utils::Properties::property_get_int32("vendor.mfll.dump.sim",
                                                   -1) == 1) {
    dump2Binary(uniqueKey, (const char*)(&bss_param),
                sizeof(struct IBSS_PARAM_STRUCT),
                MFLLBSS_DUMP_BSS_PARAM_FILENAME);
    dump2Binary(uniqueKey, (const char*)(&bss_input),
                sizeof(struct IBSS_INPUT_DATA_G), MFLLBSS_DUMP_BSS_IN_FILENAME);
    dump2Binary(uniqueKey, (const char*)(&bssOutData),
                sizeof(struct IBSS_OUTPUT_DATA), MFLLBSS_DUMP_BSS_OUT_FILENAME);

    // dump FD info
    char filepath[MFLLBSS_FILE_PATH_LEN_MAX] = {0};
    int err = snprintf(filepath, sizeof(filepath) - 1,
             "%s/%09d-%04d-%04d-"
             "%s",
             MFLLBSS_DUMP_PATH, uniqueKey, 0, 0, MFLLBSS_DUMP_FD_FILENAME);
    if (err < 0) {
      MY_LOGW("%s: snprintf fail", __FUNCTION__);
      return;
    }
    // dump txt
    std::ofstream ofs(filepath, std::ofstream::out);
    if (!ofs.is_open()) {
      MY_LOGW("%s: open file(%s) fail", __FUNCTION__, filepath);
      return;
    }

#define MFLLBSS_WRITE_TO_FILE(pre, val) ofs << pre << " = " << val << std::endl
#define MFLLBSS_WRITE_ARRAY_TO_FILE(pre, array, size) \
  do {                                                \
    ofs << pre << " = ";                              \
    for (int i = 0; i < size; i++) {                  \
      if (i != size - 1)                              \
        ofs << array[i] << ",";                       \
      else                                            \
        ofs << array[i] << std::endl;                 \
    }                                                 \
    if (size == 0)                                    \
      ofs << std::endl;                               \
  } while (0)
#define MFLLBSS_WRITE_ARRAY_TO_FILE_CAST(pre, array, size)  \
  do {                                                      \
    ofs << pre << " = ";                                    \
    for (int i = 0; i < size; i++) {                        \
      if (i != size - 1)                                    \
        ofs << static_cast<int32_t>(array[i]) << ",";       \
      else                                                  \
        ofs << static_cast<int32_t>(array[i]) << std::endl; \
    }                                                       \
    if (size == 0)                                          \
      ofs << std::endl;                                     \
  } while (0)
#define MFLLBSS_WRITE_ARRAY_2D_TO_FILE(pre, array, M, N) \
  do {                                                   \
    ofs << pre << " = ";                                 \
    for (int i = 0; i < M; i++) {                        \
      ofs << "{";                                        \
      for (int j = 0; j < N; j++) {                      \
        ofs << array[i][j];                              \
        if (j != N - 1)                                  \
          ofs << ",";                                    \
      }                                                  \
      if (i != M - 1)                                    \
        ofs << "},";                                     \
      else                                               \
        ofs << "}" << std::endl;                         \
    }                                                    \
    if (M == 0)                                          \
      ofs << std::endl;                                  \
  } while (0)

    for (int f = 0; f < MAX_FRAME_NUM; f++) {
      MFLLBSS_WRITE_TO_FILE("FD frame ", f);
      IBssFaceMetadata* facedata = bss_input.Face[f];

      if (facedata == nullptr)
        continue;

      MFLLBSS_WRITE_TO_FILE("number_of_faces", facedata->number_of_faces);

      // MtkCameraFace
      MFLLBSS_WRITE_ARRAY_TO_FILE("faces->rect", facedata->faces->rect, 4);
      MFLLBSS_WRITE_TO_FILE("faces->score", facedata->faces->score);
      MFLLBSS_WRITE_TO_FILE("faces->id", facedata->faces->id);
      MFLLBSS_WRITE_ARRAY_TO_FILE("faces->left_eye", facedata->faces->left_eye,
                                  2);
      MFLLBSS_WRITE_ARRAY_TO_FILE("faces->right_eye",
                                  facedata->faces->right_eye, 2);
      MFLLBSS_WRITE_ARRAY_TO_FILE("faces->mouth", facedata->faces->mouth, 2);

      // MtkFaceInfo
      MFLLBSS_WRITE_TO_FILE("posInfo->rop_dir", facedata->posInfo->rop_dir);
      MFLLBSS_WRITE_TO_FILE("posInfo->rip_dir", facedata->posInfo->rip_dir);

      MFLLBSS_WRITE_ARRAY_TO_FILE("faces_type", facedata->faces_type, 15);
      MFLLBSS_WRITE_ARRAY_2D_TO_FILE("motion", facedata->motion, 15, 2);
      MFLLBSS_WRITE_TO_FILE("ImgWidth", facedata->ImgWidth);
      MFLLBSS_WRITE_TO_FILE("ImgHeight", facedata->ImgHeight);
      MFLLBSS_WRITE_ARRAY_TO_FILE("leyex0", facedata->leyex0, 15);
      MFLLBSS_WRITE_ARRAY_TO_FILE("leyey0", facedata->leyey0, 15);
      MFLLBSS_WRITE_ARRAY_TO_FILE("leyex1", facedata->leyex1, 15);
      MFLLBSS_WRITE_ARRAY_TO_FILE("leyey1", facedata->leyey1, 15);
      MFLLBSS_WRITE_ARRAY_TO_FILE("reyex0", facedata->reyex0, 15);
      MFLLBSS_WRITE_ARRAY_TO_FILE("reyey0", facedata->reyey0, 15);
      MFLLBSS_WRITE_ARRAY_TO_FILE("reyex1", facedata->reyex1, 15);
      MFLLBSS_WRITE_ARRAY_TO_FILE("reyey1", facedata->reyey1, 15);
      MFLLBSS_WRITE_ARRAY_TO_FILE("nosex", facedata->nosex, 15);
      MFLLBSS_WRITE_ARRAY_TO_FILE("nosey", facedata->nosey, 15);
      MFLLBSS_WRITE_ARRAY_TO_FILE("mouthx0", facedata->mouthx0, 15);
      MFLLBSS_WRITE_ARRAY_TO_FILE("mouthy0", facedata->mouthy0, 15);
      MFLLBSS_WRITE_ARRAY_TO_FILE("mouthx1", facedata->mouthx1, 15);
      MFLLBSS_WRITE_ARRAY_TO_FILE("mouthy1", facedata->mouthy1, 15);
      MFLLBSS_WRITE_ARRAY_TO_FILE("leyeux", facedata->leyeux, 15);
      MFLLBSS_WRITE_ARRAY_TO_FILE("leyeuy", facedata->leyeuy, 15);
      MFLLBSS_WRITE_ARRAY_TO_FILE("leyedx", facedata->leyedx, 15);
      MFLLBSS_WRITE_ARRAY_TO_FILE("leyedy", facedata->leyedy, 15);
      MFLLBSS_WRITE_ARRAY_TO_FILE("reyeux", facedata->reyeux, 15);
      MFLLBSS_WRITE_ARRAY_TO_FILE("reyeuy", facedata->reyeuy, 15);
      MFLLBSS_WRITE_ARRAY_TO_FILE("reyedx", facedata->reyedx, 15);
      MFLLBSS_WRITE_ARRAY_TO_FILE("reyedy", facedata->reyedy, 15);
      MFLLBSS_WRITE_ARRAY_TO_FILE("fa_cv", facedata->fa_cv, 15);
      MFLLBSS_WRITE_ARRAY_TO_FILE("fld_rip", facedata->fld_rip, 15);
      MFLLBSS_WRITE_ARRAY_TO_FILE("fld_rop", facedata->fld_rop, 15);
      MFLLBSS_WRITE_ARRAY_2D_TO_FILE("YUVsts", facedata->YUVsts, 15, 5);
      MFLLBSS_WRITE_ARRAY_TO_FILE_CAST("fld_GenderLabel",
                                       facedata->fld_GenderLabel, 15);
      MFLLBSS_WRITE_ARRAY_TO_FILE("fld_GenderInfo", facedata->fld_GenderInfo,
                                  15);
      MFLLBSS_WRITE_TO_FILE("timestamp", facedata->timestamp);
      // MtkCNNFaceInfo
      MFLLBSS_WRITE_TO_FILE("CNNFaces.PortEnable",
                            facedata->CNNFaces.PortEnable);
      MFLLBSS_WRITE_TO_FILE("CNNFaces.IsTrueFace",
                            facedata->CNNFaces.IsTrueFace);
      MFLLBSS_WRITE_TO_FILE("CNNFaces.CnnResult0",
                            facedata->CNNFaces.CnnResult0);
      MFLLBSS_WRITE_TO_FILE("CNNFaces.CnnResult1",
                            facedata->CNNFaces.CnnResult1);
    }

#undef MFLLBSS_WRITE_TO_FILE
#undef MFLLBSS_WRITE_ARRAY_TO_FILE
#undef MFLLBSS_WRITE_ARRAY_TO_FILE_CAST
#undef MFLLBSS_WRITE_ARRAY_2D_TO_FILE

    ofs.close();
  }

  MINT32 zipwithbss = 0;
  if (NSCam::IMetadata::getEntry<MINT32>(
          pAppMeta, MTK_MFNR_FEATURE_DO_ZIP_WITH_BSS, zipwithbss)) {
    MY_LOGD("%s: MTK_MFNR_FEATURE_DO_ZIP_WITH_BSS:%d", __FUNCTION__,
            zipwithbss);
  } else {
    MY_LOGD3("%s: cannot get MTK_MFNR_FEATURE_DO_ZIP_WITH_BSS", __FUNCTION__);
  }

  // NDD2.0
  if (zipwithbss != 1) {
    pHalMeta = doBssRequests[bssOutData.originalOrder[0]]->pHalMeta;
    NSCam::TuningUtils::NddData data;
    NSCam::TuningUtils::INdd* ins = NSCam::TuningUtils::INdd::getInstance();
    NSCam::TuningUtils::eCategory category;
    ins->query_ndd_info(*pHalMeta, category, data);
    data.stage = NSIspTuning::EStage_T::EStage_BSS;
    data.sensorId = static_cast<NSCam::TuningUtils::eSensorId>(mSensorIndex);

    eModule port = eModule::kBSS_PARAM;
    MY_LOGD3(
        "NDD2.0: BSS_PARAM port(%d) feature(%d) ts(%d) Req(%d) Frame(%d) "
        "stage(%d)",
        port, data.feature, data.timestamp, data.requestNo, data.frameNo,
        data.stage);
    NDD_DUMP(NSCam::TuningUtils::eCategory::kCAPTURE, port, data,
             reinterpret_cast<void*>(&bss_param), sizeof(IBSS_PARAM_STRUCT));

    // ========================================================================
    port = eModule::kBSS_DATAG;
    if (mIsDownSample && bss_input.InputZip == 0) {
      MY_LOGD("%s: MTK_FEATURE_BSS_DOWNSAMPLE:%d and bssInData.InputZip:%d"
              " should be doBss_left dump, update InputZip to 1",
              __FUNCTION__, mIsDownSample, bss_input.InputZip);
      bss_input.InputZip = 1;
    }

    MY_LOGD3(
        "NDD2.0: BSS_DATAG data port(%d) feature(%d) ts(%d) Req(%d) "
        "Frame(%d) stage(%d)",
        port, data.feature, data.timestamp, data.requestNo, data.frameNo,
        data.stage);
    NDD_DUMP(NSCam::TuningUtils::eCategory::kCAPTURE, port, data,
             reinterpret_cast<void*>(&bss_input), sizeof(IBSS_INPUT_DATA_G));
    // ========================================================================
    port = eModule::kBSS_OUT;

    MY_LOGD3(
        "NDD2.0: BSS_OUT data port(%d) feature(%d) ts(%d) Req(%d) "
        "Frame(%d) stage(%d)",
        port, data.feature, data.timestamp, data.requestNo, data.frameNo,
        data.stage);
    NDD_DUMP(NSCam::TuningUtils::eCategory::kCAPTURE, port, data,
             reinterpret_cast<void*>(&bssOutData), sizeof(IBSS_OUTPUT_DATA));

    // ========================================================================
    port = eModule::kBSS_TUNING;
    MY_LOGD3(
        "NDD2.0: BSS_TUNING port(%d) feature(%d) ts(%d) Req(%d) Frame(%d) "
        "stage(%d)",
        port, data.feature, data.timestamp, data.requestNo, data.frameNo,
        data.stage);
    NDD_DUMP(NSCam::TuningUtils::eCategory::kCAPTURE, port, data,
             (void*)(mDbParam.get()), sizeof(isp_bss_Param));

    // ========================================================================
    if (pIBss != nullptr) {
      port = eModule::kBSS_GM;
      IPASS_BSS_VerInfo verInfo;
      pIBss->BssFeatureCtrl(IBSS_FTCTRL_GET_VERSION, NULL, &verInfo);
      char ver[15] = {'.'};
      size_t offset = 0;
      memcpy(&ver[offset], verInfo.rMainVer, strlen(verInfo.rMainVer));
      offset += strlen(verInfo.rMainVer);
      ver[offset] = ',';
      offset++;
      memcpy(&ver[offset], verInfo.rSubVer, strlen(verInfo.rSubVer));
      offset += strlen(verInfo.rSubVer);
      ver[offset] = ',';
      offset++;
      memcpy(&ver[offset], verInfo.rPatchVer, strlen(verInfo.rPatchVer));
      offset += strlen(verInfo.rPatchVer);
      ver[offset] = '\0';

      MY_LOGD3(
          "NDD2.0: BSS_GM port(%d) feature(%d) ts(%d) Req(%d) Frame(%d) "
          "stage(%d), ver(%s), ver length(%zu)",
          port, data.feature, data.timestamp, data.requestNo, data.frameNo,
          data.stage, ver, strlen(ver));
      NDD_DUMP(NSCam::TuningUtils::eCategory::kCAPTURE, port, data,
               (void*)(&ver), strlen(ver));
    }
    // ========================================================================
    vector<uint32_t> bss_order;
    for (size_t i = 0; i < doBssRequests.size(); i++) {
      NSCam::IMetadata* pHalMeta = doBssRequests[i]->pHalMeta;
      ins->query_ndd_info(*pHalMeta, category, data);

      pHalMeta = mEnableBSSOrdering
                     ? doBssRequests[bssOutData.originalOrder[i]]->pHalMeta
                     : doBssRequests[i]->pHalMeta;
      int32_t timestamp = 0, reqNo = 0, frameNo = 0;
      ins->query_uniquekey(*pHalMeta, timestamp, reqNo, frameNo);
      bss_order.push_back(frameNo);

      port = eModule::kBSS_IN;
      MY_LOGD3(
          "NDD2.0: BSS_IN img port(%d) feature(%d) ts(%d) Req(%d) "
          "Frame(%d) stage(%d) VA(%p)", port, data.feature,
          data.timestamp, data.requestNo, data.frameNo, data.stage,
          reinterpret_cast<void*>(doBssRequests[i]->pInBufRsz->getBufVA(0)));
      NDD_DUMP(NSCam::TuningUtils::eCategory::kCAPTURE, port, data,
               doBssRequests[i]->pInBufRsz);

      if (bss_input.Face[i] != nullptr) {
        port = eModule::kBSS_FD_INFO;
        MY_LOGD3(
            "NDD2.0: BSS_FD_INFO port(%d) feature(%d) ts(%d) Req(%d) "
            "Frame(%d) stage(%d)",
            port, data.feature, data.timestamp, data.requestNo, data.frameNo,
            data.stage);
        NDD_DUMP(NSCam::TuningUtils::eCategory::kCAPTURE, port, data,
                 reinterpret_cast<void*>(bss_input.Face[i]),
                 sizeof(IBssFaceMetadata));
      } else {
        MY_LOGD3("bss_input.Face[%zu] is null, create dummy for dump", i);
        IBssFaceMetadata dummy_facedata;
        port = eModule::kBSS_FD_INFO;
        MY_LOGD3(
            "NDD2.0: BSS_FD_INFO port(%d) feature(%d) ts(%d) Req(%d) "
            "Frame(%d) stage(%d)",
            port, data.feature, data.timestamp, data.requestNo, data.frameNo,
            data.stage);
        NDD_DUMP(NSCam::TuningUtils::eCategory::kCAPTURE, port, data,
                 reinterpret_cast<void*>(&dummy_facedata),
                 sizeof(IBssFaceMetadata));

        IBssFace dummy_faces[15];
        port = eModule::kBSS_FACES;
        MY_LOGD3(
            "NDD2.0: BSS_FACES data port(%d) feature(%d) ts(%d) Req(%d) "
            "Frame(%d) stage(%d)",
            port, data.feature, data.timestamp, data.requestNo, data.frameNo,
            data.stage);
        NDD_DUMP(NSCam::TuningUtils::eCategory::kCAPTURE, port, data,
                 reinterpret_cast<void*>(dummy_faces), sizeof(IBssFace) * 15);

        IBssFaceInfo dummy_posInfo[15];
        port = eModule::kBSS_POS;
        MY_LOGD3(
            "NDD2.0: BSS_POS data port(%d) feature(%d) ts(%d) Req(%d) "
            "Frame(%d) stage(%d)",
            port, data.feature, data.timestamp, data.requestNo, data.frameNo,
            data.stage);
        NDD_DUMP(NSCam::TuningUtils::eCategory::kCAPTURE, port, data,
                 reinterpret_cast<void*>(dummy_posInfo),
                 sizeof(IBssFaceInfo) * 15);
        continue;
      }

      if (bss_input.Face[i]->faces != nullptr) {
        port = eModule::kBSS_FACES;
        MY_LOGD3(
            "NDD2.0: BSS_FACES data port(%d) feature(%d) ts(%d) Req(%d) "
            "Frame(%d) stage(%d)",
            port, data.feature, data.timestamp, data.requestNo, data.frameNo,
            data.stage);
        NDD_DUMP(NSCam::TuningUtils::eCategory::kCAPTURE, port, data,
                 reinterpret_cast<void*>(bss_input.Face[i]->faces),
                 sizeof(IBssFace) * 15);
      } else {
        MY_LOGD3("bss_input.Face[i]->faces is null");
      }

      if (bss_input.Face[i]->posInfo != nullptr) {
        port = eModule::kBSS_POS;
        MY_LOGD3(
            "NDD2.0: BSS_POS data port(%d) feature(%d) ts(%d) Req(%d) "
            "Frame(%d) stage(%d)",
            port, data.feature, data.timestamp, data.requestNo, data.frameNo,
            data.stage);
        NDD_DUMP(NSCam::TuningUtils::eCategory::kCAPTURE, port, data,
                 reinterpret_cast<void*>(bss_input.Face[i]->posInfo),
                 sizeof(IBssFaceInfo) * 15);
      } else {
        MY_LOGD3("bss_input.Face[i]->posInfo is null");
      }
    }
    if (data.feature == EFeature_Capture_mfnr ||
        data.feature == EFeature_Capture_mfnr_single_nr ||
        data.feature == EFeature_Capture_remosaic_mfnr ||
        data.feature == EFeature_Capture_remosaic_mfnr_single_nr)
      ins->force_frame_order(mSensorIndex, bss_order);
  }  // NDD2.0

  // push isp_bss_Param, IBSS_PARAM_STRUCT, IBSS_INPUT_DATA_G to BssContainer
  {
    MY_LOGD("Write BSS param/DB tuning/inputdataG to BssContainerInfo");
    if (mpBssData != nullptr) {
      mpBssData->pDbParam = mDbParam;
      memcpy(&(mpBssData->bssInputParam), &bss_param, sizeof(bss_param));
      memcpy(&(mpBssData->bssInputData), &bss_input, sizeof(bss_input));
    } else {
      MY_LOGE("%s: bssData is nullptr", __FUNCTION__);
    }
  }
}

MVOID BSScore::BssCore::collectPreBSSExifData(
    std::vector<RequestPtr>& rvReadyRequests,
    IBSS_PARAM_STRUCT& p,
    IBSS_INPUT_DATA_G& bss_input) {
  FUNCTION_SCOPE;

  (void)rvReadyRequests;
  (void)p;
  (void)bss_input;

  MINT32 reqId = rvReadyRequests[0]->requestNo;
  /* update debug info */
#if (MFLL_MF_TAG_VERSION > 0)
  isp_bss_Param* pBssDB = reinterpret_cast<isp_bss_Param*>(p.pBSSNvram);

#define SET_EXIF_BSS(tag, value)                                  \
  do {                                                            \
    mExifData[(MINT32)__namespace_mf(MFLL_MF_TAG_VERSION)::tag] = \
        (MINT32)value;                                            \
  } while (0)

  SET_EXIF_BSS(MF_TAG_BSS_ON, p.BSS_ON);
  SET_EXIF_BSS(MF_TAG_BSS_ROI_WIDTH, p.BSS_ROI_WIDTH);
  SET_EXIF_BSS(MF_TAG_BSS_ROI_HEIGHT, p.BSS_ROI_HEIGHT);
  SET_EXIF_BSS(MF_TAG_BSS_ROI_X0, p.BSS_ROI_X0);
  SET_EXIF_BSS(MF_TAG_BSS_ROI_Y0, p.BSS_ROI_Y0);
  SET_EXIF_BSS(MF_TAG_BSS_VER, pBssDB->bss_ver);
  SET_EXIF_BSS(MF_TAG_BSS_SCALE_FACTOR, pBssDB->scale_factor);
  SET_EXIF_BSS(MF_TAG_BSS_CLIP_TH0, pBssDB->clip_th0);
  SET_EXIF_BSS(MF_TAG_BSS_CLIP_TH1, pBssDB->clip_th1);
  SET_EXIF_BSS(MF_TAG_BSS_CLIP_TH2, pBssDB->clip_th2);
  SET_EXIF_BSS(MF_TAG_BSS_CLIP_TH3, pBssDB->clip_th3);
  SET_EXIF_BSS(MF_TAG_BSS_ZERO, pBssDB->zero_gmv);
  SET_EXIF_BSS(MF_TAG_BSS_ADF_TH, pBssDB->adf_th);
  SET_EXIF_BSS(MF_TAG_BSS_SDF_TH, pBssDB->sdf_th);
  SET_EXIF_BSS(MF_TAG_BSS_YPF_EN, pBssDB->ypf_en);
  SET_EXIF_BSS(MF_TAG_BSS_YPF_FAC, pBssDB->ypf_fac);
  SET_EXIF_BSS(MF_TAG_BSS_YPF_ADJTH, pBssDB->ypf_adj_th);
  SET_EXIF_BSS(MF_TAG_BSS_YPF_DFMED0, pBssDB->ypf_dfmed0);
  SET_EXIF_BSS(MF_TAG_BSS_YPF_DFMED1, pBssDB->ypf_dfmed1);
  SET_EXIF_BSS(MF_TAG_BSS_YPF_TH0, pBssDB->ypf_th0);
  SET_EXIF_BSS(MF_TAG_BSS_YPF_TH1, pBssDB->ypf_th1);
  SET_EXIF_BSS(MF_TAG_BSS_YPF_TH2, pBssDB->ypf_th2);
  SET_EXIF_BSS(MF_TAG_BSS_YPF_TH3, pBssDB->ypf_th3);
  SET_EXIF_BSS(MF_TAG_BSS_YPF_TH4, pBssDB->ypf_th4);
  SET_EXIF_BSS(MF_TAG_BSS_YPF_TH5, pBssDB->ypf_th5);
  SET_EXIF_BSS(MF_TAG_BSS_YPF_TH6, pBssDB->ypf_th6);
  SET_EXIF_BSS(MF_TAG_BSS_YPF_TH7, pBssDB->ypf_th7);
  SET_EXIF_BSS(MF_TAG_BSS_FD_EN, pBssDB->fd_en);
  SET_EXIF_BSS(MF_TAG_BSS_FD_FAC, pBssDB->fd_fac);
  SET_EXIF_BSS(MF_TAG_BSS_FD_FNUM, pBssDB->fd_fnum);
  SET_EXIF_BSS(MF_TAG_BSS_EYE_EN, pBssDB->eye_en);
  SET_EXIF_BSS(MF_TAG_BSS_EYE_CFTH, pBssDB->eye_cfth);
  SET_EXIF_BSS(MF_TAG_BSS_EYE_RATIO0, pBssDB->eye_ratio0);
  SET_EXIF_BSS(MF_TAG_BSS_EYE_RATIO1, pBssDB->eye_ratio1);
  SET_EXIF_BSS(MF_TAG_BSS_EYE_FAC, pBssDB->eye_fac);
  SET_EXIF_BSS(MF_TAG_BSS_FACECVTH, pBssDB->FaceCVTh);
  SET_EXIF_BSS(MF_TAG_BSS_GRADTHL, pBssDB->GradThL);
  SET_EXIF_BSS(MF_TAG_BSS_GRADTHH, pBssDB->GradThH);
  SET_EXIF_BSS(MF_TAG_BSS_FACEAREATHL0, pBssDB->FaceAreaThL0);
  SET_EXIF_BSS(MF_TAG_BSS_FACEAREATHL1, pBssDB->FaceAreaThL1);
  SET_EXIF_BSS(MF_TAG_BSS_FACEAREATHH0, pBssDB->FaceAreaThH0);
  SET_EXIF_BSS(MF_TAG_BSS_FACEAREATHH1, pBssDB->FaceAreaThH1);
  SET_EXIF_BSS(MF_TAG_BSS_APLDELTATH0, pBssDB->APLDeltaTh0);
  SET_EXIF_BSS(MF_TAG_BSS_APLDELTATH1, pBssDB->APLDeltaTh1);
  SET_EXIF_BSS(MF_TAG_BSS_APLDELTATH2, pBssDB->APLDeltaTh2);
  SET_EXIF_BSS(MF_TAG_BSS_APLDELTATH3, pBssDB->APLDeltaTh3);
  SET_EXIF_BSS(MF_TAG_BSS_APLDELTATH4, pBssDB->APLDeltaTh4);
  SET_EXIF_BSS(MF_TAG_BSS_APLDELTATH5, pBssDB->APLDeltaTh5);
  SET_EXIF_BSS(MF_TAG_BSS_APLDELTATH6, pBssDB->APLDeltaTh6);
  SET_EXIF_BSS(MF_TAG_BSS_APLDELTATH7, pBssDB->APLDeltaTh7);
  SET_EXIF_BSS(MF_TAG_BSS_APLDELTATH8, pBssDB->APLDeltaTh8);
  SET_EXIF_BSS(MF_TAG_BSS_APLDELTATH9, pBssDB->APLDeltaTh9);
  SET_EXIF_BSS(MF_TAG_BSS_APLDELTATH10, pBssDB->APLDeltaTh10);
  SET_EXIF_BSS(MF_TAG_BSS_APLDELTATH11, pBssDB->APLDeltaTh11);
  SET_EXIF_BSS(MF_TAG_BSS_APLDELTATH12, pBssDB->APLDeltaTh12);
  SET_EXIF_BSS(MF_TAG_BSS_APLDELTATH13, pBssDB->APLDeltaTh13);
  SET_EXIF_BSS(MF_TAG_BSS_APLDELTATH14, pBssDB->APLDeltaTh14);
  SET_EXIF_BSS(MF_TAG_BSS_APLDELTATH15, pBssDB->APLDeltaTh15);
  SET_EXIF_BSS(MF_TAG_BSS_APLDELTATH16, pBssDB->APLDeltaTh16);
  SET_EXIF_BSS(MF_TAG_BSS_APLDELTATH17, pBssDB->APLDeltaTh17);
  SET_EXIF_BSS(MF_TAG_BSS_APLDELTATH18, pBssDB->APLDeltaTh18);
  SET_EXIF_BSS(MF_TAG_BSS_APLDELTATH19, pBssDB->APLDeltaTh19);
  SET_EXIF_BSS(MF_TAG_BSS_APLDELTATH20, pBssDB->APLDeltaTh20);
  SET_EXIF_BSS(MF_TAG_BSS_APLDELTATH21, pBssDB->APLDeltaTh21);
  SET_EXIF_BSS(MF_TAG_BSS_APLDELTATH22, pBssDB->APLDeltaTh22);
  SET_EXIF_BSS(MF_TAG_BSS_APLDELTATH23, pBssDB->APLDeltaTh23);
  SET_EXIF_BSS(MF_TAG_BSS_APLDELTATH24, pBssDB->APLDeltaTh24);
  SET_EXIF_BSS(MF_TAG_BSS_APLDELTATH25, pBssDB->APLDeltaTh25);
  SET_EXIF_BSS(MF_TAG_BSS_APLDELTATH26, pBssDB->APLDeltaTh26);
  SET_EXIF_BSS(MF_TAG_BSS_APLDELTATH27, pBssDB->APLDeltaTh27);
  SET_EXIF_BSS(MF_TAG_BSS_APLDELTATH28, pBssDB->APLDeltaTh28);
  SET_EXIF_BSS(MF_TAG_BSS_APLDELTATH29, pBssDB->APLDeltaTh29);
  SET_EXIF_BSS(MF_TAG_BSS_APLDELTATH30, pBssDB->APLDeltaTh30);
  SET_EXIF_BSS(MF_TAG_BSS_APLDELTATH31, pBssDB->APLDeltaTh31);
  SET_EXIF_BSS(MF_TAG_BSS_APLDELTATH32, pBssDB->APLDeltaTh32);
  SET_EXIF_BSS(MF_TAG_BSS_GRADRATIOTH0, pBssDB->GradRatioTh0);
  SET_EXIF_BSS(MF_TAG_BSS_GRADRATIOTH1, pBssDB->GradRatioTh1);
  SET_EXIF_BSS(MF_TAG_BSS_GRADRATIOTH2, pBssDB->GradRatioTh2);
  SET_EXIF_BSS(MF_TAG_BSS_GRADRATIOTH3, pBssDB->GradRatioTh3);
  SET_EXIF_BSS(MF_TAG_BSS_GRADRATIOTH4, pBssDB->GradRatioTh4);
  SET_EXIF_BSS(MF_TAG_BSS_GRADRATIOTH5, pBssDB->GradRatioTh5);
  SET_EXIF_BSS(MF_TAG_BSS_GRADRATIOTH6, pBssDB->GradRatioTh6);
  SET_EXIF_BSS(MF_TAG_BSS_GRADRATIOTH7, pBssDB->GradRatioTh7);
  SET_EXIF_BSS(MF_TAG_BSS_EYEDISTTHL, pBssDB->EyeDistThL);
  SET_EXIF_BSS(MF_TAG_BSS_EYEDISTTHH, pBssDB->EyeDistThH);
  SET_EXIF_BSS(MF_TAG_BSS_EYEMINWEIGHT, pBssDB->EyeMinWeight);
//  SET_EXIF_BSS(MF_TAG_BSS_ACTS_CLIP_TH0, pBssDB->MF_BSS_ACTS_CLIP_TH0);
//  SET_EXIF_BSS(MF_TAG_BSS_ACTS_CLIP_TH1, pBssDB->MF_BSS_ACTS_CLIP_TH1);
  SET_EXIF_BSS(MF_TAG_BSS_ISO_THH, pBssDB->MF_BSS_BLEND_ISO_ThH);
  SET_EXIF_BSS(MF_TAG_BSS_ISO_THL, pBssDB->MF_BSS_BLEND_ISO_ThL);
  SET_EXIF_BSS(MF_TAG_BSS_SHARP_MIN_WEIGHT, pBssDB->MF_BSS_Sharp_min_weight);
//  SET_EXIF_BSS(MF_TAG_BSS_AI_SHUTTER_MODE_EN, pBssDB->AI_SHUTTER_MODE);
  SET_EXIF_BSS(MF_TAG_BSS_AI_SHUTTER_WEIGHT0, pBssDB->SCORE_WEIGHT0);
  SET_EXIF_BSS(MF_TAG_BSS_AI_SHUTTER_WEIGHT1, pBssDB->SCORE_WEIGHT1);
  SET_EXIF_BSS(MF_TAG_BSS_AI_SHUTTER_WEIGHT2, pBssDB->SCORE_WEIGHT2);
  SET_EXIF_BSS(MF_TAG_BSS_AI_SHUTTER_WEIGHT3, pBssDB->SCORE_WEIGHT3);
  SET_EXIF_BSS(MF_TAG_BSS_AI_SHUTTER_WEIGHT4, pBssDB->SCORE_WEIGHT4);
  SET_EXIF_BSS(MF_TAG_BSS_AI_SHUTTER_WEIGHT5, pBssDB->SCORE_WEIGHT5);
  SET_EXIF_BSS(MF_TAG_BSS_AI_SHUTTER_WEIGHT6, pBssDB->SCORE_WEIGHT6);
  SET_EXIF_BSS(MF_TAG_BSS_AI_SHUTTER_WEIGHT7, pBssDB->SCORE_WEIGHT7);
  SET_EXIF_BSS(MF_TAG_BSS_FRAME_NUM, p.BSS_FRAME_NUM);
  SET_EXIF_BSS(MF_TAG_BSS_GAIN_TH0, p.BSS_GAIN_TH0);
  SET_EXIF_BSS(MF_TAG_BSS_GAIN_TH1, p.BSS_GAIN_TH1);
  SET_EXIF_BSS(MF_TAG_BSS_MIN_ISP_GAIN, p.BSS_MIN_ISP_GAIN);
  SET_EXIF_BSS(MF_TAG_BSS_LCSO_SIZE, p.BSS_LCSO_SIZE);
  SET_EXIF_BSS(MF_TAG_BSS_FD_TH0, p.BSS_FD_TH0);
  SET_EXIF_BSS(MF_TAG_BSS_FD_TH1, p.BSS_FD_TH1);
  SET_EXIF_BSS(MF_TAG_BSS_AEVC_EN, p.BSS_AEVC_EN);
  SET_EXIF_BSS(MF_TAG_BSS_AEVC_DCNT, p.BSS_AEVC_DCNT);
  SET_EXIF_BSS(MF_TAG_PROC_TYPE, BSS_TYPE_PACK_Y10);

  CAT_LOGD("[CAT][MFNR] MF_BSS_ON:%d", p.BSS_ON);
  CAT_LOGD("[CAT][MFNR] MF_BSS_VER:%d", pBssDB->bss_ver);
  CAT_LOGD("[CAT][MFNR] MF_BSS_SCALE_FACTOR:%d", pBssDB->scale_factor);
  CAT_LOGD("[CAT][MFNR] MF_BSS_FD_FNUM:%d", pBssDB->fd_fnum);
  CAT_LOGD("[CAT][MFNR] MF_BSS_FRAME_NUM:%d", p.BSS_FRAME_NUM);
#endif
  MY_LOGD("Exif data size: %zu after collect PreBss", mExifData.size());
  // // set all sub requests belong to main request
  // set<MINT32> mappingSet;
  // for (auto &e : rvReadyRequests) {
  //     mappingSet.insert(e->requestNo);
  // }
  //     writer.addReqMapping(reqId, mappingSet);
}

MVOID BSScore::BssCore::collectPostBSSExifData(
    std::vector<RequestPtr>& rvReadyRequests,
    std::vector<MINT32>& vNewIndex,
    IBSS_OUTPUT_DATA& bss_output) {
  FUNCTION_SCOPE;

  (void)rvReadyRequests;
  (void)vNewIndex;
  (void)bss_output;

  MINT32 reqId = rvReadyRequests[0]->requestNo;
  /* copy to bss container */
  {
    if (mpBssData != nullptr) {
      memcpy(&(mpBssData->bssOutputData), &bss_output, sizeof(bss_output));

      for (size_t idx = 0; idx < rvReadyRequests.size() && idx < MAX_FRAME_NUM;
           idx++) {
        RequestPtr& request = rvReadyRequests[idx];

        NSCam::IMetadata* pHalMeta = request->pHalMeta;
        NSCam::IMetadata* pAppMeta = request->pAppMeta;
        MY_LOGD3("idx(%d) reqNo(%d))", idx, request->requestNo);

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

#if (MFLL_MF_TAG_VERSION > 0)
  // bss order
  {
    // encoding for bss order
    /** MF_TAG_BSS_ORDER_GROUP_1
     *  BSS order for fist 8 frames
     *  |  4  |  4  |  4  |  4  |  4  |  4  |  4  |  4  |
     *  | [7] | [6] | [5] | [4] | [3] | [2] | [1] | [0] |
     *
     * MF_TAG_BSS_ORDER_GROUP_2
     *  BSS order for last 8 frames
     *  |  4   |  4   |  4   |  4   |  4   |  4   |  4  |  4  |
     *  | [15] | [14] | [13] | [12] | [11] | [10] | [9] | [8] |
     */
    uint32_t bssOrder_group1 = 0, bssOrder_group2 = 0;
    size_t i = 0;

    for (; i < vNewIndex.size() && i < 8; i++)
      bssOrder_group1 = bssOrder_group1 | (vNewIndex[i] << (i * 4));

    for (i = 8; i < vNewIndex.size() && i < 16; i++)
      bssOrder_group2 = bssOrder_group2 | (vNewIndex[i] << ((i - 8) * 4));

    mExifData[(MINT32)__namespace_mf(
        MFLL_MF_TAG_VERSION)::MF_TAG_BSS_ORDER_GROUP_1] = bssOrder_group1;
    mExifData[(MINT32)__namespace_mf(
        MFLL_MF_TAG_VERSION)::MF_TAG_BSS_ORDER_GROUP_2] = bssOrder_group2;
  }
  // mExifData[(MINT32)__namespace_mf(MFLL_MF_TAG_VERSION)::MF_TAG_BSS_BEST_IDX]
  // =
  //     (MINT32)vNewIndex[0];
#endif
  MY_LOGD("Exif data size: %zu after PostBss", mExifData.size());

  if (mpBssData != nullptr) {
    mpBssData->exifData = mExifData;
  }
}

const std::map<MINT32, MINT32>& BSScore::BssCore::getExifDataMap() {
  return mExifData;
}

MBOOL BSScore::BssCore::readFromBinary(const char* filepath,
                                       char* buf,
                                       size_t size) {
  std::ifstream ifs(filepath, std::ofstream::binary);
  if (!ifs.is_open()) {
    MY_LOGW("%s: open file(%s) fail", __FUNCTION__, filepath);
    return MFALSE;
  }
  // get length of file:
  ifs.seekg(0, ifs.end);
  int length = ifs.tellg();
  ifs.seekg(0, ifs.beg);

  if (length != size) {
    MY_LOGE("%s: (%s) file size(%d) != input Size(%zu)", __FUNCTION__, filepath,
            length, size);
    return MFALSE;
  }
  ifs.read(buf, size);
  ifs.close();
  return MTRUE;
}

MBOOL BSScore::BssCore::loadBinaryFromOdt(void* buf,
                                          size_t size,
                                          EStage_T stage,
                                          eModule port,
                                          const char* port_name,
                                          int index) {
  NSCam::TuningUtils::mtk_tuning_cfg_info info;

  info = mOdtUtils->get_cfg_info(port, stage, index);
  if (info.error == NSCam::TuningUtils::kOK) {
    // read file with info.file_path
    MY_LOGD("Stage:%d Load %s size:%zu, from (%s)", stage, port_name, size,
            info.file_path.c_str());
    if (!readFromBinary(info.file_path.c_str(), reinterpret_cast<char*>(buf),
                        size)) {
      MY_LOGW("Stage:%d Fail to load %s from (%s)", stage, port_name,
              info.file_path.c_str());
      return MFALSE;
    }
  } else {
    MY_LOGE("Odtutils get %s info failed", port_name);
    return MFALSE;
  }
  return MTRUE;
}

MBOOL BSScore::BssCore::loadImageFromOdt(mcam::IImageBuffer* pOdtBuf,
                                         EStage_T stage,
                                         eModule port,
                                         int index) {
  MBOOL result = MFALSE;
  if (pOdtBuf == nullptr) {
    MY_LOGE("ODT buffer is null!!, skip ODT");
    return result;
  }
  NSCam::TuningUtils::mtk_tuning_cfg_info info;
  info = mOdtUtils->get_cfg_info(port, stage, index);
  if (info.error == NSCam::TuningUtils::kOK) {
    // Open file with info.file_path
    MY_LOGD("Stage:%d Load port %d from (%s)", stage, port,
            info.file_path.c_str());
    mcam::IImageBuffer* buf = pOdtBuf;
    buf->unlockBuf("BSS");
    if (!buf->loadFromFile(info.file_path.c_str())) {
      MY_LOGW("Stage:%d Fail to load port %d from (%s)", stage, port,
              info.file_path.c_str());
    } else {
      result = MTRUE;
    }
    buf->lockBuf("BSS", BUFFER_USAGE);
    buf->syncCache();
    return result;
  } else {
    MY_LOGW("Odt get info failed, stage:%d port:%d, index:%d", stage, port,
            index);
    return result;
  }
  return result;
}

MVOID BSScore::BssCore::setScenarioInfo(NSCam::IMetadata* pHalMeta,
                                        ExecResultInput& resultParam) {
  MINT32 magicNo = 0;
  if (!NSCam::IMetadata::getEntry<MINT32>(
          pHalMeta, MTK_P1NODE_PROCESSOR_MAGICNUM, magicNo)) {
    MY_LOGD("%s: cannot get MagicNo", __FUNCTION__);
  }

  NSCam::TuningUtils::scenariorecorder::UserStaticInfo& staticInfo =
      resultParam.staticInfo;
  staticInfo.sensorId = mSensorIndex;
  staticInfo.moduleId = NSCam::Utils::ULog::MOD_P2_CAPTURE_LIB_BSS;
  resultParam.stageId = NSIspTuning::EStage_BSS;
  resultParam.magicNum = magicNo;
  resultParam.decisionType =
      NSCam::TuningUtils::scenariorecorder::DECISION_FEATURE;
  resultParam.writeToHeadline = false;
  resultParam.isCapture = true;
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

  IBss* pIBss = IBss::createInstance(IDRV_BSS_OBJ_SW, BSS_MFNR);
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

  IBss* pIBss = IBss::createInstance(IDRV_BSS_OBJ_SW, BSS_MFNR);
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
  // BSScore::GMV mv = calMotionVector(pHalMeta, isFirst);
  // rProcZip.i4GmvX = mv.x;
  // rProcZip.i4GmvY = mv.y;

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
  }
}
