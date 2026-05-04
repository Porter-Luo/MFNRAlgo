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
#define LOG_TAG "MFNRPlugin"
static const char* __CALLERNAME__ = LOG_TAG;

#include <MFNRMonitor/MFNRMonitor.h>
#include <MFNRShotInfo/MFNRShotInfo.h>
#include <inc/IMFNRCapability.h>
#include <inc/IMFNRBufferManager.h>

#include <mtkcam-interfaces/utils/std/ULog.h>
//
#include <custom/feature/mfnr/camera_custom_mfll.h>
#include <mtkcam-interfaces/utils/metadata/client/mtk_metadata_tag.h>
#include <mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h>
// zHDR
#include <mtkcam-interfaces/hw/sensor/IHalSensor.h>
//
#include <mtkcam-interfaces/utils/hw/FleetingQueue.h>
//
#include <mtkcam-interfaces/utils/std/Format.h>
#include <mtkcam-interfaces/utils/std/Time.h>
//
#include <mtkcam-interfaces/pipeline/hwnode/NodeId.h>
//
#include <mtkcam-interfaces/thirdparty/plugin/PipelinePlugin.h>
#include <mtkcam-interfaces/thirdparty/plugin/PipelinePluginType.h>
//
#include <mtkcam-interfaces/aaahal/aaa_hal_ctrl/IHal3ACommon.h>
#include <mtkcam-interfaces/feature/zsl/types.h>
#include <mtkcam-interfaces/utils/cat/CamAutoTestLogger.h>
#include <mtkcam-interfaces/utils/debug/Properties.h>  // NSCam::Utils::Properties::property_get_int32
//
#include <mtkcam-interfaces/utils/odt/IOnDeviceTuning.h>
#include <mtkcam-interfaces/utils/ndd/INdd.h>

#include <isp_tuning/isp_tuning.h>  // EIspProfile_T, EOperMode_*
//
#include <errno.h>
#include <stdlib.h>
#include <cstdio>
#include <memory>  // shared_ptr
#include <mutex>
#include <sstream>
#include <string>         // string
#include <unordered_map>  // unordered_map
#include <utility>        // move
#include <vector>         // vector
#include <fstream>

#include "mtkcam-interfaces/hw/camsys/cam_coordinator/ICamCoordinator.h"
#include "mtkcam-interfaces/feature/utils/FeatureCache.h"
#include "AddAlgo/MFNRAlgoRequestSwitch.h"
#include "AddAlgo/MFNRCoupledSelector.h"
#include "AddAlgo/YuvPostAlgo/YuvPostPipeline.h"

// using namespace NSCam;
// using namespace plugin;
using mcam::IImageBuffer;
using NSCam::MSize;
using NSCam::SENSOR_VHDR_MODE_ZVHDR;
using NSCam::Type2Type;
using NSCam::plugin::IMFNRCapability;
using NSCam::plugin::IMFNRCapabilityFactory;
using NSCam::plugin::IMFNRBufferManager;
using NSCam::plugin::IMFNRBufferManagerFactory;
using NSCam::plugin::MFNRMonitor;
using NSCam::plugin::MFNRShotInfo;

// using namespace mfll;
using mfll::MfllMode;
using mfll::MfllMode_NormalAis;
using mfll::MfllMode_NormalMfll;
using mfll::MfllMode_Off;
using mfll::MfllMode_ZsdMfll;
using mfll::MfllProperty;
using mfll::MrpMode;

// using namespace std;
using std::make_shared;
// using namespace NSCam::NSPipelinePlugin;
using NSCam::NSPipelinePlugin::ePriority_Highest;
using NSCam::NSPipelinePlugin::eTiming_P2;
using NSCam::NSPipelinePlugin::Interceptor;
using NSCam::NSPipelinePlugin::IspHidlStage;
using NSCam::NSPipelinePlugin::MetadataPtr;
using NSCam::NSPipelinePlugin::MTK_FEATURE_MFNR;
using NSCam::NSPipelinePlugin::MultiFrame;
using NSCam::NSPipelinePlugin::MultiFramePlugin;
using NSCam::NSPipelinePlugin::PipelinePlugin;
using NSCam::NSPipelinePlugin::PluginRegister;
//
using NSCam::camsys::camcoordinator::ICamCoordinator;

using std::shared_ptr;
using std::unordered_map;

/******************************************************************************
 *
 ******************************************************************************/
CAM_ULOG_DECLARE_MODULE_ID(MOD_P2_CAPTURE_LIB_MFNR);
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
//
#define ASSERT(cond, msg)          \
  do {                             \
    if (!(cond)) {                 \
      printf("Failed: %s\n", msg); \
      return;                      \
    }                              \
  } while (0)

#define __DEBUG  // enable debug

#ifdef __DEBUG
#define FUNCTION_SCOPE                                                       \
  auto __scope_logger__ = [](char const* f) -> shared_ptr<const char> { \
    CAM_ULOGMD("(%d)[%s] + ", ::gettid(), f);                                \
    return shared_ptr<const char>(                                      \
        f, [](char const* p) { CAM_ULOGMD("(%d)[%s] -", ::gettid(), p); });  \
  }(__FUNCTION__)
#else
#define FUNCTION_SCOPE
#endif

/******************************************************************************
 *
 ******************************************************************************/
class MFNRProviderImpl : public MultiFramePlugin::IProvider {
  typedef MultiFramePlugin::Property Property;
  typedef MultiFramePlugin::Selection Selection;
  typedef MultiFramePlugin::Request::Ptr RequestPtr;
  typedef MultiFramePlugin::RequestCallback::Ptr RequestCallbackPtr;
  typedef MultiFramePlugin::RecommendedParam RecommendedParam;

 public:
  virtual const Property& property() {
    static Property prop;
    static bool inited;
    static MINT32 mrpMode = 0;
#ifdef MFB_MAX_FRAME
    static MINT32 maxFrame = MFB_MAX_FRAME;
#else
    static MINT32 maxFrame = 8;
#endif
    if (!inited) {
      /******************************************************************
       * shout NOT set any MFNR plugin member variable in this scope!!
       ******************************************************************/
      prop.mName = "MTK MFNR";
      prop.mFeatures = MTK_FEATURE_MFNR;
      prop.mThumbnailTiming = eTiming_P2;
      prop.mPriority = ePriority_Highest;
      prop.mZsdBufferMaxNum = maxFrame;  // maximum frames requirement
      prop.mNeedRrzoBuffer = MTRUE;      // rrzo requirement for BSS
      inited = MTRUE;

      maxFrame = NSCam::Utils::Properties::property_get_int32(
          "vendor.debug.plugin.mfll.maxframe", prop.mZsdBufferMaxNum);

      if (maxFrame != prop.mZsdBufferMaxNum) {
        MY_LOGD("Max Frame is set to %d by adb command", maxFrame);
        prop.mZsdBufferMaxNum = maxFrame;
      }

      // Memory Reduction Plan support since MFLL_MAKE_REVISION(4, 0, 0)
      mrpMode = NSCam::Utils::Properties::property_get_int32(
          "vendor.debug.plugin.mfll.mrpmode", 0);
    }
    mMrpMode = (mrpMode < 0 || mrpMode >= MrpMode::MrpMode_Size)
                   ? MrpMode::MrpMode_BestPerformance
                   : (MrpMode)mrpMode;
    mMaxFrame = maxFrame;

    return prop;
  }

  virtual bool negotiate(Selection& sel) {
    FUNCTION_SCOPE;
    int SelIndex = -1, SelCount = -1, ReqNum = -1;
    MINT64 HidlQueryIndex = -1;
    MBOOL needUpdateStrategy = MTRUE;
    int sensorId = sel.mSensorId;

    if (mCapability == nullptr) {
      MY_LOGW("MFNR Capability is null, create new one");
      mCapability = IMFNRCapabilityFactory::createCapability();
    }

    {
      SelIndex = mCapability->getSelIndex(sel);
      SelCount = mCapability->getSelCount(sel);
      HidlQueryIndex = mCapability->getTuningIndex(sel);
      if (MFLL_LIKELY(sel.mIMetadataHal.getControl() != NULL)) {
        IMetadata::getEntry<MINT32>(sel.mIMetadataHal.getControl().get(),
                                    MTK_PIPELINE_REQUEST_NUMBER,
                                    ReqNum);
      }
    }

    MY_LOGD("Collected Selection:(%d/%d), ISP mode: %d, sensorId:%d, Req(%d)",
            SelIndex, SelCount, sel.mIspHidlStage, sensorId, ReqNum);

    //  create MFNRShotInfo
    if (SelIndex == 0) {
      mZSDMode = sel.mState.mZslRequest && sel.mState.mZslPoolReady;
      mFlashOn = sel.mState.mFlashFired;
      mRealIso = sel.mState.mPredictIso <= 0 ? 0 : sel.mState.mPredictIso;
      mShutterTime =
          sel.mState.mPredictShutter <= 0 ? 0 : sel.mState.mPredictShutter;
      // Keep the negotiated sensor mode for the normal path as well.
      // AddAlgo uses MFNRShotInfo as the last fallback; if we only fill this
      // in remosaic flow, sensorModeSource stays none on the common path.
      mSensorMode = sel.mState.mSensorMode;

      // update sensor mode if 4 cell is enabled
      if (MFLL_LIKELY(sel.mIMetadataHal.getControl() != NULL)) {
        IMetadata* pHalMeta = sel.mIMetadataHal.getControl().get();
        MUINT8 enable = 0;
        if (!IMetadata::getEntry<MUINT8>(
                pHalMeta, MTK_HAL_REQUEST_REMOSAIC_ENABLE, enable)) {
          MY_LOGW(
              "%s: cannot retrieve MTK_HAL_REQUEST_REMOSAIC_ENABLE from HAL "
              "additional metadata, assume it to 0",
              __FUNCTION__);
        }
        if (enable)
          mSensorMode = sel.mState.mSensorMode;
      }

      if (MFLL_UNLIKELY(mFlashOn && mZSDMode)) {
        MY_LOGD("do not use ZSD buffers due to Flash MFNR");
        mZSDMode = MFALSE;
      }

      MINT32 key = mCapability->getUniqueKey(sel);
      for (auto iter : mReqRecorder) {
        if (ReqNum == iter.second) {
          key = getUniqueKey(iter.first);
          MY_LOGI("Exist same Req(%d) with Sensor(%d), current sensor(%d)"
            ", use exist uniqueKey(%d)", ReqNum, iter.first, sensorId, key);
        }
      }
      mReqRecorder[sensorId] = ReqNum;
      setUniqueKey(key, sensorId);
      {
        std::lock_guard<decltype(mShotInfoMx)> lk(mShotInfoMx);
        needUpdateStrategy =
          mCapability->getRecommendShot(mShots[sensorId], sel, HidlQueryIndex);
      }

#ifdef MFB_SUPPORT
      MINT32 mfbSupport = NSCam::Utils::Properties::property_get_int32(
          "vendor.debug.plugin.mfb.support", MFB_SUPPORT);
      if (mfbSupport == 0) {
        MY_LOGD("MFB SUPPORT is 0, disable MFNR.");
        return false;
      }
#endif
      if (MFLL_LIKELY(sel.mIMetadataApp.getControl() != NULL)) {
        IMetadata* pAppMeta = sel.mIMetadataApp.getControl().get();
        mMfbMode = updateMfbMode(pAppMeta, mZSDMode);
      }

      if (MFLL_UNLIKELY(mMfbMode == MfllMode_Off)) {
        return false;
      }

      createShotInfo(sel.mIspHidlStage, sensorId,
                     sel.mIMetadataApp.getControl() != NULL
                         ? sel.mIMetadataApp.getControl().get()
                         : NULL);
#ifdef __DEBUG
      dumpShotInfo();
#endif

      if (isZsdMode(mMfbMode)) {
        sel.mDecision.mZslEnabled = NSCam::ZslPolicy::eZslFlow_PREFER_ON;
      } else {
        sel.mDecision.mZslEnabled = NSCam::ZslPolicy::eZslFlow_OFF;
      }
      sel.mDecision.mZslPolicy.mPolicy = NSCam::ZslPolicy::AFStable |
                                         NSCam::ZslPolicy::AESoftStable |
                                         NSCam::ZslPolicy::ContinuousFrame |
                                         NSCam::ZslPolicy::ZeroShutterDelay;
      sel.mDecision.mZslPolicy.mTimeouts = 200;
    }

    // get MFNRShotInfo
    shared_ptr<MFNRShotInfo> pShotInfo =
                             getShotInfo(getUniqueKey(sensorId), sensorId);
    if (MFLL_UNLIKELY(pShotInfo.get() == nullptr)) {
      removeShotInfo(getUniqueKey(sensorId), sensorId);
      MY_LOGE("get MFNRShotInfo instance failed! cannot apply MFNR shot.");
      return false;
    }

    if (SelIndex == 0) {
      mCapability->setSrcSize(pShotInfo, sel);

      if (!mCapability->updateMultiCamInfo(pShotInfo, sel)) {
        removeShotInfo(getUniqueKey(sensorId), sensorId);
        MY_LOGE("MFNR Provider is not support for mfnrcore(%s)",
                pShotInfo->getMfnrCoreVersionString().c_str());
        return false;
      }

      pShotInfo->setMaxFrameNum(mMaxFrame);
      pShotInfo->setIsphidlFrameNum(SelCount);

      pShotInfo->setSensorMode(mSensorMode);
      if (needUpdateStrategy) {
        pShotInfo->updateMfllStrategy();
      }

      MY_LOGD(
          "realIso = %d, shutterTime = %d, finalRealIso = %d, finalShutterTime "
          "= %d",
          pShotInfo->getRealIso(), pShotInfo->getShutterTime(),
          pShotInfo->getFinalIso(), pShotInfo->getFinalShutterTime());
      mRecommendedKey =
          mCapability->generateRecommendedKey(pShotInfo->getNvramIndex());
    }

    SelCount = mCapability->updateSelection(pShotInfo, sel);
    CAT_LOGD("[CAT][MFNR] frames_captured:%d", SelCount);

    if (!mCapability->getEnableMfnr(pShotInfo, sel) || SelCount == 0 ||
        !mCapability->updateInputBufferInfo(pShotInfo, sel)) {
      removeShotInfo(getUniqueKey(sensorId), sensorId);
      return false;
    }

    mYuvAlign = mCapability->getYUVAlign();
    mQYuvAlign = mCapability->getQYUVAlign();
    mMYuvAlign = mCapability->getMYUVAlign();

    sel.mIBufferFull.setRequired(MTRUE).setAlignment(mYuvAlign.w, mYuvAlign.h);
    sel.mIBufferSpecified.setRequired(MTRUE).setAlignment(mQYuvAlign.w,
                                                          mQYuvAlign.h);
    sel.mIMetadataDynamic.setRequired(MTRUE);
    sel.mIMetadataApp.setRequired(MTRUE);
    sel.mIMetadataHal.setRequired(MTRUE);

    // Without control metadata, it's no need to append additional metadata
    // Use default mfnr setting
    if (sel.mIMetadataApp.getControl() != NULL) {
      // per frame
      {
        MetadataPtr pAppAddtional = make_shared<IMetadata>();
        MetadataPtr pHalAddtional = make_shared<IMetadata>();

        IMetadata* pAppMeta = pAppAddtional.get();
        IMetadata* pHalMeta = pHalAddtional.get();

        // trun off lpnr when MFNR is triggered in isp 7
        IMetadata::setEntry<MINT32>(pAppMeta, MTK_CONTROL_CAPTURE_SINGLE_YUV_NR,
                                    0);

        // clone partial control metadata to additional metadata
        {
          IMetadata* pAppMetaControl = sel.mIMetadataApp.getControl().get();
          // flash mode
          {
            MUINT8 flashMode = MTK_FLASH_MODE_OFF;
            if (!IMetadata::getEntry<MUINT8>(pAppMetaControl, MTK_FLASH_MODE,
                                             flashMode)) {
              MY_LOGW(
                  "%s: cannot retrieve MTK_FLASH_MODE from APP control "
                  "metadata, assume "
                  "it to MTK_FLASH_MODE_OFF",
                  __FUNCTION__);
            }
            IMetadata::setEntry<MUINT8>(pAppMeta, MTK_FLASH_MODE, flashMode);
          }
        }

        // update unique key
        IMetadata::setEntry<MINT32>(pHalMeta, MTK_FEATURE_MULTIFRAME_UNIQUE_KEY,
                                    getUniqueKey(sensorId));
        IMetadata::setEntry<MINT32>(pHalMeta,
                                    MTK_FEATURE_MFNR_NVRAM_DECISION_ISO,
                                    pShotInfo->getFinalIso());

        {
          mCapability->updateInputMeta(pShotInfo, sel, pHalMeta,
                                       mRecommendedKey);
        }

        IMetadata::setEntry<MINT32>(pHalMeta, MTK_FEATURE_MFNR_FINAL_EXP,
                                    pShotInfo->getFinalShutterTime());
        IMetadata::setEntry<MINT32>(pHalMeta, MTK_FEATURE_MFNR_OPEN_ID,
                                    sensorId);
        // if (mCapability->isNeedDCESO(pShotInfo) == MTRUE)
        //   IMetadata::setEntry<MUINT8>(
        //       pHalMeta, MTK_FEATURE_CAP_PIPE_DCE_CONTROL,
        //       SelIndex ? MTK_FEATURE_CAP_PIPE_DCE_MANUAL_DISABLE
        //                : MTK_FEATURE_CAP_PIPE_DCE_ENABLE_BUT_NOT_APPLY);
        updatePerFrameMetadata(pShotInfo.get(), pAppMeta, pHalMeta,
                               (SelIndex + 1 == SelCount));

        sel.mIMetadataApp.setAddtional(pAppAddtional);
        sel.mIMetadataHal.setAddtional(pHalAddtional);
      }

      // dummy frame
      {
        MetadataPtr pAppDummy = make_shared<IMetadata>();
        MetadataPtr pHalDummy = make_shared<IMetadata>();

        IMetadata* pAppMeta = pAppDummy.get();
        IMetadata* pHalMeta = pHalDummy.get();

        // first frame
        if (SelIndex == 0) {
          sel.mFrontDummy = pShotInfo->getDummyFrameNum();
          if (pShotInfo->getIsFlashOn()) {
            IMetadata::setEntry<MBOOL>(pHalMeta,
                                       MTK_3A_DUMMY_BEFORE_REQUEST_FRAME, 1);
          }
          // need pure raw for MFNR flow
          IMetadata::setEntry<MINT32>(pHalMeta, MTK_ISPHAL_IMGO_TYPE, 1);
        }

        // last frame
        if (SelIndex + 1 == SelCount) {
          sel.mPostDummy = pShotInfo->getDelayFrameNum();
          IMetadata::setEntry<MBOOL>(pHalMeta, MTK_3A_DUMMY_AFTER_REQUEST_FRAME,
                                     1);
          IMetadata::setEntry<MINT32>(pHalMeta, MTK_ISPHAL_IMGO_TYPE, 1);
        }

        sel.mIMetadataApp.setDummy(pAppDummy);
        sel.mIMetadataHal.setDummy(pHalDummy);
      }
    }

    if (SelIndex == 0) {
      if (!mCapability->updateOutputBufferInfo(sel)) {
        removeShotInfo(getUniqueKey(sensorId), sensorId);
        MY_LOGE("MFNR Provider is not support for mfnrcore(%s)",
                pShotInfo->getMfnrCoreVersionString().c_str());
        return false;
      }

      sel.mOMetadataApp.setRequired(MTRUE);
      sel.mOMetadataHal.setRequired(MTRUE);

    } else {
      sel.mOBufferFull.setRequired(MFALSE);
      sel.mOBufferFull2.setRequired(MFALSE);
      sel.mOBufferThumbnail.setRequired(MFALSE);
      sel.mOMetadataApp.setRequired(MFALSE);
      sel.mOMetadataHal.setRequired(MFALSE);
    }

    if (SelIndex + 1 == SelCount) {
      bool isPublish = false;
      {
        std::lock_guard<decltype(mShotInfoMx)> lk(mShotInfoMx);
        isPublish =
            mCapability->publishShotInfo(pShotInfo, sel, mRecommendedKey);
      }
      if (isPublish) {
        removeShotInfo(getUniqueKey(sensorId), sensorId);
      }
      mReqRecorder.erase(sensorId);
#ifdef __DEBUG
      dumpShotInfo();
#endif
    }
    return true;
  }

  virtual void init() {
    FUNCTION_SCOPE;
    int monitorTimeStep = NSCam::Utils::Properties::property_get_int32(
        "vendor.debug.plugin.mfll.monitor.timestep", 0);
    bool monitorMib = NSCam::Utils::Properties::property_get_bool(
        "vendor.debug.plugin.mfll.monitor.mib", true);

    mMonitor = make_shared<MFNRMonitor>();
    if (mMonitor) {
      mMonitor->setMonitorTimeStep(monitorTimeStep);
      mMonitor->setMibMonitorReport(monitorMib);
    }
    if (mCapability == nullptr) {
      mCapability = IMFNRCapabilityFactory::createCapability();
    }

    mBufferManager = IMFNRBufferManagerFactory::createBufferManager();
    mEnableEisCrop = NSCam::Utils::Properties::property_get_int32(
        "vendor.debug.camera.capture.eisCrop.enable", 1);

    mNdd = NSCam::TuningUtils::INdd::getInstance();
  }

  virtual bool queryRecommendedFrameSetting(RecommendedParam& param) {
    FUNCTION_SCOPE;

    if (mCapability == nullptr) {
      mCapability = IMFNRCapabilityFactory::createCapability();
    }
#ifdef ISP_HIDL_TEMP_SOL_WITHOUT_TUNING_INDEX_HINT
    MY_LOGW("%s: this function is not support due to temp solution is work.",
            __FUNCTION__);
#endif
  // no need to queryRecommended since isp7
#if 0
    MINT32 isp_hint = 0;
    if (!IMetadata::getEntry<MINT32>(param.pAppMetadata,
                                     MTK_CONTROL_CAPTURE_HINT_FOR_ISP_TUNING,
                                     isp_hint)) {
      MY_LOGW("cannot get MTK_CONTROL_CAPTURE_HINT_FOR_ISP_TUNING");
    }
    if (isp_hint != MTK_CONTROL_CAPTURE_HINT_FOR_ISP_TUNING_MFNR) {
      MY_LOGW("isp tuning hint:%d not MFNR", isp_hint);
      return false;
    }

    MUINT8 AEmode = MTK_CONTROL_AE_MODE_OFF;
    MINT32 Sensor_Sensitivity = 0;
    MINT64 Sensor_Exposure_Time = 0;
    MINT32 Cam_ID = 0;
    if (!IMetadata::getEntry<MUINT8>(param.pAppMetadata, MTK_CONTROL_AE_MODE,
                                     AEmode)) {
      MY_LOGW("cannot get MTK_CONTROL_AE_MODE, use default mode off");
    } else {
      MY_LOGD("MTK_CONTROL_AE_MODE: %d", AEmode);
    }

    if (!IMetadata::getEntry<MINT32>(param.pAppMetadata, MTK_SENSOR_SENSITIVITY,
                                     Sensor_Sensitivity)) {
      MY_LOGW("cannot get MTK_SENSOR_SENSITIVITY");
    } else {
      MY_LOGD("MTK_SENSOR_SENSITIVITY: %d", Sensor_Sensitivity);
    }

    if (!IMetadata::getEntry<MINT64>(param.pAppMetadata,
                                     MTK_SENSOR_EXPOSURE_TIME,
                                     Sensor_Exposure_Time)) {
      MY_LOGW("cannot get MTK_SENSOR_EXPOSURE_TIME");
    } else {
      MY_LOGD("MTK_SENSOR_EXPOSURE_TIME: %" PRId64 "", Sensor_Exposure_Time);
    }

    if (!IMetadata::getEntry<MINT32>(param.pAppMetadata,
                                     MTK_MULTI_CAM_MASTER_ID, Cam_ID)) {
      MY_LOGW("cannot get MTK_MULTI_CAM_MASTER_ID");
    } else {
      MY_LOGD("MTK_MULTI_CAM_MASTER_ID: %d", Cam_ID);
    }

    shared_ptr<MFNRShotInfo> pShotInfo;
    {
      std::lock_guard<decltype(mShotInfoMx)> lk(mShotInfoMx);
      pShotInfo = make_shared<MFNRShotInfo>(
          static_cast<MINT32>(NSCam::Utils::TimeTool::getReadableTime()),
          Cam_ID, MfllMode_NormalMfll, Sensor_Sensitivity, Sensor_Exposure_Time,
          (AEmode == MTK_CONTROL_AE_MODE_ON_ALWAYS_FLASH),
          const_cast<IMetadata*>(param.pAppMetadata));

      if (MFLL_UNLIKELY(pShotInfo.get() == nullptr)) {
        MY_LOGE("get MFNRShotInfo instance failed! cannot process MFNR shot.");
        return false;
      }
    }
    pShotInfo->setMaxFrameNum(mMaxFrame);
    pShotInfo->updateMfllStrategy();
    int CaptureNum = pShotInfo->getCaptureNum();
    MY_LOGD("CaptureNum: %d", CaptureNum);
    if (CaptureNum <= 1) {
      MY_LOGD("Do Not recommend to do MFNR");
      return false;
    }

    MINT64 recommendKey =
        mCapability->generateRecommendedKey(pShotInfo->getNvramIndex());
    // store shot instance to mRecommendQueue
    {
      std::lock_guard<decltype(mShotInfoMx)> lk(mShotInfoMx);

      mCapability->publishShotInfo(pShotInfo, recommendKey);
    }

    for (int i = 0; i < CaptureNum; i++) {
      shared_ptr<IMetadata> pAppAddtional = make_shared<IMetadata>();
      IMetadata* pAppMeta = pAppAddtional.get();
      IMetadata::setEntry<MINT32>(
          pAppMeta, MTK_CONTROL_CAPTURE_HINT_FOR_ISP_FRAME_INDEX, i);
      IMetadata::setEntry<MINT32>(
          pAppMeta, MTK_CONTROL_CAPTURE_HINT_FOR_ISP_FRAME_COUNT, CaptureNum);
      IMetadata::setEntry<MINT32>(pAppMeta,
                                  MTK_CONTROL_CAPTURE_HINT_FOR_ISP_TUNING,
                                  MTK_CONTROL_CAPTURE_HINT_FOR_ISP_TUNING_MFNR);
      IMetadata::setEntry<MINT64>(
          pAppMeta, MTK_CONTROL_CAPTURE_HINT_FOR_ISP_FRAME_TUNING_INDEX,
          recommendKey);
      param.framesSetting.push_back(pAppAddtional);
    }
    MY_LOGD("RecommendedParam.framesSetting size: %zu, tuning index:%d",
            param.framesSetting.size(), pShotInfo->getNvramIndex());
#else
    int CaptureNum = 6;
    for (int i = 0; i < CaptureNum; i++) {
      shared_ptr<IMetadata> pAppAddtional = make_shared<IMetadata>();
      IMetadata* pAppMeta = pAppAddtional.get();
      IMetadata::setEntry<MINT32>(
          pAppMeta, MTK_CONTROL_CAPTURE_HINT_FOR_ISP_FRAME_INDEX, i);
      IMetadata::setEntry<MINT32>(
          pAppMeta, MTK_CONTROL_CAPTURE_HINT_FOR_ISP_FRAME_COUNT, CaptureNum);
      IMetadata::setEntry<MINT32>(pAppMeta,
                                  MTK_CONTROL_CAPTURE_HINT_FOR_ISP_TUNING,
                                  MTK_CONTROL_CAPTURE_HINT_FOR_ISP_TUNING_MFNR);
      param.framesSetting.push_back(pAppAddtional);
    }
    MY_LOGD("RecommendedParam.framesSetting size: %zu",
             param.framesSetting.size());
#endif
    return true;
  }

  virtual bool process(RequestPtr pRequest, RequestCallbackPtr pCallback) {
    FUNCTION_SCOPE;

    std::lock_guard<decltype(mProcessMx)> lk(mProcessMx);

    // restore callback function for abort API
    if (pCallback != nullptr) {
      m_callbackprt = pCallback;
    }

    int sensorId = pRequest->mSensorId;
    // maybe need to keep a copy in member<sp>
    IMetadata* pAppMeta = pRequest->mIMetadataApp->acquire();
    IMetadata* pHalMeta = pRequest->mIMetadataHal->acquire();
    IMetadata* pHalMetaDynamic = pRequest->mIMetadataDynamic->acquire();
    MINT32 processUniqueKey = 0;
    MINT32 ISP_TuningHint =
        MTK_CONTROL_CAPTURE_HINT_FOR_ISP_TUNING_DEFAULT_NONE;

#if (SUPPORT_YUV_BSS == 0)
    MINT8 RequestIndex = pRequest->mRequestBSSIndex;
    MINT8 RequestCount = pRequest->mRequestBSSCount;
#else
    MUINT8 RequestIndex = pRequest->mRequestIndex;
    MUINT8 RequestCount = pRequest->mRequestCount;
#endif
    const MINT32 thirdAlgoFlags =
        mfnr::addalgo::readThirdAlgoFlags(pAppMeta);
    const MBOOL useCoupledSelector =
        mfnr::addalgo::isThirdAlgoFlagEnabled(
            thirdAlgoFlags, mfnr::addalgo::kThirdAlgoFlagCoupledMode)
            ? MTRUE
            : MFALSE;
    MY_LOGD("thirdAlgoFlags:%d useCoupledSelector:%d", thirdAlgoFlags,
            useCoupledSelector);

    // clean to zero
    IMetadata::setEntry<MUINT8>(pHalMeta, MTK_ISP_P2_TUNING_UPDATE_MODE, 0);

    if (!IMetadata::getEntry<MINT32>(
            pHalMeta, MTK_FEATURE_MULTIFRAME_UNIQUE_KEY, processUniqueKey)) {
      MY_LOGE("cannot get unique about MFNR capture");
      return false;
    }

    if (!IMetadata::getEntry<MINT32>(pAppMeta,
                                     MTK_CONTROL_CAPTURE_HINT_FOR_ISP_TUNING,
                                     ISP_TuningHint)) {
      MY_LOGW("cannot get capture hint for ISP tuning");
    }

    // get MFNRShotInfo
    shared_ptr<MFNRShotInfo> pShotInfo
        = getShotInfo(processUniqueKey, sensorId);
    if (MFLL_UNLIKELY(pShotInfo.get() == nullptr)) {
      removeShotInfo(processUniqueKey, sensorId);
      MY_LOGE("get MFNRShotInfo[%d] instance(%d) failed!"
              "cannot process MFNR shot.", sensorId, processUniqueKey);
      return false;
    }

    if (RequestIndex == 0) {
      {
        std::lock_guard<std::mutex> __l(m_futureExeMx);
        auto t1 =
          std::async(std::launch::async, [&]() {
            MFLL_THREAD_NAME("initMfnrCore");
            if (mBufferManager)
              mBufferManager->process(pShotInfo->getSizeSrc());
            pShotInfo->setIspTuningHint(ISP_TuningHint);
            pShotInfo->setMrpMode(mMrpMode);
            pShotInfo->setRealBlendNum(RequestCount);
            pShotInfo->setMainFrameAppMetaIn(
                        pRequest->mIMetadataApp->acquire());
            pShotInfo->setMainFrameHalMetaIn(
                        pRequest->mIMetadataHal->acquire());
            pShotInfo->setMainFrameHalMetaOut(pRequest->mOMetadataHal ?
                        pRequest->mOMetadataHal->acquire() : nullptr);
            pShotInfo->setMainFrameAppMetaOut(
                        pRequest->mOMetadataApp->acquire());
            pShotInfo->initMfnrCore(mBufferManager);  // init MFNR controller
          });
        m_futureExe = std::shared_future<void>(std::move(t1));
      }

      // wait initMfnrCore() done
      if (!useCoupledSelector) {
        if (mMonitor)
          mMonitor->start();
      }

      std::shared_future<void> t1;
      {
        std::lock_guard<std::mutex> __l(m_futureExeMx);
        t1 = m_futureExe;
      }

      if (t1.valid())
        t1.wait();

      if (!useCoupledSelector) {
        pShotInfo->execute();
      }
    }

    /* create IMfllImageBuffer of Full/ Quarter YUV */
    shared_ptr<IMfllImageBuffer> mfllImgBuf_yuv_full =
        IMfllImageBuffer::createInstance("MFNRP-FullYuv");
    shared_ptr<IMfllImageBuffer> mfllImgBuf_yuv_quarter =
        IMfllImageBuffer::createInstance("MFNRP-QuarterYuv");
    shared_ptr<IMfllImageBuffer> mfllImgBuf_tncso =
        IMfllImageBuffer::createInstance("MFNRP-Tncso");
    shared_ptr<IMfllImageBuffer> mfllMixWorkingBuf =
        IMfllImageBuffer::createInstance("MFNRP-MixWorking");
    shared_ptr<IMfllImageBuffer> mfllMixWorkingBuf2 =
        IMfllImageBuffer::createInstance("MFNRP-MixWorking2");
    shared_ptr<IMfllImageBuffer> mfllImgBuf_thumbnail =
        IMfllImageBuffer::createInstance("MFNRP-Thumbnail");
    shared_ptr<IMfllImageBuffer> mfllImgBuf_semantic =
        IMfllImageBuffer::createInstance("MFNRP-Semantic");

    if (pRequest->mIBufferFull != nullptr) {
      mcam::IImageBuffer* pImgBuffer = pRequest->mIBufferFull->acquire();
      MY_LOGD("[IN] Full image VA: %p, Size(%dx%d)",
              (void*)pImgBuffer->getBufVA(0), pImgBuffer->getImgSize().w,
              pImgBuffer->getImgSize().h);
      mfllImgBuf_yuv_full->setImageBuffer(pImgBuffer);
      mfllImgBuf_yuv_full->setAligned(mYuvAlign.w, mYuvAlign.h);
    }
    if (pRequest->mIBufferSpecified != nullptr) {
      mcam::IImageBuffer* pImgBuffer = pRequest->mIBufferSpecified->acquire();
      MY_LOGD("[IN] Quarter image VA: %p, Size(%dx%d)",
              (void*)pImgBuffer->getBufVA(0), pImgBuffer->getImgSize().w,
              pImgBuffer->getImgSize().h);
      mfllImgBuf_yuv_quarter->setImageBuffer(pImgBuffer);
      mfllImgBuf_yuv_quarter->setAligned(mQYuvAlign.w, mQYuvAlign.h);
    }
    if (pRequest->mIBufferTNCS != nullptr) {
      mcam::IImageBuffer* pImgBuffer = pRequest->mIBufferTNCS->acquire();
      MY_LOGD("[IN] TNCSO image VA: %p, Size(%dx%d)",
              (void*)pImgBuffer->getBufVA(0), pImgBuffer->getImgSize().w,
              pImgBuffer->getImgSize().h);
      mfllImgBuf_tncso->setImageBuffer(pImgBuffer);
    }
    if (pRequest->mOBufferFull != nullptr) {
      mcam::IImageBuffer* pImgBuffer = pRequest->mOBufferFull->acquire();
      MY_LOGD("[OUT] Full image VA: %p, Size(%dx%d)",
              (void*)pImgBuffer->getBufVA(0), pImgBuffer->getImgSize().w,
              pImgBuffer->getImgSize().h);
      mfllMixWorkingBuf->setImageBuffer(pImgBuffer);

      MY_LOGD("[OUT] Full image transform %d",
              pRequest->mOBufferFull->getImageTransform());
      NSCam::MRect crop = pRequest->mOBufferFull->getImageCropRegion();
      if (mEnableEisCrop)
        getEisCrop(pRequest, crop);
      MY_LOGD("[OUT] Full image crop region (%d, %d, %d x %d)",
               crop.p.x, crop.p.y, crop.s.w, crop.s.h);
      ndd_odt_crop(pRequest, crop);
      pShotInfo->setOutputBufToMfnrCore(
        mfllMixWorkingBuf, pRequest->mOBufferFull->getImageTransform(), crop);
    }
    if (pRequest->mOBufferFull2 != nullptr) {
      mcam::IImageBuffer* pImgBuffer = pRequest->mOBufferFull2->acquire();
      MY_LOGD("[OUT] Full2 image VA: %p, Size(%dx%d)",
              (void*)pImgBuffer->getBufVA(0), pImgBuffer->getImgSize().w,
              pImgBuffer->getImgSize().h);
      mfllMixWorkingBuf2->setImageBuffer(pImgBuffer);

      MY_LOGD("[OUT] Full2 image transform %d",
              pRequest->mOBufferFull2->getImageTransform());
      NSCam::MRect crop = pRequest->mOBufferFull2->getImageCropRegion();
      if (mEnableEisCrop)
        getEisCrop(pRequest, crop);
      MY_LOGD("[OUT] Full2 image crop region (%d, %d, %d x %d)", crop.p.x,
              crop.p.y, crop.s.w, crop.s.h);
      ndd_odt_crop(pRequest, crop);
      pShotInfo->setOutputBuf2ToMfnrCore(
          mfllMixWorkingBuf2, pRequest->mOBufferFull2->getImageTransform(),
          pRequest->mOBufferFull2->getImageCropRegion());
    }
    if (pRequest->mOBufferThumbnail != nullptr) {
      mcam::IImageBuffer* pImgBuffer = pRequest->mOBufferThumbnail->acquire();
      MY_LOGD("[OUT] Thumbnail image VA: %p, Size(%dx%d)",
              (void*)pImgBuffer->getBufVA(0), pImgBuffer->getImgSize().w,
              pImgBuffer->getImgSize().h);
      mfllImgBuf_thumbnail->setImageBuffer(pImgBuffer);

      MY_LOGD("[OUT] Thumbnail image transform %d",
              pRequest->mOBufferThumbnail->getImageTransform());
      NSCam::MRect crop = pRequest->mOBufferThumbnail->getImageCropRegion();
      if (mEnableEisCrop)
        getEisCrop(pRequest, crop);
      MY_LOGD("[OUT] Thumbnail image crop region (%d, %d, %d x %d)", crop.p.x,
              crop.p.y, crop.s.w, crop.s.h);
      ndd_odt_crop(pRequest, crop);
      pShotInfo->setThumbnailBufToMfnrCore(
          mfllImgBuf_thumbnail,
          pRequest->mOBufferThumbnail->getImageTransform(),
          pRequest->mOBufferThumbnail->getImageCropRegion());
    }
    if (pRequest->mOBufferSemanticMap != nullptr) {
      mcam::IImageBuffer* pImgBuffer = pRequest->mOBufferSemanticMap->acquire();
      MY_LOGD("[OUT] SemanticMap image VA: %p, Size(%dx%d)",
              (void*)pImgBuffer->getBufVA(0), pImgBuffer->getImgSize().w,
              pImgBuffer->getImgSize().h);
      mfllImgBuf_semantic->setImageBuffer(pImgBuffer);
      pShotInfo->setSemanticBufToMfnrCore(
          mfllImgBuf_semantic,
          pRequest->mOBufferSemanticMap->getImageTransform(),
          pRequest->mOBufferSemanticMap->getImageCropRegion());

      if (pRequest->mIBufferFull != nullptr &&
          pRequest->mOBufferFull != nullptr &&
          pRequest->mOMetadataApp != nullptr) {
        auto div_round = [](MINT32 const numerator, MINT32 const denominator)
        -> MINT32 {
          return ((numerator < 0) ^ (denominator < 0)) ?
              ((numerator - denominator/2)/denominator) :
              ((numerator + denominator/2)/denominator);
        };
        auto refineSize = [&](MSize const& srcSize,
                             MSize const& dstSize,
                             MRect& srcCrop) -> MVOID {
          MRect srcCropRegion = srcCrop;
          srcCrop.s.w = div_round(dstSize.w * srcCrop.s.w, srcSize.w);
          srcCrop.s.h = div_round(dstSize.h * srcCrop.s.h, srcSize.h);
          srcCrop.s.w &= ~(0x1);
          srcCrop.s.h &= ~(0x1);
          srcCrop.p.x = div_round(srcCropRegion.p.x * dstSize.w, srcSize.w);
          srcCrop.p.y = div_round(srcCropRegion.p.y * dstSize.h, srcSize.h);
          MY_LOGD(
            "srcSize:(%dx%d) dstSize:(%dx%d) original srcCropRegion:"
            "(%d,%d)(%dx%d) final semantic Crop:(%d,%d)(%dx%d)\n",
            srcSize.w, srcSize.h, dstSize.w, dstSize.h,
            srcCropRegion.p.x, srcCropRegion.p.y,
            srcCropRegion.s.w, srcCropRegion.s.h,
            srcCrop.p.x, srcCrop.p.y, srcCrop.s.w, srcCrop.s.h);
        };
        MRect aiSegCropInfo = pRequest->mOBufferFull->getImageCropRegion();
        refineSize(pRequest->mIBufferFull->acquire()->getImgSize(),
                   MSize(400, 400),
                   aiSegCropInfo);
        IMetadata::setEntry<MRect>(pRequest->mOMetadataApp->acquire(),
            MTK_POSTPROCDEV_CAPTURE_AISEG_CROP_INFO, aiSegCropInfo);
        MY_LOGD("set MTK_POSTPROCDEV_CAPTURE_AISEG_CROP_INFO: crop info"
            "(%d, %d, %dx%d)", aiSegCropInfo.p.x, aiSegCropInfo.p.y,
            aiSegCropInfo.s.w, aiSegCropInfo.s.h);
      }
    }

    if (pRequest->mIMetadataDynamic != nullptr) {
      IMetadata* meta = pRequest->mIMetadataDynamic->acquire();
      if (meta != NULL)
        MY_LOGD("[IN] Dynamic metadata count: %" PRId32 "", meta->count());
      else
        MY_LOGD("[IN] Dynamic metadata Empty");
    }

    MY_LOGD("collected request(%d/%d)", RequestIndex, RequestCount);

    IMetadata::Memory ae_info;
    if (IMetadata::getEntry<IMetadata::Memory>(
            pHalMeta, MTK_3A_AE_PERFRAME_RESULT, ae_info)) {
      if (ae_info.size() != sizeof(struct mtk::hal3a::mtk_hal3a_ae_info)) {
        MY_LOGE("ae_info info mismatch %zu,%zu", ae_info.size(),
                sizeof(struct mtk::hal3a::mtk_hal3a_ae_info));
      }

      // parse af state
      MUINT8 af_state = 0;
      std::string af_state_str;
      if (!IMetadata::getEntry<MUINT8>(pHalMetaDynamic, MTK_CONTROL_AF_STATE,
                                       af_state)) {
        MY_LOGE("Cannot parse MTK_CONTROL_AF_STATE");
        af_state_str = "unknown";
      } else {
        if (af_state == MTK_CONTROL_AF_STATE_PASSIVE_SCAN)
          af_state_str = "unlocked/passive_scan";
        else if (af_state == MTK_CONTROL_AF_STATE_ACTIVE_SCAN)
          af_state_str = "unlocked/active_scan";
        else
          af_state_str = "locked";
      }

      auto info = reinterpret_cast<const struct mtk::hal3a::mtk_hal3a_ae_info*>(
          ae_info.array());

      if (info == nullptr) {
        MY_LOGW("AE info is null");
      } else {
        MY_LOGD(
            "iso:%d shutter:%d sensorG:%d dgnG:%d"
            " ev_level:%d hdr_ratio:%u af_state:%s",
            info->ae_iso, info->ae_exposure_time, info->ae_sensor_gain,
            info->ae_dgn_gain, info->real_light_value_x10, info->full_ratio,
            af_state_str.c_str());
      }

    } else {
      MY_LOGE("Cannot parse ae info");
    }

    if (MFLL_UNLIKELY(mvRequests.size() != RequestIndex))
      MY_LOGE("Input sequence of requests from P2A is wrong");

    mvRequests.push_back(pRequest);

    if (!useCoupledSelector) {
      MfllMotionVector
          mv; /* = pShotInfo->calMotionVector(pHalMeta, RequestIndex);*/
      pShotInfo->addDataToMfnrCore(mfllImgBuf_yuv_full, mfllImgBuf_yuv_quarter,
                                   mfllImgBuf_tncso, mv, pAppMeta, pHalMeta,
                                   pHalMetaDynamic, RequestIndex);
    }

    if (RequestIndex == RequestCount - 1) {
      if (useCoupledSelector &&
          !mCoupledSelector.prepareCoupledExecution(
              mvRequests, pShotInfo, mMonitor, static_cast<int>(RequestCount),
              mYuvAlign.w, mYuvAlign.h, mQYuvAlign.w, mQYuvAlign.h)) {
        mvRequests.clear();
        removeShotInfo(processUniqueKey, sensorId);
        if (mMonitor)
          mMonitor->stop();
        MY_LOGE("No selected frame is queued to MFNR core");
        return false;
      }
      pShotInfo->waitExecution();
      if (mBufferManager)
        mBufferManager->finish();
      NSCam::plugin::mfnr::runYuvPostAlgoOnRequests(mvRequests);
      for (size_t idx = 0; idx < mvRequests.size(); idx++) {
        auto req = mvRequests[idx];
        if (req == nullptr) {
          MY_LOGE("req in mvRequests is nullptr!!");
          continue;
        }
        MY_LOGD("callback request(%d/%d) %p",
#if (SUPPORT_YUV_BSS == 0)
                req->mRequestBSSIndex, req->mRequestBSSCount,
#else
                req->mRequestIndex, req->mRequestCount,
#endif
                pCallback.get());
        if (pCallback != nullptr) {
          pCallback->onCompleted(req, true);
        }
      }
      mvRequests.clear();
      removeShotInfo(processUniqueKey, sensorId);
      if (mMonitor)
        mMonitor->stop();
#ifdef __DEBUG
      dumpShotInfo();
#endif
    }

    return true;
  }

  virtual void abort(vector<RequestPtr>& pRequests) {
    FUNCTION_SCOPE;

#if (SUPPORT_YUV_BSS == 0)
    MY_LOGD("not support abort() for RAW BSS");
#else
    std::lock_guard<decltype(mProcessMx)> lk(mProcessMx);

    bool bAbort = false;
    IMetadata* pHalMeta;
    MINT32 processUniqueKey = 0;
    shared_ptr<MFNRShotInfo> pShotInfo;

    for (auto req : pRequests) {
      bAbort = false;
      pHalMeta = req->mIMetadataHal->acquire();
      if (!IMetadata::getEntry<MINT32>(
              pHalMeta, MTK_FEATURE_MULTIFRAME_UNIQUE_KEY, processUniqueKey)) {
        MY_LOGW("cannot get unique about MFNR capture");
      }
      pShotInfo = getShotInfo(processUniqueKey, sensorId);

      /* if MFNR plugin receives abort, it will cancel mfll immediately */
      if (pShotInfo != nullptr) {
        if (!pShotInfo->getDoCancelStatus()) {
          pShotInfo->doCancel();
          pShotInfo->waitExecution();  // wait mfll done
          pShotInfo->setDoCancelStatus(true);
        }
      } else {
        MY_LOGW("pShotInfo is null");
      }

      if (m_callbackprt != nullptr) {
        MY_LOGD("m_callbackprt is %p", m_callbackprt.get());
        /*MFNR plugin callback request to MultiFrameNode */
        for (vector<RequestPtr>::iterator it = mvRequests.begin();
             it != mvRequests.end(); it++) {
          if ((*it) == req) {
            mvRequests.erase(it);
            m_callbackprt->onAborted(req);
            bAbort = true;
            break;
          }
        }
      } else {
        MY_LOGW("callbackptr is null");
      }

      if (!bAbort) {
        MY_LOGW("Desire abort request[%d] is not found", req->mRequestIndex);
      }

      if (mvRequests.empty()) {
        removeShotInfo(processUniqueKey, sensorId);
        MY_LOGD("abort() cleans all the requests");
      } else {
        MY_LOGW("abort() does not clean all the requests");
      }
    }
#endif
  }

  virtual void uninit() {
    FUNCTION_SCOPE;

    if (mMonitor)
      mMonitor->stop();
  }

  virtual ~MFNRProviderImpl() {
    FUNCTION_SCOPE;
    removeAllShotInfo();
    mCapability = nullptr;
    mMonitor = nullptr;
    mBufferManager = nullptr;
    mNdd = nullptr;
    mOdt = nullptr;
#ifdef __DEBUG
    dumpShotInfo();
#endif
  }

 private:
  MINT32 getUniqueKey(int sensorId) {
    FUNCTION_SCOPE;

    std::lock_guard<decltype(mShotInfoMx)> lk(mShotInfoMx);
    return mUniqueKey[sensorId];
  }

  void setUniqueKey(MINT32 key, int sensorId) {
    FUNCTION_SCOPE;

    std::lock_guard<decltype(mShotInfoMx)> lk(mShotInfoMx);
    mUniqueKey[sensorId] = key;
  }

  void createShotInfo(IspHidlStage HidlStage,
                      MINT32 sensorId,
                      IMetadata* appMetaIn) {
    FUNCTION_SCOPE;

    std::lock_guard<decltype(mShotInfoMx)> lk(mShotInfoMx);

    MINT32 unique_key = mUniqueKey[sensorId];
    if (HidlStage != IspHidlStage::ISP_HIDL_STAGE_PROCESS_FRAME_IN_ISP_HIDL ||
        mShots[sensorId][unique_key] == nullptr) {
      mShots[sensorId][unique_key] = make_shared<MFNRShotInfo>(
          unique_key, sensorId, mMfbMode, mRealIso, mShutterTime,
          mFlashOn, appMetaIn);
      MY_LOGD("Create ShotInfos[%d]: %d", sensorId, unique_key);
    } else {
      MY_LOGD("use existed ShotInfos[%d]: %d", sensorId, unique_key);
    }
  }

  void removeShotInfo(MINT32 key, int sensorId) {
    FUNCTION_SCOPE;

    std::lock_guard<decltype(mShotInfoMx)> lk(mShotInfoMx);
    if (mShots[sensorId].count(key)) {
      mShots[sensorId][key] = nullptr;
      mShots[sensorId].erase(key);
      MY_LOGD("Remove ShotInfos[%d]: %d", sensorId, key);
    }
  }

  void removeAllShotInfo() {
    FUNCTION_SCOPE;

    std::lock_guard<decltype(mShotInfoMx)> lk(mShotInfoMx);
    for (auto iter = mShots.begin(); iter != mShots.end(); ++iter) {
      for (auto it = iter->second.begin(); it != iter->second.end(); ++it) {
        it->second = nullptr;
        MY_LOGD("Remvoe ShotInfos[%d]: %d", iter->first, it->first);
      }
    }
    mShots.clear();
  }

  shared_ptr<MFNRShotInfo> getShotInfo(MINT32 key, int sensorId) {
    FUNCTION_SCOPE;

    std::lock_guard<decltype(mShotInfoMx)> lk(mShotInfoMx);
    return mShots[sensorId][key];
  }

  void dumpShotInfo() {
    FUNCTION_SCOPE;

    std::lock_guard<decltype(mShotInfoMx)> lk(mShotInfoMx);

    for (auto iter = mShots.begin(); iter != mShots.end(); ++iter) {
      std::string usage;
      for (auto it = iter->second.begin(); it != iter->second.end(); ++it)
        usage += " " + std::to_string(it->first);

      MY_LOGD("All ShotInfos[%u]:%s", iter->first, usage.c_str());
    }
  }

  void updatePerFrameMetadata(const MFNRShotInfo* pShotInfo,
                              IMetadata* pAppMeta,
                              IMetadata* pHalMeta,
                              bool bLastFrame) {
    FUNCTION_SCOPE;

    ASSERT(pShotInfo, "updatePerFrameMetadata::pShotInfo is null.");
    ASSERT(pAppMeta, "updatePerFrameMetadata::pAppMeta is null.");
    ASSERT(pHalMeta, "updatePerFrameMetadata::pHalMeta is null.");

    // update_app_setting(pAppMeta, pShotInfo);
    {
      // pause AF for (N - 1) frames and resume for the last frame
      IMetadata::setEntry<MUINT8>(pHalMeta, MTK_FOCUS_PAUSE,
                                  bLastFrame ? 0 : 1);
      IMetadata::setEntry<MUINT8>(pHalMeta, MTK_HAL_REQUEST_REQUIRE_EXIF, 1);
      IMetadata::setEntry<MUINT8>(pHalMeta, MTK_HAL_REQUEST_DUMP_EXIF, 1);

      // need pure raw for MFNR flow
      IMetadata::setEntry<MINT32>(pHalMeta, MTK_ISPHAL_IMGO_TYPE, 1);
    }

    // AE Flare Enable, due to MTK_CONTROL_AE_MODE_OFF will disable AE_Flare
    // MFNR must set MTK_3A_FLARE_IN_MANUAL_CTRL_ENABLE to enable AE_Flare
    // TODO(MTK): hal3a need to implement this command for each platform.
    {
      IMetadata::setEntry<MBOOL>(pHalMeta, MTK_3A_FLARE_IN_MANUAL_CTRL_ENABLE,
                                 MTRUE);
    }
  }

  MfllMode updateMfbMode(IMetadata* pAppMeta, MBOOL isZSDMode) {
    IMetadata::IEntry const eIspMFNR =
        pAppMeta->entryFor(MTK_CONTROL_CAPTURE_HINT_FOR_ISP_TUNING);
    IMetadata::IEntry const eMfb =
        pAppMeta->entryFor(MTK_MFNR_FEATURE_MFB_MODE);
    IMetadata::IEntry const eAis =
        pAppMeta->entryFor(MTK_MFNR_FEATURE_AIS_MODE);
    IMetadata::IEntry const eSceneMode =
        pAppMeta->entryFor(MTK_CONTROL_SCENE_MODE);

    int mfbMode = [&]() {
      if (!eIspMFNR.isEmpty() &&
          eIspMFNR.itemAt(0, Type2Type<MINT32>()) !=
              MTK_CONTROL_CAPTURE_HINT_FOR_ISP_TUNING_MFNR) {
        MY_LOGD(
            "HINT_FOR_ISP_TUNING has value but is NOT MFNR, set mfllMode = "
            "MfllMode_Off");
        return MTK_MFB_MODE_OFF;

        // If MTK specific parameter AIS on or MFB mode is AIS, set to AIS mode
        // (2)
      } else if ((!eMfb.isEmpty() && eMfb.itemAt(0, Type2Type<MINT32>()) ==
                                         MTK_MFNR_FEATURE_MFB_AIS) ||
                 (!eAis.isEmpty() && eAis.itemAt(0, Type2Type<MINT32>()) ==
                                         MTK_MFNR_FEATURE_AIS_ON)) {
        return MTK_MFB_MODE_MFLL;

        // Scene mode is Night or MFB mode is MFLL, set to MFLL mode (1)
      } else if ((!eMfb.isEmpty() && eMfb.itemAt(0, Type2Type<MINT32>()) ==
                                         MTK_MFNR_FEATURE_MFB_MFLL) ||
                 (!eSceneMode.isEmpty() &&
                  eSceneMode.itemAt(0, Type2Type<MUINT8>()) ==
                      MTK_CONTROL_SCENE_MODE_NIGHT)) {
        return MTK_MFB_MODE_MFLL;

      } else if ((!eMfb.isEmpty() && eMfb.itemAt(0, Type2Type<MINT32>()) ==
                                         MTK_MFNR_FEATURE_MFB_AUTO)) {
        MY_LOGD("in MTK_MFNR_FEATURE_MFB_AUTO");
#ifdef CUST_MFLL_AUTO_MODE
        static_assert(((CUST_MFLL_AUTO_MODE >= MTK_MFB_MODE_OFF) &&
                       (CUST_MFLL_AUTO_MODE < MTK_MFB_MODE_NUM)),
                      "CUST_MFLL_AUTO_MODE is invalid in "
                      "custom/feature/mfnr/camera_custom_mfll.h");

        MY_LOGD("CUST_MFLL_AUTO_MODE:%d", CUST_MFLL_AUTO_MODE);
        return static_cast<mtk_platform_metadata_enum_mfb_mode>(
            CUST_MFLL_AUTO_MODE);
#else
#error \
    "CUST_MFLL_AUTO_MODE is no defined in " \
    "custom/feature/mfnr/camera_custom_mfll.h"
#endif
      } else if (!eIspMFNR.isEmpty() &&
                 eIspMFNR.itemAt(0, Type2Type<MINT32>()) ==
                     MTK_CONTROL_CAPTURE_HINT_FOR_ISP_TUNING_MFNR) {
        MY_LOGD("return MTK_MFB_MODE_MFLL for isp tuning hint");
        return MTK_MFB_MODE_MFLL;

        // Otherwise, set MFB off (0)
      } else {
        if (!eIspMFNR.isEmpty())
          MY_LOGD("eIspMFNRis not empty, value:%d",
                  eIspMFNR.itemAt(0, Type2Type<MINT32>()));
        MY_LOGD("MTK_MFB_MODE_OFF");
        return MTK_MFB_MODE_OFF;
      }
    }();

    MY_LOGD("mfbMode value:%d", mfbMode);

    int bForceMfb = MfllProperty::isForceMfll();
    if (MFLL_UNLIKELY(bForceMfb == 0)) {
      MY_LOGD("Force disable MFNR");
      mfbMode = MTK_MFB_MODE_OFF;
    } else if (MFLL_UNLIKELY(bForceMfb > 0)) {
      if (MFLL_UNLIKELY(isLongExposure(pAppMeta))) {
        MY_LOGD("long exposure capture, do NOT force on MFNR");
      } else {
        MY_LOGD("Force MFNR (bForceMfb:%d)", bForceMfb);
        mfbMode = bForceMfb;
      }
    }

    MfllMode mfllMode = MfllMode_NormalMfll;

    // 0: Not specific, 1: MFNR, 2: AIS
    switch (mfbMode) {
      case MTK_MFB_MODE_MFLL:
        mfllMode =
            (MFLL_LIKELY(isZSDMode) ? MfllMode_ZsdMfll : MfllMode_NormalMfll);
        break;
      case MTK_MFB_MODE_AIS:
        mfllMode =
            MfllMode_NormalAis;  // (MFLL_LIKELY(isZSDMode) ?
                                 // MfllMode_ZsdAis : MfllMode_NormalAis);
        break;
      case MTK_MFB_MODE_OFF:
        mfllMode = MfllMode_Off;
        break;
      default:
        mfllMode =
            (MFLL_LIKELY(isZSDMode) ? MfllMode_ZsdMfll : MfllMode_NormalMfll);
        break;
    }

    MY_LOGD("MfllMode(0x%X), mfbMode(%d), isZsd(%d)", mfllMode, mfbMode,
            isZSDMode);

    return mfllMode;
  }

  bool isLongExposure(IMetadata* pAppMeta) {
    MUINT8 aemode = UINT8_MAX;
    MINT64 expTime = 0;
    IMetadata::getEntry<MUINT8>(pAppMeta, MTK_CONTROL_AE_MODE, aemode);
    IMetadata::getEntry<MINT64>(pAppMeta, MTK_SENSOR_EXPOSURE_TIME, expTime);

    if (aemode != UINT8_MAX && expTime >= 1000000000) {
      MY_LOGI("It's long exposure capture! MTK_CONTROL_AE_MODE(%d), "
              "MTK_SENSOR_EXPOSURE_TIME(%" PRIu64 ")", aemode, expTime);
      return true;
    }
    return false;
  }

  void getEisCrop(RequestPtr& pRequest, MRect& crop) {
    auto eisCache = NSCam::Feature::EISCache::getInstance();
    if (eisCache == nullptr) {
      MY_LOGW("eisCache is nullptr, skip get Eis Crop");
      return;
    }

    NSCam::Feature::EISCache::TGCropInfo tgCropInfo{};
    MINT64 zslSelectFrame = -1;
    IMetadata::getEntry<MINT64>(pRequest->mIMetadataApp->acquire(),
                                MTK_FEATURE_ZSL_SELECTED_FRAME,
                                zslSelectFrame);
    bool isGetTGCrop = false;
    if (zslSelectFrame != -1) {
      MY_LOGD("try to get tg crop of zslSelectFrame(%ld) from EIS cache",
          zslSelectFrame);
      isGetTGCrop = eisCache->getTGCrop(zslSelectFrame, tgCropInfo);
    } else {
      MY_LOGD("try to get the latest tg crop from EIS cache");
      isGetTGCrop = eisCache->getLatestTGCrop(tgCropInfo);
    }

    if (!isGetTGCrop) {
      MY_LOGW("cannot get TG crop from EIS cache");
      return;
    }

    if (tgCropInfo.camId != pRequest->mSensorId) {
      MY_LOGD("Req Sensor ID (%d) is different from EIS cache(%d)",
        pRequest->mSensorId, tgCropInfo.camId);
      return;
    }
    MRect eiscrop = tgCropInfo.tgCrop.toMRect();
    if (eiscrop.s.w == 0 || eiscrop.s.h == 0) {
      MY_LOGW("eisCropRegion:(%d,%d)(%dx%d) is invalid, use origin crop",
        eiscrop.p.x, eiscrop.p.y, eiscrop.s.w, eiscrop.s.h);
      return;
    }

    float ori_ratio = static_cast<float>(crop.s.w) / crop.s.h;
    float eis_ratio = static_cast<float>(eiscrop.s.w) / eiscrop.s.h;
    if (std::abs(ori_ratio - eis_ratio) > 0.05f) {
      MY_LOGW("ratio diff of eisCropRegion:(%d,%d)(%dx%d) and "
              "origin crop:(%d,%d)(%dx%d) too big, use origin crop",
              eiscrop.p.x, eiscrop.p.y, eiscrop.s.w, eiscrop.s.h,
              crop.p.x, crop.p.y, crop.s.w, crop.s.h);
      return;
    }

    crop = eiscrop;

    auto div_round = [](MINT32 const numerator, MINT32 const denominator)
    -> MINT32 {
      return ((numerator < 0) ^ (denominator < 0)) ?
          ((numerator - denominator/2)/denominator) :
          ((numerator + denominator/2)/denominator);
    };

    auto refineSize = [&](MSize const& srcSize,
                          MSize const& dstSize,
                          MRect const& srcCropRegion,
                          MRect& srcCrop) -> MVOID {
      srcCrop = MRect(srcCropRegion.p, srcCropRegion.s);
      // correct the boundary
      if (srcCrop.p.x < 0)
        srcCrop.p.x = 0;
      if (srcCrop.p.y < 0)
        srcCrop.p.y = 0;
      if (srcCrop.p.x + srcCrop.s.w > srcSize.w)
        srcCrop.s.w = srcSize.w - srcCrop.p.x;
      if (srcCrop.p.y + srcCrop.s.h > srcSize.h)
        srcCrop.s.h = srcSize.h - srcCrop.p.y;

      // pillarbox
      MINT32 tmp;
      if (srcCrop.s.w * dstSize.h > srcCrop.s.h * dstSize.w) {
        tmp = srcCrop.s.w;
        srcCrop.s.w = div_round(srcCrop.s.h * dstSize.w, dstSize.h);
        srcCrop.p.x += ((tmp - srcCrop.s.w) >> 1);
      } else {  // letterbox
        tmp = srcCrop.s.h;
        srcCrop.s.h = div_round(srcCrop.s.w * dstSize.h, dstSize.w);
        srcCrop.p.y += ((tmp - srcCrop.s.h) >> 1);
      }

      srcCrop.s.w &= ~(0x1);
      srcCrop.s.h &= ~(0x1);

      MY_LOGD(
          "srcSize:(%dx%d) dstSize:(%dx%d) eisCropRegion:(%d,%d)(%dx%d) "
          "final Crop:(%d,%d)(%dx%d)",
          srcSize.w, srcSize.h, dstSize.w, dstSize.h, srcCropRegion.p.x,
          srcCropRegion.p.y, srcCropRegion.s.w, srcCropRegion.s.h, srcCrop.p.x,
          srcCrop.p.y, srcCrop.s.w, srcCrop.s.h);
    };

    MSize dstSize = pRequest->mOBufferFull->acquire()->getImgSize();
    if (pRequest->mOBufferFull->getImageTransform() & NSCam::eTransform_ROT_90)
      std::swap(dstSize.w, dstSize.h);
    refineSize(pRequest->mIBufferFull->acquire()->getImgSize(),
               dstSize,
               eiscrop,
               crop);
    return;
  }

  void ndd_odt_crop(RequestPtr& pRequest, MRect& crop) {
    MY_LOGD("+");
    mOdt = NSCam::TuningUtils::IOdtUtils::getInstance(pRequest->mSensorId);
    if (mOdt && mOdt->is_enable()) {
      NSCam::TuningUtils::mtk_tuning_cfg_info info;
      info = mOdt->get_cfg_info(NSCam::TuningUtils::eModule::kSWDATA,
                                  NSIspTuning::EStage_T::EStage_Default);
      if (info.error == NSCam::TuningUtils::kOK) {
        // read file with info.file_path
        MY_LOGD("Load kSWDATA size:%zu, from (%s)",
          sizeof(MRect), info.file_path.c_str());
        if (!readFromBinary(info.file_path.c_str(),
                            reinterpret_cast<char*>(&crop),
                            sizeof(MRect))) {
          MY_LOGW("Fail to load kSWDATA from (%s)", info.file_path.c_str());
        } else {
          MY_LOGD("[ODT] image crop region (%d, %d, %d x %d)",
              crop.p.x, crop.p.y, crop.s.w, crop.s.h);
        }
      } else {
        MY_LOGE("Odtutils get kSWDATA info failed");
      }
    }

    // NDD2.0
    if (mNdd && mNdd->is_enable_ndd()) {
      NSCam::TuningUtils::NddData data;
      NSCam::TuningUtils::eCategory category;
      mNdd->query_ndd_info(
          *(pRequest->mIMetadataHal->acquire()), category, data);
      data.stage = NSIspTuning::EStage_T::EStage_Default;
      data.sensorId =
          static_cast<NSCam::TuningUtils::eSensorId>(pRequest->mSensorId);
      NSCam::TuningUtils::eModule port = NSCam::TuningUtils::eModule::kSWDATA;
      NDD_DUMP(NSCam::TuningUtils::eCategory::kCAPTURE, port, data,
              reinterpret_cast<void*>(&crop), sizeof(MRect));
    }
  }

  MBOOL readFromBinary(const char* filepath,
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
      MY_LOGE("(%s) file size(%d) != input Size(%zu)", filepath, length, size);
      return MFALSE;
    }
    ifs.read(buf, size);
    ifs.close();
    return MTRUE;
  }

 private:
  // snesor, unique_key
  unordered_map<MUINT32, MINT32> mUniqueKey;
  MINT32 mSensorMode;
  MfllMode mMfbMode;
  MrpMode mMrpMode;
  MINT32 mRealIso;
  MINT32 mShutterTime;
  MBOOL mZSDMode;
  MBOOL mFlashOn;
  MSize mYuvAlign;
  MSize mQYuvAlign;
  MSize mMYuvAlign;
  MINT64 mRecommendedKey;
  MINT32 mMaxFrame;
  MINT32 mEnableEisCrop;
  MFNRCoupledSelector mCoupledSelector;

  vector<RequestPtr> mvRequests;
  std::mutex mShotInfoMx;  // protect MFNRShotInfo
  std::mutex mProcessMx;   // protect process()
  std::shared_future<void> m_futureExe;
  mutable std::mutex m_futureExeMx;

  // sensor, unique_key, ShontInfo instance
  unordered_map<MUINT32,
    unordered_map<MUINT32, shared_ptr<MFNRShotInfo>>> mShots;
  shared_ptr<IMFNRCapability> mCapability;
  shared_ptr<MFNRMonitor> mMonitor;

  // req, multiframe_uniquekey
  unordered_map<MINT32, MINT32> mReqRecorder;
  shared_ptr<IMFNRBufferManager> mBufferManager;

  RequestCallbackPtr m_callbackprt;

  NSCam::TuningUtils::INdd* mNdd;
  shared_ptr<NSCam::TuningUtils::IOdtUtils> mOdt;
};

REGISTER_PLUGIN_PROVIDER(MultiFrame, MFNRProviderImpl);
