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

#define LOG_TAG "PipelinePlugin/TKDepthProvider"

// Standard C header file
#include <stdlib.h>
// Standard C++ header file
#include <algorithm>
#include <bitset>
#include <climits>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <utility>
#include <vector>
// mtkcam custom header file
#include "./camera_custom_stereo.h"
// mtkcam global header file
#include "mtkcam-interfaces/utils/debug/Properties.h"
#include "mtkcam-interfaces/utils/std/Log.h"
#include "mtkcam-interfaces/utils/std/ULog.h"
#include "mtkcam-interfaces/utils/std/Time.h"
#include "mtkcam-interfaces/utils/metadata/client/mtk_metadata_tag.h"
#include "mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h"
#include "mtkcam-interfaces/utils/metadata/IMetadata.h"
// Module header file
#include "mtkcam-interfaces/thirdparty/plugin/PipelinePlugin.h"
#include "mtkcam-interfaces/thirdparty/plugin/PipelinePluginType.h"
//
#include "mtkcam-interfaces/feature/stereo/hal/stereo_size_provider.h"
#include "mtkcam-interfaces/feature/stereo/hal/stereo_setting_provider.h"
#include "mtkcam-interfaces/feature/stereo/pipe/DepthPipeHolder.h"
#include "mtkcam-interfaces/feature/stereo/pipe/IDepthMapPipe.h"
#include "mtkcam-interfaces/feature/stereo/pipe/IDepthMapEffectRequest.h"
#include "mtkcam-interfaces/feature/stereo/pipe/IDualFeatureRequest.h"
// Local header file

/******************************************************************************
 *
 ******************************************************************************/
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

CAM_ULOG_DECLARE_MODULE_ID(MOD_LIB_DEPTH);

/*******************************************************************************
* MACRO Utilities Define.
*******************************************************************************/
namespace {  // anonymous namespace for debug MARCO function
using AutoObject =
    std::unique_ptr<const char, std::function<void(const char*)>>;
//
auto createAutoScoper(const char* funcName) -> AutoObject {
  CAM_ULOGMD("[%s] +", funcName);
  return AutoObject(funcName, [](const char* p) { CAM_ULOGMD("[%s] -", p); });
}
#define SCOPED_TRACER() auto scoped_tracer = ::createAutoScoper(__FUNCTION__)
//
auto createAutoTimer(const char* funcName, const char* text) -> AutoObject {
  using Timing = std::chrono::time_point<std::chrono::high_resolution_clock>;
  using DuationTime = std::chrono::duration<float, std::milli>;

  Timing startTime = std::chrono::high_resolution_clock::now();
  return AutoObject(text, [funcName, startTime](const char* p) {
    Timing endTime = std::chrono::high_resolution_clock::now();
    DuationTime duationTime = endTime - startTime;
    CAM_ULOGMD("[%s] %s, elapsed(ms):%.4f", funcName, p, duationTime.count());
  });
}
#define AUTO_TIMER(TEXT) auto auto_timer = ::createAutoTimer(__FUNCTION__, TEXT)
//
#define UNREFERENCED_PARAMETER(a) (a)
//
}  // anonymous namespace

/*******************************************************************************
* Used namespace.
*******************************************************************************/
namespace MPlugin = NSCam::NSPipelinePlugin;

using MPlugin::DepthPlugin;
using mcam::IImageBuffer;
using NSCam::IMetadata;
using NSCam::NSPipelinePlugin::PipelinePlugin;
using NSCam::NSPipelinePlugin::PluginRegister;
using NSCam::NSPipelinePlugin::Interceptor;

/*******************************************************************************
* Type Alias.
*******************************************************************************/
using Property = DepthPlugin::Property;
using Selection = DepthPlugin::Selection;
using RequestPtr = DepthPlugin::Request::Ptr;
using RequestCallbackPtr = DepthPlugin::RequestCallback::Ptr;
//
/*******************************************************************************
* Namespace Start.
*******************************************************************************/
namespace NSCam {  //
namespace NSCamFeature {
namespace NSFeaturePipe {

using NSDualFeature::IDualFeatureRequest;
using NSDualFeature::NodeBufferSetting;
using NSDualFeature::ResultState;
using NSFeaturePipe_DepthMap::DepthPipeHolder;
using NSFeaturePipe_DepthMap::IDepthMapEffectRequest;
using NSFeaturePipe_DepthMap::SmartDepthMapPipe;

/*******************************************************************************
* Class Definition
*******************************************************************************/
/**
 * @brief MTK turkey depth algo. provider
 */
class cp_tk_DepthProvider final : public DepthPlugin::IProvider {
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Instantiation.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  cp_tk_DepthProvider();

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  DepthPlugin::IProvider Public Operations.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  const Property& property() override;

  bool negotiate(Selection& sel) override;

  void init() override;

  bool process(RequestPtr requestPtr, RequestCallbackPtr callbackPtr) override;

  void abort(std::vector<RequestPtr>& requestPtrs) override;

  void uninit() override;

  ~cp_tk_DepthProvider();
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  cp_tk_DepthProvider Private Operator.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 private:
  struct inputImgData {
    NodeBufferSetting param;
    mcam::IImageBuffer* buf;
  };
  struct inputMetaData {
    NodeBufferSetting param;
    IMetadata* meta;
  };
  //
  bool processDone(const RequestPtr& requestPtr,
                   const RequestCallbackPtr& callbackPtr,
                   bool status);

  MUINT16 setOutputData(std::shared_ptr<IDepthMapEffectRequest> pDepMapReq,
                        RequestPtr requestPtr);

  MUINT16 setInputData(std::shared_ptr<IDepthMapEffectRequest> pDepMapReq,
                       RequestPtr requestPtr);

  static MVOID onPipeReady(MVOID* tag,
                           NSDualFeature::ResultState state,
                           IDualFeatureRequest*& request);

  bool _copy2Target(mcam::IImageBuffer* pSrc, mcam::IImageBuffer* target);
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  cp_tk_DepthProvider Private Data Members.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 private:
  MINT32 mEnable;
  bool mBypass = 0;
  bool mDebug = 0;

  // capture request start at 3000
  MINT32 mReqID = 0;
  MUINT32 mStereoModeType = 0;

  std::mutex mLock;

  std::shared_ptr<SmartDepthMapPipe> mpDepthMapPipe;

  struct CapDepthPlugPackage {
    std::shared_ptr<IDepthMapEffectRequest> depthReq;
    RequestPtr enqueReq;
    RequestCallbackPtr callback;
  };
  std::map<MUINT32, CapDepthPlugPackage> mvCapDepthPlugPack;
};
REGISTER_PLUGIN_PROVIDER(NSPipelinePlugin::Depth, cp_tk_DepthProvider);
/**
 * @brief utility class
 */
class TKDepthUtility final {
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Instantiation.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  TKDepthUtility() = delete;

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  TKDepthUtility Public Operations.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  static inline MVOID dump(const mcam::IImageBuffer* pImgBuf,
                           const std::string& dumpName);

  static inline MVOID dump(IMetadata* pMetaData, const std::string& dumpName);
};

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  TKDepthUtility implementation.
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MVOID
TKDepthUtility::dump(const mcam::IImageBuffer* pImgBuf, const std::string& dumpName) {
  MY_LOGD(
      "dump image info, dumpName:%s, info: [a:%p, si:%dx%d, st:%zu, f:0x%x, "
      "va:%p]",
      dumpName.c_str(), pImgBuf, pImgBuf->getImgSize().w,
      pImgBuf->getImgSize().h, pImgBuf->getBufStridesInBytes(0),
      pImgBuf->getImgFormat(), reinterpret_cast<void*>(pImgBuf->getBufVA(0)));
}

MVOID
TKDepthUtility::dump(IMetadata* pMetaData, const std::string& dumpName) {
  MY_LOGD("dump meta info, dumpName:%s, info:[a:%p, c:%u]", dumpName.c_str(),
          pMetaData, pMetaData->count());
  pMetaData->dump();
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  cp_tk_DepthProvider implementation.
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
cp_tk_DepthProvider::cp_tk_DepthProvider() : mEnable(1) {
  mEnable = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.camera.tk.depth.enable",
      mEnable);  // on:1/off:0/auto:-1
  mBypass = NSCam::Utils::Properties::property_get_bool(
      "vendor.debug.camera.tk.depth.bypass", 0);
  //
  mStereoModeType =
      getStereoModeType();  // 0: tk | 1: pure 3rd | 2: tk depth + 3rd
  MY_LOGD("ctor:%p, RunningMode:%d StereoMode:%d", this, mEnable,
          mStereoModeType);
}

const Property& cp_tk_DepthProvider::property() {
  static const Property prop = []() -> const Property {
    Property ret;
    ret.mName = "CP_TK_DEPTH";
    ret.mFeatures = MPlugin::MTK_FEATURE_DEPTH;
    ret.mFaceData = MPlugin::eFD_Cache;
    ret.mInitPhase = MPlugin::ePhase_OnPipeInit;
    return ret;
  }();
  return prop;
}

bool cp_tk_DepthProvider::negotiate(Selection& sel) {
  SCOPED_TRACER();

  if (mEnable == 0) {
    MY_LOGD("force off tk depth");
    return false;
  }
  if (mStereoModeType != 0 && mStereoModeType != 2) {
    MY_LOGD("Not Support the pure 3rdParty");
    return false;
  }

  {  // INPUT
    sel.mIBufferFull.setRequired(MTRUE)
        .addAcceptedFormat(NSCam::eImgFmt_NV21)
        .addAcceptedFormat(NSCam::eImgFmt_NV12)
        .addAcceptedSize(MPlugin::eImgSize_Full);

    sel.mIBufferFull2.setRequired(MTRUE)
        .addAcceptedFormat(NSCam::eImgFmt_NV21)
        .addAcceptedFormat(NSCam::eImgFmt_NV12)
        .addAcceptedSize(MPlugin::eImgSize_Full);

    sel.mIBufferResized.setRequired(MTRUE)
        .addAcceptedFormat(NSCam::eImgFmt_NV21)
        .addAcceptedSize(MPlugin::eImgSize_Resized);

    sel.mIBufferResized2.setRequired(MTRUE)
        .addAcceptedFormat(NSCam::eImgFmt_NV21)
        .addAcceptedSize(MPlugin::eImgSize_Resized);

    sel.mIBufferLCS.setRequired(MTRUE)
        .addAcceptedFormat(NSCam::eImgFmt_NV21)
        .addAcceptedSize(MPlugin::eImgSize_Resized);

    sel.mIBufferLCS2.setRequired(MTRUE)
        .addAcceptedFormat(NSCam::eImgFmt_NV21)
        .addAcceptedSize(MPlugin::eImgSize_Resized);

    sel.mIMetadataApp.setRequired(MTRUE);
    sel.mIMetadataHal.setRequired(MTRUE);
    sel.mIMetadataHal2.setRequired(MTRUE);
    sel.mIMetadataDynamic.setRequired(MTRUE);
  }
  // OUTPUT
  {
    MTK_DEPTHMAP_INFO_T depthInfo = StereoSettingProvider::getDepthmapInfo();
    sel.mOBufferDepth.setRequired(MTRUE)
        .addAcceptedFormat(depthInfo.format)
        .addAcceptedSize(MPlugin::eImgSize_Specified)
        .setSpecifiedSize(depthInfo.size);

    sel.mOMetadataApp.setRequired(MTRUE);
    sel.mOMetadataHal.setRequired(MTRUE);
  }
  return true;
}

void cp_tk_DepthProvider::init() {
  MY_LOGD("+");
  SCOPED_TRACER();

  mReqID = 0;

  if (mStereoModeType == 0 || mStereoModeType == 2)
    mpDepthMapPipe = DepthPipeHolder::waitInstance();
  else
    MY_LOGE("3rdParty Mode(%d). No Need to init this plugin", mStereoModeType);

  mDebug = NSCam::Utils::Properties::property_get_bool(
      "vendor.debug.cp_tkDepth.debugLog", 0);
  MY_LOGD("-");
}

bool cp_tk_DepthProvider::process(RequestPtr requestPtr,
                                  RequestCallbackPtr callbackPtr) {
  SCOPED_TRACER();

  if (mBypass) {
    bool ret = true;
    ret = _copy2Target(requestPtr->mIBufferFull->acquire(),
                       requestPtr->mOBufferDepth->acquire());
    MY_LOGI_IF(ret, "ByPass DepthMapPipe on Demand!!");
    processDone(requestPtr, callbackPtr, ret);
    return true;
  }

  auto isValidInput = [](const RequestPtr& requestPtr) -> MBOOL {
    const MBOOL ret = requestPtr->mIBufferFull != nullptr &&
                      requestPtr->mIBufferFull2 != nullptr &&
                      //
                      requestPtr->mIBufferResized != nullptr &&
                      requestPtr->mIBufferResized2 != nullptr &&
                      requestPtr->mIBufferLCS != nullptr &&
                      requestPtr->mIBufferLCS2 != nullptr &&
                      //
                      requestPtr->mIMetadataApp != nullptr &&
                      requestPtr->mIMetadataHal != nullptr &&
                      requestPtr->mIMetadataHal2 != nullptr &&
                      requestPtr->mIMetadataDynamic != nullptr;
    if (!ret) {
      MY_LOGE(
          "invalid request with INPUT, reqAddr:%p, inFullImg:%p,inFullImg2:%p,"
          "inBufRRz:%p, inBufRRz2:%p, inBufLCS:%p, inBufLCS2:%p"
          "inAppMeta:%p, inHalMeta:%p, inMalMetaDyn:%p, inHalMeta2:%p",
          requestPtr.get(), requestPtr->mIBufferFull.get(),
          requestPtr->mIBufferFull2.get(), requestPtr->mIBufferResized.get(),
          requestPtr->mIBufferResized2.get(), requestPtr->mIBufferLCS.get(),
          requestPtr->mIBufferLCS2.get(), requestPtr->mIMetadataApp.get(),
          requestPtr->mIMetadataHal.get(), requestPtr->mIMetadataDynamic.get(),
          requestPtr->mIMetadataHal2.get());
    }
    return ret;
  };

  auto isValidOutput = [](const RequestPtr& requestPtr) -> MBOOL {
    const MBOOL ret = requestPtr->mOBufferDepth != nullptr &&
                      requestPtr->mOMetadataApp != nullptr &&
                      requestPtr->mOMetadataHal != nullptr;
    if (!ret) {
      MY_LOGE(
          "invalid request with OUTPUT, reqAddr:%p,"
          "outDepthImg:%p, outAppMeta:%p, outHalMeta:%p",
          requestPtr.get(), requestPtr->mOBufferDepth.get(),
          requestPtr->mOMetadataApp.get(), requestPtr->mOMetadataHal.get());
    }
    return ret;
  };

  if (!isValidInput(requestPtr) || !isValidOutput(requestPtr)) {
    return processDone(requestPtr, callbackPtr, false);
  } else {
    std::lock_guard<std::mutex> lock(mLock);
    mReqID = (static_cast<MINT32>(NSCam::Utils::TimeTool::getReadableTime()));
    MY_LOGD("process, reqID = %u, reqAddr:%p", mReqID, requestPtr.get());
  }
  //
  // create Request
  std::shared_ptr<IDepthMapEffectRequest> pDepMapReq =
      IDepthMapEffectRequest::createInstance(mReqID, onPipeReady, this);

  if (!setInputData(pDepMapReq, requestPtr) &&
      !setOutputData(pDepMapReq, requestPtr)) {
    {
      std::lock_guard<std::mutex> lock(mLock);
      CapDepthPlugPackage pack;
      pack.depthReq = pDepMapReq;
      pack.enqueReq = requestPtr;
      pack.callback = callbackPtr;
      mvCapDepthPlugPack.insert(
          std::make_pair(pDepMapReq->getRequestNo(), pack));
      MY_LOGD("reqID:%u [enque]", pDepMapReq->getRequestNo());
    }
    mpDepthMapPipe->enque(pDepMapReq);
  } else {
    MY_LOGE("ByPass DepthMapPipe!! Something Wrong");
  }
  return true;
}

bool cp_tk_DepthProvider::processDone(const RequestPtr& requestPtr,
                                      const RequestCallbackPtr& callbackPtr,
                                      bool status) {
  SCOPED_TRACER();

  MY_LOGD("process done, call complete, reqAddr:%p, callbackPtr:%p, status:%s",
          requestPtr.get(), callbackPtr.get(), (status ? "OK" : "FAILED"));

  if (callbackPtr != nullptr) {
    callbackPtr->onCompleted(requestPtr, status);
  }

  return true;
}

void cp_tk_DepthProvider::abort(std::vector<RequestPtr>& requestPtrs) {
  SCOPED_TRACER();

  for (auto& item : requestPtrs) {
    MY_LOGD("abort request, reqAddr:%p", item.get());
  }
}

void cp_tk_DepthProvider::uninit() {
  SCOPED_TRACER();
  if (0 != mvCapDepthPlugPack.size()) {
    MY_LOGW("CapDepthPlugPack should be release before uninit");
    mvCapDepthPlugPack.clear();
  }
}

cp_tk_DepthProvider::~cp_tk_DepthProvider() {
  MY_LOGD("dtor:%p", this);
}

MUINT16 cp_tk_DepthProvider::setOutputData(
    std::shared_ptr<IDepthMapEffectRequest> pDepMapReq,
    RequestPtr requestPtr) {
  MY_LOGD_IF(mDebug > 0, "+");
  //
  std::vector<inputImgData> vImgs{
      {{NSFeaturePipe_DepthMap::PBID_OUT_DEPTHMAP,
        NSDualFeature::eBUFFER_IOTYPE_OUTPUT},
       requestPtr->mOBufferDepth->acquire()},  // 0x01
  };
  //
  std::vector<inputMetaData> vMetas{
      {{NSFeaturePipe_DepthMap::PBID_OUT_APP_META,
        NSDualFeature::eBUFFER_IOTYPE_OUTPUT},
       requestPtr->mIMetadataApp->acquire()},  // 0x02
      {{NSFeaturePipe_DepthMap::PBID_OUT_HAL_META,
        NSDualFeature::eBUFFER_IOTYPE_OUTPUT},
       requestPtr->mIMetadataHal->acquire()},  // 0x04
  };
  //
  std::bitset<3> state;
  //
  for (MUINT i = 0; i < vImgs.size(); i++) {
    if (!pDepMapReq->pushRequestImageBuffer(
            {vImgs[i].param.bufferID, vImgs[i].param.ioType}, vImgs[i].buf))
      state.set(i);
  }
  //
  for (MUINT i = 0; i < vMetas.size(); i++) {
    if (!pDepMapReq->pushRequestMetadata(
            {vMetas[i].param.bufferID, vMetas[i].param.ioType}, vMetas[i].meta))
      state.set(i + vImgs.size());
  }
  MY_LOGE_IF(true == state.any(), "set Output with Error, state(%#lx)",
             state.to_ulong());
  //
  MY_LOGD_IF(mDebug > 0, "-");
  return state.to_ulong();
}

MUINT16 cp_tk_DepthProvider::setInputData(
    std::shared_ptr<IDepthMapEffectRequest> pDepMapReq,
    RequestPtr requestPtr) {
  MY_LOGD_IF(mDebug > 0, "+");
  //
  std::vector<inputImgData> vImgs{
      {{NSFeaturePipe_DepthMap::PBID_IN_YUV1,
        NSDualFeature::eBUFFER_IOTYPE_INPUT},
       requestPtr->mIBufferResized->acquire()},  // 0x01
      {{NSFeaturePipe_DepthMap::PBID_IN_YUV2,
        NSDualFeature::eBUFFER_IOTYPE_INPUT},
       requestPtr->mIBufferFull2->acquire()},  // 0x02
  };
  //
  std::vector<inputMetaData> vMetas{
      {{NSFeaturePipe_DepthMap::PBID_IN_APP_META,
        NSDualFeature::eBUFFER_IOTYPE_INPUT},
       requestPtr->mIMetadataApp->acquire()},
      {{NSFeaturePipe_DepthMap::PBID_IN_HAL_META_MAIN1,
        NSDualFeature::eBUFFER_IOTYPE_INPUT},
       requestPtr->mIMetadataHal->acquire()},
      {{NSFeaturePipe_DepthMap::PBID_IN_P1_RETURN_META,
        NSDualFeature::eBUFFER_IOTYPE_INPUT},
       requestPtr->mIMetadataDynamic->acquire()},

      {{NSFeaturePipe_DepthMap::PBID_IN_HAL_META_MAIN2,
        NSDualFeature::eBUFFER_IOTYPE_INPUT},
       requestPtr->mIMetadataHal2->acquire()},
  };
  //
  std::bitset<10> state;  // vImgs.size+vMetas.size
  //
  for (MUINT i = 0; i < vImgs.size(); i++) {
    if (!pDepMapReq->pushRequestImageBuffer(
            {vImgs[i].param.bufferID, vImgs[i].param.ioType}, vImgs[i].buf))
      state.set(i);
  }
  //
  for (MUINT i = 0; i < vMetas.size(); i++) {
    if (!pDepMapReq->pushRequestMetadata(
            {vMetas[i].param.bufferID, vMetas[i].param.ioType}, vMetas[i].meta))
      state.set(i + vImgs.size());
  }
  MY_LOGE_IF(true == state.any(), "set input with Error, state(%#lx)",
             state.to_ulong());
  //
  MY_LOGD_IF(mDebug > 0, "-");
  return state.to_ulong();
}

MVOID cp_tk_DepthProvider::onPipeReady(
    MVOID* tag,
    NSDualFeature::ResultState state,
    IDualFeatureRequest*& request) {
  cp_tk_DepthProvider* pDepProvider = static_cast<cp_tk_DepthProvider*>(tag);
  IDepthMapEffectRequest* pDepReq =
        static_cast<IDepthMapEffectRequest*>(request);

  MY_LOGD("+,reqID=%u state=%d:%s", pDepProvider->mReqID, state,
          ResultState2Name(state));
  //
  CapDepthPlugPackage pack;
  if (state == NSDualFeature::eRESULT_COMPLETE ||
      state == NSDualFeature::eRESULT_DEPTH_NOT_READY ||
      state == NSDualFeature::eRESULT_FLUSH) {
    ssize_t cnt = 0;
    {
      std::lock_guard<std::mutex> lock(pDepProvider->mLock);
      MUINT32 key = pDepReq->getRequestNo();
      cnt = pDepProvider->mvCapDepthPlugPack.count(key);
      if (cnt == 0) {
        MY_LOGE("[DepthNode]reqID=%u is missing, might be released!! size=%zu",
                key, pDepProvider->mvCapDepthPlugPack.size());
        return;
      }
      pack = pDepProvider->mvCapDepthPlugPack[key];
      pDepProvider->mvCapDepthPlugPack.erase(key);
    }
    pDepProvider->processDone(pack.enqueReq, pack.callback, true);
  } else {
    pDepProvider->processDone(pack.enqueReq, pack.callback, false);
  }
  //
  MY_LOGD("-");
}

bool cp_tk_DepthProvider::_copy2Target(mcam::IImageBuffer* pSrc,
                                       mcam::IImageBuffer* target) {
  bool ret = true;

  if (pSrc == nullptr || target == nullptr) {
    ret = false;
    MY_LOGD_IF(!ret, "copy FAILED!");
    return ret;
  }

  unsigned char *outBuf = nullptr, *src1Buf = nullptr;
  size_t src1BufSize = 0, src1Strides = 0, outBufStrides = 0;
  size_t outBufSize = 0, strides_diff = 0;
  size_t planeCnt = std::min(pSrc->getPlaneCount(), target->getPlaneCount());

  for (size_t i = 0; i < planeCnt; i++) {
    src1Buf = (unsigned char*)pSrc->getBufVA(i);
    outBuf = (unsigned char*)target->getBufVA(i);

    src1Strides = pSrc->getBufStridesInBytes(i);
    outBufStrides = target->getBufStridesInBytes(i);

    src1BufSize = pSrc->getBufSizeInBytes(i);
    outBufSize = target->getBufSizeInBytes(i);

    if (src1Strides == outBufStrides) {
      memcpy(outBuf, src1Buf, std::min(src1BufSize, outBufSize));
    } else {
      unsigned stride = std::min(src1Strides, outBufStrides);
      unsigned height =
          std::min(src1BufSize / src1Strides, outBufSize / outBufStrides);
      for (unsigned y = 0; y < height; ++y)
        memcpy(outBuf + y * outBufStrides, src1Buf + y * src1Strides, stride);
    }
  }
  return ret;
}

}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam
