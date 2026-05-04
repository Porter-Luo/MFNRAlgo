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

#define LOG_TAG "PipelinePlugin/ThirdPartyBokehProvider"

// Standard C header file
#include <stdlib.h>
// Standard C++ header file
#include <chrono>
#include <memory>
#include <random>
#include <string>
#include <thread>
#include <vector>
// mtkcam global header file
#include "mtkcam-interfaces/utils/debug/Properties.h"
#include "mtkcam-interfaces/utils/metadata/client/mtk_metadata_tag.h"
#include "mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h"
#include "mtkcam-interfaces/utils/std/Log.h"
#include "mtkcam-interfaces/utils/std/ULog.h"
// Module header file
#include "mtkcam-core/utils/SImager/IImageTransform.h"
#include "mtkcam-interfaces/thirdparty/plugin/PipelinePlugin.h"
#include "mtkcam-interfaces/thirdparty/plugin/PipelinePluginType.h"
#include "mtkcam-core/feature/featurePipe/ICaptureFeaturePipe.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_PHASED_OUT);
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
#define UNREFERENCED_PARAMETER(param) (param)
#define TO_STRING(val) (#val)
//
}  // anonymous namespace

/*******************************************************************************
* Used Namespace.
*******************************************************************************/
namespace MPlugin = NSCam::NSPipelinePlugin;

using MPlugin::BokehPlugin;
using mcam::eCACHECTRL_FLUSH;
using mcam::IImageBuffer;
using NSCam::IMetadata;
using NSCam::MRect;
using NSCam::MSize;
using NSCam::Type2Type;
using NSCam::NSSImager::IImageTransform;
using NSCam::NSCamFeature::NSFeaturePipe::NSCapture::FDInfoGroup;

/*******************************************************************************
* Type Alias.
*******************************************************************************/
using Property = BokehPlugin::Property;
using Selection = BokehPlugin::Selection;
using RequestPtr = BokehPlugin::Request::Ptr;
using RequestCallbackPtr = BokehPlugin::RequestCallback::Ptr;
//
template <typename T>
using AutoPtr = std::unique_ptr<T, std::function<void(T*)>>;
//
using ImgPtr = AutoPtr<mcam::IImageBuffer>;
using MetaPtr = AutoPtr<IMetadata>;
using ImageTransformPtr = AutoPtr<IImageTransform>;
using ImageTransformPtr = AutoPtr<IImageTransform>;

/*******************************************************************************
* Namespace Start.
*******************************************************************************/
namespace {  // anonymous namespace

/*******************************************************************************
* Global Variables
*******************************************************************************/
constexpr MBOOL IS_DRAWING_DEPTHMAP_ON_RESULT_IMAGE = MFALSE;

/*******************************************************************************
* Class Definition
*******************************************************************************/
/**
 * @brief MTK third party bokeh algo. provider
 */
class ThirdPartyBokehProvider final : public BokehPlugin::IProvider {
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Instantiation.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  ThirdPartyBokehProvider();

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  BokehPlugin::IProvider Public Operations.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  const Property& property() override;

  bool negotiate(Selection& sel) override;

  void init() override;

  bool process(RequestPtr requestPtr, RequestCallbackPtr callbackPtr) override;

  void abort(std::vector<RequestPtr>& requestPtrs) override;

  void uninit() override;

  ~ThirdPartyBokehProvider();
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  ThirdPartyBokehProvider Private Operator.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 private:
  bool processDone(const RequestPtr& requestPtr,
                   const RequestCallbackPtr& callbackPtr,
                   bool status);

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  ThirdPartyBokehProvider Private Data Members.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 private:
  struct FlowControl {
    MINT8 mEnable;
    MBOOL mIsNeedCurrentFD;
    MBOOL mIsSupportThumbnail;
    MUINT8 mInitPhase;
    MBOOL mIsDrawDepth;

    FlowControl();
  };

 private:
  FlowControl mFlowControl;
};
/**
 * @brief utility class
 */
class TPBokehUtility final {
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Instantiation.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  TPBokehUtility() = delete;

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  TPBokehUtility Public Operations.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  static inline ImgPtr createImgPtr(MPlugin::BufferHandle::Ptr& hangle);

  static inline MetaPtr createMetaPtr(MPlugin::MetadataHandle::Ptr& hangle);

  static inline ImageTransformPtr createImageTransformPtr();

  static inline MBOOL tryGetDoFLevel(const IMetadata& metadata,
                                     MINT32& dofLevel);

  static inline MBOOL tryGetAFStatus(const IMetadata& metadata,
                                     MUINT8& afStatus);

  static inline MBOOL tryGetAFRoi(const IMetadata& metadata, MRect& afRoi);

  static inline MVOID dump(const mcam::IImageBuffer* pImgBuf,
                           const std::string& dumpName);

  static inline MVOID dump(IMetadata* pMetaData, const std::string& dumpName);
};

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  TPBokehUtility implementation.
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
ImageTransformPtr TPBokehUtility::createImageTransformPtr() {
  return ImageTransformPtr(
      IImageTransform::createInstance("ThirdPartyBokehProvider", -1,
                                      IImageTransform::OPMode_DisableWPE),
      [](IImageTransform* p) { p->destroyInstance(); });
}

ImgPtr TPBokehUtility::createImgPtr(MPlugin::BufferHandle::Ptr& hangle) {
  return ImgPtr(hangle->acquire(), [hangle](mcam::IImageBuffer* p) {
    UNREFERENCED_PARAMETER(p);
    hangle->release();
  });
}

MetaPtr TPBokehUtility::createMetaPtr(MPlugin::MetadataHandle::Ptr& hangle) {
  return MetaPtr(hangle->acquire(), [hangle](IMetadata* p) {
    UNREFERENCED_PARAMETER(p);
    hangle->release();
  });
}

MBOOL
TPBokehUtility::tryGetDoFLevel(const IMetadata& metadata, MINT32& dofLevel) {
  MBOOL bRet = MFALSE;
  IMetadata::IEntry entry = metadata.entryFor(MTK_STEREO_FEATURE_DOF_LEVEL);
  if (!entry.isEmpty()) {
    dofLevel = entry.itemAt(0, Type2Type<MINT32>());
    bRet = MTRUE;
  } else {
    dofLevel = 0;
    MY_LOGW("failed to get metadata tag:0x%x(%s), and set as default value:%d",
            MTK_STEREO_FEATURE_DOF_LEVEL,
            TO_STRING(MTK_STEREO_FEATURE_DOF_LEVEL), dofLevel);
  }
  return bRet;
}

MBOOL
TPBokehUtility::tryGetAFStatus(const IMetadata& metadata, MUINT8& afStatus) {
  MBOOL bRet = MFALSE;
  IMetadata::IEntry entry = metadata.entryFor(MTK_CONTROL_AF_STATE);
  if (!entry.isEmpty()) {
    afStatus = entry.itemAt(0, Type2Type<MINT32>());
    bRet = MTRUE;
  } else {
    afStatus = 0;
    MY_LOGW("failed to get metadata, tag:0x%x(%s), and set as default value:%u",
            MTK_CONTROL_AF_STATE, TO_STRING(MTK_CONTROL_AF_STATE), afStatus);
  }
  return bRet;
}

MBOOL
TPBokehUtility::tryGetAFRoi(const IMetadata& metadata, MRect& afRoi) {
  MBOOL bRet = MFALSE;
  afRoi = MRect(0, 0);
  IMetadata::IEntry entry = metadata.entryFor(MTK_3A_FEATURE_AF_ROI);
  if (!entry.isEmpty()) {
    const MINT32 afType = entry.itemAt(0, Type2Type<MINT32>());
    const MINT32 afROINum = entry.itemAt(1, Type2Type<MINT32>());
    if ((afROINum == 1) || (afROINum == 2)) {
      const MINT32 afValStart = (afROINum == 1) ? 2 : 7;
      //
      const MINT32 afTopLeftX =
          entry.itemAt(afValStart + 0, Type2Type<MINT32>());
      const MINT32 afTopLeftY =
          entry.itemAt(afValStart + 1, Type2Type<MINT32>());
      const MINT32 fBottomRightX =
          entry.itemAt(afValStart + 2, Type2Type<MINT32>());
      const MINT32 afBottomRightY =
          entry.itemAt(afValStart + 3, Type2Type<MINT32>());
      MY_LOGD(
          "af roi, info:[t:%d, n:%d, vs:%d, tlx:%d, tly:%d, brx:%d, bry:%d]",
          afType, afROINum, afValStart, afTopLeftX, afTopLeftY, fBottomRightX,
          afBottomRightY);

      afRoi.p.x = afTopLeftX;
      afRoi.p.y = afTopLeftY;
      afRoi.s.w = fBottomRightX - afTopLeftX;
      afRoi.s.h = afBottomRightY - afTopLeftY;
      bRet = MTRUE;
    } else {
      MY_LOGW("invalid afROINum:%d, and set as default", afROINum);
    }
  } else {
    MY_LOGW(
        "failed to get metadata, tag:0x%x(%s), and set as default value:(%d, "
        "%d, %d, %d)",
        MTK_3A_FEATURE_AF_ROI, TO_STRING(MTK_3A_FEATURE_AF_ROI), afRoi.p.x,
        afRoi.p.y, afRoi.s.w, afRoi.s.h);
  }
  return bRet;
}

MVOID
TPBokehUtility::dump(const mcam::IImageBuffer* pImgBuf,
        const std::string& dumpName) {
  MY_LOGD(
      "dump image info, dumpName:%s, info:[a:%p, si:%dx%d, st:%zu, f:0x%x, "
      "va:%p]",
      dumpName.c_str(), pImgBuf, pImgBuf->getImgSize().w,
      pImgBuf->getImgSize().h, pImgBuf->getBufStridesInBytes(0),
      pImgBuf->getImgFormat(), reinterpret_cast<void*>(pImgBuf->getBufVA(0)));
}

MVOID
TPBokehUtility::dump(IMetadata* pMetaData, const std::string& dumpName) {
  MY_LOGD("dump meta info, dumpName:%s, info:[a:%p, c:%u]", dumpName.c_str(),
          pMetaData, pMetaData->count());
  pMetaData->dump();
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  ThirdPartyBokehProvider implementation.
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
ThirdPartyBokehProvider::FlowControl::FlowControl()
    : mEnable(-1),
      mIsNeedCurrentFD(MFALSE),
      mIsSupportThumbnail(MFALSE),
      mInitPhase(MPlugin::ePhase_OnPipeInit),
      mIsDrawDepth(MFALSE) {
  // on:1/off:0/auto:-1
  mEnable = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.camera.tp.bokeh.enable", mEnable);
  mIsNeedCurrentFD = NSCam::Utils::Properties::property_get_bool(
      "vendor.debug.camera.tp.bokeh.currentfd", mIsNeedCurrentFD);
  mIsSupportThumbnail = NSCam::Utils::Properties::property_get_bool(
      "vendor.debug.camera.tp.bokeh.thumbnail", mIsSupportThumbnail);
  mInitPhase = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.camera.tp.bokeh.initphase", mInitPhase);
  mIsDrawDepth = NSCam::Utils::Properties::property_get_bool(
      "vendor.debug.camera.tp.bokeh.draw.depth", mIsDrawDepth);
  MY_LOGD(
      "enable:%d, needCurrentFD:%d, supportThumbnail:%d, initPhase:%u, "
      "drawDepth:%d",
      mEnable, mIsNeedCurrentFD, mIsSupportThumbnail, mInitPhase, mIsDrawDepth);
}

ThirdPartyBokehProvider::ThirdPartyBokehProvider() {
  MY_LOGD("ctor:%p", this);
}

const Property& ThirdPartyBokehProvider::property() {
  static const Property prop = [this]() -> const Property {
    Property ret;
    ret.mName = "TP_BOKEH";
    ret.mFeatures = MPlugin::TP_FEATURE_BOKEH;
    ret.mThumbnailTiming =
        (mFlowControl.mIsSupportThumbnail ? MPlugin::eTiming_Bokeh
                                          : MPlugin::eTiming_P2);
    ret.mFaceData =
        (mFlowControl.mIsNeedCurrentFD ? MPlugin::eFD_Current
                                       : MPlugin::eFD_Cache);
    ret.mInitPhase = (mFlowControl.mInitPhase == MPlugin::ePhase_OnPipeInit
                        ? MPlugin::ePhase_OnPipeInit
                        : MPlugin::ePhase_OnRequest);
    return ret;
  }();
  return prop;
}

bool ThirdPartyBokehProvider::negotiate(Selection& sel) {
  SCOPED_TRACER();

  if (mFlowControl.mEnable == 0) {
    MY_LOGD("force off tp bokeh");
    return false;
  }
  // INPUT
  {
    sel.mIBufferFull.setRequired(MTRUE)
        .addAcceptedFormat(NSCam::eImgFmt_NV21)
        .addAcceptedSize(MPlugin::eImgSize_Full);

    sel.mIBufferDepth.setRequired(MTRUE)
        .addAcceptedFormat(NSCam::eImgFmt_Y8)
        .addAcceptedSize(MPlugin::eImgSize_Specified);

    sel.mIMetadataApp.setRequired(MTRUE);
    sel.mIMetadataHal.setRequired(MTRUE);
    sel.mIMetadataDynamic.setRequired(MTRUE);
  }
  // OUTPUT
  {
    sel.mOBufferFull.setRequired(MTRUE)
        .addAcceptedFormat(NSCam::eImgFmt_NV21)
        .addAcceptedSize(MPlugin::eImgSize_Full);

    if (mFlowControl.mIsSupportThumbnail) {
      sel.mOBufferThumbnail.setRequired(MTRUE);
    }

    sel.mOMetadataApp.setRequired(MTRUE);
    sel.mOMetadataHal.setRequired(MTRUE);
  }
  return true;
}

void ThirdPartyBokehProvider::init() {
  SCOPED_TRACER();
}

bool ThirdPartyBokehProvider::process(RequestPtr requestPtr,
                                      RequestCallbackPtr callbackPtr) {
  SCOPED_TRACER();

  auto isValidInput = [](const RequestPtr& requestPtr) -> MBOOL {
    const MBOOL ret = requestPtr->mIBufferFull != nullptr &&
                      requestPtr->mIBufferDepth != nullptr &&
                      requestPtr->mIMetadataApp != nullptr &&
                      requestPtr->mIMetadataHal != nullptr &&
                      requestPtr->mIMetadataDynamic != nullptr;
    if (!ret) {
      MY_LOGE(
          "invalid request with input, req:%p, inFullImg:%p, inDepthImg:%p, "
          "inAppMeta:%p, inHalMeta:%p, inDynamicMeta:%p",
          requestPtr.get(), requestPtr->mIBufferFull.get(),
          requestPtr->mIBufferDepth.get(), requestPtr->mIMetadataApp.get(),
          requestPtr->mIMetadataHal.get(), requestPtr->mIMetadataDynamic.get());
    }
    return ret;
  };

  auto isValidOutput = [this](const RequestPtr& requestPtr) -> MBOOL {
    const MBOOL ret = requestPtr->mOBufferFull != nullptr &&
                      (mFlowControl.mIsSupportThumbnail
                           ? (requestPtr->mOBufferThumbnail != nullptr)
                           : MTRUE) &&
                      requestPtr->mOMetadataApp != nullptr &&
                      requestPtr->mOMetadataHal != nullptr;
    if (!ret) {
      MY_LOGE(
          "invalid request with output, req:%p, outFullImg:%p, "
          "outThumbnail:%p, outAppMeta:%p, outHalMeta:%p",
          requestPtr.get(), requestPtr->mOBufferFull.get(),
          requestPtr->mOBufferThumbnail.get(), requestPtr->mOMetadataApp.get(),
          requestPtr->mOMetadataHal.get());
    }
    return ret;
  };

  MY_LOGD("process, reqAddr:%p", requestPtr.get());

  if (!isValidInput(requestPtr)) {
    return processDone(requestPtr, callbackPtr, false);
  }

  if (!isValidOutput(requestPtr)) {
    return processDone(requestPtr, callbackPtr, false);
  }
  //
  {
    // note: we can just call createXXXXPtr one time for a specified handle
    ImgPtr inFSImgPtr = TPBokehUtility::createImgPtr(requestPtr->mIBufferFull);
    ImgPtr inDepthImgPtr =
        TPBokehUtility::createImgPtr(requestPtr->mIBufferDepth);
    ImgPtr outFSImgPtr = TPBokehUtility::createImgPtr(requestPtr->mOBufferFull);
    //
    MetaPtr inAppMetaPtr =
        TPBokehUtility::createMetaPtr(requestPtr->mIMetadataApp);
    MetaPtr inHalMetaPtr =
        TPBokehUtility::createMetaPtr(requestPtr->mIMetadataHal);
    MetaPtr inDynamicMetaPtr =
        TPBokehUtility::createMetaPtr(requestPtr->mIMetadataDynamic);
    MetaPtr outAppMetaPtr =
        TPBokehUtility::createMetaPtr(requestPtr->mOMetadataApp);
    MetaPtr outHalMetaPtr =
        TPBokehUtility::createMetaPtr(requestPtr->mOMetadataHal);
    //
    ImageTransformPtr transformPtr = TPBokehUtility::createImageTransformPtr();
    const MRect crop =
        MRect(inFSImgPtr->getImgSize().w, inFSImgPtr->getImgSize().h);
    // dump info
    {
      TPBokehUtility::dump(inFSImgPtr.get(), "inFSImg");
      TPBokehUtility::dump(inDepthImgPtr.get(), "inDepthImg");
      TPBokehUtility::dump(outFSImgPtr.get(), "outFSImg");
      //
      TPBokehUtility::dump(inAppMetaPtr.get(), "inAppMeta");
      TPBokehUtility::dump(inHalMetaPtr.get(), "inHalMeta");
      TPBokehUtility::dump(inDynamicMetaPtr.get(), "inDynamicMeta");
      TPBokehUtility::dump(outAppMetaPtr.get(), "outAppMeta");
      TPBokehUtility::dump(outHalMetaPtr.get(), "outHalMeta");
    }
    // get parameters
    {
      //
      MINT32 dofLevel = 0;
      TPBokehUtility::tryGetDoFLevel(*inAppMetaPtr, dofLevel);
      MUINT8 afStatus = 0;
      TPBokehUtility::tryGetAFStatus(*inDynamicMetaPtr, afStatus);
      MRect afRoi = MRect(0, 0);
      TPBokehUtility::tryGetAFRoi(*inDynamicMetaPtr, afRoi);
      MY_LOGD(
          "get parameters, dofLevel:%d, afStatus:%u, afRoi:(%d, %d, %d, %d)",
          dofLevel, afStatus, afRoi.p.x, afRoi.p.y, afRoi.s.w, afRoi.s.h);

      IMetadata::Memory face_info;
      if (IMetadata::getEntry<IMetadata::Memory>(inHalMetaPtr.get(),
                MTK_FEATURE_CAPTURE_FACE_INFO, face_info)) {
        if (face_info.size() != sizeof(struct FDInfoGroup)) {
          MY_LOGE("face info mismatch %zu,%zu",
              face_info.size(), sizeof(struct FDInfoGroup));
        } else {
          auto ptr =
              reinterpret_cast<const struct FDInfoGroup*>(face_info.array());
          if (ptr == nullptr) {
            MY_LOGE("face info is null");
          } else {
            for (auto i = 0; i < ptr->fd_cnt; ++i) {
              auto &info = ptr->fd[i];
              MY_LOGD("face rectangle, index:%u/%u,"
                      "leftTop=(%d,%d), wxh=(%dx%d)"
                      "poseXYZ=(%d,%d,%d)", i, ptr->fd_cnt,
                      info.rect_in_pipe.p.x, info.rect_in_pipe.p.y,
                      info.rect_in_pipe.s.w, info.rect_in_pipe.s.h,
                      info.pos_x, info.pos_y, info.pos_z);
            }
          }
        }
      }
    }
    // be filled with output
    {
      // 1. copy input yuv to output yuv
      {
        AUTO_TIMER("process copy(mdp) inputYuv to outputYuv");

        if (transformPtr.get() != nullptr) {
          if (transformPtr->execute(inFSImgPtr.get(), outFSImgPtr.get(),
                                    nullptr, crop, 0, 3000)) {
            MY_LOGD("success to execute image transform");
            outFSImgPtr->syncCache(mcam::eCACHECTRL_FLUSH);
          } else {
            MY_LOGE("failed to execute image transform");
            return processDone(requestPtr, callbackPtr, false);
          }
        } else {
          MY_LOGE("IImageTransform is nullptr, cannot generate output");
          return processDone(requestPtr, callbackPtr, false);
        }
      }
      // 2. process thumbnail
      {
        if (mFlowControl.mIsSupportThumbnail) {
          ImgPtr outThumbnailImgPtr =
              TPBokehUtility::createImgPtr(requestPtr->mOBufferThumbnail);
          if ((transformPtr.get() == nullptr) ||
              (!transformPtr->execute(inFSImgPtr.get(),
                                      outThumbnailImgPtr.get(), nullptr, crop,
                                      0, 3000))) {
            MY_LOGE("failed to generate output thumbnail, transformPtr:%p",
                    transformPtr.get());
            return processDone(requestPtr, callbackPtr, false);
          }
          outThumbnailImgPtr->syncCache(mcam::eCACHECTRL_FLUSH);
        }
      }
      // 3. copy depth result to output yuv
      if (mFlowControl.mIsDrawDepth) {
        AUTO_TIMER("copy depth result to output buffer");

        const size_t depthBufStrides = inDepthImgPtr->getBufStridesInBytes(0);
        const size_t outputBufStrides = outFSImgPtr->getBufStridesInBytes(0);
        const MSize& depthBufSize = inDepthImgPtr->getImgSize();
        const MSize& outpuBuftSize = inDepthImgPtr->getImgSize();

        const size_t copyStrides = (depthBufStrides > outputBufStrides)
                                       ? outputBufStrides
                                       : depthBufStrides;
        const MINT32 copyHeight = (depthBufSize.h > outpuBuftSize.h)
                                      ? outpuBuftSize.h
                                      : depthBufSize.h;
        char* pDepthBufVA = reinterpret_cast<char*>(inDepthImgPtr->getBufVA(0));
        char* pOutputBufBufVA =
            reinterpret_cast<char*>(outFSImgPtr->getBufVA(0));
        for (int i = 0; i < copyHeight; i++) {
          ::memcpy(pOutputBufBufVA, pDepthBufVA, copyStrides);
          pDepthBufVA += depthBufStrides;
          pOutputBufBufVA += outputBufStrides;
        }
        outFSImgPtr->syncCache(mcam::eCACHECTRL_FLUSH);
      }
    }
  }

  // sleep a random time
  {
    std::random_device rd;
    std::default_random_engine generator(rd());
    std::uniform_int_distribution<int> distribution(0, 500);
    const int randomTime = distribution(generator);
    const int baseTime = 1000;
    auto sleepTime = std::chrono::microseconds(baseTime + randomTime);
    MY_LOGD("sleep for %lld ms", sleepTime.count());
    { std::this_thread::sleep_for(sleepTime); }
    MY_LOGD("wait up");
  }
  return processDone(requestPtr, callbackPtr, true);
}

bool ThirdPartyBokehProvider::processDone(const RequestPtr& requestPtr,
                                          const RequestCallbackPtr& callbackPtr,
                                          bool status) {
  MY_LOGD("process done, call complete, reqAddr:%p, callbackPtr:%p, status:%s",
          requestPtr.get(), callbackPtr.get(), (status ? "OK" : "FAILED"));

  if (callbackPtr != nullptr) {
    callbackPtr->onCompleted(requestPtr, status);
  }
  return true;
}

void ThirdPartyBokehProvider::abort(std::vector<RequestPtr>& requestPtrs) {
  SCOPED_TRACER();

  for (auto& item : requestPtrs) {
    MY_LOGD("abort request, reqAddr:%p", item.get());
  }
}

void ThirdPartyBokehProvider::uninit() {
  SCOPED_TRACER();
}

ThirdPartyBokehProvider::~ThirdPartyBokehProvider() {
  MY_LOGD("dtor:%p", this);
}

}  // anonymous namespace

namespace NSCam {
namespace NSPipelinePlugin {
REGISTER_PLUGIN_PROVIDER(Bokeh, ThirdPartyBokehProvider);
};  // namespace NSPipelinePlugin
};  // namespace NSCam
