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

#include "featurePipe/capture/nodes/DepthNode.h"
// Standard C header file
#include <stdarg.h>
// Standard C++ header file
#include <algorithm>
#include <chrono>
#include <functional>
#include <future>
#include <memory>
#include <string>
#include <utility>
#include <vector>
// Module header file
#include "mtkcam-core/utils/SImager/IImageTransform.h"
#include "mtkcam-interfaces/include/mtkcam-interfaces/utils/metadata/IMetadata.h"
#include "mtkcam-interfaces/utils/metadata/client/mtk_metadata_tag.h"
#include "mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h"
// Logging
#define PIPE_CLASS_TAG "DepthNode"
#define PIPE_TRACE TRACE_DEPTH_NODE
#include "featurePipe/core/include/PipeLog.h"
// Local header file
#include "CaptureFeaturePlugin.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_P2_CAPTURE_FPIPE);
/*******************************************************************************
 * MACRO Utilities Define.
 ********************************************************************************/
namespace {  // anonymous namespace for MACRO function
using CamThread = NSCam::NSCamFeature::NSFeaturePipe::CamThread;
using AutoObject =
    std::unique_ptr<const char, std::function<void(const char*)>>;
using AutoDependency =
    std::unique_ptr<CamThread, std::function<MVOID(CamThread*)>>;
//
auto createAutoScoper(const char* funcName) -> AutoObject {
  CAM_ULOGMD("[%s] +", funcName);
  return AutoObject(funcName, [](const char* p) { CAM_ULOGMD("[%s] -", p); });
}
#define SCOPED_TRACER() auto scoped_tracer = ::createAutoScoper(__FUNCTION__)
//
template <typename T, typename... Ts>
auto createAutoProfiler(T funcName, T fmt, Ts... args) -> AutoObject {
  static const MINT32 LENGTH = 512;

  char* pBuf = new char[LENGTH];

  if (snprintf(pBuf, LENGTH, fmt, args...) < 0) {
    MY_LOGW("create AutoProfiler fails");
    return nullptr;
  }

  CAM_TRACE_BEGIN(pBuf);
  CAM_ULOGMD("[%s]%s +", funcName, pBuf);

  return AutoObject(pBuf, [funcName](T p) {
    CAM_ULOGMD("[%s]%s -", funcName, p);
    CAM_TRACE_END();

    delete[] p;
  });
}
#define AUTO_PROFILER(FMT, arg...) \
  auto auto_profiler = ::createAutoProfiler(__FUNCTION__, FMT, ##arg);
//
template <typename T, typename... Ts>
auto createAutoTimer(T funcName, T fmt, Ts... args) -> AutoObject {
  static const MINT32 LENGTH = 512;
  using Timing = std::chrono::time_point<std::chrono::high_resolution_clock>;
  using DuationTime = std::chrono::duration<float, std::milli>;
  //
  char* pBuf = new char[LENGTH];

  if (snprintf(pBuf, LENGTH, fmt, args...) < 0) {
    MY_LOGW("create AutoTimer fails");
    return nullptr;
  }
  //
  Timing startTime = std::chrono::high_resolution_clock::now();
  return AutoObject(pBuf, [funcName, startTime](const char* p) {
    Timing endTime = std::chrono::high_resolution_clock::now();
    DuationTime duationTime = endTime - startTime;
    CAM_ULOGMD("[%s]%s, elapsed(ms):%.4f", funcName, p, duationTime.count());

    delete[] p;
  });
}
#define AUTO_TIMER(FMT, arg...) \
  auto auto_timer = ::createAutoTimer(__FUNCTION__, FMT, ##arg);
//
#define UNREFERENCED_PARAMETER(param) (param)
#define TO_STRING(val) (#val)
//
}  // anonymous namespace

/*******************************************************************************
 * Namespace start.
 ********************************************************************************/
namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace NSCapture {

/*******************************************************************************
 * Used namespace.
 ********************************************************************************/
using NSCam::NSSImager::IImageTransform;
using NSCam::NSPipelinePlugin::PipelinePlugin;
using NSCam::NSPipelinePlugin::PluginRegister;

/*******************************************************************************
 * Type Alias.
 ********************************************************************************/
//
using NodeRequestPtr = std::shared_ptr<CaptureFeatureNodeRequest>;
//
using DepthPlugin = NSPipelinePlugin::DepthPlugin;
using PluginPtr = DepthNode::PluginPtr;
using PipeRequestPtr = DepthNode::PipeRequestPtr;
using PluginRequestPtr = DepthNode::PluginRequestPtr;
using BufferHandlePtr = DepthNode::BufferHandlePtr;
using MetadataHandlePtr = DepthNode::MetadataHandlePtr;

/*******************************************************************************
 * Global Function.
 *******************************************************************************/
static inline auto toString(mcam::IImageBuffer* pImgBuf) -> std::string;

/*******************************************************************************
 * Class Define.
 *******************************************************************************/
/**
 * @brief the depth offer interface
 */
class DepthInterface final : public DepthPlugin::IInterface {
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  DepthPlugin::IInterface Public Operators.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  auto offer(DepthPlugin::Selection& sel) -> void override;
};
REGISTER_PLUGIN_INTERFACE(NSPipelinePlugin::Depth, DepthInterface);
/**
 * @brief utility class of the depth node
 */
class DepthNodeUtility final {
 public:
  DepthNodeUtility() = delete;

 public:
  static auto createPluginRequestPtr(NodeID_T nodeId,
                                     MINT32 sensorIndex,
                                     const vector<MINT>& inputFmts,
                                     std::shared_ptr<CaptureBufferPool> bufPool,
                                     PluginPtr& pluginPtr,
                                     PipeRequestPtr& pipeRequestPtr)
      -> PluginRequestPtr;

  static auto dump(RequestPtr& pipeRequestPtr,
                   NodeID_T nodeId,
                   TypeID_T typeId,
                   Direction dir,
                   const char* fileName) -> MBOOL;

  static auto dump(mcam::IImageBuffer* pImgBuf,
                   const char* fileName,
                   MINT64 uniqueKey) -> MBOOL;

  static auto dump(mcam::IImageBuffer* pImgBuf,
                   const char* fileName,
                   MINT32 reqNum,
                   MINT32 frameNum) -> MBOOL;

  static auto tryGetFeatureWarning(RequestPtr& pipeRequestPtr,
                                   MINT32& featureWarning) -> MBOOL;

  static auto getIsForceByPassFlow() -> MBOOL;

  static auto processNextCapture(const RequestPtr& pipeRequestPtr,
                                 MUINT32 timing) -> MVOID;

 private:
  static auto dump(mcam::IImageBuffer* pImgBuf,
                   const char* relatedFilePath,
                   const char* fileName) -> MBOOL;
};

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  Global Function Implementation.
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
auto toString(mcam::IImageBuffer* pImgBuf) -> std::string {
  std::ostringstream oss;
  oss << "[a:" << std::hex << std::showbase << pImgBuf << std::dec;
  oss << ", si:" << pImgBuf->getImgSize().w << "x" << pImgBuf->getImgSize().h
      << ", st:" << pImgBuf->getBufStridesInBytes(0);
  oss << std::hex << std::showbase << ", f:" << pImgBuf->getImgFormat()
      << ", va:" << reinterpret_cast<void*>(pImgBuf->getBufVA(0)) << "]";

  return oss.str();
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  DepthInterface Implementation.
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
auto DepthInterface::offer(DepthPlugin::Selection& sel) -> void {
  sel.mIBufferFull.addSupportFormat(eImgFmt_NV21)
      .addSupportFormat(eImgFmt_NV12)
      .addSupportFormat(eImgFmt_I422)
      .addSupportSize(NSPipelinePlugin::eImgSize_Full);

  sel.mIBufferFull2.addSupportFormat(eImgFmt_NV21)
      .addSupportFormat(eImgFmt_NV12)
      .addSupportFormat(eImgFmt_I422)
      .addSupportSize(NSPipelinePlugin::eImgSize_Full);

  sel.mIBufferResized.addSupportFormat(eImgFmt_NV21)
      .addSupportFormat(eImgFmt_NV12)
      .addSupportFormat(eImgFmt_I422)
      .addSupportSize(NSPipelinePlugin::eImgSize_Resized);

  sel.mIBufferResized2.addSupportFormat(eImgFmt_NV21)
      .addSupportFormat(eImgFmt_NV12)
      .addSupportFormat(eImgFmt_I422)
      .addSupportSize(NSPipelinePlugin::eImgSize_Resized);

  sel.mOBufferDepth.addSupportFormat(eImgFmt_Y8)
      .addSupportSize(NSPipelinePlugin::eImgSize_Specified);

  sel.mOBufferThumbnail.addSupportSize(NSPipelinePlugin::eImgSize_Arbitrary);

  return;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  DepthNodeUtility Implementation.
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
auto DepthNodeUtility::createPluginRequestPtr(
    NodeID_T nodeId,
    MINT32 sensorIndex,
    const vector<MINT>& inputFmts,
    std::shared_ptr<CaptureBufferPool> bufPool,
    PluginPtr& pluginPtr,
    PipeRequestPtr& pipeRequestPtr) -> PluginRequestPtr {
  NodeRequestPtr nodeRequestPtr = pipeRequestPtr->getNodeRequest(nodeId);
  //
  const BufferID_T mainBufId =
      nodeRequestPtr->mapBufferID(TID_MAN_FULL_YUV, INPUT);
  const BufferID_T subBufId =
      nodeRequestPtr->mapBufferID(TID_SUB_FULL_YUV, INPUT);
  const mcam::IImageBuffer* pMainImgBuf =
                                nodeRequestPtr->acquireBuffer(mainBufId);
  const mcam::IImageBuffer* pSubImgBuf =
                                nodeRequestPtr->acquireBuffer(subBufId);
  const MINT mainFmt = pMainImgBuf->getImgFormat();
  const MINT subFmt = pSubImgBuf->getImgFormat();
  PluginSmartBufferHandlePtr mainBufHadlePtr = nullptr;
  if (0) {
  // no need to convert fmt since depthImpl doesn't use them
  // if (mainFmt != subFmt) {
    if (std::find(inputFmts.begin(), inputFmts.end(), mainFmt) ==
        inputFmts.end()) {
      MY_LOGW(
          "cannot align the main and sub input buffer format, main:%s, sub%s",
          ImgFmt2Name(mainFmt), ImgFmt2Name(subFmt));
    }
    MY_LOGD("convert main input buffer format as sub, main:%s -> %s",
            ImgFmt2Name(mainFmt), ImgFmt2Name(subFmt));

    mainBufHadlePtr = PluginSmartBufferHandle::createInstance(
        "TID_MAN_FULL_YUV_CONVERTED", subFmt, sensorIndex, pMainImgBuf,
        bufPool);
    if (getIsDumpImage<NID_DEPTH>()) {
      pipeRequestPtr->dump(
          "DEPTH_IN_MAIN_WORKING_BUF", nodeId,
          mainBufHadlePtr->getSmartImageBuffer()->getBufPtr());
    }
    nodeRequestPtr->releaseBuffer(mainBufId);
  }
  //
  PluginRequestPtr ret = pluginPtr->createRequest();
  {
    // in/out buffer
    ret->mIBufferFull = (mainBufHadlePtr == nullptr)
                            ? PluginHelper::CreateBuffer(
                                  nodeRequestPtr, TID_MAN_FULL_YUV, INPUT)
                            : std::move(mainBufHadlePtr);
    ret->mIBufferFull2 =
        PluginHelper::CreateBuffer(nodeRequestPtr, TID_SUB_FULL_YUV, INPUT);
    ret->mIBufferResized =
        PluginHelper::CreateBuffer(nodeRequestPtr, TID_MAN_RSZ_YUV, INPUT);
    ret->mIBufferResized2 =
        PluginHelper::CreateBuffer(nodeRequestPtr, TID_SUB_RSZ_YUV, INPUT);
    ret->mOBufferDepth =
        PluginHelper::CreateBuffer(nodeRequestPtr, TID_MAN_DEPTH, OUTPUT);
    ret->mOBufferThumbnail =
        PluginHelper::CreateBuffer(nodeRequestPtr, TID_POSTVIEW, OUTPUT);
    // in/out metadata
    ret->mIMetadataHal =
        PluginHelper::CreateMetadata(nodeRequestPtr, MID_MAN_IN_HAL);
    ret->mIMetadataHal2 =
        PluginHelper::CreateMetadata(nodeRequestPtr, MID_SUB_IN_HAL);
    ret->mIMetadataApp =
        PluginHelper::CreateMetadata(nodeRequestPtr, MID_MAN_IN_APP);
    ret->mIMetadataDynamic =
        PluginHelper::CreateMetadata(nodeRequestPtr, MID_MAN_IN_P1_DYNAMIC);
    ret->mIMetadataDynamic2 =
        PluginHelper::CreateMetadata(nodeRequestPtr, MID_SUB_IN_P1_DYNAMIC);
    ret->mOMetadataApp =
        PluginHelper::CreateMetadata(nodeRequestPtr, MID_MAN_OUT_APP);
    ret->mOMetadataHal =
        PluginHelper::CreateMetadata(nodeRequestPtr, MID_MAN_OUT_HAL);
    // main sensorIndex
    ret->mSensorId = sensorIndex;
  }
  return ret;
}

auto DepthNodeUtility::dump(RequestPtr& pipeRequestPtr,
                            NodeID_T nodeId,
                            TypeID_T typeId,
                            Direction dir,
                            const char* fileName) -> MBOOL {
  MBOOL ret = MFALSE;
  NodeRequestPtr nodeRequestPtr = pipeRequestPtr->getNodeRequest(nodeId);
  const BufferID_T bufId = nodeRequestPtr->mapBufferID(typeId, dir);
  if (bufId != NULL_BUFFER) {
    const MINT32 reqNum = pipeRequestPtr->getRequestNo();
    const MINT32 frameNum = pipeRequestPtr->getFrameNo();
    std::shared_ptr<BufferHandle> bufferHandle =
        pipeRequestPtr->getBuffer(bufId);
    mcam::IImageBuffer* pImgBuf = bufferHandle->native();
    ret = dump(pImgBuf, fileName, reqNum, frameNum);
  }
  return ret;
}

auto DepthNodeUtility::dump(mcam::IImageBuffer* pImgBuf,
                            const char* fileName,
                            MINT32 reqNum,
                            MINT32 frameNum) -> MBOOL {
  std::ostringstream oss;
  oss << std::setfill('0') << std::setw(8) << reqNum << "_" << std::setw(8)
      << frameNum;

  return dump(pImgBuf, oss.str().c_str(), fileName);
}

auto DepthNodeUtility::dump(mcam::IImageBuffer* pImgBuf,
                            const char* fileName,
                            MINT64 uniqueKey) -> MBOOL {
  return dump(pImgBuf, (std::to_string(uniqueKey)).c_str(), fileName);
}

auto DepthNodeUtility::dump(mcam::IImageBuffer* pImgBuf,
                            const char* relatedFilePath,
                            const char* fileName) -> MBOOL {
  const MSize imgSize = pImgBuf->getImgSize();
  const size_t imgStrides = pImgBuf->getBufStridesInBytes(0);
  const MINT imgFmt = pImgBuf->getImgFormat();
  MY_LOGD(
      "dump image info, relatedFilePath:%s, fileName:%s, addr:%p, "
      "size:(%dx%d), fmt:%#09x, stride:%zu",
      relatedFilePath, fileName, pImgBuf, imgSize.w, imgSize.h, imgFmt,
      imgStrides);

  {
    // TODO(MTK): support image format for file extension
  }

  static const MINT32 writePermission = 0660;
  static const std::string directoryName = "/sdcard/vsdof/depthNode";
  if (relatedFilePath == nullptr)
    return MFALSE;
  std::string directoryPath;
  directoryPath += directoryName;
  directoryPath += "/";
  directoryPath += relatedFilePath;
  const MBOOL isSuccessCreateDirectory =
      NSCam::Utils::makePath(directoryPath.c_str(), writePermission);
  if (!isSuccessCreateDirectory) {
    MY_LOGW("failed to create directory, fullFilePath:%s",
            directoryPath.c_str());
    return MFALSE;
  }
  //
  std::string fullFilePath;
  fullFilePath += directoryPath;
  fullFilePath += "/";
  fullFilePath += fileName;
  fullFilePath += "_";
  fullFilePath += std::to_string(imgSize.w) + "x" + std::to_string(imgSize.h);
  fullFilePath += "_" + std::to_string(imgStrides) + "_";
  fullFilePath += ".yuv";
  pImgBuf->saveToFile(fullFilePath.c_str());
  MY_LOGD("save image file, fullFilePath:%s", fullFilePath.c_str());
  return MTRUE;
}

auto DepthNodeUtility::tryGetFeatureWarning(RequestPtr& pipeRequestPtr,
                                            MINT32& featureWarning) -> MBOOL {
  static const MINT32 defaultValue = 0;
  featureWarning = defaultValue;
  if (::NSCam::Utils::Properties::property_get_int32(
          "vendor.debug.camera.vsdof.disable.featurnWarning", 0) != 0) {
    MY_LOGD("force disable feature warning");
    return MTRUE;
  }
  //
  MINT32 featureWarningFromP1 = 0;
  {
    std::shared_ptr<MetadataHandle> inDynamicMetaPtr =
        pipeRequestPtr->getMetadata(MID_MAN_IN_P1_DYNAMIC);
    IMetadata* pInDynamicMeta =
        (inDynamicMetaPtr != nullptr) ? inDynamicMetaPtr->native() : nullptr;
    if (pInDynamicMeta == nullptr) {
      MY_LOGW(
          "failed to get featureWarning, in-dynamic metadata is not existing");
      return MFALSE;
    }

    IMetadata::IEntry entry =
        pInDynamicMeta->entryFor(MTK_STEREO_FEATURE_WARNING);
    if (entry.isEmpty()) {
      MY_LOGW(
          "failed to get metadata from in-dynamic, tag:%#09x(%s), and set as "
          "default value:%d",
          MTK_STEREO_FEATURE_WARNING, TO_STRING(MTK_STEREO_FEATURE_WARNING),
          defaultValue);
      return MFALSE;
    }
    featureWarningFromP1 = entry.itemAt(0, Type2Type<MINT32>());
  }
  featureWarning |= featureWarningFromP1;
  //
  MINT32 featureWarningFromApp = 0;
  {
    std::shared_ptr<MetadataHandle> inAppMetaPtr =
        pipeRequestPtr->getMetadata(MID_MAN_IN_APP);
    IMetadata* pInAppMeta =
        (inAppMetaPtr != nullptr) ? inAppMetaPtr->native() : nullptr;
    if (pInAppMeta == nullptr) {
      MY_LOGW("failed to get featureWarning, in-app metadata is not existing");
      return MFALSE;
    }

    IMetadata::IEntry entry =
        pInAppMeta->entryFor(MTK_VSDOF_FEATURE_CAPTURE_WARNING_MSG);
    if (entry.isEmpty()) {
      MY_LOGW(
          "failed to get metadata from in-app, tag:%#09x(%s), and set as "
          "default value:%d",
          MTK_VSDOF_FEATURE_CAPTURE_WARNING_MSG,
          TO_STRING(MTK_VSDOF_FEATURE_CAPTURE_WARNING_MSG), defaultValue);
      return MFALSE;
    }
    featureWarningFromApp = entry.itemAt(0, Type2Type<MINT32>());
  }
  MY_LOGD(
      "get featureWarning, featureWarningFromP1:%#09x, "
      "featureWarningFromApp:%#09x",
      featureWarningFromP1, featureWarningFromApp);
  featureWarning |= featureWarningFromApp;
  return MTRUE;
}

auto DepthNodeUtility::getIsForceByPassFlow() -> MBOOL {
  MUINT8 flowByPass = 0;
  flowByPass = ::NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.camera.depthnode.force.flowbypass", flowByPass);
  if (flowByPass != 0) {
    MY_LOGD("force flow bypass, val:%d", flowByPass);
    return MTRUE;
  }
  return MFALSE;
}

auto DepthNodeUtility::processNextCapture(const RequestPtr& pipeRequestPtr,
                                          MUINT32 timing) -> MVOID {
  const MBOOL isEnableNextCapture =
      (pipeRequestPtr->getParameter(PID_ENABLE_NEXT_CAPTURE) > 0);
  const MBOOL hasTiming = pipeRequestPtr->hasParameter(PID_THUMBNAIL_TIMING);
  if (!isEnableNextCapture || !hasTiming) {
    MY_LOGD(
        "failed to processor next capure, isEnableNextCapture:%d, hasTiming:%d",
        isEnableNextCapture, hasTiming);
    return;
  }

  if (pipeRequestPtr->getParameter(PID_THUMBNAIL_TIMING) == timing) {
    const MINT32 requestNo = pipeRequestPtr->getRequestNo();
    const MINT32 frameNo = pipeRequestPtr->getFrameNo();
    const MINT32 sensorId = pipeRequestPtr->getMainSensorIndex();
    if (pipeRequestPtr->mpCallback != nullptr) {
      MY_LOGD("Notify next capture, R/F/S Num: %d/%d/%d", requestNo, frameNo,
              sensorId);
      pipeRequestPtr->mpCallback->onContinue(pipeRequestPtr);
    } else {
      MY_LOGW("have no request callback instance!");
    }
  }
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  DepthNode Implementation.
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
DepthNode::DepthNode(NodeID_T nodeId,
                     const char* name,
                     MINT32 policy,
                     MINT32 priority)
    : CamNodeULogHandler(Utils::ULog::MOD_P2_CAPTURE_FPIPE),
      CaptureFeatureNode(nodeId, name, 0, policy, priority)
      // note: we have to use the only one callback object to advoid leak
      ,
      mRequestCallbackPtr(
          this,
          [](RequestCallback* ptr) { UNREFERENCED_PARAMETER(ptr); }),
      mForcePreprocess(0) {
  mForcePreprocess = ::NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.camera.depthnode.force.preprocess", mForcePreprocess);
  this->addWaitQueue(&mRequests);
  MY_LOGD("ctor:%p, forcePreprocess:%d", this, mForcePreprocess);
}

DepthNode::~DepthNode() {
  MY_LOGI("(%p) dtor", this);
}

MVOID
DepthNode::setBufferPool(const std::shared_ptr<CaptureBufferPool>& pool) {
  mpBufferPool = pool;
  MY_LOGD("set buffer pool, addr:%p", pool.get());
}

MBOOL
DepthNode::onData(DataID dataId, const RequestPtr& pRequest) {
  SCOPED_TRACER();

  MY_LOGD("request arrived, req#:%d, dataId:%d(%s)", pRequest->getRequestNo(),
          dataId, ID2Name(dataId));

  if (pRequest->isReadyFor(mNodeId)) {
    mRequests.enque(pRequest);
  } else {
    MY_LOGD(
        "not ready to enque, request is not satisfied, req#:%d, dataId:%d(%s)",
        pRequest->getRequestNo(), dataId, ID2Name(dataId));
  }
  return MTRUE;
}

MVOID
DepthNode::onFlush() {
  SCOPED_TRACER();
  CaptureFeatureNode::onFlush();

  MY_LOGD("extThreadDependency:%d, requestSize:%zu",
          this->getExtThreadDependency(), mRequests.size());
  RequestPtr pipeRequestPtr;
  while (mRequests.deque(pipeRequestPtr)) {
    // TODO(MTK): should we need dispatch the request?
    // dispatch(pipeRequestPtr);
  }
}

MBOOL
DepthNode::onInit() {
  SCOPED_TRACER();
  CaptureFeatureNode::onInit();
  MY_LOGI("(%p) uniqueKey:%d", this, mUsageHint.mPluginUniqueKey);

  mPluginPtr = Plugin::getInstance(mUsageHint.mPluginUniqueKey);

  auto& providers = mPluginPtr->getProviders();
  auto interface = mPluginPtr->getInterface();

  const MUINT64 supportedScenarioFeatures =
      mUsageHint.mSupportedScenarioFeatures;
  for (auto& provider : providers) {
    const Property& rProperty = provider->property();
    if (!(supportedScenarioFeatures & rProperty.mFeatures)) {
      MY_LOGD("not in supportedScenarioFeatures(%#012" PRIx64
              "), skip the provider, name:%s, feature:%#012" PRIx64,
              supportedScenarioFeatures, rProperty.mName, rProperty.mFeatures);
      continue;
    }

    FeatureID_T featureId = NULL_FEATURE;
    if (rProperty.mFeatures & NSPipelinePlugin::MTK_FEATURE_DEPTH) {
      featureId = FID_DEPTH;
    } else if (rProperty.mFeatures & NSPipelinePlugin::TP_FEATURE_DEPTH) {
      featureId = FID_DEPTH_3RD_PARTY;
    } else {
      MY_LOGW(
          "can't match the supported features, skip the provider, name:%s, "
          "feature:%#012" PRIx64,
          rProperty.mName, rProperty.mFeatures);
      continue;
    }

    SelectionPtr selectionPtr = mPluginPtr->createSelection();
    Selection& rSelection = *selectionPtr.get();
    interface->offer(rSelection);
    provider->negotiate(rSelection);
    //
    std::launch initPolicy = std::launch::deferred;
    if (rProperty.mInitPhase == NSPipelinePlugin::ePhase_OnPipeInit) {
      initPolicy = std::launch::async;
    }
    //
    auto getFmtStr = [](const std::vector<MINT>& fmts) -> std::string {
      std::string str;
      for (MINT fmt : fmts) {
        str += ImgFmt2Name(fmt);
        str += " ";
      }

      return std::move(str);
    };

    std::vector<MINT> mainFmt = rSelection.mIBufferFull.getFormats();
    std::vector<MINT> subFmt = rSelection.mIBufferFull2.getFormats();
    std::sort(mainFmt.begin(), mainFmt.end());
    std::sort(subFmt.begin(), subFmt.end());
    std::vector<MINT> intersectionFmts;
    std::set_intersection(mainFmt.begin(), mainFmt.end(), subFmt.begin(),
                          subFmt.end(), std::back_inserter(intersectionFmts));
    if (intersectionFmts.size() == 0) {
      MY_LOGW("no intersection of the input buffer format");
    } else {
      MY_LOGD("intersectionFmts:%s, inputFmts:%s, subFmts:%s",
              getFmtStr(intersectionFmts).c_str(), getFmtStr(mainFmt).c_str(),
              getFmtStr(subFmt).c_str());
    }
    //
    ProviderInfo providerInfo = {
        .mProviderPtr = provider,
        .mSelectionPtr = selectionPtr,
        .mSupportInputFmts = std::move(intersectionFmts),
        .mInitJob = std::async(initPolicy, [provider, initPolicy]() {
          const Property& rProperty = provider->property();
          AUTO_TIMER("init provider, name:%s, features:%#012" PRIx64
                     ", initPolicy:%d",
                     rProperty.mName, rProperty.mFeatures, initPolicy);
          provider->init();
        })};
    mProviderInfoTable.insert(
        FeaturePairItem(featureId, std::move(providerInfo)));
    MY_LOGD(
        "insert item table, featureId:%d(%s), name:%s, features:%#012" PRIx64
        ", initPhase:%d, initPolicy:%d",
        featureId, FeatID2Name(featureId), rProperty.mName, rProperty.mFeatures,
        rProperty.mInitPhase, static_cast<MINT32>(initPolicy));
  }
  return MTRUE;
}

MBOOL
DepthNode::onUninit() {
  SCOPED_TRACER();
  MY_LOGI("(%p) uniqueKey:%d", this, mUsageHint.mPluginUniqueKey);

  for (auto& pair : mProviderInfoTable) {
    const FeatureID_T featureId = pair.first;
    ProviderInfo& item = pair.second;
    // TODO(MTK): we need the supportScenarioFeatures to advoid init non-used
    // provider
    if (item.mInitJob.valid()) {
      const Property& rProperty = item.mProviderPtr->property();
      MY_LOGD(
          "wait for init job completion, featureId:%d(%s), name:%s, "
          "features:%#012" PRIx64 ", initPhase:%d",
          featureId, FeatID2Name(featureId), rProperty.mName,
          rProperty.mFeatures, rProperty.mInitPhase);
      item.mInitJob.get();
    }
    //
    auto& providerPtr = item.mProviderPtr;
    providerPtr = nullptr;
  }
  mProviderInfoTable.clear();

  return MTRUE;
}

MBOOL
DepthNode::onThreadStart() {
  return MTRUE;
}

MBOOL
DepthNode::onThreadStop() {
  return MTRUE;
}

MBOOL
DepthNode::onThreadLoop() {
  SCOPED_TRACER();
  if (!waitAllQueue()) {
    return MFALSE;
  }
  RequestPtr pipeRequestPtr;
  if (!mRequests.deque(pipeRequestPtr)) {
    MY_LOGE("failed to deque");
    return MFALSE;
  }
  if (pipeRequestPtr == nullptr) {
    MY_LOGE("pipeRequestPtr is nullptr");
    return MFALSE;
  }
  //
  if (pipeRequestPtr->isCancelled()) {
    MY_LOGD("Cancel, R/F/S Num: %d/%d/%d", pipeRequestPtr->getRequestNo(),
            pipeRequestPtr->getFrameNo(), pipeRequestPtr->getMainSensorIndex());
    dispatch(pipeRequestPtr);
    return MTRUE;
  }
  //
  const MINT32 reqNum = pipeRequestPtr->getRequestNo();
  //
  auto foundItem = mProviderInfoTable.end();
  MBOOL isFlowByPass = DepthNodeUtility::getIsForceByPassFlow();
  {
    if (!isFlowByPass) {
      MINT32 featureWarning = 0;
      DepthNodeUtility::tryGetFeatureWarning(pipeRequestPtr, featureWarning);
      if (featureWarning != 0) {
        MY_LOGD("feature warning occur, req#:%d, featureWarning:%d", reqNum,
                featureWarning);
        isFlowByPass = MTRUE;
      }
    }
    //
    if (!isFlowByPass) {
      auto item = mProviderInfoTable.begin();
      while (item != mProviderInfoTable.end()) {
        if (pipeRequestPtr->hasFeature(item->first)) {
          break;
        }
        ++item;
      }
      //
      if (item != mProviderInfoTable.end()) {
        foundItem = item;
      } else {
        MY_LOGD("failed to find provider, req#:%d", reqNum);
        isFlowByPass = MTRUE;
      }
    }
  }
  //
  if (isFlowByPass) {
    MY_LOGD("something happen and by pass flow, req#:%d", reqNum);
    dispatch(pipeRequestPtr);
  } else {
    const FeatureID_T featureId = foundItem->first;
    ProviderPtr& providerPtr = foundItem->second.mProviderPtr;
    const Property& rProperty = providerPtr->property();
    //
    InitJob& initJob = foundItem->second.mInitJob;
    if (initJob.valid()) {
      MY_LOGD(
          "wait for init job completion, req#:%d, featureId:%d(%s), name:%s, "
          "features:%#012" PRIx64 ", initPhase:%d",
          reqNum, featureId, FeatID2Name(featureId), rProperty.mName,
          rProperty.mFeatures, rProperty.mInitPhase);
      initJob.get();
    }
    //
    MY_LOGD(
        "execute provider, req#:%d, featureId:%d(%s), name:%s, "
        "features:%#012" PRIx64,
        reqNum, featureId, FeatID2Name(featureId), rProperty.mName,
        rProperty.mFeatures);
    //
    // providerPtr, pipeRequestPtr);
    process(providerPtr, pipeRequestPtr);
  }
  return MTRUE;
}

MVOID
DepthNode::process(ProviderPtr& providerPtr, RequestPtr& pipeRequestPtr) {
  const MINT32 reqNum = pipeRequestPtr->getRequestNo();
  const MINT32 frameNum = pipeRequestPtr->getFrameNo();
  const MINT32 sensorId = pipeRequestPtr->getMainSensorIndex();
  AUTO_PROFILER("process depth request, req#:%d, fram#:%d", reqNum, frameNum);
  //
  vector<MINT> inputFmts;
  auto item = mProviderInfoTable.begin();
  while (item != mProviderInfoTable.end()) {
    if (item->second.mProviderPtr.get() == providerPtr.get()) {
      inputFmts = item->second.mSupportInputFmts;
      break;
    }
    ++item;
  }
  //
  auto pluginRequestPtr = DepthNodeUtility::createPluginRequestPtr(
      getNodeID(), sensorId, inputFmts, mpBufferPool, mPluginPtr,
      pipeRequestPtr);
  {
    std::lock_guard<std::mutex> guard(mRequestPairLock);
    mRequestPairTable.insert(RequestPairItem(
        pluginRequestPtr.get(),
        {.mPipeRequest = pipeRequestPtr, .mPluginRequest = pluginRequestPtr}));
    // mark on-going-request start
    this->incExtThreadDependency();
    MY_LOGI(
        "(%p) insert requestPair into table, req#:%d, pluginRequest:%p, "
        "dependencyCount:%d",
        this, reqNum, pluginRequestPtr.get(), this->getExtThreadDependency());
  }
  //
  if (getIsDumpImage<NID_DEPTH>()) {
    pipeRequestPtr->dump("DEPTH_IN_TID_MAN_FULL_YUV", getNodeID(),
                         TID_MAN_FULL_YUV, INPUT);
    pipeRequestPtr->dump("DEPTH_IN_TID_SUB_FULL_YUV", getNodeID(),
                         TID_SUB_FULL_YUV, INPUT);
  }
  providerPtr->process(pluginRequestPtr, mRequestCallbackPtr);
}

MERROR
DepthNode::evaluate(NodeID_T nodeId, CaptureFeatureInferenceData& rInfer) {
  SCOPED_TRACER();

  UNREFERENCED_PARAMETER(nodeId);

  const MINT8 reqtIndex = rInfer.getRequestIndex();
  const MUINT8 reqCount = rInfer.getRequestCount();
  const MBOOL isMainFrame = rInfer.isMainFrame();

  MY_LOGD("evaluate info, reqIndex:%d, reqCount:%u, isMainFrame:%d", reqtIndex,
          reqCount, isMainFrame);

  if (!isMainFrame)
    return CAP_OK;

  auto& rSrcData = rInfer.getSharedSrcData();
  auto& rDstData = rInfer.getSharedDstData();
  auto& rFeatures = rInfer.getSharedFeatures();
  auto& rMetadatas = rInfer.getSharedMetadatas();

  MBOOL isEvaluated = MFALSE;
  MERROR status = CAP_OK;
  for (auto& item : mProviderInfoTable) {
    const FeatureID_T featureId = item.first;
    if (!rInfer.hasFeature(featureId)) {
      continue;
    } else if (isEvaluated) {
      MY_LOGE("duplicated feature:%d(%s)", featureId, FeatID2Name(featureId));
      continue;
    }

    const auto& fmts = item.second.mSupportInputFmts;
    auto setFormat = [&fmts](CaptureFeatureInferenceData::SrcData& data) {
      if (fmts.size() > 0)
        data.setFormat(fmts[0]);
    };

    const Selection& rSel = *(item.second.mSelectionPtr);
    MBOOL isOK = MTRUE;

    if (isOK && rSel.mIBufferFull.getRequired()) {
      const TypeID_T typeId = TID_MAN_FULL_YUV;
      const MBOOL hasType = rInfer.hasType(typeId);
      const MBOOL isValid = rSel.mIBufferFull.isValid();

      isOK = (isValid && hasType);
      if (isOK) {
        CaptureFeatureInferenceData::SrcData srcTemp;
        srcTemp.mTypeId = typeId;
        srcTemp.mSizeId = rSel.mIBufferFull.getSizes()[0];
        setFormat(srcTemp);
        srcTemp.addSupportFormats(rSel.mIBufferFull.getFormats());
        srcTemp.setAllFmtSupport(MTRUE);
        rSrcData.emplace_back(std::move(srcTemp));
      } else {
        MY_LOGW(
            "failed to add src, hasType:%d, typeId:%d(%s), featureId:%d(%s)",
            hasType, typeId, TypeID2Name(typeId), featureId,
            FeatID2Name(featureId));
      }
    }

    if (isOK && rSel.mIBufferFull2.getRequired()) {
      const TypeID_T typeId = TID_SUB_FULL_YUV;
      const MBOOL hasType = rInfer.hasType(typeId);
      const MBOOL isValid = rSel.mIBufferFull2.isValid();

      isOK = (isValid && hasType);
      if (isOK) {
        CaptureFeatureInferenceData::SrcData srcTemp;
        srcTemp.mTypeId = typeId;
        srcTemp.mSizeId = rSel.mIBufferFull2.getSizes()[0];
        setFormat(srcTemp);
        srcTemp.addSupportFormats(rSel.mIBufferFull2.getFormats());
        rSrcData.emplace_back(std::move(srcTemp));
      } else {
        MY_LOGW(
            "failed to add src, hasType:%d, typeId:%d(%s), featureId:%d(%s)",
            hasType, typeId, TypeID2Name(typeId), featureId,
            FeatID2Name(featureId));
      }
    }

    if (isOK && rSel.mIBufferResized.getRequired()) {
      const TypeID_T typeId = TID_MAN_RSZ_YUV;
      const MBOOL hasType = rInfer.hasType(typeId);
      const MBOOL isValid = rSel.mIBufferResized.isValid();

      isOK = (isValid && hasType);
      if (isOK) {
        CaptureFeatureInferenceData::SrcData srcTemp;
        srcTemp.mTypeId = typeId;
        srcTemp.mSizeId = rSel.mIBufferResized.getSizes()[0];
        srcTemp.addSupportFormats(rSel.mIBufferResized.getFormats());
        rSrcData.emplace_back(std::move(srcTemp));
      } else {
        MY_LOGW(
            "failed to add src, hasType:%d, typeId:%d(%s), featureId:%d(%s)",
            hasType, typeId, TypeID2Name(typeId), featureId,
            FeatID2Name(featureId));
      }
    }

    if (isOK && rSel.mIBufferResized2.getRequired()) {
      const TypeID_T typeId = TID_SUB_RSZ_YUV;
      const MBOOL hasType = rInfer.hasType(typeId);
      const MBOOL isValid = rSel.mIBufferResized2.isValid();

      isOK = (isValid && hasType);
      if (isOK) {
        CaptureFeatureInferenceData::SrcData srcTemp;
        srcTemp.mTypeId = typeId;
        srcTemp.mSizeId = rSel.mIBufferResized2.getSizes()[0];
        srcTemp.addSupportFormats(rSel.mIBufferResized2.getFormats());
        rSrcData.emplace_back(std::move(srcTemp));
      } else {
        MY_LOGW(
            "failed to add src, hasType:%d, typeId:%d(%s), featureId:%d(%s)",
            hasType, typeId, TypeID2Name(typeId), featureId,
            FeatID2Name(featureId));
      }
    }

    const Property& rProperty = item.second.mProviderPtr->property();
    if (rProperty.mFaceData == NSPipelinePlugin::eFD_Current) {
      CaptureFeatureInferenceData::SrcData srcTemp;
      srcTemp.mTypeId = TID_MAN_FD;
      srcTemp.mSizeId = NULL_SIZE;
      rInfer.markFaceData(NSPipelinePlugin::eFD_Current);
      rSrcData.emplace_back(std::move(srcTemp));
    } else if (rProperty.mFaceData == NSPipelinePlugin::eFD_Cache) {
      rInfer.markFaceData(NSPipelinePlugin::eFD_Cache);
    } else if (rProperty.mFaceData == NSPipelinePlugin::eFD_None) {
      rInfer.markFaceData(NSPipelinePlugin::eFD_None);
    } else {
      MY_LOGW("unknow faceDateType:%s",
              rInfer.mFaceDateType.to_string().c_str());
    }
    //
    if (isOK && rSel.mOBufferDepth.getRequired()) {
      const TypeID_T typeId = TID_MAN_DEPTH;
      isOK = rSel.mOBufferDepth.isValid();

      if (isOK) {
        CaptureFeatureInferenceData::DstData dstTemp;
        dstTemp.mTypeId = typeId;
        dstTemp.mSizeId = rSel.mOBufferDepth.getSizes()[0];
        dstTemp.mSize = rSel.mOBufferDepth.getSpecifiedSize();
        dstTemp.addSupportFormats(rSel.mOBufferDepth.getFormats());
        rDstData.emplace_back(std::move(dstTemp));
      } else {
        MY_LOGW("failed to add dst, typeId:%d(%s), featureId:%d(%s)", typeId,
                TypeID2Name(typeId), featureId, FeatID2Name(featureId));
      }
    }
    //
    if (isOK) {
      rInfer.markThumbnailTiming(rProperty.mThumbnailTiming);
    }
    //
    if (isOK && rSel.mOBufferThumbnail.getRequired()) {
      CaptureFeatureInferenceData::DstData dstTemp;
      dstTemp.mTypeId = TID_POSTVIEW;
      rDstData.emplace_back(std::move(dstTemp));
    }
    //
    if (isOK) {
      if (rSel.mIMetadataDynamic.getRequired())
        rMetadatas.push_back(MID_MAN_IN_P1_DYNAMIC);
      if (rSel.mIMetadataApp.getRequired())
        rMetadatas.push_back(MID_MAN_IN_APP);
      if (rSel.mIMetadataHal.getRequired())
        rMetadatas.push_back(MID_MAN_IN_HAL);
      if (rSel.mOMetadataApp.getRequired())
        rMetadatas.push_back(MID_MAN_OUT_APP);
      if (rSel.mOMetadataHal.getRequired())
        rMetadatas.push_back(MID_MAN_OUT_HAL);
      if (rSel.mIMetadataDynamic2.getRequired())
        rMetadatas.push_back(MID_SUB_IN_P1_DYNAMIC);
      if (rSel.mIMetadataHal2.getRequired())
        rMetadatas.push_back(MID_SUB_IN_HAL);
    }

    if (isOK) {
      isEvaluated = MTRUE;
      rFeatures.push_back(featureId);
      if (!rInfer.addNodeIO(NID_DEPTH, rSrcData, rDstData, rMetadatas,
                            rFeatures)) {
        status = CAP_BAD_VALUE;
        break;
      } else {
        MY_LOGD("add feature, featureId:%d(%s)", featureId,
                FeatID2Name(featureId));
      }
    }
  }
  return status;
}

MVOID
DepthNode::dispatch(const RequestPtr& pRequest, NodeID_T nodeId) {
  UNREFERENCED_PARAMETER(nodeId);

  DepthNodeUtility::processNextCapture(pRequest,
                                       NSPipelinePlugin::eTiming_Depth);
  //
  pRequest->decNodeReference(getNodeID());
  CaptureFeatureNode::dispatch(pRequest);
}

void DepthNode::onAborted(PluginRequestPtr pluginRequestPtr) {
  MY_LOGD("aborted requestAddr:%p", pluginRequestPtr.get());
}

void DepthNode::onCompleted(PluginRequestPtr pluginRequestPtr, bool status) {
  MY_LOGD("completed pluginRequest, addr:%p, status:%s", pluginRequestPtr.get(),
          (status ? "OK" : "FAILED"));

  const auto key = pluginRequestPtr.get();
  RequestPtr pipeRequestPtr = nullptr;
  {
    std::lock_guard<std::mutex> guard(mRequestPairLock);

    auto foundItem = mRequestPairTable.find(key);
    if (foundItem != mRequestPairTable.end()) {
      pipeRequestPtr = foundItem->second.mPipeRequest;
      mRequestPairTable.erase(foundItem);
      MY_LOGI(
          "(%p) remove requestPair from table, req#:%d, pluginRequest:%p, "
          "RequestPairTableCount:%zu",
          this, pipeRequestPtr->getRequestNo(), pluginRequestPtr.get(),
          mRequestPairTable.size());
    }
    *pluginRequestPtr = Plugin::Request();
  }
  if (pipeRequestPtr == nullptr) {
    MY_LOGE("failed to find pipeRequest from pluginRequest, addr:%p", key);
    return;
  }
  //
  if (getIsDumpImage<NID_DEPTH>()) {
    pipeRequestPtr->dump("DEPTH_OUT_TID_MAN_DEPTH", getNodeID(), TID_MAN_DEPTH,
                         OUTPUT);
  }
  //
  dispatch(pipeRequestPtr);
  //
  this->decExtThreadDependency();
  MY_LOGD("finish request, req#:%d, dependence:%d",
          pipeRequestPtr->getRequestNo(), this->getExtThreadDependency());
}

void DepthNode::onNextCapture(PluginRequestPtr pluginRequestPtr) {
  MY_LOGD("no support next capture, requestAddr:%p", pluginRequestPtr.get());
}

}  // namespace NSCapture
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam
