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

#include "featurePipe/streaming/DepthPostNode.h"

#include <algorithm>
#include <memory>
#include <vector>

#include "p2g/wrapper/WMRUtil.h"
#include "P2Group.h"
#include "mtkcam-core/hw/imgstream/ImgWpeDef.h"
#include "mtkcam-interfaces/include/mtkcam-interfaces/utils/TuningUtils/CommonRule.h"

#define PIPE_CLASS_TAG "DepthPostNode"
#define PIPE_TRACE TRACE_DEPTH_POST_NODE
#define BUFFER_POOL_SIZE 2
#define EIS_WARPMAP_WIDTH 31
#define EIS_WARPMAP_HEIGHT 18
#include "fpipe/PipeLog.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_STREAMING_DEPTH_POST);

#define DRV_USR_NAME ::EIGHTCC((mGroupID == GID_A) ? "DPost_A" : "DPost_B")

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {

DepthPostNode::DepthPostNode(const char* name, GID gid)
    : CamNodeULogHandler(Utils::ULog::MOD_STREAMING_DEPTH_POST),
      StreamingFeatureNode(name),
      mScenario(gid == GID_A ? StereoHAL::eSTEREO_SCENARIO_PREVIEW
                                : StereoHAL::eSTEREO_SCENARIO_RECORD) {
  TRACE_FUNC_ENTER();
  this->addResQueue(&mDepthDatas);
  this->addResQueue(&mWarpDatas);
  initGroup(gid);
  TRACE_FUNC_EXIT();
}

DepthPostNode::~DepthPostNode() {
  TRACE_FUNC_ENTER();
  TRACE_FUNC_EXIT();
}

MBOOL DepthPostNode::onData(DataID id, const DepthImgData& data) {
  TRACE_FUNC_ENTER();
  TRACE_FUNC("Frame %lu: %s arrived", data.mRequest->mRequestNo, ID2Name(id));
  MBOOL ret = MFALSE;
  if (id == ID_DEPTH_TO_DEPTHPOST) {
    mDepthDatas.enque(data);
    ret = MTRUE;
  }
  TRACE_FUNC_EXIT();
  return ret;
}

MBOOL DepthPostNode::onData(DataID id, const WarpData& data) {
  TRACE_FUNC_ENTER();
  TRACE_FUNC("Frame %lu: %s arrived", data.mRequest->mRequestNo, ID2Name(id));
  MBOOL ret = MFALSE;
  if (id == ID_EIS_TO_DEPTHPOST_A || id == ID_EIS_TO_DEPTHPOST_B) {
    mWarpDatas.enque(data);
    ret = MTRUE;
  }
  TRACE_FUNC_EXIT();
  return ret;
}

MBOOL DepthPostNode::onInit() {
  P2_CAM_TRACE_BEGIN(TRACE_DEFAULT, "DepthPost:onInit");
  TRACE_FUNC_ENTER();
  StreamingFeatureNode::onInit();
  initImgStream();
  //
  mDumpImgBuf = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.inline.depthpost.dump.ndd", 0);
  mDumpBufSize = NSCam::Utils::Properties::property_get_int32(
      "vendor.dualfeature.dump.size", 0);
  mDumpStartIdx = NSCam::Utils::Properties::property_get_int32(
      "vendor.dualfeature.dump.start", 0);
  // config buffer size
  mWarpGridSize = MSize(EIS_WARPMAP_WIDTH, EIS_WARPMAP_HEIGHT);
  auto pProvider = IStereoSizeProvider::getInstance();
  if (mPipeUsage.supportBokeh()) {
    mDepthImgSize = pProvider->getBufferSize(E_DMBG, mScenario);
  } else {
    if (StereoSettingProvider::getDepthmapRefineLevel() ==
        E_DEPTHMAP_REFINE_AI_DEPTH) {
      mDepthImgSize =
          pProvider->getBufferSize(E_VAIDEPTH_DEPTHMAP, mScenario);
    } else {
      mDepthImgSize =
          pProvider->getBufferSize(E_DEPTH_MAP, mScenario);
    }
  }
  TRACE_FUNC_EXIT();
  P2_CAM_TRACE_END(TRACE_DEFAULT);
  return MTRUE;
}

MBOOL DepthPostNode::onUninit() {
  TRACE_FUNC_ENTER();
  uninitImgStream();
  TRACE_FUNC_EXIT();
  return MTRUE;
}

MBOOL DepthPostNode::onThreadStart() {
  TRACE_FUNC_ENTER();
  prepareBufferPool();
  TRACE_FUNC_EXIT();
  return MTRUE;
}

MBOOL DepthPostNode::onThreadStop() {
  TRACE_FUNC_ENTER();
  FatImageBufferPool::destroy(mEisWMapPool);
  FatImageBufferPool::destroy(mEisDepthImgPool);
  TRACE_FUNC_EXIT();
  return MTRUE;
}

MBOOL DepthPostNode::onThreadLoop() {
  TRACE_FUNC_ENTER();
  DepthImgData depthData;
  WarpData warpData;

  if (!waitAllQueue()) {
    TRACE_FUNC("Wait all queue exit");
    return MFALSE;
  }
  if (!mDepthDatas.deque(depthData)) {
    MY_LOGE("Depth Data deque out of sync");
    return MFALSE;
  }
  if (mWarpDatas.deque(warpData)) {
    MY_LOGE("Eis Data deque out of sync");
    return MFALSE;
  }
  if (depthData.mRequest != warpData.mRequest) {
    MY_LOGE("Request out of sync");
    return MFALSE;
  }
  //
  RequestPtr request = depthData.mRequest;
  P2_CAM_TRACE_REQ(TRACE_DEFAULT, request);
  markNodeEnter(request);
  request->mTimer.startDepthPost();
  //
  ImgBuffer warpMap = handleEISWMap(depthData, warpData);
  processInlineEISDepth(depthData, request, warpMap);
  //
  request->mTimer.stopDepthPost();
  markNodeExit(request);
  TRACE_FUNC_EXIT();
  return MTRUE;
}

MVOID DepthPostNode::initImgStream() {
  P2_CAM_TRACE_CALL(TRACE_DEFAULT);
  TRACE_FUNC_ENTER();
  MY_LOGI("+");
  mImgStream = NSImgStream::IImgStream::createInstance(DRV_USR_NAME);
  NSImgStream::ImgInitParam initParam;
  MSize streamingSize = mPipeUsage.getStreamingSize(mGroupID);
  initParam.mMaxFps = mPipeUsage.getReqFPS();
  initParam.mMaxInOutWidth = mDepthImgSize.w;
  initParam.mMaxInOutHeight = mDepthImgSize.h;
  initParam.mPriority = mGroupID == GID_A
                          ? NSImgStream::IMG_PRIORITY_PREVIEW
                          : NSImgStream::IMG_PRIORITY_RECORD;
  mImgStream->init(initParam);
  MY_LOGI("-");
  TRACE_FUNC_EXIT();
}

MVOID DepthPostNode::uninitImgStream() {
  P2_CAM_TRACE_CALL(TRACE_DEFAULT);
  TRACE_FUNC_ENTER();
  if (mImgStream) {
    mImgStream->uninit();
    mImgStream = NULL;
  }
  TRACE_FUNC_EXIT();
}

MVOID DepthPostNode::prepareBufferPool() {
  MY_LOGD("EIS Warp Matrix = Grid W(%d), H(%d)", mWarpGridSize.w,
          mWarpGridSize.h);
  mEisWMapPool = FatImageBufferPool::create(
      BUFFER_CLIENT_NAME, "eis_wmappool", mWarpGridSize, eImgFmt_WARP_2PLANE,
      FatImageBufferPool::USAGE_HW_AND_SW);
  mEisWMapPool->allocate(BUFFER_POOL_SIZE);
  MY_LOGD("%s allocate %d warpmaps", STR_ALLOCATE, BUFFER_POOL_SIZE);
  //
  mEisDepthImgPool = FatImageBufferPool::create(
      BUFFER_CLIENT_NAME, "eis_depthimgpool", mDepthImgSize, eImgFmt_Y8,
      FatImageBufferPool::USAGE_HW_AND_SW);
  mEisDepthImgPool->allocate(BUFFER_POOL_SIZE);
  MY_LOGD("%s allocate %d depth", STR_ALLOCATE, BUFFER_POOL_SIZE);
}

ImgBuffer DepthPostNode::handleEISWMap(const DepthImgData& depthData,
                                       const WarpData& warpData) {
  RequestPtr request = depthData.mRequest;
  MUINT32 reqID = request->mRequestNo;
  IMetadata* pInHalMeta = getInHalMeta(request);
  // warp data
  ImgBuffer eisWMap = warpData.mData.mWarpImgF0.mBuffer;
  MSize inputSize = warpData.mData.mWarpImgF0.mInputSize.toMSize();
  MSize cropSize = warpData.mData.mWarpImgF0.mInputCrop.s.toMSize();
  // depth data
  ImgBuffer resizeEisWmap = mEisWMapPool->requestIIBuffer();
  MSize outputSize;
  if (mPipeUsage.supportDPE()) {  // blurmap
    outputSize = depthData.mData.mDMBGImg->getImgSize();
  } else {  // depthmap
    outputSize = depthData.mData.mDepthMapImg->getImgSize();
  }
  CAM_ULOGMD("reqID=%lu dstSize:%dx%d, srcSize:%dx%d, srcWarpoutSize:%dx%d"
             " dstWMap:%dx%d, srcWMap:%dx%d",
             reqID, outputSize.w, outputSize.h, inputSize.w, inputSize.h,
             cropSize.w, cropSize.h,
             resizeEisWmap->getImgSize().w, resizeEisWmap->getImgSize().h,
             eisWMap->getImgSize().w, eisWMap->getImgSize().h);
  //
  P2G::WMRData wmrData(outputSize,  // dstSize
                       inputSize,   // srcSize
                       cropSize,    // srcWarpoutSize
                       resizeEisWmap->getBufPtr(),  // dstWMap
                       eisWMap->getBufPtr());       // srcWMap
  if (!P2G::WMRUtil::shrinkWarpmap(wmrData)) {
    MY_LOGE("shrink Eis WMap failed");
  }
  // dump warpmap
  if (mDumpImgBuf && checkDumpIndex(warpData.mRequest->mRequestNo)) {
    constexpr auto kWPE_MAP_RZ_X_IN = TuningUtils::eModule::kWPE_MAP_RZ_X_IN;
    constexpr auto kWPE_MAP_RZ_X_OUT = TuningUtils::eModule::kWPE_MAP_RZ_X_OUT;
    constexpr auto kMAIN = TuningUtils::eSensorId::kMAIN;
    int stage = mGroupID == GID_A
                  ? NSIspTuning::EStage_WPE_MAP_RZ_BLUR_PV
                  : NSIspTuning::EStage_WPE_MAP_RZ_BLUR_VR;
    auto pWmap = eisWMap->getBufPtr();
    auto pRzWmap = resizeEisWmap->getBufPtr();
    // warpmap
    dumpNDD(kWPE_MAP_RZ_X_IN, kMAIN, stage, pWmap, pInHalMeta);
    // resized warpmap
    dumpNDD(kWPE_MAP_RZ_X_OUT, kMAIN, stage, pRzWmap, pInHalMeta);
  }

  return resizeEisWmap;
}

MBOOL DepthPostNode::processInlineEISDepth(const DepthImgData& data,
                                           const RequestPtr& request,
                                           const ImgBuffer& warpMap) {
  EnqueData enqueData{
      .mRequest = request,
      .mDepthOut = data.mData,
  };
  MBOOL bRet = true;
  // assign input from DepthNode
  ImgBuffer inputImage = mPipeUsage.supportBokeh()
                             ? enqueData.mDepthOut.mDMBGImg
                             : enqueData.mDepthOut.mDepthMapImg;
  // assign output from pool
  ImgBuffer outputImage = mEisDepthImgPool->requestIIBuffer();
  if (mPipeUsage.supportBokeh())
    enqueData.mDepthOut.mDMBGImg = outputImage;
  else
    enqueData.mDepthOut.mDepthMapImg = outputImage;
  //
  NSImgStream::ImgParams enqueParam;
  enqueParam.mvFrameParams.emplace_back(FrameParams());
  enqueParam.mpCookie = reinterpret_cast<void*>(&enqueData);
  // Create and config FrameParam
  FrameParams& framePa = enqueParam.mvFrameParams.back();
  framePa.mScenPath = NSImgStream::IMG_SCENARIO_BOKEH;
  IMetadata* pMeta_InHal =  request->getHalMeta(request->mMasterID);
  NSCam::TuningUtils::FILE_DUMP_NAMING_HINT dumpHint;
  extract(&dumpHint, pMeta_InHal);
  framePa.mDumpHint = dumpHint;
  framePa.mNeedDump = 0;
  // input port
  PortInfo input;
  input.mPortIdx = NSImgStream::IMG_PORT_WPE_WPEI;
  input.mBuffer = inputImage->getBufPtr();
  framePa.mvIn.emplace_back(input);
  PortInfo input_wmap;
  input_wmap.mPortIdx = NSImgStream::IMG_PORT_WPE_VECI;
  input_wmap.mBuffer = warpMap->getBufPtr();
  framePa.mvIn.emplace_back(input_wmap);
  // output port
  PortInfo output;
  output.mPortIdx = NSImgStream::IMG_PORT_WPE_WPEO;
  output.mBuffer = outputImage->getBufPtr();
  framePa.mvIn.emplace_back(output);
  // WPEInfo
  NSImgStream::WPEInfo wpeInfo;
  wpeInfo.wpe_mode = NSImgStream::EWPE_MODE_WPEO;
  wpeInfo.tbl_sel_v = NSImgStream::PSP_TABLE_DEFAULT;
  wpeInfo.tbl_sel_h = NSImgStream::PSP_TABLE_DEFAULT;
  wpeInfo.vgen_out.x_start_point = 0;
  wpeInfo.vgen_out.y_start_point = 0;
  wpeInfo.vgen_out.x_end_point = inputImage->getImgSize().w - 1;
  wpeInfo.vgen_out.y_end_point = inputImage->getImgSize().h - 1;
  ImgExtraParam extraParam;
  extraParam.mID = NSImgStream::IMG_EXTRA_PARAM_ID_WPE_INFO;
  extraParam.mData.mWPEInfo = wpeInfo;
  framePa.mvExtraParam.emplace_back(extraParam);
  // enque WPE
  enqueFeatureStream(enqueParam, enqueData);
  return MTRUE;
}

MVOID DepthPostNode::enqueFeatureStream(const NSImgStream::ImgParams& params,
                                        const EnqueData& data) {
  TRACE_FUNC_ENTER();
  MY_S_LOGDC(data.mRequest->mLog, "sensor(%d) Frame %d enque start",
            mSensorIndex, data.mRequest->mRequestNo);
  data.setWatchDog(makeWatchDog(data.mRequest, DISPATCH_KEY_WPE));
  data.mRequest->mTimer.startEnqueDepthPost();
  // this->incExtThreadDependency();
  this->enqueImgStreamBase(mImgStream, params, data);
  TRACE_FUNC_EXIT();
}

MVOID DepthPostNode::onImgStreamBaseCB(const NSImgStream::ImgParams& params,
                                       const EnqueData& data) {
  // This function is not thread safe,
  // avoid accessing P2ANode class members
  TRACE_FUNC_ENTER();
  data.setWatchDog(nullptr);
  MBOOL dequeSuccess = MTRUE;
  RequestPtr request = data.mRequest;

  CAM_ULOGM_ASSERT(request, "missing callback data");

  request->mTimer.stopEnqueDepthPost();
  MY_S_LOGDC(data.mRequest->mLog,
            "sensor(%d) Frame %d enque done in %d ms, result = %d",
            mSensorIndex, request->mRequestNo,
            request->mTimer.getElapsedEnqueDepthPost(), dequeSuccess);
  CAM_ULOGM_ASSERT(dequeSuccess, "Frame %d enque result failed",
                   request->mRequestNo);
  // handle dump
  handleDump(data, params);

  handleResultData(request, data);

  // this->decExtThreadDependency();
  TRACE_FUNC_EXIT();
}

MVOID DepthPostNode::handleResultData(const RequestPtr& request,
                                      const EnqueData& data) {
  // This function is not thread safe,
  // because it is called by onDIPParamsCB,
  // avoid accessing DepthPostNode class members
  TRACE_FUNC_ENTER();
  markNodeExit(request);

  if (mPipeUsage.supportBokeh()) {
    handleData(ID_DEPTHPOST_TO_BOKEH, DepthImgData(data.mDepthOut, request));
  } else if (mPipeUsage.supportTPI(TPIOEntry::YUV)) {  // ex:Face Beauty
    handleData(ID_DEPTHPOST_TO_VENDOR, DepthImgData(data.mDepthOut, request));
  }

  request->mTimer.stopDepthPost(mTimerIndex);
  TRACE_FUNC_EXIT();
}

MVOID DepthPostNode::handleDump(const EnqueData& data,
                                const NSImgStream::ImgParams& params) {
  TRACE_FUNC_ENTER();
  if (!params.mvFrameParams.size()) {
    CAM_ULOGME("mvFrameParams.size == 0, something wrong");
    return;
  }
  //
  RequestPtr request = data.mRequest;
  MUINT32 reqID = request->mRequestNo;
  IMetadata* pInHalMeta = getInHalMeta(request);
  const auto& frame = params.mvFrameParams.front();
  if (mDumpImgBuf && checkDumpIndex(reqID)) {
    CAM_ULOGMD("Dump image(%lu) +", reqID);
    mcam::IImageBuffer* pRszEisWmap = nullptr;
    mcam::IImageBuffer* pDMBG = nullptr;
    mcam::IImageBuffer* pEisDMBG = nullptr;

    findInputBuffer(frame, NSImgStream::IMG_PORT_WPE_WPEI, pDMBG);
    findInputBuffer(frame, NSImgStream::IMG_PORT_WPE_VECI, pRszEisWmap);
    findOutputBuffer(frame, NSImgStream::IMG_PORT_WPE_WPEO, pEisDMBG);

    // TODO(MTK): stage is undefined
    constexpr auto kWPECI = TuningUtils::eModule::kWPECI;
    constexpr auto kWPEC_MAP_X = TuningUtils::eModule::kWPEC_MAP_X;
    constexpr auto kWPECO = TuningUtils::eModule::kWPECO;
    constexpr auto kMAIN = TuningUtils::eSensorId::kMAIN;
    int stage = mGroupID == GID_A
                  ? NSIspTuning::EStage_WPE_MAP_RZ_BLUR_PV
                  : NSIspTuning::EStage_WPE_MAP_RZ_BLUR_VR;
    // blurmap
    dumpNDD(kWPECI, kMAIN, stage, pDMBG, pInHalMeta);
    // resized warpmap
    dumpNDD(kWPEC_MAP_X, kMAIN, stage, pRszEisWmap, pInHalMeta);
    // eis blurmap
    dumpNDD(kWPECO, kMAIN, stage, pEisDMBG, pInHalMeta);
    CAM_ULOGMD("Dump image(%lu) -", reqID);
  }
  TRACE_FUNC_EXIT();
}

MBOOL DepthPostNode::checkDumpIndex(MUINT32 index) {
  return index >= mDumpStartIdx && index < mDumpStartIdx + mDumpBufSize;
}

MVOID DepthPostNode::dumpNDD(TuningUtils::eModule module,
                             TuningUtils::eSensorId sensorId,
                             int stage,
                             mcam::IImageBuffer* pImgBuf,
                             IMetadata* pInHalMeta) {
  CAM_ULOGMD("[%s], +", __FUNCTION__);
  TuningUtils::INdd* pNdd = TuningUtils::INdd::getInstance();
  if (pNdd != nullptr && pImgBuf != nullptr && pInHalMeta != nullptr) {
    TuningUtils::NddData data;
    TuningUtils::eCategory category = TuningUtils::eCategory::kSTREAMING;
    pNdd->query_ndd_info(*pInHalMeta, category, data);
    data.stage = stage;
    data.sensorId = sensorId;
    NDD_DUMP(TuningUtils::eCategory::kSTREAMING, module, data, pImgBuf);
    CAM_ULOGMD("NddDump success, Module(%d) SensorId(%d) Stage(%d) BufPtr(%p)",
               module, sensorId, stage, static_cast<void*>(pImgBuf));
  } else {
    CAM_ULOGMW("dumpNDD failed, NddPtr(%p), BufPtr(%p), HalMetaPtr(%p)",
                static_cast<void*>(pNdd),
                static_cast<void*>(pImgBuf),
                static_cast<void*>(pInHalMeta));
  }
  CAM_ULOGMD("[%s], -", __FUNCTION__);
}

IMetadata* DepthPostNode::getInHalMeta(const RequestPtr& request) {
  return request->getHalMeta(request->mMasterID);
}

MVOID DepthPostNode::findInputBuffer(const NSImgStream::FrameParams& frame,
                                     const NSImgStream::IMG_PORT& id,
                                     IImageBuffer*& buf) {
  for (const auto& portInfo : frame.mvIn) {
    if (portInfo.mPortIdx == id) {
      buf = portInfo.mBuffer.get();
      return;
    }
  }
  CAM_ULOGME("Cannot find input portInfo, something wrong");
}

MVOID DepthPostNode::findOutputBuffer(const NSImgStream::FrameParams& frame,
                                      const NSImgStream::IMG_PORT& id,
                                      IImageBuffer*& buf) {
  for (const auto& portInfo : frame.mvOut) {
    if (portInfo.mPortIdx == id) {
      buf = portInfo.mBuffer.get();
      return;
    }
  }
  CAM_ULOGME("Cannot find output portInfo, something wrong");
}

}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam
