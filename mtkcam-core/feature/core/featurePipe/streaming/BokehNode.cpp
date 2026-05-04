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

#include "featurePipe/streaming/BokehNode.h"

#include <algorithm>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "isp_tuning/isp_tuning.h"

#include "mtkcam-interfaces/feature/stereo/hal/StereoArea.h"
#include "mtkcam-interfaces/feature/stereo/hal/stereo_size_provider.h"
#include "mtkcam-interfaces/isphal/IHalISPAdapter.h"
#include "mtkcam-interfaces/utils/metadata/IMetadata.h"
#include "mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h"
#include "mtkcam-interfaces/include/mtkcam-interfaces/utils/TuningUtils/CommonRule.h"
#include "mtkcam-interfaces/utils/odt/IOnDeviceTuning.h"
#include "mtkcam-interfaces/utils/debug/Properties.h"
#include "mtkcam-core/feature/vsdof/providers/tuning_provider/stereo_tuning_provider.h"

#define PIPE_CLASS_TAG "BokehNode"
#define PIPE_TRACE TRACE_SFP_BOKEH_NODE
#include "featurePipe/core/include/PipeLog.h"

#define DRV_USR_NAME ::EIGHTCC((mGroupID == GID_A) ? "BOKEH-A" : "BOKEH-B")
#define PIPE_LOG_TAG "BokehNode"

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {

CAM_ULOG_DECLARE_MODULE_ID(MOD_STREAMING_BOKEH);

#define ULOGMD_IF(cond, ...)   \
  do {                         \
    if ((cond)) {              \
      MY_LOGD(__VA_ARGS__);    \
    }                          \
  } while (0)

// ImgStream
using NSCam::NSImgStream::ExtraParamStruct;
using NSCam::NSImgStream::FrameParams;
using NSCam::NSImgStream::IImgStream;
using NSCam::NSImgStream::ImgExtraParam;
using NSCam::NSImgStream::ImgInitParam;
using NSCam::NSImgStream::ImgParams;
using NSCam::NSImgStream::PortInfo;
using NSCam::NSImgStream::PQPortInfo;
using NSCam::NSImgStream::SRZInfo;

// Tuning
using TuningUtils::eModule;
using TuningUtils::eSensorId;

template <typename T>
inline MVOID trySetMetadata(IMetadata* pMetadata,
                            MUINT32 const tag,
                            T const& val) {
  if (pMetadata == nullptr) {
    MY_LOGW("pMetadata == nullptr");
    return;
  }
  //
  IMetadata::IEntry entry(tag);
  entry.push_back(val, Type2Type<T>());
  pMetadata->update(tag, entry);
}

template <typename T>
inline MBOOL tryGetMetadata(IMetadata* pMetadata, MUINT32 const tag, T& rVal) {
  if (pMetadata == nullptr) {
    MY_LOGW("pMetadata == nullptr");
    return MFALSE;
  }
  //
  IMetadata::IEntry entry = pMetadata->entryFor(tag);
  if (!entry.isEmpty()) {
    rVal = entry.itemAt(0, Type2Type<T>());
    return MTRUE;
  }
  return MFALSE;
}

template <typename T>
inline MVOID updateEntry(IMetadata* pMetadata,
                         MUINT32 const tag,
                         T const& val) {
  if (pMetadata == nullptr) {
    MY_LOGW("pMetadata == nullptr");
    return;
  }

  IMetadata::IEntry entry(tag);
  entry.push_back(val, Type2Type<T>());
  pMetadata->update(tag, entry);
}

// Bokeh Preview Ndd Dump
BokehDumpData Bokeh_DumpData_PV[] = {
    {BID_BOKEH_IN_CLEAN_YUV, eModule::kIMGI_D1, eSensorId::kMAIN,
     NSIspTuning::EStage_P2_BOK_PV, true},
    {BID_BOKEH_IN_DMBG, eModule::kDMGI, eSensorId::kMAIN,
     NSIspTuning::EStage_P2_BOK_PV, true},
    {BID_BOKEH_OUT_BOKEH_YUV, eModule::kIMG3O, eSensorId::kMAIN,
     NSIspTuning::EStage_P2_BOK_PV, false},
    {BID_BOKEH_OUT_PREVIEW, eModule::kWROTO, eSensorId::kMAIN,
     NSIspTuning::EStage_P2_BOK_PV, false},
    // end with invalid
    {BID_INVALID, eModule::kDEBUGPORT, eSensorId::kINVALID,
     NSIspTuning::EStage_Default, false}};

// Bokeh Record Ndd Dump
BokehDumpData Bokeh_DumpData_VR[] = {
    {BID_BOKEH_IN_CLEAN_YUV, eModule::kIMGI_D1, eSensorId::kMAIN,
     NSIspTuning::EStage_P2_BOK_VR, true},
    {BID_BOKEH_IN_DMBG, eModule::kDMGI, eSensorId::kMAIN,
     NSIspTuning::EStage_P2_BOK_VR, true},
    {BID_BOKEH_OUT_BOKEH_YUV, eModule::kIMG3O, eSensorId::kMAIN,
     NSIspTuning::EStage_P2_BOK_VR, false},
    {BID_BOKEH_OUT_PREVIEW, eModule::kWROTO, eSensorId::kMAIN,
     NSIspTuning::EStage_P2_BOK_PV, false},
    {BID_BOKEH_OUT_RECORD, eModule::kWROTO, eSensorId::kMAIN,
     NSIspTuning::EStage_P2_BOK_VR, false},
    // end with invalid
    {BID_INVALID, eModule::kDEBUGPORT, eSensorId::kINVALID,
     NSIspTuning::EStage_Default, false}};

BokehSWUtil::BokehSWUtil() {}

void BokehSWUtil::addInput(NSImgStream::FrameParams& frame,
                           const NSImgStream::IMG_PORT portIdx,
                           mcam::IImageBuffer* const buffer) {
  PortInfo input;
  input.mPortIdx = portIdx;
  input.mBuffer = buffer->getPtr();
  frame.mvIn.emplace_back(input);
}

void BokehSWUtil::addOutput(NSImgStream::FrameParams& frame,
                            const NSImgStream::IMG_PORT portIdx,
                            mcam::IImageBuffer* const buffer,
                            const MSize inSize) {
  PortInfo output;
  output.mPortIdx = portIdx;
  output.mBuffer = buffer->getPtr();
  output.mSrcCrop.CropW = inSize.w;
  output.mSrcCrop.CropH = inSize.h;
  frame.mvOut.emplace_back(output);
}

void BokehSWUtil::addOutput(NSImgStream::FrameParams& frame,
                            const NSImgStream::IMG_PORT portIdx,
                            mcam::IImageBuffer* const buffer,
                            const MRectF rectF,
                            const uint32_t transform) {
  PortInfo output;
  output.mPortIdx = portIdx;
  output.mBuffer = buffer->getPtr();
  output.mTransform = transform;

  MRect rect = rectF.toMRect();
  output.mSrcCrop.CropX = rect.p.x;
  output.mSrcCrop.CropY = rect.p.y;
  output.mSrcCrop.CropW = rect.s.w;
  output.mSrcCrop.CropH = rect.s.h;
  output.mSrcCrop.CropFloatX = (rectF.p.x - rect.p.x) * (1 << 20);
  output.mSrcCrop.CropFloatY = (rectF.p.y - rect.p.y) * (1 << 20);
  output.mSrcCrop.CropFloatW = (rectF.s.w - rect.s.w) * (1 << 20);
  output.mSrcCrop.CropFloatH = (rectF.s.h - rect.s.h) * (1 << 20);

  frame.mvOut.emplace_back(output);
}

void BokehSWUtil::addExtraParam(NSImgStream::FrameParams& frame,
                                const NSImgStream::IMG_EXTRA_PARAM_ID id,
                                const ExtraParamStruct param) {
  ImgExtraParam extra;
  extra.mID = id;
  extra.mData = param;
  frame.mvExtraParam.emplace_back(extra);
}

void BokehSWUtil::addSRZInfo(NSImgStream::FrameParams& frame,
                             const NSImgStream::IMG_SRZ_ID id,
                             const MSize inputSize, const MSize outputSize) {
  ExtraParamStruct extraParam;
  SRZInfo& rSrzInfo = extraParam.mSRZInfo;
  rSrzInfo.srzId = id;
  rSrzInfo.in_w = inputSize.w;
  rSrzInfo.in_h = inputSize.h;
  rSrzInfo.crop_w = inputSize.w;
  rSrzInfo.crop_h = inputSize.h;
  rSrzInfo.crop_x = 0;
  rSrzInfo.crop_y = 0;
  rSrzInfo.out_w = outputSize.w;
  rSrzInfo.out_h = outputSize.h;
  rSrzInfo.crop_floatX = 0;
  rSrzInfo.crop_floatY = 0;
  //
  BokehSWUtil::addExtraParam(frame, NSImgStream::IMG_EXTRA_PARAM_ID_SRZ_INFO,
                             extraParam);
}

void BokehSWUtil::addPQInfo(NSImgStream::FrameParams& frame,
                            const bool useWdmao,
                            const bool useWroto) {
  ExtraParamStruct extraParam = {{0}};
  PQPortInfo& rPQInfo = extraParam.mPQPortInfo;
  if (useWdmao) {
    rPQInfo.mWdmaoPQIdx = 0;
    rPQInfo.mWdmaoBypassCrop = 1;
  }
  if (useWroto) {
    rPQInfo.mWrotoPQIdx = 1;
    rPQInfo.mWrotoBypassCrop = 1;
  }
  //
  BokehSWUtil::addExtraParam(frame,
                             NSImgStream::IMG_EXTRA_PARAM_ID_PQ_PORT_INFO,
                             extraParam);
}

BokehSWUtil::~BokehSWUtil() {}

BokehNode::BokehNode(const char* name, GID gid)
    : CamNodeULogHandler(Utils::ULog::MOD_STREAMING_BOKEH),
      StreamingFeatureNode(name),
      mImgStream(nullptr),
      ColorizedDepthUtil() {
  MY_LOGI("+");
  initGroup(gid);
  MY_LOGI("-");
}

BokehNode::~BokehNode() {
  MY_LOGI("+");
  MY_LOGI("-");
}

MBOOL BokehNode::onData(DataID id, const DepthImgData& data) {
  CAM_ULOGM_TAGLIFE("BokehNode::onData");
  ULOGMD_IF(mbPipeLogEnable, "Frame %u: %s arrived",
            data.mRequest->mRequestNo, ID2Name(id));
  bool ret = false;
  switch (id) {
    case ID_DEPTH_TO_BOKEH:
    case ID_DEPTHPOST_TO_BOKEH:
      mDepthDatas.enque(data, data.getID());
      ret = true;
      break;
    default:
      ret = false;
      break;
  }
  return ret;
}

MBOOL BokehNode::onData(DataID id, const BasicImgData& data) {
  CAM_ULOGM_TAGLIFE("BokehNode::onData");
  ULOGMD_IF(mbPipeLogEnable, "Frame %u: %s arrived",
            data.mRequest->mRequestNo, ID2Name(id));
  bool ret = false;
  switch (id) {
    case ID_P2G_TO_BOKEH:
    case ID_TO_NEXT_FULL:
      mCleanYuvDatas.enque(data, data.getID());
      ret = true;
      break;
    default:
      ret = false;
      break;
  }
  return ret;
}

IODemand BokehNode::queryIODemand(const IOReqInfo& reqInfo,
                                  const IODemandHint& hint) {
  (void)hint;
  IODemand demand(true);
  NextIO io(reqInfo.mSensorIDs.mMaster);
  demand.add(io, NULL);
  return demand;
}

MBOOL BokehNode::queryHasHWAbility() const {
  return MTRUE;
}

MBOOL BokehNode::onInit() {
  CAM_ULOGM_TAGLIFE("BokehNode::onInit");
  MY_LOGI("+");
  StreamingFeatureNode::onInit();
  this->addDataQueue(&mDepthDatas);
  this->addDataQueue(&mCleanYuvDatas);
  // Scenario
  const auto videoSize = mPipeUsage.getVideoSize();
  if (videoSize.w && videoSize.h) {
    mVideoSize.w = videoSize.w;
    mVideoSize.h = videoSize.h;
    mScenario = StereoHAL::ENUM_STEREO_SCENARIO::eSTEREO_SCENARIO_RECORD;
  } else {
    mScenario = StereoHAL::ENUM_STEREO_SCENARIO::eSTEREO_SCENARIO_PREVIEW;
  }
  const auto streamingSize = mPipeUsage.getStreamingSize(mGroupID);
  mStreamingSize.w = streamingSize.w;
  mStreamingSize.h = streamingSize.h;
  // ReqFPS
  mReqFPS = mPipeUsage.getReqFPS();
  // Create ImgStream instance
  initImgStream();
  // Create IspHal instance
  mISPHal = mtk::ispcf::IHalISPAdapter::createInstance(mSensorIndex,
    VSDOF_USER_ID);
  if (!mISPHal) {
    MY_LOGE("ISPHal creates instance failed");
    return false;
  }
  // create BokehSWUtil
  mBokehSWUtil = std::shared_ptr<BokehSWUtil>();
  // check adb command
  setDebugProperty();
  // construct ndd list
  constructNddList();

  extract_by_SensorOpenId(&mDumpHint, mSensorIndex);

  MY_LOGI("openid(%#x), Scenario(%d), ReqFPS(%u), EIS(%d), inlineEIS(%d), "
          "StreamingSize(%dx%d), VideoSize(%dx%d) "
          "ISPHalPtr(%p), ShowDepthMap(%d), DebugColor(%d), "
          "LocalDump(%d), NddDump(%d), DumpBufSize(%d), DumpStartIdx(%d), "
          "DumpIMG3O(%d), DumpIMG4O(%d)",
          mSensorIndex, mScenario, mReqFPS, mPipeUsage.supportWarpNode(),
          mPipeUsage.supportInlineEIS(),
          mStreamingSize.w, mStreamingSize.h,
          mVideoSize.w, mVideoSize.h,
          static_cast<void*>(mISPHal.get()),
          mbShowDepthMap, mbDebugColor,
          mbLocalDump, mbNddDump, miDumpBufSize, miDumpStartIdx,
          mbDumpIMG3O, mbDumpIMG4O);

  MY_LOGI("-");
  return true;
}

MBOOL BokehNode::onUninit() {
  CAM_ULOGM_TAGLIFE("BokehNode::onUninit");
  MY_LOGI("+");
  uninitImgStream();
  if (mISPHal) {
    mISPHal = nullptr;
  }
  if (mBokehSWUtil) {
    mBokehSWUtil = nullptr;
  }
  mDumpList.clear();
  ImageBufferPool::destroy(mTuningPool);
  ImageBufferPool::destroy(mDepthMapImgPool);
  ImageBufferPool::destroy(mBokehYuvImgPool);
  MY_LOGI("-");
  return true;
}

MBOOL BokehNode::onNodeStart() {
  CAM_ULOGM_TAGLIFE("BokehNode::onNodeStart");
  MY_LOGI("+");
  prepareBufferPool();
  MY_LOGI("-");
  return true;
}

MBOOL BokehNode::onNodeStop() {
  CAM_ULOGM_TAGLIFE("BokehNode::onNodeStop");
  MY_LOGI("+");
  this->waitImgStreamBaseDone();
  MY_LOGI("-");
  return true;
}

void BokehNode::processEnque(uint32_t index) {
  CTM_NODE_SERIAL_POST(_processEnque, index);
}

void BokehNode::_processEnque(uint32_t index) {
  TRACE_FUNC_ENTER();
  DepthImgData& depthData = mDepthDatas[index];
  RequestPtr& request = depthData.mRequest;
  BasicImgData cleanYuvData = mCleanYuvDatas[index];
  depthData.mData.mCleanYuvImg = cleanYuvData.mData;
  if (depthData.mRequest != cleanYuvData.mRequest) {
    MY_LOGE("Request out of sync");
  }

  P2_CAM_TRACE_REQ(TRACE_DEFAULT, request);
  if (request == nullptr) {
    MY_LOGE("Missing request!");
  } else {
    request->mTimer.startBokeh();
  }
  markNodeEnter(request);
  processBokeh(depthData);
  TRACE_FUNC_EXIT();
}

MVOID BokehNode::initImgStream() {
  mImgStream = IImgStream::createInstance(DRV_USR_NAME);
  ImgInitParam imgInitParam;
  imgInitParam.mMaxFps = mReqFPS;
  imgInitParam.mMaxInOutWidth = mStreamingSize.w;
  imgInitParam.mMaxInOutHeight = mStreamingSize.h;
  imgInitParam.mPriority = isStereoRecord() ? NSImgStream::IMG_PRIORITY_RECORD
                                            : NSImgStream::IMG_PRIORITY_PREVIEW;
  if (mImgStream == nullptr || !mImgStream->init(imgInitParam)) {
    MY_LOGE("BokehNode Init ImgStream Failed ! ImgStream(%p)",
             mImgStream.get());
  }
}

MVOID BokehNode::uninitImgStream() {
  if (mImgStream) {
    mImgStream->uninit();
    mImgStream = NULL;
  }
}

MVOID BokehNode::prepareBufferPool() {
  // query tuning buffer size from ISPHal instance
  mtk_isp_buf_info buf_info;
  mISPHal->queryISPBufferInfo(&buf_info);
  {
    Timer timer(MTRUE);
    MSize tuiningSize = MSize(buf_info.imgsys_streaming_meta_size, 1);
    createBufferPool(mTuningPool, tuiningSize.w, tuiningSize.h,
                     eImgFmt_ISP_TUNING, mPipeUsage.getNumP2ATuning(),
                     "BOKEH_P2B_TUNING_BUF", ImageBufferPool::USAGE_HW_AND_SW,
                     MTRUE);
    timer.stop();
    MY_LOGD("Dynamic Tuning %s %d bufs in %d ms", STR_ALLOCATE,
             mPipeUsage.getNumP2ATuning(), timer.getElapsed());
  }
  // Set depi size
  {
    auto ptr = IStereoSizeProvider::getInstance();
    auto area = ptr->getBufferSize(E_DMBG, mScenario);
    mDMBGSize = area.size;
    MY_LOGD("DMGI size(%dx%d) ", mDMBGSize.w, mDMBGSize.h);
  }
  // enable either
  // 1. dump bokeh yuv
  // 2. Bokeh VSS
  if (mbDumpIMG3O || mbDumpIMG4O || isStereoRecord()) {
    Timer timer(MTRUE);
    const MINT32 usage = ImageBufferPool::USAGE_HW;
    // 1 for dump, 2 for bokeh VSS
    const MUINT32 bufCount = 3;
    createBufferPool(mBokehYuvImgPool, mStreamingSize.w, mStreamingSize.h,
                      eImgFmt_NV21, bufCount, "BOKEH_P2B_DEBUG_PORT",
                      usage, MTRUE);
    timer.stop();
    MY_LOGD("Debug PORT %s %d buf in %d ms", STR_ALLOCATE, bufCount,
             timer.getElapsed());
  }
  //
  if (mbShowDepthMap) {
    Timer timer(MTRUE);
    const MINT32 usage = ImageBufferPool::USAGE_HW;
    createBufferPool(mDepthMapImgPool, 720, 408, eImgFmt_Y8, 2,
                     "BOKEH_P2B_DEPTHMAP_BUF", ImageBufferPool::USAGE_HW,
                     MTRUE);
    timer.stop();
    MY_LOGD("Debug Ink %s %d buf in %d ms", STR_ALLOCATE, 2,
             timer.getElapsed());
  }
}

MVOID BokehNode::setOutputBufferPool(const std::shared_ptr<IBufferPool>& pool,
                                     MUINT32 allocate) {
  (void)pool;
  (void)allocate;
}

bool BokehNode::processBokeh(const DepthImgData& depthData) {
  CAM_ULOGM_TAGLIFE("BokehNode::processBokeh");
  BokehEnqueData enqueData;
  std::shared_ptr<ImgParams> enqueParams = std::make_shared<ImgParams>();
  // Check Bokeh Input & hold strong reference
  const RequestPtr& request = depthData.mRequest;

  enqueData.mRequest = request;
  enqueData.mInYuvImg = depthData.mData.mCleanYuvImg;
  enqueData.mDMBG = depthData.mData.mDMBGImg;
  enqueData.mDebugImg = depthData.mData.mDebugImg;

  // append DepthNode's output hal/app meta
  request->appendMetaResult(depthData.mData.mpCopyAppOut.get(),
                            depthData.mData.mpCopyHalOut.get());

  // NormalCase
  if (request->hasGeneralOutput() && depthData.mData.mDepthSucess == MTRUE) {
    if (enqueData.mInYuvImg.mBuffer == nullptr || enqueData.mDMBG == nullptr) {
      MY_LOGE("Bokeh input is nullptr! CleanYuv:%p DMBG:%p",
              static_cast<void*>(enqueData.mInYuvImg.mBuffer.get()),
              static_cast<void*>(enqueData.mDMBG.get()));
      return MFALSE;
    }

    setBokehFrameParam(*enqueParams, enqueData);

    debugImgParams(*enqueParams);

    enqueFeatureStream(enqueParams, enqueData);
  // AbnormalCase
  } else {
    depthData.mRequest->updateResult(MFALSE);
    //
    MY_LOGE("reqID=%u:Abnormal", request->mRequestNo);
    handleResultData(request, enqueData);
  }
  return MTRUE;
}

MBOOL BokehNode::setBokehFrameParam(NSImgStream::ImgParams& rImgParam,
                                    BokehEnqueData& data) {
  CAM_ULOGM_TAGLIFE("BokehNode::setBokehFrameParam");
  rImgParam.mFps = mReqFPS;
  rImgParam.mpCookie = reinterpret_cast<void*>(&data);
  const RequestPtr& request = data.mRequest;
  IOReq ioReq = request->popIOReq(this);

  return prepareBokehGeneral(rImgParam, data, ioReq) &&
         prepareBokehDebugInk(rImgParam, data) &&
         prepareBokehVSS(rImgParam, data, ioReq);
}

MBOOL BokehNode::prepareBokehInput(NSImgStream::FrameParams& framePa,
                                   BokehEnqueData& data) {
  const RequestPtr& request = data.mRequest;
  auto pClearYuv = data.mInYuvImg.mBuffer->getBufPtr();
  auto pDMBG = data.mDMBG->getBufPtr();

  // on device tuning flow
  if (mbNeedODT) {
    const uint32_t frameNo = request->mMWFrameNo;
    const uint32_t sensorID = request->mMasterID.u32();
    const uint32_t action = getTuningAction();
    auto onDeviceTuning = [&](const BokehBufferID bufferID,
                              mcam::IImageBuffer* const pBuffer) {
      for (size_t i = 0; i < mDumpList.size(); i++) {
        const BokehDumpData& item = mDumpList.at(i);
        // find the matching bufferID
        if (item.mBufferID == bufferID && item.mDumpIn) {
          readBackImage("P2B", frameNo, item.mModule, item.mStage,
                        -1, action, sensorID, pBuffer);
          break;
        }
      }
    };
    // clear yuv
    onDeviceTuning(BID_BOKEH_IN_CLEAN_YUV, pClearYuv);
    // dmbg
    onDeviceTuning(BID_BOKEH_IN_DMBG, pDMBG);
  }

  // 1. Input
  mBokehSWUtil->addInput(framePa, NSImgStream::IMG_PORT_IMGI, pClearYuv);
  mBokehSWUtil->addInput(framePa, NSImgStream::IMG_PORT_CNR_BLURMAPI, pDMBG);
  data.mMap.emplace(std::make_pair(BID_BOKEH_IN_CLEAN_YUV, pClearYuv));
  data.mMap.emplace(std::make_pair(BID_BOKEH_IN_DMBG, pDMBG));
  // 2. ExtraParam - simple resize for blur map
  mBokehSWUtil->addSRZInfo(framePa, NSImgStream::IMG_SRZ_ID_CNRSRZ,
                           mDMBGSize, pClearYuv->getImgSize());
  return MTRUE;
}

MBOOL BokehNode::prepareBokehOutputs(NSImgStream::FrameParams& framePa,
                                     BokehEnqueData& data, IOReq& ioReq) {
  MSize imgiSize;
  {
    auto const pClearYuv = data.mInYuvImg.mBuffer->getBufPtr();
    if (pClearYuv != nullptr) {
      imgiSize = pClearYuv->getImgSize();
    } else {
      MY_LOGE("failed to obtain IMGI size");
    }
  }
  const RequestPtr& request = data.mRequest;
  PPIO bokYuv;
  if (prepareNextFullOut(bokYuv, request, ioReq, data)) {
    imgiSize = data.mInYuvImg.mBuffer->getBufPtr()->getImgSize();
    mBokehSWUtil->addOutput(framePa, NSImgStream::IMG_PORT_IMG3O,
                            bokYuv.mBuffer, imgiSize);
    data.mMap.emplace(std::make_pair(BID_BOKEH_OUT_BOKEH_YUV, bokYuv.mBuffer));
    ULOGMD_IF(mbPipeLogEnable, "needNextFullImg BufPtr(%p)",
              static_cast<void*>(bokYuv.mBuffer));
  } else {
    // domain transform from clean yuv (to meet bokeh zoom scenario)
    // When P1 meets crop limitation. P2 will crop and resize
    const auto __transform = data.mInYuvImg.mTransform;
    // preview or record buffer
    PPIO pvOut, vrOut;
    if (toPPIO(ioReq.popDisplay(), pvOut)) {
      // hold display buffer
      data.mDisplayImg = pvOut.mBuffer;
      const auto __new_cropF = __transform.applyTo(pvOut.getCrop());
      mBokehSWUtil->addOutput(framePa, NSImgStream::IMG_PORT_WDMAO,
                              data.mDisplayImg, __new_cropF);
      data.mMap.emplace(
            std::make_pair(BID_BOKEH_OUT_PREVIEW, data.mDisplayImg));
      ULOGMD_IF(mbPipeLogEnable, "popDisplayOutput BufPtr(%p) "
                "Crop(%f, %f, %f, %f) Size(%dx%d)",
                static_cast<void*>(data.mDisplayImg),
                __new_cropF.p.x, __new_cropF.p.y,
                __new_cropF.s.w, __new_cropF.s.h,
                data.mDisplayImg->getImgSize().w,
                data.mDisplayImg->getImgSize().h);
    }
    if (toPPIO(ioReq.popRecord(), vrOut)) {
      NSImgStream::IMG_PORT port = NSImgStream::IMG_PORT_UNKNOW;
      if (mPipeUsage.supportInlineEIS()) {
        port = NSImgStream::IMG_PORT_WDMAO;
      } else {
        port = NSImgStream::IMG_PORT_WROTO;
      }
      // hold record buffer
      data.mRecordImg = vrOut.mBuffer;
      const auto __new_cropF = __transform.applyTo(vrOut.getCrop());
      mBokehSWUtil->addOutput(framePa, port, data.mRecordImg, __new_cropF);
      data.mMap.emplace(std::make_pair(BID_BOKEH_OUT_RECORD, data.mRecordImg));
      ULOGMD_IF(mbPipeLogEnable, "popRecordOutput BufPtr(%p) "
                "Crop(%f, %f, %f, %f) Size(%dx%d)",
                static_cast<void*>(data.mRecordImg),
                __new_cropF.p.x, __new_cropF.p.y,
                __new_cropF.s.w, __new_cropF.s.h,
                data.mRecordImg->getImgSize().w,
                data.mRecordImg->getImgSize().h);
    }
    // TODO(MTK): consider preview/record divided flow
    mBokehSWUtil->addPQInfo(framePa, data.mDisplayImg != nullptr,
                                     data.mRecordImg != nullptr);
    // ONLY for debug purpose to check:
    // Buffer is broken in DIP or in PQ-DIP
    if (pvOut.mBuffer == nullptr) {
      MY_LOGE("pvOut.mBuffer is null");
      return MFALSE;
    }
    // Enable IMG3O either
    // 1. Dump IMG3O
    // 2. Bokeh VSS triggered
    if (mbDumpIMG3O ||
        request->hasExtraOutput()) {
      // hold IMG3O buffer
      data.mBokYuvIMG3O = mBokehYuvImgPool->requestIIBuffer();
      auto const pRaw = data.mBokYuvIMG3O->getBufPtr();
      mBokehSWUtil->addOutput(framePa, NSImgStream::IMG_PORT_IMG3O,
                              pRaw, imgiSize);
      data.mMap.emplace(std::make_pair(BID_BOKEH_OUT_BOKEH_YUV, pRaw));
      ULOGMD_IF(mbPipeLogEnable, "debugPort:IMG3O BufPtr(%p) Size(%dx%d)",
                static_cast<void*>(pRaw),
                pRaw->getImgSize().w, pRaw->getImgSize().h);
    }
    if (mbDumpIMG4O) {
      // hold IMG4O buffer
      data.mBokYuvIMG4O = mBokehYuvImgPool->requestIIBuffer();
      auto const pRaw = data.mBokYuvIMG4O->getBufPtr();
      mBokehSWUtil->addOutput(framePa, NSImgStream::IMG_PORT_IMG4O,
                              pRaw, imgiSize);
      ULOGMD_IF(mbPipeLogEnable, "debugPort:IMG4O BufPtr(%p) Size(%dx%d)",
                static_cast<void*>(pRaw),
                pRaw->getImgSize().w, pRaw->getImgSize().h);
    }
  }
  // query tuning info and set tuning buffer
  data.mTuningImg = queryTuningInfo(framePa, request, false);
  // get bokeh tuning setting from Michael
  {
    CAM_ULOGM_TAGLIFE("StereoTuningProvider::getBokehTuningInfo");
    mcam::IImageBuffer* const ptr = data.mTuningImg->getBufPtr();
    if (!StereoHAL::StereoTuningProvider::getBokehTuningInfo(
          reinterpret_cast<void*>(ptr->getBufVA(0)))) {
      MY_LOGE("getBokehTuningInfo Fail! Ask Michael bro for help");
    }
  }
  return MTRUE;
}

MBOOL BokehNode::prepareBokehGeneral(NSImgStream::ImgParams& rImgParam,
                                     BokehEnqueData& data, IOReq& ioReq) {
  rImgParam.mvFrameParams.emplace_back(FrameParams());
  FrameParams& frame = rImgParam.mvFrameParams.back();
  frame.mScenPath = NSImgStream::IMG_SCENARIO_BOKEH;
  // dump register when Ndd dump is enabled
  if (mbNddDump) {
    SENSOR_ID sensorID = data.mRequest->mMasterID;
    // query ndd data
    TuningUtils::NddData nddData;
    queryNddInfo(nddData, data.mRequest->getHalMeta(sensorID));
    nddData.stage = getTuningStage();
    nddData.sensorId = static_cast<TuningUtils::eSensorId>(sensorID.u32());
    // set info to frame
    frame.mNddData = nddData;
    frame.mCategory = mNddType;
    frame.mStage = getTuningStage();
    MY_LOGD("category(%d), stage(%u) sensorID(%u)",
            frame.mCategory, frame.mStage, sensorID.u32());
  }

  return prepareBokehInput(frame, data) &&
         prepareBokehOutputs(frame, data, ioReq);
}

MBOOL BokehNode::prepareBokehVSS(NSImgStream::ImgParams& rImgParam,
                                 BokehEnqueData& data, IOReq& ioReq) {
  MBOOL ret = MTRUE;
  std::vector<PPIO> vssOut;
  const RequestPtr& request = data.mRequest;
  NextIOList extra = ioReq.popExtra();
  if (extra.size()) {
    MY_LOGD("enter Bokeh VSS flow, extra size:%zu", extra.size());
    MSize inSize;
    {
      auto const pBokYuv = data.mBokYuvIMG3O;
      if (pBokYuv != nullptr) {
        inSize = pBokYuv->getImgSize();
      } else {
        MY_LOGE("failed to obtain bokeh yuv");
      }
    }
    // add extra nextio into vssOut(ppio)
    for (const NextIO& io : extra) {
      PPIO out;
      if (toPPIO(io, out)) {
        vssOut.push_back(out);
      }
    }
    // domain transform from clean yuv (to meet bokeh zoom scenario)
    // When P1 meets crop limitation. P2 will crop and resize
    // NOTE: VSS will use display buffer as input to output yuv and thumbnail
    // Since display buffer has already cropped in BokehZoom,
    // we do not need to crop again in order to meet the same fov with display
    const auto __transform = data.mInYuvImg.mTransform;
    const auto __new_cropF = MRectF(MPoint(0, 0), MSize(inSize));
    // get first frame
    if (mPipeUsage.supportInlineEIS()) {
      MY_LOGD("No need to prepare another FrameParam");
      auto& vFrames = rImgParam.mvFrameParams;
      auto& frame = vFrames.at(0);
      // const auto __new_cropF = __transform.applyTo(vssOut[0].getCrop());
      mBokehSWUtil->addOutput(frame, NSImgStream::IMG_PORT_WROTO,
                              vssOut[0].mBuffer, __new_cropF,
                              vssOut[0].mOutAttr.mTransform);
      mBokehSWUtil->addPQInfo(frame, false, true);
    // create another frame
    } else {
      MY_LOGD("Prepare another FrameParam");
      rImgParam.mvFrameParams.emplace_back(FrameParams());
      FrameParams& frame = rImgParam.mvFrameParams.back();
      frame.mScenPath = NSImgStream::IMG_SCENARIO_NORMAL;

      // Input: bokehyuv
      mcam::IImageBuffer* const pBokehYuv = data.mBokYuvIMG3O->getBufPtr();
      mBokehSWUtil->addInput(frame, NSImgStream::IMG_PORT_PIMGI, pBokehYuv);

      std::vector<NSImgStream::IMG_PORT> vPorts{
        NSImgStream::IMG_PORT_WDMAO,
        NSImgStream::IMG_PORT_WROTO
      };

      // Output: vssyuv and thumbnail
      for (size_t i = 0; i < vssOut.size(); i++) {
        const auto __new_cropF = __transform.applyTo(vssOut[i].getCrop());
        mBokehSWUtil->addOutput(frame, vPorts.at(i), vssOut[i].mBuffer,
                                __new_cropF, vssOut[i].mOutAttr.mTransform);
        data.mVssImgs.emplace_back(vssOut[i].mBuffer);
        MY_LOGD("addOutput port(%d), buffer(%p), transform(%d), "
                "inSize(%dx%d), crop(%f, %f, %f, %f), outSize(%dx%d)",
                vPorts.at(i), static_cast<void*>(vssOut[i].mBuffer),
                vssOut[i].mOutAttr.mTransform, inSize.w, inSize.h,
                __new_cropF.p.x, __new_cropF.p.y,
                __new_cropF.s.w, __new_cropF.s.h,
                vssOut[i].mBuffer->getImgSize().w,
                vssOut[i].mBuffer->getImgSize().h);
      }
      mBokehSWUtil->addPQInfo(frame, true, true);
      // query tuning info and set tuning buffer
      data.mVssTuningImg = queryTuningInfo(frame, request, true);
    }
  }
  return ret;
}

MBOOL BokehNode::prepareBokehDebugInk(NSImgStream::ImgParams& rImgParam,
                                      BokehEnqueData& data) {
  MBOOL ret = MTRUE;
  if (mbShowDepthMap) {
    MY_LOGD("enter Bokeh show depthmap flow, prepare another FrameParam");
    const RequestPtr& request = data.mRequest;

    rImgParam.mvFrameParams.emplace_back(FrameParams());
    FrameParams& frame = rImgParam.mvFrameParams.back();
    frame.mScenPath = NSImgStream::IMG_SCENARIO_NORMAL;
    // Input: debugImg
    mcam::IImageBuffer* const pDebugImg = data.mDebugImg->getBufPtr();
    mBokehSWUtil->addInput(frame, NSImgStream::IMG_PORT_PIMGI, pDebugImg);
    // Output: resized debugImg
    data.mRzDebugImg = mDepthMapImgPool->requestIIBuffer();
    mcam::IImageBuffer* const pResize = data.mRzDebugImg->getBufPtr();
    MSize sDebugImg = pDebugImg->getImgSize();
    mBokehSWUtil->addOutput(frame, NSImgStream::IMG_PORT_WDMAO,
                            pResize, sDebugImg);
    // query tuning info and set tuning buffer
    data.mShowDepthTuningImg = queryTuningInfo(frame, request, true);
  }
  return ret;
}

MBOOL BokehNode::prepareNextFullOut(PPIO& output,
                                    const RequestPtr& request,
                                    IOReq& ioReq,
                                    BokehEnqueData& data) {
  MBOOL ret = false;
  MSize inSize;
  MSize outSize, resize;
  NextIO next = ioReq.popOneNext();
  if (next && next.mBuffer) {
    auto pInBuffer =
        data.mInYuvImg.mBuffer->getBufPtr();
    inSize = pInBuffer->getImgSize();
    outSize = pInBuffer->getImgSize();

    data.mOutNextFullImg.mBuffer = next.mBuffer;

    if (next.mAttr.mOutAttr.mScale.size()) {
      outSize = next.mAttr.mOutAttr.mScale;
    }
    TRACE_FUNC(" Frame %d QFullImg %s", request->mRequestNo,
              data.mOutNextFullImg.mBuffer == nullptr ? "is null" : "");

    data.mOutNextFullImg.setAllInfo(data.mInYuvImg);
    data.mOutNextFullImg.mBuffer->setExtParam(outSize);
    output.mBuffer = data.mOutNextFullImg.mBuffer->getBufPtr();
    output.setCrop(MRect(MPoint(0, 0), inSize));
    output.setScale(outSize);
    //
    data.mOutNextFullImg.accumulate("bokehNFull", request->mLog, inSize,
                                    output.getCrop(), outSize);
    ret = true;
  }
  return ret;
}

MVOID BokehNode::enqueFeatureStream(std::shared_ptr<ImgParams>& params,
                                    BokehEnqueData& data) {
  MY_LOGDC("sensor(%d) Frame %d enque start", mSensorIndex,
           data.mRequest->mRequestNo);
  data.setWatchDog(makeWatchDog(data.mRequest, DISPATCH_KEY_P2));
  data.mRequest->mTimer.startEnqueBokeh();
  // this->incExtThreadDependency();
  this->enqueImgStreamBase(mImgStream, std::move(params), data);
  // Use GSync to guarantee the enque order of Bok and Dip
  // Flow Description:
  // 1. Create preBokSync and curBokSync in SFP
  // 2. Hold these syncs with SFP Request
  // 3. Set preBokSync to P2ANode by P2ANode::makeIO
  //    (e.g., LazySync mWaitBokA_Enque = NULL...)
  // 4. Set mWaitBokA_Enque to PathEngine by PathEngine::prepareBoard
  //    (e.g., LazySync mDIPEnqWaitBokeh = NULL...)
  // 5. Add mDIPEnqWaitBokeh to Dip by PathEngine::prepareDIP
  //    (e.g., hw.mHWIn.mWait += bb.mDIPEnqWaitBokeh...)
  // 6. Get curBokSync at BokehNode and notify sync
  {
    P2G::LazySync curBokSync = data.mRequest->mCurrBokSync;
    curBokSync->notify();
  }
}

MVOID BokehNode::onImgStreamBaseCB(
                 const std::shared_ptr<const NSImgStream::ImgParams>& params,
                 const BokehEnqueData& data) {
  // This function is not thread safe,
  // avoid accessing BokehNode class members

  data.setWatchDog(nullptr);
  MBOOL dequeSuccess = MTRUE;  // P2 ImgStream always callback success, if fail
                               // will assert in p2 imgStream

  RequestPtr request = data.mRequest;
  if (request == nullptr) {
    MY_LOGE("Missing request");
  } else {
    // this->decExtThreadDependency();
    request->mTimer.stopEnqueBokeh();
    MY_LOGDC("sensor(%d) Frame %u callback done in %d ms, param ref count %ld",
             mSensorIndex, request->mRequestNo,
             request->mTimer.getElapsedEnqueBokeh(),
             params.use_count());
    // show depth buffer
    if (mbShowDepthMap) {
      showDepthMap(data, *params);
    }
    // handle dump
    handleDump(data, *params);
    // handle data
    request->updateResult(dequeSuccess);
    handleResultData(request, data);
  }
  // lifecycel of ImgParams ends here!!!
}

MVOID BokehNode::handleResultData(const RequestPtr& request,
                                  const BokehEnqueData& data) {
  // This function is not thread safe
  // avoid accessing BokehNode class members
  CAM_ULOGM_TAGLIFE("BokehNode::handleResultData");
  request->mTimer.stopBokeh();
  BasicImg full;
  if (data.mOutNextFullImg.mBuffer != nullptr) {
    full = data.mOutNextFullImg;
  }

  markNodeExit(request);
  if (mPipeUsage.supportTPI(TPIOEntry::YUV)) {  // ex:Face Beauty
    handleData(ID_TO_NEXT_FULL, BasicImgData(full, request));
  } else if (mPipeUsage.supportWarpNode()) {
    // Capture preview: only one WarpNode
    // Video preview/record: two WarpNodes
    if (isStereoRecord()) {
      if (mPipeUsage.supportWarpNode(SFN_HINT::PREVIEW)) {
        handleData(ID_TO_NEXT_PREVIEW, BasicImgData(full, request));
      }
      if (mPipeUsage.supportWarpNode(SFN_HINT::RECORD)) {
        handleData(ID_TO_NEXT_RECORD, BasicImgData(full, request));
      }
    } else {
      handleData(ID_TO_NEXT_FULL, BasicImgData(full, request));
    }
  } else {  // To DISPLAY Preview
    handleData(ID_BOKEH_TO_HELPER,
               HelperData(HelpReq(FeaturePipeParam::MSG_FRAME_DONE), request));
  }

  // dump
  if (request->needDump()) {
    if (data.mOutNextFullImg.mBuffer != nullptr) {
      data.mOutNextFullImg.mBuffer->syncCache(mcam::eCACHECTRL_INVALID);
      dumpData(data.mRequest, data.mOutNextFullImg.mBuffer->getBufPtr(),
               "BokehNode_nextfull");
    }
  }
  freeDataQueue(request->mRequestNo);
}

MVOID BokehNode::showDepthMap(const BokehEnqueData& data,
                              const NSImgStream::ImgParams& rParams) {
  CAM_ULOGM_TAGLIFE("BokehNode::showDepthMap");
  RequestPtr request = data.mRequest;
  MUINT32 reqID = request->mRequestNo;
  auto& vFrames = rParams.mvFrameParams;
  if (vFrames.size() == 0) {
    MY_LOGE("rParams.mvFrameParams is zero. should not happened");
    return;
  }
  MY_LOGD("+, reqID(%u)", reqID);

  auto const pBokehYuv = data.mDisplayImg;
  auto const pDebugInk = data.mRzDebugImg->getBufPtr();

  // mark cache to invalid, ensure get buffer from memory.
  if (pBokehYuv && pDebugInk) {
    if (mbDebugColor) {
      pDebugInk->syncCache(mcam::eCACHECTRL_INVALID);
      overlapDisplay(pDebugInk, pBokehYuv);
    } else {
      pDebugInk->syncCache(mcam::eCACHECTRL_INVALID);
      shiftDepthMapValue(pDebugInk, 2);
      outputDepthMap(pDebugInk, pBokehYuv);
    }
  } else {
    MY_LOGE("Passing null pointer input to syncCache");
  }
  MY_LOGD("-, reqID(%u)", reqID);
}

MVOID BokehNode::setDebugProperty() {
  // adb command
  auto GETPROP = [&](const char* key, int32_t value = 0) {
    return NSCam::Utils::Properties::property_get_int32(key, value);
  };
  // dump property
  miDumpStartIdx = GETPROP("vendor.dualfeature.dump.start");
  miDumpBufSize = GETPROP("vendor.dualfeature.dump.size");
  mbLocalDump = GETPROP("vendor.debug.tkflow.bokeh.dump.allowed");
  mbNddDump = GETPROP("vendor.debug.tkflow.bokeh.dump.ndd");
  mbNeedODT = GETPROP("vendor.debug.tkflow.bokeh.odt.enable");
  mbDumpIMG3O = GETPROP("vendor.debug.tkflow.bokeh.dump.img3o");
  mbDumpIMG4O = GETPROP("vendor.debug.tkflow.bokeh.dump.img4o");
  // TODO(MTK): test show dethmap flow
  mbShowDepthMap = GETPROP("vendor.debug.tkflow.bokeh.showdepth") &&
                           (mGroupID == GID_A);
  mbDebugColor = GETPROP("vendor.debug.demo.color");
  // bokeh log on/off
  mbPipeLogEnable = GETPROP("vendor.debug.tkflow.bokeh.log");
  // invalidate debugInk command
  if (mbShowDepthMap >= NSDepthMap::IDepthMapPipe::DEBUG_IMG_INVALID) {
    MY_LOGW("set invalid Debug Ink value. Cancel the Debug Motion");
    mbShowDepthMap = 0;
  }
}

MVOID BokehNode::constructNddList() {
  BokehDumpData* p = isStereoRecord() ? Bokeh_DumpData_VR : Bokeh_DumpData_PV;
  while (p != nullptr && p->mBufferID != BID_INVALID) {
    mDumpList.emplace_back(*p);
    p++;
  }
}

void BokehNode::readBackImage(const char* pUsername,
                              const uint32_t reqNo,
                              const TuningUtils::eModule module,
                              const int32_t stage,
                              const int32_t layer,
                              const int32_t action,
                              const uint32_t sensorID,
                              mcam::IImageBuffer* const pBuffer) {
  bool ret = false;
  // get odt instance
  const auto pOdt = TuningUtils::IOdtUtils::getInstance(sensorID);
  TuningUtils::mtk_tuning_cfg_info info;
  info.error = TuningUtils::kNotEnable;
  if (pOdt && pOdt->is_enable()) {
    info = pOdt->get_cfg_info(reqNo, module, stage, layer, action);
    if (info.error == TuningUtils::kOK) {
      pBuffer->unlockBuf(pUsername);
      ret = pBuffer->loadFromFile((info.file_path).c_str());
      const auto usage = (mcam::eBUFFER_USAGE_SW_READ_OFTEN |
                          mcam::eBUFFER_USAGE_SW_WRITE_OFTEN |
                          mcam::eBUFFER_USAGE_HW_CAMERA_READWRITE);
      pBuffer->lockBuf(pUsername, usage);
      pBuffer->syncCache(mcam::eCACHECTRL_FLUSH);
    }
    MY_LOGD("User(%s), reqNo(%u), module(%d), stage(%d) action(%d), "
          "sensorID(%u) is_enable(%d), error(%d), ret(%d)",
           pUsername, reqNo, module, stage, action, sensorID,
           pOdt->is_enable(), info.error, ret);
  }
}

MVOID BokehNode::handleDump(const BokehEnqueData& data,
                            const NSImgStream::ImgParams& rParams) {
  CAM_ULOGM_TAGLIFE("BokehNode::handleDump");
  RequestPtr request = data.mRequest;
  MUINT32 reqID = request->mRequestNo;
  auto& vFrames = rParams.mvFrameParams;
  if (vFrames.size() == 0) {
    MY_LOGE("mvFrameParams is zero. should not happened");
    return;
  }

  IMetadata* const pInHalMeta =  request->getHalMeta(request->mMasterID);
  extract(&mDumpHint, pInHalMeta);
  // legacy dump
  if (mbLocalDump && checkDumpIndex(reqID)) {
    auto dumpData = [&](mcam::IImageBuffer* const pBuffer,
                        const char* format) {
      if (pBuffer != nullptr) {
        dumpFormatData(reqID, pBuffer, format);
      }
    };

    dumpData(data.mInYuvImg.mBuffer->getBufPtr(), "P2B_CLEAN_YUV");
    dumpData(data.mDMBG->getBufPtr(), "P2B_DMBG");

    dumpData(data.mBokYuvIMG3O == nullptr ?
             nullptr : data.mBokYuvIMG3O->getBufPtr(),
             "P2B_DEBUG_IMG3O");
    dumpData(data.mBokYuvIMG4O == nullptr ?
             nullptr : data.mBokYuvIMG4O->getBufPtr(),
             "P2B_DEBUG_IMG4O");
    dumpData(data.mOutNextFullImg.mBuffer == nullptr ?
             nullptr : data.mOutNextFullImg.mBuffer->getBufPtr(),
             "P2B_NEXTFULL");

    dumpData(data.mDisplayImg, "P2B_DISPLAY");
    dumpData(data.mRecordImg, "P2B_RECORD");

    for (auto const pBuffer : data.mVssImgs) {
      dumpData(pBuffer, "P2B_VSS");
    }
  // Ndd dump
  } else if (mbNddDump) {
    const uint32_t sensorID = request->mMasterID.u32();
    // loop through ndd dump list to check item should dump or not
    for (size_t i = 0; i < mDumpList.size(); i++) {
      const BokehDumpData& item = mDumpList.at(i);
      const auto& search = data.mMap.find(item.mBufferID);
      if (search != data.mMap.end() && search->second != nullptr) {
        dumpNDD(item.mModule,
                static_cast<TuningUtils::eSensorId>(sensorID),
                item.mStage,
                search->second,
                pInHalMeta);
      }
    }
  }
}

MBOOL BokehNode::checkDumpIndex(const MUINT32 reqNo) {
  return (reqNo >= miDumpStartIdx &&
          reqNo < miDumpStartIdx + miDumpBufSize);
}

MVOID BokehNode::queryNddInfo(TuningUtils::NddData& data,
                              const IMetadata* const pInHalMeta) {
  TuningUtils::INdd* pNdd = TuningUtils::INdd::getInstance();
  if (pNdd != nullptr && pInHalMeta != nullptr) {
    pNdd->query_ndd_info(*pInHalMeta, mNddType, data);
  }
}

MVOID BokehNode::dumpNDD(TuningUtils::eModule module,
                         TuningUtils::eSensorId sensorId,
                         int stage,
                         mcam::IImageBuffer* const pImgBuf,
                         const IMetadata* const pInHalMeta) {
  MY_LOGD("+");
  if (pImgBuf != nullptr && pInHalMeta != nullptr) {
    TuningUtils::NddData data;
    queryNddInfo(data, pInHalMeta);
    data.stage = stage;
    data.sensorId = sensorId;
    data.action = isStereoRecord() ? NSIspTuning::EAction_Video
                                   : NSIspTuning::EAction_Preview;
    NDD_DUMP(mNddType, module, data, pImgBuf);
    MY_LOGD("NddDump success, Module(%d) SensorId(%d) Stage(%d) BufPtr(%p)",
               module, sensorId, stage, static_cast<void*>(pImgBuf));
  } else {
    MY_LOGW("dumpNDD failed, BufPtr(%p)", static_cast<void*>(pImgBuf));
  }
  MY_LOGD("-");
}

MVOID BokehNode::dumpFormatData(const MUINT32& reqID,
                                mcam::IImageBuffer* const pImgBuf,
                                const char* format) {
  if (pImgBuf != nullptr) {
    const size_t PATH_SIZE = 1024;
    char writepath[PATH_SIZE] = {0};
    char filename[PATH_SIZE] = {0};
    extract(&mDumpHint, pImgBuf);

    int ret = snprintf(filename, PATH_SIZE, "%s_%lu_reqID_%u",
                format, pImgBuf->getBufStridesInBytes(0), reqID);

    genFileName_YUV(writepath, PATH_SIZE, &mDumpHint,
                    TuningUtils::YUV_PORT_UNDEFINED, filename);

    pImgBuf->saveToFile(writepath);
    MY_LOGD("saveToFile: %s", writepath);
  } else {
    MY_LOGE("buffer is NULL, something wrong");
  }
}

MBOOL BokehNode::isStereoRecord() const {
  return mScenario == StereoHAL::ENUM_STEREO_SCENARIO::eSTEREO_SCENARIO_RECORD;
}

uint32_t BokehNode::getTuningStage(const bool isPurePQDIP) const {
  uint32_t stageID = 0;
  if (isPurePQDIP) {
    stageID = NSIspTuning::EStage_Pure_PQDIP;
  } else if (isStereoRecord()) {
    stageID = NSIspTuning::EStage_P2_BOK_VR;
  } else {
    stageID = NSIspTuning::EStage_P2_BOK_PV;
  }
  return stageID;
}

uint32_t BokehNode::getTuningAction() const {
  return isStereoRecord() ? NSIspTuning::EAction_Video
                          : NSIspTuning::EAction_Preview;
}

MVOID BokehNode::outputDepthMap(mcam::IImageBuffer* depthMap,
                                mcam::IImageBuffer* displayResult) {
  if (displayResult == nullptr || displayResult->getPlaneCount() < 2)
    return;

  MSize outImgSize = displayResult->getImgSize();
  MSize inImgSize = depthMap->getImgSize();
  if (displayResult->getImgFormat() == eImgFmt_YV12) {
    char* outAddr0 = reinterpret_cast<char*>(displayResult->getBufVA(0));
    char* outAddr1 = reinterpret_cast<char*>(displayResult->getBufVA(1));
    char* outAddr2 = reinterpret_cast<char*>(displayResult->getBufVA(2));
    char* inAddr =
        reinterpret_cast<char*>(depthMap->getBufVA(0));
    MINT32 halfInWidth = inImgSize.w >> 1;
    MINT32 halfInHeight = inImgSize.h >> 1;
    MINT32 halfOutWidth = outImgSize.w >> 1;
    //
    for (int i = 0; i < inImgSize.h; ++i) {
      void* ret = memcpy(outAddr0, inAddr, inImgSize.w);
      outAddr0 += outImgSize.w;
      inAddr += inImgSize.w;
    }
    //
    for (int i = 0; i < halfInHeight; ++i) {
      void* ret1 = memset(outAddr1, 128, halfInWidth);
      void* ret2 = memset(outAddr2, 128, halfInWidth);
      outAddr1 += halfOutWidth;
      outAddr2 += halfOutWidth;
    }
  } else if (displayResult->getImgFormat() == eImgFmt_NV21) {
    char* outAddr0 = reinterpret_cast<char*>(displayResult->getBufVA(0));
    char* outAddr1 = reinterpret_cast<char*>(displayResult->getBufVA(1));
    char* inAddr =
        reinterpret_cast<char*>(depthMap->getBufVA(0));
    MINT32 fullInWidth = inImgSize.w;
    MINT32 halfInHeight = inImgSize.h >> 1;
    MINT32 fullOutWidth = outImgSize.w;
    //
    for (int i = 0; i < inImgSize.h; ++i) {
      void* ret = memcpy(outAddr0, inAddr, inImgSize.w);
      outAddr0 += outImgSize.w;
      inAddr += inImgSize.w;
    }
    //
    for (int i = 0; i < halfInHeight; ++i) {
      void *ret = memset(outAddr1, 128, fullInWidth);
      outAddr1 += fullOutWidth;
    }
  }
}

MVOID BokehNode::shiftDepthMapValue(mcam::IImageBuffer* depthMap,
                                    MUINT8 shiftValue) {
  // offset value
  MUINT8* data = reinterpret_cast<MUINT8*>(depthMap->getBufVA(0));
  MSize const size = depthMap->getImgSize();
  for (int i = 0; i < size.w * size.h; ++i) {
    *data = *data << shiftValue;
    *data = (MUINT8)std::max(0, std::min(static_cast<int>(*data), 255));
    data++;
  }
}

MBOOL BokehNode::createBufferPool(std::shared_ptr<ImageBufferPool>& pPool,
                                  MUINT32 width,
                                  MUINT32 height,
                                  NSCam::EImageFormat format,
                                  MUINT32 bufCount,
                                  const char* caller,
                                  MUINT32 bufUsage,
                                  MBOOL continuesBuffer) {
  CAM_ULOGM_FUNCLIFE();
  MBOOL ret = MTRUE;
  mcam::Dataspace color = mPipeUsage.getColorSpace();
  pPool = ImageBufferPool::create(BUFFER_CLIENT_NAME, caller, width, height,
                                  format, bufUsage, color, continuesBuffer);
  if (pPool == nullptr) {
    ret = MFALSE;
    MY_LOGE("Create [%s] failed.", caller);
  } else {
    for (MUINT32 i = 0; i < bufCount; ++i) {
      if (!pPool->allocate()) {
        ret = MFALSE;
        MY_LOGE("Allocate [%s] buffer failed.", caller);
      }
    }
  }
  return ret;
}

ImgBuffer BokehNode::queryTuningInfo(NSImgStream::FrameParams& framePa,
                                     const RequestPtr& request,
                                     const bool isPurePQDIP) {
  CAM_ULOGM_TAGLIFE("BokehNode::queryTuningInfo");
  ULOGMD_IF(mbPipeLogEnable, "+, reqID=%u", request->mRequestNo);

  // BokehEnqueData will hold tuning buf's lifecycle
  ImgBuffer pTuningBuf = mTuningPool->requestIIBuffer();

  const SFPIO::SensorIn masterIn =
      request->mSFPIO.mSensorIn.at(request->mMasterID);
  const SFPIO::OutGroup outGroup =
      request->mSFPIO.mGroupOut.at(toSFPOutID(mGroupID));

  trySetMetadata<MINT32>(
      masterIn.mHalIn->mMetadataPtr, MTK_3A_ISP_BYPASS_LCE, MTRUE);
  trySetMetadata<MINT32>(
      masterIn.mHalIn->mMetadataPtr, MTK_ISP_P2_IN_IMG_FMT, 1);

  auto ToIspHalSize = [&](const MSize size) {
    mtk::isphal::size s = {.width = static_cast<uint32_t>(size.w),
                           .height = static_cast<uint32_t>(size.h)};
    return s;
  };

  auto ToIspHalCropSize = [&](const NSImgStream::CropInfo cropInfo) {
    mtk::isphal::size s = {.width = static_cast<uint32_t>(cropInfo.CropW),
                           .height = static_cast<uint32_t>(cropInfo.CropH)};
    return s;
  };

  auto GetBitDepth = [&](EImageFormat fmt) {
    return std::atoi(IMAGE_FORMAT_TO_BITS(fmt));
  };

  auto ToIspHalBuffer = [&](const mcam::IImageBuffer* pImgBuf,
                            const bool needVA) {
    if (pImgBuf == nullptr) {
      MY_LOGE("pImgBuf is null");
      return mtk::isphal::Buffer();
    }
    intptr_t va = needVA ? pImgBuf->getBufVA(0) : 0;
    return mtk::isphal::Buffer(va, pImgBuf->getPlaneFD(0),
                               pImgBuf->getBufOffsetInBytes(0),
                               pImgBuf->getBufSizeInBytes(0),
                               static_cast<NSCam::EImageFormat>(
                               pImgBuf->getImgFormat()));
  };

  auto ToIspHalImageBuffer = [&](mcam::IImageBuffer* pImgBuf) {
    if (pImgBuf == nullptr) {
      MY_LOGE("pImgBuf is null");
      return mtk::isphal::ImageBuffer();
    }
    EImageFormat fmt = static_cast<EImageFormat>(pImgBuf->getImgFormat());
    mtk::isphal::Buffer buf = ToIspHalBuffer(pImgBuf, false);
    MSize size = pImgBuf->getImgSize();
    return mtk::isphal::ImageBuffer(
                       size.w, size.h, GetBitDepth(fmt),
                       mtk::isphal::kImageDomainYUV, buf,
                       static_cast<mcam::Dataspace>(pImgBuf->getColorSpace()));
  };

  auto SetInImgDes = [&](NSImgStream::IMG_PORT port,
                         mtk::isphal::IspTuningBufferP2& tun) {
    for (PortInfo& portInfo : framePa.mvIn) {
      if (portInfo.mPortIdx == port &&
          portInfo.mBuffer != nullptr) {
        tun.in_image = std::make_pair(
            ToIspHalImageBuffer(portInfo.mBuffer.get()), 0);
        break;
      }
    }
  };

  auto SetOutImgDes = [&](NSImgStream::IMG_PORT port,
                          mtk::isphal::IspTuningBufferP2& tun) {
    for (PortInfo& portInfo : framePa.mvOut) {
      if (portInfo.mPortIdx == port &&
          portInfo.mBuffer != nullptr) {
        tun.out_image.emplace_back(
          std::make_pair(ToIspHalImageBuffer(portInfo.mBuffer.get()), 0));
        break;
      }
    }
  };

  auto SetPQInfo = [&](NSImgStream::IMG_PORT port, const MUINT32 sID,
                       mtk::isphal::IspTuningBufferP2& tun) {
    for (PortInfo& portInfo : framePa.mvOut) {
      if (portInfo.mPortIdx == port &&
          portInfo.mBuffer != nullptr) {
        mtk::isphal::PQInfo info = {
            .CropSize = ToIspHalCropSize(portInfo.mSrcCrop),
            .OutSize = ToIspHalSize(portInfo.mBuffer->getImgSize()),
            .serial_id = sID,
            .ctrl = mtk::isphal::kIspPQControlModeAuto,
        };
        tun.pq_info.emplace_back(info);
        break;
      }
    }
  };

  // Set ISP tuning parameter
  // 1. MetaSet
  mtk_halisp_metaset inMetaSet(masterIn.mAppIn, masterIn.mHalIn->mMetadataPtr);
  mtk_halisp_metaset outMetaSet(outGroup.mAppOut, outGroup.mHalOut);
  // 2.1 Control
  mtk::isphal::IspTuningControl tuningControl;
  tuningControl.stage = getTuningStage(isPurePQDIP);
  tuningControl.action = getTuningAction();
  tuningControl.update_mode = mtk::isphal::kIspUpdateModeAuto;
  // 2.2 P2 meta tuning buffer
  mtk::isphal::IspTuningBufferP2 tuningOut;
  tuningOut.p2_meta_buffer = ToIspHalBuffer(pTuningBuf->getBufPtr(), true);
  // 2.3.1 input image descriptor
  SetInImgDes(NSImgStream::IMG_PORT_IMGI, tuningOut);
  SetInImgDes(NSImgStream::IMG_PORT_PIMGI, tuningOut);
  // 2.3.2 output image descriptor
  SetOutImgDes(NSImgStream::IMG_PORT_IMG3O, tuningOut);  // DIP
  SetOutImgDes(NSImgStream::IMG_PORT_IMG4O, tuningOut);  // DIP
  SetOutImgDes(NSImgStream::IMG_PORT_WROTO, tuningOut);  // PQ-DIP
  SetOutImgDes(NSImgStream::IMG_PORT_WDMAO, tuningOut);  // PQ-DIP
  // 2.3.3 PQInfo
  SetPQInfo(NSImgStream::IMG_PORT_WDMAO, 0, tuningOut);
  SetPQInfo(NSImgStream::IMG_PORT_WROTO, 1, tuningOut);
  // 3. Statistics (NULL)
  mtk::isphal::IspTuningStatisticsP2 tuningStat;
  mISPHal->getImgSysMetaTuning(inMetaSet, inMetaSet, tuningControl, tuningStat,
                                tuningOut, &outMetaSet);
  // write ISP outMeta to input hal Meta
  { *(inMetaSet.halMeta) += *(outMetaSet.halMeta); }
  // add input and extraparam to FrameParams
  mBokehSWUtil->addInput(framePa, NSImgStream::IMG_PORT_METAI,
                         pTuningBuf->getBufPtr());
  ULOGMD_IF(mbPipeLogEnable, "-, reqID=%u", request->mRequestNo);
  return pTuningBuf;
}

MVOID BokehNode::debugImgParams(
    const NSImgStream::ImgParams& rInputImgParam) {
  if (!mbPipeLogEnable) {
    return;
  }

  MY_LOGD("Frame size = %zu", rInputImgParam.mvFrameParams.size());
  auto& vFrames = rInputImgParam.mvFrameParams;
  for (auto i = vFrames.begin(); i != vFrames.end(); i++) {
    // first frame
    const auto& frame = *i;
    MY_LOGD("=================================================");
    MY_LOGD("Frame index: %zu\n", i - vFrames.begin());
    MY_LOGD("  ScenPath:%d", frame.mScenPath);
    // input
    MY_LOGD("=== Input section ===");
    const auto& vIn = frame.mvIn;
    for (auto j = vIn.begin(); j != vIn.end(); j++) {
      const auto& portInfo = *j;
      MY_LOGD("  Index of mvIn: %zu", j - vIn.begin());
      MY_LOGD("    PortIdx: %u", portInfo.mPortIdx);
      // buffer
      if (portInfo.mBuffer != nullptr) {
        MY_LOGD("    Buffer: %p, Size: %dx%d, Format: %x, PlaneCount: %zu",
                portInfo.mBuffer.get(),
                portInfo.mBuffer->getImgSize().w,
                portInfo.mBuffer->getImgSize().h,
                portInfo.mBuffer->getImgFormat(),
                portInfo.mBuffer->getPlaneCount());
        for (size_t k = 0; k < portInfo.mBuffer->getPlaneCount(); k++) {
          MY_LOGD("      BufferStridesInBytes(%zu): %zu",
                  k, portInfo.mBuffer->getBufStridesInBytes(k));
        }
      } else {
        CAM_ULOGME("[%s] Buffer is nullptr!!", __FUNCTION__);
      }
      // src crop
      if (portInfo.mSrcCrop.CropW && portInfo.mSrcCrop.CropH) {
        MY_LOGD("    SrcCrop: F(%d, %d, %d, %d), I(%d, %d, %d, %d)",
                portInfo.mSrcCrop.CropFloatX,
                portInfo.mSrcCrop.CropFloatY,
                portInfo.mSrcCrop.CropFloatW,
                portInfo.mSrcCrop.CropFloatH,
                portInfo.mSrcCrop.CropX,
                portInfo.mSrcCrop.CropY,
                portInfo.mSrcCrop.CropW,
                portInfo.mSrcCrop.CropH);
      } else {
        MY_LOGD("    SrcCrop is NULL!!");
      }
      // transform
      MY_LOGD("    Transform: %d", portInfo.mTransform);
    }
    // output
    MY_LOGD("=== Output section ===");
    const auto& vOut = frame.mvOut;
    for (auto j = vOut.begin(); j != vOut.end(); j++) {
      const auto& portInfo = *j;
      MY_LOGD("  Index of mvOut: %zu", j - vOut.begin());
      MY_LOGD("    PortIdx: %u", portInfo.mPortIdx);
      // buffer
      if (portInfo.mBuffer != nullptr) {
        MY_LOGD("    Buffer: %p, Size: %dx%d, Format: %x, PlaneCount: %zu",
                portInfo.mBuffer.get(),
                portInfo.mBuffer->getImgSize().w,
                portInfo.mBuffer->getImgSize().h,
                portInfo.mBuffer->getImgFormat(),
                portInfo.mBuffer->getPlaneCount());
        for (size_t k = 0; k < portInfo.mBuffer->getPlaneCount(); k++) {
          MY_LOGD("      BufferStridesInBytes(%zu): %zu",
                  k, portInfo.mBuffer->getBufStridesInBytes(k));
        }
      } else {
        CAM_ULOGME("[%s] Buffer is nullptr!!", __FUNCTION__);
      }
      // src crop
      if (portInfo.mSrcCrop.CropW && portInfo.mSrcCrop.CropH) {
        MY_LOGD("    SrcCrop: F(%d, %d, %d, %d), I(%d, %d, %d, %d)",
                portInfo.mSrcCrop.CropFloatX,
                portInfo.mSrcCrop.CropFloatY,
                portInfo.mSrcCrop.CropFloatW,
                portInfo.mSrcCrop.CropFloatH,
                portInfo.mSrcCrop.CropX,
                portInfo.mSrcCrop.CropY,
                portInfo.mSrcCrop.CropW,
                portInfo.mSrcCrop.CropH);
      } else {
        MY_LOGD("    SrcCrop is NULL!!");
      }
      // transform
      MY_LOGD("    Transform: %d", portInfo.mTransform);
    }
    // extra parameter
    MY_LOGD("=== ExtraParam section ===");
    const auto& vExtraParam = frame.mvExtraParam;
    for (auto j = vExtraParam.begin(); j != vExtraParam.end(); j++) {
      const auto& imgExtraParam = *j;
      const auto& id = imgExtraParam.mID;
      MY_LOGD("  Index of mvExtraParam: %zu", j - vExtraParam.begin());
      MY_LOGD("    ID idx: %d", id);
      // srz info
      if (id == NSImgStream::IMG_EXTRA_PARAM_ID_SRZ_INFO) {
        const auto& SRZInfo = imgExtraParam.mData.mSRZInfo;
        MY_LOGD("      "
                "SRZInfo: id(%u), ratio(%d), in(%u, %u), "
                "crop(%u, %u, %u, %u, %u, %u), out(%u, %u)",
                SRZInfo.srzId, SRZInfo.srzratio,
                SRZInfo.in_w, SRZInfo.in_h,
                SRZInfo.crop_x, SRZInfo.crop_y,
                SRZInfo.crop_floatX, SRZInfo.crop_floatY,
                SRZInfo.crop_w, SRZInfo.crop_h,
                SRZInfo.out_w, SRZInfo.out_h);
      } else if (id == NSImgStream::IMG_EXTRA_PARAM_ID_PQ_PORT_INFO) {
        const auto& PQInfo = imgExtraParam.mData.mPQPortInfo;
        MY_LOGD("      "
                "PQInfo.Wdmao: idx(%u), str(%lu), bypassCrop(%u)",
                PQInfo.mWdmaoPQIdx,
                PQInfo.mWdmaoUserString,
                PQInfo.mWdmaoBypassCrop);
        MY_LOGD("      "
                "PQInfo.Wroto: idx(%u), str(%lu), bypassCrop(%u)",
                PQInfo.mWrotoPQIdx,
                PQInfo.mWrotoUserString,
                PQInfo.mWrotoBypassCrop);
      }
    }
  }
}

}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam
