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
 * MediaTek Inc. (C) 2010. All rights reserved.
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

#include "pipeline/hwnode/PreProcNode/adapter/ExtendRaw/ExtendRaw.h"

#include <mtkcam-core/feature/pputil/UserID_type.h>
#include <mtkcam-core/feature/pputil/TimerUtil.h>
#include <mtkcam-interfaces/utils/metadata/IMetadata.h>
#include <mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h>
#include <mtkcam-interfaces/utils/metadata/client/mtk_metadata_tag.h>
#include <mtkcam-interfaces/pipeline/stream/IStreamInfo.h>
#include <mtkcam-interfaces/utils/debug/Properties.h>

#include <memory>
#include <utility>
#include <vector>

#define LOG_TAG "MtkCam/RawProcNode/ExtendRaw"
#include "../../Log.h"
// CAM_ULOG_DECLARE_MODULE_ID(MOD_PREPROC_NODE);
#include "tuning_mapping/cam_idx_struct_ext.h"

namespace NSCam {
namespace v3 {
namespace pipeline {
namespace PreProc {


using NSCam::NSImgStream::IMG_RESIZE_ANYRATIO;
using NSCam::NSImgStream::IMG_RESIZE_DOWN2;
using NSCam::NSImgStream::IMG_RESIZE_DOWN4;
using NSCam::NSImgStream::ImgExtraParam;
using NSCam::NSImgStream::IMG_PORT_TIMGI;
using NSCam::NSImgStream::IMG_PORT_METAI;
using NSCam::NSImgStream::IMG_PORT_TYUVO;
using NSCam::NSImgStream::IMG_PORT_TYUV2O;
using NSCam::NSImgStream::IMG_PORT_TYUV3O;
using NSCam::NSImgStream::IMG_PORT_TYUV4O;
using NSCam::NSImgStream::IMG_PORT_TYUV5O;
using NSCam::NSImgStream::IMG_PORT_TMEO;
using NSCam::NSImgStream::IMG_PORT_UNKNOW;

#define PORT_IMGI IMG_PORT_TIMGI
#define PORT_METAI IMG_PORT_METAI
#define PORT_YUVO IMG_PORT_TYUVO
#define PORT_YUV2O IMG_PORT_TYUV2O
#define PORT_YUV3O IMG_PORT_TYUV3O
#define PORT_YUV4O IMG_PORT_TYUV4O
#define PORT_YUV5O IMG_PORT_TYUV5O
#define PORT_MEO IMG_PORT_TMEO
#define PORT_UNKNOWN IMG_PORT_UNKNOW

#define EXTRAW_USERNAME "EXTRAW"


bool ExtendRaw::isSupportAPUDC(int format) {
#if SUPPORT_XTRAW == 1
  return true;
#endif
  return false;
}

int32_t ExtendRaw::init(const InitParam& param) {
  FUNCTION_TRACE_NAME("extraw-init");
  int32_t ret = 0;
  char userName[8] = EXTRAW_USERNAME;
  auto& imageStreamInfoArr = param.imageStreamInfoMap.begin()->second;
  mInSize = imageStreamInfoArr[IMAGE_STREAM_IN]->getImgSize();

#if SUPPORT_R2Y_3RD == 1
  mStage = NSIspTuning::EStage_TR_R2Y_3rd;
#elif SUPPORT_XTRAW == 1
  mStage = isHalRawFormat(static_cast<EImageFormat>(
              imageStreamInfoArr[IMAGE_STREAM_IN]->getImgFormat()))?
              NSIspTuning::EStage_XTraw_3rd_Raw :
              NSIspTuning::EStage_XTraw_3rd;
#endif

  mpImgStream = IImgStream::createInstance(EIGHTCC(userName));
  ret = initImgStream(param);

  if (param.sensorIdList.size() == 0) {
    MY_LOGE("sensor list is empty");
    return -1;
  }

  for (auto& sensor : param.sensorIdList) {
    mHalIspMap.emplace(
      sensor,
      IHalISPAdapter::createInstance(sensor, PPUtil::UserID(userName).u64()));
  }

  mNDD = NSCam::TuningUtils::INdd::getInstance();
  if (mNDD == nullptr) {
    MY_LOGE("get NDD instance failed");
  }

  mOdtUtil = NSCam::TuningUtils::IOdtUtils::getInstance(param.sensorIdList[0]);
  if (mOdtUtil == nullptr) {
    MY_LOGE("get ODT instance failed");
  }

  initStreamIdMap(param);

  mNeedHistoryStt = param.mNeedHistoryStt;
  mpPreProcNotify = param.pPreProcNotify;

  mDebugDump =
    NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.extraw.dump", 0);
  mLogLevel =
    NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.extraw.log", 0);

  mPoolAllocFuture =
    std::async(std::launch::async, &ExtendRaw::initBufferPool, this);

  return ret;
}

int32_t ExtendRaw::initImgStream(const InitParam& param) {
  FUNCTION_TRACE_NAME("extraw-initImgStream");
  NSImgStream::ImgInitParam imgInitParam;

  if (!IMetadata::getEntry<MINT32>(&param.appConfig,
                                   MTK_POSTPROCDEV_VSE_PROCESSING_FPS,
                                   mFps)) {
    MY_LOGD("cannot get MTK_POSTPROCDEV_VSE_PROCESSING_FPS");
  }

  imgInitParam.mMaxFps = mFps;
  imgInitParam.mMaxInOutWidth = mInSize.w;
  imgInitParam.mMaxInOutHeight = mInSize.h;
  imgInitParam.mIsCapture = true;

  imgInitParam.mPriority = NSImgStream::IMG_PRIORITY_PREVIEW;

  int apuDCHint = 0;
  if (!IMetadata::getEntry<MINT32>(&param.appConfig,
                                   MTK_POSTPROCDEV_VSE_APU_DIRECT_COUPLE_HINT,
                                   apuDCHint)) {
    MY_LOGD("cannot get MTK_POSTPROCDEV_VSE_APU_DIRECT_COUPLE_HINT");
  } else {
    imgInitParam.mInitDLWKBuf = apuDCHint;
  }

  if (!mpImgStream->init(imgInitParam)) {
    MY_LOGE("ImgStream init failed");
    return -1;
  }

  return 0;
}

void ExtendRaw::initStreamIdMap(const InitParam& param) {
  auto& imageStreamInfoArr = param.imageStreamInfoMap.begin()->second;
  if (imageStreamInfoArr[IMAGE_STREAM_F0])
    mStreamIdMap[IMAGE_STREAM_F0] =
        imageStreamInfoArr[IMAGE_STREAM_F0]->getStreamId();
  if (imageStreamInfoArr[IMAGE_STREAM_F1])
    mStreamIdMap[IMAGE_STREAM_F1] =
        imageStreamInfoArr[IMAGE_STREAM_F1]->getStreamId();
  if (imageStreamInfoArr[IMAGE_STREAM_ME])
    mStreamIdMap[IMAGE_STREAM_ME] =
        imageStreamInfoArr[IMAGE_STREAM_ME]->getStreamId();
  if (imageStreamInfoArr[IMAGE_STREAM_HIGH_F0])
    mStreamIdMap[IMAGE_STREAM_HIGH_F0] =
        imageStreamInfoArr[IMAGE_STREAM_HIGH_F0]->getStreamId();
  if (imageStreamInfoArr[IMAGE_STREAM_HIGH_F1])
    mStreamIdMap[IMAGE_STREAM_HIGH_F1] =
        imageStreamInfoArr[IMAGE_STREAM_HIGH_F1]->getStreamId();
  if (imageStreamInfoArr[IMAGE_STREAM_HIGH_ME])
    mStreamIdMap[IMAGE_STREAM_HIGH_ME] =
        imageStreamInfoArr[IMAGE_STREAM_HIGH_ME]->getStreamId();
  if (imageStreamInfoArr[IMAGE_STREAM_FD])
    mStreamIdMap[IMAGE_STREAM_FD] =
        imageStreamInfoArr[IMAGE_STREAM_FD]->getStreamId();
}

bool ExtendRaw::initSttCli(const uint32_t sensorID) {
  FUNCTION_TRACE_NAME("extraw-initSttCli");
  static bool bInited = false;
  bool ret = true;
  if (!bInited) {
    mSttCli = SttCli::createInstance(
      EXTRAW_USERNAME, sensorID,
      [this] (eSttNotifyEvt evt) {
        switch (evt) {
          case STT_NOTIFY_WAIT_FINISH:
            MY_LOGE("SttCli called: evt(%d)", evt);
            mSttWaitFinishNotify.store(true);
            break;
          default:
            MY_LOGE("SttCli called: unknown evt(%d)", evt);
            break;
        }
      });

    if (mSttCli) {
      ret = SttCli::registerStt(mSttCli);
      bInited = true;
      MY_LOGD("initSttCli success");
    }
  }
  return ret;
}

int32_t ExtendRaw::start() {
  std::unique_lock<std::mutex> l(mMx);
  mClosed = false;
  return 0;
}

int32_t ExtendRaw::enque(uint32_t frameNo, const Request& request) {
  FUNCTION_TRACE_NAME("extraw-enque");
  if (mNeedHistoryStt) {
    if (!initSttCli(request.sensorId)) {  // need wait p2s init done
      MY_LOGE("init SttCli failed");
    }
  }
  {
    std::lock_guard<std::mutex> l(mMx);
    if (!mClosed) {
      processXTRAW(frameNo, request);
    } else {
      MY_LOGE("already stopped, should not enque");
    }
  }
  return 0;
}

bool ExtendRaw::processXTRAW(uint32_t frameNo, const Request& request) {
  FUNCTION_TRACE_ASYNC_BEGIN("processXTRAW", frameNo);
  FUNCTION_TRACE_ASYNC_BEGIN("processXTRAW_SW", frameNo);
  if (mPoolAllocFuture.valid()) {
    FUNCTION_TRACE_NAME("wait for buffer alloc done");
    mPoolAllocFuture.get();
  }

  bool isADL = false;
  bool isNDD = mNDD && mNDD->is_enable_ndd();

  std::shared_ptr<NSImgStream::ImgParams> imgParams =
    std::make_shared<NSImgStream::ImgParams>();

  int64_t token = -1;
  if (!IMetadata::getEntry<MINT64>(
        request.appControl,
        MTK_POSTPROCDEV_VSE_APU_DIRECT_COUPLE_TOKEN_ID, token)) {
      MY_LOGD("cannot get MTK_POSTPROCDEV_VSE_APU_TOKEN_ID");
  } else {
    isADL = true;
  }

  bool needDBGO = (isADL && (mDebugDump || isNDD));

  if (!IMetadata::getEntry<MINT32>(request.halControl,
                                   MTK_NDD_ACTION_VALUE,
                                   mTuningAction)) {
    MY_LOGW("get MTK_NDD_ACTION_VALUE failed");
  }

  // MCNR CShot set tuning feature as preview
  if (mTuningAction == static_cast<uint32_t>(NSIspTuning::EAction_Capture)) {
    if (IMetadata::setEntry<MINT64>(
          request.halControl, MTK_TUNING_FEATURE_CAPTURE_HINT,
          NSIspTuning::EFeature_Preview) == METADATA_OK) {
      MY_LOGD("MCNR CShot set preview feature to metadata");
    } else {
      MY_LOGE("Failed to set tuning feature");
    }
  }

#define BUF(type) request.imageBufferArr[IMAGE_STREAM_##type]
#define CROP(type) getCrop(request, IMAGE_STREAM_##type)

  // input buffer
  auto in = request.imageBufferArr[IMAGE_STREAM_IN];
  // ratio
  auto ratio_high_f0 = IMG_RESIZE_ANYRATIO;
  auto ratio_high_f1 = getResizeRatio(BUF(HIGH_F0), BUF(HIGH_F1));
  auto ratio_high_me = IMG_RESIZE_ANYRATIO;
  auto ratio_f0      = IMG_RESIZE_ANYRATIO;
  auto ratio_f1      = getResizeRatio(BUF(F0), BUF(F1));
  auto ratio_me      = IMG_RESIZE_ANYRATIO;
  auto ratio_fd      = IMG_RESIZE_ANYRATIO;

  OutputInfo highF0Info { BUF(HIGH_F0), CROP(HIGH_F0), ratio_high_f0 };
  OutputInfo highF1Info { BUF(HIGH_F1), CROP(HIGH_F1), ratio_high_f1 };
  OutputInfo highMeInfo { BUF(HIGH_ME), CROP(HIGH_ME), ratio_high_me };
  OutputInfo f0Info     {      BUF(F0),      CROP(F0),      ratio_f0 };
  OutputInfo f1Info     {      BUF(F1),      CROP(F1),      ratio_f1 };
  OutputInfo meInfo     {      BUF(ME),      CROP(ME),      ratio_me };
  OutputInfo fdInfo     {      BUF(FD),      CROP(FD),      ratio_fd };

  ExtendRawPort yuvo  { PORT_YUVO };
  ExtendRawPort yuv2o { PORT_YUV2O };
  ExtendRawPort yuv3o { PORT_YUV3O };
  ExtendRawPort yuv4o { PORT_YUV4O };
  ExtendRawPort meo   { PORT_MEO };

  ExtendRawPort* availPorts[] = {
    &yuvo,   // high quality, no resizer
    &yuv2o,  // high quality
    &yuv3o,
    &yuv4o,
    &meo,  // high quality
  };

  int portNum = sizeof(availPorts)/sizeof(ExtendRawPort*);

  auto addOutput = [] (OutputInfo& output, ExtendRawPort& port) {
    if (output.buffer)
      port.outputs.push(output);
  };

  if (!needResize(highF0Info)) {
    addOutput(highF0Info, yuvo);
    addOutput(highF1Info, yuv2o);
  } else {
    addOutput(highF0Info, yuv3o);
    addOutput(highF1Info, yuv4o);
  }
  addOutput(f0Info, yuv3o);
  addOutput(f1Info, yuv4o);
  addOutput(highMeInfo, meo);
  addOutput(meInfo, meo);
  addOutput(fdInfo, meo);

  int frameIdx = 0;
  bool remaining = true;
  while (remaining) {
    remaining = false;

    imgParams->mvFrameParams.emplace_back();
    auto& frame = imgParams->mvFrameParams.back();
    initFrameParams(frame, request);
    if (frameIdx == 0 && token != -1)
      frame.mDCinfo.mtoken = token;

    for (int i = 0; i < portNum; i++) {
      if (availPorts[i]->outputs.size()) {
        auto output = availPorts[i]->outputs.front();
        prepareOutputPort(frame, availPorts[i]->port, output);
        availPorts[i]->outputs.pop();
        if (availPorts[i]->outputs.size())
          remaining = true;
      }
    }

    auto input = in->getPtr();
    if (frameIdx > 0) {
      auto& prevFrame = imgParams->mvFrameParams[frameIdx - 1];
      input = refineInput(prevFrame, frame);
    }
    frame.mNddData.layer = frameIdx;
    prepareInputPort(frame, PORT_IMGI, input);
    frameIdx++;
  }

  TuningInfo tuningInfo;
  tuningInfo.batchNum = imgParams->mvFrameParams.size();
  if (!getTuning(request, tuningInfo)) {
    MY_LOGE("get p2 tuning failed");
  }

  for (int i = 0; i < tuningInfo.batchNum; i++) {
    prepareInputPort(
      imgParams->mvFrameParams[i], PORT_METAI, tuningInfo.tuningBufSet[i]);
  }

  Result result;
  ExtendRawEnqData* enqData = new ExtendRawEnqData {
                                .frameNo = frameNo,
                                .extendRaw = this,
                                .request = request,
                                .result = result,
                                .tuningInfo = tuningInfo,
                              };
  imgParams->mFps = mFps;
  if (mTuningAction == static_cast<uint32_t>(NSIspTuning::EAction_Capture))
    imgParams->mHWSharing = true;
  imgParams->mRequestNo = frameNo;
  imgParams->mFrameNo = frameNo;
  imgParams->mpCookie = reinterpret_cast<void*>(enqData);
  imgParams->mpfnCB = onImgStreamCallbackAsync;
  dumpImgParam(*imgParams);
  FUNCTION_TRACE_ASYNC_END("processXTRAW_SW", frameNo);
  FUNCTION_TRACE_ASYNC_BEGIN("processXTRAW_HW", frameNo);
  if (!mpImgStream->enque(imgParams)) {
    MY_LOGW("ImgStream enque fail");
  }

  return true;
}

void ExtendRaw::initFrameParams(
  FrameParams& frameParams, const Request& request) {
  MINT64 timestamp = -1;
  if (!IMetadata::getEntry<MINT64>(request.halControl,
        MTK_P1NODE_FRAME_START_TIMESTAMP, timestamp)) {
    MY_LOGD("cannot get MTK_P1NODE_FRAME_START_TIMESTAMP");
  }

  NddData nddData;
  setNDDData(nddData, request);

  frameParams.mTimestamp = timestamp;
  frameParams.mNddData = nddData;
  frameParams.mNddData.stage = mStage;
  frameParams.mCategory = eCategory::kSTREAMING;
  frameParams.mScenPath = NSImgStream::IMG_SCENARIO_NORMAL;
}

void ExtendRaw::prepareInputPort(FrameParams& frame,
                                 IMG_PORT portIdx,
                                 std::shared_ptr<IImageBuffer> buffer) {
  auto frameNo = frame.mNddData.frameNo;
  auto module = getModule(portIdx);
  auto layer = frame.mNddData.layer;
  if ( mOdtUtil->is_enable(frameNo, module, mStage, layer, mTuningAction)
      && buffer ) {
    auto info = mOdtUtil->get_cfg_info(
                  frameNo, module, mStage, layer, mTuningAction);

    buffer->unlockBuf(EXTRAW_USERNAME);
    if (!buffer->loadFromFile(info.file_path.c_str())) {
      MY_LOGE("loadFromFile(%s) failed", info.file_path.c_str());
    }
    const auto usage = (mcam::eBUFFER_USAGE_SW_READ_OFTEN |
                        mcam::eBUFFER_USAGE_SW_WRITE_OFTEN |
                        mcam::eBUFFER_USAGE_HW_CAMERA_READWRITE);
    buffer->lockBuf(EXTRAW_USERNAME, usage);
    buffer->syncCache(mcam::eCACHECTRL_FLUSH);

    MY_LOGD("frame: %d, module: %d, stage: %d, layer: %d, action: %d, "
            "load buffer from %s",
             frameNo, module, mStage, layer, mTuningAction,
             info.file_path.c_str());
  }

  PortInfo input;
  input.mPortIdx = portIdx;
  input.mBuffer = buffer;
  input.mResizeInfo.mResizeRatio = IMG_RESIZE_ANYRATIO;
  frame.mvIn.push_back(input);
}

void ExtendRaw::prepareOutputPort(FrameParams& frame,
                                  IMG_PORT portIdx,
                                  const OutputInfo& outInfo) {
  if (outInfo.buffer->getPtr() == nullptr)
    return;

  PortInfo output;
  output.mPortIdx = portIdx;
  output.mBuffer = outInfo.buffer->getPtr();
  output.mResizeInfo.mResizeRatio = outInfo.ratio;
  if (portIdx != PORT_YUV4O) {
    output.mSrcCrop.CropX = outInfo.crop.p.x;
    output.mSrcCrop.CropY = outInfo.crop.p.y;
    output.mSrcCrop.CropW = outInfo.crop.s.w;
    output.mSrcCrop.CropH = outInfo.crop.s.h;
  }
  frame.mvOut.push_back(output);
}

std::shared_ptr<IImageBuffer> ExtendRaw::refineInput(
  FrameParams& prev, FrameParams& curr) {
  auto currMaxSize = MSize(0, 0);
  for (auto& out : curr.mvOut) {
    if (out.mBuffer->getImgSize().w > currMaxSize.w) {
      currMaxSize = out.mBuffer->getImgSize();
    }
  }
  for (auto rit = prev.mvOut.rbegin(); rit < prev.mvOut.rend(); ++rit) {
    if (rit->mPortIdx == PORT_YUVO ||
        rit->mPortIdx == PORT_YUV2O ||
        rit->mPortIdx == PORT_YUV3O ||
        rit->mPortIdx == PORT_YUV4O) {
      if (rit->mBuffer->getImgSize().w > currMaxSize.w) {
        return rit->mBuffer;
      }
    }
  }
  return nullptr;
}

bool ExtendRaw::needResize(OutputInfo& output) {
  if (output.buffer)
    return output.buffer->getImgSize() != mInSize;
  else
    return false;
}

IMG_RESIZE_RATIO ExtendRaw::getResizeRatio(IImageBuffer* f0, IImageBuffer* f1) {
  if (!f0 || !f1)
    return IMG_RESIZE_ANYRATIO;

  IMG_RESIZE_RATIO ratio =
    ((f0->getImgSize().w / f1->getImgSize().w) <= 2) ?
      IMG_RESIZE_DOWN2 : IMG_RESIZE_DOWN4;
  return ratio;
}

int32_t ExtendRaw::stop() {
  std::unique_lock<std::mutex> l(mMx);
  mClosed = true;
  MY_LOGD("stop -");
  return 0;
}

int32_t ExtendRaw::uninit() {
  if (mpImgStream)
    mpImgStream->uninit();

  if (mSttCli) {
    SttCli::unregisterStt(mSttCli);
  }
  MY_LOGD("uninit -");
  return 0;
}

MRect ExtendRaw::getCrop(
  const Request& request, const IMAGE_STREAM streamType) {
  MRect crop = MRect(MPoint(0, 0), mInSize);
  if (mStreamIdMap[streamType] &&
      request.cropMap.count(mStreamIdMap[streamType])) {
    crop = request.cropMap.at(mStreamIdMap[streamType]);
    if (!isValidCrop(crop)) {
      crop = MRect(MPoint(0, 0), mInSize);
    }
  }
  return crop;
}

void ExtendRaw::onImgStreamCallbackAsync(
  const std::shared_ptr<const NSImgStream::ImgParams> param) {
  ExtendRawEnqData* enqData =
    reinterpret_cast<ExtendRawEnqData*>(param->mpCookie);
  auto frameNo = enqData->frameNo;

  FUNCTION_TRACE_ASYNC_END("processXTRAW_HW", frameNo);
  MY_LOGD("frameNo %d callback from ImgStream", frameNo);

  auto& extendRaw = enqData->extendRaw;

  if (extendRaw->mNDD && extendRaw->mNDD->is_enable_ndd()) {
    extendRaw->dumpNDD(*param);
  }

  if (extendRaw->mDebugDump) {
    extendRaw->dumpP2IO(*param);
  }

  for (auto& tuningBuf : enqData->tuningInfo.tuningBufSet) {
    if (tuningBuf) {
      tuningBuf->unlockBuf("extRaw");
      extendRaw->mTuningBufPool->returnBuffer(std::move(tuningBuf));
    }
  }

  if (enqData->dbgBuf) {
    enqData->dbgBuf->unlockBuf("extRaw");
  }

  auto& result = enqData->result;
  result.status = OK;
  result.pAppRes = enqData->request.appControl;
  result.pHalRes = enqData->request.halControl;

  if (extendRaw->mpPreProcNotify != nullptr) {
    extendRaw->mpPreProcNotify->dequeTask(frameNo, result);
    MY_LOGD("frameNo %d deque", frameNo);
  }


  delete enqData;
  FUNCTION_TRACE_ASYNC_END("processXTRAW", frameNo);
}

inline bool ExtendRaw::isValidCrop(const MRect& crop) {
  bool ret = true;

  if (crop.p.x < 0 || crop.p.x > mInSize.w)
    ret = false;

  if (crop.p.y < 0 || crop.p.y > mInSize.h)
    ret = false;

  if (crop.s.w <= 0 || crop.s.w > mInSize.w)
    ret = false;

  if (crop.s.h <= 0 || crop.s.h > mInSize.h)
    ret = false;

  if (!ret)
    MY_LOGW("invalid crop (%d,%d)(%dx%d), inSize: %dx%d",
             crop.p.x, crop.p.y, crop.s.w, crop.s.h,
             mInSize.w, mInSize.h);

  return ret;
}

bool ExtendRaw::getTuning(const Request& request,
                          TuningInfo& tuningInfo) {
  FUNCTION_TRACE_NAME("extraw-getTuning");
  bool ret = true;

  auto& pHalIsp = mHalIspMap[request.sensorId];
  if (!pHalIsp) {
    MY_LOGE("cannot find halIsp instance with sensorId: %d", request.sensorId);
    return false;
  }

  std::vector<mtk_imgsys_halisp_config> tuning_config_set;
  mtk_halisp_metaset inMeta;
  mtk_halisp_metaset p2InMeta;
  mtk_halisp_metaset outMeta;
  mtk::isphal::IspTuningStatisticsP2 inStt;
  SttResult sttResult;
  if (mNeedHistoryStt && mSttCli && !mSttWaitFinishNotify.load()) {
    sttResult = mSttCli->acquire();
    if (sttResult.valid) {
      inStt.imgsys_statistics = toISPHalBuffer(sttResult.pTrawStt);
    }
  }

  mtk::isphal::IspTuningControl tuningControl = {
    .stage = mStage,
    .action = static_cast<uint32_t>(mTuningAction)
  };

  inMeta.halMeta = request.halControl;
  inMeta.appMeta = request.appControl;

  IMetadata p2HalMeta, p2AppMeta;
  p2InMeta.halMeta = &p2HalMeta;
  p2InMeta.appMeta = &p2AppMeta;

  IMetadata outHalMeta, outAppMeta;
  outMeta.halMeta = &outHalMeta;
  outMeta.appMeta = &outAppMeta;

  for (int i = 0; i < tuningInfo.batchNum; ++i) {
    auto tuningBuf = mTuningBufPool->acquireBuffer();
    tuningBuf->lockBuf("extRaw",
                        mcam::eBUFFER_USAGE_SW_READ_OFTEN |
                        mcam::eBUFFER_USAGE_SW_WRITE_OFTEN |
                        mcam::eBUFFER_USAGE_HW_CAMERA_READWRITE);

    mtk::isphal::IspTuningBufferP2 tuningOut;
    tuningOut.p2_meta_buffer = toISPHalBuffer(tuningBuf.get());

    mtk_imgsys_halisp_config config = {
      .control_imgsys = p2InMeta,
      .tuning_control = tuningControl,
      .tuning_statistics = inStt,
      .tuning_data = tuningOut
    };
    tuning_config_set.push_back(config);
    tuningInfo.tuningBufSet.push_back(tuningBuf);
  }

  ret = (0 != pHalIsp->batchImgSysMetaTuning(
                inMeta, tuning_config_set, &outMeta));
  if (mSttCli)
    mSttCli->release(sttResult);

  return ret;
}

mtk::isphal::Buffer ExtendRaw::toISPHalBuffer(const mcam::IImageBuffer* img) {
  mtk::isphal::Buffer buffer;
  if (img) {
    buffer = mtk::isphal::Buffer(img->getBufVA(0), img->getFD(),
                                 img->getBufOffsetInBytes(0),
                                 img->getBufSizeInBytes(0),
                                 static_cast<NSCam::EImageFormat>(
                                   img->getImgFormat()));
  }
  return buffer;
}

void ExtendRaw::setNDDData(NddData &nddData, const Request& req) {
  auto pMeta = req.halControl;
  auto sensorId = req.sensorId;

  if (mNDD && pMeta) {
    auto category = eCategory::kSTREAMING;
    mNDD->query_ndd_info(*pMeta, category, nddData);
    nddData.sensorId = static_cast<eSensorId>(sensorId);
    if (mNDD->is_enable_ndd())
      mNDD->dump_buffer(*pMeta);
  }

  // MY_LOGI("ndd control: %d, sensorId: %d, action: %d",
  //          nddControl, sensorId, nddData.action);
}

void ExtendRaw::initBufferPool() {
  FUNCTION_TRACE_NAME("extraw-initBufferPool");
  if (mHalIspMap.begin() != mHalIspMap.end() && mHalIspMap.begin()->second) {
    mtk_isp_buf_info info;
    mtk::isphal::size inSize;
    inSize.width = mInSize.w;
    inSize.height = mInSize.h;
    mHalIspMap.begin()->second->queryISPBufferInfo(&info, inSize);
    mTunSize = info.imgsys_capture_meta_size;
  }

  ImageBufferPool::PoolConfig poolConfig;
  poolConfig.mClientName = "ExtRaw";
  poolConfig.mBufName = "tun";
  poolConfig.format = NSCam::eImgFmt_ISP_TUNING;
  poolConfig.size = MSize(mTunSize, 1);
  poolConfig.poolSize = 5;
  mTuningBufPool = ImageBufferPool::create(poolConfig);

  mTuningBufPool->alloc();
}

void ExtendRaw::dumpNDD(NddData &nddData, const PortInfo& portInfo) {
  eModule module = getModule(portInfo.mPortIdx);

  MY_LOGD_IF(mLogLevel,
            "DumpNDD eModule:%d, NDDData(sensorId:%d, stage:%d, layer:%d, "
            "requestNo:%d, frameNo:%d, userStr:%s, timestamp:%d)",
            module, nddData.sensorId, nddData.stage, nddData.layer,
            nddData.requestNo, nddData.frameNo, nddData.userstring.c_str(),
            nddData.timestamp);
  NDD_DUMP(eCategory::kSTREAMING, module, nddData, portInfo.mBuffer.get());
}

void ExtendRaw::dumpNDD(const NSImgStream::ImgParams& params) {
  auto& frameParams = params.mvFrameParams;
  for (auto& f : frameParams) {
    auto nddData = f.mNddData;
    nddData.stage = mStage;

    auto in = f.mvIn;
    for (auto& i : in) {
      if (i.mBuffer) {
        dumpNDD(nddData, i);
      }
    }

    auto out = f.mvOut;
    for (auto& o : out) {
      if (o.mBuffer) {
        dumpNDD(nddData, o);
      }
    }
  }
}

void ExtendRaw::dumpP2IO(const NSImgStream::ImgParams& params) {
  auto frameNo = params.mFrameNo;
  auto& frameParams = params.mvFrameParams;
  for (auto& f : frameParams) {
    auto out = f.mvOut;

    for (auto& o : out) {
      if (o.mBuffer) {
        auto fmt = o.mBuffer->getImgFormat();

        char path[256] = {};
        if (0 > snprintf(path, sizeof(path),
            "/data/vendor/camera_dump/extraw-%04d-%s-PW%dx%d-%lu.%s",
            frameNo,
            portIdxToName((NSImgStream::IMG_PORT)o.mPortIdx),
            o.mBuffer->getImgSize().w, o.mBuffer->getImgSize().h,
            o.mBuffer->getBufStridesInBytes(0),
            Utils::Format::queryImageFormatName(fmt).c_str())) {
          MY_LOGW("snprintf failed");
        }

        o.mBuffer->saveToFile(path);
        MY_LOGD("dump req %d, img: %s", frameNo, path);
      }
    }

    auto in = f.mvIn;
    for (auto& i : in) {
      if (i.mBuffer) {
        auto fmt = i.mBuffer->getImgFormat();

        char path[256] = {};
        if (0 > snprintf(path, sizeof(path),
            "/data/vendor/camera_dump/extraw-%04d-%s-PW%dx%d-%lu.%s",
            frameNo,
            portIdxToName((NSImgStream::IMG_PORT)i.mPortIdx),
            i.mBuffer->getImgSize().w, i.mBuffer->getImgSize().h,
            i.mBuffer->getBufStridesInBytes(0),
            Utils::Format::queryImageFormatName(fmt).c_str())) {
          MY_LOGW("snprintf failed");
        }

        i.mBuffer->saveToFile(path);
        MY_LOGD("dump req %d, img: %s", frameNo, path);
      }
    }
  }
}

void ExtendRaw::dumpImgParam(const NSImgStream::ImgParams& params) {
  std::stringstream ss;
  auto frameNo = params.mFrameNo;
  auto& frameParams = params.mvFrameParams;
  for (int index = 0; index < frameParams.size(); ++index) {
    ss << "f" << index << " ";
    auto& f = frameParams[index];
    auto in = f.mvIn;
    for (auto& i : in) {
      if (i.mBuffer) {
        ss << "[ port: " << portIdxToName(i.mPortIdx)
           << ", buffer: 0x" << std::hex << i.mBuffer << std::dec
           << "(" << i.mBuffer->getImgSize().w << "x"
           << i.mBuffer->getImgSize().h
           << "/" << i.mBuffer->getBufStridesInBytes(0)
           << ") fmt: " << i.mBuffer->getImgFormat()
           << ", crop (" << i.mSrcCrop.CropX << "," << i.mSrcCrop.CropY << ")"
           << i.mSrcCrop.CropW << "x" << i.mSrcCrop.CropH
           << ", ratio: " << ratioToName(i.mResizeInfo.mResizeRatio) << " ] ";
      }
    }

    auto out = f.mvOut;
    for (auto& o : out) {
      if (o.mBuffer) {
        ss << "[ port: " << portIdxToName(o.mPortIdx)
           << ", buffer: 0x" << std::hex << o.mBuffer << std::dec
           << "(" << o.mBuffer->getImgSize().w << "x"
           << o.mBuffer->getImgSize().h
           << "/" << o.mBuffer->getBufStridesInBytes(0)
           << ") fmt: " << o.mBuffer->getImgFormat()
           << ", crop (" << o.mSrcCrop.CropX << "," << o.mSrcCrop.CropY << ")"
           << o.mSrcCrop.CropW << "x" << o.mSrcCrop.CropH
           << ", ratio: " << ratioToName(o.mResizeInfo.mResizeRatio) << " ] ";
      }
    }
  }
  MY_LOGD("frameNo:%d, fps(%u), HWSharing(%d), %s",
          frameNo, params.mFps, params.mHWSharing, ss.str().c_str());
}

inline eModule ExtendRaw::getModule(int32_t portIdx) {
  switch (portIdx) {
    case PORT_IMGI:
      return eModule::kIMGI_T1;
    case PORT_YUVO:
      return eModule::kYUVO_T1;
    case PORT_YUV2O:
      return eModule::kYUVO_T2;
    case PORT_YUV3O:
      return eModule::kYUVO_T3;
    case PORT_YUV4O:
      return eModule::kYUVO_T4;
    case PORT_MEO:
      return eModule::kXTMEO;
    default:
      return eModule::kDEBUGPORT;
  }
}

inline const char* ExtendRaw::portIdxToName(int32_t portIdx) {
  switch (portIdx) {
    case PORT_IMGI:
      return "PORT_IMGI";
    case PORT_METAI:
      return "PORT_METAI";
    case PORT_YUVO:
      return "PORT_YUVO";
    case PORT_YUV2O:
      return "PORT_YUV2O";
    case PORT_YUV3O:
      return "PORT_YUV3O";
    case PORT_YUV4O:
      return "PORT_YUV4O";
    case PORT_MEO:
      return "PORT_MEO";
    default:
      return "unknown";
  }
}

inline const char* ExtendRaw::ratioToName(IMG_RESIZE_RATIO ratio) {
  switch (ratio) {
    case IMG_RESIZE_ANYRATIO:
      return "ANYRATIO";
    case IMG_RESIZE_DOWN2:
      return "DOWN2";
    case IMG_RESIZE_DOWN4:
      return "DOWN4";
    default:
      return "unknown";
  }
}

std::shared_ptr<ImageBufferPool> ImageBufferPool::create(PoolConfig config) {
  return std::make_shared<ImageBufferPool>(config);
}

ImageBufferPool::ImageBufferPool(PoolConfig config) {
  mConfig = config;
}

void ImageBufferPool::alloc() {
  std::unique_lock<std::mutex> _l(mLock);
  PPUtil::Timer timer;
  timer.start();

  mcam::IImageBufferAllocator::ImgParam imgParam(
      mConfig.format, mConfig.size,
      (mcam::eBUFFER_USAGE_HW_CAMERA_READ | mcam::eBUFFER_USAGE_SW_MASK));

  imgParam.strideAlignInByte = mConfig.strideAlignInByte;
  imgParam.dmaAddrEarlyMap = mcam::eImgsysEarlyMap;

  for (int i = 0; i < mConfig.poolSize; i++) {
    auto imgBuf = mcam::IImageBufferAllocator::alloc(
                    mConfig.mClientName.c_str(),
                    mConfig.mBufName.c_str(), imgParam);
    mBuffers.push_back(imgBuf);
  }

  auto elapsed = timer.getRunningMS();
  MY_LOGI("allocate buffer(%s-%s) done in %u ms",
        mConfig.mClientName.c_str(), mConfig.mBufName.c_str(), elapsed);
}

std::shared_ptr<IImageBuffer> ImageBufferPool::acquireBuffer(
  uint32_t timeoutMs) {
  std::unique_lock<std::mutex> _l(mLock);

  PPUtil::Timer timer;
  timer.start();

  std::shared_ptr<mcam::IImageBuffer> buf = nullptr;

  if (mBuffers.size() > 0) {
    buf = mBuffers.back();
    mBuffers.pop_back();
  } else {
    do {
      mCond.wait_for(_l, std::chrono::milliseconds(timeoutMs),
                    [&] { return (mBuffers.size() > 0); });

      if (mBuffers.size() > 0) {
        buf = mBuffers.back();
        mBuffers.pop_back();
      } else {
        MY_LOGW("acquire buffer(%s-%s) timeout %d ms, retry",
              mConfig.mClientName.c_str(), mConfig.mBufName.c_str(), timeoutMs);
      }
    } while (buf == nullptr);
  }
  auto elapsed = timer.getRunningMS();
  MY_LOGI("acquire buffer(%s-%s) %p in %u ms, avail buf: (%zu/%zu)",
        mConfig.mClientName.c_str(), mConfig.mBufName.c_str(),
        buf.get(), elapsed, mBuffers.size(),
        mConfig.poolSize);
  return buf;
}

void ImageBufferPool::returnBuffer(std::shared_ptr<IImageBuffer>&& buffer) {
  {
    std::unique_lock<std::mutex> _l(mLock);
    mBuffers.push_back(buffer);
  }
  mCond.notify_all();
}

void ImageBufferPool::waitUntilAllocDone() {
}

};  // namespace PreProc
};  // namespace pipeline
};  // namespace v3
};  // namespace NSCam
