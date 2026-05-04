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

#define PIPE_CLASS_TAG "WPEWarpStream"

#include "featurePipe/streaming/WPEWarpStream.h"

#include <sys/prctl.h>
#include <time.h>
#include <unistd.h>

#include <algorithm>
#include <cstdlib>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "DebugControl.h"
#include "StreamingFeature_Common.h"
#include "featurePipe/core/include/PipeLog.h"
#include "isp_tuning/isp_tuning.h"
#include "mtkcam-core/feature/utils/p2/P2Util.h"
#include "mtkcam-core/hw/imgstream/ImgPortDef.h"
#include "mtkcam-core/hw/imgstream/ImgWpeDef.h"
#include "mtkcam-core/hw/imgstream/eightcc.h"
#include "mtkcam-interfaces/isphal/IHalISPAdapter.h"
#include "p2g/wrapper/StageUtil.h"
#include "p2g/p2gMgr/PrintQ.h"
#define PIPE_TRACE TRACE_WPE_WARP_STREAM_BASE

CAM_ULOG_DECLARE_MODULE_ID(MOD_FPIPE_STREAMING);

#define NAME_WARP_P "warp_p"
#define NAME_WARP_R "warp_r"
#define DRV_USR_NAME_P ::EIGHTCC(NAME_WARP_P)
#define DRV_USR_NAME_R ::EIGHTCC(NAME_WARP_R)

#define WPE_NORMAL_STREAM_NAME "WPEWarpStream"

#define PORTID_IN 0
#define PORTID_OUT 1

using NSCam::NSImgStream::IImgStream;
using NSCam::NSImgStream::ImgInitParam;
using NSCam::NSImgStream::WPEInfo;
using std::shared_ptr;

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {

WPEWarpStream* WPEWarpStream::createInstance(const ImgInitParam& initParam) {
  TRACE_FUNC_ENTER();
  TRACE_FUNC_EXIT();
  return new WPEWarpStream(initParam);
}

WPEWarpStream::WPEWarpStream(const ImgInitParam& initParam) {
  TRACE_FUNC_ENTER();
  mInitParam = initParam;
  TRACE_FUNC_EXIT();
}

WPEWarpStream::~WPEWarpStream() {
  TRACE_FUNC_ENTER();
  TRACE_FUNC_EXIT();
}

MBOOL WPEWarpStream::init(const MUINT32& sensorIdx,
                          const MUINT32& timerIdx,
                          const MSize& maxImageSize,
                          const MSize& maxWarpSize,
                          bool isPreview) {
  TRACE_FUNC_ENTER();
  (void)(maxImageSize);
  (void)(maxWarpSize);
  MBOOL ret = MFALSE;
  MY_LOGI("create & init IImgStream ++");
  P2_CAM_TRACE_BEGIN(TRACE_DEFAULT, "WpeWarpStream:init");
  mIsPreview = isPreview;
  setHwAsyncTag();
  if (mImgStream == NULL) {
    mImgStream = mIsPreview ?
      NSImgStream::IImgStream::createInstance(DRV_USR_NAME_P) :
      NSImgStream::IImgStream::createInstance(DRV_USR_NAME_R);
    if (mImgStream == NULL) {
      MY_LOGE("Cannot create IImgStream for WPE");
    } else {
      ret = mImgStream->init(mInitParam);
    }
  }
  P2_CAM_TRACE_END(TRACE_DEFAULT);
  MY_LOGI("create & init IImgStream --");

#if USE_WPE_STAND_ALONE
  if (mProcessThread == NULL) {
    mProcessThread = std::make_shared<ProcessThread>(timerIdx,
      mInitParam.mMaxFps, mInitParam.mMaxInOutWidth,
      mInitParam.mMaxInOutHeight);
    mProcessThread->run("Cam@fpipe.wpe.mdp");
  }
#endif

  if (mTuningPool == NULL) {
    shared_ptr<IHalISPAdapter> ispHal =
        mtk::ispcf::IHalISPAdapter::createInstance(sensorIdx,
                                                   DEFAULT_USER_ID);
    if (ispHal == NULL) {
      MY_LOGF("ispHal is null");
    }

    mtk_isp_buf_info ispHalInfo;
    ispHal->queryISPBufferInfo(&ispHalInfo);
    auto tunBufSize = ispHalInfo.imgsys_streaming_meta_size;
    mTuningPool = createTunPool("WPEMDPTunBuf", MSize(tunBufSize, 1));
    mIspHalMap[sensorIdx] = ispHal;
    MY_LOGD("mTuningPool %p, imgsys_streaming_meta_size %d", mTuningPool.get(),
            (int)tunBufSize);
  }

  TRACE_FUNC_EXIT();
  return ret;
}

MVOID WPEWarpStream::uninit() {
  TRACE_FUNC_ENTER();
  if (mImgStream) {
    this->waitImgStreamBaseDone();
    mImgStream->uninit();
    mImgStream = NULL;
  }

  if (mProcessThread != NULL) {
    mProcessThread->signalStop();
    mProcessThread->join();
    mProcessThread = NULL;
  }

  if (mTuningPool != NULL) {
    IBufferPool::destroy(mTuningPool);
    mTuningPool = NULL;
  }

  TRACE_FUNC_EXIT();
}

MBOOL WPEWarpStream::enque(const std::shared_ptr<WarpParam>& warpParam) {
  TRACE_FUNC_ENTER();
  MBOOL ret = MFALSE;
  if (mImgStream) {
    if (mProcessThread != NULL && warpParam->mByPass) {
      warpParam->mResult = MTRUE;
      mProcessThread->threadEnque(warpParam);
    } else {
      auto imgParam = std::make_shared<NSImgStream::ImgParams>();
      WPEEnqueData data(warpParam);
      data.mWPEObj = std::make_shared<WPEObj>();
      prepareImgParams(imgParam, data);
      if (warpParam->mRequest->mLog.getLogLevel()) {
        P2G::printQ(warpParam->mRequest->mLog, imgParam);
      }
      P2_CAM_TRACE_ASYNC_BEGIN(TRACE_DEFAULT,
                               mHwAsyncTag.c_str(),
                               warpParam->mRequest->mMWFrameNo);
      this->enqueImgStreamBase(mImgStream, imgParam, data);
    }

    ret = MTRUE;
  }

  TRACE_FUNC_EXIT();
  return ret;
}

std::list<unsigned>
WPEWarpStream::getTokenList(const P2G::LazyFenceList& hwFencelist) {
  std::list<unsigned> tokenList;
  for (size_t i = 0 ; i < hwFencelist.size() ; i++) {
    const P2G::LazyHwFence& hwFence = hwFencelist[i];
    if (hwFence) {
      tokenList.push_back(hwFence->getToken());
    }
  }
  return tokenList;
}

MVOID WPEWarpStream::prepareImgParams(
                std::shared_ptr<NSImgStream::ImgParams>& param,
                WPEEnqueData& data) {
  TRACE_FUNC_ENTER();

  RequestPtr request = data.mWarpParam->mRequest;
  NSImgStream::FrameParams fparam;
  setBasic(fparam, data.mWarpParam);
  setInBuffer(fparam, data.mWarpParam);
  setWPEImgParams(fparam, data.mWPEObj->mWPEInfo, data.mWarpParam);
  param->mFps = data.mWarpParam->mScenarioFPS;
  const auto& log = request->mLog;
  param->mRequestNo = log.getLogMWRequestID();
  param->mFrameNo = log.getLogMWFrameID();
  if (data.mWarpParam->mNeedWPEO) {
    setStandaloneOutput(fparam, data.mWarpParam);
  }
  if (data.mWarpParam->mIsFlush) {
    param->mFps = 0;
  }
#if USE_WPE_STAND_ALONE
  param->mvFrameParams.push_back(fparam);
#else
  NSImgStream::FrameParams f = fparam;
  int usedPort = 0;
  std::vector<std::pair<IMG_PORT, PPIO>> dstList;
  bool needPrint = request->needPrintIO();
  shared_ptr<IHalISPAdapter> ispHal =
    getIspHal(data.mWarpParam->mMDPOut, needPrint);

  int MDPOutSz = data.mWarpParam->mMDPOut.size();
  for (int i = 0, last = MDPOutSz - 1; i < MDPOutSz; ++i) {
    const PPIO& ppio = data.mWarpParam->mMDPOut[i];
    IMG_PORT portId = !usedPort ? IMG_PORT::IMG_PORT_WDMAO :
                                  IMG_PORT::IMG_PORT_WROTO;
    pushIO(f, ppio, portId);
    dstList.push_back(std::make_pair(portId, ppio));
    if ((dstList.size() % 2) == 0 || i == last) {
      pushPQ(f, data, dstList, ispHal, data.mWarpParam->mIsRecord, needPrint);
      dstList.clear();
    }
    if (i == 0) {   // set HwFence if and only if it is first HW run
      P2G::LazyFenceList waitFences;
      waitFences += mIsPreview ? request->mEarlyWarpEnqFence_P :
                                 request->mEarlyWarpEnqFence_R;
      f.mSyncTokenWaitList = getTokenList(waitFences);
    }
    if ((++usedPort) == 2 || i == last) {
      param->mvFrameParams.push_back(f);
      usedPort = 0;
      f = fparam;
    }
  }
#endif  // USE_WPE_STAND_ALONE

  TRACE_FUNC_EXIT();
}

MVOID WPEWarpStream::setBasic(NSImgStream::FrameParams& fparam,
                              const std::shared_ptr<WarpParam>& warpParam) {
  TRACE_FUNC_ENTER();
  fparam.mScenPath = NSCam::NSImgStream::IMG_SCENARIO_NORMAL;
  fparam.mCategory = NSCam::TuningUtils::eCategory::kSTREAMING;
  if (warpParam->mNddData) {
    const RequestPtr& request = warpParam->mRequest;
    SENSOR_ID& sensorID = warpParam->mRequest->mMasterID;
    fparam.mTimestamp = request->getP1Data(sensorID).mP1TSInfo.mTS;
    fparam.mNddData = *warpParam->mNddData;
  }

  TRACE_FUNC_EXIT();
}

MVOID WPEWarpStream::setInBuffer(NSImgStream::FrameParams& fparam,
                                 const std::shared_ptr<WarpParam>& warpParam) {
  TRACE_FUNC_ENTER();

  PortInfo input;
  input.mPortIdx = NSImgStream::IMG_PORT_WPE_WPEI;
  input.mBuffer = warpParam->mIn->getBufPtr()->getPtr();
  fparam.mvIn.push_back(input);
  TRACE_FUNC("PortID index(%d), in/out(%d)", input.mPortID.index,
             input.mPortID.inout);

  TRACE_FUNC_EXIT();
}

MVOID WPEWarpStream::setStandaloneOutput(NSImgStream::FrameParams& fparam,
                                 const std::shared_ptr<WarpParam>& warpParam) {
  TRACE_FUNC_ENTER();
  PortInfo output;
  output.mPortIdx = NSImgStream::IMG_PORT_WPE_WPEO;
  output.mBuffer = warpParam->mWarpOut->getBufPtr()->getPtr();  // WPEO
  fparam.mvOut.push_back(output);
  TRACE_FUNC("PortID index(%d), in/out(%d)", output.mPortID.index,
             output.mPortID.inout);
  TRACE_FUNC_EXIT();
}

MBOOL WPEWarpStream::pushIO(NSImgStream::FrameParams& frame,
                            const PPIO& io,
                            const IMG_PORT& portID) {
  TRACE_FUNC_ENTER();
  MBOOL ret = io.isValid();
  if (ret) {
    PortInfo output;
    output.mPortIdx = portID;
    output.mBuffer = io.mBuffer->getPtr();
    output.mTransform = io.getTransform();

    CropInfo crop;
    MRectF rectF = io.getCrop();
    MRect rect = rectF.toMRect();
    crop.CropX = rect.p.x;
    crop.CropY = rect.p.y;
    crop.CropW = rect.s.w;
    crop.CropH = rect.s.h;
    crop.CropFloatX = (rectF.p.x - rect.p.x) * (1 << 20);
    crop.CropFloatY = (rectF.p.y - rect.p.y) * (1 << 20);
    crop.CropFloatW = (rectF.s.w - rect.s.w) * (1 << 20);
    crop.CropFloatH = (rectF.s.h - rect.s.h) * (1 << 20);
    output.mSrcCrop = crop;
    frame.mvOut.push_back(output);

    PortInfo tccsoPort;
    auto tccso = io.getTccso();
    if (tccso) {
      tccsoPort.mPortIdx = (portID == IMG_PORT::IMG_PORT_WDMAO)
                               ? IMG_PORT::IMG_PORT_A_TCCSO
                               : IMG_PORT::IMG_PORT_B_TCCSO;
      auto buf = tccso->getTccsoImgPtr();
      tccsoPort.mBuffer = buf ? buf->getPtr() : NULL;
      frame.mvOut.push_back(tccsoPort);
    }
  }
  TRACE_FUNC_EXIT();
  return ret;
}

shared_ptr<IBufferPool> WPEWarpStream::createTunPool(const char* name,
                                                     const MSize& size) {
  TRACE_FUNC_ENTER();
  shared_ptr<IBufferPool> pool;
  pool =
      ImageBufferPool::create("WPEWarpStream", name, size, eImgFmt_ISP_TUNING,
                              ImageBufferPool::USAGE_HW_AND_SW);
  pool->allocate(maxTuningBufferNum);

  TRACE_FUNC_EXIT();
  return pool;
}

shared_ptr<IHalISPAdapter> WPEWarpStream::getIspHal(
    const MDPWrapper::PPIO_OUTPUT_ARRAY& ppioList, bool print) {
  std::shared_ptr<IHalISPAdapter> ispHal = NULL;
  for (auto ppio : ppioList) {
    auto pqInfo = ppio.getPQInfo();
    if (!pqInfo || !pqInfo->isValid())
      continue;

    auto item = mIspHalMap.find(pqInfo->getSensorID());

    if (item == mIspHalMap.end()) {
      ispHal =
        mtk::ispcf::IHalISPAdapter::createInstance(pqInfo->getSensorID(),
                                                   DEFAULT_USER_ID);
      mIspHalMap[pqInfo->getSensorID()] = ispHal;
    } else {
      ispHal = item->second;
    }
    break;
  }

  return ispHal;
}

MBOOL WPEWarpStream::pushPQ(
    NSImgStream::FrameParams& frame,
    WPEEnqueData& data,
    const std::vector<std::pair<IMG_PORT, PPIO>>& ppioList,
    std::shared_ptr<IHalISPAdapter> ispHal,
    MBOOL isRecord,
    bool print) {
  mtk::isphal::IspTuningBufferP2 outTun;

  for (auto item : ppioList) {
    auto portIdx = item.first;
    auto ppio = item.second;

    MDPWrapper::TuningPQInfo tunPQInfo;
    auto& outAttr = ppio.mOutAttr;

    tunPQInfo.CropSize.width = outAttr.mCrop.s.w;
    tunPQInfo.CropSize.height = outAttr.mCrop.s.h;
    tunPQInfo.OutSize.width = outAttr.mScale.w;
    tunPQInfo.OutSize.height = outAttr.mScale.h;

    // FIXME: hard code the serial_id
    tunPQInfo.serial_id = (MUINT32)(portIdx == IMG_PORT_WDMAO ? 1 : 2);
    tunPQInfo.ctrl = (outAttr.isPQ() ? mtk::isphal::kIspPQControlModeAuto
                                     : mtk::isphal::kIspPQControlModeOff);
    tunPQInfo.active_tcc = outAttr.isPQ() ? true : false;
    // Do we need this?
    // if (mMDPWrapperDisablePQ) {
    //   MY_LOGD("force disable PQ");
    //   tunPQInfo.ctrl = mtk::isphal::kIspPQControlModeOff;
    // }
    MY_LOGD_IF(
        print,
        "tunPQInfo serial %d ctrl %d, OutSize %d %d, crip size %d %d, isPQ %d",
        tunPQInfo.serial_id, tunPQInfo.ctrl, tunPQInfo.OutSize.width,
        tunPQInfo.OutSize.height, tunPQInfo.CropSize.width,
        tunPQInfo.CropSize.height, outAttr.isPQ());
    outTun.pq_info.push_back(tunPQInfo);
  }

  for (auto item : ppioList) {
    auto ppio = item.second;
    auto pqInfo = ppio.getPQInfo();
    if (!pqInfo || !pqInfo->isValid())
      continue;

    if (ispHal == NULL) {
      MY_LOGF("ispHal is null");
    }

    // use first available isphal & metadata
    mInHalMeta = pqInfo->getHalMeta();
    mInAppMeta = pqInfo->getAppMeta();
    break;
  }

  if (ispHal != NULL) {
    mtk_halisp_metaset inMeta;
    mtk_halisp_metaset p2InMeta;
    mtk_halisp_metaset outMeta;
    mtk::isphal::IspTuningStatisticsP2 inStt;

    mtk::isphal::IspTuningControl control{
        .stage = P2G::StageUtil::toISPStage(P2G::SW_WPE_PQDIP),
        .action = P2G::StageUtil::toISPAction(
            isRecord ? P2G::StageUtil::TuningType::RECORD
                     : P2G::StageUtil::TuningType::PREVIEW),
        .update_mode = mtk::isphal::kIspUpdateModeAuto};

    inMeta.halMeta = &mInHalMeta;
    inMeta.appMeta = &mInAppMeta;

    p2InMeta.halMeta = &mP2HalMeta;
    p2InMeta.appMeta = &mP2AppMeta;

    auto tunBuf = mTuningPool->requestIIBuffer();
    auto tunBufPtr = tunBuf->getBufPtr();
    outTun.p2_meta_buffer = MDPWrapper::toISPHalBuffer(tunBufPtr);
    mtk::isphal::WPEInfo wepInfo;
    wepInfo.buf_id = mtk::isphal::kWPE_EIS;
    wepInfo.is_motion = false;
    outTun.wpe_info.push_back(wepInfo);
    data.mTuningBufList.push_back(tunBuf);  // hold life cycle

    auto ret = ispHal->getImgSysMetaTuning(inMeta, p2InMeta, control, inStt,
                                            outTun, &outMeta);
    P2_CAM_TRACE_END(TRACE_DEFAULT);
    MY_LOGD_IF(print,
               "getImgSysMetaTuning- ret=%d"
               " inMeta.halMeta(cnt:%d), inMeta.appMeta(cnt:%d),",
               ret, inMeta.halMeta->count(), inMeta.appMeta->count());

    PortInfo input;
    input.mPortIdx = NSImgStream::IMG_PORT_METAI;
    input.mBuffer = tunBufPtr->getPtr();
    frame.mvIn.push_back(input);

    ImgExtraParam extraParam;
    extraParam.mID = IMG_EXTRA_PARAM_ID_PQ_PORT_INFO;
    extraParam.mData.mPQPortInfo.mWdmaoPQIdx = (MUINT32)1;
    extraParam.mData.mPQPortInfo.mWrotoPQIdx = (MUINT32)2;
    frame.mvExtraParam.push_back(extraParam);
  } else {
    MY_LOGF("ispHal is NULL!");
  }

  return true;
}

MVOID WPEWarpStream::setWPEImgParams(NSImgStream::FrameParams& fparam,
                                     WPEInfo& wpeInfo,
                                  const std::shared_ptr<WarpParam>& warpParam) {
  TRACE_FUNC_ENTER();

  setWPEMode(wpeInfo);
  setWPECrop(wpeInfo, warpParam);
  setWPEBuffer(fparam, wpeInfo, warpParam);

  ImgExtraParam imgExtraParam;
  imgExtraParam.mID = NSImgStream::IMG_EXTRA_PARAM_ID_WPE_INFO;
  imgExtraParam.mData.mWPEInfo = wpeInfo;
  fparam.mvExtraParam.push_back(imgExtraParam);

  TRACE_FUNC_EXIT();
}

MVOID WPEWarpStream::setWPEMode(WPEInfo& wpeInfo) {
  TRACE_FUNC_ENTER();
#if USE_WPE_STAND_ALONE
  wpeInfo.wpe_mode = NSImgStream::EWPE_MODE_WPEO;
#else
  wpeInfo.wpe_mode = NSImgStream::EWPE_MODE_MDP;
#endif
  TRACE_FUNC("WPE Mode = (%d)", wpeInfo.wpe_mode);

  TRACE_FUNC_EXIT();
}

MVOID WPEWarpStream::setWPECrop(WPEInfo& wpeInfo,
                                const std::shared_ptr<WarpParam>& warpParam) {
  TRACE_FUNC_ENTER();

  // Target Crop
  MSize dstSize = toWPEOutSize(warpParam);
  wpeInfo.wpe_mode = NSImgStream::EWPE_HW_EIS;
  wpeInfo.vgen_out.x_start_point = 0;
  wpeInfo.vgen_out.y_start_point = 0;
  wpeInfo.vgen_out.x_end_point = (dstSize.w & ~(0x1)) - 1;
  wpeInfo.vgen_out.y_end_point = (dstSize.h & ~(0x1)) - 1;
  TRACE_FUNC("WPE Target Crop = x_start(%d), y_start(%d), x_end(%d), y_end(%d)",
             wpeInfo.vgen_out.x_start_point, wpeInfo.vgen_out.y_start_point,
             wpeInfo.vgen_out.x_end_point, wpeInfo.vgen_out.y_end_point);

  TRACE_FUNC_EXIT();
}

MVOID WPEWarpStream::setWPEBuffer(NSImgStream::FrameParams& fparam,
                                  WPEInfo& wpeInfo,
                                  const std::shared_ptr<WarpParam>& warpParam) {
  TRACE_FUNC_ENTER();

  warpParam->mWarpMap.mBuffer->syncCache(mcam::eCACHECTRL_FLUSH);

  PortInfo warpInput;
  warpInput.mPortIdx = NSImgStream::IMG_PORT_WPE_VECI;
  warpInput.mBuffer = warpParam->mWarpMap.mBuffer->getBufPtr()->getPtr();
  fparam.mvIn.push_back(warpInput);

  TRACE_FUNC(
      "WPE Warp Info = Grid W (%d), H (%d), stride(X)=(%d), stride(Y)=(%d)",
      warpInput.mBuffer->getImgSize().w, warpInput.mBuffer->getImgSize().h,
      warpInput.mBuffer->getBufStridesInBytes(0),
      warpInput.mBuffer->getBufStridesInBytes(1));

  TRACE_FUNC_EXIT();
}

MVOID WPEWarpStream::setHwAsyncTag() {
  mHwAsyncTag = mIsPreview ? NAME_WARP_P : NAME_WARP_R;
  mHwAsyncTag += " ImgStreamAsync";
}

MSize WPEWarpStream::toWPEOutSize(const std::shared_ptr<WarpParam>& param) {
  TRACE_FUNC_ENTER();
  MSize size = MSize(param->mWarpOutSize.w, param->mWarpOutSize.h);
  TRACE_FUNC_EXIT();
  return size;
}

MVOID WPEWarpStream::onImgStreamBaseCB(
            const std::shared_ptr<const NSImgStream::ImgParams>& param,
                                              const WPEEnqueData& data) {
  // This function is not thread safe,
  // avoid accessing WPEWarpStream class members
  TRACE_FUNC_ENTER();
  MBOOL dequeSuccess = MTRUE;  // P2 ImgStream always callback success, if fail
                               // will assert in p2 imgStream

  data.mWarpParam->mResult = dequeSuccess;

  if (mProcessThread != NULL) {
    mProcessThread->threadEnque(data.mWarpParam);
  } else if (data.mWarpParam->mCallback) {
    P2_CAM_TRACE_ASYNC_END(TRACE_DEFAULT, mHwAsyncTag.c_str(),
                           data.mWarpParam->mRequest->mMWFrameNo);
    data.mWarpParam->mCallback(data.mWarpParam);
  } else {
    MY_LOGE("Missing callback");
  }

  TRACE_FUNC_EXIT();
}

MRectF WPEWarpStream::toWPEScaleCrop(const MSize& wpeOutSize,
                                     const MRectF& srcCrop,
                                     bool print) {
  TRACE_FUNC_ENTER();

  MRectF newCrop = srcCrop;
  MSizeF dstSize = MSizeF(wpeOutSize.w, wpeOutSize.h);
  if (srcCrop.s.w > dstSize.w || srcCrop.s.h > dstSize.h) {
    newCrop.s.w = std::min(srcCrop.s.w, dstSize.w);
    newCrop.s.h = std::min(srcCrop.s.h, dstSize.h);

    MY_LOGD_IF(print,
               "WPEScaleCrop (%f,%f)(%fx%f) > WPEOutSize(%fx%f), force use new "
               "Crop = (%f,%f)(%fx%f)",
               srcCrop.p.x, srcCrop.p.y, srcCrop.s.w, srcCrop.s.h, dstSize.w,
               dstSize.h, newCrop.p.x, newCrop.p.y, newCrop.s.w, newCrop.s.h);
  }

  MSize intValue;
  intValue.w = newCrop.s.w;
  intValue.h = newCrop.s.h;
  newCrop.s.w = (intValue.w & ~(0x1)) + (newCrop.s.w - intValue.w);
  newCrop.s.h = (intValue.h & ~(0x1)) + (newCrop.s.h - intValue.h);

  return newCrop;
}

WPEWarpStream::ProcessThread::ProcessThread(const MUINT32& timerIdx,
  MUINT32 maxFps, MUINT32 maxWidth, MUINT32 maxHeight)
    : mStop(MFALSE), mTimerIdx(timerIdx), mMDP("SF_PQW") {
  TRACE_FUNC_ENTER();
  mMDP.init(maxFps, maxWidth, maxHeight);
  TRACE_FUNC_EXIT();
}

WPEWarpStream::ProcessThread::~ProcessThread() {
  TRACE_FUNC_ENTER();
  TRACE_FUNC_EXIT();
}

MVOID WPEWarpStream::ProcessThread::threadEnque(
                     const std::shared_ptr<WarpParam>& param) {
  TRACE_FUNC_ENTER();
  std::lock_guard<std::mutex> lock(mThreadMutex);
  mQueue.push(param);
  mThreadCondition.notify_all();
  TRACE_FUNC_EXIT();
}

MVOID WPEWarpStream::ProcessThread::signalStop() {
  TRACE_FUNC_ENTER();
  std::lock_guard<std::mutex> lock(mThreadMutex);
  mStop = MTRUE;
  mThreadCondition.notify_all();
  TRACE_FUNC_EXIT();
}

bool WPEWarpStream::ProcessThread::readyToRun() {
  TRACE_FUNC_ENTER();
  int ret = prctl(PR_SET_NAME, mThreadName.c_str(), 0, 0, 0);
  TRACE_FUNC_EXIT();
  return true;
}

bool WPEWarpStream::ProcessThread::threadLoop() {
  TRACE_FUNC_ENTER();
  std::shared_ptr<WarpParam> param;

  while (waitParam(param)) {
    processParam(param);
    param.reset();
  }

  TRACE_FUNC_EXIT();

  return false;
}

void WPEWarpStream::ProcessThread::threadEntry() {
  if (!readyToRun()) {
    return;
  }

  while (threadLoop()) {
  }
}

void WPEWarpStream::ProcessThread::run(const char* name) {
  mThreadName = std::string(name ? name : "unknown");
  mThread = std::thread(&ProcessThread::threadEntry, this);
}

void WPEWarpStream::ProcessThread::join() {
  mThread.join();
}

MBOOL WPEWarpStream::ProcessThread::waitParam(
    std::shared_ptr<WarpParam>& param) {
  TRACE_FUNC_ENTER();
  std::unique_lock<std::mutex> lock(mThreadMutex);
  MBOOL ret = MFALSE, done = MFALSE;

  do {
    if (mQueue.size()) {
      param = mQueue.front();
      mQueue.pop();

      ret = MTRUE;
      done = MTRUE;
    } else if (mStop) {
      ret = MFALSE;
      done = MTRUE;
    } else {
      mThreadCondition.wait(lock);
    }
  } while (!done);

  TRACE_FUNC_EXIT();

  return ret;
}

MVOID WPEWarpStream::ProcessThread::processParam(
    std::shared_ptr<WarpParam>& param) {
  TRACE_FUNC_ENTER();

  if (param->mResult && param->mMDPOut.size()) {
    if (param->mRequest == NULL) {
      MY_LOGE("Missing request");
      param->mResult = MFALSE;
    } else {
      param->mRequest->mTimer.startWarpMDP(mTimerIdx);

      ImgBuffer srcBuffer = param->mByPass ? param->mIn : param->mWarpOut;
      MUINT32 numMDPPort = std::max<MUINT32>(1, mMDP.getNumOutPort());
      MUINT32 cycle = (param->mMDPOut.size() + numMDPPort - 1) / numMDPPort;
      param->mResult = mMDP.process(param->mScenarioFPS,
                                    srcBuffer->getBufPtr(),
                                    param->mMDPOut,
                                    param->mRequest->needPrintIO(),
                                    param->mEndTimeMs / cycle);

      param->mRequest->mTimer.stopWarpMDP(mTimerIdx);
    }
  }

  if (param->mCallback) {
    param->mCallback(param);
  } else {
    MY_LOGE("Missing callback");
  }

  TRACE_FUNC_EXIT();
}

}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam
