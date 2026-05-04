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

#include "featurePipe/streaming/MDPWrapper.h"

#include <mtkcam-core/feature/pputil/ImgUtil.h>
#include <algorithm>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "DebugControl.h"
#define PIPE_CLASS_TAG "MDPWrapper"
#define PIPE_TRACE TRACE_MDP_WRAPPER
#include "StreamingFeature_Common.h"
#include "featurePipe/core/include/PipeLog.h"
#include "isp_tuning/isp_tuning.h"
#include "p2g/p2gMgr/PrintQ.h"
#include "p2g/wrapper/StageUtil.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_FPIPE_STREAMING);

#define DP_PORT_SRC -1
#define MDP_MAX_INFLIGHT_REQUESTS 1

#define CHECK_NULL_ASSERT(variable, fmt, arg...)                            \
  CAM_ULOGM_ASSERT(!!(variable),                                            \
      "[%s](Check): Var (%s) is NULL, message{" fmt "}",                    \
      __FUNCTION__, (#variable), ##arg)

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {

MDPWrapper::MDPWrapper(const std::string& name, MBOOL useRecordTuning)
  : mName(name), mAsync(name) {
  TRACE_FUNC_ENTER();
  mMDPWrapperDebug = ::property_get_bool(KEY_DEBUG_MDP_WRAPPER, MFALSE);
  mMDPWrapperDisablePQ =
      ::property_get_bool(KEY_DEBUG_MDP_WRAPPER_DISABLE_PQ, MFALSE);
  mImgStream = nullptr;
  mUseRecordTuning = useRecordTuning;
  TRACE_FUNC_EXIT();
}

MDPWrapper::~MDPWrapper() {
  if (mImgStream) {
    MY_LOGD_IF(mMDPWrapperDebug, "imgStream.uninit begin");
    mImgStream->uninit();
    MY_LOGD_IF(mMDPWrapperDebug, "imgStream.uninit done");
  }

  if (mTuningPool) {
    IBufferPool::destroy(mTuningPool);
  }
}

MUINT32 MDPWrapper::getNumOutPort() const {
  // !!NOTES: this function should be used after
  // MDPWrapper::init, otherwise it will cause an error
  return mMaxMDPDsts;
}

MBOOL MDPWrapper::init(MUINT32 maxFps, MUINT32 maxWidth, MUINT32 maxHeight,
  MBOOL isSecure) {
  P2_CAM_TRACE_BEGIN(TRACE_DEFAULT, "init imgStream");
  TRACE_FUNC_ENTER();
  MY_LOGI("init imgStream +");

  char eightcc[8];
  strncpy(eightcc, mName.c_str(), sizeof(eightcc));
  eightcc[7] = '\0';
  mImgStream = IImgStream::createInstance(::EIGHTCC(eightcc));

  if (mImgStream == NULL) {
    MY_LOGE("Cannot create IImgStream %s", mName.c_str());
  } else {
    mPortCapsWDMAO = mImgStream->queryPortInfo(IMG_PORT_WDMAO);
    mPortCapsWROTO = mImgStream->queryPortInfo(IMG_PORT_WROTO);

    mMaxMDPDsts = 0;
    if (mPortCapsWDMAO.mSecDmaType == IMG_SEC_DMA_TYPE_IMAGE)
      mMaxMDPDsts++;
    if (mPortCapsWROTO.mSecDmaType == IMG_SEC_DMA_TYPE_IMAGE)
      mMaxMDPDsts++;
  }
  mTuningPool = nullptr;

  ImgInitParam initParam;
  initParam.mMaxNumOfInflightRequests = MDP_MAX_INFLIGHT_REQUESTS;
  initParam.mMaxFps = maxFps;
  initParam.mMaxInOutWidth = maxWidth;
  initParam.mMaxInOutHeight = maxHeight;
  initParam.mPriority = NSImgStream::IMG_PRIORITY::IMG_PRIORITY_PREVIEW;
  initParam.mSecTag = isSecure;
  MY_LOGD_IF(mMDPWrapperDebug, "imgStream.init maxFps=%d maxSize(%d,%d)",
              maxFps, maxWidth, maxHeight);
  mImgStream->init(initParam);

  MY_LOGI("init imgStream - [%s] maxOutPort=%d Rotatable(wdmao:%d, wroto:%d), "
          "isSecure(%u)",
          mName.c_str(), mMaxMDPDsts,
          mPortCapsWDMAO.mbTransform, mPortCapsWROTO.mbTransform, isSecure);

  TRACE_FUNC_EXIT();
  P2_CAM_TRACE_END(TRACE_DEFAULT);
  return MTRUE;
}

std::shared_ptr<IHalISPAdapter> MDPWrapper::getIspHal(const MUINT32 sensorID) {
  auto item = mIspHalMap.find(sensorID);
  std::shared_ptr<IHalISPAdapter> ispHal;
  if (item == mIspHalMap.end()) {
    char eightcc[8];
    strncpy(eightcc, mName.c_str(), sizeof(eightcc));
    eightcc[7] = '\0';
    ispHal = mtk::ispcf::IHalISPAdapter::createInstance(
                                      sensorID,
                                      ::EIGHTCC(eightcc).u64());
    mIspHalMap[sensorID] = ispHal;
  } else {
    ispHal = item->second;
  }
  return ispHal;
}

MBOOL MDPWrapper::configImgParams(std::shared_ptr<ImgParams>& imgParams,
                                  const MUINT32 scenarioFPS) {
  TRACE_FUNC_ENTER();
  MY_LOGD_IF(mMDPWrapperDebug, "+");

  imgParams->mFps = scenarioFPS;
  // Set up callback
  imgParams->mpCookie = static_cast<void*>(&mAsync);
  imgParams->mpfnCB =
    [](const std::shared_ptr<const ImgParams> rParams) -> MVOID {
    if (rParams->mpCookie == nullptr)
      return;

    MDPWrapperAsync* mAsync = static_cast<MDPWrapperAsync*>(rParams->mpCookie);
    std::lock_guard<std::mutex> __l(mAsync->getLocker());
    MY_LOGD("[%s] reqNo:%d frmNo:%d fps:%d mSyncID:%d mpCookie:%p hwshare:%d",
            mAsync->getName(), rParams->mRequestNo, rParams->mFrameNo,
            rParams->mFps, rParams->mSyncID, rParams->mpCookie,
            rParams->mHWSharing);
    mAsync->notifyOne();
  };

  MY_LOGD_IF(mMDPWrapperDebug, "-");
  TRACE_FUNC_EXIT();
  return MTRUE;
}

MBOOL MDPWrapper::configFrameParamsSrc(FrameParams& frameParams,
                                       mcam::IImageBuffer* src,
                                       bool printIO) {
  TRACE_FUNC_ENTER();
  MY_LOGD_IF(mMDPWrapperDebug, "+");

  EImageFormat fmt = (EImageFormat)src->getImgFormat();
  MY_LOGD_IF(mMDPWrapperDebug || printIO,
             "src:%p fmt=0x%x(%s) size=(%dx%d) plane:%zu cs:%d ts:%ld", src,
             fmt, toName(fmt), src->getImgSize().w, src->getImgSize().h,
             src->getPlaneCount(), src->getColorSpace(), src->getTimestamp());

  PortInfo portSrc;
  portSrc.mPortIdx = IMG_PORT_PIMGI;
  portSrc.mBuffer = src->getPtr();
  portSrc.mResizeInfo.mResizeRatio = NSImgStream::IMG_RESIZE_ANYRATIO;
  MY_LOGD_IF(mMDPWrapperDebug,
             "frame.mvIn.push_back portSrc portIdx %d, mbuffer %p, "
             "srcCrop(%d,%d), mTransform %d, resizeRatio %d",
             portSrc.mPortIdx, portSrc.mBuffer.get(), portSrc.mSrcCrop.CropW,
             portSrc.mSrcCrop.CropH, portSrc.mTransform,
             portSrc.mResizeInfo.mResizeRatio);

  frameParams.mTimestamp = (MUINT32)src->getTimestamp();
  frameParams.mScenPath = IMG_SCENARIO_NORMAL;
  frameParams.mvIn.push_back(portSrc);

  MY_LOGD_IF(mMDPWrapperDebug, "-");
  TRACE_FUNC_EXIT();
  return MTRUE;
}

#define CROP_FLOAT_COEE (1 << 20)
static CropInfo toCropInfo(const MRectF& rectF) {
  TRACE_FUNC_ENTER();
  NSImgStream::ImgParams params;
  CropInfo cropInfo;
  MRect rect = rectF.toMRect();
  cropInfo.CropX = rect.p.x;
  cropInfo.CropY = rect.p.y;
  cropInfo.CropW = rect.s.w;
  cropInfo.CropH = rect.s.h;
  cropInfo.CropFloatX = (rectF.p.x - rect.p.x) * CROP_FLOAT_COEE;
  cropInfo.CropFloatY = (rectF.p.y - rect.p.y) * CROP_FLOAT_COEE;
  cropInfo.CropFloatW = (rectF.s.w - rect.s.w) * CROP_FLOAT_COEE;
  cropInfo.CropFloatH = (rectF.s.h - rect.s.h) * CROP_FLOAT_COEE;
  TRACE_FUNC_EXIT();
  return cropInfo;
}

MBOOL MDPWrapper::configFrameParamsDst(
    FrameParams& frameParams,
    const std::vector<std::pair<IMG_PORT, PPIO>>& ppioList,
    bool printIO) {
  TRACE_FUNC_ENTER();
  MY_LOGD_IF(mMDPWrapperDebug, "+");

  int cnt = 0;
  for (auto item : ppioList) {
    auto portIdx = item.first;
    auto ppio = item.second;

    auto& img = ppio.mBuffer;
    // img->syncCache(mcam::eCACHECTRL_INVALID);

    MY_LOGD_IF(mMDPWrapperDebug || printIO, "dst[%d] IImageBuffer=%p",
               cnt, img);
    if ((mMDPWrapperDebug || printIO) && img) {
      EImageFormat fmt = (EImageFormat)img->getImgFormat();
      MY_LOGD("dst[%d] fmt=0x%x(%s) size=(%dx%d) plane:%zu cs:%d", cnt, fmt,
              toName(fmt), img->getImgSize().w, img->getImgSize().h,
              img->getPlaneCount(), img->getColorSpace());

      for (unsigned p = 0, pn = img->getPlaneCount(); p < pn; ++p) {
        MINT32 fd = PPUtil::getBufFD(img, p);
        size_t of = PPUtil::getBufOffset(img, p);
        MUINT32 size = img->getBufSizeInBytes(p);
        MY_LOGD("dst[%d]plane[%d] fd/off=%d/%zu size=%d", cnt, p, fd, of, size);
      }
    }

    PortInfo port;
    port.mPortIdx = portIdx;
    port.mBuffer = img ? img->getPtr() : nullptr;
    port.mTransform = ppio.mOutAttr.mTransform;
    port.mResizeInfo.mResizeRatio = NSImgStream::IMG_RESIZE_ANYRATIO;
    if (ppio.mOutAttr.isCropValid()) {
      port.mSrcCrop = toCropInfo(ppio.mOutAttr.mCrop);
    } else {
      PPUtil::AutoLog log(MAKE_PRINTER_E());
      ppio.print(log, "MDPWrapOut", true);
      MY_LOGF("Out Crop invalid!");
    }
    MY_LOGD_IF(
        mMDPWrapperDebug,
        "frame.mvOut.push_back portIdx %d, mbuffer %p, srcCrop XY(%d,%d) "
        "FXY(%d,%d) WH(%d,%d) FWH(%d,%d) "
        "mTransform %d, resizeRatio %d",
        port.mPortIdx, port.mBuffer.get(),
        port.mSrcCrop.CropX, port.mSrcCrop.CropY,
        port.mSrcCrop.CropFloatX, port.mSrcCrop.CropFloatY, port.mSrcCrop.CropW,
        port.mSrcCrop.CropH, port.mSrcCrop.CropFloatW, port.mSrcCrop.CropFloatH,
        port.mTransform, port.mResizeInfo.mResizeRatio);
    frameParams.mvOut.push_back(port);

    PortInfo tccsoPort;
    auto tccso = ppio.getTccso();
    if (tccso) {
      tccsoPort.mPortIdx = (portIdx == IMG_PORT_WDMAO)?
                             NSImgStream::IMG_PORT_A_TCCSO :
                             NSImgStream::IMG_PORT_B_TCCSO;
      auto buf = tccso->getTccsoImgPtr();
      CHECK_NULL_ASSERT(buf, "Get Nullptr of ImgBuf from Tccso");
      tccsoPort.mBuffer = buf->getPtr();
      frameParams.mvOut.push_back(tccsoPort);
    }
    cnt++;
  }

  ImgExtraParam extraParam;
  extraParam.mID = IMG_EXTRA_PARAM_ID_PQ_PORT_INFO;
  extraParam.mData.mPQPortInfo.mWdmaoPQIdx = (MUINT32)1;  // FIXME
  extraParam.mData.mPQPortInfo.mWrotoPQIdx = (MUINT32)2;  // FIXME
  frameParams.mvExtraParam.push_back(extraParam);

  MY_LOGD_IF(mMDPWrapperDebug, "-");
  TRACE_FUNC_EXIT();
  return MTRUE;
}

MBOOL MDPWrapper::configFrameParamsPQ(
    FrameParams& frameParams,
    std::vector<std::shared_ptr<IIBuffer>>& tunBufList,
    const std::vector<std::pair<IMG_PORT, PPIO>>& ppioList,
    bool printIO) {
  TRACE_FUNC_ENTER();
  MY_LOGD_IF(mMDPWrapperDebug, "+");

  mtk::isphal::IspTuningBufferP2 outTun;
  for (auto item : ppioList) {
    auto portIdx = item.first;
    auto ppio = item.second;

    TuningPQInfo tunPQInfo;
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

    if (mMDPWrapperDisablePQ) {
      MY_LOGD("force disable PQ");
      tunPQInfo.ctrl = mtk::isphal::kIspPQControlModeOff;
    }
    MY_LOGD_IF(
        mMDPWrapperDebug || printIO,
        "tunPQInfo serial %d ctrl %d, OutSize %d %d, crip size %d %d, isPQ %d",
        tunPQInfo.serial_id, tunPQInfo.ctrl, tunPQInfo.OutSize.width,
        tunPQInfo.OutSize.height, tunPQInfo.CropSize.width,
        tunPQInfo.CropSize.height, outAttr.isPQ());
    outTun.pq_info.push_back(tunPQInfo);
  }

  std::shared_ptr<IHalISPAdapter> ispHal = nullptr;
  IMetadata inHalMeta, inAppMeta;
  IMetadata p2HalMeta, p2AppMeta;
  IMetadata outHalMeta, outAppMeta;

  for (auto item : ppioList) {
    auto ppio = item.second;
    auto pqInfo = ppio.getPQInfo();
    MY_LOGV("%s", PPUtil::PQInfo::toString(pqInfo.get()).c_str());
    if (!pqInfo || !pqInfo->isValid())
      continue;

    ispHal = getIspHal(pqInfo->getSensorID());
    if (!ispHal) {
      MY_LOGE("getIspHal fail");
      continue;
    }

    // use first available isphal & metadata
    inHalMeta = pqInfo->getHalMeta();
    inAppMeta = pqInfo->getAppMeta();
    break;
  }

  if (!ispHal) {
    MY_LOGD_IF(mMDPWrapperDebug, "default ispHal with sensor id (0)");
    ispHal = getIspHal(0);
  }

  if (ispHal) {
    mtk_halisp_metaset inMeta;
    mtk_halisp_metaset p2InMeta;
    mtk_halisp_metaset outMeta;
    mtk::isphal::IspTuningStatisticsP2 inStt;

    auto entry = inHalMeta.entryFor(MTK_TUNING_FEATURE_STREAMING_HINT);
    if (entry.isEmpty()) {
      IMetadata::setEntry<MINT64>(
          &inHalMeta, MTK_TUNING_FEATURE_STREAMING_HINT,
          (MINT64)NSIspTuning::EFeature_Preview);  // Default
      MY_LOGD("use default EFeature_Preview");
    } else {
      MY_LOGD_IF(mMDPWrapperDebug, "feature enum(%" PRId64 ") from halMeta",
                 entry.itemAt(0, Type2Type<MINT64>()));
    }

    mtk::isphal::IspTuningControl control{
        .stage = P2G::StageUtil::toISPStage(P2G::SW_PQDIP),
        .action = P2G::StageUtil::toISPAction(
                                    mUseRecordTuning
                                    ? P2G::StageUtil::TuningType::RECORD
                                    : P2G::StageUtil::TuningType::PREVIEW),
        .update_mode = mtk::isphal::kIspUpdateModeAuto};

    inMeta.halMeta = &inHalMeta;
    inMeta.appMeta = &inAppMeta;

    p2InMeta.halMeta = &p2HalMeta;
    p2InMeta.appMeta = &p2AppMeta;

    outMeta.halMeta = &outHalMeta;
    outMeta.appMeta = &outAppMeta;

    auto tunBuf = mTuningPool->requestIIBuffer();
    auto tunBufPtr = tunBuf->getBufPtr();
    outTun.p2_meta_buffer = toISPHalBuffer(tunBufPtr);
    tunBufList.push_back(tunBuf);  // hold life cycle

    MY_LOGD_IF(mMDPWrapperDebug, "getImgSysMetaTuning+");
    P2_CAM_TRACE_BEGIN(TRACE_DEFAULT, "getMetaTuning");
    auto ret = ispHal->getImgSysMetaTuning(inMeta, p2InMeta, control, inStt,
                                           outTun, &outMeta);
    P2_CAM_TRACE_END(TRACE_DEFAULT);
    MY_LOGD_IF(mMDPWrapperDebug || printIO,
               "getImgSysMetaTuning- ret=%d"
               " inMeta.halMeta(cnt:%d), inMeta.appMeta(cnt:%d),"
               " outMeta.halMeta(cnt:%d), outMeta.appMeta(cnt:%d)",
               ret, inMeta.halMeta->count(), inMeta.appMeta->count(),
               outMeta.halMeta->count(), outMeta.appMeta->count());

    PortInfo input;
    input.mPortIdx = NSImgStream::IMG_PORT_METAI;
    input.mBuffer = tunBufPtr->getPtr();
    MY_LOGD_IF(mMDPWrapperDebug, "frame.mvIn.push_back METAI tunBufPtr %p",
               tunBufPtr);
    frameParams.mvIn.push_back(input);
  }

  MY_LOGD_IF(mMDPWrapperDebug, "-");
  TRACE_FUNC_EXIT();
  return MTRUE;
}

mtk::isphal::Buffer MDPWrapper::toISPHalBuffer(const mcam::IImageBuffer* img) {
  TRACE_FUNC_ENTER();
  mtk::isphal::Buffer buffer;
  if (img) {
    buffer = mtk::isphal::Buffer(img->getBufVA(0), img->getFD(),
                                 img->getBufOffsetInBytes(0),
                                 img->getBufSizeInBytes(0),
                                 static_cast<NSCam::EImageFormat>(
                                   img->getImgFormat()));
  }
  TRACE_FUNC_EXIT();
  return buffer;
}

std::shared_ptr<IBufferPool> MDPWrapper::createTunPool(const char* name,
                                                       const MSize& size) {
  TRACE_FUNC_ENTER();
  std::shared_ptr<IBufferPool> pool;
  if (mUseFatPool) {
    pool = FatImageBufferPool::create("MDPWrapper", name, size,
                                      eImgFmt_ISP_TUNING,
                                      FatImageBufferPool::USAGE_HW_AND_SW);
    pool->allocate(maxTuningBufferNum);
  } else {
    pool = ImageBufferPool::create("MDPWrapper", name, size,
                                   eImgFmt_ISP_TUNING,
                                   ImageBufferPool::USAGE_HW_AND_SW);
    pool->allocate(maxTuningBufferNum);
  }
  TRACE_FUNC_EXIT();
  return pool;
}

IMG_PORT MDPWrapper::getAvailableOutputPort(MUINT32& usedPort,
                                            const PPIO& ppio) {
  IMG_PORT portIdx = IMG_PORT_UNKNOW;
  bool needTransform = (ppio.getTransform() != 0);
  if ((usedPort & 0x1) == 0 && (!needTransform || mPortCapsWDMAO.mbTransform)) {
    portIdx = IMG_PORT_WDMAO;
    usedPort |= 0x1;
  } else if ((usedPort & 0x2) == 0 &&
             (!needTransform || mPortCapsWROTO.mbTransform)) {
    portIdx = IMG_PORT_WROTO;
    usedPort |= 0x2;
  }
  return portIdx;
}

MBOOL MDPWrapper::configTuningPool(const PPIO_OUTPUT_ARRAY& ppioList) {
  TRACE_FUNC_ENTER();
  MBOOL ret = MTRUE;
  MY_LOGD_IF(mMDPWrapperDebug, "+");

  std::shared_ptr<IHalISPAdapter> ispHal = nullptr;
  if (!mTuningPool) {
    for (auto ppio : ppioList) {
      auto pqInfo = ppio.getPQInfo();
      if (!pqInfo || !pqInfo->isValid())
        continue;

      ispHal = getIspHal(pqInfo->getSensorID());
      if (!ispHal) {
        MY_LOGE("getIspHal fail");
        continue;
      }
      break;
    }

    if (!ispHal) {
      MY_LOGD_IF(mMDPWrapperDebug, "getIspHal with default sensorid 0");
      ispHal = getIspHal(0);
    }

    mtk_isp_buf_info ispHalInfo;
    ispHal->queryISPBufferInfo(&ispHalInfo);
    auto tunBufSize = ispHalInfo.imgsys_streaming_meta_size;
    mTuningPool = createTunPool("MDPTunBuf", MSize(tunBufSize, 1));
    MY_LOGD_IF(mMDPWrapperDebug,
               "mTuningPool %p, imgsys_streaming_meta_size %d",
               mTuningPool.get(), (int)tunBufSize);
  }

  MY_LOGD_IF(mMDPWrapperDebug, "-");
  TRACE_FUNC_EXIT();
  return ret;
}

MBOOL MDPWrapper::process(MUINT32 scenarioFPS,
                          mcam::IImageBuffer* src,
                          mcam::IImageBuffer* dst,
                          bool printIO,
                          MUINT32 cycleTimeMs) {
  TRACE_FUNC_ENTER();
  MY_LOGD_IF(mMDPWrapperDebug, "+");

  MBOOL ret = MFALSE;
  if (src && dst) {
    OutAttr outAttr(src->getImgSize());
    PPIO ppio(dst, outAttr);
    PPIO_OUTPUT_ARRAY dstList;
    dstList.push_back(ppio);
    process(scenarioFPS, src, dstList, printIO, cycleTimeMs, false);
    ret = MTRUE;
  }
  MY_LOGD_IF(mMDPWrapperDebug, "-");
  TRACE_FUNC_EXIT();
  return ret;
}

MBOOL MDPWrapper::process(MUINT32 scenarioFPS,
                          mcam::IImageBuffer* src,
                          const PPIO_OUTPUT_ARRAY& dst,
                          bool printIO,
                          MUINT32 cycleTimeMs,
                          bool tuningEnable) {
  TRACE_FUNC_ENTER();
  MY_LOGD_IF(mMDPWrapperDebug, "+, tuningEnable (%d)", tuningEnable);
  MBOOL ret = MFALSE;
  do {
    auto imgParams = std::make_shared<NSImgStream::ImgParams>();

    if (src == nullptr) {
      MY_LOGW("[%s] src mcam::IImageBuffer=%p, targetCycleTimeMs=%d, fps=%d",
              mName.c_str(), src, cycleTimeMs, scenarioFPS);
      break;
    }
    // src->syncCache(mcam::eCACHECTRL_FLUSH);
    if (tuningEnable) {
      configTuningPool(dst);
    }
    configImgParams(imgParams, scenarioFPS);

    MUINT32 usedPort = 0;
    std::vector<std::pair<IMG_PORT, PPIO>> dstList;
    std::vector<std::shared_ptr<IIBuffer>> tunBufList;

    for (auto& ppio : dst) {
      IMG_PORT portIdx = getAvailableOutputPort(usedPort, ppio);

      if ((portIdx == IMG_PORT_UNKNOW && dstList.size() > 0)) {
        FrameParams frameParams;
        frameParams.mCategory = TuningUtils::eCategory::kSTREAMING;
        configFrameParamsSrc(frameParams, src, printIO);
        if (tuningEnable) {
          configFrameParamsPQ(frameParams, tunBufList, dstList, printIO);
        }
        configFrameParamsDst(frameParams, dstList, printIO);
        imgParams->mvFrameParams.push_back(frameParams);
        usedPort = 0;
        dstList.clear();
        portIdx = getAvailableOutputPort(usedPort, ppio);
      }
      CAM_ULOGM_ASSERT(portIdx != IMG_PORT_UNKNOW, "port %d not available",
                       portIdx);
      MY_LOGD_IF(mMDPWrapperDebug, "portIdx %d", portIdx);
      dstList.push_back(std::make_pair(portIdx, ppio));
    }
    if (dstList.size() > 0) {
      FrameParams frameParams;
      frameParams.mCategory = TuningUtils::eCategory::kSTREAMING;
      configFrameParamsSrc(frameParams, src, printIO);
      if (tuningEnable) {
        configFrameParamsPQ(frameParams, tunBufList, dstList, printIO);
      }
      configFrameParamsDst(frameParams, dstList, printIO);
      imgParams->mvFrameParams.push_back(frameParams);
    }

    ret = process(imgParams);
  } while (0);

  MY_LOGD_IF(mMDPWrapperDebug, "-");
  TRACE_FUNC_EXIT();
  return ret;
}

MBOOL MDPWrapper::process(std::shared_ptr<ImgParams>& imgParams) {
  TRACE_FUNC_ENTER();
  MY_LOGD_IF(mMDPWrapperDebug, "+[%s]", mName.c_str());
  MBOOL ret = MTRUE;
  CAM_ULOGM_APILIFE_GUARD(20000);

  do {
    if (!mImgStream) {
      MY_LOGE("imgStream not created");
      ret = MFALSE;
      break;
    }
    auto __l = mAsync.uniqueLock();

    MY_LOGD_IF(mMDPWrapperDebug, "enque begin");
    P2_CAM_TRACE_BEGIN(TRACE_DEFAULT, "mdpw imgStream.enque");
    CAM_ULOG_TAGLIFE_CUSTGUARD(NSCam::Utils::ULog::MOD_FPIPE_STREAMING,
                               "mdpw imgStream.enque timeout", 4000, 4000,
                               "mdpw imgStream.enque");
    ret = mImgStream->enque(imgParams);

    if (!ret) {
      MY_LOGE("enque fail");
    } else {
      MY_LOGD("[%s] async wait", mName.c_str());
      mAsync.wait(std::move(__l));
      MY_LOGD("[%s] async done", mName.c_str());
    }

    P2_CAM_TRACE_END(TRACE_DEFAULT);
  } while (0);

  MY_LOGD_IF(mMDPWrapperDebug, "-[%s]", mName.c_str());
  TRACE_FUNC_EXIT();
  return ret;
}

}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam
