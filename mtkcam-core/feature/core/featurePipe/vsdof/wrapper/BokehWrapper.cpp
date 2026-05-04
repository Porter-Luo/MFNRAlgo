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
 * MediaTek Inc. (C) 2016. All rights reserved.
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

#define LOG_TAG "DepthMapPipe/BokehWrapper"

#include <memory>
#include <utility>

#include "mtkcam-interfaces/utils/TuningUtils/CommonRule.h"

#include "feature/core/featurePipe/vsdof/wrapper/BokehWrapper.h"
#include "feature/core/featurePipe/vsdof/wrapper/Log.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_SFPIPE_DEPTH);

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace NSDepthMap {

IBokehWrapper* IBokehWrapper::createInstance(const UsageHint& hint) {
  if (hint.mMode != IBokehWrapper::MODE_INVALID) {
    return new BokehWrapper(hint);
  } else {
    return nullptr;
  }
}

MBOOL IBokehWrapper::destroyInstance() {
  delete this;
  return MTRUE;
}

BokehWrapper::BokehWrapper(const UsageHint& hint)
  : mUsageHint(hint),
    mUser(hint.mUser),
    mMode(hint.mMode) {
  TRACE_FUNC_ENTER();
  initWrapper();
  TRACE_FUNC_EXIT();
}

BokehWrapper::~BokehWrapper() {
  TRACE_FUNC_ENTER();
  uninitWrapper();
  TRACE_FUNC_EXIT();
}

MBOOL BokehWrapper::enque(const BokehEnqueData_Base& data) {
  TRACE_FUNC_ENTER();
  bool ret = true;
  // check if input valid
  if (checkValidEnqueData(data)) {
    // holds BokehEnqueData members
    auto& casted = const_cast<BokehEnqueData&>(
      static_cast<const BokehEnqueData&>(data));
    BokehEnquePack pack = {
      .mTag = this,
      .mData = std::make_shared<BokehEnqueData>(casted),
      .mTuningImg = mTuningPool->requestIIBuffer()
    };
    // TODO(MTK): add VSS and DebugInk logic
    std::shared_ptr<T_Param> param = std::make_shared<T_Param>();
    *param = mGeneralParam;  // copy ImgParam template
    ret = buildGeneralFrame(*param, pack);
    if (ret) {
      std::lock_guard<std::mutex> lock(mLock);
      mEnquePack.emplace(pack.mData->mRequestNo, pack);
      ret &= enqueFeatureStream(param, pack);
    }
  } else {
    ret = false;
    CAM_ULOGME("checkValidEnqueData failed! please check input!");
  }
  TRACE_FUNC_EXIT();
  return ret;
}

MVOID BokehWrapper::initWrapper() {
  TRACE_FUNC_ENTER();
  initImgStream();
  initISPHal();
  initBufferPool();
  initFrameBuilder();
  TRACE_FUNC_EXIT();
}

MVOID BokehWrapper::initImgStream() {
  TRACE_FUNC_ENTER();
  char name[sizeof(mUser)];
  std::strncpy(name, mUser, sizeof(name) - 1);
  name[sizeof(name) - 1] = '\0';

  mImgStream = NSImgStream::IImgStream::createInstance(name);
  NSImgStream::ImgInitParam imgInitParam;
  imgInitParam.mMaxFps = mUsageHint.mReqFPS;
  imgInitParam.mMaxInOutWidth = mUsageHint.mStreamingSize.w;
  imgInitParam.mMaxInOutHeight = mUsageHint.mStreamingSize.h;
  imgInitParam.mPriority = isStereoRecord()
                             ? NSImgStream::IMG_PRIORITY_RECORD
                             : NSImgStream::IMG_PRIORITY_PREVIEW;
  if (mImgStream == nullptr || !mImgStream->init(imgInitParam)) {
    CAM_ULOGME("Init ImgStream Failed! ImgStream(%p)",
                static_cast<void*>(mImgStream.get()));
  }
  TRACE_FUNC_EXIT();
}

MVOID BokehWrapper::initISPHal() {
  TRACE_FUNC_ENTER();
  mSensorContextMap.init(mUsageHint.mSensorIDs);
  TRACE_FUNC_EXIT();
}

MVOID BokehWrapper::initBufferPool() {
  TRACE_FUNC_ENTER();
  size_t __size = 0;
  auto ptr = mSensorContextMap.find(mUsageHint.mMasterID);
  if (ptr && ptr->mISPHal) {
    __size = ptr->getISPBufferSize();
  }

  {
    MUINT32 bufCount = 4;  // not sure about tuning size
    MSize tuningSize = MSize(__size, 1);
    const char* caller = "BOKEH_P2B_TUNING_BUF";
    Timer timer(MTRUE);
    // fill in buffer config info
    PoolConfig config;
    config.size = tuningSize;
    config.format = eImgFmt_BLOB;
    config.usage = ImageBufferPool::USAGE_HW_AND_SW;
    config.allocateCB = allocateCB;
    config.releaseCB = releaseCB;
    mTuningPool = ImageBufferPool::create(mUser, caller, config);
    if (mTuningPool == nullptr) {
      CAM_ULOGME("Create [%s] failed.", caller);
    } else {
      for (MUINT32 i = 0; i < bufCount; ++i) {
        if (!mTuningPool->allocate()) {
          CAM_ULOGME("Allocate [%s] buffer failed.", caller);
        }
      }
    }
    timer.stop();
    CAM_ULOGMD("Dynamic Tuning pool allocate: %u bufs in %d ms",
                bufCount, timer.getElapsed());
  }
  TRACE_FUNC_EXIT();
}

MVOID BokehWrapper::initFrameBuilder() {
  TRACE_FUNC_ENTER();
  mFrameBuilder = std::make_shared<FrameBuilder>(mUser);
  mISPParamBuilder = std::make_shared<ISPParamBuilder>(mUser);
  // prepare frame template
  MBOOL ret = prepareGeneralFrame();
  if (!ret) {
    CAM_ULOGME("[%s] Failed, check frame config", mUser);
  }
  TRACE_FUNC_EXIT();
}

MBOOL BokehWrapper::prepareGeneralFrame() {
  TRACE_FUNC_ENTER();
  MBOOL ret = MTRUE;
  FrameBuilder::FrameConfig config;
  config.mFrameID = 0;
  config.mScenPath = NSImgStream::IMG_SCENARIO_BOKEH;
  config.mDumpHint = mUsageHint.mDumpHint;
  // input
  config.mvIn.emplace_back(NSImgStream::IMG_PORT_IMGI);
  config.mvIn.emplace_back(NSImgStream::IMG_PORT_CNR_BLURMAPI);
  // output
  config.mvOut.emplace_back(NSImgStream::IMG_PORT_WDMAO);
  // extra param
  config.mvExtra.emplace_back(NSImgStream::IMG_EXTRA_PARAM_ID_SRZ_INFO);
  // refine output
  auto refineOutput = [&]() {
    if (!isCustomZone() && isStereoRecord()) {
      config.mvOut.emplace_back(NSImgStream::IMG_PORT_WROTO);
      CAM_ULOGMD("refineOutput in config level: user(%s)", mUser);
    }
  };
  refineOutput();
  //
  ret = mFrameBuilder->configFrame(mGeneralParam, config);
  TRACE_FUNC_EXIT();
  return ret;
}

MVOID BokehWrapper::allocateCB(const mcam::IImageBuffer* img,
                        const PoolConfig::CBParam& cbParam) {
  (void)cbParam;
  NSImgStream::IImgStream::registerImgBuf(img);
}

MVOID BokehWrapper::releaseCB(const mcam::IImageBuffer* img,
                       const PoolConfig::CBParam& cbParam) {
  (void)cbParam;
  NSImgStream::IImgStream::unRegisterImgBuf(img);
}

MBOOL BokehWrapper::isCustomZone() const {
  return mMode == IBokehWrapper::MODE_CUSTOM_ZONE;
}

MBOOL BokehWrapper::isStereoRecord() const {
  return mUsageHint.mScenario ==
           StereoHAL::ENUM_STEREO_SCENARIO::eSTEREO_SCENARIO_RECORD;
}

MBOOL BokehWrapper::checkValidEnqueData(const BokehEnqueData_Base& data) {
  TRACE_FUNC_ENTER();
  MBOOL ret = MTRUE;
  if (data.mHalIn == nullptr || data.mHalOut == nullptr ||
      data.mAppIn == nullptr || data.mAppOut == nullptr ||
      data.mYUVImg == nullptr || data.mDMBG == nullptr ||
      data.mBokYUV == nullptr || data.mCookie == nullptr ||
      data.mCallback == nullptr) {
    ret = MFALSE;
    CAM_ULOGME("NULLPTR! ReqNo(%u) FrameNo(%u) MasterID(%u) "
               "HalIn(%p) HalOut(%p) AppIn(%p) AppOut(%p) "
               "YuvIn(%p) DMBG(%p) BokYuv(%p) cookie(%p) cb(%p)",
                data.mRequestNo, data.mMWFrameNo, data.mMasterID,
                const_cast<void*>(static_cast<const void*>(data.mHalIn)),
                const_cast<void*>(static_cast<const void*>(data.mHalOut)),
                const_cast<void*>(static_cast<const void*>(data.mAppIn)),
                const_cast<void*>(static_cast<const void*>(data.mAppOut)),
                const_cast<void*>(static_cast<const void*>(data.mYUVImg)),
                const_cast<void*>(static_cast<const void*>(data.mDMBG)),
                const_cast<void*>(static_cast<const void*>(data.mBokYUV)),
                const_cast<void*>(data.mCookie),
                reinterpret_cast<void*>(data.mCallback));
  }
  //
  if (!isCustomZone() && isStereoRecord()) {
    auto& casted = const_cast<BokehEnqueData&>(
      static_cast<const BokehEnqueData&>(data));
    if (casted.mRecordOut == nullptr) {
      ret = MFALSE;
      CAM_ULOGME("NULLPTR! ReqNo(%u) PreviewOut(%p) RecordOut(%p)",
                 casted.mRequestNo,
                 static_cast<void*>(casted.mBokYUV),
                 static_cast<void*>(casted.mRecordOut));
    }
  }
  TRACE_FUNC_EXIT();
  return ret;
}

bool BokehWrapper::buildGeneralFrame(T_Param& imgParam, BokehEnquePack& pack) {
  TRACE_FUNC_ENTER();
  MBOOL ret = MTRUE;
  auto dataPtr = pack.mData;
  // general
  const MUINT32 reqNo = dataPtr->mRequestNo;
  const MUINT32 frameNo = dataPtr->mMWFrameNo;
  const MUINT32 masterID = dataPtr->mMasterID;
  // mata
  IMetadata* pHalIn = dataPtr->mHalIn;
  IMetadata* pHalOut = dataPtr->mHalOut;
  IMetadata* pAppIn = dataPtr->mAppIn;
  IMetadata* pAppOut = dataPtr->mAppOut;
  // buffer
  mcam::IImageBuffer* pYuvIn = dataPtr->mYUVImg;
  mcam::IImageBuffer* pDmbg = dataPtr->mDMBG;
  mcam::IImageBuffer* pBokYuv = dataPtr->mBokYUV;
  ImgBuffer pTuning = pack.mTuningImg;
  //
  MSize dmbgSize = pDmbg->getImgSize();
  MSize yuvInSize = pYuvIn->getImgSize();
  MSize bokehYuvSize = pBokYuv->getImgSize();

  DEBUG_LOGD("reqNo(%u) yuvIn(%dx%d) dmbg(%dx%d) bokYuv(%dx%d)",
              reqNo, yuvInSize.w, yuvInSize.h, dmbgSize.w, dmbgSize.h,
              bokehYuvSize.w, bokehYuvSize.h);

  auto createSRZInfo = [&](MSize inputSize, MSize outputSize)
      -> NSImgStream::SRZInfo {
    NSImgStream::SRZInfo _srzInfo;
    _srzInfo.srzId = NSImgStream::IMG_SRZ_ID_CNRSRZ;
    _srzInfo.srzratio = NSImgStream::IMG_RESIZE_ANYRATIO;
    _srzInfo.in_w = inputSize.w;
    _srzInfo.in_h = inputSize.h;
    _srzInfo.crop_w = inputSize.w;
    _srzInfo.crop_h = inputSize.h;
    _srzInfo.crop_x = 0;
    _srzInfo.crop_y = 0;
    _srzInfo.out_w = outputSize.w;
    _srzInfo.out_h = outputSize.h;
    _srzInfo.crop_floatX = 0;
    _srzInfo.crop_floatY = 0;
    return _srzInfo;
  };
  /*********************** FrameBuilder ***********************/
  imgParam.mpCookie = static_cast<void*>(&pack);
  imgParam.mpfnCB = onImgStreamCB;

  FrameBuilder::FrameRequest request;
  request.mFrameID = 0;
  // input
  request.mInMap.emplace(
    std::make_pair(NSImgStream::IMG_PORT_IMGI, pYuvIn));
  request.mInMap.emplace(
    std::make_pair(NSImgStream::IMG_PORT_CNR_BLURMAPI, pDmbg));
  // output
  auto wdma = std::make_pair(pBokYuv, MRect(MPoint(0, 0), yuvInSize));
  request.mOutMap.emplace(
    std::make_pair(NSImgStream::IMG_PORT_WDMAO, wdma));
  // refine output
  auto refineOutput = [&]() {
    if (!isCustomZone() && isStereoRecord()) {
      auto pRecordOut = dataPtr->mRecordOut;
      MSize recordSize = pRecordOut->getImgSize();
      auto wroto = std::make_pair(pRecordOut, MRect(MPoint(0, 0), yuvInSize));
      request.mOutMap.emplace(
        std::make_pair(NSImgStream::IMG_PORT_WROTO, wroto));
      CAM_ULOGMD("refineOutput: user(%s) preview(%dx%d) record(%dx%d)",
                 mUser, bokehYuvSize.w, bokehYuvSize.h,
                 recordSize.w, recordSize.h);
    }
  };
  refineOutput();
  // simple resize for blur map
  request.mSRZInfo = createSRZInfo(dmbgSize, yuvInSize);
  // build
  ret &= mFrameBuilder->buildFrame(imgParam, request);
  /*********************** ISPParamBuilder ***********************/
  auto stageID = isStereoRecord() ? NSIspTuning::EStage_P2_BOK_VR
                                  : NSIspTuning::EStage_P2_BOK_PV;
  auto actionID = isStereoRecord() ? NSIspTuning::EAction_Video
                                   : NSIspTuning::EAction_Preview;
  auto pContext = mSensorContextMap.find(masterID);
  if (pContext == nullptr ||
      !mISPParamBuilder->buildISPParam(
                           imgParam.mvFrameParams.at(0),
                           pContext,
                           stageID,
                           actionID,
                           pHalIn,
                           pHalOut,
                           pAppIn,
                           pAppOut,
                           pTuning->getBufPtr())) {
    ret = MFALSE;
    CAM_ULOGME("buildISPParam failed! reqNo(%u) masterID(%u) "
                "EnquePackSize(%zu) pContext(%p) pTuning(%p)",
                reqNo, masterID, mEnquePack.size(),
                static_cast<void*>(pContext.get()),
                static_cast<void*>(pTuning->getBufPtr()));
  }
  TRACE_FUNC_EXIT();
  return ret;
}

bool BokehWrapper::enqueFeatureStream(std::shared_ptr<T_Param>& param,
                                      const BokehEnquePack& pack) {
  TRACE_FUNC_ENTER();
  bool ret = true;
  DEBUG_LOGD("reqNo(%u) masterID(%u) enque start",
             pack.mData->mRequestNo, pack.mData->mMasterID);
  if (!mImgStream->enque(param)) {
    ret = false;
    CAM_ULOGME("[%s] ImgStream enque failed", mUser);
  }
  TRACE_FUNC_EXIT();
  return ret;
}

void BokehWrapper::onImgStreamCB(const std::shared_ptr<const T_Param> param) {
  TRACE_FUNC_ENTER();
  BokehEnquePack* pPack = reinterpret_cast<BokehEnquePack*>(param->mpCookie);
  BokehWrapper* pBokeh = reinterpret_cast<BokehWrapper*>(pPack->mTag);
  const MUINT32 reqNo = pPack->mData->mRequestNo;
  const MUINT32 masterID = pPack->mData->mMasterID;
  DEBUG_LOGD("reqNo(%u) masterID(%u) enque end, T_Param ref count=%ld",
              reqNo, masterID, param.use_count());
  std::lock_guard<std::mutex> lock(pBokeh->mLock);
  auto search = pBokeh->mEnquePack.find(reqNo);
  if (search == pBokeh->mEnquePack.end()) {
    CAM_ULOGME("reqNo(%u) is missing, might released!", reqNo);
  } else {
    pPack->mData->mCallback(*(pPack->mData.get()));
    pBokeh->mEnquePack.erase(search);
    DEBUG_LOGD("Remove reqNo(%u), pack size=%zu",
               reqNo, pBokeh->mEnquePack.size());
  }
  TRACE_FUNC_EXIT();
}

MVOID BokehWrapper::uninitWrapper() {
  TRACE_FUNC_ENTER();
  uninitImgStream();
  uninitISPHal();
  uninitBufferPool();
  uninitFrameBuilder();
  TRACE_FUNC_EXIT();
}

MVOID BokehWrapper::uninitImgStream() {
  TRACE_FUNC_ENTER();
  if (mImgStream) {
    mImgStream->uninit();
    mImgStream = nullptr;
  }
  TRACE_FUNC_EXIT();
}

MVOID BokehWrapper::uninitISPHal() {
  TRACE_FUNC_ENTER();
  mSensorContextMap.uninit();
  TRACE_FUNC_EXIT();
}

MVOID BokehWrapper::uninitBufferPool() {
  TRACE_FUNC_ENTER();
  ImageBufferPool::destroy(mTuningPool);
  TRACE_FUNC_EXIT();
}

MVOID BokehWrapper::uninitFrameBuilder() {
  TRACE_FUNC_ENTER();
  mFrameBuilder = nullptr;
  mISPParamBuilder = nullptr;
  TRACE_FUNC_EXIT();
}

}  // namespace NSDepthMap
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam
