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
#define PIPE_CLASS_TAG "EISNode"

#include "featurePipe/streaming/EISNode.h"

#include <sys/resource.h>
#include <sys/stat.h>
#include <p2g/wrapper/WMRUtil.h>

#include <algorithm>
#include <string>
#include "featurePipe/core/include/PipeLog.h"
#include "mtkcam-interfaces/def/PriorityDefs.h"
#include "mtkcam-interfaces/feature/fsc/fsc_ext.h"
#include "mtkcam-interfaces/feature/utils/FeatureCache.h"
#include "mtkcam-interfaces/feature/eis/eis_hal_mgr.h"
#include "mtkcam-interfaces/utils/debug/Properties.h"
#include "mtkcam-interfaces/utils/cat/CamAutoTestLogger.h"
#include "mtkcam-interfaces/hw/camsys/cam_coordinator/types.h"
#include "mtkcam-core/feature/eis/eis_hal_imp.h"
#include "WarpBase.h"
#define PIPE_TRACE TRACE_EIS_NODE

CAM_ULOG_DECLARE_MODULE_ID(MOD_FPIPE_STREAMING);

#define EISNODE_THREAD_PRIORITY (NICE_CAMERA_PASS2 - 3)

#define EISNODE_DEBUG_FSC_BUFFER "vendor.debug.eis.fsc"
#define EISNODE_DUMP_FOLDER_PATH "/data/vendor/dump"
#define EIS_TIMEOUT_MS 100
#define TWIN_WARP_BUF_NUM 12
#define SINGLE_WARP_BUF_NUM 6

#define IF_NULL_RETURN_VALUE(input, ret) \
  if (input == NULL) {                   \
    MY_LOGW("NULL value!");              \
    return ret;                          \
  }

using std::map;
using std::vector;
using NSCam::Feature::EISCache;

#if SUPPORT_EIS

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {

EISNode::EISNode(const char* name)
    : CamNodeULogHandler(Utils::ULog::MOD_STREAMING_EIS),
      StreamingFeatureNode(name) {
  TRACE_FUNC_ENTER();
  // refer to AE_EXP_SETTING_MODE_T for fusionBase
  mFusionBaseFrame = property_get_int32(
    "vendor.debug.p2s.vhdr.fusionbaseframe", AE_EXP_MODE_SE_T);
  MINT32 eis_mode = NSCam::Utils::Properties::property_get_int32(
    "vendor.debug.algo.eis.mode", ALGO_EIS50_MODE);
  if (eis_mode == ALGO_EIS35_MODE) {
    mWarpGridSize = MSize(EIS35_WARPMAP_WIDTH, EIS35_WARPMAP_HEIGHT);
  } else {
    mWarpGridSize = MSize(EIS50_WARPMAP_WIDTH, EIS50_WARPMAP_HEIGHT);
  }

  mEnableDump =
      (getPropertyValue(EISNODE_DEBUG_FSC_BUFFER, 0) == 1) ? MTRUE : MFALSE;
  (void) memset(mSatEisInitParam.satToEis_realtimeParams, 0,
    sizeof(mSatEisInitParam.satToEis_realtimeParams));
  TRACE_FUNC_EXIT();
}

EISNode::~EISNode() {
  TRACE_FUNC_ENTER();
  TRACE_FUNC_EXIT();
}

MBOOL EISNode::onData(DataID id, const RequestPtr& data) {
  TRACE_FUNC_ENTER();
  TRACE_FUNC("Frame %d: %s arrived", data->mRequestNo, ID2Name(id));
  MBOOL ret = MFALSE;
  if (id == ID_P2G_TO_EIS_P2DONE || id == ID_ROOT_TO_EIS) {
    mRequestData.enque(data, data->mRequestNo);
    ret = MTRUE;
  }
  TRACE_FUNC_EXIT();
  return ret;
}

MBOOL EISNode::onData(DataID id, const WarpInCropData& data) {
  TRACE_FUNC("%s arrived, value=%fx%f", ID2Name(id),
    data.mData.rect.s.w, data.mData.rect.s.h);
  if (id == ID_P2A_TO_EIS) {
    mWarpInCrops.enque(data, data.getID());
  }
  return true;
}

MBOOL EISNode::onData(DataID id, const SatToEisData& data) {
  TRACE_FUNC("%s arrived, valid(%d) frameNo(%d) reqNo(%d)", ID2Name(id),
    data.mData.validity, data.mData.frame_number, data.mData.request_number);
  if (id == ID_PRETPI_TO_EIS) {
    mSatToEisData.enque(data, data.getID());
  }
  return true;
}

MBOOL EISNode::onInit() {
  TRACE_FUNC_ENTER();
  StreamingFeatureNode::onInit();
  // this->setTimeoutMS(EIS_TIMEOUT_MS); TODO(MTK) fix this
  if (!mPipeUsage.supportInlineEIS()) {
    this->addDataQueue(&mWarpInCrops);
  }
  if (mPipeUsage.getTPMaskHasMtkSat()) {
    this->addDataQueue(&mSatToEisData);
    mIsSAT = true;
  } else {
    this->addDataQueue(&mRequestData);
  }

  initEIS();

  mSourceDump = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.eis.sourcedump", mSourceDump);
  mEisDumpMode = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.eis.dump.mode", mEisDumpMode);
  mFlushBatch = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.eis.flush.batch", FLUSH_BATCH_NUM);
  mMaxBufSize.w = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.eis.max.dump.width", mMaxBufSize.w);
  mMaxBufSize.h = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.eis.max.dump.height", mMaxBufSize.h);
  if (mPerfCtrler == NULL) {
    mPerfCtrler = CapturePerfCtrler::createInstance("eis",
      CapturePerfCtrler::kBoostCPU | CapturePerfCtrler::kBoostDRAM);
  }
  TRACE_FUNC_EXIT();
  return MTRUE;
}

MBOOL EISNode::onUninit() {
  TRACE_FUNC_ENTER();

  if (mEisHalMgr) {
    mEisHalMgr->Uninit();
    mEisHalMgr = NULL;
  }

  TRACE_FUNC_EXIT();
  return MTRUE;
}

MBOOL EISNode::onNodeStart() {
  TRACE_FUNC_ENTER();
  MBOOL ret = MFALSE;
  mWMapPoolSize = SINGLE_WARP_BUF_NUM + mEisInfo.queueSize;
  int extraWarp = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.eis.extraWarp", 0);
  mWMapPoolSize += extraWarp;
  int totalMapNum = 0;
  prepareWarpmapPool();
  if (mF0WMapPool != NULL) {
    mF0WMapPool->allocate(mWMapPoolSize);
    totalMapNum += mWMapPoolSize;
    ret = MTRUE;
  }
  if (mRefWMapPool != NULL) {
    mRefWMapPool->allocate(1);
    mRefWarpMap = mRefWMapPool->requestIIBuffer();
  }

  if (mInlineEIS || mScaleNonInline) {
    mScaleF0WMapPool->allocate(mWMapPoolSize);
  }
  if (mInlineEIS) {
    createCameraMVBuf();
    totalMapNum += mWMapPoolSize;
  }
  MY_LOGD("%s allocate %d warpmaps", STR_ALLOCATE, totalMapNum);

  TRACE_FUNC_EXIT();
  return ret;
}

MBOOL EISNode::onNodeStop() {
  TRACE_FUNC_ENTER();
  EISCache::getInstance()->setPrevWMap(NULL, NULL);
  EISCache::getInstance()->resetEISCrop();
  mRefWarpMap = NULL;
  FatImageBufferPool::destroy(mF0WMapPool);
  FatImageBufferPool::destroy(mRefWMapPool);
  if (mInlineEIS || mScaleNonInline) {
    FatImageBufferPool::destroy(mScaleF0WMapPool);
  }
  if (mInlineEIS) {
    FatImageBufferPool::destroy(mCameraMVBufPool);
  }

  if (mQueue.size()) {
    MY_LOGW("Queue not empty size=%zu", mQueue.size());
    mQueue.clear();
    mRefCount = 0;
  }
  TRACE_FUNC_EXIT();
  return MTRUE;
}

void EISNode::onFlush() {
  CTM_NODE_SERIAL_POST_BLOCKING(_onFlush);
}

void EISNode::_onFlush() {
  TRACE_FUNC_ENTER();
  RequestPtr request = NULL;
  EISInData eisData;
  WarpInCropData warpInCrop;
  SatToEisData satToEisData;
  MUINT32 idleTime = mNodeSignal->getIdleTimeMS();
  if (mNodeSignal->getStatus(NodeSignal::STATUS_IN_FLUSH)) {
    MY_LOGI("Need flush!! signal(%d) waitTimeMs(%u)",
            mNodeSignal->getStatus(NodeSignal::STATUS_IN_FLUSH), idleTime);
    this->flushAllProcess(eisData.mData, warpInCrop.mData, mRefCount, request,
      satToEisData.mData);
  }
  TRACE_FUNC_EXIT();
}

void EISNode::processEnque(uint32_t index) {
  CTM_NODE_SERIAL_POST(_processEnque, index);
}

void EISNode::_processEnque(uint32_t index) {
  TRACE_FUNC_ENTER();
  WarpInCropData warpInCrop;
  SatToEisData satToEisData;

  if (!mPipeUsage.supportInlineEIS()) {
    warpInCrop = mWarpInCrops[index];
  }
  if (mIsSAT) {
    satToEisData = mSatToEisData[index];
  }
  RequestPtr request = mIsSAT ? satToEisData.mRequest :
                                mRequestData[index];
  P2_CAM_TRACE_REQ(TRACE_DEFAULT, request);
  EISIn eisIn;
  handleEISIn(request, eisIn);
  MSize inF0 = eisIn.mDefF0 ?
    eisIn.mDefF0->getImgSize() : MSize(0, 0);
  mEISIOSize.inF0 = inF0.size() ? inF0 : mEISIOSize.inF0;
  if (mInlineEIS) {
    mEISIOSize.inF1 = eisIn.mDefF1 ?
      eisIn.mDefF1->getImgSize() : MSize(0, 0);
    mEISIOSize.inME = eisIn.mDefME_curr ?
      eisIn.mDefME_curr->getImgSize() : MSize(0, 0);
    mEISIOSize.inExtF0 = eisIn.mInlineRecF0 ?
      eisIn.mInlineRecF0->getImgSize() : MSize(0, 0);
    mEISIOSize.inExtF1 = eisIn.mInlineRecF1 ?
      eisIn.mInlineRecF1->getImgSize() : MSize(0, 0);
  }
  request->mTimer.startEIS();
  markNodeEnter(request);
  TRACE_FUNC("Frame %d in EIS needEIS=%d queue size=%zu hasRecord=%d",
             request->mRequestNo, request->needEIS(), mQueue.size(),
             request->hasRecordOutput());

  if (request->needEIS()) {
    if (needFlushAll(request)) {
      mInFlush = MTRUE;
      mPerfCtrler->perfBoost();
      this->flushAllProcess(eisIn, warpInCrop.mData, mFlushBatch,
        request, satToEisData.mData);
    } else {
      processEIS(request, eisIn, warpInCrop.mData, satToEisData.mData);
    }
  } else {
    if (mInlineEIS) {
      mEISIOSize.inF1 = eisIn.mDefF1 ?
        eisIn.mDefF1->getImgSize() : MSize(0, 0);
      mEISIOSize.inME = eisIn.mDefME_curr ?
        eisIn.mDefME_curr->getImgSize() : MSize(0, 0);
      mEISIOSize.inExtF0 = eisIn.mInlineRecF0 ?
        eisIn.mInlineRecF0->getImgSize() : MSize(0, 0);
      mEISIOSize.inExtF1 = eisIn.mInlineRecF1 ?
        eisIn.mInlineRecF1->getImgSize() : MSize(0, 0);
    }
    request->mTimer.startEIS();
    markNodeEnter(request);
    TRACE_FUNC("Frame %d in EIS needEIS=%d queue size=%zu hasRecord=%d",
               request->mRequestNo, request->needEIS(), mQueue.size(),
               request->hasRecordOutput());

    if (request->needEIS() && !request->mIsFetchInputFailed) {
      if (needFlushAll(request)) {
        mInFlush = MTRUE;
        mPerfCtrler->perfBoost();
        this->flushAllProcess(eisIn, warpInCrop.mData, mFlushBatch,
          request, satToEisData.mData);
      } else {
        processEIS(request, eisIn, warpInCrop.mData,
          satToEisData.mData);
      }
    } else {
      if (mInlineEIS) {
        WarpImgGroup dummyGroup;
        handleWarpResult(request,
          dummyGroup, ID_EIS_TO_P2G_P, eisIn);
        if (mPipeUsage.supportP2GroupB()) {
          handleWarpResult(request,
            dummyGroup, ID_EIS_TO_P2G_R, eisIn);
        }
      } else {
        WarpImgGroup dummyGroup;
        if (mPipeUsage.supportWarpNode(SFN_HINT::PREVIEW))
          handleWarpResult(request,
            dummyGroup, ID_EIS_TO_WARP_P, eisIn);
        if (mPipeUsage.supportWarpNode(SFN_HINT::RECORD))
          handleWarpResult(request,
            dummyGroup, ID_EIS_TO_WARP_R, eisIn);
      }
    }
  }
  request->mTimer.stopEIS();

  MUINT32 idleTime = mNodeSignal->getIdleTimeMS();
  if (mNodeSignal->getStatus(NodeSignal::STATUS_IN_FLUSH)) {
    MY_LOGI("Need flush!! signal(%d) waitTimeMs(%u)",
            mNodeSignal->getStatus(NodeSignal::STATUS_IN_FLUSH), idleTime);
    RequestPtr tmpRequest = NULL;
    this->flushAllProcess(eisIn, warpInCrop.mData, mRefCount, tmpRequest,
                          satToEisData.mData);
  }

  freeDataQueue(index);

  TRACE_FUNC_EXIT();
}

MVOID EISNode::handleEISIn(const RequestPtr& request, EISIn& eisIn) {
  if (mPipeUsage.supportInlineEIS()) {
    if ((mActiveCameras.size() == 1) || mPipeUsage.getTPMaskHasMtkSat()) {
      // singlecam or MtkSat flow
      const auto& groupA = request->mSFPIn.mGroupA;
      const auto& groupB = request->mSFPIn.mGroupB;
      eisIn.mSensorID = groupA.mSensorID;
      eisIn.mDefF0 = getFirst(groupA.mInF0s);
      eisIn.mDefF0Clip = groupA.mInF0Clip;
      eisIn.mDefF1 = getFirst(groupA.mInF1s);
      eisIn.mDefF1Clip = groupA.mInF1Clip;
      eisIn.mDefME_curr = getFirst(groupA.mInME_CURRs);

      eisIn.mInlineRecF0 = getFirst(groupB.mInF0s);
      eisIn.mInlineRecF0Clip = groupB.mInF0Clip;
      eisIn.mInlineRecF1 = getFirst(groupB.mInF1s);
      eisIn.mInlineRecF1Clip = groupB.mInF1Clip;
    } else {
      // sample PreTPI
      P2GIn* p2gin = nullptr;
      switch (request->mMasterGroupID) {
        case SFPIO::GroupID::IN_A:
          p2gin = &request->mSFPIn.mGroupA;
          break;
        case SFPIO::GroupID::IN_B:
          p2gin = &request->mSFPIn.mGroupB;
          break;
        case SFPIO::GroupID::IN_C:
          p2gin = &request->mSFPIn.mGroupC;
          break;
        default:
          MY_LOGF("GroupID is invalid!");
          break;
      }
      eisIn.mSensorID = p2gin->mSensorID;
      eisIn.mDefF0 = getFirst(p2gin->mInF0s);
      eisIn.mDefF0Clip = p2gin->mInF0Clip;
      eisIn.mDefF1 = getFirst(p2gin->mInF1s);
      eisIn.mDefF1Clip = p2gin->mInF1Clip;
      eisIn.mDefME_curr = getFirst(p2gin->mInME_CURRs);

      eisIn.mInlineRecF0 = p2gin->mInExF0;
      eisIn.mInlineRecF0Clip = p2gin->mInExF0Clip;
      eisIn.mInlineRecF1 = p2gin->mInExF1;
      eisIn.mInlineRecF1Clip = p2gin->mInExF1Clip;
    }
  } else {
    auto setEISIn = [](EISIn& _eisIn, const P2GIn& _p2gin) {
      _eisIn.mSensorID = _p2gin.mSensorID;
      _eisIn.mDefF0 = getFirst(_p2gin.mInF0s);
      _eisIn.mDefF0Clip = _p2gin.mInF0Clip;
      _eisIn.mDefF1 = getFirst(_p2gin.mInF1s);
      _eisIn.mDefF1Clip = _p2gin.mInF1Clip;
      _eisIn.mDefME_curr = getFirst(_p2gin.mInME_CURRs);
    };
    if (request->mSFPIn.mGroupA.isValid()) {
      setEISIn(eisIn, request->mSFPIn.mGroupA);
    } else if (request->mSFPIn.mGroupB.isValid()) {
      setEISIn(eisIn, request->mSFPIn.mGroupB);
    } else if (request->mSFPIn.mGroupC.isValid()) {
      setEISIn(eisIn, request->mSFPIn.mGroupC);
    }
  }
  IMetadata* halmeta = request->getHalMeta(eisIn.mSensorID);
  if (halmeta != NULL) {
    IMetadata::IEntry resizedRawCropEntry =
      halmeta->entryFor(MTK_P2NODE_RAW_RESIZE_CROP_REGION);
    if (!resizedRawCropEntry.isEmpty()) {
      MRect vseCrop;
      vseCrop.p.x = resizedRawCropEntry.itemAt(1, Type2Type<MINT64>());
      vseCrop.p.y = resizedRawCropEntry.itemAt(2, Type2Type<MINT64>());
      vseCrop.s.w = resizedRawCropEntry.itemAt(3, Type2Type<MINT64>());
      vseCrop.s.h = resizedRawCropEntry.itemAt(4, Type2Type<MINT64>());
      eisIn.mDefF0Clip = eisIn.mInlineRecF0Clip = vseCrop;
      MY_LOGD("Replace inCrop with VSE crop(%d,%d,%dx%d)",
        vseCrop.p.x, vseCrop.p.y, vseCrop.s.w, vseCrop.s.h);
    }
  } else {
    MY_LOGW("halmeta is NULL");
  }
  if (request->mLog.getLogLevel()) {
    MSize defSize = eisIn.mDefF0 != NULL ?
      MSize(eisIn.mDefF0->getImgSize().w, eisIn.mDefF0->getImgSize().h) :
      MSize(0, 0);
    MSize extSize = eisIn.mInlineRecF0 != NULL ?
      MSize(eisIn.mInlineRecF0->getImgSize().w,
            eisIn.mInlineRecF0->getImgSize().h) :
      MSize(0, 0);
    MY_S_LOGD_IF(1, request->mLog,
      "EIS size verify def(%dx%d) ext(%dx%d)",
      defSize.w, defSize.h, extSize.w, extSize.h);
  }
}

MBOOL EISNode::initEIS() {
  TRACE_FUNC_ENTER();

  mEisInfo.mode = mPipeUsage.getEISMode();
  mEisInfo.factor = mPipeUsage.getEISFactor();
  mEisInfo.videoConfig = mPipeUsage.getEISVideoConfig();
  mEisInfo.queueSize = mPipeUsage.getEISQueueSize();
  mEisInfo.previewEIS = mPipeUsage.supportPreviewEIS();
  mEisInfo.tkEIS = mPipeUsage.isTkEIS();
  mEisInfo.eisEffect = mPipeUsage.isEisEffectOn();
  mCurSensorId = mSensorIndex;
  mInlineEIS = mPipeUsage.supportInlineEIS();
  mScaleNonInline = !mInlineEIS && mPipeUsage.isScaledDispBuf();
  mActiveCameras = mPipeUsage.getAllSensorIDs_INT();
  for (const auto& sensorId : mActiveCameras) {
    MY_LOGD("getAllSensorIDs[%d]", sensorId);
    mDynRefCnt[sensorId] = 0;
  }
  MY_LOGF_IF(!mEisInfo.previewEIS, "preview EIS should be supported!");

  // refer to AE_EXP_SETTING_MODE_T for fusionBase
  MUINT32 vhdrExpBase = mPipeUsage.getVhdrExposureBase();
  switch (vhdrExpBase) {
    case camsys::camcoordinator::SYNC_EXP_BASE_SE:
      mFusionBaseFrame = AE_EXP_MODE_SE_T;
      break;
    case camsys::camcoordinator::SYNC_EXP_BASE_LE:
      mFusionBaseFrame = AE_EXP_MODE_NE_T;
      break;
    default:
      if (vhdrExpBase != camsys::camcoordinator::SYNC_EXP_BASE_DEFAULT)
        MY_LOGW("Unknown vhdrExpBase(%d)", vhdrExpBase);
      mFusionBaseFrame = AE_EXP_MODE_SE_T;
      break;
  }
  mFusionBaseFrame = property_get_int32(
    "vendor.debug.p2s.vhdr.fusionbaseframe", mFusionBaseFrame);

  if (mPipeUsage.supportFSC()) {
    mFSCInfo.isEnabled = MTRUE;
    mFSCInfo.numSlices = FSC_MAX_NUM_VERTICAL_SAMPLES;
  }

  mEisHalMgr = std::make_shared<EisHalMgr>(mEisInfo, mActiveCameras);
  if (mEisHalMgr == NULL) {
    MY_LOGE("FeaturePipe_EisNode: Create EIS Instance failed");
    return MFALSE;
  }

  if (!mEisHalMgr->Init()) {
    MY_LOGE("FeaturePipe_EisNode: mEisHalMgr init failed");
    return MFALSE;
  }

  TRACE_FUNC_EXIT();
  return MTRUE;
}

MVOID EISNode::uninitEIS() {}

MVOID EISNode::prepareWarpmapPool() {
  PoolConfig config;
  config.size = mWarpGridSize;
  config.format = eImgFmt_WARP_2PLANE;
  config.usage = FatImageBufferPool::USAGE_HW_AND_SW;
  config.strideByteAlign = ByteAlign::ALIGN_16_Byte;

  mF0WMapPool = FatImageBufferPool::create(
    BUFFER_CLIENT_NAME, "eis_wmapF0", config);
  mRefWMapPool = FatImageBufferPool::create(
    BUFFER_CLIENT_NAME, "eis_ref", config);

  if (mInlineEIS || mScaleNonInline) {
    mScaleF0WMapPool = FatImageBufferPool::create(
        BUFFER_CLIENT_NAME, "eis_wmapF0Scale", config);
  }
  MY_LOGD("Warp Matrix = Grid W(%d), H(%d), EISMode(0x%x) refineMap-w(%zu)",
          mWarpGridSize.w, mWarpGridSize.h, mEisInfo.mode,
          mF0WMapPool->getImageInfo().mStrideInBytes[0] / sizeof(MINT32));
}

MVOID EISNode::processEIS(const RequestPtr& request, const EISIn& eisIn,
    const WarpInCrop& warpInCrop, const SatToEisParam& satToEisData) {
  TRACE_FUNC_ENTER();
  EIS_HAL_CONFIG_DATA config;
  MUINT32 masterID = eisIn.mSensorID.u32();

  if (masterID != mCurSensorId) {
    MY_LOGD("sensorId changed %d->%d, push refCount(%d) to SwitchStack",
        mCurSensorId, masterID, mRefCount);
    for (size_t i = 0; i < mDynRefCnt[mCurSensorId]; i++) {
      mSwitchFlushID.push(mCurSensorId);
    }
    mDynRefCnt[mCurSensorId] = 0;
    mStreamOrder++;
    mCurSensorId = masterID;
  }

  prepareEIS(request, eisIn, config, warpInCrop, satToEisData);
  if (EIS_MODE_IS_EIS_30_ENABLED(mEisInfo.mode)) {
    FlushInfo info(true, false);
    processEIS30(request, config, eisIn, info);
  } else {
    MY_LOGE("Frame %d missing EISMode(%d)", request->mRequestNo, mEisInfo.mode);
  }

  TRACE_FUNC_EXIT();
}

MBOOL EISNode::prepareEIS(const RequestPtr& request,
                          const EISIn& eisIn,
                          EIS_HAL_CONFIG_DATA& config,
                          const WarpInCrop& warpInCrop,
                          const SatToEisParam& satToEisData) {
  TRACE_FUNC_ENTER();
  MBOOL ret = MFALSE;
  EisPplData pplData;
  prepareEISPplData(pplData, eisIn, request);
  extractConfig(request, pplData, eisIn, mEISHalCfgData, warpInCrop,
    satToEisData);
  ret = applyConfig(request, mEISHalCfgData);
  (void) memcpy(&config, &mEISHalCfgData, sizeof(EIS_HAL_CONFIG_DATA));
  calcEISCropRect(eisIn, config);
  TRACE_FUNC_EXIT();
  return ret;
}

// ======================
MINT64 getVhdrTS(const EISNode::EisPplData& pplData,
                const IMetadata* halIn, const MINT64& originTS) {
  MINT64 timestamp = originTS;

  if (pplData.hdrHalModeValid) {
    IMetadata::getEntry<MINT64>(halIn,
                      MTK_VHDR_MULTIFRAME_TIMESTAMP, timestamp);
    TRACE_FUNC("originTS=%" PRId64 ", MULTIFRAME timestamp=%" PRId64 "",
      originTS, timestamp);
  } else {
    MY_LOGE("Cannot get MTK_HDR_FEATURE_HDR_HAL_MODE");
  }
  return timestamp;
}

MINT64 getVhdrExpTime(const EISNode::EisPplData& pplData,
              const IMetadata* halIn, const MUINT32& fusBase) {
  MINT64 expTime = 0;

  if (pplData.hdrHalModeValid) {
    // FusionBase frame exposure time in ns
    IMetadata::getEntry<MINT64>(halIn, MTK_VHDR_MULTIFRAME_EXPOSURE_TIME,
              expTime, fusBase);
  } else {
    MY_LOGE("Cannot get MTK_HDR_FEATURE_HDR_HAL_MODE");
  }

  return expTime;
}

MBOOL getEisAeInfo(EISNode::EisPplData& pplData, const MUINT32& fusBase,
                          const IMetadata* halIn,
                          const IMetadata* p1App) {
  TRACE_FUNC_ENTER();
  MINT64 expTime = 0;
  MINT32 expTimeUs = 0;
  MINT32 validExpNum = 0;

  if (pplData.expNumValid && (pplData.expNum >= 2)) {
    expTime = getVhdrExpTime(pplData, halIn, fusBase);
  } else {
    if (!IMetadata::getEntry<MINT64>(p1App,
          MTK_SENSOR_EXPOSURE_TIME, expTime)) {
      MY_LOGW("cannot get MTK_SENSOR_EXPOSURE_TIME");
    }
  }

  expTimeUs = expTime / ((MINT64)1000);
  pplData.expTime = pplData.longExpTime = expTimeUs;

  TRACE_FUNC_EXIT();
  return MTRUE;
}

MBOOL getAfPosition(EIS_AF_DATA& afData,
    const IMetadata* halIn) {
  NSCam::IMetadata::Memory afOutput;
  if (!IMetadata::getEntry<IMetadata::Memory>(halIn,
          MTK_3A_AF_PERFRAME_RESULT, afOutput)) {
    MY_LOGE("cannot get AF_PERFRAME_RESULT");
    return false;
  }

  const mtk::hal3a::mtk_hal3a_af_info *afInfo =
      reinterpret_cast<const mtk::hal3a::mtk_hal3a_af_info *>(
          afOutput.array());
  if (!afInfo) {
    MY_LOGE("Cannot cast mtk_hal3a_af_info pointer");
    return false;
  }

  if ((afInfo->focus_range_max - afInfo->focus_range_min) != 0) {
    afData.afPos =
      static_cast<float>(afInfo->ref_cur_dac - afInfo->focus_range_min) /
        (afInfo->focus_range_max - afInfo->focus_range_min);
  }
  if ((afInfo->zoom_range_max - afInfo->zoom_range_min) != 0) {
    afData.ozPos =
      static_cast<float>(afInfo->zoom_position - afInfo->zoom_range_min) /
        (afInfo->zoom_range_max - afInfo->zoom_range_min);
  }

  TRACE_FUNC("getAfPosition AF(%d,%d,%d) OZ(%d,%d,%d) result:(%f,%f)",
    afInfo->ref_cur_dac, afInfo->focus_range_max, afInfo->focus_range_min,
    afInfo->zoom_position, afInfo->zoom_range_max, afInfo->zoom_range_min,
    afData.afPos, afData.ozPos);

  return true;
}

MBOOL EISNode::prepareEISPplData(
    EisPplData& pplData,
    const EISIn& eisIn,
    const RequestPtr& request) {
  TRACE_FUNC_ENTER();
  MINT32 validExpNum = 0;
  MINT32 hdrHalMode = 0;
  IMetadata* p1App = request->getP1AppMeta(eisIn.mSensorID);
  IMetadata* halIn = request->getHalMeta(eisIn.mSensorID);
  const auto& sensorData = request->mP2Pack.getSensorData(
                                  eisIn.mSensorID.u32());
  const SFPIO::P1Data& p1Data = request->getP1Data(eisIn.mSensorID);
  MINT64 timestamp = p1Data.mP1TSInfo.mFrameStartTS;
  pplData.iso = p1Data.mISO;

  if (!IMetadata::getEntry<MINT64>(p1App,
          MTK_SENSOR_ROLLING_SHUTTER_SKEW, pplData.rst)) {
    MY_LOGE("query MTK_SENSOR_ROLLING_SHUTTER_SKEW failed!");
  }

  pplData.expNumValid = IMetadata::getEntry<MINT32>(halIn,
          MTK_3A_FEATURE_AE_VALID_EXPOSURE_NUM, pplData.expNum);
  pplData.hdrHalModeValid = IMetadata::getEntry<MINT32>(halIn,
          MTK_HDR_FEATURE_HDR_HAL_MODE, pplData.hdrHalMode);
  if (pplData.expNumValid && (pplData.expNum >= 2)) {
    if (pplData.hdrHalModeValid &&
        (pplData.hdrHalMode & MTK_HDR_FEATURE_HDR_HAL_MODE_STAGGER)) {
      pplData.staggerExpNum = pplData.expNum;
    }
  }
  if (pplData.hdrHalMode != MTK_HDR_FEATURE_HDR_HAL_MODE_OFF) {
    timestamp = getVhdrTS(pplData, halIn, timestamp);
  }

  pplData.eisTs = timestamp;
  pplData.sensorSize = sensorData.mSensorSize;
  getEisAeInfo(pplData, mFusionBaseFrame, halIn, p1App);
  getAfPosition(pplData.afData, halIn);
  pplData.sensorMode = sensorData.mSensorMode;
  return MTRUE;
}
// ======================

MVOID EISNode::extractConfig(const RequestPtr& request,
                             const EisPplData& pplData,
                             const EISIn& eisIn,
                             EIS_HAL_CONFIG_DATA& config,
                             const WarpInCrop& warpInCrop,
                             const SatToEisParam& satToEisData) {
  TRACE_FUNC_ENTER();
  MUINT32 masterId = eisIn.mSensorID.u32();
  mDynPrvRatio = mDynRecRatio = MSizeF(0, 0);
  MSize sensorSize = pplData.sensorSize;
  mStaticWidthRatio = request->getVar<MFLOAT>(SFP_VAR::EIS_WIDTH_RATIO, 0);
  mStaticHeightRatio = request->getVar<MFLOAT>(SFP_VAR::EIS_HEIGHT_RATIO, 0);
  MRect prvWarpInCrop;
  MRect recWarpInCrop;
  MSize prvWarpInSize;
  MSize prvWarpOutSize;
  MSize recWarpInSize;
  MSize recWarpOutSize;
  MSizeF prvOutSizeF;
  MSizeF recOutSizeF;

  char satlog[512] = {0};
  char eislog[512] = {0};
  std::string prefixLog("");
  config.isSAT = mIsSAT;
  config.isTkEIS = mEisInfo.tkEIS;
  if (mIsSAT) {
    if (satToEisData.initParam != NULL) {
      (void) memcpy(&mSatEisInitParam, satToEisData.initParam.get(),
                    sizeof(mSatEisInitParam));
    }
    config.imgBaseData.satInitData = &mSatEisInitParam;
    config.imgBaseData.satRealtimeData = &satToEisData.realtimeParam;

    const SAT_TO_EIS__IMAGE_TRANSFORMATION_SERIES& prvInfo =
      satToEisData.realtimeParam.imageTransformationSeries_Preview;
    const SAT_TO_EIS__IMAGE_TRANSFORMATION_SERIES& recInfo =
      satToEisData.realtimeParam.imageTransformationSeries_Recording;
    prvWarpInCrop = MRect(MPoint(prvInfo.wpe_input_crop_in_tg_domain.x,
                                 prvInfo.wpe_input_crop_in_tg_domain.y),
                          MSize(prvInfo.wpe_input_crop_in_tg_domain.w,
                                prvInfo.wpe_input_crop_in_tg_domain.h));
    prvWarpInSize = MSize(prvInfo.wpe_input_size.w, prvInfo.wpe_input_size.h);
    recWarpInCrop = MRect(MPoint(recInfo.wpe_input_crop_in_tg_domain.x,
                                 recInfo.wpe_input_crop_in_tg_domain.y),
                          MSize(recInfo.wpe_input_crop_in_tg_domain.w,
                                recInfo.wpe_input_crop_in_tg_domain.h));
    recWarpInSize = MSize(recInfo.wpe_input_size.w, recInfo.wpe_input_size.h);
    prvOutSizeF = MSizeF(prvInfo.wpe_output_size.w,
                         prvInfo.wpe_output_size.h);
    prvWarpOutSize = MSize(prvInfo.wpe_output_size.w,
                           prvInfo.wpe_output_size.h);
    recOutSizeF = MSizeF(recInfo.wpe_output_size.w,
                         recInfo.wpe_output_size.h);
    recWarpOutSize = MSize(recInfo.wpe_output_size.w,
                           recInfo.wpe_output_size.h);
    MSizeF prvRatio(prvInfo.wpe_output_size.w / prvInfo.wpe_input_size.w,
                    prvInfo.wpe_output_size.h / prvInfo.wpe_input_size.h);
    MSizeF recRatio(recInfo.wpe_output_size.w / recInfo.wpe_input_size.w,
                    recInfo.wpe_output_size.h / recInfo.wpe_input_size.h);
    mDynPrvRatio = prvRatio;
    mDynRecRatio = recRatio;
    config.prvPQCrop =
      MRectF(MPointF(prvInfo.pqdip_crop.x, prvInfo.pqdip_crop.y),
             MSizeF(prvInfo.pqdip_crop.w, prvInfo.pqdip_crop.h));
    config.recPQCrop =
      MRectF(MPointF(recInfo.pqdip_crop.x, recInfo.pqdip_crop.y),
             MSizeF(recInfo.pqdip_crop.w, recInfo.pqdip_crop.h));
    if (config.prvPQCrop.s.size() != 0) {
      request->setForcePrvCrop(config.prvPQCrop);
    }
    if (config.recPQCrop.s.size() != 0) {
      request->setForceRecCrop(config.recPQCrop);
    }
    if (mInlineEIS) {
      config.prvZoomROI = config.prvPQCrop;
      config.recZoomROI = config.recPQCrop;
    }

    int result = snprintf(satlog, sizeof(satlog),
      "SAT info: PRV(%d,%d,%dx%d)->(%dx%d) out(%dx%d) ratio(%f,%f), "
      "REC(%d,%d,%dx%d)->(%dx%d) out(%dx%d) ratio(%f,%f), "
      "prvPQCrop(%f,%f,%fx%f) recPQCrop(%f,%f,%fx%f), ",
      prvWarpInCrop.p.x, prvWarpInCrop.p.y,
      prvWarpInCrop.s.w, prvWarpInCrop.s.h,
      prvWarpInSize.w, prvWarpInSize.h, prvWarpOutSize.w, prvWarpOutSize.h,
      prvRatio.w, prvRatio.h,
      recWarpInCrop.p.x, recWarpInCrop.p.y,
      recWarpInCrop.s.w, recWarpInCrop.s.h,
      recWarpInSize.w, recWarpInSize.h, recWarpOutSize.w, recWarpOutSize.h,
      recRatio.w, recRatio.h,
      config.prvPQCrop.p.x, config.prvPQCrop.p.y,
      config.prvPQCrop.s.w, config.prvPQCrop.s.h,
      config.recPQCrop.p.x, config.recPQCrop.p.y,
      config.recPQCrop.s.w, config.recPQCrop.s.h);
    if (result < 0) {
      MY_LOGW("snprintf satlog error %d", result);
    }
    prefixLog.append(satlog);
  } else {
    // singlecam flow
    MRectF zoomROI_A = request->getZoomROI(GID_A);
    MRectF zoomROI_B = request->getZoomROI(GID_B);
    if (!mPipeUsage.supportInlineEIS() && mPipeUsage.isScaledDispBuf()) {
      const MRectF& rect = warpInCrop.rect;
      if (rect.s.size() != 0) {
        prvWarpInCrop = MRect(MPoint(rect.p.x, rect.p.y),
                              MSize(rect.s.w, rect.s.h));
      } else {
        MY_LOGE("Invalid warpInCrop data");
      }
    } else {
      prvWarpInCrop = (eisIn.mDefF0Clip.s.size() != 0) ? eisIn.mDefF0Clip :
                                                         mCachedPrvCrop;
    }

    prvWarpInSize = mPipeUsage.isScaledDispBuf() ?
      mPipeUsage.getScaledDisplaySize() :
      mEISIOSize.inF0;
    recWarpInCrop = (eisIn.mInlineRecF0Clip.s.size() != 0) ?
      eisIn.mInlineRecF0Clip :
      (eisIn.mDefF0Clip.s.size() != 0) ?
        eisIn.mDefF0Clip :
        mCachedRecCrop;
    recWarpInSize = (mEISIOSize.inExtF0.size() != 0) ? mEISIOSize.inExtF0 :
                                                       mEISIOSize.inF0;
    // EIS out size update
    if (!mInlineEIS &&
        (zoomROI_A.s.w < recWarpInSize.w) &&
        (zoomROI_A.s.h < recWarpInSize.h) &&
        config.isTkEIS) {
      // transform zoom ratio to warp ratio
      if (mPipeUsage.isScaledDispBuf()) {
        const MRectF& inCrop = warpInCrop.rect;
        P2G::DomainTransform trans;
        trans.accumulate("EISPrv", request->mLog, recWarpInSize, inCrop,
                         prvWarpInSize);
        MRectF newCrop =
          trans.applyTo(request->getDisplayCrop(request->mMasterID.u32()));
        mDynPrvRatio.w = newCrop.s.w / prvWarpInSize.w;
        mDynPrvRatio.h = newCrop.s.h / prvWarpInSize.h;
        prvOutSizeF = MSizeF(mDynPrvRatio.w * prvWarpInSize.w,
                             mDynPrvRatio.h * prvWarpInSize.h);
        mDynRecRatio.w = zoomROI_A.s.w / recWarpInSize.w;
        mDynRecRatio.h = zoomROI_A.s.h / recWarpInSize.h;
        recOutSizeF = MSizeF(mDynRecRatio.w * recWarpInSize.w,
                             mDynRecRatio.h * recWarpInSize.h);
      } else {
        mDynRecRatio.w = zoomROI_A.s.w / recWarpInSize.w;
        mDynRecRatio.h = zoomROI_A.s.h / recWarpInSize.h;
        mDynPrvRatio = mDynRecRatio;
        recOutSizeF = prvOutSizeF =
          MSizeF(mDynRecRatio.w * recWarpInSize.w,
                 mDynRecRatio.h * recWarpInSize.h);
      }
    } else {
      // keep default warp ratio
      prvOutSizeF = MSizeF(mStaticWidthRatio * prvWarpInSize.w,
                           mStaticHeightRatio * prvWarpInSize.h);
      recOutSizeF = MSizeF(mStaticWidthRatio * recWarpInSize.w,
                           mStaticHeightRatio * recWarpInSize.h);
      mDynPrvRatio = mDynRecRatio =
        MSizeF(mStaticWidthRatio, mStaticHeightRatio);
    }
    prvWarpOutSize = prvOutSizeF.toMSize();
    recWarpOutSize = recOutSizeF.toMSize();
    if (mInlineEIS) {
      P2G::DomainTransform prvTrans;
      prvTrans.accumulate("ILEISPrv", request->mLog, prvWarpInSize,
                       mEISIOSize.outF0, prvWarpOutSize);
      config.prvZoomROI = prvTrans.applyTo(zoomROI_A);

      if (mPipeUsage.supportEIS_Q()) {
        P2G::DomainTransform recTrans;
        recTrans.accumulate("ILEISRec", request->mLog, recWarpInSize,
                         mEISIOSize.outExtF0, recWarpOutSize);
        config.recZoomROI = recTrans.applyTo(zoomROI_B);
      } else {
        config.recZoomROI = config.prvZoomROI;
      }
    }
  }

  IStreamingFeaturePipe::GroupInSize groupIn =
    mPipeUsage.getGroupInSize(masterId);
  mMaxStreamSize = groupIn.mP1ExtF0.size() ? groupIn.mP1ExtF0 : groupIn.mP1F0;

  config.sensorIdx = masterId;
  config.sensorSize.w = sensorSize.w;
  config.sensorSize.h = sensorSize.h;
  config.prvWarpInCrop = prvWarpInCrop;
  config.prvWarpInSize = prvWarpInSize;
  config.recWarpInCrop = recWarpInCrop;
  config.recWarpInSize = recWarpInSize;

  config.prvWarpOutSizeF = prvOutSizeF;
  config.prvWarpOutSize.w = prvWarpOutSize.w + 1 & ~1;
  config.prvWarpOutSize.h = prvWarpOutSize.h + 1 & ~1;
  config.recWarpOutSizeF = recOutSizeF;
  config.recWarpOutSize.w = mWarpoutW = recWarpOutSize.w + 1 & ~1;
  config.recWarpOutSize.h = mWarpoutH = recWarpOutSize.h + 1 & ~1;
  config.imgiW = config.recWarpInSize.w;
  config.imgiH = config.recWarpInSize.h;

  config.standard_EIS = mEisInfo.previewEIS;
  config.advanced_EIS = mPipeUsage.supportEIS_Q();
  config.sensorMode = pplData.sensorMode;
  config.iso = pplData.iso;
  config.fps = std::max(request->mP2Pack.getFrameData().mMinFps, 30);
  config.mwRequestNo = request->mLog.getLogMWRequestID();
  config.mwFrameNo = request->mLog.getLogMWFrameID();
  config.mwUKey = request->mP2Pack.getFrameData().mMWUniqueKey;
  config.isInline = mInlineEIS;
  config.staggerNum = pplData.staggerExpNum;
  config.queueSize = mEisInfo.queueSize;
  config.warpmapSize = mWarpGridSize;
  config.warpmapStride = mWarpStrideSize =
    MSize(mF0WMapPool->getImageInfo().mStrideInBytes[0] / sizeof(MINT32),
          mWarpGridSize.h);
  config.camMvData.camMVColumns = mCamMVColumns;
  config.camMvData.camMVRows = mCamMVRows;
  config.eisEffect = mEisInfo.eisEffect;

  config.timestamp = pplData.eisTs;
  config.expTime = pplData.expTime;
  config.longExpTime = pplData.longExpTime;
  config.rst = static_cast<double>(pplData.rst) / 1000000000;
  config.afData.afPos = pplData.afData.afPos;
  config.afData.ozPos = pplData.afData.ozPos;
  config.streamOrder = mStreamOrder;
  config.sourceDump = mSourceDump;

  if (mUsePerFrameSetting) {
    mEISQuickDump = NSCam::Utils::Properties::property_get_int32(
        "vendor.debug.eis.quick.dump", 0);
  }

  if (mSourceDump && request->mRecordNo >= 1) {
    // dump recording scenario
    mDumpIdx = (request->mRecordNo == 1) ? 1 : (mDumpIdx + 1);
  } else if ((mSourceDump && request->hasExtraOutput()) || mEISQuickDump) {
    // dump preview with extraBuffer scenario
    mDumpIdx = (request->mRequestNo == 0) ? 1 : (mDumpIdx + 1);
  } else if ((request->mRecordNo < mRecordNo) || !mEISQuickDump) {
    // record stopped or NDD dump stopped
    mDumpIdx = 0;
  }
  if (mDumpIdx == 1) {
    mSourceDumpTs = pplData.eisTs;
  }

  mRecordNo = request->mRecordNo;
  config.sourceDumpIdx = mDumpIdx;
  config.quickDump = mEISQuickDump;
  config.sourceDumpTs = mSourceDumpTs;
  if (prvWarpInCrop.s.size() != 0) {
    mCachedPrvCrop = prvWarpInCrop;
  }
  if (recWarpInCrop.s.size() != 0) {
    mCachedRecCrop = recWarpInCrop;
  }

  if (mEnableDump && mLogCount == 0) {
    mLogCount = pplData.eisTs / (MUINT64)1000000000LL;
    char path[256] = {0};
    int result =
        snprintf(path, sizeof(path), EISNODE_DUMP_FOLDER_PATH "/%d", mLogCount);
    if (result < 0 || mkdir(EISNODE_DUMP_FOLDER_PATH, S_IRWXU | S_IRWXG) ||
        mkdir(path, S_IRWXU | S_IRWXG)) {
      MY_LOGW("mkdir/snprintf operation failed, result=%d", result);
    }
  }
  int eisAddLog = snprintf(eislog, sizeof(eislog),
    "EIS info: eisMode:0x%x,factor:%d,scalerCrop:(%d,%d)(%dx%"
    "d)=>Out(%dx%d),imgi(%u,%u),gpuT(%u,%u),outRatio(%f,%f),",
    mEisInfo.mode, mEisInfo.factor,
    config.recWarpInCrop.p.x, config.recWarpInCrop.p.y,
    config.recWarpInCrop.s.w, config.recWarpInCrop.s.h,
    config.recWarpInSize.w, config.recWarpInSize.h,
    config.imgiW, config.imgiH,
    config.recWarpOutSize.w, config.recWarpOutSize.h,
    mDynRecRatio.w, mDynRecRatio.h);
  if (eisAddLog < 0) {
    MY_LOGW("snprintf satlog error %d", eisAddLog);
  }
  if (!mIsSAT) {
    prefixLog.append(eislog);
  }
  MY_LOGD(
    "sensorIdx=%d Frame:%d/%d(mwReq=%d),sensor(%dx%d), %s"
    "inline(%d),pri(%d),fsc(%d/%d).qSize=%zu,qAction=%d,qCounter=%d",
    masterId,
    request->mRequestNo, request->mRecordNo, config.mwRequestNo,
    config.sensorSize.w, config.sensorSize.h,
    prefixLog.c_str(),
    mInlineEIS, config.warp_precision, mFSCInfo.isEnabled, mFSCInfo.numSlices,
    mQueue.size(), request->getEISQAction(), request->getEISQCounter());
  MY_S_LOGD_IF(request->mLog.getLogLevel(), request->mLog,
      "Display crop(%d,%d,%dx%d)=>resize(%dx%d) warpOut(%dx%d)"
      "FusionBase(%d) expTime(%" PRId64 ") rst(%f)",
      config.prvWarpInCrop.p.x, config.prvWarpInCrop.p.y,
      config.prvWarpInCrop.s.w, config.prvWarpInCrop.s.h,
      config.prvWarpInSize.w, config.prvWarpInSize.h,
      config.prvWarpOutSize.w, config.prvWarpOutSize.h,
      mFusionBaseFrame, config.expTime, config.rst);
  if (request->mP2Pack.getFrameData().mAppEISOn) {
    CAT_LOGD("[CAT][EIS] imgi_w:%u imgi_h:%u warpout_w:%u warpout_h:%u "
             "factor:%d sensor_index:%u",
             config.imgiW, config.imgiH,
             config.recWarpOutSize.w, config.recWarpOutSize.h,
             mEisInfo.factor, config.sensorIdx);
  }
  TRACE_FUNC_EXIT();
}

MBOOL EISNode::applyConfig(const RequestPtr& request,
                           EIS_HAL_CONFIG_DATA& config) {
  TRACE_FUNC_ENTER();
  MBOOL ret = MFALSE;

  if (EIS_MODE_IS_EIS_30_ENABLED(mEisInfo.mode)) {
    ret = (request->needFSC())
                 ? mEisHalMgr->configEIS(mCurSensorId, config,
                     &mFSCInfo)
                 : mEisHalMgr->configEIS(mCurSensorId, config);
    MY_LOGE_IF(!ret, "EISNode configEIS fail");
  } else {
    MY_LOGE("Unsupported EIS mode:%d", mEisInfo.mode);
  }

  TRACE_FUNC_EXIT();
  return ret;
}

MBOOL EISNode::processEIS30(const RequestPtr& request,
                            EIS_HAL_CONFIG_DATA& config,
                            const EISIn& eisIn,
                            FlushInfo info) {
  TRACE_FUNC_ENTER();

  ImgBuffer recordWarpMap = NULL;
  ImgBuffer displayWarpMap = NULL;
  CameraMVGroup mvGroup;
  FSC_PACKAGE fscCfg;
  IMetadata* halIn = request->getHalMeta(eisIn.mSensorID);

  recordWarpMap = mF0WMapPool->requestIIBuffer();
  if (mEisInfo.previewEIS) {
    displayWarpMap = mF0WMapPool->requestIIBuffer();
  }
  if (mInlineEIS && (mCameraMVBufPool != NULL)) {
    mvGroup.prvCameraMV = mCameraMVBufPool->requestIIBuffer();
    mvGroup.recCameraMV = mCameraMVBufPool->requestIIBuffer();
  }

  prepareFSC(request, halIn, fscCfg);
  config.imgBaseData.fscData = &fscCfg;

  EIS_HAL_CONFIG_DATA oriConfigData = config;
  EISQData qData = decideQData(request, config, info.calcEIS, info.isFlush);

  EIS_HAL_CONFIG_DATA cfgData = (oriConfigData.imgiW) != 0 ? oriConfigData :
                                                             qData.mConfig;
  configAdvEISConfig(qData, mvGroup, cfgData);
  cfgData.camMvData.prvMVBuf = (mvGroup.prvCameraMV != NULL) ?
    mvGroup.prvCameraMV->getBufPtr() : NULL;
  cfgData.camMvData.recMVBuf = (mvGroup.recCameraMV != NULL) ?
    mvGroup.recCameraMV->getBufPtr() : NULL;

  if (info.calcEIS) {
    // FIXME: (coverity) recordWarpMap should be OK to be null?
    if (recordWarpMap && recordWarpMap->getBufPtr()) {
      mEisHalMgr->doEIS(mCurSensorId, &cfgData, &config.imgBaseData,
                        recordWarpMap->getBufPtr(),
                        displayWarpMap ? displayWarpMap->getBufPtr() : NULL);
    }

    if (info.isFlush && (mRefCount != 0)) {
      // pass warpmaps in cfgData.flushMapQueue to ALG
      EIS_FLUSH_DATA flushData;
      prepareFlushMap(info, qData, cfgData, flushData);
      mEisHalMgr->flushMap(mCurSensorId, &flushData);
    }

    if ((cfgData.gyroNum == 0) &&
        (mPrvDispMap != NULL) && (mPrvRecMap != NULL)) {
      MY_LOGI("No gyro data! Use previous warpmap instead");
      displayWarpMap = mPrvDispMap;
      recordWarpMap = mPrvRecMap;
    }

    if (info.isFlush) {
      mDummyMapQueue.push(recordWarpMap);
    }

  } else if (!info.isFlush) {
    MY_LOGE("req(%d) in strange status!", request->mRequestNo);
  }

  if (info.isFlush && !mFlushMapQueue.empty()) {
    recordWarpMap = mFlushMapQueue.front();
    mFlushMapQueue.pop();
    if (info.calcEIS) {
      handleQDataWarpResult(request, eisIn, recordWarpMap, displayWarpMap,
        qData, info.isFlush, mvGroup, WARP_PREVIEW, cfgData);
    }
    handleQDataWarpResult(request, eisIn, recordWarpMap, displayWarpMap,
      qData, info.isFlush, mvGroup, WARP_RECORD, cfgData);
  } else {
    handleQDataWarpResult(request, eisIn, recordWarpMap, displayWarpMap,
      qData, info.isFlush, mvGroup, WARP_TWIN, cfgData);
  }

  if (mInFlush && (mRefCount == 0) && mFlushMapQueue.empty()) {
    flushDummy(eisIn, mvGroup);
    mPerfCtrler->perfRelease();
    mInFlush = MFALSE;
    while (!mSwitchFlushID.empty())
      mSwitchFlushID.pop();
    MY_LOGD("flush done");
  }

  mPrvDispMap = displayWarpMap;
  mPrvRecMap = recordWarpMap;
  TRACE_FUNC_EXIT();
  return MTRUE;
}

template <typename T>
T getVal(const ImgBuffer& img) {
  T val = 0;
  if (img != NULL) {
    mcam::IImageBuffer* ptr = img->getBufPtr();
    MINTPTR va = NULL;
    ptr->syncCache(mcam::eCACHECTRL_INVALID);
    va = ptr->getBufVA(0);
    val = *(reinterpret_cast<T*>(va));
  }
  return val;
}

MVOID EISNode::prepareFSC(const RequestPtr& request,
                          const IMetadata* halIn,
                          FSC_PACKAGE& fscCfg) {
  TRACE_FUNC_ENTER();
  MUINT32 ispVer = 0;
  FSC::FSC_WARPING_DATA_STRUCT* fsc = nullptr;
  NSImgStream::IImgStream::queryImgsysInfo(
    NSImgStream::IMG_SYS_INFO_DIPVERSION, ispVer);

  if (mPipeUsage.supportFSC()) {
    IMetadata::Memory metaMemory;
    if (IMetadata::getEntry(halIn, MTK_FSC_WARP_DATA, metaMemory)) {
      fsc = const_cast<FSC::FSC_WARPING_DATA_STRUCT*>(
              reinterpret_cast<const FSC::FSC_WARPING_DATA_STRUCT*>(
                  metaMemory.array()));
      IF_NULL_RETURN_VALUE(fsc, void());
      MSize maxCropPt = MSize(FSC_CROP_INT(fsc->maxRRZOCropRegion.p.x),
                         FSC_CROP_INT(fsc->maxRRZOCropRegion.p.y));
      fscCfg.procWidth =
        mEISIOSize.inF0.w - maxCropPt.w * 2;
      fscCfg.procHeight =
        mEISIOSize.inF0.h - maxCropPt.h * 2;
      fscCfg.scalingFactor = fsc->fsc_warp_result.scale_list;
      fscCfg.normalizedAfDacList = fsc->fsc_warp_result.NormalizedAfDacList;
      fscCfg.normalizedAfDacInf = fsc->fsc_warp_result.normalizedAfDac_inf;
      fscCfg.normalizedAfDacMacro = fsc->fsc_warp_result.normalizedAfDac_macro;
      fscCfg.maxScale = fsc->fsc_warp_result.maxScale;
      fscCfg.maxScaleLimited = fsc->fsc_warp_result.maxScale_Limited;
      TRACE_FUNC("inSize(%dx%d),FSCMaxMargin(%dx%d)=>FSC proc(%dx%d)",
                 mEISIOSize.inF0.w,
                 mEISIOSize.inF0.h, maxCropPt.w,
                 maxCropPt.h, fscCfg.procWidth,
                 fscCfg.procHeight);
    } else {
      MY_LOGW("Cannot get FSC data from meta(%p)", halIn);
    }

    if (request->needDump() || mEnableDump) {
      MUINT32 size = sizeof(FSC_WARPING_RESULT_INFO_STRUCT);

      char path[256] = {0};
      int result = snprintf(path, sizeof(path),
                            EISNODE_DUMP_FOLDER_PATH
                            "%d/%04d_r%04d_fsc_warp_data_%d_%d.bin",
                            mLogCount, request->mRequestNo, request->mRecordNo,
                            size, request->needFSC());
      if (result < 0) {
        MY_LOGW("snprintf return error %d", result);
        return;
      }
      if (fsc)
        dumpData(reinterpret_cast<char*>(&fsc->fsc_warp_result), size, path);
    }
  }
  TRACE_FUNC_EXIT();
}

MSizeF EISNode::getDomainOffset(const RequestPtr& request) {
  TRACE_FUNC_ENTER();
  MSizeF domainOffset = request->getEISMarginPixel();
  TRACE_FUNC("frame(%d) EISNode domainoffset=(%fx%f)", request->mRequestNo,
             domainOffset.w, domainOffset.h);
  TRACE_FUNC_EXIT();
  return domainOffset;
}

EISQData EISNode::decideQData(const RequestPtr& request,
                              const EIS_HAL_CONFIG_DATA& config,
                              const MBOOL calcEIS,
                              const MBOOL needFlush) {
  TRACE_FUNC_ENTER();
  EISQ_ACTION qAction = request->getEISQAction();
  MUINT32 qCounter = request->getEISQCounter();
  RequestPtr qDataRequest = mPipeUsage.supportEIS_RQQ() ? request : NULL;
  EISQData qData(qDataRequest, config, mEISIOSize.outMaxStream);
  MBOOL noQ = MTRUE;

  if ((mActiveCameras.size() > 1) && !needFlush) {
    // re-evaluate queue state due to SAT switch-flush mechanism
    MBOOL inSwitchFlush = mSwitchFlushID.size() > 0;
    if (inSwitchFlush) {
      qAction = EISQ_ACTION_RUN;
      mSwitchFlushID.pop();
    }
    if (!inSwitchFlush &&
        (qAction == EISQ_ACTION_RUN) &&
        (mRefCount < mEisInfo.queueSize)) {
      qAction = EISQ_ACTION_PUSH;
    }
  }

  if (needFlush) {
    qAction = EISQ_ACTION_STOP;
    if (!mQueue.empty()) {
      if (calcEIS &&
          (qData.mRequest->mRequestNo != mQueue.back().mRequest->mRequestNo)) {
        MY_LOGD("Push req(%d) which would not be encoded!",
          qData.mRequest->mRequestNo);
        mQueue.push_back(qData);
      }
      qData = mQueue.front();
      mQueue.pop_front();
      if (mDynRefCnt[mCurSensorId] > 0)
        mDynRefCnt[mCurSensorId]--;
    }
  } else if (qAction == EISQ_ACTION_PUSH) {
    mQueue.push_back(qData);
    ++mRefCount;
    mDynRefCnt[mCurSensorId]++;
    noQ = MFALSE;
    qData.pushOnly = !needFlush;
  } else if (qAction == EISQ_ACTION_RUN || qAction == EISQ_ACTION_STOP ||
             qAction == EISQ_ACTION_NO) {
    mQueue.push_back(qData);
    if ((qAction == EISQ_ACTION_RUN) &&
        (mDynRefCnt[mCurSensorId] < mEisInfo.queueSize)) {
      mDynRefCnt[mCurSensorId]++;
    }
    qData = mQueue.front();
    mQueue.pop_front();
    noQ = MFALSE;
  }

  switch (qAction) {
    case EISQ_ACTION_NO:
      qData.setAlg(EISALG_QUEUE_NONE, 0);
      break;
    case EISQ_ACTION_PUSH:
      qData.setAlg(EISALG_QUEUE_WAIT, qCounter);
      break;
    case EISQ_ACTION_RUN:
      qData.setAlg(EISALG_QUEUE, mEisInfo.queueSize);
      break;
    case EISQ_ACTION_STOP:
      qData.setAlg(EISALG_QUEUE_NONE, 0);
      break;
    default:
      qData.setAlg(EISALG_QUEUE_NONE, 0);
      break;
  }

  mCurrAction = qAction;
  TRACE_FUNC(
      "Frame: %d, qReq=%d QSize=%zu qAction=%d qCounter=%d algMode=%d "
      "algCounter=%d pushOnly=%d needFlush=%d",
      request->mRequestNo, qData.getReqNo(), mQueue.size(), qAction, qCounter,
      qData.mAlgMode, qData.mAlgCounter, qData.pushOnly, needFlush);
  TRACE_FUNC_EXIT();
  return qData;
}

MVOID EISNode::configAdvEISConfig(const EISQData& qData,
                                  const CameraMVGroup& mvGroup,
                                  EIS_HAL_CONFIG_DATA& config) {
  TRACE_FUNC_ENTER();
  if ((mvGroup.prvCameraMV != NULL) && (mvGroup.prvCameraMV != NULL)) {
    mEisHalMgr->setCameraMVInfo(mCurSensorId,
      reinterpret_cast<double*>(mvGroup.prvCameraMV->getBufVA(0)),
      reinterpret_cast<double*>(mvGroup.recCameraMV->getBufVA(0)));
  }

  config.process_mode = mInFlush ? EISALG_QUEUE_STOP : qData.mAlgMode;

  TRACE_FUNC_EXIT();
}

MVOID EISNode::sourceDump(const RequestPtr& request, const EISIn& eisIn,
    const StreamingFeatureDataID toWarpDataID) {
  if (mSourceDump || mUsePerFrameSetting) {
    if (request->needEIS()) {
      EISSourceDumpInfo info;
      info.dumpType = (request->mRecordNo >= 1) ? EISSourceDumpInfo::TYPE_RECORD
                                                : EISSourceDumpInfo::TYPE_EXTRA;
      bool initDump = mSourceDump ? (request->mRecordNo == 1) :
                                    (mDumpIdx == 1);
      if (initDump) {
        char path[100];
        MINT64 timestamp = mSourceDumpTs;
        if (snprintf(path, sizeof(path), EIS_DUMP_FOLDER_PATH "/%" PRId64 "",
                     timestamp) < 0 ||
            mkdir(path, S_IRWXU | S_IRWXG)) {
          if (errno == EEXIST) {
            MY_LOGI("%s already exists", path);
          } else {
            MY_LOGW("snprintf/mkdir operation failed %s", path);
          }
        }
        if (snprintf(path, sizeof(path),
                     EIS_DUMP_FOLDER_PATH "/%" PRId64 "/%" PRId64 ".jpg",
                     timestamp, timestamp) < 0) {
          MY_LOGW("snprintf failed");
        }
        info.filePath.assign(path);
        mDumpFileCreated = 1;

        if (mEISQuickDump || mSourceDump) {
          char frameNo[100];
          int reqNo = request->mLog.getLogMWRequestID();
          int frame = request->mLog.getLogMWFrameID();
          int unkey = request->mP2Pack.getFrameData().mMWUniqueKey;
          if (snprintf(frameNo, sizeof(frameNo), "%d_%d_%d", unkey,
                       frame, reqNo) < 0 ||
              snprintf(path, sizeof(path),
                       EIS_DUMP_FOLDER_PATH "/%" PRId64
                                            "/First_EIS_Dump_FrameNo.txt",
                       timestamp) < 0) {
            MY_LOGW("snprintf failed");
          }

          FILE* pFile = fopen(path, "wb");
          if (pFile != NULL) {
            if (fwrite(frameNo, strlen(frameNo), 1, pFile) == 0 ||
                fclose(pFile) != 0) {
              MY_LOGW("IO failed. errno(%d) reason: %s", errno,
                strerror(errno));
            }
          }
        }
      }

      if (mInlineEIS && (mDumpIdx >= 1) && (toWarpDataID == ID_EIS_TO_P2G_P)) {
        if (mDumpIdx == 1) {
          mJpegEncodeThread = NULL;
          mJpegEncodeThread = JpegEncodeThread::getInstance(
            MSizeF(0, 0), info.filePath.c_str());
        }
        int dumpSource = 0;
        LazyImg inputImg;
        if (eisIn.mInlineRecF0 != NULL) {
          inputImg = eisIn.mInlineRecF0;
        } else if (eisIn.mDefF0 != NULL) {
          inputImg = eisIn.mDefF0;
          dumpSource = 1;
        } else {
          MY_LOGE("No input image available for dump");
          return;
        }

        if (mEisDumpMode == 1) {
          inputImg = eisIn.mDefF0;
          dumpSource = 1;
        }

        if ((inputImg != NULL) && (inputImg->getBufferPtr() != NULL)) {
          MY_LOGD("EIS dump image size(%dx%d) dumpSource(%d)",
            inputImg->getImgSize().w, inputImg->getImgSize().h,
            dumpSource);
          inputImg->getBufferPtr()->lockBuf("EISNode",
            mcam::eBUFFER_USAGE_SW_READ_MASK);
          mJpegEncodeThread->compressJpeg(
            inputImg->getBufferPtr(), false, mMaxBufSize);
          inputImg->getBufferPtr()->unlockBuf("EISNode");
        }
      }

      // info.needDump = true;
      info.dumpIdx = mDumpIdx;

      request->setEISDumpInfo(info);
    } else {
      mDumpFileCreated = 0;
      mDumpIdx = 0;
    }
  }
}

MBOOL EISNode::handleWarpResult(const RequestPtr& request,
                                const WarpImgGroup& warpImgGroup,
                                const StreamingFeatureDataID toWarpDataID,
                                const EISIn& eisIn) {
  TRACE_FUNC_ENTER();
  MBOOL ret = MFALSE;
  sourceDump(request, eisIn, toWarpDataID);
  TRACE_FUNC("Frame: %d EISNode Send Data %s warpmapImgF0=%p",
             request->mRequestNo, ID2Name(toWarpDataID),
             warpImgGroup.mWarpImgF0.mBuffer.get());
  markNodeExit(request);
  ret = handleData(toWarpDataID, WarpData(warpImgGroup, request));

  TRACE_FUNC_EXIT();
  return ret;
}

MVOID EISNode::handleQDataWarpResult(const RequestPtr request,
                                     const EISIn& eisIn,
                                     const ImgBuffer& recordWarp,
                                     const ImgBuffer& displayWarp,
                                     const EISQData& qData,
                                     const MBOOL isFlush,
                                     CameraMVGroup mvGroup,
                                     const WarpFlag warpFlag,
                                     const EIS_HAL_CONFIG_DATA& eisConfig) {
  RequestPtr qRequest = mPipeUsage.supportEIS_RQQ() ? qData.mRequest : request;
  MINT32 frameGap = request->mRequestNo - qRequest->mRequestNo;
  MBOOL inlineEIS = mPipeUsage.supportInlineEIS();
  DataID prvID = inlineEIS ? ID_EIS_TO_P2G_P : ID_EIS_TO_WARP_P;
  DataID recID = inlineEIS ? ID_EIS_TO_P2G_R : ID_EIS_TO_WARP_R;
  ImgBuffer wmapScaleF0 = NULL;
  SyncHubPair prev = request->mPrevSync;
  SyncHubPair curr = request->mCurrSync;

  MY_S_LOGD_IF((request != NULL) && (qData.mRequest != NULL) &&
    request->mLog.getLogLevel(), request->mLog,
    "req(%d) qDataReq(%d) warpFlag(%d)", request->mRequestNo,
    qData.mRequest->mRequestNo, warpFlag);

  if (mCurrAction == EISQ_ACTION_PUSH) {
    if (prev.mR) prev.mR->setBypass(!(mLastAction == EISQ_ACTION_INIT));
    if (curr.mP) curr.mP->setBypass(true);  // No sync gpB current
  } else if (mCurrAction == EISQ_ACTION_RUN) {
    if (prev.mR) prev.mR->setBypass(mLastAction == EISQ_ACTION_PUSH);
  } else if (mCurrAction == EISQ_ACTION_STOP) {
    // After eis flush, gpA no need bypass wait gpB
    // Flush after queue case need to bypass gpA wait gpB
    if (prev.mR) prev.mR->setBypass(mLastAction != EISQ_ACTION_STOP ||
                                    mFlushAfterQueue);
    if (curr.mP) curr.mP->setBypass(true);  // No wait gpA prev when flush queue
    if (curr.mR) curr.mR->setBypass(true);  // No sync gpA cur when flush queue
  } else if (mCurrAction == EISQ_ACTION_NO) {
    // No wait gpB prev
    if (prev.mR) prev.mR->setBypass((mLastAction != EISQ_ACTION_READY) &&
                                    (mLastAction != EISQ_ACTION_INIT));
    if (curr.mP) curr.mP->setBypass(true);  // No wait gpA prev when flush queue
    if (curr.mR) curr.mR->setBypass(true);  // No sync gpA cur when flush queue
  }

  if (isFlush) {
    /**
     * Must do not change previous GroupSync. When previous P2A not done yet
     * while current EIS already running, this may cause GroupSync waiting
     * forever or implicit GCE deadlock.
     */
    // if (prev.mP) prev.mP->setBypass(true);
    // if (prev.mR) prev.mR->setBypass(true);
    if (curr.mP) curr.mP->setBypass(true);
    if (curr.mR) curr.mR->setBypass(true);
    if (curr.mR) curr.mR->setEisFlush(true);
    if (mCurrAction == EISQ_ACTION_STOP && mLastAction == EISQ_ACTION_PUSH) {
      mFlushAfterQueue = true;  // raise mFlushAfterQueue flag
    }
  } else {
    if (mCurrAction == EISQ_ACTION_STOP && mLastAction == EISQ_ACTION_STOP) {
      mFlushAfterQueue = false;  // After flush, reset mFlushAfterQueue flag
    }
  }

  if ((inlineEIS || mPipeUsage.supportWarpNode(SFN_HINT::PREVIEW)) &&
      (warpFlag & WARP_PREVIEW)) {
    SyncOrder order = qData.pushOnly ? SyncOrder::NO_SYNC : SyncOrder::A;
    if (!request->hasRecordOutput() || mRefCount == 0) {
      order = SyncOrder::NO_SYNC;
    }
    if (!inlineEIS) {
      request->setSyncCtrlData(this, IOStreamType::PREVIEW, order, frameGap);
    }
    MSize inSize = mEISIOSize.inF0;
    MSizeF targetIn(inSize.w, inSize.h);
    MRectF warpCrop = twoByteAlign(mEISIOSize.outF0);
    PPUtil::ClipInfo clipF0(inSize);
    setClipInfo(displayWarp, clipF0);
    // for NIL flow, syncCache is performed in warp node
    if (mInlineEIS) {
      if (displayWarp->getBufPtr())
        displayWarp->getBufPtr()->syncCache(mcam::eCACHECTRL_FLUSH);
      if (mvGroup.prvCameraMV && mvGroup.prvCameraMV->getBufPtr()) {
        mvGroup.prvCameraMV->getBufPtr()->syncCache(mcam::eCACHECTRL_FLUSH);
      }
    }

    WarpImg warpImg = WarpImg(displayWarp, targetIn,
      warpCrop, clipF0);
    scalePreviewWMap(request, inlineEIS, wmapScaleF0, warpImg, eisConfig);
    MRectF forcePrvCrop = request->getForcePrvCrop();
    if (forcePrvCrop.s.size() != 0) {
      warpImg.mZoomCrop = forcePrvCrop;
    }

    WarpImgGroup warpImgGroup;
    warpImgGroup.mWarpImgF0 = warpImg;
    warpImgGroup.mRefPrvMap = mRefWarpMap;
    warpImgGroup.mGroupSync = GroupSync(prev.mR, curr.mP);
    warpImgGroup.mEISMVSize.w = mCamMVColumns;
    warpImgGroup.mEISMVSize.h = mCamMVRows;
    warpImgGroup.mEISMV = mvGroup.prvCameraMV;

    if (mInlineEIS) {
      handleWarpResult(request, warpImgGroup, prvID, eisIn);
      // handleWarpResult(request, warpImgGroup, ID_EIS_TO_DEPTHPOST_A);
    } else {
      handleWarpResult(request, warpImgGroup, prvID, eisIn);
    }
  }

  if ((warpFlag & WARP_RECORD) &&
      ((inlineEIS && mPipeUsage.supportP2GroupB()) ||
      mPipeUsage.supportWarpNode(SFN_HINT::RECORD))) {
    TRACE_FUNC(
        "Frame Req:%d qReq:%d recordWarpMap:%p isFlush:%d pushOnly:%d "
        "preEnc:%d handleWarpResult",
        request->mRequestNo, qRequest->mRequestNo, recordWarp.get(), isFlush,
        qData.pushOnly, mPipeUsage.encodePreviewEIS());
    if (!inlineEIS && !qData.pushOnly) {
      qRequest->setSyncCtrlData(this, IOStreamType::RECORD,
                                isFlush ? SyncOrder::NO_SYNC :SyncOrder::B,
                                frameGap);
    }
    MSizeF targetIn(qData.mConfig.imgiW, qData.mConfig.imgiH);
    MRectF warpCrop = twoByteAlign(qData.mWarpCrop);
    PPUtil::ClipInfo clipF0(MSize(qData.mConfig.imgiW, qData.mConfig.imgiH));
    setClipInfo(recordWarp, clipF0);
    if (mInlineEIS) {
      if (recordWarp->getBufPtr())
        recordWarp->getBufPtr()->syncCache(mcam::eCACHECTRL_FLUSH);
      if (mvGroup.recCameraMV && mvGroup.recCameraMV->getBufPtr()) {
        mvGroup.recCameraMV->getBufPtr()->syncCache(mcam::eCACHECTRL_FLUSH);
      }
    }

    WarpImg warpImg =
        WarpImg(mPipeUsage.encodePreviewEIS() ? displayWarp : recordWarp,
                targetIn, warpCrop, clipF0);
    MRectF forceRecCrop = qRequest->getForceRecCrop();
    if (forceRecCrop.s.size() != 0) {
      warpImg.mZoomCrop = forceRecCrop;
    }
    WarpImgGroup warpImgGroup;
    warpImgGroup.mWarpImgF0 = warpImg;
    warpImgGroup.mGroupSync = GroupSync(curr.mP, curr.mR);
    warpImgGroup.mIsFlush = isFlush;
    warpImgGroup.mEISMVSize.w = mCamMVColumns;
    warpImgGroup.mEISMVSize.h = mCamMVRows;
    warpImgGroup.mEISMV = mvGroup.recCameraMV;

    // ToDo : move has record output check to warp node
    if ((mPipeUsage.supportEIS_TSQ() && qData.pushOnly) ||
        !qRequest->hasRecordOutput()) {
      warpImgGroup.mWarpImgF0.mBuffer = NULL;
    }
    MBOOL needHandle =
        mPipeUsage.supportEIS_TSQ() ? (!isFlush) : (!qData.pushOnly);
    if (needHandle) {
      if (mInlineEIS) {
        handleWarpResult(qRequest, warpImgGroup, recID, eisIn);
        // handleWarpResult(request, warpImgGroup, ID_EIS_TO_DEPTHPOST_B);
      } else {
        handleWarpResult(qRequest, warpImgGroup, recID, eisIn);
      }
    }
  }

  mLastAction = mCurrAction;
}

MRectF EISNode::twoByteAlign(const MRectF crop) {
  TRACE_FUNC_ENTER();
  MSize intValue;
  MRectF outCrop = crop;
  {}
  intValue.w = crop.s.w;
  intValue.h = crop.s.h;
  outCrop.s.w = ((intValue.w + 1) & ~(0x1)) + (crop.s.w - intValue.w);
  outCrop.s.h = ((intValue.h + 1) & ~(0x1)) + (crop.s.h - intValue.h);
  TRACE_FUNC_EXIT();
  return outCrop;
}

MBOOL EISNode::prepareFlushMap(const FlushInfo& info, const EISQData& qData,
    EIS_HAL_CONFIG_DATA& cfgData, EIS_FLUSH_DATA& flushData) {
  flushData.warpInSize = cfgData.recWarpInSize;
  flushData.warpOutSize = cfgData.recWarpOutSize;

  for (int i = 0; i < info.flushBatchNum; i++) {
    mFlushMapQueue.emplace(mF0WMapPool->requestIIBuffer());
    flushData.flushMapQueue.push(mFlushMapQueue.back()->getBufPtr());
    if (mRefCount) {
      --mRefCount;
    }
    MY_LOGI("EIS push MapQueue! cam[%d] req[%d] refCount=%d map(%p)",
      qData.mRequest->mMasterID.u32(), qData.mRequest->mRequestNo + i,
      mRefCount, flushData.flushMapQueue.back());
  }
  cfgData.inFlush = true;

  if (cfgData.sensorIdx != mCurSensorId) {
    MY_LOGI("switch cam[%d] in flush, force to use previous sensorId[%d]",
      cfgData.sensorIdx, mCurSensorId);
    cfgData.sensorIdx = mCurSensorId;
  }

  return true;
}

MBOOL EISNode::needFlushAll(const RequestPtr& request) {
  TRACE_FUNC_ENTER();
  MBOOL ret = MFALSE;
  if (mQueue.size()) {
    ret = mInFlush ||
          !request->needEIS() ||
          (request->getEISQAction() == EISQ_ACTION_STOP) ||
          (request->getEISQAction() == EISQ_ACTION_NO);
  }
  TRACE_FUNC_EXIT();
  return ret;
}

MVOID EISNode::flushDummy(const EISIn& eisIn, CameraMVGroup mvGroup) {
  TRACE_FUNC_ENTER();
  while (!mQueue.empty()) {
    EISQData qData;
    qData = mQueue.front();
    mQueue.pop_front();
    if (mRefCount) {
      --mRefCount;
    }
    if (mPipeUsage.supportEIS_TSQ() || qData.mRequest == NULL) {
      MY_LOGW("pop request=%p tsq=%d mQueue.size:%zu", qData.mRequest.get(),
              mPipeUsage.supportEIS_TSQ(), mQueue.size());
    } else if (mPipeUsage.supportEIS_RQQ()) {
      if (mPipeUsage.supportWarpNode(SFN_HINT::RECORD) ||
          (mInlineEIS && mPipeUsage.supportP2GroupB())) {
        MY_LOGI("RQQ flush dummy frame: %d pop mQueue.size:%zu",
          qData.getReqNo(), mQueue.size());
        DataID recID = mInlineEIS ? ID_EIS_TO_P2G_R : ID_EIS_TO_WARP_R;
        int frameGap = 0;
        qData.mRequest->setSyncCtrlData(this, IOStreamType::RECORD,
                                SyncOrder::NO_SYNC,
                                frameGap);
        ImgBuffer recMap = mDummyMapQueue.size() ? mDummyMapQueue.front() :
                                                   mPrvRecMap;
        if (mDummyMapQueue.size()) {
          mDummyMapQueue.pop();
        }
        handleQDataWarpResult(qData.mRequest, eisIn, recMap, NULL,
          qData, true, mvGroup, WARP_RECORD, EIS_HAL_CONFIG_DATA());
      }
    }
  }
  while (!mDummyMapQueue.empty()) mDummyMapQueue.pop();
  TRACE_FUNC_EXIT();
}

MVOID EISNode::flushAllProcess(const EISIn& eisIn,
    const WarpInCrop& warpInCrop,
    const MUINT32 batchNum,
    const RequestPtr& currentReq,
    const SatToEisParam& satToEisData) {
  TRACE_FUNC_ENTER();
  if (currentReq == NULL) {
    MY_LOGI("currentReq == NULL, mQueue(%zu) mRefCount(%d), do flushDummy",
      mQueue.size(), mRefCount);
    // return;
    flushDummy(eisIn, CameraMVGroup());
  }
  MUINT32 flushNum = std::min(batchNum, mRefCount);

  for (int i = 0; i < flushNum; i++) {
    if (EIS_MODE_IS_EIS_30_ENABLED(mEisInfo.mode) && currentReq) {
      MBOOL calcEIS = (i == 0);
      EIS_HAL_CONFIG_DATA config;
      prepareEIS(currentReq, eisIn, config, warpInCrop, satToEisData);

      FlushInfo info(calcEIS, true, flushNum, 0, 0, 0);
      MY_S_LOGD_IF(currentReq->mLog.getLogLevel(), currentReq->mLog,
        "Flush: calcEIS(%d) req(%d) round(%d)", calcEIS,
        currentReq->mRequestNo, i + 1);
      processEIS30(currentReq, config, eisIn, info);
    } else {
      MY_LOGW("EIS not enabled, should not be here!");
      flushDummy(eisIn, CameraMVGroup());
    }
  }
  TRACE_FUNC_EXIT();
}

MVOID EISNode::calcEISCropRect(const EISIn& eisIn,
                               const EIS_HAL_CONFIG_DATA& config) {
  if ((mStaticWidthRatio > 0) && (mStaticHeightRatio > 0) &&
      (eisIn.mDefF0 != NULL)) {
    MFLOAT outRatioW = mDynRecRatio.size() ? mDynRecRatio.w :
                                             mStaticWidthRatio;
    MFLOAT outRatioH = mDynRecRatio.size() ? mDynRecRatio.h :
                                             mStaticHeightRatio;
    MPointF offsetF0(mEISIOSize.inF0.w * (1.0f - outRatioW) / 2,
                     mEISIOSize.inF0.h * (1.0f - outRatioH) / 2);
    mEISIOSize.outF0 =
        MRectF(offsetF0, MSizeF(mEISIOSize.inF0.w * outRatioW,
                                mEISIOSize.inF0.h * outRatioH));
    // For maxStreamSize calculation
    mEISIOSize.inMaxStream = mMaxStreamSize;
    MPointF offsetMaxStream(
            mEISIOSize.inMaxStream.w * (1.0f - outRatioW) / 2,
            mEISIOSize.inMaxStream.h * (1.0f - outRatioH) / 2);
    mEISIOSize.outMaxStream = MRectF(
            offsetMaxStream,
            MSizeF(mEISIOSize.inMaxStream.w * outRatioW,
                mEISIOSize.inMaxStream.h * outRatioH));

    if (mInlineEIS) {
      MPointF offsetF1(mEISIOSize.inF1.w * (1.0f - mStaticWidthRatio) / 2,
                       mEISIOSize.inF1.h * (1.0f - mStaticHeightRatio) / 2);
      mEISIOSize.outF1 =
          MRectF(offsetF1, MSizeF(mEISIOSize.inF1.w * mStaticWidthRatio,
                                  mEISIOSize.inF1.h * mStaticHeightRatio));

      MPointF offsetME(mEISIOSize.inME.w * (1.0f - mStaticWidthRatio) / 2,
                       mEISIOSize.inME.h * (1.0f - mStaticHeightRatio) / 2);
      mEISIOSize.outME =
          MRectF(offsetME, MSizeF(mEISIOSize.inME.w * mStaticWidthRatio,
                                  mEISIOSize.inME.h * mStaticHeightRatio));

      // For maxStreamSize calculation
      mEISIOSize.inMaxStream = mMaxStreamSize;
        MPointF offsetMaxStream(
            mEISIOSize.inMaxStream.w * (1.0f - mStaticWidthRatio) / 2,
            mEISIOSize.inMaxStream.h * (1.0f - mStaticHeightRatio) / 2);
        mEISIOSize.outMaxStream = MRectF(
            offsetMaxStream,
            MSizeF(mEISIOSize.inMaxStream.w * mStaticWidthRatio,
                   mEISIOSize.inMaxStream.h * mStaticHeightRatio));

      if (eisIn.mInlineRecF0 != NULL) {
        MPointF offsetExtF0(
            mEISIOSize.inExtF0.w * (1.0f - mStaticWidthRatio) / 2,
            mEISIOSize.inExtF0.h * (1.0f - mStaticHeightRatio) / 2);
        mEISIOSize.outExtF0 = MRectF(
            offsetExtF0, MSizeF(mEISIOSize.inExtF0.w * mStaticWidthRatio,
                                mEISIOSize.inExtF0.h * mStaticHeightRatio));

        MPointF offsetExtF1(
            mEISIOSize.inExtF1.w * (1.0f - mStaticWidthRatio) / 2,
            mEISIOSize.inExtF1.h * (1.0f - mStaticHeightRatio) / 2);
        mEISIOSize.outExtF1 = MRectF(
            offsetExtF1, MSizeF(mEISIOSize.inExtF1.w * mStaticWidthRatio,
                                mEISIOSize.inExtF1.h * mStaticHeightRatio));
      }
    }
  } else {
    MY_LOGE("EIS staticRatio=(%f,%f) inF0=%p", mStaticWidthRatio,
            mStaticHeightRatio, eisIn.mDefF0.get());
  }
}

MPointF getWarpPt(const MPoint& ptInMap) {
#pragma push_macro("SHIFT")
#define SHIFT 5
  return MPointF(ptInMap.x >> SHIFT, ptInMap.y >> SHIFT);
#pragma pop_macro("SHIFT")
}

MVOID EISNode::setClipInfo(const ImgBuffer& warpmap, ClipInfo& clip) {
  if (warpmap != NULL && warpmap->getBufPtr() != NULL) {
    MINT32* xPlane = warpmap->getBufVA<MINT32*>(0);
    MINT32* yPlane = warpmap->getBufVA<MINT32*>(1);
    unsigned x0y0Index = 0;
    unsigned x0y1Index = mWarpStrideSize.w * (mWarpGridSize.h - 1);
    unsigned x1y0Index = mWarpGridSize.w - 1;
    unsigned x1y1Index = (mWarpStrideSize.w *
      (mWarpGridSize.h - 1)) + (mWarpGridSize.w - 1);
    clip.mX0Y0 = getWarpPt(MPoint(xPlane[x0y0Index], yPlane[x0y0Index]));
    clip.mX0Y1 = getWarpPt(MPoint(xPlane[x0y1Index], yPlane[x0y1Index]));
    clip.mX1Y0 = getWarpPt(MPoint(xPlane[x1y0Index], yPlane[x1y0Index]));
    clip.mX1Y1 = getWarpPt(MPoint(xPlane[x1y1Index], yPlane[x1y1Index]));
  } else {
    MY_LOGE("warpmap is NULL! (%p,%p)", warpmap.get(),
      warpmap ? warpmap->getBufPtr() : NULL);
  }
}

MBOOL EISNode::scalePreviewWMap(const RequestPtr& request, MBOOL isInline,
                                ImgBuffer& scaledWMap, WarpImg& warpImg,
                                const EIS_HAL_CONFIG_DATA& eisConfig) {
  MSize originDomain;
  MSize scaledDomain;
  MBOOL scaleInline = isInline &&
                      (warpImg.mInputSize.w < mMaxStreamSize.w ||
                      warpImg.mInputSize.h < mMaxStreamSize.h);
  MBOOL scaleNonInline = !isInline && mPipeUsage.isScaledDispBuf();

  if (scaleInline || scaleNonInline) {
    scaledWMap = mScaleF0WMapPool->requestIIBuffer();
    if (scaleInline) {
      scaledDomain = mEISIOSize.inF0;
    } else {
      scaledDomain = mPipeUsage.getScaledDisplaySize();
    }

    originDomain = eisConfig.previewSourceSize_ForWMR.size() ?
      eisConfig.previewSourceSize_ForWMR : mMaxStreamSize;
    scaledDomain = eisConfig.previewTargetSize_ForWMR.size() ?
      eisConfig.previewTargetSize_ForWMR : scaledDomain;

    P2G::WMRData wmrScaleF0(
      scaledDomain,
      originDomain,
      MSize(mEISIOSize.outMaxStream.s.w, mEISIOSize.outMaxStream.s.h),
      scaledWMap->getBufPtr(),
      warpImg.mBuffer->getBufPtr());
    if (!P2G::WMRUtil::shrinkWarpmap(wmrScaleF0)) {
      MY_LOGE("shrink preview warpmap failed!");
      return false;
    }
    // overwrite warpmap buffer and clipInfo
    warpImg.mBuffer = scaledWMap;
    setClipInfo(scaledWMap, warpImg.mClipInfo);

    if (scaleNonInline) {
      MFLOAT outRatioW = mDynPrvRatio.size() ? mDynPrvRatio.w :
                                               mStaticWidthRatio;
      MFLOAT outRatioH = mDynPrvRatio.size() ? mDynPrvRatio.h :
                                               mStaticHeightRatio;
      MPointF offset(scaledDomain.w * (1.0f - outRatioW) / 2,
                     scaledDomain.h * (1.0f - outRatioH) / 2);
      MRectF inputCrop = MRectF(offset,
                                MSizeF(scaledDomain.w * outRatioW,
                                       scaledDomain.h * outRatioH));
      warpImg.mInputSize = scaledDomain;
      warpImg.mInputCrop = twoByteAlign(inputCrop);
      warpImg.mWarpOutSize = warpImg.mInputCrop.s.toMSize();
    }
  }

  return true;
}

MBOOL EISNode::createCameraMVBuf() {
  // FIXME: Query it from MCNR?
  EISCustom::getMVNumber(mMaxStreamSize.w, mMaxStreamSize.h, &mCamMVColumns,
    &mCamMVRows);
  int buffSize = mCamMVColumns * mCamMVRows * 2 * sizeof(double);  // xy plane

  PoolConfig config;
  config.size = MSize(buffSize, 1);
  config.format = NSCam::eImgFmt_BLOB;
  config.usage = FatImageBufferPool::USAGE_HW_AND_SW;

  mCameraMVBufPool = FatImageBufferPool::create(
    BUFFER_CLIENT_NAME, "eis_cameraMV", config);
  mCameraMVBufPool->allocate(mWMapPoolSize);
  MY_LOGD("alloc %d cameraMV(%dx%d) buf size=(%d)", TWIN_WARP_BUF_NUM,
    mCamMVColumns, mCamMVRows, buffSize);

  return MTRUE;
}

}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam

#endif  // SUPPORT_EIS
