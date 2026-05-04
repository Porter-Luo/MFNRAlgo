/* Copyright Statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein
 * is confidential and proprietary to MediaTek Inc. and/or its licensors.
 * Without the prior written permission of MediaTek inc. and/or its licensors,
 * any reproduction, modification, use or disclosure of MediaTek Software,
 * and information contained herein, in whole or in part, shall be strictly
 * prohibited.
 */
/* MediaTek Inc. (C) 2010. All rights reserved.
 *
 * BY OPENING THIS FILE, RECEIVER HEREBY UNEQUIVOCALLY ACKNOWLEDGES AND AGREES
 * THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK SOFTWARE")
 * RECEIVED FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO RECEIVER ON
 * AN "AS-IS" BASIS ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL WARRANTIES,
 * EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE IMPLIED WARRANTIES OF
 * MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE OR NONINFRINGEMENT.
 * NEITHER DOES MEDIATEK PROVIDE ANY WARRANTY WHATSOEVER WITH RESPECT TO THE
 * SOFTWARE OF ANY THIRD PARTY WHICH MAY BE USED BY, INCORPORATED IN, OR
 * SUPPLIED WITH THE MEDIATEK SOFTWARE, AND RECEIVER AGREES TO LOOK ONLY TO SUCH
 * THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO. RECEIVER EXPRESSLY
 * ACKNOWLEDGES
 * THAT IT IS RECEIVER'S SOLE RESPONSIBILITY TO OBTAIN FROM ANY THIRD PARTY ALL
 * PROPER LICENSES
 * CONTAINED IN MEDIATEK SOFTWARE. MEDIATEK SHALL ALSO NOT BE RESPONSIBLE FOR
 * ANY MEDIATEK
 * SOFTWARE RELEASES MADE TO RECEIVER'S SPECIFICATION OR TO CONFORM TO A
 * PARTICULAR
 * STANDARD OR OPEN FORUM. RECEIVER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S
 * ENTIRE AND
 * CUMULATIVE LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER
 * WILL BE,
 * AT MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT ISSUE,
 * OR REFUND ANY SOFTWARE LICENSE FEES OR SERVICE CHARGE PAID BY RECEIVER TO
 * MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 * The following software/firmware and/or related documentation ("MediaTek
 * Software")
 * have been modified by MediaTek Inc. All revisions are subject to any
 * receiver's
 * applicable license agreements with MediaTek Inc.
 */

/********************************************************************************************
 *     LEGAL DISCLAIMER
 *
 *     (Header of MediaTek Software/Firmware Release or Documentation)
 *
 *     BY OPENING OR USING THIS FILE, BUYER HEREBY UNEQUIVOCALLY ACKNOWLEDGES
 *AND AGREES
 *     THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK SOFTWARE")
 *RECEIVED
 *     FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO BUYER ON AN
 *"AS-IS" BASIS
 *     ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL WARRANTIES, EXPRESS OR
 *IMPLIED,
 *     INCLUDING BUT NOT LIMITED TO THE IMPLIED WARRANTIES OF MERCHANTABILITY,
 *FITNESS FOR
 *     A PARTICULAR PURPOSE OR NONINFRINGEMENT. NEITHER DOES MEDIATEK PROVIDE
 *ANY WARRANTY
 *     WHATSOEVER WITH RESPECT TO THE SOFTWARE OF ANY THIRD PARTY WHICH MAY BE
 *USED BY,
 *     INCORPORATED IN, OR SUPPLIED WITH THE MEDIATEK SOFTWARE, AND BUYER AGREES
 *TO LOOK
 *     ONLY TO SUCH THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO.
 *MEDIATEK SHALL ALSO
 *     NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE RELEASES MADE TO BUYER'S
 *SPECIFICATION
 *     OR TO CONFORM TO A PARTICULAR STANDARD OR OPEN FORUM.
 *
 *     BUYER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND CUMULATIVE
 *LIABILITY WITH
 *     RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER WILL BE, AT
 *MEDIATEK'S OPTION,
 *      TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT ISSUE, OR REFUND ANY
 *SOFTWARE LICENSE
 *     FEES OR SERVICE CHARGE PAID BY BUYER TO MEDIATEK FOR SUCH MEDIATEK
 *SOFTWARE AT ISSUE.
 *
 *     THE TRANSACTION CONTEMPLATED HEREUNDER SHALL BE CONSTRUED IN ACCORDANCE
 *WITH THE LAWS
 *     OF THE STATE OF CALIFORNIA, USA, EXCLUDING ITS CONFLICT OF LAWS
 *PRINCIPLES.
 ************************************************************************************************/

/**
 * @file eis_hal_mgr.cpp
 *
 * EIS Hal Manager Source File
 *
 */
#define LOG_TAG "EisHalMgr"


/*******************************************************************************
 *
 ********************************************************************************/
#define EIS_HAL_DEBUG

#ifdef EIS_HAL_DEBUG

#undef __func__
#define __func__ __FUNCTION__

#include <algorithm>
#include <vector>
#include <string>
#include <memory>
#include "hal/inc/camera_custom_eis.h"
#include "mtkcam-interfaces/utils/std/Log.h"
#include "mtkcam-interfaces/utils/std/ULog.h"
#include "mtkcam-interfaces/utils/std/Profile.h"
#include "mtkcam-interfaces/utils/debug/Properties.h"
#include "mtkcam-interfaces/feature/eis/eis_hal_mgr.h"

CAM_ULOG_DECLARE_MODULE_ID(_MOD_P2_INTEGRITY);

using std::vector;
using std::queue;
using std::string;
using std::shared_ptr;
using mcam::IImageBuffer;

#undef MY_LOGD
#undef MY_LOGD
#undef MY_LOGI
#undef MY_LOGW
#undef MY_LOGE
#undef MY_TRACE_API_LIFE
#undef MY_TRACE_FUNC_LIFE
#undef MY_TRACE_TAG_LIFE

#define MY_LOGD(fmt, arg...) CAM_ULOGMD("[%s]" fmt, __func__, ##arg)
#define MY_LOGI(fmt, arg...) CAM_ULOGMI("[%s]" fmt, __func__, ##arg)
#define MY_LOGW(fmt, arg...) \
  CAM_ULOGMW("[%s] WRN(%5d):" fmt, __func__, __LINE__, ##arg)
#define MY_LOGE(fmt, arg...) \
  CAM_ULOGME("[%s] %s ERROR(%5d):" fmt, __func__, __FILE__, __LINE__, ##arg)
#define MY_LOGD_IF(cond, ...) \
      do {                        \
        if ((cond)) {             \
          MY_LOGD(__VA_ARGS__);   \
        }                         \
      } while (0)
#define MY_TRACE_API_LIFE() CAM_ULOGM_APILIFE()
#define MY_TRACE_FUNC_LIFE() CAM_ULOGM_FUNCLIFE()
#define MY_TRACE_TAG_LIFE(name) CAM_ULOGM_TAGLIFE(name)
#endif

#define IF_COND_RETURN_VALUE(cond, ret) \
  if (cond) {                           \
    MY_LOGE("Check fail!");             \
    return ret;                         \
  }

#define IF_COND_RETURN(cond) \
  if (cond) {                \
    MY_LOGE("Check fail!");  \
    return;                  \
  }

#define MAX_SWITCH_FLUSH_NUM 5

static MUINT32 align(MUINT32 val, MUINT32 bits) {
  // example: align 5 bits => align 32
  MUINT32 mask = (0x01 << bits) - 1;
  return (val + mask) & (~mask);
}

EisHalMgr::EisHalMgr(const NSCam::EIS::EisInfo& eisInfo,
                          const std::vector<uint32_t> activeCameras)
    : mEisInfo(eisInfo),
      mActiveCameras(activeCameras) {
  // currently only eisInfo.videoConfig is used
  if (activeCameras.size()) {
    for (auto& id : activeCameras) {
      mEisHal[id] =
        EisHal::CreateInstance("FeaturePipe_EisNode", eisInfo, id);
      mAlgControl[id].qCount = 0;
      mStopFlag[id] = false;
    }
  } else {
    MY_LOGE("no activeCamera found!");
  }
  mDebugDump = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.eismgr.log", 0);
}

EisHalMgr::~EisHalMgr() {
  for (auto it = mEisHal.begin(); it != mEisHal.end(); ++it) {
    it->second->DestroyInstance("remove me");
  }
  if (mDumPrvMap) {
    mDumPrvMap->unlockBuf("EisMgr");
    mDumPrvMap = NULL;
  }
  if (mDumRecMap) {
    mDumRecMap->unlockBuf("EisMgr");
    mDumRecMap = NULL;
  }
}

MBOOL EisHalMgr::Init() {
  for (auto it = mEisHal.begin(); it != mEisHal.end(); ++it) {
    MINT32 ret = it->second->Init();
    IF_COND_RETURN_VALUE(ret != EIS_RETURN_NO_ERROR, false);
  }
  prepareDummyMap();

  return true;
}

MBOOL EisHalMgr::Uninit() {
  for (auto it = mEisHal.begin(); it != mEisHal.end(); ++it) {
    MINT32 ret = it->second->Uninit();
    IF_COND_RETURN_VALUE(ret != EIS_RETURN_NO_ERROR, false);
  }
  return true;
}

MBOOL EisHalMgr::configEIS(const MUINT32 sensorId,
                                const EIS_HAL_CONFIG_DATA& aEisConfig,
                                const FSC_INFO* fscInfo) {
  IF_COND_RETURN_VALUE(mEisHal.count(sensorId) == 0, false);
  // Fixed value for both FIR/IIR EIS
  // MUINT32 eisMode = EIS_MODE_EIS_30 | EIS_MODE_GYRO | EIS_MODE_EIS_QUEUE;
  mEisHal[sensorId]->ConfigRSCMEEis(aEisConfig, mEisInfo.mode, fscInfo);
  return true;
}

MBOOL EisHalMgr::doEIS(const MUINT32 sensorId,
                          EIS_HAL_CONFIG_DATA* eisConfig,
                          IMAGE_BASED_DATA* imgBaseData,
                          IImageBuffer* recordMap,
                          IImageBuffer* previewMap) {
  IF_COND_RETURN_VALUE(mEisHal.count(sensorId) == 0, false);
  IF_COND_RETURN_VALUE(previewMap == NULL, false);
  if (mDebugDump >= 2)
    mT1 = NSCam::Utils::getTimeInUs();

  setQState(sensorId, eisConfig);
  setWarpmap(sensorId, eisConfig, recordMap, previewMap);
  mEisHal[sensorId]->DoRSCMEEis(eisConfig, imgBaseData);

  if (!mInStopFlush) {
    handleSwitchFlush(recordMap, MAX_SWITCH_FLUSH_NUM);
  }

  MY_LOGD_IF(mDebugDump,
    "[Warpmap Debug]Cam:%d mwReq(%d) [Rec]X:%d Y:%d, [Prev]X:%d Y:%d",
    sensorId, eisConfig->mwRequestNo,
    *reinterpret_cast<MINT32*>(recordMap->getBufVA(0)) / 32,
    *reinterpret_cast<MINT32*>(recordMap->getBufVA(1)) / 32,
    *reinterpret_cast<MINT32*>(previewMap->getBufVA(0)) / 32,
    *reinterpret_cast<MINT32*>(previewMap->getBufVA(1)) / 32);

  if (mDebugDump >= 2) {
    mT2 = NSCam::Utils::getTimeInUs();
    MY_LOGD("EIS calculation spent %" PRId64 "us", mT2 - mT1);
    string queueContent;
    for (auto it = mCamIdQueue.begin(); it != mCamIdQueue.end(); ++it) {
      queueContent = queueContent + " " + std::to_string(*it);
    }
    MY_LOGD("queueContent:%s", queueContent.c_str());
  }
  // mFlowCtrl.dispMapId = -1;
  mFlowCtrl.recMapId = -1;
  mFlowCtrl.flushMapId = -1;

  return true;
}

MVOID EisHalMgr::allocateMap(shared_ptr<IImageBuffer>& map,
    const char* name) {
  mcam::IImageBufferAllocator::ImgParam imgParam(
    NSCam::eImgFmt_WARP_2PLANE,
    NSCam::MSize(EIS50_WARPMAP_WIDTH, EIS50_WARPMAP_HEIGHT),
    mcam::eBUFFER_USAGE_SW_MASK);
  imgParam.strideAlignInByte = 16;

  map = mcam::IImageBufferAllocator::alloc("EisMgr", name, imgParam);
  if (map.get() == NULL) {
    MY_LOGE("allocate %s failed!", name);
  } else {
    map->lockBuf("EisMgr", mcam::eBUFFER_USAGE_SW_MASK);
    MY_LOGD_IF(mDebugDump, "map(%s) allocated, addr=%p", name, map.get());
  }
}

MVOID EisHalMgr::prepareDummyMap() {
  allocateMap(mDumPrvMap, "DummyPrvMap");
  allocateMap(mDumRecMap, "DummyRecMap");
}

MVOID EisHalMgr::setWarpmap(const MUINT32 sensorId,
                            EIS_HAL_CONFIG_DATA* eisConfig,
                            IImageBuffer* recordMap,
                            IImageBuffer* previewMap) {
  IF_COND_RETURN(mEisHal.count(sensorId) == 0);
  IImageBuffer* recMap =
    (recordMap != NULL) ? recordMap : mDumRecMap.get();

  if (mFlowCtrl.dispMapId == mFlowCtrl.recMapId) {
    mEisHal[sensorId]->SetEisPlusWarpInfo(
      reinterpret_cast<MINT32*>(recMap->getBufVA(0)),
      reinterpret_cast<MINT32*>(recMap->getBufVA(1)),
      reinterpret_cast<MINT32*>(previewMap->getBufVA(0)),
      reinterpret_cast<MINT32*>(previewMap->getBufVA(1)));
  } else {
    mEisHal[mFlowCtrl.dispMapId]->SetEisPlusWarpInfo(
      reinterpret_cast<MINT32*>(recMap->getBufVA(0)),
      reinterpret_cast<MINT32*>(recMap->getBufVA(1)),
      reinterpret_cast<MINT32*>(previewMap->getBufVA(0)),
      reinterpret_cast<MINT32*>(previewMap->getBufVA(1)));

    /* maybe no need
    if (mFlowCtrl.recMapId != -1) {
      mEisHal[mFlowCtrl.recMapId]->SetEisPlusWarpInfo(
        reinterpret_cast<MINT32*>(recordMap->getBufVA(0)),
        reinterpret_cast<MINT32*>(recordMap->getBufVA(1)),
        reinterpret_cast<MINT32*>(mDumPrvMap->getBufVA(0)),
        reinterpret_cast<MINT32*>(mDumPrvMap->getBufVA(1)));
    }
    */
  }
  MY_LOGD_IF(mDebugDump >= 2, "mwReq=%d X-plane VA: p(%p) r(%p)",
    eisConfig->mwRequestNo,
    reinterpret_cast<void*>(previewMap->getBufVA(0)),
    reinterpret_cast<void*>(recMap->getBufVA(0)));
}

MVOID EisHalMgr::setQState(const MUINT32 sensorId,
    EIS_HAL_CONFIG_DATA* eisConfig) {
  // judge video recording status
  EisQState qState = STATE_PREVIEW;
  mAlgControl[sensorId].mode = EISALG_QUEUE_NONE;

  // handle start/stop video recording
  if (eisConfig->process_mode == EISALG_QUEUE_WAIT ||
      eisConfig->process_mode == EISALG_QUEUE) {
    qState = STATE_QUEUE;
    mInStopFlush = false;
  } else if (eisConfig->process_mode == EISALG_QUEUE_STOP) {
    if (!mInStopFlush) {
      qState = STATE_FLUSH;
      mInStopFlush = true;
    }
  } else {
    mInStopFlush = false;
  }

  // handle SAT switch camera
  MBOOL swithCam = (mFlowCtrl.dispMapId != -1) &&
                   (mFlowCtrl.dispMapId != sensorId);
  if (swithCam) {
    MINT32 prvMaster = mFlowCtrl.dispMapId;
    if (!mCamIdQueue.empty()) {
      mEisHal[prvMaster]->startFlushPhase();
    }
    EIS_TO_EIS__CAMERA_SWITCHING_PARAMS switchParam;
    mEisHal[prvMaster]->getPrvSwitchParam(switchParam);
    mEisHal[sensorId]->setPrvSwitchParam(switchParam);
    GYRO_TO_GYRO__CAMERA_SWITCHING_PARAMS gyroSwitchParam;
    mEisHal[prvMaster]->getGyroSwitchParam(gyroSwitchParam);
    mEisHal[sensorId]->setGyroSwitchParam(gyroSwitchParam);
    MY_LOGD("set preview switch param from %d to %d", mFlowCtrl.dispMapId,
      sensorId);
    bool switchFlush = !mCamIdQueue.empty() &&
                       (sensorId != mCamIdQueue.back());
    if (switchFlush) {
      while (!mCamIdQueue.empty()) {
        pushStackSwitchMap(mCamIdQueue.front(), eisConfig->mwRequestNo);
        mAlgControl[mCamIdQueue.front()].qCount--;
        mCamIdQueue.pop_front();
      }
      // used to notify EIS alg "stop" hint, could be set only once?
      mAlgControl[mStackSwitchId.front()].mode = EISALG_QUEUE_STOP;
    }
  }

  if (!mStackSwitchId.empty()) {
    mFlowCtrl.flushMapId = mStackSwitchId.front();
  }
  mFlowCtrl.dispMapId = sensorId;

  // handle record warpmap cam id
  if (qState == STATE_PREVIEW) {
    mFlowCtrl.recMapId = sensorId;
  } else if (qState == STATE_QUEUE) {
    mCamIdQueue.push_back(sensorId);
    mAlgControl[sensorId].qCount++;
    mAlgControl[sensorId].mode = EISALG_QUEUE_WAIT;
    if (mAlgControl[sensorId].qCount > mEisInfo.queueSize) {
      mFlowCtrl.recMapId = sensorId;
      mAlgControl[sensorId].qCount--;
      mAlgControl[sensorId].mode = EISALG_QUEUE;
      mCamIdQueue.pop_front();
    }
  } else if (qState == STATE_FLUSH) {
    mAlgControl[sensorId].mode = EISALG_QUEUE_STOP;
  }

  if ((mFlowCtrl.flushMapId != -1) && (mFlowCtrl.recMapId != -1)) {
    MY_LOGE("Check! flushMapId(%d) recMapId(%d)", mFlowCtrl.flushMapId,
      mFlowCtrl.recMapId);
  }
  mAlgControl[sensorId].recWarpInSize = eisConfig->recWarpInSize;
  mAlgControl[sensorId].recWarpOutSize = eisConfig->recWarpOutSize;

  eisConfig->process_mode = mAlgControl[sensorId].mode;
  eisConfig->process_idx = mAlgControl[sensorId].qCount;

  MY_LOGD_IF(mDebugDump,
    "Cam[%d] mwReq=%d algMode(%s) qCount(%d) InStopFlush(%d) "
    "prvMap[%d] recMap[%d] flushMap[%d]",
    sensorId, eisConfig->mwRequestNo,
    dumpAlgMode(mAlgControl[sensorId].mode).c_str(),
    mAlgControl[sensorId].qCount, mInStopFlush,
    mFlowCtrl.dispMapId, mFlowCtrl.recMapId, mFlowCtrl.flushMapId);
}

string EisHalMgr::dumpAlgMode(const EISAlgMode mode) {
  switch (mode) {
    case EISALG_QUEUE_NONE:
      return string("PREVIEW");
    case EISALG_QUEUE_WAIT:
      return string("PUSH");
    case EISALG_QUEUE:
      return string("RUN");
    case EISALG_QUEUE_STOP:
      return string("FLUSH");
    default:
      return string("Should not see this");
  }
}

MVOID EisHalMgr::pushStackSwitchMap(MUINT32 oldId, MUINT32 reqId) {
  mStackSwitchId.push(oldId);
  MY_LOGD_IF(mDebugDump, "push (%d) to SwitchFlushId queue(%zu)",
          oldId, mStackSwitchId.size());

  shared_ptr<IImageBuffer> stackMap = NULL;
  allocateMap(stackMap, "stackEISMap");
  mStackSwitchMap.push(stackMap);
}

MVOID EisHalMgr::handleSwitchFlush(IImageBuffer* recordMap,
    const int processCnt) {
  if (mStackSwitchId.size()) {
    MUINT32 flushNum = std::min(static_cast<int>(mStackSwitchId.size()),
                                processCnt);
    for (int i = 0; i < flushNum; i++) {
      MUINT32 flushId = mStackSwitchId.front();
      mStackSwitchId.pop();
      EIS_FLUSH_DATA flushData;
      flushData.flushMapQueue.push(mStackSwitchMap.front().get());
      flushData.warpInSize = mAlgControl[mFlowCtrl.flushMapId].recWarpInSize;
      flushData.warpOutSize = mAlgControl[mFlowCtrl.flushMapId].recWarpOutSize;
      doSwitchFlush(flushId, &flushData);

      MapPair pair;
      pair.id = mFlowCtrl.flushMapId;
      pair.map = mStackSwitchMap.front();
      mFilledSwitchMap.push(pair);
      mStackSwitchMap.pop();
    }
  }

  if (mFilledSwitchMap.size()) {
    MUINT32 alignW = align(EIS50_WARPMAP_WIDTH * sizeof(MUINT32), 4);
    (void) memcpy(reinterpret_cast<void*>(recordMap->getBufVA(0)),
      reinterpret_cast<void*>(mFilledSwitchMap.front().map->getBufVA(0)),
      alignW * EIS50_WARPMAP_HEIGHT);
    (void) memcpy(reinterpret_cast<void*>(recordMap->getBufVA(1)),
      reinterpret_cast<void*>(mFilledSwitchMap.front().map->getBufVA(1)),
      alignW * EIS50_WARPMAP_HEIGHT);
    MY_LOGD("copy cam[%d] FilledSwitchMap to user warpmap, "
            "%zu maps remaining..(stackQ:%zu)",
      mFilledSwitchMap.front().id, mFilledSwitchMap.size() - 1,
      mStackSwitchMap.size());
    mFilledSwitchMap.front().map->unlockBuf("EisMgr");
    mFilledSwitchMap.pop();
  }
}

MVOID EisHalMgr::doSwitchFlush(const MUINT32 flushId,
    EIS_FLUSH_DATA* flushData) {
  mEisHal[flushId]->flushWarpMap(flushData);
  MY_LOGD_IF(1, "flush cam[%d], %zu maps remaining in FlushQueue",
    flushId, mStackSwitchId.size());

  bool isEmpty = mStackSwitchId.empty();
  MINT32 nextFlushId = isEmpty ? -1 : mStackSwitchId.front();
  bool sendParam = isEmpty || (nextFlushId != flushId);
  if (sendParam) {
    EIS_TO_EIS__CAMERA_SWITCHING_PARAMS switchParam;
    MUINT32 lastId = flushId;
    MUINT32 nextId = isEmpty ? mFlowCtrl.dispMapId : nextFlushId;
    mEisHal[lastId]->getRecSwitchParam(switchParam);
    mEisHal[nextId]->setRecSwitchParam(switchParam);
    MY_LOGD("set record switch param from %d to %d", lastId, nextId);
  }
}

MBOOL EisHalMgr::flushMap(const MUINT32 sensorId,
    EIS_FLUSH_DATA* flushData) {
  if (mCamIdQueue.size() == 0) {
    MY_LOGI("No queued map ready for flush!");
    return false;
  }

  MUINT32 mapInQueue = flushData->flushMapQueue.size();
  MUINT32 mapHandled = 0;
  MUINT32 queueId = mCamIdQueue.front();
  EIS_FLUSH_DATA algFlushData;
  algFlushData.warpInSize = flushData->warpInSize;
  algFlushData.warpOutSize = flushData->warpOutSize;
  // mAlgControl[sensorId].mode = EISALG_QUEUE_STOP;

  while (mapInQueue) {
    if (mFilledSwitchMap.size()) {
      MY_LOGD("handle switchID(%d) first, (%zu,%zu) switch maps left...",
        mFilledSwitchMap.front().id, mFilledSwitchMap.size(),
        mStackSwitchMap.size());
      algFlushData.flushMapQueue.push(flushData->flushMapQueue.front());
      flushData->flushMapQueue.pop();
      handleSwitchFlush(algFlushData.flushMapQueue.front(), 1);
      mapInQueue--;
    } else {
      if (mCamIdQueue.size() &&
          flushData->flushMapQueue.size()) {
        algFlushData.flushMapQueue.push(flushData->flushMapQueue.front());
        flushData->flushMapQueue.pop();
        MUINT32 camId = mCamIdQueue.front();
        if (!mStopFlag[camId]) {
          if (mCamIdQueue.size() < mEisInfo.queueSize) {
            mEisHal[camId]->startFlushPhase();
          }
          mStopFlag[camId] = true;
        }
        MY_LOGD_IF(mDebugDump, "prepare cam[%d] flush wmap, %zu maps left!",
          camId, mCamIdQueue.size());
        mCamIdQueue.pop_front();
        mapHandled++;
      } else if (algFlushData.flushMapQueue.size()) {
        mEisHal[queueId]->flushWarpMap(&algFlushData);
        mapInQueue -= mapHandled;
        mAlgControl[queueId].qCount -= mapHandled;
        mapHandled = 0;
      } else {
        MY_LOGE("mCamIdQueue.size(%zu) flushData->flushMapQueue.size(%zu)"
                "FilledSwitchMap.size(%zu) FilledSwitchMap.front(%d) "
                "%d user maps remaining...",
          mCamIdQueue.size(), flushData->flushMapQueue.size(),
          mFilledSwitchMap.size(), mFilledSwitchMap.front().id, mapInQueue);
        MY_LOGE("Fix the workaround");
        // Work-around, need to fix EISNode queue state synchronization.
        // This break may cause quality issue
        break;
      }
    }
  }

  if (mCamIdQueue.size() == 0) {
    for (auto& id : mActiveCameras) {
      mStopFlag[id] = false;
    }
  }

  MY_LOGD_IF(1, "%d maps remaining for cam[%d]",
    mAlgControl[queueId].qCount, queueId);

  return true;
}

MVOID EisHalMgr::setCameraMVInfo(const MUINT32 sensorId,
    double* const prvMVBuf,
    double* const recMVBuf) {
  if (mEisHal.count(sensorId)) {
    mEisHal[sensorId]->setCameraMVInfo(prvMVBuf, recMVBuf);
  } else {
    MY_LOGW("EisHal of cam[%d] does not exist!", sensorId);
  }
}


