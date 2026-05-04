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

#include "featurePipe/capture/nodes/RootNode.h"
//
#ifdef SUPPORT_BSS
#include <featurePipe/capture/exif/ExifWriter.h>
#if (MFLL_MF_TAG_VERSION > 0)
#include <string>
#include <tuple>
#endif
#include <algorithm>
#include <fstream>
#include <map>
#include <memory>
#include <set>
#include <sstream>
#include <vector>
#include "mtkcam-interfaces/utils/hw/IBssContainer.h"
#include "mtkcam-interfaces/feature/bsscore/IBssProvider.h"
#endif  // SUPPORT_BSS
//
#include "custom/debug_exif/dbg_exif_param.h"
#include "custom/feature/mfnr/camera_custom_mfll.h"
#include "mtkcam-interfaces/feature/bsscore/IBssCore.h"
#include "mtkcam-interfaces/feature/lmv/lmv_ext.h"
#include "mtkcam-interfaces/hw/sensor/IHalSensor.h"
#include "mtkcam-interfaces/utils/TuningUtils/FileReadRule.h"
#include "mtkcam-interfaces/utils/debug/Properties.h"
#include "mtkcam-interfaces/utils/hw/HwTransform.h"
#include "mtkcam-interfaces/utils/hw/IFDContainer.h"
#include "mtkcam-interfaces/utils/metadata/client/mtk_metadata_tag.h"
#include "mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h"
//
#define PIPE_CLASS_TAG "RootNode"
#define PIPE_TRACE TRACE_ROOT_NODE
#include "featurePipe/core/include/PipeLog.h"

#define __DEBUG  // enable debug

#ifdef __DEBUG
#define FUNCTION_SCOPE                                                       \
  auto __scope_logger__ = [](char const* f) -> std::shared_ptr<const char> { \
    CAM_ULOGMD("(%d)[%s] + ", ::gettid(), f);                                \
    return std::shared_ptr<const char>(                                      \
        f, [](char const* p) { CAM_ULOGMD("(%d)[%s] -", ::gettid(), p); });  \
  }(__FUNCTION__)
#else
#define FUNCTION_SCOPE
#endif  // __DEBUG

#ifdef MY_LIKELY
#undef MY_LIKELY
#endif
#define MY_LIKELY(x) __builtin_expect(!!(x), 1)

#ifdef MY_UNLIKELY
#undef MY_UNLIKELY
#endif
#define MY_UNLIKELY(x) __builtin_expect(!!(x), 0)

#define MY_DBG_COND(level) __builtin_expect(mDebugLevel >= level, false)
#define MY_LOGD3(...)       \
  do {                      \
    if (MY_DBG_COND(3))     \
      MY_LOGD(__VA_ARGS__); \
  } while (0)

#include <mtkcam-interfaces/thirdparty/plugin/PipelinePluginType.h>

CAM_ULOG_DECLARE_MODULE_ID(MOD_P2_CAPTURE_FPIPE);

#define CHECK_OBJECT(x)              \
  do {                               \
    if (x == nullptr) {              \
      MY_LOGE("Null %s Object", #x); \
      return -MFALSE;                \
    }                                \
  } while (0)

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace NSCapture {

inline void removeFeatureFromMeta(const RequestPtr& req,
                                  MetadataID_T metaId,
                                  FeatureID_T featId) {
  auto pInMetaHalHnd = req->getMetadata(metaId);
  if (pInMetaHalHnd == NULL) {
    MY_LOGD("no neet to update, cannot get the halMetaHandle, metaId:%d",
            metaId);
    return;
  }
  IMetadata* pInMetaHal = pInMetaHalHnd->native();
  if (pInMetaHal == NULL) {
    MY_LOGD("no neet to update, cannot get the halMetaPtr, metaId:%d", metaId);
    return;
  }
  // remove MFNR from metadata and parameter while dropping to one
  updateRemovedFeatureToMeta(pInMetaHal, featId, req->isPhysicalStream());
}

class RootNode::FDContainerWraper final {
 public:
  using Ptr = UniquePtr<FDContainerWraper>;

 public:
  static Ptr createInstancePtr(const RequestPtr& pRequest, MINT32 sensorIndex);

 public:
  MBOOL updateFaceData(
      const RequestPtr& pRequest,
      std::function<MVOID(const MINT32 sensorId, const MPoint& in, MPoint& out)>
          transferTG2Pipe);

 private:
  FDContainerWraper(const NSCamHW::HwMatrix& active2SensorMatrix,
                    std::shared_ptr<IFDContainer>& fdReader);

  ~FDContainerWraper();

 private:
  NSCamHW::HwMatrix mActive2TGMatrix;
  std::shared_ptr<IFDContainer> mFDReader;
};

auto RootNode::FDContainerWraper::createInstancePtr(const RequestPtr& pRequest,
                                                    MINT32 sensorIndex) -> Ptr {
  MY_LOGD("create FDContainerWraper ptr, reqNo:%d", pRequest->getRequestNo());

  auto pInMetaHal = pRequest->getMetadata(MID_MAN_IN_HAL);
  IMetadata* pHalMeta =
      (pInMetaHal != nullptr) ? pInMetaHal->native() : nullptr;
  if (pHalMeta == nullptr) {
    MY_LOGW("failed to create instance, can not get inHalMetadata");
    return MFALSE;
  }
  //
  MINT32 sensorMode;
  if (!tryGetMetadata<MINT32>(pHalMeta, MTK_P1NODE_SENSOR_MODE, sensorMode)) {
    MY_LOGW(
        "failed to create instance, can not get tag MTK_P1NODE_SENSOR_MODE "
        "from metadata, addr:%p",
        pHalMeta);
    return nullptr;
  }
  //
  NSCamHW::HwTransHelper hwTransHelper(sensorIndex);
  NSCamHW::HwMatrix active2TGMatrix;
  if (!hwTransHelper.getMatrixFromActive(sensorMode, active2TGMatrix)) {
    MY_LOGW(
        "failed to create instance, can not get active2TGMatrix, sensorMode:%d",
        sensorMode);
    return nullptr;
  }
  //
  std::shared_ptr<IFDContainer> fdReader = IFDContainer::createInstance(
      PIPE_CLASS_TAG, IFDContainer::eFDContainer_Opt_Read);
  if (fdReader == nullptr) {
    MY_LOGW("failed to create instance, can not get fdContainer");
    return MFALSE;
  }

  return Ptr(new FDContainerWraper(active2TGMatrix, fdReader),
             [](FDContainerWraper* p) { delete p; });
}

auto RootNode::FDContainerWraper::updateFaceData(
    const RequestPtr& pRequest,
    std::function<MVOID(const MINT32 sensorId, const MPoint& in, MPoint& out)>
        transferTG2Pipe) -> MBOOL {
  const MINT32 reqNo = pRequest->getRequestNo();
  const MINT32 sensorId = pRequest->getMainSensorIndex();
  MY_LOGD("update default fd info for request, reqNo:%d", reqNo);
  //
  auto pInMetaHal = pRequest->getMetadata(MID_MAN_IN_HAL);
  IMetadata* pHalMeta =
      (pInMetaHal != nullptr) ? pInMetaHal->native() : nullptr;
  if (pHalMeta == nullptr) {
    MY_LOGW("failed to get inHalMetadata, reqNo:%d", reqNo);
    return MFALSE;
  }
  //
  //
  MINT64 frameStartTimestamp = 0;
  if (!tryGetMetadata<MINT64>(pHalMeta, MTK_P1NODE_FRAME_START_TIMESTAMP,
                              frameStartTimestamp)) {
    MY_LOGW("failed to get p1 node frame start timestamp, reqNo:%d", reqNo);
    return MFALSE;
  }
  //
  auto createFaceDataPtr = [& fdReader = mFDReader](MINT64 tsStart,
                                                    MINT64 tsEnd) {
    using FaceData = vector<FD_DATATYPE*>;
    FaceData* pFaceData = new FaceData();
    (*pFaceData) = fdReader->queryLock(tsStart, tsEnd);
    using FaceDataPtr =
        std::unique_ptr<FaceData, std::function<MVOID(FaceData*)>>;
    return FaceDataPtr(pFaceData, [&fdReader](FaceData* p) {
      fdReader->queryUnlock(*p);
      delete p;
    });
  };
  // query fd info by timestamps, fdData must be return after use
  static const MINT64 tolerence = 600000000;  // 600ms
  const MINT64 tsStart = frameStartTimestamp - tolerence;
  const MINT64 tsEnd = frameStartTimestamp;
  auto faceDataPtr = createFaceDataPtr(tsStart, tsEnd);
  // back element is the closest to the timestamp we assigned
  auto foundItem =
      std::find_if(faceDataPtr->rbegin(), faceDataPtr->rend(),
                   [](const FD_DATATYPE* e) { return e != nullptr; });

  if (foundItem == faceDataPtr->rend()) {
    MY_LOGW("no faceData, reqNo:%d, timestampRange:(%" PRId64 ", %" PRId64 ")",
            reqNo, tsStart, tsEnd);
    return MFALSE;
  }

  const MtkCameraFaceMetadata& faceData = (*foundItem)->facedata;
  const MINT32 faceCount = faceData.number_of_faces;
  if (faceCount == 0) {
    MY_LOGD("no faceData, reqNo:%d, count:%d", reqNo, faceCount);
    return MTRUE;
  }

  IMetadata::Memory fdInfoGroupMem;
  fdInfoGroupMem.resize(sizeof(struct FDInfoGroup));
  struct FDInfoGroup* fdInfoGroup =
      reinterpret_cast<struct FDInfoGroup*>(fdInfoGroupMem.editArray());
  if (fdInfoGroup == nullptr) {
    MY_LOGE("no FDInfoGroup, reqNo:%d, count:%d", reqNo, faceCount);
    return MFALSE;
  }

  fdInfoGroup->fd_cnt =
      ((faceCount < FD_INFO_GROUP_SIZE) ? faceCount : FD_INFO_GROUP_SIZE);
  fdInfoGroup->frame_ts = frameStartTimestamp;
  fdInfoGroup->fd_ts = faceData.timestamp;

  for (MINT32 index = 0; index < faceCount && index < 15; ++index) {
    const MtkCameraFace& faceInfo = faceData.faces[index];
    // Face Rectangle
    // the source face data use point left-top and right-bottom to show the fd
    // rectangle
    const MPoint actLeftTop(faceInfo.rect[0], faceInfo.rect[1]);
    const MPoint actRightBottom(faceInfo.rect[2], faceInfo.rect[3]);

    // active to tg domain
    MPoint tgLeftTop;
    MPoint tgRightBottom;
    mActive2TGMatrix.transform(actLeftTop, tgLeftTop);
    mActive2TGMatrix.transform(actRightBottom, tgRightBottom);

    // tg to pipe domain
    MPoint pipeLeftTop;
    MPoint pipeRightBottom;
    transferTG2Pipe(sensorId, tgLeftTop, pipeLeftTop);
    transferTG2Pipe(sensorId, tgRightBottom, pipeRightBottom);

    const MINT32 poseX = 0;
    const MINT32 poseY = faceData.fld_rop[index];
    const MINT32 poseZ = faceData.fld_rip[index];

    MY_LOGD(
        "detected face rectangle, reqNo:%d, faceNum:%d/%d, "
        "act:(%d,%d,%d,%d), tg:(%d,%d,%d,%d), pipe:(%d,%d,%d,%d) "
        "pose:(%d,%d,%d)",
        reqNo, index, faceCount, actLeftTop.x, actLeftTop.y, actRightBottom.x,
        actRightBottom.y, tgLeftTop.x, tgLeftTop.y, tgRightBottom.x,
        tgRightBottom.y, pipeLeftTop.x, pipeLeftTop.y, pipeRightBottom.x,
        pipeRightBottom.y, poseX, poseY, poseZ);

    // update fdInfoGroup
    if (index < FD_INFO_GROUP_SIZE) {
      auto& info = fdInfoGroup->fd[index];
      info.rect_in_tg = MRect(
          MPoint(tgLeftTop),
          MSize(tgRightBottom.x - tgLeftTop.x, tgRightBottom.y - tgLeftTop.y));
      info.rect_in_pipe =
          MRect(MPoint(pipeLeftTop), MSize(pipeRightBottom.x - pipeLeftTop.x,
                                           pipeRightBottom.y - pipeLeftTop.y));
      info.pos_x = poseX;
      info.pos_y = poseY;
      info.pos_z = poseZ;
    }
  }
  // update to metadata
  IMetadata::setEntry<IMetadata::Memory>(
      pHalMeta, MTK_FEATURE_CAPTURE_FACE_INFO, fdInfoGroupMem);

  return MTRUE;
}

RootNode::FDContainerWraper::FDContainerWraper(
    const NSCamHW::HwMatrix& active2SensorMatrix,
    std::shared_ptr<IFDContainer>& fdReader)
    : mActive2TGMatrix(active2SensorMatrix), mFDReader(fdReader) {
  MY_LOGD("ctor:%p", this);
}

RootNode::FDContainerWraper::~FDContainerWraper() {
  MY_LOGD("dtor:%p", this);
}

RootNode::RootNode(NodeID_T nid,
                   const char* name,
                   MINT32 policy,
                   MINT32 priority)
    : CamNodeULogHandler(Utils::ULog::MOD_P2_CAPTURE_FPIPE),
      CaptureFeatureNode(nid, name, 0, policy, priority),
      mFDContainerWraperPtr(nullptr),
      mDebugLevel(0),
      mMfnrQueryIndex(-1),
      mMfnrDecisionIso(-1) {
  TRACE_FUNC_ENTER();
  this->addWaitQueue(&mRequests);
  mDebugDump = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.camera.bss.dump", 0);
  mEnableBSSOrdering = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.camera.bss.enable", 1);
  mDebugDrop = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.camera.bss.drop", -1);
  mDebugLoadIn = (NSCam::Utils::Properties::property_get_int32(
                      "vendor.debug.odt.enable", 0) > 0);

  MY_LOGD("mDebugDump=%d mEnableBSSOrdering=%d mDebugDrop=%d mDebugLoadIn=%d",
          mDebugDump, mEnableBSSOrdering, mDebugDrop, mDebugLoadIn);
  TRACE_FUNC_EXIT();
}

RootNode::~RootNode() {
  TRACE_FUNC_ENTER();
  MY_LOGI("(%p) dtor", this);
  TRACE_FUNC_EXIT();
}

MBOOL RootNode::onData(DataID id, const RequestPtr& pRequest) {
  TRACE_FUNC_ENTER();
  MY_LOGD_IF(mLogLevel, "Frame %d: %s arrived", pRequest->getFrameNo(),
             PathID2Name(id));

  MBOOL ret = MFALSE;
  switch (id) {
    case PID_ENQUE: {
      const MINT32 frameIndex = pRequest->getPipelineFrameIndex();
      const MINT32 frameCount = pRequest->getActiveFrameCount();
      const MBOOL isFirstFrame = pRequest->isPipelineFirstFrame();
      // always update cache face data when delay inference
      const MBOOL isNeededCachedFD =
          (pRequest->hasDelayInference())
              ? MTRUE
              : pRequest->getParameter(PID_FD_CACHED_DATA);
      const MINT32 sensorId = pRequest->getMainSensorIndex();
      const MBOOL isPhysical = pRequest->isPhysicalStream();
      MY_LOGD_IF(mLogLevel,
                 "updateFaceData info., reqNo:%d, frameIndex:%d, "
                 "isFirstFrame:%d, isNeededCachedFD:%d",
                 pRequest->getRequestNo(), frameIndex, isFirstFrame,
                 isNeededCachedFD);

      if (isNeededCachedFD) {
        // note: not tread-saft, in this function, we assert that is just only
        // one thread call it
        if (mFDContainerWraperPtr == nullptr) {
          mFDContainerWraperPtr =
            FDContainerWraper::createInstancePtr(pRequest, sensorId);
        }
        //
        auto transferTG2Pipe = [this](const MINT32 sensorId, const MPoint& in,
                                      MPoint& out) -> MVOID {
          if (!mpFOVCalculator->getIsEnable() ||
              !mpFOVCalculator->transform(sensorId, in, out)) {
            out = in;
          }
        };
        mFDContainerWraperPtr->updateFaceData(pRequest, transferTG2Pipe);
      }

#ifdef SUPPORT_BSS
      auto isManualBypassBSS = [this](const RequestPtr& pRequest) -> bool {
        auto pInMetaHal = pRequest->getMetadata(MID_MAN_IN_HAL);
        IMetadata* pHalMeta = pInMetaHal->native();
        MUINT8 iBypassBSS = 0;
        if (!IMetadata::getEntry<MUINT8>(
                pHalMeta, MTK_FEATURE_MULTIFRAMENODE_BYPASSED, iBypassBSS)) {
          MY_LOGW("get MTK_FEATURE_MULTIFRAMENODE_BYPASSED failed, set to 0");
        }

        if (iBypassBSS == MTK_FEATURE_MULTIFRAMENODE_TO_BE_BYPASSED) {
          MY_LOGD("R/F/S/P: %d/%d/%d/%d is BSS-Bypassed.",
                  pRequest->getRequestNo(), pRequest->getFrameNo(),
                  pRequest->getMainSensorIndex(), pRequest->isPhysicalStream());
          return true;
        }
        return false;
      };
      auto isApplyBss = [this](const RequestPtr& pRequest) -> bool {
        auto pMetaApp = pRequest->getMetadata(MID_MAN_IN_APP);
        IMetadata* pAppMeta = pMetaApp->native();
        MINT32 zipwithbss = 0;
#ifdef SUPPORT_BSS
        auto bssProvider = BSSCore::IBssProvider::createInstance();
        if (bssProvider != nullptr) {
          if (bssProvider->queryBssFlow(pAppMeta)
              == BSSCore::BssFlow_Isp_Hidl_Left) {
            MINT32 cap_hint = 0;
            if (IMetadata::getEntry<MINT32>(
                pAppMeta, MTK_CONTROL_CAPTURE_HINT_FOR_ISP_TUNING, cap_hint)) {
              MY_LOGD("MTK_CONTROL_CAPTURE_HINT_FOR_ISP_TUNING:%d", cap_hint);
              if (cap_hint == MTK_CONTROL_CAPTURE_HINT_FOR_ISP_TUNING_MFNR ||
                  cap_hint == MTK_CONTROL_CAPTURE_HINT_FOR_ISP_TUNING_AINR ||
                  cap_hint == MTK_CONTROL_CAPTURE_HINT_FOR_ISP_TUNING_AIHDR ||
                  cap_hint ==
                      MTK_CONTROL_CAPTURE_HINT_FOR_ISP_TUNING_AISHUTTER ||
                  cap_hint ==
                      MTK_CONTROL_CAPTURE_HINT_FOR_ISP_TUNING_AISHUTTER1 ||
                  cap_hint ==
                      MTK_CONTROL_CAPTURE_HINT_FOR_ISP_TUNING_AISHUTTER2)
                return true;
            }
          }
        } else {
          MY_LOGE("Creating bssProvider failed.");
        }
#endif

        if (pRequest->getPipelineFrameCount() <= 1)
          return false;

        MY_LOGD3("pRequest->getPipelineFrameCount() = %d",
                 pRequest->getPipelineFrameCount());

        auto pInMetaHal = pRequest->getMetadata(MID_MAN_IN_HAL);
        IMetadata* pHalMeta = pInMetaHal->native();
        MINT32 selectedBssCount = 0;
        if (!IMetadata::getEntry<MINT32>(pHalMeta,
                                         MTK_FEATURE_BSS_SELECTED_FRAME_COUNT,
                                         selectedBssCount)) {
          MY_LOGW("get MTK_FEATURE_BSS_SELECTED_FRAME_COUNT failed, set to 0");
        }

        if (selectedBssCount < 1)
          return false;

        if (MY_UNLIKELY(NSCam::Utils::Properties::property_get_int32(
                            "vendor.mfll.bss", 1) <= 0)) {
          MY_LOGD("%s: Bypass bss due to force disable by property",
                  __FUNCTION__);
          return false;
        }

        return true;
      };

      MBOOL isBSSReq = isApplyBss(pRequest);
      MBOOL isBypassBSS = isManualBypassBSS(pRequest);
      // update BSS REQ STATE
      if (!isBSSReq)
        pRequest->addParameter(PID_BSS_REQ_STATE, BSS_STATE_NOT_BSS_REQ);
      else if (isBypassBSS)
        pRequest->addParameter(PID_BSS_REQ_STATE, BSS_STATE_BYPASS_BSS);
      else
        pRequest->addParameter(PID_BSS_REQ_STATE, BSS_STATE_DO_BSS);
      //
      if (isBSSReq && !pRequest->needWaitBss()) {
        mRequests.enque(pRequest);
      } else if (pRequest->needWaitBss()) {
        // wait for bss reorder
        Key key = Key(sensorId, isPhysical);
        std::lock_guard<std::mutex> _l(mBssMapLock);
        if (mBssWaitingMap.find(key) == mBssWaitingMap.end()) {
          mBssWaitingMap.emplace(key, BssWaitingList());
          MY_LOGD("%s sensorId(%d) create waiting list ",
                  isPhysical ? "Physical" : "Logical", sensorId);
        }
        BssWaitingList& waitingList = mBssWaitingMap.find(key)->second;
        waitingList.mPendingRequests.push_back(pRequest);
        MY_LOGD("%s sensorId(%d) Keep waiting, "
                "Index:%d Pending/Expected: %zu/%d",
                isPhysical ? "Physical" : "Logical", sensorId, frameIndex,
                waitingList.mPendingRequests.size(), frameCount);

        // multiframe first frame init waiting semaphore and process thread
        if (isFirstFrame) {
            waitingList.mWaitForBss = std::make_shared<sem_t>();
            sem_init(waitingList.mWaitForBss.get(), 0, 0);
        }

        if (pRequest->isPipelineLastFrame()) {
          waitingList.mFuture = std::async(
            std::launch::async, &RootNode::processWaitingRequests, this, key);
        }
      } else {
        if (pRequest->hasDelayInference())
          pRequest->startInference();

        dispatch(pRequest);
      }
#else
      {
        if (pRequest->hasDelayInference())
          pRequest->startInference();

        dispatch(pRequest);
      }
#endif
      ret = MTRUE;
      break;
    }
    default: {
      ret = MFALSE;
      MY_LOGE("unknown data id :%d", id);
      break;
    }
  }

  TRACE_FUNC_EXIT();
  return ret;
}

MBOOL RootNode::onInit() {
  TRACE_FUNC_ENTER();
  CaptureFeatureNode::onInit();
#ifdef SUPPORT_BSS
  mDebugLevel =
      NSCam::Utils::Properties::property_get_int32("vendor.mfll.log_level", -1);
  mDebugLevel = std::max(NSCam::Utils::Properties::property_get_int32(
                             "vendor.debug.camera.bss.log", mDebugLevel),
                         mDebugLevel);
#endif
  TRACE_FUNC_EXIT();
  return MTRUE;
}

MBOOL RootNode::onThreadStart() {
  return MTRUE;
}

MBOOL RootNode::onThreadStop() {
  return MTRUE;
}

MERROR RootNode::evaluate(NodeID_T nodeId,
                          CaptureFeatureInferenceData& rInfer) {
  (void)rInfer;
  (void)nodeId;
  return 0;
}

MBOOL RootNode::onThreadLoop() {
  TRACE_FUNC("Waitloop");
  RequestPtr pRequest;

  CAM_TRACE_CALL();

  if (!waitAllQueue()) {
    return MFALSE;
  }

  {
    std::lock_guard<std::mutex> lock(mLock);
    if (!mRequests.deque(pRequest)) {
      MY_LOGE("Request deque out of sync");
      return MFALSE;
    } else if (pRequest == NULL) {
      MY_LOGE("Request out of sync");
      return MFALSE;
    }

    onRequestProcess(pRequest);

    if (mbWait && mRequests.size() == 0) {
      mbWait = false;
      mWaitCondition.notify_all();
    }
  }

  return MTRUE;
}

MBOOL RootNode::onAbort(RequestPtr& pRequest) {
  std::unique_lock<std::mutex> lock(mLock);

  MBOOL bRestored = MFALSE;

  if (mRequests.size() > 0) {
    mbWait = true;
    MY_LOGI("Wait+:deque R/F/S/P Num: %d/%d/%d/%d, request size %zu",
            pRequest->getRequestNo(), pRequest->getFrameNo(),
            pRequest->getMainSensorIndex(), pRequest->isPhysicalStream(),
            mRequests.size());
    auto ret = mWaitCondition.wait_for(lock, std::chrono::milliseconds(100));
    if (ret == std::cv_status::timeout) {
      MY_LOGW("wait timeout!!");
    }
    MY_LOGI("Wait-");
  }

  MINT32 bypassBSSCount = mvBypassBSSRequest.size();
  auto aborthRequestInsideContatiner = [&](std::vector<RequestPtr>& container) {
    auto it = container.begin();
    for (; it != container.end(); it++) {
      if ((*it) != pRequest)
        continue;

      container.erase(it);
#ifdef SUPPORT_BSS
      if (pRequest->hasFeature(FID_MFNR)) {
        pRequest->addParameter(PID_RESTORED, 1);
        pRequest->mpCallback->onRestored(pRequest);
        bRestored = MTRUE;
        mvRestoredRequests.push_back(pRequest);
        MY_LOGI("Restore R/F/S/P Num: %d/%d/%d/%d", pRequest->getRequestNo(),
                pRequest->getFrameNo(), pRequest->getMainSensorIndex(),
                pRequest->isPhysicalStream());
      } else {
        MY_LOGI("Abort R/F/S/P Num: %d/%d/%d/%d", pRequest->getRequestNo(),
                pRequest->getFrameNo(), pRequest->getMainSensorIndex(),
                pRequest->isPhysicalStream());
        onRequestFinish(pRequest);
      }
#else
      {
        MY_LOGI("Abort R/F/S/P Num: %d/%d/%d/%d", pRequest->getRequestNo(),
                pRequest->getFrameNo(), pRequest->getMainSensorIndex(),
                pRequest->isPhysicalStream());
        onRequestFinish(pRequest);
      }
#endif
      break;
    }
  };

  aborthRequestInsideContatiner(mvPendingRequests);
  aborthRequestInsideContatiner(mvBypassBSSRequest);

#ifdef SUPPORT_BSS
  MINT32 i4RestoredCount = mvRestoredRequests.size();
  //
  if (mvPendingRequests.size() == 0 && mvBypassBSSRequest.size() == 0 &&
      i4RestoredCount != 0) {
    MY_LOGI("Restored requests[%zu], R/F/S/P Num: %d/%d/%d/%d",
            mvRestoredRequests.size(), pRequest->getRequestNo(),
            pRequest->getFrameNo(), pRequest->getMainSensorIndex(),
            pRequest->isPhysicalStream());

    for (auto pRestored : mvRestoredRequests) {
      pRestored->addParameter(PID_FRAME_COUNT, i4RestoredCount);
      pRestored->addParameter(PID_BSS_BYPASSED_COUNT, bypassBSSCount);
    }
    doBss(mvRestoredRequests);
    mvRestoredRequests.clear();
  }

  const MINT32 sensorId = pRequest->getMainSensorIndex();
  const MBOOL isPhysical = pRequest->isPhysicalStream();
  Key key = Key(sensorId, isPhysical);
  std::lock_guard<std::mutex> _l(mBssMapLock);
  if (mBssWaitingMap.find(key) != mBssWaitingMap.end()) {
    BssWaitingList& waitingList = mBssWaitingMap.find(key)->second;
    for (auto it = waitingList.mPendingRequests.begin();
         it != waitingList.mPendingRequests.end(); it++) {
      if ((*it) != pRequest)
        continue;
      if (pRequest->hasFeature(FID_MFNR) || pRequest->needWaitBss()) {
        pRequest->addParameter(PID_RESTORED, 1);
        pRequest->mpCallback->onRestored(pRequest);
        bRestored = MTRUE;
        MY_LOGI("Restore R/F/S/P Num: %d/%d/%d/%d", pRequest->getRequestNo(),
                 pRequest->getFrameNo(), pRequest->getMainSensorIndex(),
                 pRequest->isPhysicalStream());
        if ((pRequest == waitingList.mPendingRequests.back())) {
          waitingList.mFuture = std::async(
              std::launch::async, &RootNode::processWaitingRequests, this, key);
        }
      } else {
        MY_LOGI("Abort R/F/S/P Num: %d/%d/%d/%d", pRequest->getRequestNo(),
                pRequest->getFrameNo(), pRequest->getMainSensorIndex(),
                pRequest->isPhysicalStream());
        this->incExtThreadDependency();
        onRequestFinish(pRequest);
        waitingList.mPendingRequests.erase(it);
        break;
      }
    }
  }
#endif

  return !bRestored;
}

MBOOL RootNode::onRequestProcess(RequestPtr& pRequest) {
  this->incExtThreadDependency();

  if (pRequest->isCancelled() && !mbWait) {
    MY_LOGD("Cancel, R/F/S/P Num: %d/%d/%d/%d", pRequest->getRequestNo(),
            pRequest->getFrameNo(), pRequest->getMainSensorIndex(),
            pRequest->isPhysicalStream());
    onRequestFinish(pRequest);
    return MFALSE;
  }

  if (!pRequest->isBypassBSS())
    mvPendingRequests.push_back(pRequest);
  else
    mvBypassBSSRequest.push_back(pRequest);

  auto pMetaApp = pRequest->getMetadata(MID_MAN_IN_APP);
  IMetadata* pAppMeta = pMetaApp->native();
  MINT32 zipwithbss = 0;
#ifdef SUPPORT_BSS
  auto bssProvider = BSSCore::IBssProvider::createInstance();
  if (bssProvider != nullptr) {
    if (bssProvider->queryBssFlow(pAppMeta) == BSSCore::BssFlow_Isp_Hidl_Left) {
      zipwithbss = 1;
    }
  } else {
    MY_LOGE("Creating bssProvider failed.");
  }
#endif
  MINT32 frameIndex = -1, frameCount = -1;
  if (zipwithbss) {
    if (IMetadata::getEntry<MINT32>(
            pAppMeta, MTK_CONTROL_CAPTURE_HINT_FOR_ISP_FRAME_INDEX,
            frameIndex)) {
      MY_LOGD("%s: MTK_CONTROL_CAPTURE_HINT_FOR_ISP_FRAME_TUNING_INDEX:%d",
              __FUNCTION__, frameIndex);
    }
    if (IMetadata::getEntry<MINT32>(
            pAppMeta, MTK_CONTROL_CAPTURE_HINT_FOR_ISP_FRAME_COUNT,
            frameCount)) {
      MY_LOGD("%s: MTK_CONTROL_CAPTURE_HINT_FOR_ISP_FRAME_COUNT:%d",
              __FUNCTION__, frameCount);
    }
  } else {
    frameIndex = pRequest->getPipelineFrameIndex();
    frameCount = pRequest->getPipelineFrameCount();
  }

  // wait request
  if (mvPendingRequests.size() + mvBypassBSSRequest.size() <
      (size_t)frameCount) {
    MY_LOGD(
        "BSS: Keep waiting, Index:%d Pending/ByPassBSS/Expected: %zu/%zu/%d",
        frameIndex, mvPendingRequests.size(), mvBypassBSSRequest.size(),
        frameCount);
  } else {
    MY_LOGD("BSS: Do re-order, Index:%d Pending/ByPassBSS/Expected: %zu/%zu/%d",
            frameIndex, mvPendingRequests.size(), mvBypassBSSRequest.size(),
            frameCount);

    std::vector<RequestPtr> vReadyRequests = mvPendingRequests;
    // add BSS-bypass count parameters
    for (size_t index = 0; index < vReadyRequests.size(); ++index) {
      auto& pRequest = vReadyRequests[index];
      pRequest->addParameter(PID_BSS_BYPASSED_COUNT, mvBypassBSSRequest.size());
    }
    for (size_t index = 0; index < mvBypassBSSRequest.size(); ++index) {
      auto& pRequest = mvBypassBSSRequest[index];
      pRequest->addParameter(PID_BSS_BYPASSED_COUNT, mvBypassBSSRequest.size());
    }
    mvPendingRequests.clear();
#ifdef SUPPORT_BSS

    doBss(vReadyRequests);

    // dispatch the bypass-bss request
    for (size_t index = 0; index < mvBypassBSSRequest.size(); ++index) {
      auto& pRequest = mvBypassBSSRequest[index];
      MY_LOGD("dispatch bypass requests: R/F/S/P: %d/%d/%d/%d",
              pRequest->getRequestNo(), pRequest->getFrameNo(),
              pRequest->getMainSensorIndex(), pRequest->isPhysicalStream());
      onRequestFinish(pRequest);
    }
    mvBypassBSSRequest.clear();
#else
    MY_LOGE("Not support BSS: dispatch");
    return MFALSE;
#endif
  }

  return MTRUE;
}

MVOID RootNode::onRequestFinish(const RequestPtr& pRequest) {
  if (pRequest->hasDelayInference())
    pRequest->startInference();

  if (mDebugDump && this->needToDump(pRequest)) {
    MINT32 uniqueKey = 0;
    MINT32 requestNo = pRequest->getRequestNo();
    MINT32 frameNo = pRequest->getFrameNo();
    MINT32 sensorId = pRequest->getMainSensorIndex();
    MINT32 iso = 0;
    MINT64 exp = 0;

    auto pInMetaHalHnd = pRequest->getMetadata(MID_MAN_IN_HAL);
    auto pInMetaDynamicHnd = pRequest->getMetadata(MID_MAN_IN_P1_DYNAMIC);

    IMetadata* pInMetaHal = pInMetaHalHnd->native();
    IMetadata* pInMetaDynamic = pInMetaDynamicHnd->native();

    tryGetMetadata<MINT32>(pInMetaHal, MTK_PIPELINE_UNIQUE_KEY, uniqueKey);
    tryGetMetadata<MINT32>(pInMetaDynamic, MTK_SENSOR_SENSITIVITY, iso);
    tryGetMetadata<MINT64>(pInMetaDynamic, MTK_SENSOR_EXPOSURE_TIME, exp);
    // convert ns into us
    exp /= 1000;

    char filename[256] = {0};
    TuningUtils::FILE_DUMP_NAMING_HINT hint;
    hint.UniqueKey = uniqueKey;
    hint.RequestNo = requestNo;
    hint.FrameNo = frameNo;

    extract_by_SensorOpenId(&hint, sensorId);
    auto DumpYuvBuffer = [&](mcam::IImageBuffer* pImgBuf,
                             TuningUtils::YUV_PORT port,
                             const char* pStr) -> MVOID {
      if (pImgBuf == NULL)
        return;

      extract(&hint, pImgBuf);
      genFileName_YUV(filename, sizeof(filename), &hint, port, pStr);
      pImgBuf->saveToFile(filename);
      MY_LOGD("Dump YUV: %s", filename);
    };
    auto DumpRawBuffer = [&](mcam::IImageBuffer* pImgBuf,
                             TuningUtils::RAW_PORT port,
                             const char* pStr) -> MVOID {
      if (pImgBuf == NULL)
        return;

      extract(&hint, pImgBuf);
      genFileName_RAW(filename, sizeof(filename), &hint, port, pStr);
      pImgBuf->saveToFile(filename);
      MY_LOGD("Dump RAW: %s", filename);
    };

    auto pInBufRszHnd = pRequest->getBuffer(BID_MAN_IN_RSZ);
    if (pInBufRszHnd != NULL) {
      mcam::IImageBuffer* pInBufRsz = pInBufRszHnd->native();
      MY_LOGD("pInBufRsz format: %x", pInBufRsz->getImgFormat());
      if (NSCam::isHalRawFormat(
              static_cast<EImageFormat>(pInBufRsz->getImgFormat()))) {
        std::stringstream sstream;
        sstream << "mfll-iso-" << iso << "-exp-" << exp << "-bfbld-rrzo";
        DumpRawBuffer(pInBufRsz, TuningUtils::RAW_PORT_NULL,
                      sstream.str().c_str());
      } else {
        std::stringstream sstream;
        sstream << "mfll-iso-" << iso << "-exp-" << exp << "-bfbld-yuvo";
        DumpYuvBuffer(pInBufRsz, TuningUtils::YUV_PORT_NULL,
                      sstream.str().c_str());
      }
    }

    // Dump imgo for skip frame
    if (pRequest->hasParameter(PID_DROPPED_FRAME)) {
      hint.SensorDev = -1;
      MY_LOGD("== dump drop frame(R/F/S Num: %d/%d/%d) for MFNR == ", requestNo,
              frameNo, sensorId);

      auto pInBufFullHnd = pRequest->getBuffer(BID_MAN_IN_FULL);
      if (pInBufFullHnd != NULL) {
        mcam::IImageBuffer* pInBufFull = pInBufFullHnd->native();
        std::stringstream sstream;
        sstream << "mfll-iso-" << iso << "-exp-" << exp << "-bfbld-raw";
        DumpRawBuffer(pInBufFull, TuningUtils::RAW_PORT_NULL,
                      sstream.str().c_str());
      }
      MY_LOGD("==============================================");
    }
  }
  // NDD2.0
  if (pRequest->hasParameter(PID_DROPPED_FRAME)) {
    auto pInBufFullHnd = pRequest->getBuffer(BID_MAN_IN_FULL);
    if (pInBufFullHnd != nullptr) {
      mcam::IImageBuffer* pInBufFull = pInBufFullHnd->native();

      auto pInMetaHalHnd = pRequest->getMetadata(MID_MAN_IN_HAL);
      IMetadata* pInMetaHal = pInMetaHalHnd->native();

      NSCam::TuningUtils::NddData data;
      NSCam::TuningUtils::INdd* ins = NSCam::TuningUtils::INdd::getInstance();
      NSCam::TuningUtils::eCategory category;
      ins->query_ndd_info(*pInMetaHal, category, data);
      data.sensorId = static_cast<NSCam::TuningUtils::eSensorId>(
          pRequest->getMainSensorIndex());
      data.feature = NSIspTuning::EFeature_Capture_mfnr;
      data.stage = NSIspTuning::EStage_T::EStage_BFBLD_REF;
      NSCam::TuningUtils::eModule port = NSCam::TuningUtils::eModule::kIMGI_T1;

      MY_LOGD(
          "NDD2.0 dropped IMGO port(%d) feature(%d) ts(%d) Req(%d) "
          "Frame(%d) stage(%d) buf VA(%p)",
          port, data.feature, data.timestamp, data.requestNo, data.frameNo,
          data.stage, reinterpret_cast<void*>(pInBufFull->getBufVA(0)));
      NDD_DUMP(NSCam::TuningUtils::eCategory::kCAPTURE, port, data, pInBufFull);
    }
  }
  MY_LOGD_IF(mLogLevel, "dispatch  I/C:%d/%d R/F/S/P:%d/%d/%d/%d isCross:%d",
             pRequest->getActiveFrameIndex(), pRequest->getActiveFrameCount(),
             pRequest->getRequestNo(), pRequest->getFrameNo(),
             pRequest->getMainSensorIndex(), pRequest->isPhysicalStream(),
             pRequest->isCross());
  dispatch(pRequest);
  this->decExtThreadDependency();
}

#ifdef SUPPORT_BSS
// /*******************************************************************************
//  *
//  ********************************************************************************/

MBOOL
RootNode::doBss(std::vector<RequestPtr>& rvReadyRequests) {
  FUNCTION_SCOPE;

  MBOOL ret = MFALSE;
  MINT32 frameNum = rvReadyRequests.size();

  if (frameNum == 0) {
    return MTRUE;
  } else if (frameNum == 1) {
    RequestPtr& req = rvReadyRequests[0];
    // won't do bss, set not bss request
    req->addParameter(PID_BSS_REQ_STATE, BSS_STATE_NOT_BSS_REQ);
    // remove MFNR from metadata and parameter while dropping to one
    removeFeatureFromMeta(req, MID_MAN_IN_HAL,
                          NSCam::NSPipelinePlugin::MTK_FEATURE_MFNR);
    removeFeatureFromMeta(req, MID_SUB_IN_HAL,
                          NSCam::NSPipelinePlugin::MTK_FEATURE_MFNR);
    req->removeFeature(FID_MFNR);
    // open NR when disable MFNR
    auto pInMetaAppHnd = req->getMetadata(MID_MAN_IN_APP);
    if (pInMetaAppHnd == NULL) {
      MY_LOGD("no neet to update, cannot get the InMetaAppHnd, metaId:%d",
              MID_MAN_IN_APP);
    } else {
      IMetadata* pInMetaApp = pInMetaAppHnd->native();
      if (pInMetaApp == NULL) {
        MY_LOGD("no neet to update, cannot get the InMetaApp, metaId:%d",
                MID_MAN_IN_APP);
      } else {
        trySetMetadata<MINT32>(pInMetaApp, MTK_CONTROL_CAPTURE_SINGLE_YUV_NR,
                               1);
        MY_LOGD("set enable single yuv NR to 1 due only one frame restored");
      }
    }

    {
      std::lock_guard<std::mutex> _l(mBssMapLock);
      mBssOrdered.clear();
      mBssOrdered.emplace_back(
          std::make_pair(req->getPipelineFrameIndex(), true));
      for (const auto& p : mBssWaitingMap) {
        const BssWaitingList& list = p.second;
        if (list.mWaitForBss != nullptr) {
          sem_post(list.mWaitForBss.get());
        }
      }
    }

    onRequestFinish(req);
    return MTRUE;
  }

  // Check each frame's required buffer
  std::vector<RequestPtr> vInvalidRequests;
  auto it = rvReadyRequests.begin();
  for (; it != rvReadyRequests.end();) {
    auto pRequest = *it;
    if (pRequest->getMetadata(MID_MAN_IN_HAL) == NULL) {
      vInvalidRequests.push_back(pRequest);
      it = rvReadyRequests.erase(it);
      MY_LOGW("Have no required HAL_META(%d), R/F/S/P Num: %d/%d/%d/%d",
              pRequest->getMetadata(MID_MAN_IN_HAL) == NULL,
              pRequest->getRequestNo(), pRequest->getFrameNo(),
              pRequest->getMainSensorIndex(), pRequest->isPhysicalStream());
    } else {
      it++;
    }
  }

  auto& pMainRequest = rvReadyRequests[0];
  CAM_TRACE_FMT_BEGIN("doBss req(%d)", pMainRequest->getRequestNo());

  ExifWriter writer(PIPE_CLASS_TAG);
  // set all sub requests belong to main request
  MINT32 reqId = rvReadyRequests[0]->getRequestNo();
  const RequestPtr& reqMain = rvReadyRequests[0];

  std::shared_ptr<BSScore::IBssCore> spBssCore =
      BSScore::IBssCore::createInstance();
  if (spBssCore.get() == NULL) {
    MY_LOGE("create IBssCore instance failed");
    return MFALSE;
  }

  std::vector<MUINT32> BSSOrder;

  std::vector<RequestPtr> vOrderedRequests;
  int frameNumToSkip = 0;
  spBssCore->Init(reqMain->getMainSensorIndex());

  std::vector<std::shared_ptr<BSScore::BssRequest>> myReadyRequests;
  for (int i = 0; i < rvReadyRequests.size(); i++) {
    auto pInMetaHal = rvReadyRequests[i]->getMetadata(MID_MAN_IN_HAL);
    auto pInMetaApp = rvReadyRequests[i]->getMetadata(MID_MAN_IN_APP);
    auto pInBufRszHnd = rvReadyRequests[i]->getBuffer(BID_MAN_IN_RSZ);
    IMetadata* pHalMeta = pInMetaHal ? pInMetaHal->native() : NULL;
    IMetadata* pAppMeta = pInMetaApp ? pInMetaApp->native() : NULL;
    mcam::IImageBuffer* pInBufRsz =
        pInBufRszHnd ? pInBufRszHnd->native() : NULL;
    MINT32 requestNo = rvReadyRequests[i]->getRequestNo();
    MINT32 frameNo = rvReadyRequests[i]->getFrameNo();

    std::shared_ptr<BSScore::BssRequest> bssrequest =
        std::make_shared<BSScore::BssRequest>(pHalMeta, pAppMeta, pInBufRsz,
                                              requestNo, frameNo);
    myReadyRequests.push_back(bssrequest);
  }
  ret = spBssCore->doBss(myReadyRequests, BSSOrder, frameNumToSkip);

  // Hack BSS order for AICapture bit-true
  bool isBssFrameFixed = NSCam::Utils::Properties::property_get_bool(
               "vendor.debug.camera.multiframeCap.fixbss", false);
  if (BSSOrder.size() > 0 && isBssFrameFixed) {
    MY_LOGD("Force to fix BSS order!");
    for (int i = 0; i < BSSOrder.size(); ++i) {
      BSSOrder[i] = i;
      IMetadata* pHalMeta = myReadyRequests[i]->pHalMeta;
      if (i == 0) {
        IMetadata::setEntry<MBOOL>(pHalMeta, MTK_FEATURE_BSS_ISGOLDEN, MTRUE);
      } else {
        IMetadata::setEntry<MBOOL>(pHalMeta, MTK_FEATURE_BSS_ISGOLDEN, MFALSE);
      }
    }
  }

  // write golden frame index
  if (BSSOrder.size() > 0) {
    auto& pLastRequest = rvReadyRequests.back();
    auto pOutMetaApp = pLastRequest->getMetadata(MID_MAN_OUT_APP);
    IMetadata* pOAppMeta =
        (pOutMetaApp != nullptr) ? pOutMetaApp->native() : nullptr;
    IMetadata::setEntry<MINT32>(pOAppMeta, MTK_MFNR_FEATURE_BSS_GOLDEN_INDEX,
                                BSSOrder[0]);
  }

  auto pMetaApp = rvReadyRequests[0]->getMetadata(MID_MAN_IN_APP);
  IMetadata* pAppMeta = pMetaApp->native();
  MINT32 zipwithbss = 0;
#ifdef SUPPORT_BSS
  auto bssProvider = BSSCore::IBssProvider::createInstance();
  if (bssProvider != nullptr) {
    if (bssProvider->queryBssFlow(pAppMeta) == BSSCore::BssFlow_Isp_Hidl_Left) {
      zipwithbss = 1;
    }
  } else {
    MY_LOGE("Creating bssProvider failed.");
  }
#endif
  if (zipwithbss) {
    for (size_t i = 0; i < rvReadyRequests.size(); i++) {
      RequestPtr& pRequest = rvReadyRequests[i];
      MY_LOGD("dispatch BSS request directly due to doBss left R/F/S:%d/%d/%d",
              pRequest->getRequestNo(), pRequest->getFrameNo(),
              pRequest->getMainSensorIndex());
      pRequest->deleteParameter(PID_BSS_REQ_STATE);
      onRequestFinish(rvReadyRequests[i]);
    }
    return ret;
  }

  if (mEnableBSSOrdering == 0 || !ret) {
    BSSOrder.clear();
    for (size_t i = 0; i < rvReadyRequests.size(); i++)
      BSSOrder.push_back(i);
    MY_LOGD("Disable reorder due to BSSOrdering(%d), doBss(%d)",
            mEnableBSSOrdering, ret);
  }

  // save re-ordered requestes vOrderedRequests
  for (size_t i = 0; i < rvReadyRequests.size(); i++) {
    vOrderedRequests.push_back(rvReadyRequests[BSSOrder[i]]);
    rvReadyRequests[BSSOrder[i]]->addParameter(PID_BSS_ORDER, i);
    MY_LOGD3("BSSOrder: %d", BSSOrder[i]);
  }

  mBssOrdered.clear();
  for (size_t i = 0; i < BSSOrder.size(); i++) {
    bool isNeeded = (i < (BSSOrder.size() - frameNumToSkip));
    mBssOrdered.emplace_back(std::make_pair(BSSOrder[i], isNeeded));
  }

  const std::map<MINT32, MINT32>& data = spBssCore->getExifDataMap();
  MY_LOGD3("Exif data size: %zu", data.size());
  for (auto it = data.begin(); it != data.end(); it++) {
    writer.sendData(reqId, it->first, it->second);
  }
  writer.makeExifFromCollectedData(reqMain);

  // Ignore the invalid request to BSS algo, and treat them as dropped frames
  if (vInvalidRequests.size() > 0) {
    rvReadyRequests.insert(std::end(rvReadyRequests),
                           std::begin(vInvalidRequests),
                           std::end(vInvalidRequests));
    vOrderedRequests.insert(std::end(vOrderedRequests),
                            std::begin(vInvalidRequests),
                            std::end(vInvalidRequests));
    frameNumToSkip += vInvalidRequests.size();
  }
  for (auto errReq : vInvalidRequests) {
    mBssOrdered.emplace_back(
        std::make_pair(errReq->getPipelineFrameIndex(), false));
  }

  if (mDebugDrop > 0)
    frameNumToSkip = mDebugDrop;

  reorder(rvReadyRequests, vOrderedRequests, frameNumToSkip);
  CAM_TRACE_FMT_END();

  return ret;
}

// /*******************************************************************************
//  *
//  ********************************************************************************/

MVOID RootNode::syncGoldenFrameMeta(std::vector<RequestPtr>& rvOrderedRequests,
                                    size_t i4SkipFrmCnt,
                                    MetadataID_T metaId) {
  if (rvOrderedRequests.empty() || i4SkipFrmCnt >= rvOrderedRequests.size()) {
    MY_LOGE("%s: Cannot update metadata due to no avaliable request, metaId:%d",
            __FUNCTION__, metaId);
    return;
  }
  std::shared_ptr<MetadataHandle> pInMetaHal =
      rvOrderedRequests[0]->getMetadata(metaId);
  if (pInMetaHal == NULL) {
    MY_LOGD("%s: no neet to update, cannot get the halMetaHandle, metaId:%d",
            __FUNCTION__, metaId);
    return;
  }

  IMetadata* pHalMeta = pInMetaHal->native();
  if (pHalMeta == NULL) {
    MY_LOGD("%s: no neet to update, cannot get the halMetaPtr, metaId:%d",
            __FUNCTION__, metaId);
    return;
  }

  // Fix LSC
  {
    MUINT8 fixLsc = 0;
    if (MY_UNLIKELY(!IMetadata::getEntry<MUINT8>(
            pHalMeta, MTK_FEATURE_BSS_FIXED_LSC_TBL_DATA, fixLsc))) {
      MY_LOGD("%s: cannot get MTK_FEATURE_BSS_FIXED_LSC_TBL_DATA, metaId:%d",
              __FUNCTION__, metaId);
    }
    if (fixLsc) {
      MY_LOGD3(
          "%s: Fixed LSC due to MTK_FEATURE_BSS_FIXED_LSC_TBL_DATA is set, "
          "metaId:%d",
          __FUNCTION__, metaId);
      auto pBestMetaHal = rvOrderedRequests[0]->getMetadata(metaId);
      IMetadata* pBestHalMeta = pBestMetaHal->native();
      IMetadata::Memory prLscData;
      if (MY_LIKELY(IMetadata::getEntry<IMetadata::Memory>(
              pBestHalMeta, MTK_LSC_TBL_DATA, prLscData))) {
        for (size_t i = 1; i < rvOrderedRequests.size(); i++) {
          auto pInRefMetaHal = rvOrderedRequests[i]->getMetadata(metaId);
          IMetadata* pRefHalMeta = pInRefMetaHal->native();
          IMetadata::setEntry<IMetadata::Memory>(pRefHalMeta, MTK_LSC_TBL_DATA,
                                                 prLscData);
        }
      } else {
        MY_LOGW("%s: cannot get MTK_LSC_TBL_DATA at idx, metaId:%d",
                __FUNCTION__, metaId);
      }
    }
  }
  // metadata keep in first
  {
    MUINT8 keepIsp = -1;
    if (MY_UNLIKELY(!IMetadata::getEntry<MUINT8>(
            pHalMeta, MTK_ISP_P2_TUNING_UPDATE_MODE, keepIsp))) {
      MY_LOGD("%s: cannot get MTK_ISP_P2_TUNING_UPDATE_MODE, metaId:%d",
              __FUNCTION__, metaId);
    } else {
      MY_LOGD3(
          "%s: Update keepIsp due to MTK_ISP_P2_TUNING_UPDATE_MODE is set, "
          "metaId:%d",
          __FUNCTION__, metaId);
      for (size_t i = 0; i < rvOrderedRequests.size(); i++) {
        auto pInRefMetaHal = rvOrderedRequests[i]->getMetadata(metaId);
        IMetadata* pRefHalMeta = pInRefMetaHal->native();
        IMetadata::setEntry<MUINT8>(pRefHalMeta, MTK_ISP_P2_TUNING_UPDATE_MODE,
                                    i ? 2 : 0);
      }
    }
  }
  // metadata keep in last
  {
    MUINT8 focusPause = -1;
    if (MY_UNLIKELY(!IMetadata::getEntry<MUINT8>(pHalMeta, MTK_FOCUS_PAUSE,
                                                 focusPause))) {
      MY_LOGD("%s: cannot get MTK_FOCUS_PAUSE, metaId:%d", __FUNCTION__,
              metaId);
    } else {
      MY_LOGD3("%s: Update focusPause due to MTK_FOCUS_PAUSE is set, metaId:%d",
               __FUNCTION__, metaId);
      size_t resumeIdx = rvOrderedRequests.size() - i4SkipFrmCnt -
                         1;  // i4SkipFrmCnt < rvOrderedRequests.size()
      for (size_t i = 0; i < rvOrderedRequests.size(); i++) {
        auto pInRefMetaHal = rvOrderedRequests[i]->getMetadata(metaId);
        IMetadata* pRefHalMeta = pInRefMetaHal->native();
        IMetadata::setEntry<MUINT8>(pRefHalMeta, MTK_FOCUS_PAUSE,
                                    (i < resumeIdx) ? 0 : 1);
      }
    }
  }
}

MVOID RootNode::updateInOrderMetadata(RequestPtr pGoldenRequest,
                                      RequestPtr pFirstPipelineRequest) {
  if (pGoldenRequest == pFirstPipelineRequest)
    return;
  std::shared_ptr<MetadataHandle> pInMetaHalGolden =
      pGoldenRequest->getMetadata(MID_MAN_IN_HAL);
  std::shared_ptr<MetadataHandle> pInMetaHalFirst =
      pFirstPipelineRequest->getMetadata(MID_MAN_IN_HAL);

  MUINT8 dceControl_golden = MTK_FEATURE_CAP_PIPE_DCE_DEFAULT_APPLY;
  MUINT8 dceControl_first = MTK_FEATURE_CAP_PIPE_DCE_DEFAULT_APPLY;

  MBOOL bRet = tryGetMetadata<MUINT8>(pInMetaHalGolden->native(),
                                      MTK_FEATURE_CAP_PIPE_DCE_CONTROL,
                                      dceControl_golden);
  bRet |= tryGetMetadata<MUINT8>(pInMetaHalFirst->native(),
                                 MTK_FEATURE_CAP_PIPE_DCE_CONTROL,
                                 dceControl_first);

  // switch the need-in-order value
  if (bRet) {
    IMetadata::setEntry<MUINT8>(pInMetaHalGolden->native(),
                                MTK_FEATURE_CAP_PIPE_DCE_CONTROL,
                                dceControl_first);
    IMetadata::setEntry<MUINT8>(pInMetaHalFirst->native(),
                                MTK_FEATURE_CAP_PIPE_DCE_CONTROL,
                                dceControl_golden);
  }
}

#endif  // SUPPORT_BSS

// /*******************************************************************************
//  *
//  ********************************************************************************/
MVOID RootNode::reorder(std::vector<RequestPtr>& rvRequests,
                        std::vector<RequestPtr>& rvOrderedRequests,
                        size_t skipCount) {
  FUNCTION_SCOPE;
  MY_LOGD("skip count=%zu", skipCount);
  if (rvRequests.size() != rvOrderedRequests.size()) {
    MY_LOGE("input(%zu) != result(%zu)", rvRequests.size(),
            rvOrderedRequests.size());
    return;
  }
  size_t frameCount = rvOrderedRequests.size();
  MY_LOGD("input size (%zu), result size (%zu)", rvRequests.size(),
          rvOrderedRequests.size());

  if (skipCount >= frameCount) {
    skipCount = frameCount - 1;
  }

  int goldenIdx = rvOrderedRequests[0]->getPipelineFrameIndex();
  MY_LOGI("BSS: skip frame count: %zu, golden:%d", skipCount, goldenIdx);

#ifdef SUPPORT_BSS
  syncGoldenFrameMeta(rvOrderedRequests, skipCount, MID_MAN_IN_HAL);
  syncGoldenFrameMeta(rvOrderedRequests, skipCount, MID_SUB_IN_HAL);
  updateInOrderMetadata(rvOrderedRequests[0], rvRequests[0]);
#endif

  // Switch input buffers with each other. To keep the first request's data path
  // Bind the life cycle of the request with bss input buffers to main request
  if (rvOrderedRequests[0] != rvRequests[0]) {
    MY_LOGD_IF(mLogLevel, "Set cross   %d   %d", rvRequests[0]->getFrameNo(),
               rvOrderedRequests[0]->getFrameNo());
    rvRequests[0]->setCrossRequest(rvOrderedRequests[0]);
    rvOrderedRequests[0]->setCrossRequest(rvRequests[0]);
  }

#ifdef SUPPORT_BSS
// write BSS-related EXIF
// ExifWriter writer(PIPE_CLASS_TAG);
// writer.makeExifFromCollectedData(rvRequests[0]);
#endif

  vector<int> bssForceOrder;
  if (mDebugLoadIn == 1) {
#ifdef SUPPORT_BSS
    for (size_t i = 0; i < rvRequests.size(); i++) {
      bssForceOrder.push_back(i);
    }
#endif
  }

  const RequestPtr& rpPrimaryRequest = rvRequests[0];

  MBOOL bDropToOne = (frameCount - skipCount) < 2 ? MTRUE : MFALSE;

  std::vector<RequestPtr> vDispatchRequest;
  for (size_t i = 0; i < rvOrderedRequests.size(); i++) {
    const RequestPtr& rpOrderedRequest = rvOrderedRequests[i];
    RequestPtr pDispatchRequest;
    if (i == 0)
      pDispatchRequest = rpPrimaryRequest;
    else if (rpOrderedRequest == rpPrimaryRequest)
      pDispatchRequest = rvOrderedRequests[0];
    else
      pDispatchRequest = rpOrderedRequest;

    auto pInMetaHalHnd = pDispatchRequest->getMetadata(MID_MAN_IN_HAL);
    IMetadata* pInMetaHal = pInMetaHalHnd->native();

    pDispatchRequest->addParameter(PID_DROPPED_COUNT, skipCount);
    if (i + skipCount >= frameCount)
      pDispatchRequest->addParameter(PID_DROPPED_FRAME, 1);

    if (mDebugLoadIn == 1 && bssForceOrder.size() > i) {
      pDispatchRequest->addParameter(PID_FRAME_INDEX_FORCE_BSS,
                                     bssForceOrder[i]);
      trySetMetadata<MINT32>(pInMetaHal, MTK_HAL_REQUEST_INDEX_BSS,
                             bssForceOrder[i]);
    }

    if (bDropToOne) {
      removeFeatureFromMeta(pDispatchRequest, MID_MAN_IN_HAL,
                            NSCam::NSPipelinePlugin::MTK_FEATURE_MFNR);
      removeFeatureFromMeta(pDispatchRequest, MID_SUB_IN_HAL,
                            NSCam::NSPipelinePlugin::MTK_FEATURE_MFNR);

      auto pInMetaAppHnd = pDispatchRequest->getMetadata(MID_MAN_IN_APP);
      if (pInMetaAppHnd == NULL) {
        MY_LOGD("no neet to update, cannot get the InMetaAppHnd, metaId:%d",
                MID_MAN_IN_APP);
      } else {
        IMetadata* pInMetaApp = pInMetaAppHnd->native();
        if (pInMetaApp == NULL) {
          MY_LOGD("no neet to update, cannot get the InMetaApp, metaId:%d",
                  MID_MAN_IN_APP);
        } else {
          trySetMetadata<MINT32>(pInMetaApp, MTK_CONTROL_CAPTURE_SINGLE_YUV_NR,
                                 1);
          MY_LOGD("set enable single yuv NR to 1 due to drop to 1");
        }
      }
      pDispatchRequest->removeFeature(FID_MFNR);
    }

    if (pDispatchRequest->hasDelayInference()) {
      pDispatchRequest->startInference();
    }
    vDispatchRequest.push_back(pDispatchRequest);
  }

  // early callback golden frame index
  auto& pBestRequest = rvOrderedRequests[0];
  auto pOutMetaApp = rvRequests[0]->getMetadata(MID_MAN_OUT_APP);
  IMetadata* pOAppMeta =
      (pOutMetaApp != nullptr) ? pOutMetaApp->native() : nullptr;
  IMetadata::setEntry<MINT32>(pOAppMeta, MTK_MFNR_FEATURE_BSS_GOLDEN_INDEX,
                              goldenIdx);
  rvRequests[0]->mpCallback->onMetaResultAvailable(rvRequests[0], pOAppMeta);

  for (size_t i = 0; i < vDispatchRequest.size(); i++) {
    RequestPtr& pRequest = vDispatchRequest[i];

    MY_LOGD_IF(mLogLevel,
               "dispatch BSS-reorder request: order:%zu R/F/S/P:%d/%d/%d/%d "
               "isCross:%d",
               i, pRequest->getRequestNo(), pRequest->getFrameNo(),
               pRequest->getMainSensorIndex(), pRequest->isPhysicalStream(),
               pRequest->isCross());
    onRequestFinish(vDispatchRequest[i]);
  }
  std::lock_guard<std::mutex> _l(mBssMapLock);
  for (const auto& p : mBssWaitingMap) {
    const BssWaitingList& list = p.second;
    if (list.mWaitForBss != nullptr)
      sem_post(list.mWaitForBss.get());
  }
}

MVOID RootNode::processWaitingRequests(Key key) {
  int sensorId = key.first;
  const char* streamType = key.second ? "Physical" : "Logical";
  auto it = mBssWaitingMap.find(key);
  if (it == mBssWaitingMap.end()) {
    MY_LOGW("Key is not found in waitingMap");
    return;
  }
  BssWaitingList& waitingList = it->second;
  if (waitingList.mPendingRequests.empty()) {
    MY_LOGW("Pending request is empty");
    return;
  }
  if (waitingList.mWaitForBss != nullptr) {
    MY_LOGD("%s sensorId(%d) wait BSS done", streamType, sensorId);
    sem_wait(waitingList.mWaitForBss.get());
    sem_destroy(waitingList.mWaitForBss.get());
    waitingList.mWaitForBss = nullptr;
  }

  int goldenIdx = 0;
  if (mBssOrdered.size() > 0)
    goldenIdx = mBssOrdered[0].first;
  std::vector<RequestPtr>& rvReadyRequests = waitingList.mPendingRequests;
  RequestPtr mainRequest = rvReadyRequests.at(0);
  RequestPtr goldenRequest = rvReadyRequests.at(goldenIdx);
  MY_LOGD("%s sensorId %d get golden index/frame: %d/%d", streamType, sensorId,
          goldenIdx, goldenRequest->getFrameNo());
  if (rvReadyRequests.size() <= goldenIdx) {
    MY_LOGW("%s sensorId(%d) request cannot get golden frame index %d, "
            "req nums %zu",
            streamType, sensorId, goldenIdx, rvReadyRequests.size());
    goldenRequest = mainRequest;
  }  // run reorder flow if also need bss
  if (mainRequest->isUnderBSS()) {
    std::vector<RequestPtr> rvOrderedRequests;
    int skipCount = 0;
    for (size_t i = 0; i < mBssOrdered.size(); i++) {
      this->incExtThreadDependency();
      rvOrderedRequests.push_back(rvReadyRequests[mBssOrdered[i].first]);
      rvReadyRequests[mBssOrdered[i].first]->addParameter(PID_BSS_ORDER, i);
      MY_LOGD("%s sensorId %d BSSOrder: %d", streamType, sensorId,
              mBssOrdered[i].first);
      if (mBssOrdered[i].second == false)
        skipCount++;
    }
    // handle drop to one case
    if (rvReadyRequests.size() > mBssOrdered.size()) {
      for (size_t i = 0; i < rvReadyRequests.size(); i++) {
        bool inList = false;
        for (size_t j = 0; j < rvOrderedRequests.size(); j++) {
          if (rvReadyRequests[i]->getPipelineFrameIndex() ==
              rvOrderedRequests[j]->getPipelineFrameIndex()) {
            inList = true;
            continue;
          }
        }
        if (!inList) {
          this->incExtThreadDependency();
          rvOrderedRequests.push_back(rvReadyRequests[i]);
          skipCount++;
        }
      }
    }
    reorder(rvReadyRequests, rvOrderedRequests, skipCount);
  } else {
    if (mainRequest != goldenRequest) {  // only need golden frame
      // Append Hal metadata
      auto mainHalMetaHandle = mainRequest->getMetadata(MID_MAN_IN_HAL);
      auto goldenHalMetaHandle = goldenRequest->getMetadata(MID_MAN_IN_HAL);
      if (mainHalMetaHandle != NULL && goldenHalMetaHandle != NULL) {
        IMetadata* pMainHalMeta = mainHalMetaHandle->native();
        IMetadata* pGoldenHalMeta = goldenHalMetaHandle->native();
        (*pGoldenHalMeta) = (*pMainHalMeta) + (*pGoldenHalMeta);
      }
      MY_LOGD("Set cross %d %d", mainRequest->getFrameNo(),
              goldenRequest->getFrameNo());
      mainRequest->setCrossRequest(goldenRequest);
      goldenRequest->setCrossRequest(mainRequest);
    }

    for (auto req : rvReadyRequests) {
      if (req->hasDelayInference())
        req->startInference();
      dispatch(req);
    }
  }

  waitingList.mPendingRequests.clear();
}

}  // namespace NSCapture
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam
