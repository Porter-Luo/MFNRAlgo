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
 * MediaTek Inc. (C) 2020. All rights reserved.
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

#define LOG_TAG "MtkCam/P1NodeImp"

#include "./include/FrameState.h"

#include <memory>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include "../MyUtils.h"
#include "./include/Frame.h"
#include "./include/InFlightFrameManager.h"
#include "./include/P1Common.h"
#include "./include/P1ImageStreamInfo.h"
#include "./include/P1NodeImp.h"
#include "mtkcam-core/pipeline/utils/P1/P1NddUtils.h"
#include "mtkcam-halif/utils/sys/1.x/sensor_data.h"
#include "mtkcam-interfaces/feature/zoomoverride/ZoomOverrideMeta.h"

namespace NSCam {
namespace v3 {
namespace pipeline {
namespace NSP1Node {

int32_t S_Queue::execute(Frame& frame) const {
  auto sp1_helper = frame.mwp1_helper.lock();
  if (unlikely(sp1_helper == nullptr)) {
    MY_LOGE("p1_helper is expired!");
    return -EINVAL;
  }
  int32_t ret = 0;
  if (frame.mOptPreqCnt.second) {
    portSelect(frame);
    frame.setState(&instance<S_PreQueue>);
  } else if (frame.mIsReprocessed) {
    switch (frame.mvSubFrm[0]->getReqType()) {
      case REQ_TYPE::TYPE_OPAQUE_IN:
        procOpaqueReprocessing(frame);
        break;
      case REQ_TYPE::TYPE_YUV_IN:
        procYuvReprocessing(frame);
        break;
      case REQ_TYPE::TYPE_ZSL:
        procZslReprocessing(frame);
        break;
      default:
        break;
    }
    frame.setState(&instance<S_Deliver>);
  } else if (frame.mSensorStatus != MTK_P1_SENSOR_STATUS_NONE) {
    switch (frame.mSensorStatus) {
      case MTK_P1_SENSOR_STATUS_HW_STANDBY:
      case MTK_P1_SENSOR_STATUS_HW_STANDBY_KICK:
        if (unlikely(frame.mpFrameJob == nullptr)) {
            MY_LOGE("mpFrameJob is null");
            return -EINVAL;
        }
        if (frame.mSensorStatus == MTK_P1_SENSOR_STATUS_HW_STANDBY &&
            !sp1_helper->mSuspendKick &&
            sp1_helper->mStoreState.load(std::memory_order_acquire) ==
            STORE_STATE::DISABLE) {
          MY_LOGD("suspend with no kick");
          prepareTryEnQ(frame.mpFrameJob, frame.mvSubFrm);
          ret = sp1_helper->hardwareOps_try_enque(frame.mpFrameJob, frame);
        } else {
          sp1_helper->notifyDrop(frame);
        }
        if (sp1_helper->hardwareOps_suspend(frame.mpFrame->getFrameNo()))
          MY_LOGA("hardwareOps_suspend fail");
        frame.mbIsDropFrame = true;
        frame.mbNeedNotifyFrame = true;
        break;
      case MTK_P1_SENSOR_STATUS_STREAMING:
        if (sp1_helper->hardwareOps_resume(frame) != 0)
          MY_LOGA("hardwareOps_resume fail!");
        frame.mOptPreqCnt.first = 1;
        frame.mOptPreqCnt.second = true;
        frame.setState(&instance<S_PreQueue>);
        frame.mbNeedNotifyFrame = true;
        {
          std::lock_guard<std::mutex> l(sp1_helper->mNotifyResumeLock);
          sp1_helper->mReadyNotifyResume = false;
        }
        break;
    }
  } else if (frame.mStreamingMode != MTK_MULTICAM_SENSOR_STREAMING_KEEP) {
    switch (frame.mStreamingMode) {
      // Raw Switch flow.
      // MTK_MULTICAM_SENSOR_STREAMING_OFF: raw switch off, need drop.
      // MTK_MULTICAM_SENSOR_STREAMING_ON: raw switch on, need resume.
      case MTK_MULTICAM_SENSOR_STREAMING_OFF:
      case MTK_MULTICAM_SENSOR_STREAMING_OFF_ABORT:
        if (unlikely(frame.mpFrameJob == nullptr)) {
          MY_LOGE("mpFrameJob is null");
          return -EINVAL;
        }
        // In suspend mode to raw switch off, need to resume
        // first without sensor stream on.
        if (frame.mStreamingMode == MTK_MULTICAM_SENSOR_STREAMING_OFF_ABORT ||
            sp1_helper->mSuspendKick) {
          sp1_helper->notifyDrop(frame);
          if (sp1_helper->hardwareOps_suspend(frame.mpFrame->getFrameNo(),
                                              true) != 0)
            MY_LOGA("hardwareOps_suspend fail");
        }
        if (sp1_helper->getLaunchState() == LAUNCH_STATE::ACTIVE_DRV_SUSPEND) {
          if (sp1_helper->hardwareOps_resume(frame, true) != 0)
            MY_LOGA("hardwareOps_resume fail!");
          frame.mOptPreqCnt.first = 1;
          frame.mOptPreqCnt.second = true;
          frame.setState(&instance<S_PreQueue>);
        } else {
          prepareTryEnQ(frame.mpFrameJob, frame.mvSubFrm);
          ret = sp1_helper->hardwareOps_try_enque(frame.mpFrameJob, frame);
          if (ret == 0) {
            frame.setState(&instance<S_Enque>);
          }
        }
        frame.mbIsDropFrame = true;
        frame.mbNeedNotifyFrame = true;
        {
          std::lock_guard<std::mutex> l(sp1_helper->mSwitchLock);
          sp1_helper->mReadySwitch = false;
        }
        break;
      case MTK_MULTICAM_SENSOR_STREAMING_ON:
        if (sp1_helper->hardwareOps_resume(frame) != 0)
          MY_LOGA("hardwareOps_resume fail!");
        frame.mOptPreqCnt.first = 1;
        frame.mOptPreqCnt.second = true;
        frame.setState(&instance<S_PreQueue>);
        frame.mbNeedNotifyFrame = true;
        {
          std::lock_guard<std::mutex> l(sp1_helper->mNotifyResumeLock);
          sp1_helper->mReadyNotifyResume = false;
        }
        break;
    }
  } else if (frame.mbIsStored) {
    frame.setState(&instance<S_Store>);
  } else {  // normal
    if (unlikely(frame.mpFrameJob == nullptr)) {
      MY_LOGE("mpFrameJob is null");
      return -EINVAL;
    }
    if (sp1_helper->mStoreState.load(std::memory_order_acquire) !=
          STORE_STATE::DISABLE) {
      auto& inFlightMgr = sp1_helper->mInFlightMgr;
      {
        std::lock_guard<std::mutex> l(sp1_helper->mReadyLock);
        if (auto spFrame = inFlightMgr->getFrame(ACTION::READY)) {
          P1_PERFRAME_LOGD(sp1_helper->mLogLevel, "[Cam::%d] Drop f:%d",
                          sp1_helper->getOpenId(), spFrame->Id());
          spFrame->switchToDrop(true);
          sp1_helper->notifyDrop(*spFrame);
        }
      }
      if (sp1_helper->mStoreState.load(std::memory_order_acquire) ==
           STORE_STATE::ENABLE_LOW_FPS) {
        MY_LOGD("Cam::%d switch off low framerate mode, F:%d R:%d",
                sp1_helper->getOpenId(), frame.mpFrame->getFrameNo(),
                frame.mpFrame->getRequestNo());
        if (sp1_helper->hardwareOps_suspend(frame.mpFrame->getFrameNo()) != 0)
          MY_LOGE("hardwareOps_suspend fail!");
        if (sp1_helper->hardwareOps_resume(frame) != 0)
          MY_LOGE("hardwareOps_resume fail!");
        frame.mOptPreqCnt.first = 1;
        frame.mOptPreqCnt.second = true;
        frame.setState(&instance<S_PreQueue>);
        frame.mbNeedNotifyFrame = true;
        {
          std::lock_guard<std::mutex> l(sp1_helper->mNotifyResumeLock);
          sp1_helper->mReadyNotifyResume = false;
        }
        return 0;
      } else if (sp1_helper->mStoreState.load(std::memory_order_acquire) ==
                    STORE_STATE::ENABLE_PREQUE) {
        sp1_helper->mStoreState.store(STORE_STATE::DISABLE,
          std::memory_order_release);
        MY_LOGD("Cam::%d switch off store mode, F:%d R:%d",
                    sp1_helper->getOpenId(), frame.mpFrame->getFrameNo(),
                    frame.mpFrame->getRequestNo());
        frame.mIsLowLatency = false;
      }
    }
    prepareTryEnQ(frame.mpFrameJob, frame.mvSubFrm);
    portSelect(frame);
    auto seamlessAbandon = frame.mpFrameJob->mbAbandonMode;
    if (seamlessAbandon) {
      frame.acquireBuffer();
    }
    ret = sp1_helper->hardwareOps_try_enque(frame.mpFrameJob, frame);
    if (ret == 0) {
      // sucess
      if (seamlessAbandon) {
        frame.setState(&instance<S_Deque>);
      } else {
        frame.setState(&instance<S_Enque>);
      }
    } else {
      // failed
      /*            std::shared_ptr<S_Flush> st =
         make_shared<S_Flush>(frame); S_Flush::Param params { .config =
         mConfig, .vAppframe = std::move(mvframe), .p1_helper = mwp1_helper,
                      .vSubFrame = std::move(mvSubFrm)
                  };
                  st->config(params);
                  auto ctrl = frame.lock();
                  ctrl->setState(st);
                  ret = ctrl->execute();
      */
    }
  }
  return ret;
}
// generate subframe and frameInfo
int32_t S_Queue::prepare(Frame& frame) const {
  FUNCTION_TRACE_S_LV_BEGIN(frame.mbTraceDebug, "P1-S_Queue::prepare");
  if (frame.mIsReprocessed) {
    frame.setStatus(Frame::STATUS::DONE);
  } else if (frame.mOptPreqCnt.second) {
    frame.setStatus(Frame::STATUS::PREQ);
  } else {
    frame.setStatus(Frame::STATUS::INIT);
  }
  FUNCTION_TRACE_S_LV_END();
  return 0;
}

int32_t S_Queue::prepareTryEnQ(std::shared_ptr<FrameJob>& job,
                               std::vector<std::shared_ptr<SubFrame>>& vframe) {
  job->mvFrameSet.reserve(vframe.size());
  job->mpJobInfo.reserve(vframe.size());
  for (auto& pSubFrame : vframe) {
    job->mvFrameSet.push_back(pSubFrame->getFrameNo());
    job->mpJobInfo.push_back(pSubFrame->getFrameInfo());
  }
  return 0;
}

int32_t S_Queue::procOpaqueReprocessing(Frame& frame) const {
  P1_S_D();
  for (size_t i = 0; i < frame.mvSubFrm.size(); i++) {
    // acquire image streamBuffer first
    if (frame.mvSubFrm[i]->acquireImageBufferFromFrameInfo() != 0) {
      MY_LOGE("acquireImageBufferFromFrameInfo failed!");
      return -EINVAL;
    }
    auto frameInfo = frame.mvSubFrm[i]->getFrameInfo();
    auto stream = frameInfo->getStreamInfo(STREAM_IMG::IN_OPAQUE);
    auto setting = stream[0].getImgSetting(i);  // Assume there is one opaq in
    auto buf = setting.buf;
    IMetadata appMeta;
    IMetadata halMeta;
    std::shared_ptr<mcam::IImageBufferHeap> pHeap = buf->getImageBufferHeap();
    IMetadata appMetaTagIndex;
    if (0 ==
        OpaqueReprocUtil::getAppMetadataFromHeap(pHeap, &appMetaTagIndex)) {
      // get the input of app metadata
      IMetadata* metaInApp =
          frameInfo->getMetaPtr(STREAM_META::IN_APP);
      // get p1node's tags from opaque buffer
      IMetadata::IEntry entryTagIndex =
          appMetaTagIndex.entryFor(MTK_P1NODE_METADATA_TAG_INDEX);
      for (MUINT i = 0; i < entryTagIndex.count(); i++) {
        MUINT32 tag = entryTagIndex.itemAt(
            i, Type2Type<MINT32>());  // get Tag from entryTagIndex
        // update entry from metaInApp to appMeta
        if (metaInApp != nullptr) {
          IMetadata::IEntry entryInApp = metaInApp->entryFor(tag);
          appMeta.update(tag, entryInApp);
        }
      }
      // Workaround: do not return the duplicated key for YUV reprocessing
      appMeta.remove(MTK_JPEG_THUMBNAIL_SIZE);
      appMeta.remove(MTK_JPEG_ORIENTATION);
      IMetadata* outApp =
          frameInfo->getMetaPtr(STREAM_META::OUT_APP);
      if (outApp != nullptr)
        *outApp = appMeta;
    } else {
      MY_LOGW("Can not get app meta from in-opaque buffer");
    }
    if (0 == OpaqueReprocUtil::getHalMetadataFromHeap(pHeap, &halMeta)) {
      IMetadata::IEntry entry(MTK_HAL_REQUEST_REQUIRE_EXIF);
      entry.push_back(1, Type2Type<MUINT8>());
      halMeta.update(entry.tag(), entry);
      IMetadata* outHal =
          frameInfo->getMetaPtr(STREAM_META::OUT_HAL);
      if (outHal != nullptr)
        *outHal = halMeta;
    } else {
      MY_LOGW("Can not get hal meta from in-opaque buffer");
    }
  }
  frame.mIsStreamAcquired = MTRUE;
  return 0;
}

int32_t S_Queue::procYuvReprocessing(Frame& frame) const {
  P1_S_D();
  auto sp1_helper = frame.mwp1_helper.lock();
  if (unlikely(sp1_helper == nullptr)) {
    MY_LOGE("P1NodeImp instance is expired!");
    return -EINVAL;
  }
  if (unlikely(frame.mpFrameJob == nullptr)) {
    MY_LOGE("mpFrameJob is nullptr");
    return -EINVAL;
  }
  for (size_t i = 0; i < frame.mvSubFrm.size(); i++) {
    auto info = frame.mvSubFrm[i]->getFrameInfo();
    IMetadata* inApp =
        info->getMetaPtr(STREAM_META::IN_APP);
    IMetadata* outApp =
        info->getMetaPtr(STREAM_META::OUT_APP);
    IMetadata* inHal =
        info->getMetaPtr(STREAM_META::IN_HAL);
    IMetadata* outHal =
        info->getMetaPtr(STREAM_META::OUT_HAL);
    std::pair<MINT64, bool> timestamp = {0, false};
    std::pair<MFLOAT, bool> aperture = {0.0f, false};
    std::pair<MFLOAT, bool> focallength = {0.0f, false};
    std::pair<MINT64, bool> exposure = {0, false};
    std::pair<MINT32, bool> iso = {0, false};
    std::pair<MINT32, bool> iso_boost = {0, false};
    std::pair<MINT64, bool> duration = {0, false};
    std::pair<MUINT8, bool> edge = {MTK_EDGE_MODE_OFF, false};
    std::pair<MUINT8, bool> noise = {MTK_NOISE_REDUCTION_MODE_OFF, false};
    std::pair<MUINT8, bool> capture_intent = {0, false};
    std::pair<MFLOAT, bool> factor = {1.0f, false};

    if (unlikely(inApp == nullptr)) {
      MY_LOGE("inApp is nullptr");
      return -EINVAL;
    }

    inApp->burstRead([&](const IMetadata::BurstEntry& entry) {
      if (entry.readEntry<MINT64>(
            MTK_SENSOR_TIMESTAMP, std::get<0>(timestamp))) {
        MY_LOGI("cannot find timestamp from in-app");
      } else {
        std::get<1>(timestamp) = true;
        MY_LOGD("timestamp from in-app %" PRId64, std::get<0>(timestamp));
      }
      if (entry.readEntry<MFLOAT>(MTK_LENS_APERTURE, std::get<0>(aperture))) {
        MY_LOGI("cannot find aperture from in-app");
      } else {
        std::get<1>(aperture) = true;
        MY_LOGD("aperture from in-app %f", std::get<0>(aperture));
      }
      if (entry.readEntry<MFLOAT>(
            MTK_LENS_FOCAL_LENGTH, std::get<0>(focallength))) {
        MY_LOGI("cannot find focallength from in-app");
      } else {
        std::get<1>(focallength) = true;
        MY_LOGD("focallength from in-app %f", std::get<0>(focallength));
      }
      if (entry.readEntry<MINT64>(
            MTK_SENSOR_EXPOSURE_TIME, std::get<0>(exposure))) {
        MY_LOGI("cannot find exposure from in-app");
      } else {
        std::get<1>(exposure) = true;
        MY_LOGD("exposure from in-app %" PRId64, std::get<0>(exposure));
      }
      if (entry.readEntry<MINT32>(MTK_SENSOR_SENSITIVITY, std::get<0>(iso))) {
        MY_LOGI("cannot find iso from in-app");
      } else {
        std::get<1>(iso) = true;
        MY_LOGD("iso from in-app %" PRId32, std::get<0>(iso));
      }
      if (entry.readEntry<MINT32>(MTK_CONTROL_POST_RAW_SENSITIVITY_BOOST,
                                  std::get<0>(iso_boost))) {
        MY_LOGI("cannot find iso boost from in-app");
      } else {
        std::get<1>(iso_boost) = true;
        MY_LOGD("iso boost from in-app %" PRId32, std::get<0>(iso_boost));
      }
      if (entry.readEntry<MINT64>(
            MTK_SENSOR_FRAME_DURATION, std::get<0>(duration))) {
        MY_LOGI("cannot find duration from in-app");
      } else {
        std::get<1>(duration) = true;
        MY_LOGD("duration from in-app %" PRId64, std::get<0>(duration));
      }
      if (entry.readEntry<MUINT8>(MTK_EDGE_MODE, std::get<0>(edge))) {
        MY_LOGI("cannot find MTK_EDGE_MODE from in-app");
      } else {
        std::get<1>(edge) = true;
        MY_LOGD("MTK_EDGE_MODE from in-app %d", std::get<0>(edge));
      }
      if (entry.readEntry<MUINT8>(
            MTK_NOISE_REDUCTION_MODE, std::get<0>(noise))) {
        MY_LOGI("cannot find MTK_NOISE_REDUCTION_MODE from in-app");
      } else {
        std::get<1>(noise) = true;
        MY_LOGD("MTK_NOISE_REDUCTION_MODE from in-app %d", std::get<0>(noise));
      }
      if (entry.readEntry<MFLOAT>(MTK_REPROCESS_EFFECTIVE_EXPOSURE_FACTOR,
                                  std::get<0>(factor))) {
        MY_LOGI(
            "cannot find MTK_REPROCESS_EFFECTIVE_EXPOSURE_FACTOR from in-app");
      } else {
        std::get<1>(factor) = true;
        MY_LOGD("MTK_REPROCESS_EFFECTIVE_EXPOSURE_FACTOR from in-app %f",
                std::get<0>(factor));
      }
      if (entry.readEntry<MUINT8>(
            MTK_CONTROL_CAPTURE_INTENT, std::get<0>(capture_intent))) {
        MY_LOGI("cannot find MTK_CONTROL_CAPTURE_INTENT from in-app");
      } else {
        std::get<1>(capture_intent) = true;
        MY_LOGD("MTK_CONTROL_CAPTURE_INTENT from in-app %d",
                                                std::get<0>(capture_intent));
      }
      return 0;
    });

    if (unlikely(outApp == nullptr)) {
      MY_LOGE("outApp is nullptr");
      return -EINVAL;
    }

    outApp->burstWrite([&](IMetadata::BurstEntry& entry) {
      if (std::get<1>(timestamp)) {
        entry.writeEntry<MINT64>(MTK_SENSOR_TIMESTAMP, std::get<0>(timestamp));
      }
      if (std::get<1>(aperture)) {
        entry.writeEntry<MFLOAT>(MTK_LENS_APERTURE, std::get<0>(aperture));
      }
      if (std::get<1>(focallength)) {
        entry.writeEntry<MFLOAT>(
          MTK_LENS_FOCAL_LENGTH, std::get<0>(focallength));
      }
      if (std::get<1>(exposure)) {
        entry.writeEntry<MINT64>(
          MTK_SENSOR_EXPOSURE_TIME, std::get<0>(exposure));
      }
      if (std::get<1>(iso)) {
        entry.writeEntry<MINT32>(MTK_SENSOR_SENSITIVITY, std::get<0>(iso));
      }
      if (std::get<1>(iso_boost)) {
        entry.writeEntry<MINT32>(MTK_CONTROL_POST_RAW_SENSITIVITY_BOOST,
                               std::get<0>(iso_boost));
      }
      if (std::get<1>(duration)) {
        entry.writeEntry<MINT64>(
          MTK_SENSOR_FRAME_DURATION, std::get<0>(duration));
      }
      if (std::get<1>(edge)) {
        entry.writeEntry<MUINT8>(MTK_EDGE_MODE, std::get<0>(edge));
      }
      if (std::get<1>(noise)) {
        entry.writeEntry<MUINT8>(MTK_NOISE_REDUCTION_MODE, std::get<0>(noise));
      }
      if (std::get<1>(factor)) {
        entry.writeEntry<MFLOAT>(
          MTK_REPROCESS_EFFECTIVE_EXPOSURE_FACTOR, std::get<0>(factor));
      }
      if (std::get<1>(capture_intent)) {
        entry.writeEntry<MUINT8>(
          MTK_CONTROL_CAPTURE_INTENT, std::get<0>(capture_intent));
      }
    });

    MY_LOGD("result AppMeta count : %d", outApp->count());

    IMetadata outHalMetadata;

    auto& sensorSize = frame.mpFrameJob->mTargetSensorSize;
    outHalMetadata.burstWrite([&](IMetadata::BurstEntry& entry) {
      entry.writeEntry<MINT32>(MTK_P1NODE_SENSOR_MODE,
                               frame.mpFrameJob->mSensorMode);
      entry.writeEntry<MRect>(MTK_P1NODE_SCALAR_CROP_REGION,
                              MRect(sensorSize.w, sensorSize.h));
      entry.writeEntry<MRect>(MTK_P1NODE_DMA_CROP_REGION,
                              MRect(sensorSize.w, sensorSize.h));
      entry.writeEntry<MSize>(MTK_P1NODE_RESIZER_SIZE, sensorSize);
    });

    if (inHal != nullptr && outHal != nullptr) {
      *outHal = *inHal;
      *outHal += outHalMetadata;
      MY_LOGD("result HalMeta count : %d", outHal->count());
    }
  }
  return 0;
}

int32_t S_Queue::procZslReprocessing(Frame& frame) const {
  P1_S_D();
  for (size_t i = 0; i < frame.mvSubFrm.size(); i++) {
    // acquire image streamBuffer first
    if (frame.mvSubFrm[i]->initImageBufferFromFrameInfo() != 0) {
      MY_LOGE("initImageBufferFromFrameInfo failed!");
      return -EINVAL;
    }
  }
  frame.mIsStreamAcquired = MTRUE;

  return 0;
}

void S_Queue::portSelect(Frame& frame) const {
  INdd* ins = INdd::getInstance();
  TuningUtils::NddFormat output;
  if (ins && ins->is_enable_ndd() && ins->force_buffer_format(output)) {
    frame.mSelector = output.selector;
    MY_LOGD("IMGO port select from NDD %d", frame.mSelector);
  }
}

int32_t S_PreQueue::prepare(Frame& frame) const {
  FUNCTION_TRACE_NAME("P1-S_PreQueue::prepare");
  if (frame.mbEarlyDispatch)
    frame.setStatus(Frame::STATUS::DONE);
  int32_t ret = 0;
  for (size_t i = 0; i < frame.mvSubFrm.size(); ++i) {
    ret = frame.mvSubFrm[i]->acquireImageBufferFromFrameInfo();
    if (unlikely(ret != 0)) {
      MY_LOGE("acquireImageBufferFromFrameInfo fail");
      return ret;
    }
  }
  frame.mIsStreamAcquired = MTRUE;
  return ret;
}

int32_t S_PreQueue::execute(Frame& frame) const {
  FUNCTION_TRACE_NAME("P1-S_PreQueue::execute");
  //    std::shared_ptr<CamCtrlJobber> jobber=
  //    std::make_shared<CamCtrlJobber>(mpCamCtrlJob);
  auto sp1_helper = frame.mwp1_helper.lock();
  if (unlikely(sp1_helper == nullptr)) {
    MY_LOGE("P1NodeImp instance is expired!");
    return -EINVAL;
  }

  preparePreQ(frame.mpFrameJob, frame.mvSubFrm);
  sp1_helper->hardwareOps_request(frame.mpFrameJob, frame.mOptPreqCnt.first,
                                  frame);
  // NEED CHECK which state should switch next
  if (frame.mbEarlyDispatch) {
    frame.setState(&instance<S_Deliver>);
  } else {
    frame.setState(&instance<S_Deque>);
  }
  return 0;
}

int32_t S_PreQueue::preparePreQ(
    std::shared_ptr<FrameJob>& job,
    std::vector<std::shared_ptr<SubFrame>>& vframe) const {
  job->mvFrameSet.reserve(vframe.size());
  job->mpJobInfo.reserve(vframe.size());
  for (auto& pSubFrame : vframe) {
    job->mvFrameSet.push_back(pSubFrame->getFrameNo());
    job->mpJobInfo.push_back(pSubFrame->getFrameInfo());
  }
  return 0;
}

int32_t S_Enque::prepare(Frame& frame) const {
  int ret = 0;
  FUNCTION_TRACE_S_LV_BEGIN(frame.mbTraceDebug, "P1-S_Enque::prepare");
  if (frame.mbEarlyDispatch) {
    frame.setStatus(Frame::STATUS::DONE);
  } else {
    frame.setStatus(Frame::STATUS::OK);
  }
  ret = frame.acquireBuffer();
  if (ret != 0 && frame.mbIsMaster && frame.mpFrameJob) {
    auto sp1_helper = frame.mwp1_helper.lock();
    if (unlikely(sp1_helper == nullptr)) {
      MY_LOGE("p1_helper is expired!");
      return -EINVAL;
    }
    sp1_helper->notifyDrop(frame.mpFrameJob->mQid, false, true);
  }
  FUNCTION_TRACE_S_LV_END();
  return ret;
}

int32_t S_Enque::execute(Frame& frame) const {
  FUNCTION_TRACE_S_LV_BEGIN(frame.mbTraceDebug, "P1-S_Enque::execute");
  auto sp1_helper = frame.mwp1_helper.lock();
  if (unlikely(sp1_helper == nullptr)) {
    MY_LOGE("P1NodeImp instance is expired!");
    return -EINVAL;
  }
  for (size_t i = 0; i < frame.mvSubFrm.size(); i++) {
    auto frameInfo = frame.mvSubFrm[i]->getFrameInfo();
    sp1_helper->hardwareOps_enque(frameInfo, frame.mpFrameJob);
  }
  if (frame.mIsLowLatency) {
    frame.setState(&instance<S_EarlyCallback>);
  } else if (frame.mbEarlyDispatch) {
    frame.setState(&instance<S_Deliver>);
  } else {
    frame.setState(&instance<S_Deque>);
  }
  FUNCTION_TRACE_S_LV_END();
  return 0;
}

int32_t S_EarlyCallback::execute(Frame& frame) const {
  FUNCTION_TRACE_NAME("P1-S_EarlyCallback::execute");
  auto sp1_helper = frame.mwp1_helper.lock();
  if (unlikely(sp1_helper == nullptr)) {
    MY_LOGE("P1NodeImp instance is expired!");
    return -EINVAL;
  }
  for (size_t i = 0; i < frame.mvSubFrm.size(); i++) {
    auto& sub = frame.mvSubFrm[i];
    generateAppMeta(frame, sub);
    generateHalMeta(frame, sub);
    if (frame.mvSubFrm[i]->getReqType() == REQ_TYPE::TYPE_OPAQUE_OUT) {
      generateOpaqueBuffer(sub, i);
    }
    std::size_t appMetaCount =
        sub->getFrameInfo()
            ->getMetaInfo(STREAM_META::OUT_APP)
            .getMeta()
            ->count();
    MY_LOGI("[EarlyCallback] Cam::%d F:%d App meta count:%zu",
            sp1_helper->getOpenId(), frame.Id(), appMetaCount);
    auto info = sub->getFrameInfo();
    info->updateStatus(FrameInfo::STATUS::OK);
    info->releaseMetaInfo(false, false);
    IStreamBufferSet& rStreamBufferSet = frame.mpFrame->getStreamBufferSet();
    {
#if MTKCAM_HW_NODE_LOG_LEVEL_DEFAULT > 2
      auto tb = CAM_ULOG_TIMEBOMB_VERBOSE_CREATE(
              Utils::ULog::MOD_P1NODE_BASIC,
              "Pipeline::applyRelease",
              1500, 3000, 3000,
              "Pipeline::applyRelease takes too long");
#endif
      rStreamBufferSet.applyRelease(sp1_helper->getNodeId(), true);
    }
  }
  frame.setState(&instance<S_Deque_LowLatency>);
  return 0;
}

int32_t S_Deque::prepare(Frame& frame) const {
  FUNCTION_TRACE_S_LV_BEGIN(frame.mbTraceDebug, "P1-S_Deque::prepare");
  frame.setStatus(Frame::STATUS::DONE);
  FUNCTION_TRACE_S_LV_END()
  return 0;
}

int32_t S_Deque::execute(Frame& frame) const {
  FUNCTION_TRACE_NAME("P1-S_Deque::execute");
  auto sp1_helper = frame.mwp1_helper.lock();
  if (unlikely(sp1_helper == nullptr)) {
    MY_LOGE("P1NodeImp instance is expired!");
    return -EINVAL;
  }
  setTimestamp(frame);
  // TODO(Sb.) : mark all subFrames error if one of subFrames is error
  for (size_t i = 0; i < frame.mvSubFrm.size(); i++) {
    int32_t ret = 0;
    auto& sub = frame.mvSubFrm[i];
    ret = generateAppMeta(frame, sub);
    ret = generateHalMeta(frame, sub);
    if (frame.mvSubFrm[i]->getReqType() == REQ_TYPE::TYPE_OPAQUE_OUT) {
      generateOpaqueBuffer(sub, i);
    }
    if (frame.mConfig->mDebugScanLineMask != 0 &&
        frame.mConfig->mpDebugScanLine != nullptr) {
      drawLine(frame);
    }
    if (frame.mConfig->mImgDumpEn)
      dumpImageBuffer(frame, sub);
    INdd* ins = INdd::getInstance();
    auto info = sub->getFrameInfo();
    if (ins && ins->is_enable_ndd()) {
      auto& inFlightMgr = sp1_helper->mInFlightMgr;
      // In NDD flow, earse Frame after NDD done.
      frame.mbIsNddDone = false;
      auto result = dumpNDD(frame);
      if (result != 0) {
        MY_LOGE("ndd fail");
      } else {
        info->setNDDInfo();
      }
    }
    info->updateStatus((ret == 0) ? FrameInfo::STATUS::OK
                                  : FrameInfo::STATUS::FAILED);
    info->releaseMetaInfo(false, false);
    info->releaseStreamInfo();
    IStreamBufferSet& rStreamBufferSet = frame.mpFrame->getStreamBufferSet();
    FUNCTION_TRACE_S_LV_BEGIN(frame.mbTraceDebug, "applyRelease");
    {
#if MTKCAM_HW_NODE_LOG_LEVEL_DEFAULT > 2
      auto tb = CAM_ULOG_TIMEBOMB_VERBOSE_CREATE(
              Utils::ULog::MOD_P1NODE_BASIC,
              "Pipeline::applyRelease",
              1500, 3000, 3000,
              "Pipeline::applyRelease takes too long");
#endif
      rStreamBufferSet.applyRelease(sp1_helper->getNodeId());
    }
    FUNCTION_TRACE_S_LV_END();
  }
  frame.mIsReprocessed = false;
  frame.setState(&instance<S_Deliver>);
  return 0;
}

int32_t S_Deque_LowLatency::execute(Frame& frame) const {
  FUNCTION_TRACE_NAME("P1-S_Deque_LowLatency::execute");
  auto sp1_helper = frame.mwp1_helper.lock();
  if (unlikely(sp1_helper == nullptr)) {
    MY_LOGE("P1NodeImp instance is expired!");
    return -EINVAL;
  }
  setTimestamp(frame);
  // TODO(Sb.) : mark all subFrames error if one of subFrames is error
  for (size_t i = 0; i < frame.mvSubFrm.size(); i++) {
    auto& sub = frame.mvSubFrm[i];
    if (frame.mConfig->mImgDumpEn)
      dumpImageBuffer(frame, sub);
    INdd* ins = INdd::getInstance();
    auto info = sub->getFrameInfo();
    if (ins && ins->is_enable_ndd()) {
      auto& inFlightMgr = sp1_helper->mInFlightMgr;
      frame.mbIsNddDone = false;
      auto result = dumpNDD(frame);
      if (result != 0) {
        MY_LOGE("ndd fail");
      } else {
        info->setNDDInfo();
      }
    }
    info->updateStatus(FrameInfo::STATUS::OK);
    info->releaseStreamInfo();
    IStreamBufferSet& rStreamBufferSet = frame.mpFrame->getStreamBufferSet();
    FUNCTION_TRACE_S_LV_BEGIN(frame.mbTraceDebug, "applyRelease");
    {
#if MTKCAM_HW_NODE_LOG_LEVEL_DEFAULT > 2
      auto tb = CAM_ULOG_TIMEBOMB_VERBOSE_CREATE(
              Utils::ULog::MOD_P1NODE_BASIC,
              "Pipeline::applyRelease",
              1500, 3000, 3000,
              "Pipeline::applyRelease takes too long");
#endif
      rStreamBufferSet.applyRelease(sp1_helper->getNodeId());
    }
    FUNCTION_TRACE_S_LV_END();
  }
  frame.mIsReprocessed = false;
  frame.setState(&instance<S_Deliver>);
  return 0;
}

int32_t S_EarlyDispatch_Deque::prepare(Frame& frame) const {
  FUNCTION_TRACE_S_LV_BEGIN(frame.mbTraceDebug,
      "P1-S_EarlyDispatch_Deque::prepare");
  frame.setStatus(Frame::STATUS::END);
  FUNCTION_TRACE_S_LV_END()
  return 0;
}

int32_t S_EarlyDispatch_Deque::execute(Frame& frame) const {
  FUNCTION_TRACE_NAME("P1-S_EarlyDispatch_Deque::execute");
  auto sp1_helper = frame.mwp1_helper.lock();
  if (unlikely(sp1_helper == nullptr)) {
    MY_LOGE("P1NodeImp instance is expired!");
    return -EINVAL;
  }
  setTimestamp(frame);
  // TODO(Sb.) : mark all subFrames error if one of subFrames is error
  for (size_t i = 0; i < frame.mvSubFrm.size(); i++) {
    int32_t ret = 0;
    auto& sub = frame.mvSubFrm[i];
    ret = generateAppMeta(frame, sub);
    ret = generateHalMeta(frame, sub);
    if (frame.mConfig->mDebugScanLineMask != 0 &&
        frame.mConfig->mpDebugScanLine != nullptr) {
      drawLine(frame);
    }
    if (frame.mConfig->mImgDumpEn)
      dumpImageBuffer(frame, sub);
    INdd* ins = INdd::getInstance();
    auto info = sub->getFrameInfo();
    if (ins && ins->is_enable_ndd()) {
      auto& inFlightMgr = sp1_helper->mInFlightMgr;
      frame.mbIsNddDone = false;
      auto result = dumpNDD(frame);
      if (result != 0) {
        MY_LOGE("ndd fail");
      } else {
        info->setNDDInfo();
      }
    }
    info->updateStatus((ret == 0) ? FrameInfo::STATUS::OK
                                  : FrameInfo::STATUS::FAILED);
    info->releaseMetaInfo(false, true);
    info->releaseStreamInfo();
    IStreamBufferSet& rStreamBufferSet = frame.mpFrame->getStreamBufferSet();
    FUNCTION_TRACE_S_LV_BEGIN(frame.mbTraceDebug, "applyRelease");
    {
#if MTKCAM_HW_NODE_LOG_LEVEL_DEFAULT > 2
      auto tb = CAM_ULOG_TIMEBOMB_VERBOSE_CREATE(
              Utils::ULog::MOD_P1NODE_BASIC,
              "Pipeline::applyRelease",
              1500, 3000, 3000,
              "Pipeline::applyRelease takes too long");
#endif
      rStreamBufferSet.applyRelease(sp1_helper->getNodeId());
    }
    FUNCTION_TRACE_S_LV_END();
  }
  frame.mIsReprocessed = false;
  return 0;
}

int32_t S_Deque::generateOpaqueBuffer(std::shared_ptr<SubFrame>& sub,
                                      int idx) const {
  P1_S_D();
  auto frameInfo = sub->getFrameInfo();
  auto outApp =
      frameInfo->getMetaPtr(STREAM_META::OUT_APP);
  auto outHal =
      frameInfo->getMetaPtr(STREAM_META::OUT_HAL);
  IMetadata appTagIndex;
  if (outApp != nullptr)
    generateAppTagIndex(*outApp, appTagIndex);
  auto stream = frameInfo->getStreamInfo(STREAM_IMG::OUT_OPAQUE);
  auto setting = stream[0].getImgSetting(idx);  // Assume there is one opaq in
  auto buf = setting.buf;
  std::shared_ptr<mcam::IImageBufferHeap> pImageBufferHeap =
      buf->getImageBufferHeap();
  if (0 !=
      OpaqueReprocUtil::setAppMetadataToHeap(pImageBufferHeap, appTagIndex)) {
    MY_LOGE("setAppMetadataToHeap fail!");
    return -EINVAL;
  }
  if (!outHal) {
    MY_LOGE("outHal is null");
    return -EINVAL;
  } else if (0 !=
      OpaqueReprocUtil::setHalMetadataToHeap(pImageBufferHeap, *outHal)) {
    MY_LOGE("setHalMetadataToHeap fail!");
    return -EINVAL;
  }
  return 0;
}

/*
    OPAQUE
*/
int32_t S_Deque::generateAppTagIndex(IMetadata& appMetadata,
                                     IMetadata& appTagIndex) const {
  FUNCTION_TRACE_NAME("P1-S_Deque::generateAppTagIndex");
  IMetadata::IEntry entryTagIndex(MTK_P1NODE_METADATA_TAG_INDEX);
  for (size_t i = 0; i < appMetadata.count(); i++) {
    IMetadata::IEntry entry = appMetadata.entryAt(i);
    entryTagIndex.push_back(static_cast<MINT32>(entry.tag()),
                            Type2Type<MINT32>());
  }

  if (0 != appTagIndex.update(entryTagIndex.tag(), entryTagIndex)) {
    MY_LOGE("fail to update index");
    return -EINVAL;
  }
  return 0;
}

int32_t S_Deque::setTimestamp(Frame& frame) const {
  auto frameInfo = frame.mvSubFrm[0]->getFrameInfo();
  auto sp1_helper = frame.mwp1_helper.lock();
  if (unlikely(sp1_helper == nullptr)) {
    MY_LOGE("P1NodeImp instance is expired!");
    return -EINVAL;
  }
  auto processed_appMeta = frame.mpFrameJob->result_appMeta;
  auto processed_halMeta = frame.mpFrameJob->result_halMeta;
  auto openId = sp1_helper->getOpenId();
  bool needNormalExposure = true;
  MINT64 exposure = 0;
  if (sp1_helper->mMaxVhdrExpNum > 1 && frame.mValidExpNum > 1 &&
      likely(!sp1_helper->isEnableOdt())) {
    needNormalExposure = false;
    IMetadata::IEntry entry =
        processed_halMeta->entryFor(MTK_VHDR_MULTIFRAME_EXPOSURE_TIME);
    if (!entry.isEmpty()) {
      switch (sp1_helper->mExposureBase) {
        case camsys::camcoordinator::SYNC_EXP_BASE_SE:
        {
          exposure = entry.itemAt(AE_EXP_MODE_SE_T, Type2Type<MINT64>());
          break;
        }
        case camsys::camcoordinator::SYNC_EXP_BASE_LE:
        {
          exposure = entry.itemAt(AE_EXP_MODE_NE_T, Type2Type<MINT64>());
          break;
        }
        default:
        {
          needNormalExposure = true;
          P1_DETAIL_LOGD(sp1_helper->mLogLevel,
              "Cannot get correct vhdr exposure base, use default instead.");
          break;
        }
      }
    } else {
      needNormalExposure = true;
      MY_LOGE("Cannot get MTK_VHDR_MULTIFRAME_EXPOSURE_TIME, "
              "use default instead.");
    }
  }
  if (needNormalExposure &&
      !tryGetMetadata(processed_appMeta, MTK_SENSOR_EXPOSURE_TIME, exposure)) {
    MY_LOGE("Cannot get MTK_SENSOR_EXPOSURE_TIME");
  }
  // FIXME workaround patch
  // v4l2 interface would get timestamp as microseconds unit
  // To fit the subsystem timestamp alignment, we need to align to nanoseconds
  std::vector<IPipelineFrame::Timestamp> vts;
  auto nodeName = sp1_helper->getNodeName();

  auto generateTs = [&](MINT64 timestamp) -> IPipelineFrame::Timestamp {
    if (likely(!sp1_helper->isEnableOdt())) {
      if (unlikely(frame.mConfig->mFakeTsEn > 0))
        timestamp = getNanosecondsByClockId(CLOCK_MONOTONIC);
      MINT64 expStart = 0;
      queryStartExpTs(frame, openId,
          static_cast<MUINT32>(frame.mpFrameJob->mSensorMode),
          exposure, timestamp, expStart);
      if (expStart != 0) {
        timestamp = expStart;
      } else {
        timestamp -= exposure;
      }
    } else {
      P1_DETAIL_LOGD(sp1_helper->mLogLevel,
        "ODT enable no need minus exposure time");
    }
    return IPipelineFrame::Timestamp{
      .sensor = timestamp,
      .startOfFrame = timestamp + exposure,
    };
  };

  bool needBootTime =
      (sp1_helper->mTimestampSrc == MTK_SENSOR_INFO_TIMESTAMP_SOURCE_REALTIME);

  if (sp1_helper->mBatchNum > 1) {
    // find yuvo_r1 or yuvo_r3
    NSCam::camsys::pipemgr::isp7::NodeId nodeId =
        NSCam::camsys::pipemgr::isp7::NodeId::NODE_ID_UNKNOWN;
    std::vector<uint16_t> vec{NSCam::camsys::p1dma::YUV_R1,
                              NSCam::camsys::p1dma::YUV_R3};
    for (auto& dma : vec) {
      if (frame.mConfig->mPortStreamIdMap.find(dma) !=
          frame.mConfig->mPortStreamIdMap.end()) {
        auto streamId = frame.mConfig->mPortStreamIdMap.at(dma);
        if (frame.mpFrameJob->mStreamIdxMap.find(streamId) !=
            frame.mpFrameJob->mStreamIdxMap.end()) {
          nodeId = frame.mpFrameJob->mStreamIdxMap.at(streamId);
          break;
        } else {
          continue;
        }
      } else {
        continue;
      }
    }
    auto range = frame.mpFrameJob->mResultImgInfoMap.equal_range(nodeId);
    vts.reserve(frame.mpFrameJob->mResultImgInfoMap.count(nodeId));
    if (range.first != range.second) {
      for (auto iter = range.first; iter != range.second; ++iter) {
        MINT64 timestamp = (needBootTime)
                ? iter->second.timestamp_boot
                : iter->second.timestamp_mono;
        vts.emplace_back(generateTs(timestamp));
      }
    } else {
      MY_LOGE("cannot find %d in mResultImgInfoMap", nodeId);
    }
  } else {
    bool needNormalTimestamp = true;
    MINT64 timestamp = 0;
    if (sp1_helper->mMaxVhdrExpNum > 1 && frame.mValidExpNum > 1 &&
        likely(!sp1_helper->isEnableOdt())) {
      needNormalTimestamp = false;
      switch (sp1_helper->mExposureBase) {
        case camsys::camcoordinator::SYNC_EXP_BASE_SE:
        {
          timestamp = (needBootTime)
             ? frame.mpFrameJob->mHdrTimestamp.se
             : frame.mpFrameJob->mHdrTimestamp.se_mono;
          break;
        }
        case camsys::camcoordinator::SYNC_EXP_BASE_LE:
        {
          timestamp = (needBootTime)
             ? frame.mpFrameJob->mHdrTimestamp.ne
             : frame.mpFrameJob->mHdrTimestamp.ne_mono;
          break;
        }
        default:
        {
          P1_DETAIL_LOGD(sp1_helper->mLogLevel,
              "Cannot get correct vhdr exposure base, use default instead.");
          break;
        }
      }
    }
    // error handle
    if (timestamp <= 0) {
      needNormalTimestamp = true;
    }
    if (needNormalTimestamp) {
      timestamp = (needBootTime)
          ? frame.mpFrameJob->timestamp_boot
          : frame.mpFrameJob->timestamp_mono;
    }
    vts.emplace_back(generateTs(timestamp));
  }
  frame.mpFrame->setTimestamps(vts, openId, nodeName);
  if (frame.mpFrameJob->mIsMaster)
    frame.mpFrame->setActiveSensorID(sp1_helper->getOpenId());
  return 0;
}

int32_t S_Deque::queryStartExpTs(Frame& frame,
                                 MINT32 openId,
                                 MUINT32 sensorMode,
                                 MINT64 nsExpDuration,
                                 MINT64 nsStartFrm,
                                 MINT64& nsStartExp) const {
  FUNCTION_TRACE_S_LV_BEGIN(frame.mbTraceDebug, "queryStartExpTs");
  auto sp1_helper = frame.mwp1_helper.lock();
  if (unlikely(sp1_helper == nullptr)) {
    MY_LOGE("P1NodeImp instance is expired!");
    return -EINVAL;
  }
  MINT64 data = 0;
  nsStartExp = data;
  data = nsExpDuration;  // for arg3
  //
  auto pHalSensor = sp1_helper->mpHalSensor.get();
  if (unlikely(pHalSensor == nullptr)) {
    MY_LOGE("[Cam::%d] HalSensor is NULL", openId);
    return -EINVAL;
  }
  // arg1, pointer of variable of scenario id,
  // arg2, pointer of variable of tSof,
  // arg3, pointer of variable of exposure time, and return the value of tSoE
  MINT res = pHalSensor->sendCommand(
      sp1_helper->mSensorDev,
      SENSOR_CMD_GET_START_OF_EXPOSURE, (MUINTPTR)(&sensorMode),
      (MUINTPTR)(&nsStartFrm), (MUINTPTR)(&data));
  //
  if (res < 0) {
    P1_DETAIL_LOGD(
        sp1_helper->mLogLevel,
        "[Cam::%d] mode(%d) SENSOR_CMD_GET_START_OF_EXPOSURE not support"
        " (Result:%" PRId64 ") - (ExpDuration:%" PRId64
        ")"
        " (StartFrame:%" PRId64 ")",
        openId, sensorMode, data, nsExpDuration, nsStartFrm);
    nsStartExp = 0;  // not get from sensor
    return -EINVAL;
  } else {
    nsStartExp = data;
    P1_DETAIL_LOGD(sp1_helper->mLogLevel,
                   "[Cam::%d] mode(%d) SENSOR_CMD_GET_START_OF_EXPOSURE success"
                   " (Result:%" PRId64 ") - (ExpDuration:%" PRId64
                   ")"
                   " (StartFrame:%" PRId64 ")",
                   openId, sensorMode, data, nsExpDuration, nsStartFrm);
  }
  FUNCTION_TRACE_S_LV_END();
  return 0;
}

int32_t S_Deque::generateAppMeta(Frame& frame,
                                 std::shared_ptr<SubFrame>& sub) const {
  FUNCTION_TRACE_S_LV_BEGIN(frame.mbTraceDebug, "P1-S_Deque::generateAppMeta");
  auto frameInfo = sub->getFrameInfo();
  auto& streamList = frameInfo->getImgList();
  auto processed_meta = frame.mpFrameJob->result_appMeta;
  auto r_appMeta = frameInfo->getMetaPtr(STREAM_META::OUT_APP);
  auto sp1_helper = frame.mwp1_helper.lock();
  if (unlikely(sp1_helper == nullptr)) {
    MY_LOGE("P1NodeImp instance is expired!");
    return -EINVAL;
  }
  if (unlikely(r_appMeta == nullptr)) {
    MY_LOGD("OUT_APP is nullptr");
    return 0;
  }
  if (processed_meta != nullptr)
    *r_appMeta = *processed_meta;
  // get result meta from CamControl

  r_appMeta->burstWrite([&](IMetadata::BurstEntry& entry) {
    entry.writeEntry<MINT32>(MTK_REQUEST_FRAME_COUNT,
                             frame.mpFrame->getFrameNo());
    entry.writeEntry<MUINT8>(
        MTK_REQUEST_METADATA_MODE,
        static_cast<MUINT8>(MTK_REQUEST_METADATA_MODE_FULL));
    entry.writeEntry<MINT64>(MTK_SENSOR_ROLLING_SHUTTER_SKEW,
                              frame.getRollingShutterSkew());
    // update gyro data
    if (frame.gyroSensorData.size() != 0) {
      mcam::Utils::GyroData temp;
      vector<mcam::Utils::GyroData> voutData;
      voutData.reserve(frame.gyroSensorData.size());
      for (auto& gyro : frame.gyroSensorData) {
        if (gyro.timestamp == 0) {
          continue;
        }
        temp.timestamp = gyro.timestamp;
        temp.data[0] = gyro.gyro[0];
        temp.data[1] = gyro.gyro[1];
        temp.data[2] = gyro.gyro[2];
        voutData.push_back(temp);
      }
      if (voutData.size() != 0) {
        entry.writeEntry<MINT32>(MTK_3A_FEATURE_GYRO_DATA_VALIDNUM,
                                  voutData.size());
        entry.writeEntries<MUINT8>(MTK_3A_FEATURE_GYRO_DATA,
                                    reinterpret_cast<MUINT8*>(voutData.data()),
                                    voutData.size() *
                                    sizeof(mcam::Utils::GyroData));
      }
    }
    // crop/zoom ratio
    if (sp1_helper->mbNeedCallbackCustomResult) {
      auto& frameJob = frame.mpFrameJob;
      std::vector<MINT32> vStreamId;
      std::vector<MINT32> vSensorDomainData;
      std::vector<MINT32> vActiveArrayData;
      std::vector<float> vZoomRatio;
      MRect cropAA;
      auto itr = std::find(streamList.begin(), streamList.end(),
                           STREAM_IMG::OUT_YUV);
      if (itr != streamList.end()) {
        std::vector<uint16_t> vec{NSCam::camsys::p1dma::YUV_R1,
                                  NSCam::camsys::p1dma::YUV_R3};
        for (auto& dma : vec) {
          auto streamItr = frame.mConfig->mPortStreamIdMap.find(dma);
          if (streamItr != frame.mConfig->mPortStreamIdMap.end()) {
            auto streamId = streamItr->second;
            auto nodeItr = frameJob->mStreamIdxMap.find(streamId);
            if (nodeItr != frameJob->mStreamIdxMap.end()) {
              auto nodeId = nodeItr->second;
              auto infoItr = frameJob->mResultImgInfoMap.find(nodeId);
              if (infoItr != frameJob->mResultImgInfoMap.end()) {
                auto info = infoItr->second;
                //
                auto streamId32 = static_cast<int32_t>(streamId >> 32);
                vStreamId.push_back(streamId32);
                //
                vSensorDomainData.push_back(info.crop_region.p.x);
                vSensorDomainData.push_back(info.crop_region.p.y);
                vSensorDomainData.push_back(info.crop_region.s.w);
                vSensorDomainData.push_back(info.crop_region.s.h);
                //
                NSCamHW::HwMatrix sensor2ActiveMatrix;
                sp1_helper->getSensor2ActiveTransformMatrix(
                  frameJob->mSensorMode, sensor2ActiveMatrix);
                sensor2ActiveMatrix.transform(
                  info.crop_region, cropAA);
                vActiveArrayData.push_back(cropAA.p.x);
                vActiveArrayData.push_back(cropAA.p.y);
                vActiveArrayData.push_back(cropAA.s.w);
                vActiveArrayData.push_back(cropAA.s.h);
                //
                float cropZoomRatio = 1.0;
                cropZoomRatio =
                  static_cast<float>(frameJob->mTargetSensorSize.w) /
                  static_cast<float>(info.crop_region.s.w);
                vZoomRatio.push_back(cropZoomRatio);
              }
            } else {
              continue;
            }
          } else {
            continue;
          }
        }
        entry.writeEntries<MINT32>(
          MTK_HALCORE_RESULT_CROP_STREAM_ID,
          vStreamId.data(), vStreamId.size());
        entry.writeEntries<MINT32>(
          MTK_HALCORE_RESULT_STREAM_SENSOR_DOMAIN_CROP_REGION,
          vSensorDomainData.data(), vSensorDomainData.size());
        entry.writeEntries<MINT32>(
          MTK_HALCORE_RESULT_STREAM_ACTIVE_ARRAY_CROP_REGION,
          vActiveArrayData.data(), vActiveArrayData.size());
        entry.writeEntries<float>(
          MTK_HALCORE_RESULT_STREAM_PRE_ZOOM_RATIO,
          vZoomRatio.data(), vZoomRatio.size());
      }
    }
    //
    if (sp1_helper->mbNeedDropFrameDetection) {
      auto& info = frame.mpFrameJob->mResultImgInfoMap.begin()->second;
      auto timestamp = info.timestamp_boot;
      auto minFps = sp1_helper->mMinAeTargetFps;
      // in ns
      int64_t expectedDuration = 0;
      if (minFps > 0) {
        expectedDuration = 1'000'000'000 / minFps;
      }
      entry.writeEntry<MINT64>(MTK_HALCORE_EXPECTED_P1_FRAME_DURATION,
        expectedDuration);
      entry.writeEntry<MINT64>(MTK_HALCORE_SOF_TIMESTAMP_BOOT,
        timestamp);
      P1_DETAIL_LOGD(sp1_helper->mLogLevel,
        "minFps(%d) timestamp(ns)(%" PRId64 ") "
        "expected duration(ns)(%" PRId64 ")",
        minFps, timestamp, expectedDuration);
    }
    // ZOS: according to AOSP/AIDL, override Tag
    {
      if (frame.mpZoomOverrideP1Need &&
          frame.mpZoomOverrideP1Need->isZoomSettingOverride) {
        if (frame.mbOverrideP1Crop) {
          entry.writeEntry<float>(MTK_CONTROL_HAL_ZOOM_RATIO,
                                  frame.mpZoomOverrideP1Need->zoomRatio);
          entry.writeEntry<MRect>(MTK_SCALER_CROP_REGION,
                            frame.mpZoomOverrideP1Need->mScalerCropRegion);
          if (frame.mpZoomOverrideP1Need->zoomOverrideMode ==
              Feature::ZoomOverrideMode::BY_REQUEST) {
            entry.writeEntry<MINT32>(MTK_CONTROL_SETTINGS_OVERRIDE,
                                     MTK_CONTROL_SETTINGS_OVERRIDE_ZOOM);
            entry.writeEntry<MINT32>(
                                  MTK_CONTROL_SETTINGS_OVERRIDING_FRAME_NUMBER,
                                     frame.mpZoomOverrideP1Need->requestNo);
          }
          P1_DETAIL_LOGD(sp1_helper->mLogLevel,
              "ZoomOverride callbackMode:(%d) in appMeta already write meta"
              " AOSP(%d) ratio(%.2f) Latest requestNo(%d)", frame.mcallbackZOS,
              (frame.mpZoomOverrideP1Need->zoomOverrideMode ==
              Feature::ZoomOverrideMode::BY_REQUEST),
              frame.mpZoomOverrideP1Need->zoomRatio,
              frame.mpZoomOverrideP1Need->requestNo);
        } else {
          if (frame.mpZoomOverrideP1Need->zoomOverrideMode ==
              Feature::ZoomOverrideMode::BY_REQUEST) {
            if (frame.mcallbackZOS == MTK_ZOOM_OVERRIDE_MODE_P1_CALLBACK_ALL) {
              entry.writeEntry<MINT32>(MTK_CONTROL_SETTINGS_OVERRIDE,
                                      MTK_CONTROL_SETTINGS_OVERRIDE_ZOOM);
            } else {
              entry.writeEntry<MINT32>(MTK_CONTROL_SETTINGS_OVERRIDE,
                                      MTK_CONTROL_SETTINGS_OVERRIDE_OFF);
            }
            entry.writeEntry<MINT32>(
                                  MTK_CONTROL_SETTINGS_OVERRIDING_FRAME_NUMBER,
                                  frame.mpFrameJob->mRid);
          }
          P1_DETAIL_LOGD(sp1_helper->mLogLevel,
              "R(%d) no override but need to write Appmeta in mode(%d)",
              frame.mpFrameJob->mRid, frame.mcallbackZOS);
        }
      }
    }
    if (sp1_helper->mCrcResultEnable) {
      entry.writeEntry<MINT32>(MTK_SENSOR_FEATURE_CRC_RESULT,
          frame.mpFrameJob->hwDebugStatus);
    }
  });
  FUNCTION_TRACE_S_LV_END();
  return 0;
}

int32_t S_Deque::generatePartialHalMeta(Frame& frame,
                                 std::shared_ptr<SubFrame>& sub) const {
  FUNCTION_TRACE_S_LV_BEGIN(frame.mbTraceDebug,
      "P1-S_Deque::generatePartialHalMeta");
  auto frameInfo = sub->getFrameInfo();
  auto& streamList = frameInfo->getImgList();
  auto& frameJob = frame.mpFrameJob;
  auto& control_meta = frameInfo->getMetaInfo(STREAM_META::IN_HAL);
  auto early_meta = frameInfo->getMetaPtr(STREAM_META::OUT_EARLY_HAL);
  auto sp1_helper = frame.mwp1_helper.lock();
  if (unlikely(sp1_helper == nullptr)) {
    MY_LOGE("P1NodeImp instance is expired!");
    return -EINVAL;
  }
  if (unlikely(frame.mpFrameJob == nullptr)) {
    MY_LOGE("mpFrameJob is nullptr");
    return -EINVAL;
  }
  if (unlikely(control_meta.getMeta() == nullptr)) {
    MY_LOGD("Frame(%d) : IN_HAL is nullptr", frame.Id());
    return -EINVAL;
  }
  if (unlikely(early_meta == nullptr)) {
    MY_LOGD("Frame(%d) : OUT_EARLY_HAL is nullptr", frame.Id());
    return -EINVAL;
  }
  *early_meta = *control_meta.getMeta();
  // get hal result meta from CamControl

  FUNCTION_TRACE_S_LV_BEGIN(frame.mbTraceDebug, "early_meta->burstWrite");
  early_meta->burstWrite([&](IMetadata::BurstEntry& entry) {
    entry.writeEntry<MINT32>(MTK_P1NODE_SENSOR_MODE,
                             frame.mpFrameJob->mSensorMode);
    entry.writeEntry<MINT32>(MTK_PIPELINE_FRAME_NUMBER,
                             frame.mpFrame->getFrameNo());
    entry.writeEntry<MINT32>(MTK_P1NODE_SENSOR_RAW_ORDER,
        static_cast<MINT32>(frame.mConfig->mSensorFormatOrder));
    // rss size
    {
      std::vector<MSize> vDstSize;
      auto itr = std::find(streamList.begin(), streamList.end(),
                           STREAM_IMG::OUT_ME);
      if (itr != streamList.end()) {
        auto& vStreamME =
            frameInfo->getStreamInfo(STREAM_IMG::OUT_ME);
        for (auto& stream : vStreamME) {
          auto id = stream.getStreamId();
          if (frameJob->mStreamIdxMap.find(id) !=
                frameJob->mStreamIdxMap.end()) {
            auto nodeId = frameJob->mStreamIdxMap.at(id);
            for (const auto& item : frameJob->mvImgSetting) {
              if (nodeId == item.node_id) {
                auto dst_size = item.dst_size;
                vDstSize.push_back(dst_size);
              }
            }
            if (vDstSize.size() == 0)
              MY_LOGE("cannot find %d in mvImgSetting", nodeId);
          }
        }
      }
      entry.writeEntries<MSize>(MTK_P1NODE_RSS_SIZE, vDstSize.data(),
                                vDstSize.size());
    }
    // rrzo size/crop
    {
      NSCam::camsys::pipemgr::isp7::DataInfo pInfo;
      auto itr = std::find(streamList.begin(), streamList.end(),
                           STREAM_IMG::OUT_YUV);
      if (itr != streamList.end()) {
        std::vector<uint16_t> vec{NSCam::camsys::p1dma::YUV_R1,
                                  NSCam::camsys::p1dma::YUV_R3};
        for (auto& dma : vec) {
          if (frame.mConfig->mPortStreamIdMap.find(dma) !=
              frame.mConfig->mPortStreamIdMap.end()) {
            auto streamId = frame.mConfig->mPortStreamIdMap.at(dma);
            if (frameJob->mStreamIdxMap.find(streamId) !=
                frameJob->mStreamIdxMap.end()) {
              auto nodeId = frameJob->mStreamIdxMap.at(streamId);
              for (const auto& item : frameJob->mvImgSetting) {
                if (nodeId == item.node_id) {
                  pInfo.crop_region = item.crop;
                  pInfo.dst_size = item.dst_size;
                  P1_DETAIL_LOGD(sp1_helper->mLogLevel,
                             "override nodeid(%x) %d,%d,%dx%d", nodeId,
                             pInfo.crop_region.p.x, pInfo.crop_region.p.y,
                             pInfo.crop_region.s.w, pInfo.crop_region.s.h);
                }
                continue;
              }
            } else {
              continue;
            }
          } else {
            continue;
          }
        }
        // auto& info = *pInfo;
        entry.writeEntry<MRect>(MTK_P1NODE_BIN_CROP_REGION,
                                pInfo.crop_region);
        entry.writeEntry<MSize>(MTK_P1NODE_BIN_SIZE,
                                frame.mpFrameJob->mTargetSensorSize);
        entry.writeEntry<MRect>(MTK_P1NODE_SCALAR_CROP_REGION,
                                pInfo.crop_region);
        entry.writeEntry<MRect>(MTK_P1NODE_DMA_CROP_REGION,
                                pInfo.crop_region);
        entry.writeEntry<MSize>(MTK_P1NODE_RESIZER_SIZE, pInfo.dst_size);
      }
    }
    // ISP HIDL timestamp
    if (frame.mbIsMaster) {
      auto vTimestamp = frame.mpFrame->getTimestamps(sp1_helper->getOpenId());
      if (!vTimestamp.empty()) {
        entry.writeEntry<MINT64>(MTK_P1NODE_FRAME_EXP_TIMESTAMP,
                                 vTimestamp.front().sensor);
      }
    }
    // size/crop
    {
      std::unordered_map<StreamId_T, std::pair<MRect, MSize>> streamSizeTbl;
      std::vector<STREAM_IMG> vec{
        STREAM_IMG::OUT_ME,
        STREAM_IMG::OUT_YUV,
        STREAM_IMG::OUT_DRZB2N,
      };
      for (auto& tag : vec) {
        auto itr = std::find(streamList.begin(), streamList.end(), tag);
        if (itr != streamList.end()) {
          auto& vStream = frameInfo->getStreamInfo(tag);
          for (auto& stream : vStream) {
            auto id = stream.getStreamId();
            if (frameJob->mStreamIdxMap.find(id) !=
                frameJob->mStreamIdxMap.end()) {
              auto nodeId = frameJob->mStreamIdxMap.at(id);
              for (const auto& item : frameJob->mvImgSetting) {
                if (nodeId == item.node_id) {
                  streamSizeTbl[id] =
                    std::make_pair(item.crop, item.dst_size);
                }
              }
            } else {
              P1_BASIC_LOGD(sp1_helper->mLogLevel,
                  "[Cam::%d] f(%d) no stream%#" PRIx64, sp1_helper->getOpenId(),
                  frame.Id(), id);
            }
          }
        }
      }
      CropAndDstSize2Meta(streamSizeTbl, entry);
    }
    // hdr blob imgo order
    {
      if (sp1_helper->mMaxVhdrExpNum > 1) {
        if (frame.mValidExpNum == 1) {
          entry.writeEntry<MUINT8>(MTK_HDR_BLOB_IMGO_ORDER,
                                    static_cast<MUINT8>(MTK_HDR_IMGO_NE));
        } else if (frame.mValidExpNum == 2) {
          std::array<MUINT8, 2> vHdrBlobOrder = {
            static_cast<MUINT8>(MTK_HDR_IMGO_NE),
            static_cast<MUINT8>(MTK_HDR_IMGO_SE)};
          entry.writeEntries<MUINT8>(MTK_HDR_BLOB_IMGO_ORDER,
                                      vHdrBlobOrder.data(),
                                      vHdrBlobOrder.size());
        } else if (frame.mValidExpNum == 3) {
          std::array<MUINT8, 3> vHdrBlobOrder = {
            static_cast<MUINT8>(MTK_HDR_IMGO_NE),
            static_cast<MUINT8>(MTK_HDR_IMGO_ME),
            static_cast<MUINT8>(MTK_HDR_IMGO_SE)};
          entry.writeEntries<MUINT8>(MTK_HDR_BLOB_IMGO_ORDER,
                                      vHdrBlobOrder.data(),
                                      vHdrBlobOrder.size());
        }
      }
    }
  });
  FUNCTION_TRACE_S_LV_END();
  FUNCTION_TRACE_S_LV_END();
  return 0;
}

int32_t S_Deque::generateHalMeta(Frame& frame,
                                 std::shared_ptr<SubFrame>& sub) const {
  FUNCTION_TRACE_S_LV_BEGIN(frame.mbTraceDebug, "P1-S_Deque::generateHalMeta");
  auto frameInfo = sub->getFrameInfo();
  auto& streamList = frameInfo->getImgList();
  auto& frameJob = frame.mpFrameJob;
  auto processed_appMeta = frameJob->result_appMeta;
  auto processed_meta = frameJob->result_halMeta;
  auto& control_appMeta =
      frameInfo->getMetaInfo(STREAM_META::IN_APP);
  auto& control_meta = frameInfo->getMetaInfo(STREAM_META::IN_HAL);
  auto r_halMeta = frameInfo->getMetaPtr(STREAM_META::OUT_HAL);
  auto r_appMeta = frameInfo->getMetaPtr(STREAM_META::OUT_APP);
  auto& early_meta = frameInfo->getMetaInfo(STREAM_META::OUT_EARLY_HAL);
  auto sp1_helper = frame.mwp1_helper.lock();
  if (unlikely(sp1_helper == nullptr)) {
    MY_LOGE("P1NodeImp instance is expired!");
    return -EINVAL;
  }
  if (unlikely(frame.mpFrameJob == nullptr)) {
    MY_LOGE("mpFrameJob is nullptr");
    return -EINVAL;
  }
  if (unlikely(r_halMeta == nullptr)) {
    MY_LOGD("OUT_HAL is nullptr");
    return 0;
  }
  if (processed_meta != nullptr)
    *r_halMeta = *processed_meta;
  *r_halMeta += *control_meta.getMeta();
  if (frame.mbEarlyDispatch)
    *r_halMeta += *early_meta.getMeta();
  // get hal result meta from CamControl

  // update master if needed
  if (processed_meta) {
    bool needUpdateMaster = false;
    // real master
    {
      auto entry = processed_meta->entryFor(MTK_DUALZOOM_REAL_MASTER);
      if (!entry.isEmpty()) {
        auto newMasterId = entry.itemAt(0, Type2Type<MINT32>());
        if (newMasterId != -1) {
          auto masterEntry = r_halMeta->entryFor(MTK_DUALZOOM_REAL_MASTER);
          if (!masterEntry.isEmpty() &&
              masterEntry.itemAt(0, Type2Type<MINT32>()) != newMasterId) {
            needUpdateMaster = true;
            masterEntry.clear();
            masterEntry.push_back(newMasterId, Type2Type<MINT32>());
            r_halMeta->update(MTK_DUALZOOM_REAL_MASTER, masterEntry);
          }
        }
      }
    }
    // sync2A master slave
    if (needUpdateMaster) {
      auto entry = processed_meta->entryFor(MTK_MULTI_CAM_SYNC2A_MASTER_SLAVE);
      if (!entry.isEmpty()) {
        auto sync2AEntry =
          r_halMeta->entryFor(MTK_MULTI_CAM_SYNC2A_MASTER_SLAVE);
        sync2AEntry.clear();
        for (MUINT i = 0; i < entry.count(); i++) {
          int32_t const& sensorId = entry.itemAt(i, Type2Type<MINT32>());
          sync2AEntry.push_back(sensorId, Type2Type<MINT32>());
        }
        r_halMeta->update(MTK_MULTI_CAM_SYNC2A_MASTER_SLAVE, sync2AEntry);
      }
    }
  }
  FUNCTION_TRACE_S_LV_BEGIN(frame.mbTraceDebug, "r_halMeta->burstWrite");
  r_halMeta->burstWrite([&](IMetadata::BurstEntry& entry) {
    if (!frame.mbEarlyDispatch) {
      entry.writeEntry<MINT32>(MTK_P1NODE_SENSOR_MODE,
                              frame.mpFrameJob->mSensorMode);
      entry.writeEntry<MINT32>(MTK_PIPELINE_FRAME_NUMBER,
                              frame.mpFrame->getFrameNo());
      entry.writeEntry<MINT32>(
          MTK_P1NODE_SENSOR_RAW_ORDER,
          static_cast<MINT32>(frame.mConfig->mSensorFormatOrder));
      // rss size
      {
        std::vector<MSize> vDstSize;
        auto itr = std::find(streamList.begin(), streamList.end(),
                            STREAM_IMG::OUT_ME);
        if (itr != streamList.end()) {
          auto& vStreamME =
              frameInfo->getStreamInfo(STREAM_IMG::OUT_ME);
          for (auto& stream : vStreamME) {
            auto id = stream.getStreamId();
            auto nodeId = frameJob->mStreamIdxMap.at(id);
            auto iter = frameJob->mResultImgInfoMap.find(nodeId);
            if (iter != frameJob->mResultImgInfoMap.end()) {
              auto& info = iter->second;
              vDstSize.push_back(info.dst_size);
            }  else {
              MY_LOGE("cannot find %d in mResultImgInfoMap", nodeId);
            }
          }
        }
        entry.writeEntries<MSize>(MTK_P1NODE_RSS_SIZE, vDstSize.data(),
                                  vDstSize.size());
      }
      // rrzo size/crop
      {
        NSCam::camsys::pipemgr::isp7::DataInfo* pInfo = nullptr;
        auto itr = std::find(streamList.begin(), streamList.end(),
                            STREAM_IMG::OUT_YUV);
        if (itr != streamList.end()) {
          std::vector<uint16_t> vec{NSCam::camsys::p1dma::YUV_R1,
                                    NSCam::camsys::p1dma::YUV_R3};
          for (auto& dma : vec) {
            if (frame.mConfig->mPortStreamIdMap.find(dma) !=
                frame.mConfig->mPortStreamIdMap.end()) {
              auto streamId = frame.mConfig->mPortStreamIdMap.at(dma);
              if (frameJob->mStreamIdxMap.find(streamId) !=
                  frameJob->mStreamIdxMap.end()) {
                auto nodeId = frameJob->mStreamIdxMap.at(streamId);
                auto iter = frameJob->mResultImgInfoMap.find(nodeId);
                if (iter != frameJob->mResultImgInfoMap.end()) {
                  pInfo = &iter->second;
                  break;
                }
              } else {
                continue;
              }
            } else {
              continue;
            }
          }
          if (pInfo != nullptr) {
            auto& info = *pInfo;
            entry.writeEntry<MRect>(MTK_P1NODE_BIN_CROP_REGION,
                                    info.crop_region);
            entry.writeEntry<MSize>(MTK_P1NODE_BIN_SIZE,
                                    frame.mpFrameJob->mTargetSensorSize);
            entry.writeEntry<MRect>(MTK_P1NODE_SCALAR_CROP_REGION,
                                    info.crop_region);
            entry.writeEntry<MRect>(MTK_P1NODE_DMA_CROP_REGION,
                                    info.crop_region);
            entry.writeEntry<MSize>(MTK_P1NODE_RESIZER_SIZE, info.dst_size);
          }
        }
      }
      // ISP HIDL timestamp
      if (frame.mpFrameJob->mIsMaster) {
        auto vTimestamp = frame.mpFrame->getTimestamps(sp1_helper->getOpenId());
        if (!vTimestamp.empty()) {
          entry.writeEntry<MINT64>(MTK_P1NODE_FRAME_EXP_TIMESTAMP,
                                  vTimestamp.front().sensor);
        }
      }
      // size/crop
      {
        std::unordered_map<StreamId_T, std::pair<MRect, MSize>> streamSizeTbl;
        std::vector<STREAM_IMG> vec{
          STREAM_IMG::OUT_ME,
          STREAM_IMG::OUT_YUV,
          STREAM_IMG::OUT_DRZB2N,
        };
        for (auto& tag : vec) {
          auto itr = std::find(streamList.begin(), streamList.end(), tag);
          if (itr != streamList.end()) {
            auto& vStream = frameInfo->getStreamInfo(tag);
            for (auto& stream : vStream) {
              auto id = stream.getStreamId();
              auto nodeId = frameJob->mStreamIdxMap.at(id);
              auto iter = frameJob->mResultImgInfoMap.find(nodeId);
              if (iter != frameJob->mResultImgInfoMap.end()) {
                auto& info = iter->second;
                streamSizeTbl[id] =
                  std::make_pair(info.crop_region, info.dst_size);
              }
            }
          }
        }
        CropAndDstSize2Meta(streamSizeTbl, entry);
      }
      // hdr blob imgo order
      {
        if (sp1_helper->mMaxVhdrExpNum > 1) {
          if (frame.mValidExpNum == 1) {
            entry.writeEntry<MUINT8>(MTK_HDR_BLOB_IMGO_ORDER,
                                     static_cast<MUINT8>(MTK_HDR_IMGO_NE));
          } else if (frame.mValidExpNum == 2) {
            std::array<MUINT8, 2> vHdrBlobOrder = {
              static_cast<MUINT8>(MTK_HDR_IMGO_NE),
              static_cast<MUINT8>(MTK_HDR_IMGO_SE)};
            entry.writeEntries<MUINT8>(MTK_HDR_BLOB_IMGO_ORDER,
                                       vHdrBlobOrder.data(),
                                       vHdrBlobOrder.size());
          } else if (frame.mValidExpNum == 3) {
            std::array<MUINT8, 3> vHdrBlobOrder = {
              static_cast<MUINT8>(MTK_HDR_IMGO_NE),
              static_cast<MUINT8>(MTK_HDR_IMGO_ME),
              static_cast<MUINT8>(MTK_HDR_IMGO_SE)};
            entry.writeEntries<MUINT8>(MTK_HDR_BLOB_IMGO_ORDER,
                                       vHdrBlobOrder.data(),
                                       vHdrBlobOrder.size());
          }
        }
      }
    }
    // ZOS callback mode, override info
    {
      if (frame.mpZoomOverrideP1Need &&
          frame.mpZoomOverrideP1Need->isZoomSettingOverride) {
        if (frame.mcallbackZOS == MTK_ZOOM_OVERRIDE_MODE_P1_CALLBACK_ALL ||
            (frame.mcallbackZOS == MTK_ZOOM_OVERRIDE_MODE_P1_CALLBACK_ZOOM_OUT
             && frame.mbOverrideP1Crop)) {
          entry.writeEntry<MINT32>(MTK_ZOOM_OVERRIDE_STATUS,
                                   MTK_ZOOM_OVERRIDE_STATUS_CALLBACK_BY_P1);
        }
        if (frame.mbOverrideP1Crop) {
          IMetadata::Memory zoomInfo;
          zoomInfo.resize(sizeof(Feature::ZoomOverrideMeta));
          if (zoomInfo.editArray() != nullptr) {
            ::memcpy(zoomInfo.editArray(),
                     &(frame.mpZoomOverrideP1Need->newMeta),
                     sizeof(Feature::ZoomOverrideMeta));
            entry.writeEntry<IMetadata::Memory>(MTK_ZOOM_OVERRIDE_INFO,
                                                zoomInfo);
          }
        }
        P1_DETAIL_LOGD(sp1_helper->mLogLevel,
              "ZoomOverride callbackMode:(%d) in halMeta already write meta",
              frame.mcallbackZOS);
      }
    }
    // for mtk hal
    entry.writeEntry<IMetadata>(MTK_POSTPROC_APP_RESULT, *processed_appMeta);
    // timestamp
    {
      if (frame.mIsLowLatency) {
        MINT64 timestamp_mono;
        MINT64 timestamp_boot;
        timestamp_mono = getNanosecondsByClockId(CLOCK_MONOTONIC);
        timestamp_boot = getNanosecondsByClockId(CLOCK_BOOTTIME);
        MINT64 timestamp = (sp1_helper->mTimestampSrc ==
                                    MTK_SENSOR_INFO_TIMESTAMP_SOURCE_REALTIME
                                ? timestamp_boot
                                : timestamp_mono);
        entry.writeEntry<MINT64>(MTK_P1NODE_FRAME_START_TIMESTAMP_LOW_LATENCY,
                                 timestamp);
      } else {
        std::vector<MINT64> vMonoTs;
        std::vector<MINT64> vBootTs;
        if (sp1_helper->mBatchNum > 1) {
          // find yuvo_r1 or yuvo_r3
          NSCam::camsys::pipemgr::isp7::NodeId nodeId =
              NSCam::camsys::pipemgr::isp7::NodeId::NODE_ID_UNKNOWN;
          std::vector<uint16_t> vec{NSCam::camsys::p1dma::YUV_R1,
                                    NSCam::camsys::p1dma::YUV_R3};
          for (auto& dma : vec) {
            if (frame.mConfig->mPortStreamIdMap.find(dma) !=
                frame.mConfig->mPortStreamIdMap.end()) {
              auto streamId = frame.mConfig->mPortStreamIdMap.at(dma);
              if (frameJob->mStreamIdxMap.find(streamId) !=
                  frameJob->mStreamIdxMap.end()) {
                nodeId = frameJob->mStreamIdxMap.at(streamId);
                break;
              } else {
                continue;
              }
            } else {
              continue;
            }
          }
          auto range = frame.mpFrameJob->mResultImgInfoMap.equal_range(nodeId);
          auto num = frame.mpFrameJob->mResultImgInfoMap.count(nodeId);
          vMonoTs.reserve(num);
          vBootTs.reserve(num);
          if (range.first != range.second) {
            for (auto iter = range.first; iter != range.second; ++iter) {
              vMonoTs.push_back(iter->second.timestamp_mono);
              vBootTs.push_back(iter->second.timestamp_boot);
            }
          } else {
            MY_LOGE("cannot find %d in mResultImgInfoMap", nodeId);
          }
        } else {
          auto& info = frame.mpFrameJob->mResultImgInfoMap.begin()->second;
          vMonoTs.push_back(info.timestamp_mono);
          vBootTs.push_back(info.timestamp_boot);
        }
        entry.writeEntries<MINT64>(MTK_P1NODE_FRAME_START_TIMESTAMP,
                                   vMonoTs.data(), vMonoTs.size());
        entry.writeEntries<MINT64>(MTK_P1NODE_FRAME_START_TIMESTAMP_BOOT,
                                   vBootTs.data(), vBootTs.size());
      }
      if (frame.mHdrHalMode != MTK_HDR_FEATURE_HDR_HAL_MODE_OFF) {
        if (sp1_helper->isEnableOdt()) {
          entry.writeEntry<MINT64>(MTK_VHDR_MULTIFRAME_TIMESTAMP,
                frame.mpFrameJob->timestamp_boot);
        } else {
          switch (sp1_helper->mExposureBase) {
            case camsys::camcoordinator::SYNC_EXP_BASE_SE:
            {
              entry.writeEntry<MINT64>(MTK_VHDR_MULTIFRAME_TIMESTAMP,
                frame.mpFrameJob->mHdrTimestamp.se);
              break;
            }
            case camsys::camcoordinator::SYNC_EXP_BASE_LE:
            {
              entry.writeEntry<MINT64>(MTK_VHDR_MULTIFRAME_TIMESTAMP,
                frame.mpFrameJob->mHdrTimestamp.le);
              break;
            }
            default:
            {
              P1_DETAIL_LOGD(sp1_helper->mLogLevel,
                  "Cannot get correct vhdr exposure base.");
              break;
            }
          }
        }
      }
    }
  });
  FUNCTION_TRACE_S_LV_END();
  // update fsc
  {
    NSCam::camsys::pipemgr::isp7::DataInfo* pInfo = nullptr;
    // [TWA] hard code to pass yuv r1 to FSC hal
    // If there is no R1, we try to use R3...
    if (sp1_helper->mpFSC != nullptr) {
      std::vector<uint16_t> vec{NSCam::camsys::p1dma::YUV_R1,
                                NSCam::camsys::p1dma::YUV_R3};
      for (auto& dma : vec) {
        if (frame.mConfig->mPortStreamIdMap.find(dma) !=
            frame.mConfig->mPortStreamIdMap.end()) {
          auto streamId = frame.mConfig->mPortStreamIdMap.at(dma);
          if (frameJob->mStreamIdxMap.find(streamId) !=
              frameJob->mStreamIdxMap.end()) {
            auto nodeId = frameJob->mStreamIdxMap.at(streamId);
            auto iter = frameJob->mResultImgInfoMap.find(nodeId);
            if (iter != frameJob->mResultImgInfoMap.end()) {
              pInfo = &iter->second;
              break;
            }
          } else {
            continue;
          }
        } else {
          continue;
        }
      }
      if (pInfo != nullptr) {
        auto& info = *pInfo;
        FUNCTION_TRACE_S_LV_BEGIN(frame.mbTraceDebug, "mpFSC->processResult");
        sp1_helper->mpFSC->processResult(
            info.crop_region, *control_appMeta.getMeta(),
            *control_meta.getMeta(), *r_appMeta,
            frame.mpFrame->getFrameNo(), info.dst_size,
            frameJob->timestamp_mono, r_halMeta);
        FUNCTION_TRACE_S_LV_END();
      }
    }
  }
  // update GyroMV
  P1_DETAIL_LOGD(sp1_helper->mLogLevel,
      "EnableGyroMV:%d, NeedMultiGyroMV:%d, IsMaster:%d",
      sp1_helper->mEnableGyroMV, sp1_helper->mbNeedMultiGyroMV,
      frame.mpFrameJob->mIsMaster);
  {
    if (sp1_helper->mEnableGyroMV &&
        (frame.mpFrameJob->mIsMaster || sp1_helper->mbNeedMultiGyroMV)) {
      MINT64 exposure = 0;
      if (!tryGetMetadata(processed_appMeta, MTK_SENSOR_EXPOSURE_TIME,
                          exposure)) {
        MY_LOGW("Cannot get MTK_SENSOR_EXPOSURE_TIME");
      }
      MINT32 uniqueKey = 0;
      if (!tryGetMetadata(control_meta.getMeta(), MTK_PIPELINE_UNIQUE_KEY,
                          uniqueKey)) {
        MY_LOGW("Cannot get MTK_PIPELINE_UNIQUE_KEY");
      }
      P1_DETAIL_LOGD(sp1_helper->mLogLevel, "calcGyroMV +++");
      std::vector<uint16_t> vec{NSCam::camsys::p1dma::YUV_R1,
                                NSCam::camsys::p1dma::YUV_R3};
      for (auto& dma : vec) {
        if (frame.mConfig->mPortStreamIdMap.find(dma) !=
            frame.mConfig->mPortStreamIdMap.end()) {
          auto streamId = frame.mConfig->mPortStreamIdMap.at(dma);
          if (frameJob->mStreamIdxMap.find(streamId) !=
              frameJob->mStreamIdxMap.end()) {
            auto nodeId = frameJob->mStreamIdxMap.at(streamId);
            auto iter = frameJob->mResultImgInfoMap.find(nodeId);
            if (iter != frameJob->mResultImgInfoMap.end()) {
              auto& info = iter->second;
              //
              const auto& gyroMVProviderMap = sp1_helper->mGyroMVProviderMap;
              if (gyroMVProviderMap.find(dma) !=
                  gyroMVProviderMap.end()) {
                NSCam::Utils::GyroMVReqData yuvData;
                yuvData.rrz_crop = info.crop_region;
                yuvData.rrz_scale = info.dst_size;
                yuvData.p1Port = dma;
                yuvData.sensorMode = frame.mpFrameJob->mSensorMode;
                yuvData.ukey = uniqueKey;
                yuvData.mwReqNo = frame.mpFrame->getRequestNo();
                yuvData.mwFrameNo = frame.mpFrame->getFrameNo();
                FUNCTION_TRACE_S_LV_BEGIN(frame.mbTraceDebug, "calcGyroMV");
#if MTKCAM_HW_NODE_LOG_LEVEL_DEFAULT > 2
                // Add calcGyromv timeBomb
                auto crKey{"CameraDevice function TIMEOUT, "
                  "key module: libcam.utils.sensorprovider.so"};
                auto tb = CAM_ULOG_TIMEBOMB_VERBOSE_CREATE(
                        Utils::ULog::MOD_P1NODE_BASIC,
                        crKey,
                        500, 1000, 1000,
                        "SensorProvider::calcGyroMV takes too long");
#endif
                gyroMVProviderMap.at(dma)->calcGyroMV(
                    sp1_helper->getOpenId(),
                    exposure,
                    frameJob->timestamp_boot,
                    yuvData,
                    frame.gyroSensorData,
                    frame.oisSensorData);
                FUNCTION_TRACE_S_LV_END();
              }
              //
              continue;
            }
          } else {
            continue;
          }
        } else {
          continue;
        }
      }
      //
      P1_DETAIL_LOGD(sp1_helper->mLogLevel, "calcGyroMV ---");
    }
  }
  FUNCTION_TRACE_S_LV_END();
  return 0;
}

int32_t S_Deque::dumpImageBuffer(Frame& frame,
                                 std::shared_ptr<SubFrame>& sub) const {
  MINT32 currentDumpProp = ::NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.p1.pureraw_dump", 0);
  auto vImg = frame.mpFrameJob->mvImgSetting;
  auto sp1_helper = frame.mwp1_helper.lock();
  if (unlikely(sp1_helper == nullptr)) {
    MY_LOGE("P1NodeImp instance is expired!");
    return -EINVAL;
  }
  if (sp1_helper->mPrevDumpProp != currentDumpProp) {
    if (currentDumpProp == 0) {
      sp1_helper->mPrevDumpProp = 0;
      sp1_helper->mIndexRawDump = 0;
      sp1_helper->mContinueDumpCount = 0;
    } else if (currentDumpProp < 0) {
      sp1_helper->mIndexRawDump = (MUINT32)(-currentDumpProp);
    } else if (currentDumpProp > 0) {
      sp1_helper->mContinueDumpCount = (MUINT32)currentDumpProp;
    }
    sp1_helper->mPrevDumpProp = currentDumpProp;
  }
  if (sub->getFrameNo() <= sp1_helper->mIndexRawDump ||
      sp1_helper->mContinueDumpCount > 0) {
    if (sp1_helper->mContinueDumpCount > 0) {
      sp1_helper->mContinueDumpCount--;
    }
    for (auto img : vImg) {
      char filename[256] = {0};
      std::string extension("");
      switch (img.type) {
        case STREAM_IMG::OUT_FULL_RAW:
        case STREAM_IMG::OUT_FULL_SEAMLESS:
        case STREAM_IMG::OUT_CAMSV:
        case STREAM_IMG::OUT_DRZB2N:
          extension += "raw";
          break;
        case STREAM_IMG::OUT_YUV:
        case STREAM_IMG::OUT_ME:
          extension += "yuv";
          break;
        default:
          extension += "unknown";
          break;
      }
      if (unlikely(
              0 >
              snprintf(
                  filename, sizeof(filename),
                  "/data/vendor/raw/p1_%d_%d_%d_-PW_%04dx%04d_%04d_%d_%d.%s",
                  sub->getFrameNo(), sp1_helper->getOpenId(), img.node_id,
                  img.buf->getImgSize().w, img.buf->getImgSize().h,
                  static_cast<int>(img.buf->getBufStridesInBytes(0)),
                  frame.mConfig->mSensorFormatOrder, img.sub_idx,
                  extension.c_str()))) {
        MY_LOGW("snprintf failed");
      }
      img.buf->saveToFile(filename);
      MY_LOGD("save to file: %s", filename);
    }
  }
  return 0;
}

// EStage_T::EStage_P1_RGBWM and EStage_T::EStage_P1_W are declared in
// ParameterDB.mt6985_intermediates\tuning_mapping
// So we use SFINAE as workaround for cross-platform running
template <typename T = EStage_T, typename U, typename V>
static auto eStageParam_RGBWM(const U& param, const V listener)
-> decltype(T::EStage_P1_RGBWM, bool()) {
  return NDDUtil::processNDD(param, T::EStage_P1_RGBWM, listener);
}
template <typename... Args>
static bool eStageParam_RGBWM(Args...) {
  static_assert(sizeof...(Args) == 2);
  MY_LOGW("EStage_P1_RGBWM is not declared");
  return false;
}
template <typename T = EStage_T, typename U, typename V>
static auto eStageParam_W(const U& param, const V listener)
-> decltype(T::EStage_P1_W, bool()) {
  return NDDUtil::processNDD(param, T::EStage_P1_W, listener);
}
template <typename... Args>
static bool eStageParam_W(Args...) {
  static_assert(sizeof...(Args) == 2);
  MY_LOGW("EStage_P1_W is not declared");
  return false;
}
template <typename T = EStage_T, typename U>
static auto setDataStage(U& data)
-> decltype(T::EStage_P1_RGBWM, void()) {
  data.stage = T::EStage_P1_RGBWM;
}
template <typename... Args>
static void setDataStage(Args...) {
  static_assert(sizeof...(Args) == 1);
  MY_LOGW("EStage_P1_RGBWM is not declared");
}

int32_t S_Deque::dumpNDD(Frame& frame) const {
  std::ostringstream oss,
      *pOss =
          ((frame.mConfig->mLogLevel >= PERFRAME_LOG_LEVEL) ? &oss : nullptr);
  auto frameInfo = frame.mvSubFrm[0]->getFrameInfo();
  IMetadata* metaInHal =
      frameInfo->getMetaPtr(STREAM_META::IN_HAL);
  if (!metaInHal) {
    MY_LOGE("null in-hal meta");
    return -EINVAL;
  }
  auto sp1_helper = frame.mwp1_helper.lock();
  if (unlikely(sp1_helper == nullptr)) {
    MY_LOGE("p1_helper is expired!");
    return -EINVAL;
  }
  if (unlikely(frame.mpFrameJob == nullptr)) {
    MY_LOGE("mpFrameJob is nullptr");
    return -EINVAL;
  }
  if (unlikely(frame.mpFrame == nullptr)) {
    MY_LOGE("mpFrame is nullptr");
    return -EINVAL;
  }
  if (pOss) {
    (*pOss) << "[Cam::" << sp1_helper->getOpenId() << "] F:"
            << frame.mpFrame->getFrameNo() << " R:"
            << frame.mpFrame->getRequestNo();
  }
  auto sensorId =
      static_cast<NSCam::TuningUtils::eSensorId>(sp1_helper->getOpenId());
  auto vhdrType = TYPE_NONE;
  if (frame.mHdrHalMode == MTK_HDR_FEATURE_HDR_HAL_MODE_OFF) {
    vhdrType = TYPE_VHDR_OFF;
  } else if (frame.mHdrHalMode & MTK_HDR_FEATURE_HDR_HAL_MODE_STAGGER) {
    if (frame.mbDolFusEnable) {
      vhdrType = TYPE_STAGGER;
    } else {
      vhdrType = TYPE_FUS_OFF;
    }
  } else if (frame.mHdrHalMode &
    MTK_HDR_FEATURE_HDR_HAL_MODE_MSTREAM_CAPTURE_PREVIEW) {
    vhdrType = TYPE_MSTREAM;
  } else if (frame.mHdrHalMode &
    MTK_HDR_FEATURE_HDR_HAL_MODE_DCG_SENSOR_MERGE_12BIT) {
    vhdrType = TYPE_DCG_SENSOR_MERGE_12BIT;
  } else if (frame.mHdrHalMode &
    MTK_HDR_FEATURE_HDR_HAL_MODE_DCG_SENSOR_MERGE_14BIT) {
    vhdrType = TYPE_DCG_SENSOR_MERGE_14BIT;
  } else if (frame.mHdrHalMode &
    MTK_HDR_FEATURE_HDR_HAL_MODE_DCG_AP_MERGE) {
    vhdrType = TYPE_DCG_AP_MERGE;
  } else if (frame.mHdrHalMode & MTK_HDR_FEATURE_HDR_HAL_MODE_LBMF) {
    vhdrType = TYPE_LBMF;
  }
  auto vImg = frame.mpFrameJob->mvImgSetting;

  frame.mNddStreamNum = std::count_if(vImg.cbegin(), vImg.cend(),
    [](ImageSetting setting) {
      return setting.type == STREAM_IMG::OUT_FULL_RAW;
    });
  if (frame.mNddStreamNum == 0)
    frame.mbNotifyErase = true;

  for (auto map : nddDumpMap) {
    if (auto id = NSCam::camsys::p1dma::mapStreamPort(map.first);
              id != NSCam::camsys::pipemgr::isp7::NODE_ID_UNKNOWN) {
      for (auto img : vImg) {
        if (img.node_id == id) {
          bool submitted = false;
          NDDUtil::NDDparam param = {
              .sensorId = sensorId,
              .buf = img.buf,
              .meta = metaInHal,
              .vhdrType = vhdrType,
              .vecExp = frame.mvSensorExp,
              .vecBufferIdx = frame.mvSensorBufferIdx,
              .validNum = frame.mbVhdrFusEnable ? frame.mValidExpNum : 1,
              .maxExp = sp1_helper->mMaxVhdrExpNum,
              .sub_idx = img.sub_idx,
              .dma = map.first,
              .cell = sp1_helper->getNCellNum(frame.mpFrameJob->mSensorMode),
              .sensorMode = static_cast<int>(frame.mpFrameJob->mSensorMode)};
          if (img.type == STREAM_IMG::OUT_FULL_RAW) {
            param.IsImgo = true;
          }
          int fd = img.buf->getFD(0);
          auto nodeid = img.node_id;
          auto inFlightMgr = sp1_helper->mInFlightMgr;
          switch (sp1_helper->mRGBWOutputMode) {
            case MTK_SENSOR_RGBW_OFF:
            case MTK_SENSOR_RGBW_MERGED:
              submitted =
                  NDDUtil::processNDD(param, EStage_T::EStage_P1,
                                      inFlightMgr.get());
              break;
            case MTK_SENSOR_RGBW_DUAL:
              if (id == NSCam::camsys::pipemgr::isp7::NODE_ID_MAIN_STREAM) {
                // for VHDR + RGBW dual = NE/NE/SE/SE (0/0/1/1)
                param.sub_idx = img.sub_idx / 2;
                if (img.sub_idx % 2 == 0) {
                  submitted = eStageParam_RGBWM(param, inFlightMgr.get());
                } else if (img.sub_idx % 2 == 1) {
                  submitted = eStageParam_W(param, inFlightMgr.get());
                }
              } else {
                submitted = eStageParam_RGBWM(param, inFlightMgr.get());
              }
              break;
            default:
              MY_LOGW("Cannot get MTK_SENSOR_RGBW_MODE");
          }
          if (pOss && submitted) {
            (*pOss) << " nodeid(" << nodeid << "),FD(" << fd << ")";
          }
          if (!submitted && param.IsImgo)
            frame.mbNotifyErase = true;
        }
      }
    }
  }
  // Last buffer release or dump fail, need to notify InFlightMgr erase Frame.
  if (frame.mbNotifyErase) {
    frame.mbIsNddDone = true;
  }
  if (frame.mpFrameJob->mopP1Reg) {
    eCategory category;
    NddData data;
    INdd* ins = INdd::getInstance();
    ins->query_ndd_info(*metaInHal, category, data);
    data.sensorId = sensorId;
    switch (sp1_helper->mRGBWOutputMode) {
      case MTK_SENSOR_RGBW_OFF:
      case MTK_SENSOR_RGBW_MERGED:
        data.stage = EStage_T::EStage_P1;
        break;
      case MTK_SENSOR_RGBW_DUAL:
        setDataStage(data);
        break;
      default:
        MY_LOGW("Cannot get MTK_SENSOR_RGBW_MODE");
    }
    auto& vReg = *frame.mpFrameJob->mopP1Reg;
    IMetadata* metaOutHal = frameInfo->getMetaPtr(STREAM_META::OUT_HAL);
    if (metaOutHal) {
      ins->push_buffer(category, eModule::kREG_P1, data,
                     reinterpret_cast<void*>(vReg.data()),
                     vReg.size(), *metaOutHal);
      if (pOss) (*pOss) << " P1RegDump size(" << vReg.size() << "), cap("
                        << vReg.capacity() << ")";
    }
  }
  MY_LOGD_IF(pOss, "%s", pOss->str().c_str());
  return 0;
}

int32_t S_Deque::drawLine(Frame& frame) const {
  auto& vImg = frame.mpFrameJob->mvImgSetting;
  auto sp1_helper = frame.mwp1_helper.lock();
  if (unlikely(sp1_helper == nullptr)) {
    MY_LOGE("P1NodeImp instance is expired!");
    return -EINVAL;
  }
  for (auto& img : vImg) {
    if ((frame.mConfig->mDebugScanLineMask & DRAWLINE_PORT_YUVO &&
         img.type == STREAM_IMG::OUT_YUV) ||
        (frame.mConfig->mDebugScanLineMask & DRAWLINE_PORT_IMGO &&
         (img.type == STREAM_IMG::OUT_FULL_RAW ||
          img.type == STREAM_IMG::OUT_FULL_SEAMLESS ||
          img.type == STREAM_IMG::OUT_CAMSV))) {
      frame.mConfig->mpDebugScanLine->drawScanLine(
          img.buf->getImgSize().w, img.buf->getImgSize().h,
          reinterpret_cast<void*>(img.buf->getBufVA(0)),
          img.buf->getBufSizeInBytes(0), img.buf->getBufStridesInBytes(0));
    }
  }
  return 0;
}

int32_t S_Drop::prepare(Frame& frame) const {
  frame.setStatus(Frame::STATUS::DROP);
  auto sp1_helper = frame.mwp1_helper.lock();
  if (unlikely(sp1_helper == nullptr)) {
    MY_LOGE("P1NodeImp instance is expired!");
    return -EINVAL;
  }
  for (size_t i = 0; i < frame.mvSubFrm.size(); i++) {
    auto& sub = frame.mvSubFrm[i];
    auto info = sub->getFrameInfo();
    info->updateStatus(FrameInfo::STATUS::FAILED);
    if (frame.mbEarlyDispatch && frame.mbReleaseDone)
      info->releaseMetaInfo(false, true);
    else
      info->releaseMetaInfo(false, false);
    info->releaseStreamInfo();
    IStreamBufferSet& rStreamBufferSet = frame.mpFrame->getStreamBufferSet();
    {
#if MTKCAM_HW_NODE_LOG_LEVEL_DEFAULT > 2
      auto tb = CAM_ULOG_TIMEBOMB_VERBOSE_CREATE(
              Utils::ULog::MOD_P1NODE_BASIC,
              "Pipeline::applyRelease",
              1500, 3000, 3000,
              "Pipeline::applyRelease takes too long");
#endif
      rStreamBufferSet.applyRelease(sp1_helper->getNodeId());
    }
  }
  return 0;
}

int32_t S_Drop::execute(Frame& frame) const {
  frame.mIsReprocessed = false;
  if (frame.mbEarlyDispatch)
    frame.mbIsDrop = true;
  frame.setState(&instance<S_Deliver>);
  return 0;
}

int32_t S_Flush::prepare(Frame& frame) const {
  FUNCTION_TRACE_NAME("P1-S_Flush::prepare");
  auto sp1_helper = frame.mwp1_helper.lock();
  if (unlikely(sp1_helper == nullptr)) {
    MY_LOGE("P1NodeImp instance is expired!");
    return -EINVAL;
  }
  for (size_t i = 0; i < frame.mvSubFrm.size(); i++) {
    auto& sub = frame.mvSubFrm[i];
    auto info = sub->getFrameInfo();
    info->updateStatus(FrameInfo::STATUS::FAILED);
    if (frame.mbEarlyDispatch && frame.mbReleaseDone)
      info->releaseMetaInfo(false, true);
    else
      info->releaseMetaInfo(false, false);
    info->releaseStreamInfo();
    IStreamBufferSet& rStreamBufferSet = frame.mpFrame->getStreamBufferSet();
    {
#if MTKCAM_HW_NODE_LOG_LEVEL_DEFAULT > 2
      auto tb = CAM_ULOG_TIMEBOMB_VERBOSE_CREATE(
              Utils::ULog::MOD_P1NODE_BASIC,
              "Pipeline::applyRelease",
              1500, 3000, 3000,
              "Pipeline::applyRelease takes too long");
#endif
      rStreamBufferSet.applyRelease(sp1_helper->getNodeId());
    }
  }
  return 0;
}

int32_t S_Flush::execute(Frame& frame) const {
  FUNCTION_TRACE_NAME("P1-S_Flush::execute");
  frame.mIsReprocessed = false;
  if (frame.mbEarlyDispatch)
    frame.mbIsDrop = true;
  frame.setState(&instance<S_Deliver>);
  return 0;
}

int32_t S_Deliver::prepare(Frame& frame) const {
  FUNCTION_TRACE_S_LV_BEGIN(frame.mbTraceDebug, "P1-S_Deliver::prepare");
  auto sp1_helper = frame.mwp1_helper.lock();
  P1_DETAIL_LOGD(sp1_helper->mLogLevel,
              "[Cam::%d] f(%d) mbEarlyDispatch(%d) mbIsDrop(%d)",
              sp1_helper->getOpenId(), frame.Id(), frame.mbEarlyDispatch,
              frame.mbIsDrop);
  if (frame.mbEarlyDispatch && !frame.mbIsDrop) {
    frame.setStatus(Frame::STATUS::DEQ);
  } else {
    frame.setStatus(Frame::STATUS::END);
  }
  if (unlikely(sp1_helper == nullptr)) {
    MY_LOGE("P1NodeImp instance is expired!");
    return -EINVAL;
  }
  // if reprocess happened, need to release streambuffer first
  if (frame.mIsReprocessed) {
    for (size_t i = 0; i < frame.mvSubFrm.size(); i++) {
      auto& sub = frame.mvSubFrm[i];
      auto info = sub->getFrameInfo();
      info->updateStatus(FrameInfo::STATUS::OK);
      info->releaseMetaInfo(false, false);
      info->releaseStreamInfo();
      IStreamBufferSet& rStreamBufferSet = frame.mpFrame->getStreamBufferSet();
      {
#if MTKCAM_HW_NODE_LOG_LEVEL_DEFAULT > 2
        auto tb = CAM_ULOG_TIMEBOMB_VERBOSE_CREATE(
              Utils::ULog::MOD_P1NODE_BASIC,
              "Pipeline::applyRelease",
              1500, 3000, 3000,
              "Pipeline::applyRelease takes too long");
#endif
        rStreamBufferSet.applyRelease(sp1_helper->getNodeId());
      }
    }
  }
  if (frame.mbEarlyDispatch && !frame.mbIsDrop) {
    for (size_t i = 0; i < frame.mvSubFrm.size(); i++) {
      auto& sub = frame.mvSubFrm[i];
      generatePartialHalMeta(frame, sub);
      if (frame.mvSubFrm[i]->getReqType() == REQ_TYPE::TYPE_OPAQUE_OUT) {
        generateOpaqueBuffer(sub, i);
      }
      std::size_t earlyHalMetaCount =
          sub->getFrameInfo()
              ->getMetaInfo(STREAM_META::OUT_EARLY_HAL)
              .getMeta()
              ->count();
      P1_DETAIL_LOGD(sp1_helper->mLogLevel,
                    "[S_Deliver] F(%d) Early Halmeta count:%zu",
                    frame.Id(), earlyHalMetaCount);
      auto info = sub->getFrameInfo();
      info->updateStatus((frame.mIsStreamAcquired) ? FrameInfo::STATUS::OK
                                              : FrameInfo::STATUS::FAILED);
      info->releaseMetaInfo(true);
      IStreamBufferSet& rStreamBufferSet = frame.mpFrame->getStreamBufferSet();
      rStreamBufferSet.applyRelease(sp1_helper->getNodeId(), true);
      frame.mbReleaseDone = true;
    }
  }
  FUNCTION_TRACE_S_LV_END();
  return 0;
}

int32_t S_Deliver::execute(Frame& frame) const {
  FUNCTION_TRACE_S_LV_BEGIN(frame.mbTraceDebug, "P1-S_Deliver::execute");
  auto sp1_helper = frame.mwp1_helper.lock();
  if (unlikely(sp1_helper == nullptr)) {
    MY_LOGE("P1NodeImp instance is expired!");
    return -EINVAL;
  }
  if (frame.mbEarlyDispatch && !frame.mbIsDrop) {
    frame.setState(&instance<S_EarlyDispatch_Deque>);
  }
  FUNCTION_TRACE_S_LV_END();
  return 0;
}

int32_t S_Store::execute(Frame& frame) const {
  FUNCTION_TRACE_NAME("P1-S_Store::execute");
  auto sp1_helper = frame.mwp1_helper.lock();
  if (unlikely(sp1_helper == nullptr)) {
    MY_LOGE("p1_helper is expired!");
    return -EINVAL;
  }
  int32_t ret = 0;
  auto& inFlightMgr = sp1_helper->mInFlightMgr;
  auto spFrame = inFlightMgr->getFrame(ACTION::READY);
  if (spFrame && frame.Id() != spFrame->Id()) {
    P1_PERFRAME_LOGD(sp1_helper->mLogLevel, "[Cam::%d] Drop f:%d",
                    sp1_helper->getOpenId(), spFrame->Id());
    spFrame->switchToDrop(true);
    sp1_helper->notifyDrop(*spFrame);
  }
  if (sp1_helper->mpCamCtrl && sp1_helper->mpCamCtrl->available()) {
    P1_PERFRAME_LOGD(sp1_helper->mLogLevel, "[Cam::%d] TryEnQ f:%d",
                    sp1_helper->getOpenId(), frame.Id());
    if (unlikely(frame.mpFrameJob == nullptr)) {
      MY_LOGE("mpFrameJob is null");
      return -EINVAL;
    }
    frame.setStatus(Frame::STATUS::ENQ);
    S_Queue::prepareTryEnQ(frame.mpFrameJob, frame.mvSubFrm);
    ret = sp1_helper->hardwareOps_try_enque(frame.mpFrameJob, frame);
    if (ret == 0)
      frame.setState(&instance<S_Enque>);
  } else {
    P1_PERFRAME_LOGD(sp1_helper->mLogLevel, "[Cam::%d] Store f:%d",
                    sp1_helper->getOpenId(), frame.Id());
    frame.setStatus(Frame::STATUS::READY);
    inFlightMgr->updateFrame(frame.Id());
    inFlightMgr->dump();
  }

  return 0;
}

};  // namespace NSP1Node
};  // namespace pipeline
};  // namespace v3
};  // namespace NSCam
