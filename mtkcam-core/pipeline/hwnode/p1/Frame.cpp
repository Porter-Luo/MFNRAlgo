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

#include "./include/Frame.h"

#include <memory>
#include <unordered_map>
#include <utility>
#include <vector>

#include "./include/FrameState.h"
#include "./include/InFlightFrameManager.h"
#include "./include/P1Common.h"
#include "./include/P1ImageStreamInfo.h"
#include "./include/P1NodeImp.h"
#include "mtkcam-core/pipeline/utils/P1/P1NddUtils.h"

using NSCam::v3::pipeline::IPipelineCallback;
using NSCam::camsys::pipemgr::isp7::DataInfo;
using NSCam::camsys::camctrl::CAM_CTRL_REPLY_MODE;
using NSCam::Feature::ZoomOverrideRequest;

namespace NSCam {
namespace v3 {
namespace pipeline {
namespace NSP1Node {

/*
    evaluate frame type
*/
int32_t Frame::evaluateFrame(FrameConfigParam const& param) {
  std::lock_guard<std::mutex> l(frmLock);
  mConfig = param.config;
  mpFrame = param.pFrame;
  mwp1_helper = param.p1_helper;
  auto pP1helper = param.p1_helper.lock();
  if (pP1helper) {
    mbTraceDebug = pP1helper->mbTraceDebug;
  }
  mBatchNum = param.batchNum;
  mBurstNum = param.burstNum;
  mUniqueId.store(param.id, std::memory_order_release);
  mOptPreqCnt = param.optPreqCnt;
  mIsLowLatency = param.isLowLatency;
  mbEarlyDispatch = param.isEarlyDispatch;

  if (unlikely(mpFrameJob == nullptr)) {
    MY_LOGE("mpFrameJob is nullptr");
    return -EINVAL;
  }

  mpFrameJob->mQid = param.id;
  mpFrameJob->mRid = mpFrame->getRequestNo();

  mpFrameJob->mSensorMode = param.sensorMode;
  if (pP1helper) {
    mpFrameJob->mTargetSensorSize = pP1helper->mSensorParams.size;
  } else {
    MY_LOGE("mwp1_helper expired");
  }

  mIsReprocessed = mpFrame->isReprocessFrame();

  return 0;
}

/*
    initialate Queue state
*/
void Frame::initState() {
  FUNCTION_TRACE_S_LV_BEGIN(mbTraceDebug, "P1-initState");
  auto p1 = mwp1_helper.lock();
  if (p1 != nullptr) {
    auto& inFlightMgr = p1->mInFlightMgr;
    inFlightMgr->registerFrame(shared_from_this());
    inFlightMgr->dump();
  }
  setState(&FrameState::instance<S_Queue>);
  FUNCTION_TRACE_S_LV_END();
}

/*
    generate SubFrame and initialate the state to Queue state
*/
void Frame::parseFrame() {
  FUNCTION_TRACE_S_LV_BEGIN(mbTraceDebug, "P1-parseFrame");
  std::lock_guard<std::mutex> l(frmLock);
  mvSubFrm.reserve(mBurstNum);
  for (int i = 0; i < mBurstNum; i++) {  // mBurstNum should be 1
    mvSubFrm.push_back(std::make_shared<SubFrame>(mwp1_helper, mpFrame, i,
                                                  shared_from_this()));
  }
  initState();
  FUNCTION_TRACE_S_LV_END();
}

int32_t Frame::handleAction(bool update, bool init) {
  std::lock_guard lock(mActionMtx);
  auto p1 = mwp1_helper.lock();
  if (p1 == nullptr) {
    return -1;
  }
  auto& inFlightMgr = p1->mInFlightMgr;
  int32_t ret = performAction();
  if (init) {
    if (ret != 0) {
      {
        std::lock_guard<std::mutex> l(frmLock);
        drop();
      }
    } else if (!mIsReprocessed) {
      if (mOptPreqCnt.second) {
        ret = performAction();
      } else if (mbIsStored) {
        ret = performAction();
        update = false;
      } else {  // normal
        update = false;
      }
    }
    if (mbIsDropFrame) {
      {
        std::lock_guard<std::mutex> l(frmLock);
        drop();
      }
      update = true;
    }
  }
  if (update) {
    inFlightMgr->updateFrame(Id());
    inFlightMgr->dump();
  }
  if (mbNeedNotifyFrame && mpFrame) {
    using SensorResultType = IPipelineCallback::SensorResult::SensorResultType;
    SensorResultType cbType = SensorResultType::kNone;
    if (mSensorStatus == MTK_P1_SENSOR_STATUS_STREAMING ||
        mStreamingMode == MTK_MULTICAM_SENSOR_STREAMING_ON ||
        mLowFpsMode == MTK_MULTICAM_LOW_FPS_TRANSISTION_LOW_TO_HIGH) {
      cbType = SensorResultType::kResumeDone;
      {
        std::unique_lock<std::mutex> l(p1->mNotifyResumeLock);
        FUNCTION_TRACE_BEGIN("wait for 1st sof");
        MY_LOGD("Cam::%d wait for resume done +++", p1->getOpenId());
        p1->mNotifyResumecv.wait(l, [&]{return p1->mReadyNotifyResume ||
                                               p1->isEnableOdt();});
        MY_LOGD("Cam::%d wait for resume done ---", p1->getOpenId());
        FUNCTION_TRACE_END();
      }
      FUNCTION_TRACE_BEGIN("CamCtrl-waitResumeOK");
      if (likely(p1->mpCamCtrl))
        p1->mpCamCtrl->waitResumeOK(p1->getOpenId(), mpFrame->getFrameNo());
      p1->mDisablePipelineCb = false;
      p1->requestSubmission();
      FUNCTION_TRACE_END();
    } else if (mSensorStatus == MTK_P1_SENSOR_STATUS_HW_STANDBY ||
               mSensorStatus == MTK_P1_SENSOR_STATUS_HW_STANDBY_KICK) {
      cbType = SensorResultType::kSuspendDone;
      p1->resetGyroMV();
    } else if (mStreamingMode == MTK_MULTICAM_SENSOR_STREAMING_OFF ||
               mStreamingMode == MTK_MULTICAM_SENSOR_STREAMING_OFF_ABORT) {
      cbType = SensorResultType::kSuspendDone;
      p1->resetGyroMV();
      p1->setLaunchState(LAUNCH_STATE::ACTIVE_SENSOR_STOP);
      {
        std::lock_guard<std::mutex> l(p1->mSwitchLock);
        p1->mReadySwitch = true;
      }
      p1->mSwitchcv.notify_one();
      MY_LOGD("Cam::%d raw switch off", p1->getOpenId());
    } else {
      MY_LOGA("invalid type of notify frame");
    }
    auto cb = mpFrame->getPipelineNodeCallback();
    if (cb) {
      FUNCTION_TRACE_BEGIN("Pipeline-onSensorResult");
      cb->onSensorResult(
        IPipelineCallback::SensorResult {
          .requestNo = mpFrame->getRequestNo(),
          .nodeId = p1->getNodeId(),
          .sensorId = static_cast<uint32_t>(p1->getOpenId()),
          .cbType = cbType});
      FUNCTION_TRACE_END();
    }
    mbNeedNotifyFrame = false;
    MY_LOGD("Cam::%d onSensorResult cb: req(%d) node(%ld) cbType(%d)",
            p1->getOpenId(), mpFrame->getRequestNo(), p1->getNodeId(),
            cbType);
  }
  return ret;
}

void Frame::switchToDrop(bool update) {
  std::lock_guard lock(mActionMtx);
  {
    std::lock_guard<std::mutex> l(frmLock);
    drop();
  }
  if (update) {
    auto p1 = mwp1_helper.lock();
    if (p1 == nullptr) {
      return;
    }
    auto& inFlightMgr = p1->mInFlightMgr;
    inFlightMgr->updateFrame(Id());
    inFlightMgr->dump();
  }
}

/*
    collect request stream set and acquire the stream
*/
MBOOL Frame::evaluateStream(void) {
  FUNCTION_TRACE_S_LV_BEGIN(mbTraceDebug, "Frame::evaluateStream");
  auto appframe = mpFrame.get();
  if (unlikely(appframe == nullptr)) {
    return false;
  }
  auto pStreamInfoSet = appframe->getStreamInfoSets();
  if (unlikely(pStreamInfoSet == nullptr)) {
    MY_LOGE("getStreamInfoSets failed");
    return -EINVAL;
  }
  auto toImageStreamInfo = [&pStreamInfoSet](auto streamId) {
    auto it = pStreamInfoSet->image.find(streamId);
    return (it != pStreamInfoSet->image.end()) ? it->second : nullptr;
  };
  auto toMetaStreamInfo = [&pStreamInfoSet](auto streamId) {
    auto it = pStreamInfoSet->meta.find(streamId);
    return (it != pStreamInfoSet->meta.end()) ? it->second : nullptr;
  };

  IPipelineFrame::IOMaps rIOMapSet;
  auto sp1_helper = mwp1_helper.lock();
  if (unlikely(sp1_helper == nullptr)) {
    MY_LOGE("P1NodeImp instance is expired");
    return false;
  }
  if (unlikely(0 != appframe->queryNodeIOMaps(sp1_helper->getNodeId(),
                                              &rIOMapSet))) {
    MY_LOGE("queryNodeIOMaps failed");
    return false;
  }

  auto& imageIOMapSet = rIOMapSet.image;
  if (unlikely(imageIOMapSet.empty())) {
    MY_LOGW("No imageIOMap in frame");
    return false;
  }

  auto& metaIOMapSet = rIOMapSet.meta;
  if (unlikely(metaIOMapSet.empty())) {
    MY_LOGW("no metaIOMap in frame");
    return false;
  }
  SubFrame::reqStreamSet reqSet;
  // image
  auto setupImage = [this, &sp1_helper, &reqImgMap = reqSet.img,
      &toImageStreamInfo](auto streamId) {
    auto it = mConfig->mStreamIdImgMap.find(streamId);
    if (unlikely(it == mConfig->mStreamIdImgMap.end())) {
      MY_LOGE("get mismatch streamId: (%#" PRIx64 ")", streamId);
      sp1_helper->triggerP1db(DB_MW_INVALID_OPERATION_STREAM);
      return;
    }
    auto streamTag = it->second;
    reqImgMap.try_emplace(streamTag).first->second.push_back(
        std::make_shared<P1ImageStreamInfo>(
          toImageStreamInfo(streamId), streamTag));
  };
  for (const auto& imageIOMap : imageIOMapSet) {
    for (auto streamId : imageIOMap.in) {
      setupImage(streamId);
    }
    for (auto streamId : imageIOMap.out) {
      setupImage(streamId);
    }
  }
  // Meta
  auto setupMeta = [this, &sp1_helper, &reqSet, &toMetaStreamInfo](
      auto streamId) {
    auto it = mConfig->mStreamIdMetaMap.find(streamId);
    if (unlikely(it == mConfig->mStreamIdMetaMap.end())) {
      MY_LOGE("get mismatch streamId: (%#" PRIx64 ")", streamId);
      sp1_helper->triggerP1db(DB_MW_INVALID_OPERATION_STREAM);
      return;
    }
    reqSet.meta.emplace(it->second,
        toMetaStreamInfo(streamId));
  };
  for (const auto& metaIOMap : metaIOMapSet) {
    for (auto streamId : metaIOMap.in) {
      setupMeta(streamId);
    }
    for (auto streamId : metaIOMap.out) {
      setupMeta(streamId);
    }
  }
  for (auto& pSubFrm : mvSubFrm) {
    pSubFrm->evaluateReqType(reqSet);
    auto ret = pSubFrm->buildFrameInfo(reqSet);
    if (ret != 0)
      return false;
  }
  FUNCTION_TRACE_F_END();
  return true;
}

template <typename T = EStage_T, typename U>
static auto eStageParam_RGBWM(U& param)
-> decltype(T::EStage_P1_RGBWM, MINT32()) {
  return ODTUtil::getFilePath(param, T::EStage_P1_RGBWM);
}
template <typename... Args>
static bool eStageParam_RGBWM(Args...) {
  static_assert(sizeof...(Args) == 1);
  MY_LOGW("EStage_P1_RGBWM is not declared");
  return false;
}
template <typename T = EStage_T, typename U>
static auto eStageParam_W(U& param)
-> decltype(T::EStage_P1_W, MINT32()) {
  return ODTUtil::getFilePath(param, T::EStage_P1_W);
}
template <typename... Args>
static bool eStageParam_W(Args...) {
  static_assert(sizeof...(Args) == 1);
  MY_LOGW("EStage_P1_W is not declared");
  return false;
}

void Frame::onDeviceTuning() {
  auto sp1_helper = mwp1_helper.lock();
  if (unlikely(sp1_helper == nullptr)) {
    MY_LOGE("P1NodeImp instance is expired!");
    return;
  }
  auto frameInfo = mvSubFrm[0]->getFrameInfo();
  IMetadata* metaInHal =
      frameInfo->getMetaInfo(STREAM_META::IN_HAL).getMeta();
  auto sensorId = sp1_helper->getOpenId();
  [[maybe_unused]] MINT32 odtExpNum = 0;
  // get odt filename
  auto odtHdrHalMode = sp1_helper->mCfgHdrHalMode;
  bool odtDolFus = true;
  bool isSEFirst = false;
  ODTUtil::ODTparam param = {.sensorId = sensorId,
                             .vFilePath = mpFrameJob->mvFilePath,
                             .maxExp = sp1_helper->mMaxVhdrExpNum,
                             .frameNo = mvSubFrm[0]->getFrameNo(),
                             .rgbwType = TYPE_NORMAL};
  if (sp1_helper->mRGBWOutputMode == MTK_SENSOR_RGBW_DUAL) {
    param.vFilePath.resize(param.maxExp * 2, "");
    param.rgbwType = TYPE_BAYER;
    odtExpNum = eStageParam_RGBWM(param);
    param.rgbwType = TYPE_W;
    odtExpNum = eStageParam_W(param);
  } else {
    odtExpNum = ODTUtil::getFilePath(param, EStage_T::EStage_P1);
    if (odtExpNum > 0 && sp1_helper->mMaxVhdrExpNum > 1) {
      if (param.vhdrType == TYPE_VHDR_OFF) {
        odtHdrHalMode = MTK_HDR_FEATURE_HDR_HAL_MODE_OFF;
      } else if (param.vhdrType == TYPE_STAGGER ||
                 param.vhdrType == TYPE_FUS_OFF) {
        if (odtExpNum == 2) {
          odtHdrHalMode = MTK_HDR_FEATURE_HDR_HAL_MODE_STAGGER_2EXP;
        } else if (odtExpNum == 3) {
          odtHdrHalMode = MTK_HDR_FEATURE_HDR_HAL_MODE_STAGGER_3EXP;
        }
        if (param.vhdrType == TYPE_FUS_OFF) {
          odtDolFus = false;
        }
      } else if (param.vhdrType == TYPE_MSTREAM) {
        if (odtExpNum == 2) {
          odtHdrHalMode = MTK_HDR_FEATURE_HDR_HAL_MODE_MSTREAM_CAPTURE_PREVIEW;
          if (*param.vecBufferIdx.begin()) {
            isSEFirst = true;
          }
        }
      } else if (param.vhdrType == TYPE_DCG_SENSOR_MERGE_12BIT) {
        if (odtExpNum == 1) {
          odtHdrHalMode = MTK_HDR_FEATURE_HDR_HAL_MODE_DCG_SENSOR_MERGE_12BIT;
        }
      } else if (param.vhdrType == TYPE_DCG_SENSOR_MERGE_14BIT) {
        if (odtExpNum == 1) {
          odtHdrHalMode = MTK_HDR_FEATURE_HDR_HAL_MODE_DCG_SENSOR_MERGE_14BIT;
        }
      } else if (param.vhdrType == TYPE_DCG_AP_MERGE) {
        if (odtExpNum == 2) {
          odtHdrHalMode = MTK_HDR_FEATURE_HDR_HAL_MODE_DCG_AP_MERGE_2EXP;
        }
      } else if (param.vhdrType == TYPE_LBMF) {
        if (odtExpNum == 2) {
          odtHdrHalMode = MTK_HDR_FEATURE_HDR_HAL_MODE_LBMF_2EXP;
          if (*param.vecBufferIdx.begin()) {
            isSEFirst = true;
          }
        }
      }
    }
  }
#if 1  // test odt adb cmd
  int32_t testOdtNum = NSCam::Utils::Properties::property_get_int32(
    "vendor.debug.camera.p1node.odt_num", 0);
  if (testOdtNum > 0) odtExpNum = testOdtNum;
#endif
  // VHDR ODT
  if (sp1_helper->mMaxVhdrExpNum > 1) {
    policy::featuresetting::HDRTagValue hdrTagValue;
    MINT32 oriDolFus = MTK_FEATURE_DOL_FUS_ENABLE;
    if (tryGetMetadata(metaInHal, MTK_FEATURE_DOL_FUS, oriDolFus)) {
      P1_DETAIL_LOGD(sp1_helper->mLogLevel,
        "ODT: MTK_FEATURE_DOL_FUS from in-hal %d", oriDolFus);
    }
    // has file path, but exposure amount is not max
    if (odtExpNum > 0 && (sp1_helper->mCfgHdrHalMode != odtHdrHalMode ||
        oriDolFus != odtDolFus)) {
      policy::featuresetting::HDRPolicyHelper::getHDRTagValue(
        odtHdrHalMode, hdrTagValue, odtDolFus, isSEFirst);
      metaInHal->burstWrite([&](IMetadata::BurstEntry& entry) {
        entry.writeEntry<MINT32>(MTK_HDR_FEATURE_HDR_HAL_MODE,
          odtHdrHalMode);
        entry.writeEntry<MINT32>(MTK_3A_FEATURE_AE_TARGET_MODE,
          hdrTagValue.aeTargetMode);
        entry.writeEntry<MINT32>(MTK_3A_FEATURE_AE_VALID_EXPOSURE_NUM,
          hdrTagValue.validExpNum);
        entry.writeEntry<MINT32>(MTK_3A_ISP_FUS_NUM, hdrTagValue.fusNum);
        entry.writeEntry<MINT64>(MTK_SENSOR_FEATURE_MODE,
          hdrTagValue.sensorFeatureMode);
      });
      if (!odtDolFus) {
        metaInHal->burstWrite([&](IMetadata::BurstEntry& entry) {
          entry.writeEntry<MINT32>(MTK_FEATURE_DOL_FUS,
            MTK_FEATURE_DOL_FUS_DISABLE);
        });
      } else {
        metaInHal->remove(MTK_FEATURE_DOL_FUS);
      }
#if 0  // test odt adb cmd
      std::ostringstream stringStream;
      stringStream << "hdrHalMode:(" << odtHdrHalMode << ") ";
      stringStream << "aeTargetMode:(" << hdrTagValue.aeTargetMode << ") ";
      stringStream << "validExpNum:(" << hdrTagValue.validExpNum << ") ";
      stringStream << "fusNum:(" << hdrTagValue.fusNum << ") ";
      stringStream << "norExpOrder:(" << hdrTagValue.norExpOrder << ") ";
      stringStream << "msExpOrder:(" << hdrTagValue.msExpOrder << ") ";
      stringStream << "sensorFeatureMode:(" << hdrTagValue.sensorFeatureMode
        << ")";
      auto str = stringStream.str();
      MY_LOGD("%s", str.c_str());
#endif
    }
    // use mOdtValidExpNum to hint CamCtrl to RAWI buffers to enque
    if (odtExpNum > 0) {
      mOdtValidExpNum = odtExpNum;
    } else {
      if (sp1_helper->mbVhdrFusEnable) {
        mOdtValidExpNum = sp1_helper->mCfgValidExpNum;
      } else {
        mOdtValidExpNum = 1;
      }
    }
    P1_DETAIL_LOGD(sp1_helper->mLogLevel,
      "ODT exp num(%d), mOdtValidExpNum(%d)",
      odtExpNum, mOdtValidExpNum);
    // has amount change, change v2 structure
    if (odtHdrHalMode != sp1_helper->mLastHdrHalMode) {
      sp1_helper->mLastHdrHalMode = odtHdrHalMode;
      IMetadata::IEntry e(MTK_MULTICAM_SENSOR_RECONFIG_LIST);
      e.push_back(sensorId, Type2Type<MINT32>());
      if (odtExpNum > 0) {
        e.push_back(param.sensorMode, Type2Type<MINT32>());
      } else {
        e.push_back(
            static_cast<MINT32>(sp1_helper->mStreamCfg->mSensorParams.mode),
            Type2Type<MINT32>());
      }
      metaInHal->update(MTK_MULTICAM_SENSOR_RECONFIG_LIST, e);
      // read exist one or modify from max amount
      using camsys::camcoordinator::CamsysConfigParams;
      CamsysConfigParams configParams;
      auto& paramsMap = sp1_helper->mVhdrOdtCamsysConfigParamsMap;
      if (paramsMap.find(odtHdrHalMode) != paramsMap.end()) {
        configParams = paramsMap.at(odtHdrHalMode);
      } else {
        if (paramsMap.find(sp1_helper->mCfgHdrHalMode) != paramsMap.end()) {
          configParams = paramsMap.at(sp1_helper->mCfgHdrHalMode);
        } else {
          MY_LOGE("cannot get CamsysConfigParams");
          return;
        }
        if (odtHdrHalMode == MTK_HDR_FEATURE_HDR_HAL_MODE_OFF ||
          odtHdrHalMode & MTK_HDR_FEATURE_HDR_HAL_MODE_STAGGER ||
          odtHdrHalMode &
          MTK_HDR_FEATURE_HDR_HAL_MODE_DCG_SENSOR_MERGE ||
          odtHdrHalMode & MTK_HDR_FEATURE_HDR_HAL_MODE_DCG_AP_MERGE ||
          odtHdrHalMode & MTK_HDR_FEATURE_HDR_HAL_MODE_LBMF) {
          CamsysConfigParams::Normal vhdrNormal = {
            .max_exp_num = static_cast<int32_t>(sp1_helper->mMaxVhdrExpNum),
            .exp_num = mOdtValidExpNum,
            .exp_order = static_cast<int32_t>(hdrTagValue.norExpOrder),
            .stagger_type =
                static_cast<CamsysConfigParams::Normal::StaggerType>
                (hdrTagValue.staggerType)
          };
          configParams.feature = vhdrNormal;
          configParams.featureId =
              camsys::camcoordinator::CamsysConfigParams::NORMAL_ODT;
        } else if (odtHdrHalMode &
          MTK_HDR_FEATURE_HDR_HAL_MODE_MSTREAM_CAPTURE_PREVIEW) {
          CamsysConfigParams::Mstream mstream = {
            .exp_num = mOdtValidExpNum,
            .exp_order = static_cast<int32_t>(hdrTagValue.msExpOrder)
          };
          configParams.feature = mstream;
          configParams.featureId =
              camsys::camcoordinator::CamsysConfigParams::MSTREAM_ODT;
        }
        paramsMap.emplace(odtHdrHalMode, configParams);
#if 0
        auto v2String =
            camsys::camcoordinator::paramToStr(configParams);
        MY_LOGD("emplace num:%d params:%s", mOdtValidExpNum, v2String.c_str());
#endif
      }
      // add MTK_MULTICAM_P1NODE_CAM_SCEN
      // find sensor id in Memory and overwrite corresponded configParams
      IMetadata::IEntry entryAllP1Scen(MTK_MULTICAM_P1NODE_CAM_SCEN);
      auto sensorId = sp1_helper->getOpenId();
      IMetadata::Memory mem_sensorId;
      mem_sensorId.resize(sizeof(int32_t));
      IMetadata::Memory cfg;
      cfg.resize(sizeof(configParams));
      if (likely(mem_sensorId.editArray()) && likely(cfg.editArray())) {
        [[maybe_unused]] auto rSensorId = memcpy(mem_sensorId.editArray(),
               reinterpret_cast<const MUINT8*>(&sensorId), sizeof(int32_t));
        entryAllP1Scen.push_back(mem_sensorId, Type2Type<IMetadata::Memory>());
        [[maybe_unused]] auto rCfg = memcpy(cfg.editArray(),
               reinterpret_cast<MUINT8*>(&configParams), sizeof(configParams));
        entryAllP1Scen.push_back(cfg, Type2Type<IMetadata::Memory>());
        metaInHal->update(MTK_MULTICAM_P1NODE_CAM_SCEN, entryAllP1Scen);
      }
    }
  }
}

MBOOL Frame::prepareMeta(void) {
  FUNCTION_TRACE_S_LV_BEGIN(mbTraceDebug, "Frame::prepareMeta");
  for (size_t i = 0; i < mvSubFrm.size(); i++) {
    auto frameInfo = mvSubFrm[i]->getFrameInfo();
    auto sp1_helper = mwp1_helper.lock();
    if (unlikely(sp1_helper == nullptr)) {
      MY_LOGE("P1NodeImp instance is expired!");
      return -EINVAL;
    }
    if (unlikely(mpFrameJob == nullptr)) {
      MY_LOGE("mpFrameJob is nullptr");
      return -EINVAL;
    }
    IMetadata* metaInApp =
      frameInfo->getMetaPtr(STREAM_META::IN_APP);
    if (likely(metaInApp != nullptr)) {
      if (mIsLowLatency) {
        if (!tryGetMetadata<decltype(mSyncId)>(
                metaInApp, MTK_LOW_LATENCY_FEATURE_CONTROL_SYNC_ID,
                mSyncId)) {
          MY_LOGD("Low latency mode but no sync id");
        }
      }
      if (sp1_helper->mbApuDirectCouple) {
        if (!tryGetMetadata(metaInApp, MTK_HALCORE_APU_DIRECT_COUPLE_TOKEN_ID,
                            mApuTokenId)) {
          MY_LOGW("APU direct couple but no token id");
        }
      }
      if (tryGetMetadata(metaInApp, MTK_CONTROL_CAPTURE_INTENT,
                         mCaptureIntent)) {
        P1_DETAIL_LOGD(sp1_helper->mLogLevel, "Cam::%d capture intent(%d)",
          sp1_helper->getOpenId(), mCaptureIntent);
      }
      {
        MINT32 testPatternMode = MTK_SENSOR_TEST_PATTERN_MODE_OFF;
        if (tryGetMetadata(
                metaInApp, MTK_SENSOR_TEST_PATTERN_MODE,
                testPatternMode)) {
          P1_DETAIL_LOGD(sp1_helper->mLogLevel,
            "MTK_SENSOR_TEST_PATTERN_MODE from in-app %d",
            testPatternMode);
        }
        if (testPatternMode != MTK_SENSOR_TEST_PATTERN_MODE_OFF) {
          mbIsTestPatternMode = true;
        }
      }
      // Zoom Settings Override
      {
        if (tryGetMetadata(metaInApp, MTK_CONTROL_HAL_ZOOM_RATIO, mZoomRatio)) {
          P1_DETAIL_LOGD(sp1_helper->mLogLevel,
            "MTK_CONTROL_HAL_ZOOM_RATIO from in-app %f", mZoomRatio);
        }
      }
      {
        if (tryGetMetadata(metaInApp, MTK_FLASH_MODE, mFlashMode)) {
          P1_DETAIL_LOGD(sp1_helper->mLogLevel, "Cam::%d flash mode(%d)",
            sp1_helper->getOpenId(), mFlashMode);
        }
      }
    } else {
      MY_LOGE("Cannot get App-In meta");
    }
    IMetadata* metaInHal =
      frameInfo->getMetaPtr(STREAM_META::IN_HAL);
    if (likely(metaInHal != nullptr)) {
      metaInHal->burstRead([&](const IMetadata::BurstEntry& entry) {
        // sensor status for suspend-resume
        {
          MINT32 ctrl = (MINT32)MTK_P1_SENSOR_STATUS_NONE;
          if (!entry.readEntry<MINT32>(MTK_P1NODE_SENSOR_STATUS, ctrl)) {
            mSensorStatus = ctrl;
            if (ctrl == MTK_P1_SENSOR_STATUS_HW_STANDBY ||
                ctrl == MTK_P1_SENSOR_STATUS_HW_STANDBY_KICK)
              sp1_helper->mDisablePipelineCb = true;
          }
        }
        // vhdr
        if (sp1_helper->mMaxVhdrExpNum > 0) {
          if (!entry.readEntry<MINT32>(MTK_HDR_FEATURE_HDR_HAL_MODE,
                                      mHdrHalMode)) {
            P1_DETAIL_LOGD(sp1_helper->mLogLevel,
                "MTK_HDR_FEATURE_HDR_HAL_MODE from in-hal %d",
                mHdrHalMode);
            if (!entry.readEntry<MINT32>(MTK_3A_FEATURE_AE_VALID_EXPOSURE_NUM,
                                        mValidExpNum)) {
              P1_DETAIL_LOGD(sp1_helper->mLogLevel,
                "MTK_3A_FEATURE_AE_VALID_EXPOSURE_NUM from in-hal %d",
                mValidExpNum);
            }
            if (mHdrHalMode & MTK_HDR_FEATURE_HDR_HAL_MODE_DCG_SENSOR_MERGE) {
              mbVhdrFusEnable = false;
            } else {
              mbVhdrFusEnable = true;
            }
          }
          if (sp1_helper->mCatLogEn) {
            if (!entry.readEntry<MINT32>(MTK_3A_FEATURE_AE_TARGET_MODE,
                                        mAeTargetMode)) {
              P1_DETAIL_LOGD(sp1_helper->mLogLevel,
                "MTK_3A_FEATURE_AE_TARGET_MODE from in-hal %d",
                mAeTargetMode);
            } else {
              MY_LOGW("Cannot get ae target mode");
            }
            MY_LOG_CAT("[CAT][P1Node] sensor_index:%d "
              "F:%d R:%d aeTargetMode:%d validExposureNum:%d",
              sp1_helper->getOpenId(), mpFrame->getFrameNo(),
              mpFrame->getRequestNo(), mAeTargetMode, mValidExpNum);
          }
          if (mHdrHalMode == MTK_HDR_FEATURE_HDR_HAL_MODE_OFF ||
              mHdrHalMode & MTK_HDR_FEATURE_HDR_HAL_MODE_STAGGER ||
              mHdrHalMode & MTK_HDR_FEATURE_HDR_HAL_MODE_DCG_SENSOR_MERGE ||
              mHdrHalMode & MTK_HDR_FEATURE_HDR_HAL_MODE_DCG_AP_MERGE ||
              mHdrHalMode & MTK_HDR_FEATURE_HDR_HAL_MODE_LBMF) {
            MINT32 prolongFrameLength = MTK_HDR_PROLONG_FRAME_LENGTH_NON;
            if (!entry.readEntry<MINT32>(MTK_HDR_PROLONG_FRAME_LENGTH,
                                        prolongFrameLength)) {
              MY_LOGD("MTK_HDR_PROLONG_FRAME_LENGTH from in-hal %d",
                      prolongFrameLength);
              // insert 1 pre dummy frame, and set prolong frame length hint
              // for the pre dummy frame
              if (prolongFrameLength & MTK_HDR_PROLONG_FRAME_LENGTH_PRE_DUMMY) {
                mPreDummyCount = 1;
                mbPreDummyProlongFrameLength = true;
              }
              // set prolong frame length hint for this frame
              if (prolongFrameLength & MTK_HDR_PROLONG_FRAME_LENGTH_MAIN) {
                mopProlongFrameLength = true;
              } else if (prolongFrameLength ==
                  MTK_HDR_PROLONG_FRAME_LENGTH_DISABLE) {
                mopProlongFrameLength = false;
              }
            }
          }
          MINT32 dolFus = MTK_FEATURE_DOL_FUS_ENABLE;
          if (!entry.readEntry<MINT32>(MTK_FEATURE_DOL_FUS, dolFus)) {
            MY_LOGD("MTK_FEATURE_DOL_FUS from in-hal %d", dolFus);
            // DOL_FUS_DISABLE means multiple exposure with fusion off
            // default setting is multiple exposure with fusion on
            mbDolFusEnable = dolFus != MTK_FEATURE_DOL_FUS_DISABLE;
          }
          if (!entry.readEntry<MINT64>(MTK_SENSOR_FEATURE_MODE,
                                      mSensorFeatureMode)) {
            P1_DETAIL_LOGD(sp1_helper->mLogLevel,
              "MTK_SENSOR_FEATURE_MODE from in-hal %ld",
              mSensorFeatureMode);
            switch (mSensorFeatureMode) {
              case NSIspTuning::ESensorFeature_rcfg_1exp_ne:
                mvSensorExp = {TuningUtils::eSensorExp::kNOREXP};
                mvSensorBufferIdx = {0};
                break;
              case NSIspTuning::ESensorFeature_stg_2exp_ne_se:
              case NSIspTuning::ESensorFeature_ms_2exp_ne_se:
              case NSIspTuning::ESensorFeature_dcg_2exp_hcg_lcg:
              case NSIspTuning::ESensorFeature_lbmf_2exp_ne_se:
                mvSensorExp = {TuningUtils::eSensorExp::kNOREXP,
                               TuningUtils::eSensorExp::kSHTEXP};
                mvSensorBufferIdx = {0, 1};
                break;
              case NSIspTuning::ESensorFeature_ms_2exp_se_ne:
              case NSIspTuning::ESensorFeature_lbmf_2exp_se_ne:
                mvSensorExp = {TuningUtils::eSensorExp::kSHTEXP,
                               TuningUtils::eSensorExp::kNOREXP};
                mvSensorBufferIdx = {1, 0};
                break;
              case NSIspTuning::ESensorFeature_stg_3exp_ne_me_se:
                mvSensorExp = {TuningUtils::eSensorExp::kNOREXP,
                               TuningUtils::eSensorExp::kMIDEXP,
                               TuningUtils::eSensorExp::kSHTEXP};
                mvSensorBufferIdx = {0, 1, 2};
                break;
              // multiple exposure with fusion off
              case NSIspTuning::ESensorFeature_OFF:
                if (mValidExpNum == 2) {
                  mvSensorExp = {TuningUtils::eSensorExp::kNOREXP,
                                 TuningUtils::eSensorExp::kSHTEXP};
                  mvSensorBufferIdx = {0, 1};
                } else if (mValidExpNum == 3) {
                  mvSensorExp = {TuningUtils::eSensorExp::kNOREXP,
                                 TuningUtils::eSensorExp::kMIDEXP,
                                 TuningUtils::eSensorExp::kSHTEXP};
                  mvSensorBufferIdx = {0, 1, 2};
                }
                break;
            }
          }
        }
        // low-high frame-rate
        {
          MINT32 ctrl = (MINT32)MTK_MULTICAM_LOW_FPS_OFF;
          if (!entry.readEntry<MINT32>(MTK_MULTICAM_LOW_FPS, ctrl)) {
            mLowFpsMode = ctrl;
            mbIsStored = ctrl == MTK_MULTICAM_LOW_FPS_ON ||
                         ctrl == MTK_MULTICAM_LOW_FPS_TRANSISTION_HIGH_TO_LOW;
            if (mLowFpsMode == MTK_MULTICAM_LOW_FPS_TRANSISTION_HIGH_TO_LOW) {
              sp1_helper->mStoreState.store(STORE_STATE::ENABLE_LOW_FPS,
                  std::memory_order_release);
              MY_LOGD("Cam::%d switch on low framerate mode, F:%d R:%d",
                  sp1_helper->getOpenId(), mpFrame->getFrameNo(),
                  mpFrame->getRequestNo());
            }
          }
        }
        // master cam
        {
          MINT32 ctrl = -1;
          if (!entry.readEntry<MINT32>(MTK_DUALZOOM_REAL_MASTER, ctrl)) {
            mbIsMaster = (ctrl == sp1_helper->getOpenId());
          }
        }
        // clear pipemgr buffer cache
        {
          if (MINT32 release = MTK_MULTICAM_SHARE_BUFFER_POOL_HINT_NONE;
              entry.readEntry(MTK_MULTICAM_SHARE_BUFFER_POOL_HINT, release) == 0
              && release == MTK_MULTICAM_SHARE_BUFFER_POOL_HINT_RELEASE) {
            MY_LOGD("MTK_MULTICAM_SHARE_BUFFER_POOL_HINT is"
                "MTK_MULTICAM_SHARE_BUFFER_POOL_HINT_RELEASE");
            mpFrameJob->mClearCache = true;
          }
        }
        // Zoom Settings Override calback mode
        {
          if (!entry.readEntry<MINT32>(MTK_ZOOM_OVERRIDE_MODE,
              mcallbackZOS)) {
            P1_DETAIL_LOGD(sp1_helper->mLogLevel,
                      "MTK_ZOOM_OVERRIDE_MODE from in-hal %d", mcallbackZOS);
          } else {
            P1_DETAIL_LOGD(sp1_helper->mLogLevel,
                      "MTK_ZOOM_OVERRIDE_MODE query fail");
          }
        }
        return 0;
      });
      // streaming mode for sensor switch
      // layout: even idx: sensorid, odd idx: streaming mode
      {
        auto entry = metaInHal->entryFor(MTK_MULTICAM_SENSOR_STREAMING_MODE);
        bool found = false;
        if (!entry.isEmpty() && entry.count() % 2 == 0) {
          MINT32 ctrl = (MINT32)MTK_MULTICAM_SENSOR_STREAMING_KEEP;
          MINT32 sensorId = -1;
          for (int i = 0; i < entry.count(); i += 2) {
            tryGetMetadata<MINT32>(metaInHal,
                                   MTK_MULTICAM_SENSOR_STREAMING_MODE,
                                   sensorId, i);
            if (sp1_helper->getOpenId() == sensorId) {
              tryGetMetadata<MINT32>(
                  metaInHal, MTK_MULTICAM_SENSOR_STREAMING_MODE, ctrl, i + 1);
              mStreamingMode = ctrl;
              if (ctrl == MTK_MULTICAM_SENSOR_STREAMING_OFF ||
                  ctrl == MTK_MULTICAM_SENSOR_STREAMING_OFF_ABORT) {
                sp1_helper->mDisablePipelineCb = true;
              } else if (ctrl == MTK_MULTICAM_SENSOR_STREAMING_ON) {
                found = true;
              }
              break;
            }
          }
          bool isStreamOnExist = false, isStreamOffExist = false;
          for (int i = 1; i < entry.count(); i += 2) {
            tryGetMetadata<MINT32>(
                  metaInHal, MTK_MULTICAM_SENSOR_STREAMING_MODE, ctrl, i + 1);
            if (ctrl == MTK_MULTICAM_SENSOR_STREAMING_OFF ||
                ctrl == MTK_MULTICAM_SENSOR_STREAMING_OFF_ABORT)
              isStreamOffExist = true;
            else if (ctrl == MTK_MULTICAM_SENSOR_STREAMING_ON)
              isStreamOnExist = true;
          }
          mbRawSwitchFrame = isStreamOnExist && isStreamOffExist;
        }
        // assert value when lagging launch flow with no meta hint
        if (!found &&
          sp1_helper->getLaunchState() == LAUNCH_STATE::ACTIVE_SENSOR_CFG) {
          MY_LOGA("[Cam::%d] cannot get MTK_MULTICAM_SENSOR_STREAMING_ON "
            "in lagging launch flow", mConfig->mOpenId);
        }
      }
      // parse target sensor mode and size
      {
        auto entry = metaInHal->entryFor(MTK_MULTICAM_SENSOR_RECONFIG_LIST);
        if (!entry.isEmpty() && entry.count() % 2 == 0) {
          MINT32 sensorId = -1;
          MINT32 sensorMode = -1;
          for (int i = 0; i < entry.count(); i += 2) {
            tryGetMetadata<MINT32>(metaInHal,
                                   MTK_MULTICAM_SENSOR_RECONFIG_LIST,
                                   sensorId,
                                   i);
            if (sp1_helper->getOpenId() == sensorId) {
              tryGetMetadata<MINT32>(metaInHal,
                                     MTK_MULTICAM_SENSOR_RECONFIG_LIST,
                                     sensorMode,
                                     i + 1);
              MY_LOGD("SensorMode switch: id(%d) mode(%d)",
                      sensorId, sensorMode);
              mpFrameJob->mSensorMode = sensorMode;
              if (sensorMode != -1) {
                // sensor mode change when not lagging/resume
                bool restreamingFrame =
                  ((mStreamingMode == MTK_MULTICAM_SENSOR_STREAMING_ON) ||
                  (mSensorStatus == MTK_P1_SENSOR_STATUS_STREAMING));
                if (!restreamingFrame &&
                  sensorMode != sp1_helper->mSensorParams.mode) {
                  mSeamlessSwitchSensorMode = sensorMode;
                  MY_LOGD("Seamless switch to sensor mode(%d)",
                    mSeamlessSwitchSensorMode);
                  if (!tryGetMetadata<MUINT8>(metaInHal,
                    MTK_P1NODE_SEAMLESS_TARGET_SENSOR_PATTERN,
                    mpFrameJob->mSensorPattern)) {
                    #if 0
                    MY_LOGE("No sensor pattern meta");
                    #endif
                  }
                  if (MUINT8 switchPolicy; tryGetMetadata<MUINT8>(
                    metaInHal, MTK_P1NODE_SEAMLESS_SWITCH_POLICY,
                    switchPolicy)) {
                    switch (switchPolicy) {
                      case MTK_SEAMLESS_SWITCH_POLICY_ABANDON:
                        mpFrameJob->mbAbandonMode = MTRUE;
                        break;
                      case MTK_SEAMLESS_SWITCH_POLICY_NON_ABANDON:
                        mpFrameJob->mbAbandonMode = MFALSE;
                        break;
                      default:
                        MY_LOGE("Unknown policy:%u", switchPolicy);
                    }
                  } else {
                    MY_LOGD("No switch policy meta");
                  }
                  if (MUINT8 streamingModeTransition; tryGetMetadata<MUINT8>(
                    metaInHal, MTK_P1NODE_SEAMLESS_STREAMING_MODE_TRANSITION,
                    streamingModeTransition)) {
                    switch (streamingModeTransition) {
                      case MTK_SEAMLESS_STREAMING_MODE_TRANSITION_SW_STANDBY:
                        mpFrameJob->mbSwStandby = MTRUE;
                        break;
                      case MTK_SEAMLESS_STREAMING_MODE_TRANSITION_COMPLETE:
                        mpFrameJob->mbSwStandby = MFALSE;
                        break;
                      default:
                        MY_LOGE("Unknown streamingModeTransition:%u",
                            streamingModeTransition);
                    }
                  } else {
                    MY_LOGD("No streaming mode transition meta");
                  }
                  if (mpFrameJob->mbSwStandby)
                    getRollingShutterSkew();
                }
              }
              sp1_helper->mSensorParams.mode = sensorMode;
              break;
            }
          }
          //
          if (tryGetMetadata<MSize>(metaInHal,
                                    MTK_HAL_REQUEST_SENSOR_SIZE,
                                    mpFrameJob->mTargetSensorSize)) {
            sp1_helper->mSensorParams.size = mpFrameJob->mTargetSensorSize;
          } else {
            MY_LOGE("No target sensor size meta");
          }
        }
      }
    } else {
      MY_LOGE("Cannot get Hal-In meta");
      return -EINVAL;
    }
    // bring app/hal metadata in reconfig time
    if (mStreamingMode == MTK_MULTICAM_SENSOR_STREAMING_ON ||
        mSensorStatus == MTK_P1_SENSOR_STATUS_STREAMING ||
        mLowFpsMode == MTK_MULTICAM_LOW_FPS_TRANSISTION_LOW_TO_HIGH ||
        sp1_helper->getLaunchState() == LAUNCH_STATE::INACTIVE) {
      sp1_helper->mReCfgAppMeta.clear();
      sp1_helper->mReCfgHalMeta.clear();
      if (metaInApp != nullptr)
        sp1_helper->mReCfgAppMeta = *metaInApp;
      if (metaInHal != nullptr)
        sp1_helper->mReCfgHalMeta = *metaInHal;
    }
  }
  FUNCTION_TRACE_S_LV_END();
  return true;
}

int32_t Frame::setupCamCtrlJob(std::shared_ptr<CamCtrlJob>& pJob) {
  std::lock_guard<std::mutex> l(frmLock);
  auto sp1_helper = mwp1_helper.lock();
  if (unlikely(sp1_helper == nullptr)) {
    MY_LOGE("P1NodeImp instance is expired!");
    return -EINVAL;
  }
  std::ostringstream oss,
      *pOss =
          (((mConfig->mLogLevel >= PERFRAME_LOG_LEVEL) && (sp1_helper->mLogdEn))
               ? &oss
               : nullptr);
  if (pOss) {
    (*pOss) << "[Cam::" << mConfig->mOpenId << "]";
    (*pOss) << "[P1::ENQ] #" << sp1_helper->getLogSerial(LOG_TYPE::ENQ)
            << " F:" << pJob->mQid << " R:" << mpFrame->getRequestNo();
  }
  if (unlikely(pJob->mStatus != camsys::camctrl::CamCtrlJob::JOB_NO_ERROR)) {
    MY_LOGD_IF(pOss, "%s Job Status(%d)", pOss->str().c_str(),
      static_cast<int32_t>(pJob->mStatus));
    return 0;
  }
  setupInfoSet(pJob, pOss);
  return 0;
}

void Frame::setupInfoSet(std::shared_ptr<CamCtrlJob>& pJob,
                         std::ostringstream* pOss) {
  auto sp1_helper = mwp1_helper.lock();
  if (unlikely(sp1_helper == nullptr)) {
    MY_LOGE("P1NodeImp instance is expired!");
    return;
  }
  //
  const auto hdrImgoCnt = std::count_if(mpFrameJob->mvImgSetting.cbegin(),
    mpFrameJob->mvImgSetting.cend(),
    [](ImageSetting setting) {
      const auto hdrUsage =
                      MTK_SCALER_AVAILABLE_STREAM_USE_CASES_CORE_COMMON_NE |
                      MTK_SCALER_AVAILABLE_STREAM_USE_CASES_CORE_COMMON_ME |
                      MTK_SCALER_AVAILABLE_STREAM_USE_CASES_CORE_COMMON_SE;
      return setting.node_id == camsys::pipemgr::isp7::NODE_ID_MAIN_STREAM &&
             setting.use_case & hdrUsage;
  });
  std::optional<std::vector<DataInfo>> opImgoInfoSet = std::nullopt;
  if (hdrImgoCnt != 0 &&
      !(mHdrHalMode & MTK_HDR_FEATURE_HDR_HAL_MODE_DCG_SENSOR_MERGE)) {
    pJob->mIsNeedImgo = std::make_optional<bool>(hdrImgoCnt < mValidExpNum);
    pJob->mInfoSet.reserve(mpFrameJob->mvImgSetting.size() - hdrImgoCnt);
    opImgoInfoSet = std::make_optional<std::vector<DataInfo>>();
    opImgoInfoSet->reserve(mValidExpNum);
    DataInfo info;
    info.id = camsys::pipemgr::isp7::NODE_ID_MAIN_STREAM;
    for (int i = 0; i < mValidExpNum; i++)
      opImgoInfoSet->push_back(info);
  } else {
    pJob->mInfoSet.reserve(mpFrameJob->mvImgSetting.size());
  }
  for (const auto& item : mpFrameJob->mvImgSetting) {
    if (item.node_id != camsys::pipemgr::isp7::NODE_ID_UNKNOWN) {
      DataInfo info;
      info.id = item.node_id;
      info.img_buf = item.buf;
      info.crop_region = item.crop;
      info.dst_size = item.dst_size;
      if (opImgoInfoSet.has_value() &&
          item.node_id == camsys::pipemgr::isp7::NODE_ID_MAIN_STREAM) {
        switch (item.use_case) {
          case MTK_SCALER_AVAILABLE_STREAM_USE_CASES_CORE_COMMON_NE:
            opImgoInfoSet.value()[0] = std::move(info);
            break;
          case MTK_SCALER_AVAILABLE_STREAM_USE_CASES_CORE_COMMON_ME:
            if (mValidExpNum == 3)
              opImgoInfoSet.value()[1] = std::move(info);
            break;
          case MTK_SCALER_AVAILABLE_STREAM_USE_CASES_CORE_COMMON_SE:
            if (mValidExpNum == 2)
              opImgoInfoSet.value()[1] = std::move(info);
            else if (mValidExpNum == 3)
              opImgoInfoSet.value()[2] = std::move(info);
            break;
          default:
            MY_LOGE("Invalid stream usage x%" PRIx64, item.use_case);
        }
      } else {
        // bypass unused RAW for VHDR
        if (sp1_helper->mMaxVhdrExpNum > 1) {
        // In DCG sensor merge mode, we only use 1 RAW for EnQ
        MINT32 usedRawNum = mbVhdrFusEnable ? mValidExpNum : 1;
        MINT32 ExpNum = ((sp1_helper->mRGBWOutputMode == MTK_SENSOR_RGBW_DUAL)?
            usedRawNum * 2 : usedRawNum);
        if (item.node_id == camsys::pipemgr::isp7::NODE_ID_MAIN_STREAM &&
          item.sub_idx >= ExpNum) {
            continue;
        }
        if (item.node_id == camsys::pipemgr::isp7::NODE_ID_SVIMGO_1) {
          if (item.sub_idx >= usedRawNum || usedRawNum <= 1) {
            continue;
          }
        }
      }
        pJob->mInfoSet.push_back(std::move(info));
      }
      if (pOss && info.img_buf) {
        if (item.sub_idx > 1 && sp1_helper->mBatchNum > 1 &&
            !sp1_helper->mbSmvrLogEn) {
          continue;
        }
        (*pOss) << "|node_id(" << info.id << "), ImgFmt:("
                << NSCam::Utils::Format::queryImageFormatName(
                       info.img_buf->getImgFormat())
                       .c_str()
                << "), sizeInBytes(" << info.img_buf->getBufSizeInBytes(0)
                << ")";
        (*pOss) << ", crop(" << info.crop_region.p.x << ","
                << info.crop_region.p.y << "," << info.crop_region.s.w << "x"
                << info.crop_region.s.h << ")";
        (*pOss) << ", dst_size(" << info.dst_size.w << "x" << info.dst_size.h
                << "), fd(" << info.img_buf->getFD(0) << ")";
        (*pOss) << ", stridesInBytes(";
        for (auto i = 0; i < info.img_buf->getPlaneCount(); ++i) {
          (*pOss) << info.img_buf->getBufStridesInBytes(i);
          if (i == info.img_buf->getPlaneCount() - 1) {
            (*pOss) << ")";
          } else {
            (*pOss) << ",";
          }
        }
      }
    }
  }
  if (opImgoInfoSet.has_value())
    pJob->mInfoSet.insert(pJob->mInfoSet.end(), opImgoInfoSet->begin(),
                          opImgoInfoSet->end());
  if (pOss) {
    P1_DETAIL_LOGD(sp1_helper->mLogLevel, "%s", pOss->str().c_str());
  }
  if (unlikely(mConfig->mDumpCropEn > 0))
    dumpCropSetting(pJob->mQid, mpFrame->getRequestNo(),
                    mpFrameJob->mMetaSettingMap);
  pJob->mRid = mpFrameJob->mRid;
  // update yuv r1/r3 crop
  pJob->mYuvR1Crop = mYuvR1Crop;
  pJob->mYuvR3Crop = mYuvR3Crop;
}

void Frame::updateFrameJob(const std::shared_ptr<CamCtrlJob>& spJob,
                           bool isReply) {
  std::lock_guard<std::mutex> l(frmLock);
  auto sp1_helper = mwp1_helper.lock();
  if (unlikely(sp1_helper == nullptr)) {
    MY_LOGE("P1NodeImp instance is expired!");
    return;
  }
  if (!spJob->mInfoSet.empty()) {
    // convert us to ns
    for (size_t i = 0; i < spJob->mInfoSet.size(); i++) {
      spJob->mInfoSet[i].timestamp_boot *= 1000;
      spJob->mInfoSet[i].timestamp_mono *= 1000;
    }
    mpFrameJob->timestamp_boot = spJob->mInfoSet[0].timestamp_boot;
    mpFrameJob->timestamp_mono = spJob->mInfoSet[0].timestamp_mono;
    //
  } else if (spJob->mIsMaster) {
    // master cam mInfoSet cannot be empty
    MY_LOGA("[Cam::%d] infoSet cannot be empty as master", mConfig->mOpenId);
  }
  auto processed_meta = &spJob->mMetaSet[0]->appMeta;
  std::ostringstream oss,
      *pOss =
          (((mConfig->mLogLevel >= PERFRAME_LOG_LEVEL) && (sp1_helper->mLogdEn))
               ? &oss
               : nullptr);
  if (pOss) {
    MINT64 exposure = 0;
    if (!tryGetMetadata<MINT64>(processed_meta, MTK_SENSOR_EXPOSURE_TIME,
                                exposure)) {
      MY_LOGW("Cannot get MTK_SENSOR_EXPOSURE_TIME");
    }
    (*pOss) << "[Cam::" << mConfig->mOpenId << "]";
    if (isReply) {
      (*pOss) << "[P1::EARLY] #" << sp1_helper->getLogSerial(LOG_TYPE::EARLY);
    } else {
      (*pOss) << "[P1::DEQ] #" << sp1_helper->getLogSerial(LOG_TYPE::DEQ);
    }
    (*pOss) << " F:" << spJob->mQid << " R:" << mpFrame->getRequestNo()
            << " Exp:" << exposure << " isMaster:" << spJob->mIsMaster;
    NodeId prevId = camsys::pipemgr::isp7::NODE_ID_UNKNOWN;
    if (spJob->mopP1Reg)
      (*pOss) << " P1RegDump";
    for (const auto& info : spJob->mInfoSet) {
      if (prevId == info.id && sp1_helper->mBatchNum > 1 &&
          !sp1_helper->mbSmvrLogEn) {
        continue;
      }
      if (!info.img_buf) {
        (*pOss) << "|node_id(" << info.id << ") null imgbuf";
        continue;
      }
      prevId = info.id;
      (*pOss) << "|node_id(" << info.id << "), sizeInBytes("
              << info.img_buf->getBufSizeInBytes(0) << ")";
      (*pOss) << ", crop(" << info.crop_region.p.x << ","
              << info.crop_region.p.y << "," << info.crop_region.s.w << "x"
              << info.crop_region.s.h << ")";
      (*pOss) << ", dst_size(" << info.dst_size.w << "x" << info.dst_size.h
              << "), timestamp(M:" << info.timestamp_mono
              << ",B:" << info.timestamp_boot << ")";
    }
    (*pOss) << ", meta(App:" << spJob->mMetaSet[0]->appMeta.count()
            << ",Hal:" << spJob->mMetaSet[0]->halMeta.count() << ")";
    if (pOss) {
      P1_DETAIL_LOGD(sp1_helper->mLogLevel, "%s", pOss->str().c_str());
    }
  }
  for (const auto& it : spJob->mInfoSet) {
    mpFrameJob->mResultImgInfoMap.emplace(it.id, it);
  }
  mpFrameJob->result_appMeta = &spJob->mMetaSet[0]->appMeta;
  mpFrameJob->result_halMeta = &spJob->mMetaSet[0]->halMeta;
  mpFrameJob->mIsMaster = spJob->mIsMaster;
  mpFrameJob->mopP1Reg = spJob->mopP1Reg ?
    std::move(spJob->mopP1Reg) : std::nullopt;
  auto openId = sp1_helper->getOpenId();
  auto odt = NSCam::TuningUtils::IOdtUtils::getInstance(openId);
  if (sp1_helper->mMaxVhdrExpNum > 1 && mValidExpNum > 1 &&
      likely(!sp1_helper->isEnableOdt())) {
    mpFrameJob->mHdrTimestamp = spJob->mHdrTimestamp;
    P1_DETAIL_LOGD(sp1_helper->mLogLevel,
      "Cam::%d (le/ne/se/le_mono/ne_mono/se_mono) : "
      "(%llu/%llu/%llu/%llu/%llu/%llu)",
      mConfig->mOpenId,
      mpFrameJob->mHdrTimestamp.le,
      mpFrameJob->mHdrTimestamp.ne,
      mpFrameJob->mHdrTimestamp.se,
      mpFrameJob->mHdrTimestamp.le_mono,
      mpFrameJob->mHdrTimestamp.ne_mono,
      mpFrameJob->mHdrTimestamp.se_mono);
  }
  mpZoomOverrideP1Need = spJob->mpZoomOverrideP1Need;
  mbOverrideP1Crop = spJob->mbOverrideP1Crop;
  // Get gyro/ois sensorData
  // gyromv data is needed to appmeta, condition is different to calc gyromv
  if (sp1_helper->mEnableGyroMV) {
    FUNCTION_TRACE_F_BEGIN("Cam::%d@GetGyroSensorData|REQ:%d",
    openId, mpFrame->getRequestNo());
    sp1_helper->getGyroSensorData(gyroSensorData);
    FUNCTION_TRACE_F_END();
  }
  // only get ois sensor data when needed calculate gyromv
  if (sp1_helper->mEnableGyroMV && sp1_helper->mEnableOis &&
      (spJob->mIsMaster || sp1_helper->mbNeedMultiGyroMV)) {
    FUNCTION_TRACE_F_BEGIN("Cam::%d@GetOisSensorData|REQ:%d",
    openId, mpFrame->getRequestNo());
    sp1_helper->getOisSensorData(oisSensorData);
    FUNCTION_TRACE_F_END();
  }
  P1_DETAIL_LOGD(sp1_helper->mLogLevel,
      "gyroSensorDataSize: %zu, oisSensorData: %zu",
      gyroSensorData.size(), oisSensorData.size());
  if (sp1_helper->mCrcResultEnable) {
    mpFrameJob->hwDebugStatus = spJob->hwDebugStatus;
  }
}

int32_t Frame::acquireBuffer() {
  for (size_t i = 0; i < mvSubFrm.size(); ++i) {
    int32_t ret = mvSubFrm[i]->acquireImageBufferFromFrameInfo();
    if (unlikely(ret != 0)) {
      MY_LOGE("acquireImageBufferFromFrameInfo fail");
      return ret;
    }
  }
  mIsStreamAcquired = MTRUE;
  return 0;
}

MINT64 Frame::getRollingShutterSkew() {
  FUNCTION_TRACE_S_LV_BEGIN(mbTraceDebug, "getRollingShutterSkew");
  if (mRollingShutterSkew == P1_SENSOR_ROLLING_SKEW_UNKNOWN) {
    auto sp1_helper = mwp1_helper.lock();
    if (unlikely(sp1_helper == nullptr)) {
      MY_LOGE("P1NodeImp instance is expired!");
      return P1_SENSOR_ROLLING_SKEW_UNKNOWN;
    }
    auto rolling =
      sp1_helper->querySensorRollingShutter(mpFrameJob->mSensorMode);
    mRollingShutterSkew = (rolling > P1_SENSOR_ROLLING_SKEW_UNKNOWN)
                        ? static_cast<MINT64>(rolling)
                        : P1_SENSOR_ROLLING_SKEW_DEFAULT_NS;
  }
  FUNCTION_TRACE_S_LV_END();
  return mRollingShutterSkew;
}

SubFrame::SubFrame(std::weak_ptr<P1NodeImp>& p1,
                   std::shared_ptr<IPipelineFrame>& pframe,
                   MINT32 index,
                   const std::weak_ptr<Frame>& wpFrame)
    : mwp1_helper(p1),
      mpframe(pframe),
      mIdx(index),
      mReqType(REQ_TYPE::TYPE_NORMAL),
      mwpFrame(wpFrame),
      mClassName(__FUNCTION__) {
  auto pP1helper = p1.lock();
  if (pP1helper) {
    mbTraceDebug = pP1helper->mbTraceDebug;
  }
  mReqType = (pframe->isReprocessFrame()) ? REQ_TYPE::TYPE_ZSL : mReqType;
}

int32_t SubFrame::evaluateReqType(reqStreamSet& set) {
  // by image
  // check OPAQUE reprocessing
  if (set.img.find(STREAM_IMG::IN_OPAQUE) != set.img.end()) {
    mReqType = REQ_TYPE::TYPE_OPAQUE_IN;
    return 0;
  }
  // check YUV reprocessing
  if (set.img.find(STREAM_IMG::IN_YUV) != set.img.end()) {
    mReqType = REQ_TYPE::TYPE_YUV_IN;
    return 0;
  }
  // check Opaque output
  if (set.img.find(STREAM_IMG::OUT_OPAQUE) != set.img.end()) {
    mReqType = REQ_TYPE::TYPE_OPAQUE_OUT;
    return 0;
  }
  // by meta

  return 0;
}

int32_t SubFrame::buildFrameInfo(reqStreamSet& set) {
  FUNCTION_TRACE_S_LV_BEGIN(mbTraceDebug, "P1-buildFrameInfo");
  std::lock_guard<std::mutex> l(subfrmLock);
  mpFrameInfo =
      std::make_shared<FrameInfo>(mwp1_helper, mpframe, mIdx, mwpFrame);
  if (unlikely(mpFrameInfo == nullptr)) {
    MY_LOGE("build frameInfo failed");
    return -EINVAL;
  }
  // meta
  auto ret = mpFrameInfo->parseMetaInfoAndBufferAcquired(set.meta);
  if (unlikely(ret != 0)) {
    MY_LOGE("parseMetaInfoAndBufferAcquired fail");
    return -EINVAL;
  }
  // stream
  ret = mpFrameInfo->parseImageInfo(set.img);
  if (unlikely(ret != 0)) {
    MY_LOGE("parseImageInfo fail");
    return -EINVAL;
  }
  FUNCTION_TRACE_S_LV_END();
  return 0;
}

int32_t SubFrame::acquireImageBufferFromFrameInfo() {
  return mpFrameInfo->acquireImageBufferFromFrameInfo();
}

int32_t SubFrame::initImageBufferFromFrameInfo() {
  return mpFrameInfo->initImageBufferFromFrameInfo();
}

int32_t FrameInfo::parseMetaInfoAndBufferAcquired(
    std::unordered_map<STREAM_META,
                       std::shared_ptr<IMetaStreamInfo>,
                       StreamEnumHash>& reqMap) {
  FUNCTION_TRACE_S_LV_BEGIN(mbTraceDebug, "P1-parseMetaInfoAndBufferAcquired");
  std::lock_guard<std::mutex> l(frameInfoLock);
  for (auto& stream : reqMap) {
    // getStreamBuffer
    if (unlikely(acquireMetaStreamBuffer(stream.first, stream.second) != 0)) {
      MY_LOGE("acquireMetaStreamBuffer(%d) fail", stream.first);
      return -EINVAL;
    }
  }
  FUNCTION_TRACE_S_LV_END();
  return 0;
}

int32_t FrameInfo::acquireMetaStreamBuffer(
    STREAM_META meta_type,
    std::shared_ptr<IMetaStreamInfo>& info) {
  FUNCTION_TRACE_S_LV_BEGIN(mbTraceDebug, "P1-acquireMetaStreamBuffer");
  auto streamId = info->getStreamId();
  Meta meta(streamId, meta_type, mwp1_helper, mpframe);
  if (unlikely(meta.init() != 0)) {
    MY_LOGE("meta(%d) init fail!", meta_type);
    return -EINVAL;
  }
  MBOOL isWriteUsage = (meta_type == STREAM_META::OUT_APP) ||
                       (meta_type == STREAM_META::OUT_EARLY_HAL) ||
                       (meta_type == STREAM_META::OUT_HAL);
  if (unlikely(meta.acquire(isWriteUsage) != 0)) {
    MY_LOGE("meta(%d) acquire fail!", meta_type);
    return -EINVAL;
  }
  mMeta_tbl.emplace(meta_type, std::move(meta));
  FUNCTION_TRACE_S_LV_END();
  return 0;
}

int32_t FrameInfo::parseImageInfo(
    std::unordered_map<STREAM_IMG,
                       std::vector<std::shared_ptr<P1ImageStreamInfo>>,
                       StreamEnumHash>& reqMap) {
  FUNCTION_TRACE_S_LV_BEGIN(mbTraceDebug, "P1-parseImageInfo");
  std::lock_guard<std::mutex> l(frameInfoLock);
  mImgList.reserve(reqMap.size());
  for (const auto& [tag, vP1Info] : reqMap) {
    std::vector<Stream> vStream;
    vStream.reserve(vP1Info.size());
    for (auto& p1_info : vP1Info) {
      auto streamId = p1_info->getStreamId();
      vStream.emplace_back(streamId, tag, p1_info, mwp1_helper, mpframe,
                           mwpFrame);
    }
    mImg_tbl.emplace(tag, std::move(vStream));
    mImgList.emplace_back(tag);
  }
  FUNCTION_TRACE_S_LV_END();
  return 0;
}

int32_t FrameInfo::acquireImageBufferFromFrameInfo() {
  auto sp1_helper = mwp1_helper.lock();
  if (unlikely(sp1_helper == nullptr)) {
    MY_LOGE("P1NodeImp instance is expired!");
    return -EINVAL;
  }
  FUNCTION_TRACE_F_BEGIN("Cam::%d@P1-acquireImageBufferFromFrameInfo|Frame:%d",
    sp1_helper->getOpenId(), mpframe->getFrameNo());
  auto& appMeta = mMeta_tbl.at(STREAM_META::IN_APP);
  auto& halMeta = mMeta_tbl.at(STREAM_META::IN_HAL);
  std::unordered_map<StreamId_T, MRect> cropTbl;
  Meta2Crop(halMeta.getMeta(), cropTbl);
  // get yuvr1/yuvr3 crop
  {
    auto spFrame = mwpFrame.lock();
    if (likely(spFrame)) {
      for (auto& crop : cropTbl) {
        if (StreamIdUtils::getP1DMAPort(crop.first) ==
             NSCam::camsys::p1dma::YUV_R1)
          spFrame->mYuvR1Crop = crop.second;
        else if (StreamIdUtils::getP1DMAPort(crop.first) ==
                  NSCam::camsys::p1dma::YUV_R3)
          spFrame->mYuvR3Crop = crop.second;
      }
    }
  }
  for (auto& streamItem : mImg_tbl) {
    auto& vStream = streamItem.second;
    for (auto& stream : vStream) {
      if (unlikely(stream.init() != 0)) {
        MY_LOGE("stream(%s|%#" PRIx64 ") init fail!",
                TO_STREAM_IMG_STR(streamItem.first), stream.getStreamId());
        return -EINVAL;
      }
      if (unlikely(stream.acquire() != 0)) {
        MY_LOGE("stream(%s|%#" PRIx64 ") acquire fail!",
                TO_STREAM_IMG_STR(streamItem.first), stream.getStreamId());
        return -EINVAL;
      }
      if (unlikely(stream.updateSetting(appMeta.getMeta(), cropTbl) != 0)) {
        MY_LOGE("stream(%s|%#" PRIx64 ") update setting fail!",
                TO_STREAM_IMG_STR(streamItem.first), stream.getStreamId());
        return -EINVAL;
      }
    }
  }
  FUNCTION_TRACE_F_END();
  return 0;
}

int32_t FrameInfo::initImageBufferFromFrameInfo() {
  FUNCTION_TRACE_NAME("P1-initImageBufferFromFrameInfo");
  auto& halMeta = mMeta_tbl.at(STREAM_META::IN_HAL);
  std::unordered_map<StreamId_T, MRect> cropTbl;
  Meta2Crop(halMeta.getMeta(), cropTbl);
  for (auto& streamItem : mImg_tbl) {
    auto& vStream = streamItem.second;
    for (auto& stream : vStream) {
      if (unlikely(stream.init() != 0)) {
        MY_LOGE("stream(%s|%#" PRIx64 ") init fail!",
                TO_STREAM_IMG_STR(streamItem.first), stream.getStreamId());
        return -EINVAL;
      }
      // P1_DETAIL_LOGD(sp1_helper->mLogLevel,
          // "ZSL acquire stream: %#" PRIx64 "", stream.getStreamId());
    }
  }
  return 0;
}

IMetadata* FrameInfo::getMetaPtr(STREAM_META meta_type) {
  std::lock_guard<std::mutex> l(frameInfoLock);
  auto itr = mMeta_tbl.find(meta_type);
  if (itr == mMeta_tbl.end()) return nullptr;
  auto meta = itr->second;
  return meta.getMeta();
}

Meta& FrameInfo::getMetaInfo(STREAM_META meta_type) {
  std::lock_guard<std::mutex> l(frameInfoLock);
  return mMeta_tbl.at(meta_type);
}

std::vector<Stream>& FrameInfo::getStreamInfo(STREAM_IMG img_type) {
  std::lock_guard<std::mutex> l(frameInfoLock);
  return mImg_tbl.at(img_type);
}

int32_t FrameInfo::updateStatus(STATUS status) {
  std::lock_guard<std::mutex> l(frameInfoLock);
  mStatus = status;
  return 0;
}

int32_t FrameInfo::releaseMetaInfo(bool isEarly, bool isEarlyDispatch) {
  FUNCTION_TRACE_S_LV_BEGIN(mbTraceDebug, "P1-releaseMetaInfo");
  std::lock_guard<std::mutex> l(frameInfoLock);
  for (auto& item : mMeta_tbl) {
    auto& meta = item.second;
    auto success = (mStatus == STATUS::FAILED) ? MFALSE : MTRUE;
    MBOOL isControl = (item.first == STREAM_META::IN_APP ||
                       item.first == STREAM_META::IN_HAL)
                          ? MTRUE
                          : MFALSE;
    MBOOL isEarlyRelease = MFALSE;
    if (isEarlyDispatch) {
      isEarlyRelease = ((isEarly && (item.first == STREAM_META::IN_HAL ||
                                  item.first == STREAM_META::OUT_EARLY_HAL)) ||
                              (!isEarly && (item.first == STREAM_META::IN_APP ||
                                  item.first == STREAM_META::OUT_APP ||
                                  item.first == STREAM_META::OUT_HAL)))
                            ? MTRUE
                            : MFALSE;
    }
    if (!isEarlyDispatch || isEarlyRelease) {
      auto sp1_helper = mwp1_helper.lock();
      meta.updateStatus(success);
      meta.release(isControl);
      P1_DETAIL_LOGD(sp1_helper->mLogLevel, "meta(%d) release, status(%d)!",
                      item.first, success);
    }
  }
  FUNCTION_TRACE_S_LV_END();
  return 0;
}

int32_t FrameInfo::releaseStreamInfo() {
  FUNCTION_TRACE_S_LV_BEGIN(mbTraceDebug, "P1-releaseStreamInfo");
  std::lock_guard<std::mutex> l(frameInfoLock);
  auto sp1_helper = mwp1_helper.lock();
  for (auto& [tag, vStream] : mImg_tbl) {
    // if getNDDInfo() is true, need release IMGO in NDD thread.
    if (getNDDInfo() && tag == STREAM_IMG::OUT_FULL_RAW) {
      continue;
    }
    for (auto& img : vStream) {
      auto success = (mStatus == STATUS::FAILED) ? MFALSE : MTRUE;
      img.updateStatus(success);
      img.release();
      P1_DETAIL_LOGD(sp1_helper->mLogLevel,
                    "stream(%s|%#" PRIx64 ") release, status(%d)!",
                    TO_STREAM_IMG_STR(tag), img.getStreamId(), success);
    }
  }
  FUNCTION_TRACE_S_LV_END();
  return 0;
}

int32_t FrameInfo::releaseNddStreamInfo() {
  FUNCTION_TRACE_S_LV_BEGIN(mbTraceDebug, "P1-releaseNddStreamInfo");
  auto sp1_helper = mwp1_helper.lock();
  std::lock_guard<std::mutex> l(frameInfoLock);
  auto& vStream = mImg_tbl.at(STREAM_IMG::OUT_FULL_RAW);
  for (auto& img : vStream) {
    auto success = (mStatus == STATUS::FAILED) ? MFALSE : MTRUE;
    img.updateStatus(success);
    auto ret = img.release();
    P1_DETAIL_LOGD(sp1_helper->mLogLevel,
              "stream(%#" PRIx64 ") release, status(%d)!",
              img.getStreamId(), (ret != 0) ? 0 : success);
  }
  FUNCTION_TRACE_S_LV_END();
  return 0;
}

std::vector<STREAM_IMG>& FrameInfo::getImgList() {
  return mImgList;
}

};  // namespace NSP1Node
};  // namespace pipeline
};  // namespace v3
};  // namespace NSCam
