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
#include "pipeline/hwnode/p2/P2_StreamingProcessor.h"

#include <algorithm>
#include <fstream>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>
#include <utility>
#include <list>
#include <set>

#include "P2_Util.h"
#include "mtkcam-interfaces/utils/TuningUtils/FileReadRule.h"
#include "mtkcam-interfaces/utils/std/ULog.h"
#include "mtkcam-interfaces/feature/mcnr/MCNR_type.h"

#define P2_STREAMING_THREAD_NAME "p2_streaming"

#define IDLE_WAIT_TIME_MS 99
#define MULTI_SENSOR_READY (1)

using NSCam::NSCamFeature::VarMap;
using NSCam::NSCamFeature::NSFeaturePipe::FeaturePipeParam;
using NSCam::NSCamFeature::NSFeaturePipe::IStreamingFeaturePipe;
using NSCam::NSCamFeature::NSFeaturePipe::SFPIO;
using NSCam::NSCamFeature::NSFeaturePipe::SFPConfig;
using NSCam::PPUtil::ClipInfo;
using NSCam::PPUtil::OutAttr;
using NSCam::PPUtil::OutType;
using NSCam::PPUtil::SENSOR_ID;

using NSCam::Feature::P2Util::QueueMode;
using NSCam::Feature::P2Util::Queue_None;
using NSCam::Feature::P2Util::Queue_P1Out;
using NSCam::Feature::P2Util::Queue_PTPIOut;
using NSCam::Feature::P2Util::Queue_P2Out;
using NSCam::Feature::P2Util::MCNRDsMode;
using NSCam::Feature::P2Util::MCNR_None;
using NSCam::Feature::P2Util::MCNR_Down2;
using NSCam::Feature::P2Util::MCNR_Down4;
using NSCam::Feature::P2Util::MCNR_Down42;
using NSCam::Feature::P2Util::PQCtrl;
using NSCam::NSCamFeature::NSFeaturePipe::HAS_FSC;
using NSCam::NSCamFeature::NSFeaturePipe::MASK_RSC;
using NSCam::NSCamFeature::NSFeaturePipe::OFFSET_FSC;
using NSCam::PPUtil::SENSOR_ID;

namespace P2 {

#include "P2_DebugControl.h"
#define P2_CLASS_TAG StreamingProcessor
#define P2_TRACE TRACE_STREAMING_PROCESSOR
#include "P2_LogHeader.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_P2_STR_PROC);

const char* toStr(StreamingProcessor::SFPGroupMode mode) {
  switch (mode) {
    case StreamingProcessor::eGroupOne:     return "one";
    case StreamingProcessor::eGroupDiv:     return "div";
    case StreamingProcessor::eGroupSensor:  return "sensor";
    default:                                return "ERROR";
  }
}

const char* toReqActionStr(const StreamingProcessor::ReqAction act) {
  switch (act) {
    case StreamingProcessor::REQ_ACT_KEEP:      return "request keep";
    case StreamingProcessor::REQ_ACT_DROP_ONE:  return "request drop one";
    case StreamingProcessor::REQ_ACT_DROP_ALL:  return "request drop all";
    default:                                    return "ERROR";
  }
}

StreamingProcessor::StreamingProcessor()
    : Processor(P2_STREAMING_THREAD_NAME) {
  //    MY_LOG_FUNC_ENTER();
  this->setIdleWaitMS(IDLE_WAIT_TIME_MS);

  MY_LOG_FUNC_EXIT();
}

StreamingProcessor::~StreamingProcessor() {
  //    MY_LOG_S_FUNC_ENTER(mLog);
  this->uninit();
  MY_LOG_S_FUNC_EXIT(mLog);
}

MBOOL StreamingProcessor::onInit(const P2InitParam& param) {
  ILog log = param.mP2Info.mLog;
  MY_LOG_S_FUNC_ENTER(log);
  P2_CAM_TRACE_NAME(TRACE_DEFAULT, "P2_Streaming:init()");
  MBOOL ret = MFALSE;

  mP2Info = param.mP2Info;
  mLog = mP2Info.mLog;

  mUseGrallocTSQ =
      NSP2Util::property_get_bool("vendor.debug.p2s.gralloc.tsq", MFALSE);
  mBypssSFP = NSP2Util::property_get_bool("vendor.debug.p2s.sfp.bypass", false);
  mCopyOutMeta = NSP2Util::property_get_bool("vendor.debug.p2s.cpyout", true);
  mEarlyRelease =
      NSP2Util::property_get_bool("vendor.debug.p2s.earlymeta", true);


  // draw line
  mDrawType = NSP2Util::property_get_int32("vendor.debug.camera.draw.type",
                                   0);  // can set 15(10) = 1111(2) : draw
                                        // running vertical line on input buffer
  mDrawDefaultPosition = NSP2Util::property_get_int32(
      "vendor.debug.camera.draw.position", 50);  // 0 ~ 100 (%)
  mDrawMoveSpeed =
      NSP2Util::property_get_int32("vendor.debug.camera.draw.move.speed", 2);
  mDrawLineWidth = NSP2Util::property_get_int32(
      "vendor.debug.camera.draw.line.width", 10);  // 10 ~ 100 (%)
  mDrawValue =
      NSP2Util::property_get_int32("vendor.debug.camera.draw.value", 255);
  mDumpMeta =
      NSP2Util::property_get_int32("vendor.debug.camera.p2s.dumpmeta", 0);
  mForcedNoLoseless =
      NSP2Util::property_get_int32("vendor.debug.force.no.loseless", 0);

  decideGroupMode();

  ret = initFeaturePipe(mP2Info.getConfigInfo()) && init3A();
  if (ret) {
    mME0Mgr.init(mP2Info.getConfigInfo().mAllSensorID);
    mDepthMgr = std::make_shared<DepthMgr>();
    mSatMgr   = std::make_shared<SatMgr>();
    initGisCali();
  } else {
    uninitFeaturePipe();
    uninit3A();
    uninitGisCali();
  }

  MY_LOG_S_FUNC_EXIT(log);
  return ret;
}

MVOID StreamingProcessor::onUninit() {
  MY_LOG_S_FUNC_ENTER(mLog);
  P2_CAM_TRACE_NAME(TRACE_DEFAULT, "P2_Streaming:uninit()");
  mME0Mgr.uninit();
  uninitFeaturePipe();
  uninit3A();
  uninitGisCali();
  MY_LOG_S_FUNC_EXIT(mLog);
}

MVOID StreamingProcessor::onThreadStart() {
  MY_LOG_S_FUNC_ENTER(mLog);
  P2_CAM_TRACE_NAME(TRACE_DEFAULT, "P2_Streaming:threadStart()");
  MY_LOG_S_FUNC_EXIT(mLog);
}

MVOID StreamingProcessor::onThreadStop() {
  MY_LOG_S_FUNC_ENTER(mLog);
  P2_CAM_TRACE_NAME(TRACE_DEFAULT, "P2_Streaming:threadStop()");
  MY_LOG_S_FUNC_EXIT(mLog);
}

MVOID StreamingProcessor::decideGroupMode() {
  const auto& hint = mP2Info.getConfigInfo().mUsageHint;
  MBOOL p2InQ = (hint.mQueueMode == NSCam::Feature::P2Util::Queue_P1Out) ||
                (hint.mQueueMode == NSCam::Feature::P2Util::Queue_PTPIOut);
  // Not used right now
  MBOOL isMultiZoom = (hint.mDualMode &
                      NSCam::v1::Stereo::E_DUALCAM_FEATURE_ZOOM);
  MBOOL is3rdVSDoF = isPure3rdVSDoF() &&
                      hint.mTPICustomConfig.mPostTPI.mIsRun;
  MBOOL isTKDepth = isMtkDepth();
  MBOOL isPreTPIRun = hint.mTPICustomConfig.mPreTPI.mIsRun;
  MBOOL isPreTPIDiv = hint.mTPICustomConfig.mPreTPI.mIsDiv;

  // TODO(P2S) : VSDOF group mode maybe use one
  MBOOL multiSensor = MULTI_SENSOR_READY &&
                      (mP2Info.getConfigInfo().mAllSensorID.size() > 1) &&
                      (hint.mOutCfg.mHasPhysical || is3rdVSDoF ||
                       (isMultiZoom && isPreTPIRun)) && !isTKDepth;
  mGroupInMode = multiSensor ? eGroupSensor
                 : isPreTPIDiv && isPreTPIRun ? eGroupOne
                 : p2InQ ? eGroupDiv
                 : eGroupOne;

  MBOOL isSlavePhysical = (hint.mOutCfg.mHasPhysical
                        || is3rdVSDoF) && !isTKDepth;
  mGroupOutMode = p2InQ ? eGroupDiv
                 : multiSensor && isSlavePhysical ? eGroupSensor
                 : eGroupOne;

  MY_S_LOGI(mLog,
            "p2InQ=%d, isMultiZoom=%d, is3rdVSDoF=%d, isTKDepth=%d, "
            "isPreTPIRun=%d, isPreTPIDiv=%d, multiSensor=%d, "
            "isSlavePhysical=%d, GroupInMode=%s, GroupOutMode=%s",
            p2InQ, isMultiZoom, is3rdVSDoF, isTKDepth,
            isPreTPIRun, isPreTPIDiv, multiSensor,
            isSlavePhysical, toStr(mGroupInMode), toStr(mGroupOutMode));
}

MBOOL StreamingProcessor::onConfig(const P2ConfigParam& param) {
  MY_LOG_S_FUNC_ENTER(mLog);
  MBOOL ret = MTRUE;
  P2_CAM_TRACE_NAME(TRACE_DEFAULT, "P2_Streaming:config()");
  if (needReConfig(mP2Info.getConfigInfo(), param.mP2Info.getConfigInfo())) {
    std::lock_guard<std::mutex> _lock(mPayloadMutex);
    if (mPayloadList.size()) {
      MY_S_LOGE(mLog, "Config called before p2 is empty, size=%zu",
                mPayloadList.size());
      ret = MFALSE;
    } else {
      uninitFeaturePipe();
      ret = initFeaturePipe(param.mP2Info.getConfigInfo());
    }
  }
  if (ret) {
    mP2Info = param.mP2Info;
  }

  for (const auto& it : mP2Info.getConfigInfo().mGroupInIDs) {
    MY_S_LOGD(mLog,
              "GroupInIDs, s(%d), F0(%d/%s), F1(%d/%s), ME0(%d/%s), "
              "extF0(%d/%s), extF1(%d/%s), extME0(%d/%s)",
              it.first, it.second.mF0, mirrorToName(it.second.mF0),
              it.second.mF1, mirrorToName(it.second.mF1), it.second.mME0,
              mirrorToName(it.second.mME0), it.second.mExtF0,
              mirrorToName(it.second.mExtF0), it.second.mExtF1,
              mirrorToName(it.second.mExtF1), it.second.mExtME0,
              mirrorToName(it.second.mExtME0));
  }

  MY_LOG_S_FUNC_EXIT(mLog);
  return ret;
}

/* ====================================
 * ============Payload ========================
 ======================================*/

StreamingProcessor::Payload::Payload(
    StreamingProcessor* parent,
    const std::shared_ptr<P2RequestPack>& pReqPack,
    const ILog& mainLog)
    : mParent(parent),
      mRequestPack(pReqPack),
      mLog(mainLog) {}

StreamingProcessor::Payload::~Payload() {
  std::shared_ptr<P2Request> req = mRequestPack->mAnyRequest;
  if (req != NULL) {
    req->beginBatchRelease();
    mRequestPack = nullptr;
    req->releaseResource(P2Request::RES_ALL);
    req->endBatchRelease();
  }
}

FeaturePipeParam* StreamingProcessor::Payload::getMainFeaturePipeParam() {
  if (mRequestPack) {
    return mRequestPack->mFPP.get();
  }
  MY_S_LOGE(mLog, "can not find main feature param !!");
  return nullptr;
}

/* ====================================
 * ============Payload End ========================
 ======================================*/

std::shared_ptr<StreamingProcessor::P2RequestPack>
StreamingProcessor::makeRequestPacks(
    const std::vector<std::shared_ptr<P2Request>>& requests) const {
  const ILog& log = requests.empty() ? mLog : requests.front()->mLog;
  TRACE_S_FUNC_ENTER(log);
  MBOOL debugLog = (log.getLogLevel() >= 2);
  bool groupInSensor = (mGroupInMode == eGroupSensor);

  std::list<std::shared_ptr<P2Request>> validReqs;
  for (const auto& req : requests) {
    if (debugLog) {
      req->dump();
    }

    bool isPhy = req->isPhysic();
    bool hasInApp = req->isValidMeta(IN_APP);
    bool hasInAppPhy = req->hasValidMirrorMeta(IN_APP_PHY);
    bool hasMeta = req->hasValidMirrorMeta(IN_P1_HAL);
    bool hasMasterMeta = req->isValidMeta(IN_P1_HAL, req->getSensorID());
    bool missApp = !(hasInApp || hasInAppPhy);
    bool missPhyMeta = isPhy && !hasMeta;
    // Group In Sensor, master may change in SFP so MasterID can be fake.
    bool missMasterMeta = !groupInSensor && !isPhy && !hasMasterMeta;

    if ( missApp || missMasterMeta || missPhyMeta ) {
      MY_S_LOGW(
          log,
          "Meta check failed: "
          "isPhy(%d) hasInApp(%d) hasInAppPhy(%d) hasMeta(%d) hasMasterMeta(%d)"
          " missApp(%d) missPhyMeta(%d) missMasterMeta(%d)",
          isPhy, hasInApp, hasInAppPhy, hasMeta, hasMasterMeta,
          missApp, missPhyMeta, missMasterMeta);
      continue;
    }

    if (!req->hasInput() || !req->hasOutput()) {
      MY_S_LOGW(log, "req I/O Failed! hasI/O(%d/%d)", req->hasInput(),
                req->hasOutput());
      continue;
    }
    if (req->hasDropped(IO_DIR_OUT)) {
      MY_S_LOGW(log, "req has OUT image dropped, skip this frame");
      continue;
    }

    const auto act = isRequestValid(req);
    if (act == ReqAction::REQ_ACT_DROP_ALL) {
      validReqs.clear();
      break;
    } else if (act == ReqAction::REQ_ACT_DROP_ONE) {
      continue;
    } else {
      validReqs.push_back(req);
    }
  }

  return std::make_shared<P2RequestPack>(mP2Info.getConfigInfo(), validReqs,
                                         mGroupInMode, mGroupOutMode,
                                         mLastSensorGroupMap, mCopyOutMeta);
}

MBOOL StreamingProcessor::prepareInputs(
    const std::shared_ptr<Payload>& payload) {
  const ILog& log = payload->mLog;
  TRACE_S_FUNC_ENTER(log);
  auto& reqPack = payload->mRequestPack;
  prepareSMVR(reqPack, log);
  prepareStereoMessage(reqPack, log);
  GenOut genOut = reqPack->getGeneralOut();
  prepareCommon(reqPack, log);
  FeaturePipeParam& param = *(reqPack->mFPP);
  for (auto& it : reqPack->mSensorIns) {
    prepareFeatureParam(param, it.second, genOut, log);
  }
  TRACE_S_FUNC_EXIT(log);
  return MTRUE;
}

MBOOL StreamingProcessor::prepareME0(const std::shared_ptr<Payload>& payload) {
  TRACE_S_FUNC_ENTER(payload->mLog);
  std::set<MUINT32 /*sID*/> setCurrME0Sensors;

  auto& reqPack = payload->mRequestPack;
  for (auto& it : reqPack->mSensorIns) {
    P2Util::SensorIn& in = it.second;
    setCurrME0Sensors.insert(in.getSensorID());
    ME0Mgr::Cache cache;
    cache = mME0Mgr.updateME0(payload->mLog, in.mME0,
                              in.mExtME0, in.getSensorID());
    in.mPreME0 = cache.mPrev;
    in.mPreExtME0 = cache.mExtPrev;
  }
  mME0Mgr.releaseUnusedME0Cache(payload->mLog, setCurrME0Sensors);
  TRACE_S_FUNC_EXIT(payload->mLog);
  return MTRUE;
}

StreamingProcessor::ReqAction StreamingProcessor::isRequestValid(
    const std::shared_ptr<P2Request>& request) const {
  const auto& hint = mP2Info.getConfigInfo().mUsageHint;
  ReqAction act = ReqAction::REQ_ACT_KEEP;
  MBOOL isMultiZoom = (hint.mDualMode &
                      NSCam::v1::Stereo::E_DUALCAM_FEATURE_ZOOM);
  MBOOL isTKDepth = isMtkDepth();
  MBOOL isTKVSDoF = isMtkVSDoF();
  if (isMultiZoom) {
    act = isRequestValid_Zoom(request);
  } else if (isTKDepth || isTKVSDoF) {
    act = isRequestValid_VSDOF(request);
  }
  MY_S_LOGW_IF(act != ReqAction::REQ_ACT_KEEP, request->mLog,
               "MultiZoom(%d) TKDepth(%d) TKVSDoF(%d) ReqAction(%s)",
               isMultiZoom, isTKDepth, isTKVSDoF, toReqActionStr(act));
  return act;
}

MBOOL StreamingProcessor::prepareOutputs(
    const std::shared_ptr<Payload>& payload) const {
  P2_CAM_TRACE_CALL(TRACE_ADVANCED);
  TRACE_S_FUNC_ENTER(payload->mLog);
  MBOOL fdFull = mP2Info.getConfigInfo().mUsageHint.mForceFdNoCrop;

  auto& reqPack = payload->mRequestPack;
  for (auto& it : reqPack->mOutCache.mGroupOutMap) {
    for (auto& out : it.second) {
      // Crop
      for (auto& it : reqPack->mInCache.mSensorGroupMap) {
        auto sid = it.first;
        P2Util::SensorIn& in = reqPack->mSensorIns[sid];
        const std::shared_ptr<Cropper>& cropper = in.getCropper();
        ID_IMG src = out.mImg->getSrcMirrorID();
        bool needFull = (out.isFD() && fdFull) || out.isFullOut();
        bool needFDSensorCrop = out.isFD();
        MUINT32 cropFlag = Cropper::USE_RESIZED;
        cropFlag |= in.useCropRatio() ? Cropper::USE_CROP_RATIO : 0;
        cropFlag |= out.isPhysical() ? Cropper::USE_PHYSICAL : 0;
        cropFlag |= needFull ? Cropper::USE_FULL_CROP : 0;
        cropFlag |= needFDSensorCrop ? Cropper::USE_FD_SENSOR_CROP : 0;
        MSizeF cropRatio =
            in.useCropRatio() ? in.getCropRatio() : MSizeF(0.0f, 0.0f);
        MRectF cropF = cropper->calcViewAngleF(
            payload->mLog, out.mImg->getTransformSize(), cropFlag, cropRatio.w,
            cropRatio.h, DMAConstrain::NONE, src);
        out.setCrop(sid, cropF);
      }
      // Set LOSELESS Crop
      if (out.isDisplay()) {
        auto cropF = out.getCrop();

        // Enlarge for MTKEIS scaledDisp
        NSCam::MSizeF eisOutRatio = mPipeUsageHint.mWarpoutRatio;
        if (eisOutRatio.w && eisOutRatio.h) {
          cropF = enlargeROI(cropF,
                             1.0 / eisOutRatio.w,
                             1.0 / eisOutRatio.h);
        }

        // Enlarge for PostTPI scaledDisp
        if (mPipeUsageHint.mTPICustomConfig.mPostTPI.mMargin) {
          float postTPIMarginRatio = static_cast<float>(
            100 + mPipeUsageHint.mTPICustomConfig.mPostTPI.mMargin) / 100.0f;
          cropF = enlargeROI(cropF,
                             postTPIMarginRatio,
                             postTPIMarginRatio);
        }
        FeaturePipeParam* mainFPP = payload->getMainFeaturePipeParam();
        if (mainFPP  && !mForcedNoLoseless) {
          mainFPP->setVar<MRectF>(SFP_VAR::LOSELESS_ROI, cropF);
        }
      }
    }
  }
  TRACE_S_FUNC_EXIT(payload->mLog);
  return MTRUE;
}

MRectF StreamingProcessor::enlargeROI(
    const MRectF& roi, MFLOAT ratioW, MFLOAT ratioH) const {
  MRectF out;
  out.s.w = roi.s.w * ratioW;
  out.s.h = roi.s.h * ratioH;
  out.p.x = roi.p.x - roi.s.w * (ratioW - 1.0) / 2;
  out.p.y = roi.p.y - roi.s.h * (ratioH - 1.0) / 2;
  return out;
}

MVOID StreamingProcessor::releaseResource(
    const std::vector<std::shared_ptr<P2Request>>& requests,
    MUINT32 res) const {
  if (!requests.empty()) {
    std::shared_ptr<P2Request> firstReq = requests.front();
    firstReq->beginBatchRelease();
    for (auto&& req : requests) {
      req->releaseResource(res);
    }
    firstReq->endBatchRelease();
  }
}

StreamInfo toStreamInfo(const P2Util::P2SOutImg& img) {
  StreamInfo streamInfo;
  streamInfo.mDynamicRangeProfile = img.getAppStreamInfo().mDynamicRangeProfile;
  return streamInfo;
}

static MVOID parseIn(SFPIO::In& sfpin,
                     const P2Util::SensorIn::Img& img,
                     const MSize& sensorSize, const char* name) {
  if (img.valid()) {
    auto cbHolder = img.mBuf->getCBHandler();
    TRACE_FUNC_2("Img CBHolder(%s)(%p), valid(%d)", name , cbHolder.get(),
                                                cbHolder->isValid());
    MY_LOGF_IF(cbHolder == NULL, "MWCB Holder == Null");
    sfpin = SFPIO::In(cbHolder, ClipInfo(sensorSize, img.mClip));
    TRACE_FUNC_2("IN:mCBHolder(%p), valid(%d)", sfpin.mCBHolder.get(),
                                            sfpin.mCBHolder->isValid());
  }
}

static SFPIO::Out parseOut(const P2Util::P2SOutImg& img, OutType type) {
  auto holder = img.mImg->getAppCBHandler();
  SFPIO::Out out = holder ? SFPIO::Out(holder) :
                      SFPIO::Out(std::move(img.mImg->getIImageBufferPtrs()));
  auto lst = img.getSensorIDs();
  for (auto &sid : lst) {
    out.setOutAttr(sid,
      OutAttr(type, img.getCrop(sid), img.getSize(),
              toStreamInfo(img), img.getTransform()));
  }
  return out;
}

MVOID dumpMetaToBin(std::shared_ptr<P2Meta> meta,
                    const char* name,
                    const ILog& log) {
  auto dumpBinary = [](const char* data, size_t size,
                       std::string fn, const ILog& log) -> void {
    #define DUMP_PATH "/data/vendor/camera_dump"
    char filepath[512] = {0};
    int ret = snprintf(filepath, sizeof(filepath) - 1,
               "%s/%04u-%04u-%s_%zu.bin",
               DUMP_PATH, log.getLogMWRequestID(), log.getLogMWFrameID(),
               fn.c_str(), size);
    MY_LOGW_IF(ret == -1, "get full filepath fail");
    std::ofstream ofs(filepath, std::ios::out | std::ios_base::binary);
    if (!ofs.is_open()) {
      MY_LOGW("dump2Binary: open file(%s) fail", filepath);
      return;
    }
    MY_LOGD("write file(%s)", filepath);
    ofs.write(data, size);
    ofs.close();
    return;
  };

  auto size = meta->getIMetadataPtr()->flattenSize();
  MY_LOGD("%s size %zu", name, size);
  std::unique_ptr<char[]> chunk(new char[size]);
  ssize_t flat = meta->getIMetadataPtr()->flatten(chunk.get(), size);
  MY_LOGW_IF(flat <= 0, "flatten %s size error", name);
  dumpBinary(reinterpret_cast<const char*>(chunk.get()), size, name, log);
}

MVOID StreamingProcessor::toSFPIO(const std::shared_ptr<Payload>& payload,
                                  FeaturePipeParam& featureParam) const {
  featureParam.mBasicData.mMasterID = SENSOR_ID(
                                  payload->mRequestPack->mMasterID);
  SFPIO& sfpio = featureParam.mSFPIO;
  // Sensor Input
  for (const auto& it : payload->mRequestPack->mSensorIns) {
    const P2Util::SensorIn& input = it.second;
    MSize sensorSize = input.getSensorSize();
    SFPIO::SensorIn& sfpIn = sfpio.mSensorIn[SENSOR_ID(it.first)];

    TRACE_FUNC("mSensorIns id=%d,sensorSize=(%d,%d)",
                it.first, sensorSize.w, sensorSize.h);
    parseIn(sfpIn.mYUV1,      input.mYuv1, sensorSize, "mYUV1");
    parseIn(sfpIn.mYUV2,      input.mYuv2, sensorSize, "mYUV2");
    parseIn(sfpIn.mYUV3,      input.mYuv3, sensorSize, "mYUV3");
    parseIn(sfpIn.mYUV4,      input.mYuv4, sensorSize, "mYUV4");
    parseIn(sfpIn.mYUV5,      input.mYuv5, sensorSize, "mYUV5");
    parseIn(sfpIn.mME_curr,   input.mME0, sensorSize, "mME_curr");
    parseIn(sfpIn.mME_prev,   input.mPreME0, sensorSize, "mME_prev");
    parseIn(sfpIn.mExtME_curr, input.mExtME0, sensorSize, "mExtME_curr");
    parseIn(sfpIn.mExtME_prev, input.mPreExtME0, sensorSize, "mExtME_prev");
    parseIn(sfpIn.mSATRef,    input.mSATRef, sensorSize, "mSATRef");
    parseIn(sfpIn.mP1STT,     input.mP1Stt, sensorSize, "mP1STT");
    parseIn(sfpIn.mDepth,     input.mDepth, sensorSize, "mDepth");
    parseIn(sfpIn.mPreDepth,  input.mPreDepth, sensorSize, "mPreDepth");
    parseIn(sfpIn.mFE,        input.mFE, sensorSize, "mFE");
    parseIn(sfpIn.mAIStream,  input.mAIStream, sensorSize, "mAIStream");
    parseIn(sfpIn.mVainrRaw,  input.mVainrRaw, sensorSize, "mVainrRaw");
    sfpIn.mAppIn = input.mAppIn ? input.mAppIn->getIMetadataPtr() : nullptr;
    sfpIn.mHalIn = input.mHalIn ? input.mHalIn->getCBMetaHandler() : nullptr;
    sfpIn.mP1App =
        input.mP1AppIn ? input.mP1AppIn->getCBMetaHandler() : nullptr;
    sfpIn.mPhyAppIn =
        input.mAppPhyIn ? input.mAppPhyIn->getIMetadataPtr() : nullptr;

    if (sfpIn.mAppIn == nullptr) sfpIn.mAppIn = sfpIn.mPhyAppIn;

    if ( mDumpMeta ) {
      if (payload->mRequestPack->mAnyRequest->mDumpType != P2_DUMP_NONE) {
        if (input.mAppIn) {
          dumpMetaToBin(input.mAppIn, "AppMeta", payload->mLog);
        }
        if (input.mP1AppIn) {
          dumpMetaToBin(input.mP1AppIn, "P1AppMeta", payload->mLog);
        }
        if (input.mHalIn) {
          dumpMetaToBin(input.mHalIn, "HalMeta", payload->mLog);
        }
        if (input.mEarlyHalIn) {
          dumpMetaToBin(input.mEarlyHalIn, "EarlyHalMeta", payload->mLog);
        }
        if (input.mAppPhyIn) {
          dumpMetaToBin(input.mAppPhyIn, "PhyAppMeta", payload->mLog);
        }
      }
    }

    if (it.first != payload->mRequestPack->mMasterID &&
        !featureParam.mBasicData.mSlaveID.isValid()) {
      featureParam.mBasicData.mSlaveID = SENSOR_ID(it.first);
    } else if (it.first != payload->mRequestPack->mMasterID &&
               featureParam.mBasicData.mSlaveID.isValid() &&
               !featureParam.mBasicData.mSlaveID2.isValid()) {
      featureParam.mBasicData.mSlaveID2 = SENSOR_ID(it.first);
    }
  }

  struct InTable {
    SFPIO::GroupID sfpGID;
    GroupID p2sGID;
  } inTable[] = {
      {SFPIO::GroupID::IN_A, GroupID_A},
      {SFPIO::GroupID::IN_B, GroupID_B},
      {SFPIO::GroupID::IN_C, GroupID_C},
  };
  // GroupInCache
  // SensorIn must be 1-1 mapping to groupIn
  for (const InTable& t : inTable) {
    if (payload->mRequestPack->hasIn(t.p2sGID)) {
      SFPIO::InGroup& sfpInG = sfpio.mGroupIn[t.sfpGID];
      const MainIn& p2sInG =
          payload->mRequestPack->mInCache.mGroupInMap.at(t.p2sGID);
      SENSOR_ID sID = SENSOR_ID(p2sInG.mSensorID);
      SFPIO::SensorIn& sensorIn = sfpio.mSensorIn[sID];
      sfpInG.mSensor = sID;
      parseIn(sfpInG.mF0, p2sInG.mF0, p2sInG.mSensorSize, "mF0");
      parseIn(sfpInG.mF1, p2sInG.mF1, p2sInG.mSensorSize, "mF1");
      parseIn(sfpInG.mME_curr, p2sInG.mME0, p2sInG.mSensorSize, "mME_curr");
      parseIn(sfpInG.mExtME_curr, p2sInG.mExtME0, p2sInG.mSensorSize,
                                                        "mExtME_curr");
      parseIn(sfpInG.mExF0, p2sInG.mExtF0, p2sInG.mSensorSize, "mExF0");
      parseIn(sfpInG.mExF1, p2sInG.mExtF1, p2sInG.mSensorSize, "mExF1");

      if (p2sInG.mME0.valid()) {
        sfpInG.mME_prev = sensorIn.mME_prev;
      }
      if (p2sInG.mExtME0.valid()) {
        sfpInG.mExtME_prev = sensorIn.mExtME_prev;
      }
      sfpInG.mP1STT = sensorIn.mP1STT;
      sfpInG.mAppIn = sensorIn.mAppIn;
      sfpInG.mPhyAppIn = sensorIn.mPhyAppIn;
      sfpInG.mHalIn = sensorIn.mHalIn;
      sfpInG.mP1App = sensorIn.mP1App;
    }
  }

  // Out Cache
  struct OutTable {
    SFPIO::GroupID sfpGID;
    GroupID p2sGID;
  } outTable[] = {
      {SFPIO::GroupID::OUT_A, GroupID_A},
      {SFPIO::GroupID::OUT_B, GroupID_B},
  };
  GroupID metaOutG =
      payload->mRequestPack->hasOut(GroupID_A) ? GroupID_A : GroupID_B;
  for (const OutTable& t : outTable) {
    if (payload->mRequestPack->hasOut(t.p2sGID)) {
      const std::list<P2Util::P2SOutImg>& p2sList =
          payload->mRequestPack->mOutCache.mGroupOutMap.at(t.p2sGID);
      SFPIO::OutGroup& sfpOutG = sfpio.mGroupOut[t.sfpGID];

      for (const P2Util::P2SOutImg& out : p2sList) {
        if (out.isDisplay()) {
          sfpOutG.mDisplay = parseOut(out, OutType::PREVIEW);
        } else if (out.isRecord()) {
          sfpOutG.mRecord = parseOut(out, OutType::RECORD);
        } else if (out.isPhysical()) {
          sfpOutG.mPhysical = parseOut(out, OutType::PHYSICAL);
        } else if (out.isFD()) {
          sfpOutG.mFD = parseOut(out, OutType::FD);
        } else if (out.isFullOut()) {
          sfpOutG.mImg3o = parseOut(out, OutType::IMG3O);
        } else if (out.isAppDepth()) {
          sfpOutG.mAppDepth = parseOut(out, OutType::APP_DEPTH);
        } else {
          auto type = out.isVss() ? OutType::VSS :
                      out.isThumbnail() ? OutType::THUMBNAIL :
                      OutType::UNKNOWN;
          sfpOutG.mExtra.push_back(parseOut(out, type));
          if (supportVssToneMapping(
                mP2Info.getConfigInfo().mUsageHint.mOutCfg.mVssFmt) &&
              type != OutType::UNKNOWN) {
            auto dummyType = out.isVss() ? OutType::DUMMY_VSS :
            out.isThumbnail() ? OutType::DUMMY_THUMBNAIL :
            OutType::UNKNOWN;
            sfpOutG.mExtra.push_back(parseOut(out, dummyType));
          }
        }
      }

      // OutMeta
      if (t.p2sGID == metaOutG) {
        sfpOutG.mAppOut = payload->mRequestPack->getOutMetaPtr(OUT_APP);
        sfpOutG.mHalOut = payload->mRequestPack->getOutMetaPtr(OUT_HAL);
      }
      if (mGroupOutMode == eGroupSensor) {
        MUINT32 sID = payload->mRequestPack->mInCache.getSensorID(t.p2sGID);
        sfpOutG.mPhyAppOut = payload->mRequestPack->getPhyOutMetaPtr(sID);
      }
    }
  }
}

MBOOL
StreamingProcessor::supportVssToneMapping(NSCam::EImageFormat vssFmt) const {
  return mP2Info.getConfigInfo().mUsageHint.mIsHdr10 &&
         vssFmt != NSCam::eImgFmt_YUV_P010 &&
         !mP2Info.getConfigInfo().mUsageHint.mUseEarlyVSS;
}


std::shared_ptr<StreamingProcessor::Payload> StreamingProcessor::makePayLoad(
    const std::vector<std::shared_ptr<P2Request>>& requests,
    const std::shared_ptr<P2RequestPack>& reqPack) const {
  const ILog& log = requests.empty() ? mLog : requests.front()->mLog;
  TRACE_S_FUNC_ENTER(log);
  if (!reqPack || !reqPack->isValid()) {
    MY_S_LOGE(log, "requestPack is invalid!");
    return nullptr;
  }

  std::shared_ptr<Payload> payload = std::make_shared<Payload>(
      const_cast<StreamingProcessor*>(this), reqPack, log);

  MY_S_LOGD_IF(MTRUE, log,
               "masterID(%u) #Requests(%zu) validReqs(%zu), "
               "PendingPayload(%u)" PRId64,
               reqPack->mMasterID, requests.size(), reqPack->mRequests.size(),
               mPayloadCount.load());

  TRACE_S_FUNC_EXIT(log);
  return payload;
}

MBOOL StreamingProcessor::onEnque(
    const std::vector<std::shared_ptr<P2Request>>& requests) {
  P2_CAM_TRACE_CALL(TRACE_ADVANCED);
  const ILog& log = requests.empty() ? mLog : requests.front()->mLog;
  TRACE_S_FUNC_ENTER(log);
  std::shared_ptr<Payload> payload = NULL;

  P2_CAM_TRACE_BEGIN(TRACE_ADVANCED,
                     "P2_Streaming:onEnque->makeReqPacks_PayLoad");
  std::shared_ptr<P2RequestPack> reqPack = makeRequestPacks(requests);
  payload = makePayLoad(requests, reqPack);
  MBOOL ret = (payload != nullptr);
  P2_CAM_TRACE_END(TRACE_ADVANCED);

  if (!ret) {
    MY_S_LOGW(log, "make request pack or payload failed !! Drop Frame.");
    CAM_ULOG_DISCARD(NSCam::Utils::ULog::MOD_P2_STR_PROC,
                     NSCam::Utils::ULog::REQ_P2_STR_REQUEST,
                     log.getLogFrameID());
    std::shared_ptr<P2Request> req =
        requests.size() ? requests.front() : nullptr;
    if (req)
      req->beginBatchRelease();
    reqPack = nullptr;
    releaseResource(requests, P2Request::RES_ALL);
    if (req)
      req->endBatchRelease();
    return MFALSE;
  } else {
    incPayloadCount(log);
  }
  if (log.getLogLevel() > 2) reqPack->dump("PrepareInput In, ");

  P2_CAM_TRACE_BEGIN(TRACE_ADVANCED,
                     "P2_Streaming:onEnque->->prepareInputsInfo");
  ret &= ret && prepareInputs(payload) &&
         prepareME0(payload) && prepareDepth(payload) && prepareSat(payload) &&
         prepareOutputs(payload);

  P2_CAM_TRACE_END(TRACE_ADVANCED);
  if (!ret) {
    MY_S_LOGE(log, "prepare inputs or me0 or output failed !!");
    CAM_ULOG_DISCARD(NSCam::Utils::ULog::MOD_P2_STR_PROC,
                     NSCam::Utils::ULog::REQ_P2_STR_REQUEST,
                     log.getLogFrameID());
    return MFALSE;
  }
  drawP2InputLine(payload);

  mLastSensorGroupMap = reqPack->mInCache.mSensorGroupMap;

  const auto& hint = mP2Info.getConfigInfo().mUsageHint;
  MBOOL p1Q = (hint.mQueueMode == Queue_P1Out);
  MBOOL ptpiQ = (hint.mQueueMode == Queue_PTPIOut);

  reqPack->prepareQueueCache(p1Q, ptpiQ);
  releaseResource(requests, P2Request::RES_ALL);
  if (log.getLogLevel() > 1) reqPack->dump("SFPIn, ");

  if (!processP2(payload)) {
    CAM_ULOG_DISCARD(NSCam::Utils::ULog::MOD_P2_STR_PROC,
                  NSCam::Utils::ULog::REQ_P2_STR_REQUEST,
                  log.getLogFrameID());
    MY_S_LOGE(log, "processP2 failed !!");
    return MFALSE;
  }

  TRACE_S_FUNC_EXIT(log);
  return MTRUE;
}

MVOID StreamingProcessor::onNotifyFlush() {
  MY_LOG_S_FUNC_ENTER(mLog);
  P2_CAM_TRACE_NAME(TRACE_DEFAULT, "P2_Streaming:notifyFlush()");
  if (mFeaturePipe) {
    mFeaturePipe->notifyFlush();
  }
  MY_LOG_S_FUNC_EXIT(mLog);
}

MVOID StreamingProcessor::onWaitFlush() {
  MY_LOG_S_FUNC_ENTER(mLog);
  P2_CAM_TRACE_NAME(TRACE_DEFAULT, "P2_Streaming:waitFlush()");
  if (mFeaturePipe) {
    mFeaturePipe->flush();
  }
  waitFeaturePipeDone();
  mME0Mgr.releaseME0(mLog, ME0Mgr::POLICY_NO_CACHE);
  flushSMVRQ();
  mDepthMgr->clear();
  mSatMgr->clear();
  MY_LOG_S_FUNC_EXIT(mLog);
}

MVOID StreamingProcessor::onIdle() {
  MY_LOG_S_FUNC_ENTER(mLog);
#if 0
  mME0Mgr.releaseME0(mLog,
                     ME0Mgr::POLICY_NO_CACHE);
#endif
  MY_LOG_S_FUNC_EXIT(mLog);
}

NSCam::MCNR::DSMode toDsMode(MCNRDsMode mode) {
  switch (mode) {
    case MCNR_None:    return NSCam::MCNR::DSMode::OFF;
    case MCNR_Down2:   return NSCam::MCNR::DSMode::D2;
    case MCNR_Down4:   return NSCam::MCNR::DSMode::D4;
    case MCNR_Down42:  return NSCam::MCNR::DSMode::D42;
    default:                            return NSCam::MCNR::DSMode::UNKNOWN;
  }
}

IStreamingFeaturePipe::QueueMode toQMode(QueueMode mode) {
  switch (mode) {
    case Queue_None:    return IStreamingFeaturePipe::Queue_None;
    case Queue_P1Out:   return IStreamingFeaturePipe::Queue_P1Out;
    case Queue_PTPIOut:   return IStreamingFeaturePipe::Queue_PTPIOut;
    case Queue_P2Out:   return IStreamingFeaturePipe::Queue_P2Out;
    default:            return IStreamingFeaturePipe::Queue_None;
  }
}

IStreamingFeaturePipe::MCNRProp toMCNRProp(const P2ConfigInfo& config) {
  IStreamingFeaturePipe::MCNRProp prop;
  prop.mInLine = config.mUsageHint.mMCNRProp.mInLine;
  prop.mZoomReserveMargin = config.mUsageHint.mMCNRProp.mMarginRatio;
  prop.mMayLostMode = config.mUsageHint.mMCNRProp.mMayLostMode;
  return prop;
}

SFPIO::GroupMode toSFPGroupMode(StreamingProcessor::SFPGroupMode mode) {
  switch (mode) {
    case StreamingProcessor::eGroupOne:    return SFPIO::GroupMode::ONE;
    case StreamingProcessor::eGroupDiv:    return SFPIO::GroupMode::BY_PV_VR;
    case StreamingProcessor::eGroupSensor: return SFPIO::GroupMode::BY_SENSOR;
    default:                               return SFPIO::GroupMode::ONE;
  }
}

IStreamingFeaturePipe::UsageHint StreamingProcessor::getFeatureUsageHint(
    const P2ConfigInfo& config) {
  TRACE_S_FUNC_ENTER(mLog);
  IStreamingFeaturePipe::UsageHint pipeUsage;
  pipeUsage.mCameraInfoMap = mP2Info.getCameraInfo();
  switch (config.mP2Type) {
    case P2_PHOTO:
    case P2_PREVIEW:
      pipeUsage.mMode = IStreamingFeaturePipe::USAGE_P2A_FEATURE;
      break;
    case P2_CAPTURE:
    case P2_TIMESHARE_CAPTURE:
      pipeUsage.mMode = IStreamingFeaturePipe::USAGE_P2A_PASS_THROUGH;
      break;
    case P2_HS_VIDEO:
      pipeUsage.mIsHighSpeedVideo = true;
      pipeUsage.mMode = IStreamingFeaturePipe::USAGE_BATCH_SMVR;
      break;
    case P2_BATCH_SMVR:
      pipeUsage.mMode = IStreamingFeaturePipe::USAGE_BATCH_SMVR;
      break;
    case P2_VIDEO:
      pipeUsage.mMode = IStreamingFeaturePipe::USAGE_FULL;
      break;
    case P2_DUMMY:
      pipeUsage.mMode = IStreamingFeaturePipe::USAGE_DUMMY;
      MY_S_LOGD(mLog, "Using Dummy streaming feature pipe");
      break;
    case P2_UNKNOWN:
    default:
      pipeUsage.mMode = IStreamingFeaturePipe::USAGE_FULL;
      break;
  }

  pipeUsage.mStreamingSize = config.mUsageHint.mStreamingSize;
  pipeUsage.mExtStreamingSize = config.mUsageHint.mExtStreamingSize;
  if (pipeUsage.mStreamingSize.w == 0 || pipeUsage.mStreamingSize.h == 0) {
    MY_S_LOGW(mLog, "no streaming size in UsageHint");
  }
  pipeUsage.mOutSizeVector = config.mUsageHint.mOutSizeVector;

  // Set EIS Info
  pipeUsage.mEISInfo = config.mUsageHint.mEisInfo;
  pipeUsage.mWarpoutRatio = config.mUsageHint.mWarpoutRatio;
  pipeUsage.m3DNRMode = config.mUsageHint.m3DNRMode;
  pipeUsage.mAISSMode = config.mUsageHint.mAISSMode;
  pipeUsage.mAISegMode = config.mUsageHint.mAISegMode;
  pipeUsage.mProvideStt = config.mUsageHint.mProvideStt;
  pipeUsage.mFSCMode = config.mUsageHint.mFSCMode;
  pipeUsage.mDualMode = config.mUsageHint.mDualMode;
  pipeUsage.mSMVRSpeed = config.mUsageHint.mSMVRSpeed;
  pipeUsage.mSecType = config.mUsageHint.mSecType;
  pipeUsage.mEnableUFBCYUV = config.mUsageHint.mEnableUFBCYUV;
  pipeUsage.mUseEarlyVSS = config.mUsageHint.mUseEarlyVSS;
  pipeUsage.mUseTSQ = config.mUsageHint.mUseTSQ;
  pipeUsage.mTP = config.mUsageHint.mTP;
  pipeUsage.mIsMultiBundle = config.mUsageHint.mIsMultiBundle;
  pipeUsage.mFSCMaxMarginRatio = config.mUsageHint.mFSCMaxMarginRatio;
  pipeUsage.mTPMarginRatio = config.mUsageHint.mTPMarginRatio;
  pipeUsage.mAppSessionMeta = config.mUsageHint.mAppSessionMeta;
  pipeUsage.mHalMetadataMap = config.mUsageHint.mHalMetadataMap;
  pipeUsage.mAllSensorIDs = config.mAllSensorID;
  pipeUsage.mMCNRProp = toMCNRProp(config);
  pipeUsage.mVhdrExposureBase = config.mUsageHint.mVhdrExposureBase;
  std::set<MUINT32> validCfg;
  MUINT32 validCfgSID = INVALID_SENSOR_ID;
  for (const auto& it : config.mUsageHint.mMCNRCfgMap) {
    IStreamingFeaturePipe::MCNRCfg& mcnrConfig =
      pipeUsage.mMCNRCfgMap[it.first];
    mcnrConfig.mDsMode = toDsMode(it.second.mDsMode);
    mcnrConfig.mLayer = it.second.mLayer;
    mcnrConfig.mUsePFT = it.second.mUsePFT;
    mcnrConfig.mUseHWMM = it.second.mUseHWMM;
    mcnrConfig.mIsoThreshold = it.second.mIsoThreshold;
    mcnrConfig.mIsoOffset = it.second.mIsoOffset;
    mcnrConfig.mUseAIColor = it.second.mUseAIColor;
    mcnrConfig.mPreviousTNC = it.second.mPreviousTNC;
    mcnrConfig.mUseAISeg = it.second.mUseAISeg;
    mcnrConfig.mExtDsMode = toDsMode(it.second.mExtDsMode);
    mcnrConfig.mExtLayer = it.second.mExtLayer;
    mcnrConfig.mExtUsePFT = it.second.mExtUsePFT;
    mcnrConfig.mExtUseHWMM = it.second.mExtUseHWMM;
    mcnrConfig.mExtIsoThreshold = it.second.mExtIsoThreshold;
    mcnrConfig.mExtIsoOffset = it.second.mExtIsoOffset;
    mcnrConfig.mExtUseAIColor = it.second.mExtUseAIColor;
    mcnrConfig.mExtPreviousTNC = it.second.mExtPreviousTNC;
    mcnrConfig.mExtUseAISeg = it.second.mExtUseAISeg;
    validCfg.insert(it.first);
    validCfgSID = it.first;
  }
  MY_LOGF_IF(validCfg.size() == 0,
    "No Valid MCNR Cfg from pipeline!!");
  for (MUINT32 sID : pipeUsage.mAllSensorIDs) {
    if (validCfg.count(sID) == 0) {
      pipeUsage.mMCNRCfgMap[sID] = pipeUsage.mMCNRCfgMap.at(validCfgSID);
      MY_LOGI("Force set MCNR Config from sID(%u) to (%u)",
        validCfgSID, sID);
    }
  }
  pipeUsage.mQMode = toQMode(config.mUsageHint.mQueueMode);
  pipeUsage.mSFPCfg.mInGroupMode = toSFPGroupMode(mGroupInMode);
  pipeUsage.mSFPCfg.mOutGroupMode = toSFPGroupMode(mGroupOutMode);
  std::set<MUINT32> validGroupIn;
  MUINT32 validSID = INVALID_SENSOR_ID;
  for (const auto& it : config.mUsageHint.mGroupInSizeMap) {
    auto& gIn = pipeUsage.mGroupInMap[it.first];
    gIn.mP1F0 = it.second.mP1F0;
    gIn.mP2F0 = it.second.mP2F0;
    gIn.mP1F1 = it.second.mP1F1;
    gIn.mP2F1 = it.second.mP2F1;
    gIn.mP1ME0 = it.second.mP1ME0;
    gIn.mP2ME0 = it.second.mP2ME0;
    gIn.mP1ExtF0 = it.second.mP1ExtF0;
    gIn.mP2ExtF0 = it.second.mP2ExtF0;
    gIn.mP1ExtF1 = it.second.mP1ExtF1;
    gIn.mP2ExtF1 = it.second.mP2ExtF1;
    gIn.mP1ExtME0 = it.second.mP1ExtME0;
    gIn.mP2ExtME0 = it.second.mP2ExtME0;
    if (gIn.mP1F0.size() || gIn.mP1ExtF0.size()) {
      validGroupIn.insert(it.first);
      validSID = it.first;
    }
  }
  MY_LOGF_IF(validGroupIn.size() == 0,
    "No Valid Group In size from pipeline!!");
  for (MUINT32 sID : pipeUsage.mAllSensorIDs) {
    if (validGroupIn.count(sID) == 0) {
      pipeUsage.mGroupInMap[sID] = pipeUsage.mGroupInMap.at(validSID);
      MY_LOGI("Force set MCNR groupIn size from sID(%u) to (%u)",
        validSID, sID);
    }
  }
  pipeUsage.mIsHdr10 = config.mUsageHint.mIsHdr10;
  pipeUsage.mHdr10Spec = config.mUsageHint.mHdr10Spec;

  pipeUsage.mOutCfg.mMaxOutNum = config.mUsageHint.mOutCfg.mMaxOutNum;
  pipeUsage.mOutCfg.mHasPhysical = config.mUsageHint.mOutCfg.mHasPhysical;
  pipeUsage.mOutCfg.mHasLarge = config.mUsageHint.mOutCfg.mHasLarge;
  pipeUsage.mOutCfg.mHasFull = config.mUsageHint.mOutCfg.mHasFull;
  pipeUsage.mOutCfg.mFDSize = config.mUsageHint.mOutCfg.mFDSize;
  pipeUsage.mOutCfg.mVideoSize = config.mUsageHint.mOutCfg.mVideoSize;
  pipeUsage.mOutCfg.mDisplaySize = config.mUsageHint.mOutCfg.mDisplaySize;
  pipeUsage.mOutCfg.mVssSize = config.mUsageHint.mOutCfg.mVssSize;
  pipeUsage.mOutCfg.mMaxThumbnailSize =
    config.mUsageHint.mOutCfg.mMaxThumbnailSize;
  pipeUsage.mOutCfg.mVssFmt = config.mUsageHint.mOutCfg.mVssFmt;

  pipeUsage.mInCfg.mPrevFps = config.mUsageHint.mInCfg.mPrevFps;
  pipeUsage.mInCfg.mReqFPS = config.mUsageHint.mInCfg.mReqFps;
  pipeUsage.mInCfg.mP1Batch = config.mUsageHint.mInCfg.mP1Batch;
  pipeUsage.mInCfg.mP1F0Fmt = config.mUsageHint.mInCfg.mP1F0Fmt;
  pipeUsage.mInCfg.mP1F1Fmt = config.mUsageHint.mInCfg.mP1F1Fmt;
  pipeUsage.mInCfg.mP1ExtF0Fmt = config.mUsageHint.mInCfg.mP1ExtF0Fmt;

  pipeUsage.mTPICustomConfig = config.mUsageHint.mTPICustomConfig;

  pipeUsage.mUseScenarioRecorder = config.mUseScenarioRecorder;

  pipeUsage.mImgDataSpace.displayDataSpace =
    config.mUsageHint.mImgDataSpace.displayDataSpace;
  pipeUsage.mImgDataSpace.recordDataSpace =
    config.mUsageHint.mImgDataSpace.recordDataSpace;

  pipeUsage.mColorSpace = config.mUsageHint.mColorSpace;

  pipeUsage.mP2RBMask =
      NSP2Util::property_get_int32("vendor.debug.camera.p2rb.mask", 0);
  MY_LOGD("p2rb: ReadbackMask(0x%x)", pipeUsage.mP2RBMask);

  pipeUsage.mSupportStagger = config.mUsageHint.mSupportStagger;
  pipeUsage.mEarlyDispatch = config.mUsageHint.mEarlyDispatch;

  TRACE_S_FUNC_EXIT(mLog);
  return pipeUsage;
}

MBOOL StreamingProcessor::needReConfig(const P2ConfigInfo& oldConfig,
                                       const P2ConfigInfo& newConfig) {
  TRACE_S_FUNC_ENTER(mLog);
  MBOOL ret = MFALSE;
  const P2UsageHint& oldHint = oldConfig.mUsageHint;
  const P2UsageHint& newHint = newConfig.mUsageHint;
  if ((newHint.mEisInfo.mode != oldHint.mEisInfo.mode) ||
      (newHint.mEisInfo.factor != oldHint.mEisInfo.factor) ||
      (newHint.mStreamingSize != oldHint.mStreamingSize)) {
    ret = MTRUE;
  }
  MY_S_LOGI(
      mLog,
      "re-config=%d, EISMode(%d=>%d), EISFactor(%d=>%d), Size(%dx%d=>%dx%d)",
      ret, oldHint.mEisInfo.mode, newHint.mEisInfo.mode,
      oldHint.mEisInfo.factor, newHint.mEisInfo.factor,
      oldHint.mStreamingSize.w, oldHint.mStreamingSize.h,
      newHint.mStreamingSize.w, newHint.mStreamingSize.h);
  TRACE_S_FUNC_EXIT(mLog);
  return ret;
}

MBOOL StreamingProcessor::initFeaturePipe(const P2ConfigInfo& config) {
  TRACE_S_FUNC_ENTER(mLog);
  MBOOL ret = MFALSE;

  mPipeUsageHint = getFeatureUsageHint(config);
  P2_CAM_TRACE_BEGIN(TRACE_DEFAULT, "P2_Streaming:FeaturePipe create");
  mFeaturePipe = IStreamingFeaturePipe::createInstance(
      mP2Info.getConfigInfo().mMainSensorID, mPipeUsageHint);
  P2_CAM_TRACE_END(TRACE_DEFAULT);
  if (mFeaturePipe == NULL) {
    MY_S_LOGE(mLog, "OOM: cannot create FeaturePipe");
  } else {
    P2_CAM_TRACE_BEGIN(TRACE_DEFAULT, "P2_Streaming:FeaturePipe init");
    ret = mFeaturePipe->init(getName());
    P2_CAM_TRACE_END(TRACE_DEFAULT);
    for (MUINT32 id : mP2Info.getConfigInfo().mAllSensorID) {
      if (id != mP2Info.getConfigInfo().mMainSensorID) {
        mFeaturePipe->addMultiSensorID(id);
      }
    }
    if (!ret) {
      MY_S_LOGE(mLog, "FeaturePipe init failed");
    }
  }
  TRACE_S_FUNC_EXIT(mLog);
  return ret;
}

MVOID StreamingProcessor::uninitFeaturePipe() {
  TRACE_S_FUNC_ENTER(mLog);
  if (mFeaturePipe) {
    mFeaturePipe->uninit(getName());
    mFeaturePipe->destroyInstance();
    mFeaturePipe = nullptr;
  }
  TRACE_S_FUNC_EXIT(mLog);
}

MBOOL StreamingProcessor::init3A() {
  TRACE_S_FUNC_ENTER(mLog);
  MBOOL ret = MTRUE;
  for (MUINT32 sensorID : mP2Info.getConfigInfo().mAllSensorID) {
    P2_CAM_TRACE_FMT_BEGIN(TRACE_DEFAULT, "P2_Streaming:3A/Isp(%u) create",
                           sensorID);
    mHal3AMap[sensorID] = mtk::hal3a::IHal3AAssist::createInstance(sensorID);
    P2_CAM_TRACE_END(TRACE_DEFAULT);
  }
  TRACE_S_FUNC_EXIT(mLog);
  return ret;
}

MVOID StreamingProcessor::uninit3A() {
  TRACE_S_FUNC_ENTER(mLog);

  TRACE_S_FUNC_EXIT(mLog);
}

MVOID StreamingProcessor::waitFeaturePipeDone() {
  TRACE_S_FUNC_ENTER(mLog);
  std::unique_lock<std::mutex> _lock(mPayloadMutex);
  while (mPayloadList.size()) {
    mPayloadCondition.wait(_lock);
  }
  TRACE_S_FUNC_EXIT(mLog);
}

MVOID StreamingProcessor::incPayloadCount(const ILog& log) {
  TRACE_FUNC_ENTER();
  TRACE_S_FUNC(log, "count=%d", mPayloadCount.load());
  ++mPayloadCount;
  TRACE_FUNC_EXIT();
}

MVOID StreamingProcessor::decPayloadCount(const ILog& log) {
  TRACE_FUNC_ENTER();
  TRACE_S_FUNC(log, "count=%d", mPayloadCount.load());
  --mPayloadCount;
  TRACE_FUNC_EXIT();
}

MVOID StreamingProcessor::incPayload(const std::shared_ptr<Payload>& payload) {
  TRACE_S_FUNC_ENTER(payload->mLog);
  std::lock_guard<std::mutex> _lock(mPayloadMutex);
  mPayloadList.push_back(payload);
  FeaturePipeParam* sFPP = payload->getMainFeaturePipeParam();
  if (sFPP != nullptr) {
    sFPP->setVar<std::shared_ptr<Payload>>(SFP_VAR::STREAMING_PAYLOAD, payload);
  } else {
    MY_S_LOGE(payload->mLog, "Error, getMainFeaturePipeParam return null !!");
  }
  TRACE_S_FUNC_EXIT(payload->mLog);
}

MBOOL StreamingProcessor::decPayload(FeaturePipeParam& param,
                                     const std::shared_ptr<Payload>& payload,
                                     MBOOL checkOrder) {
  TRACE_S_FUNC_ENTER(payload->mLog);
  std::lock_guard<std::mutex> _lock(mPayloadMutex);
  MBOOL ret = MFALSE;
  auto it = find(mPayloadList.begin(), mPayloadList.end(), payload);
  if (it != mPayloadList.end()) {
    if (checkOrder && it != mPayloadList.begin()) {
      MY_S_LOGW(payload->mLog, "callback out of order");
    }
    mPayloadList.erase(it);
    decPayloadCount(payload->mLog);
    mPayloadCondition.notify_all();
    ret = MTRUE;
  } else {
    MY_S_LOGE(payload->mLog, "Payload not released: invalid data=%p list=%zu",
              payload.get(), mPayloadList.size());
  }

  param.clearVar<std::shared_ptr<Payload>>(SFP_VAR::STREAMING_PAYLOAD);
  TRACE_S_FUNC_EXIT(payload->mLog);
  return ret;
}

MVOID StreamingProcessor::prepareFeatureParam(FeaturePipeParam& param,
                                              P2Util::SensorIn& input,
                                              const GenOut& out,
                                              const ILog& log) {
  TRACE_S_FUNC_ENTER(log);

  // Begin feature plug-in section
  prepareFSC(param, input, log);
  prepareEIS(param, input, out, log);
  prepareTP(input, log);
  // End feaure plug-in section

  TRACE_S_FUNC_EXIT(log);
}

MBOOL StreamingProcessor::prepareTP(P2Util::SensorIn& input,
                                    const ILog& log) const {
  TRACE_S_FUNC_ENTER(log);
  MFLOAT tpMarginRatio = mP2Info.getConfigInfo().mUsageHint.mTPMarginRatio;
  if (tpMarginRatio != 1.0f) {
    input.addCropRatio("tpi", 1.0f / tpMarginRatio);
  }
  TRACE_S_FUNC_EXIT(log);
  return MTRUE;
}

MBOOL StreamingProcessor::prepareCommon(
                                    std::shared_ptr<P2RequestPack>& reqPack,
                                    const ILog& log) const {
  TRACE_S_FUNC_ENTER(log);
  IStreamingFeaturePipe::eAppMode& mode = reqPack->mFPP->mBasicData.mAppMode;

  switch (reqPack->mP2Pack.getFrameData().mAppMode) {
    case MTK_FEATUREPIPE_PHOTO_PREVIEW:
      mode = IStreamingFeaturePipe::APP_PHOTO_PREVIEW;
      break;
    case MTK_FEATUREPIPE_VIDEO_PREVIEW:
      mode = IStreamingFeaturePipe::APP_VIDEO_PREVIEW;
      break;
    case MTK_FEATUREPIPE_VIDEO_RECORD:
      mode = IStreamingFeaturePipe::APP_VIDEO_RECORD;
      break;
    case MTK_FEATUREPIPE_VIDEO_STOP:
      mode = IStreamingFeaturePipe::APP_VIDEO_STOP;
      break;
    default:
      mode = IStreamingFeaturePipe::APP_PHOTO_PREVIEW;
      break;
  }

  TRACE_S_FUNC_EXIT(log);
  return MTRUE;
}

MBOOL StreamingProcessor::processP2(const std::shared_ptr<Payload>& payload) {
  P2_CAM_TRACE_CALL(TRACE_ADVANCED);
  TRACE_S_FUNC_ENTER(payload->mLog);
  MBOOL ret = MFALSE;
  incPayload(payload);
  std::shared_ptr<FeaturePipeParam>& pFPP = payload->mRequestPack->mFPP;

  if (!pFPP) {
    MY_S_LOGE(payload->mLog, "pFPP is null!!");
    CAM_ULOG_DISCARD(NSCam::Utils::ULog::MOD_P2_STR_PROC,
                     NSCam::Utils::ULog::REQ_P2_STR_REQUEST,
                     payload->mLog.getLogFrameID());
    return MFALSE;
  }
  toSFPIO(payload, *pFPP);
  pFPP->mCallback = sFPipeCB;
  pFPP->mP2Debug = payload->mRequestPack->mAnyRequest->mP2Debug;
  pFPP->mP2Pack = payload->mRequestPack->mP2Pack;
  pFPP->mDumpType = payload->mRequestPack->mAnyRequest->mDumpType;
  pFPP->mDequeSuccess = MTRUE;  // Default assume SFP run normally

  P2_CAM_TRACE_BEGIN(TRACE_ADVANCED, "P2_Streaming:drv enq");
  if (mBypssSFP) {
    MY_S_LOGD(payload->mLog, "Skip SFP and direct return!");
    FeaturePipeParam::MSG_INFO info;
    sFPipeCB(FeaturePipeParam::MSG_FRAME_DONE, info, *pFPP);
    ret = MTRUE;
  } else {
    ret = mFeaturePipe->enque(pFPP);
  }
  P2_CAM_TRACE_END(TRACE_ADVANCED);
  if (!ret) {
    for (auto& it : pFPP->mSFPIO.mSensorIn) {
      if (!it.second.fetchSuccess) {
        mME0Mgr.releasebySensorID(it.first.u32());
      }
    }
    if (mDepthMgr && (isMtkDepth() || isMtkVSDoF())) {
      const auto key = payload->mRequestPack->mP2Pack.getFrameData().mMWFrameNo;
      mDepthMgr->pop(key);
      pFPP->clearVar<std::shared_ptr<DepthMgr> >(SFP_VAR::DEPTH_MANAGER);
    }
    if (mSatMgr && isMtkSat()) {
      const auto key = payload->mRequestPack->mP2Pack.getFrameData().mMWFrameNo;
      mSatMgr->pop(key);
      pFPP->clearVar<std::shared_ptr<SatMgr> >(SFP_VAR::SAT_MANAGER);
    }
    MY_S_LOGW(payload->mLog, "enque failed");
    payload->mRequestPack->updateBufferResult(MFALSE);
    decPayload(*pFPP, payload, MFALSE);
  }
  TRACE_S_FUNC_EXIT(payload->mLog);
  return ret;
}

MVOID StreamingProcessor::onFPipeCB(FeaturePipeParam::MSG_TYPE msg,
                                    FeaturePipeParam& param,
                                    const FeaturePipeParam::MSG_INFO& info,
                                    const std::shared_ptr<Payload>& payload) {
  char cbInfo[64];
  int res = snprintf(cbInfo, sizeof(cbInfo), "msg: %d, success:%d, "
                     "releaseSID size:%zu, outMask:%d",
                     msg, param.mDequeSuccess,
                     info.mEarlyReleaseSIDs.size(), info.mOutReleaseMask);
  MY_LOGE_IF((res < 0), "snprintf failed!");
  TRACE_S_FUNC_ENTER(payload->mLog, "%s", cbInfo);
  P2_CAM_TRACE_NAME_INFO(TRACE_DEFAULT, "P2_Streaming:onFPipeCB()", cbInfo);
  std::shared_ptr<P2RequestPack>& reqPack = payload->mRequestPack;
  std::shared_ptr<P2Request>& oneRequest = reqPack->mAnyRequest;

  std::set<MUINT32> sIDs = reqPack->mInCache.mSensorIDs;
  if (oneRequest != nullptr) {
    oneRequest->beginBatchRelease();
    drawP2OutputLine(payload);
  } else {
    MY_S_LOGE(payload->mLog, "cannot get P2Request to do batchRelease!!");
  }
  if (msg == FeaturePipeParam::MSG_FRAME_DONE) {
    reqPack->updateP2DebugData();
    reqPack->updateBufferResult(param.mDequeSuccess);
    reqPack->updateMetaResult(param.mDequeSuccess);
    if (param.getVar<MBOOL>(SFP_VAR::EIS_SKIP_RECORD, MFALSE)) {
      reqPack->dropRecord();
    }

    if (isBatchSMVR()) {
      processSMVRQ(param, payload);
    }
    P2_CAM_TRACE_BEGIN(TRACE_ADVANCED, "MSG_FRAME_DONE->earlyRelease");
    reqPack->earlyRelease(P2RequestPack::RELEASE_ALL_IMG_META, sIDs);

    P2_CAM_TRACE_END(TRACE_ADVANCED);
  } else if (msg == FeaturePipeParam::MSG_DISPLAY_DONE) {
    reqPack->updateP2DebugData();
    reqPack->updateBufferResult(param.mDequeSuccess);
    reqPack->updateMetaResult(param.mDequeSuccess);
    MUINT32 outMask = P2RequestPack::RELEASE_UN_QUEUE_IMG;
    std::set<MUINT32> releaseQueueSIDs;
    if (mEarlyRelease) outMask |= P2RequestPack::RELEASE_OUT_META;
    if (info.mOutReleaseMask & FeaturePipeParam::OUT_VSS_YUV) {
      outMask |= P2RequestPack::RELEASE_QUEUE_VSS_IMG;
    }
    for (const auto& earlySID : info.mEarlyReleaseSIDs) {
      if (earlySID.isValid())
        releaseQueueSIDs.insert(earlySID.u32());
    }
    if (releaseQueueSIDs.size()) {
      outMask |= P2RequestPack::RELEASE_UN_SELECT_IMG;
    }
    reqPack->earlyRelease(outMask, sIDs, releaseQueueSIDs);
  } else if (msg == FeaturePipeParam::MSG_RSSO_DONE) {
    reqPack->updateBufferResult(param.mDequeSuccess);
    reqPack->earlyRelease(P2RequestPack::RELEASE_ME, sIDs);
  }
  if (oneRequest != nullptr) {
    oneRequest->endBatchRelease();
    if (msg == FeaturePipeParam::MSG_DISPLAY_DONE
        || msg == FeaturePipeParam::MSG_FRAME_DONE) {
      oneRequest->earlyDispatch();
    }
  }
  TRACE_S_FUNC_EXIT(payload->mLog);
}

MBOOL StreamingProcessor::sFPipeCB(FeaturePipeParam::MSG_TYPE msg,
                                   const FeaturePipeParam::MSG_INFO& info,
                                   FeaturePipeParam& param) {
  TRACE_FUNC_ENTER();
  MBOOL ret = MTRUE;
  P2_CAM_TRACE_BEGIN(TRACE_ADVANCED, "get payload");
  std::shared_ptr<Payload> payload = param.getVar<std::shared_ptr<Payload>>(
      SFP_VAR::STREAMING_PAYLOAD, nullptr);
  P2_CAM_TRACE_END(TRACE_ADVANCED);
  if (payload == nullptr) {
    MY_LOGW("invalid payload = NULL, msg(%d)", msg);
    ret = MFALSE;
  } else if (payload->mParent == nullptr) {
    MY_LOGW("invalid payload(%p), parent = NULL", payload.get());
    payload = nullptr;
  } else {
    payload->mParent->onFPipeCB(msg, param, info, payload);
  }
  if (msg == FeaturePipeParam::MSG_FRAME_DONE && payload != nullptr) {
    P2_CAM_TRACE_BEGIN(TRACE_ADVANCED, "payload->mParent->decPayload");
    payload->mParent->decPayload(param, payload, MTRUE);
    P2_CAM_TRACE_END(TRACE_ADVANCED);
  }
  // release Depth-related hal buffer
  // NOTE: payload might be nullptr because of FrameDone already happened
  if ((msg == FeaturePipeParam::MSG_DEPTHUSAGE_DONE_DEPTH) ||
      (msg == FeaturePipeParam::MSG_DEPTHUSAGE_DONE_FE)) {
    std::shared_ptr<DepthMgr> depthMgr =
      param.getVar<std::shared_ptr<DepthMgr> >(SFP_VAR::DEPTH_MANAGER, nullptr);
    if (depthMgr == nullptr) {
      MY_LOGE("invalid depthMgr = NULL, msg(%d)", msg);
    } else {
      const auto key = param.mP2Pack.getFrameData().mMWFrameNo;
      const auto masterID = param.mBasicData.mMasterID.u32();
      const auto slaveID = param.mBasicData.mSlaveID.u32();
      if (msg == FeaturePipeParam::MSG_DEPTHUSAGE_DONE_DEPTH) {
        depthMgr->release(key, masterID, DepthMgr::DEPTH);
        depthMgr->release(key, slaveID, DepthMgr::DEPTH);
      } else if (msg == FeaturePipeParam::MSG_DEPTHUSAGE_DONE_FE) {
        depthMgr->release(key, masterID, DepthMgr::FE);
        depthMgr->release(key, slaveID, DepthMgr::FE);
      }
      if (depthMgr->isReleased(key)) {
        param.clearVar<std::shared_ptr<DepthMgr> >(SFP_VAR::DEPTH_MANAGER);
      }
    }
  }

  // release Sat-related hal buffer
  // NOTE: payload might be nullptr because of FrameDone already happened
  if (msg == FeaturePipeParam::MSG_SATUSAGE_DONE) {
    std::shared_ptr<SatMgr> satMgr =
      param.getVar<std::shared_ptr<SatMgr> >(SFP_VAR::SAT_MANAGER, nullptr);
    if (satMgr == nullptr) {
      MY_LOGE("invalid satMgr = NULL, msg(%d)", msg);
    } else {
      const auto key = param.mP2Pack.getFrameData().mMWFrameNo;
      satMgr->pop(key);
      param.clearVar<std::shared_ptr<SatMgr> >(SFP_VAR::SAT_MANAGER);
    }
  }

  TRACE_FUNC_EXIT();
  return ret;
}

ME0Mgr::ME0Mgr() {
  TRACE_FUNC_ENTER();
  TRACE_FUNC_EXIT();
}

ME0Mgr::~ME0Mgr() {
  TRACE_FUNC_ENTER();
  uninit();
  TRACE_FUNC_EXIT();
}

MVOID ME0Mgr::init(const std::vector<MUINT32>& /*sensorIDs*/) {
  TRACE_FUNC_ENTER();
  // std::lock_guard<std::mutex> _lock(mMutex);
  TRACE_FUNC_EXIT();
}

MVOID ME0Mgr::uninit() {
  TRACE_FUNC_ENTER();
  // std::lock_guard<std::mutex> _lock(mMutex);
  TRACE_FUNC_EXIT();
}

ME0Mgr::Cache ME0Mgr::updateME0(const ILog& log,
                                const P2Util::SensorIn::Img& me0,
                                const P2Util::SensorIn::Img& extMe0,
                                MUINT32 sensorID) {
  TRACE_S_FUNC_ENTER(log);
  std::lock_guard<std::mutex> _lock(mMutex);
  Cache holder;
  holder = mHolder[sensorID];
  mHolder[sensorID] = Cache(me0, extMe0);
  TRACE_S_FUNC_EXIT(log);
  return holder;
}

MVOID ME0Mgr::releaseME0(const ILog& log, ME0Mgr::Policy /*policy*/) {
  TRACE_S_FUNC_ENTER(log);
  std::lock_guard<std::mutex> _lock(mMutex);
  for (auto& holder : mHolder) {
    holder.second.mPrev.clear();
    holder.second.mExtPrev.clear();
  }
  TRACE_S_FUNC_EXIT(log);
}

MVOID ME0Mgr::releasebySensorID(const MUINT32 sensorID) {
  std::lock_guard<std::mutex> _lock(mMutex);
  if (mHolder.find(sensorID) != mHolder.end()) {
    MY_LOGW("ME0Mgr release sensor(%d) cache!", sensorID);
    auto& cache = mHolder[sensorID];
    cache.mPrev.clear();
    cache.mExtPrev.clear();
  }
}

MVOID ME0Mgr::releaseUnusedME0Cache(const ILog& log,
                                    const std::set<MUINT32 /*sID*/>& curr) {
  TRACE_S_FUNC_ENTER(log);
  std::lock_guard<std::mutex> _lock(mMutex);

  for (auto it = mHolder.begin(), end = mHolder.end(); it != end; ++it) {
    if (curr.count(it->first) == 0) {
      MY_S_LOGD(log, "ME0Mgr: sID(%d): prev me0 ext released", it->first);
      it->second = ME0Mgr::Cache();
    }
  }
  TRACE_S_FUNC_EXIT(log);
}

ME0Mgr::Cache::Cache() {
  TRACE_FUNC_ENTER();
  TRACE_FUNC_EXIT();
}

ME0Mgr::Cache::Cache(const P2Util::SensorIn::Img& me0,
                     const P2Util::SensorIn::Img& extMe0)
  : mPrev(me0)
  , mExtPrev(extMe0) {
  TRACE_FUNC_ENTER();
  TRACE_FUNC_EXIT();
}

}  // namespace P2
