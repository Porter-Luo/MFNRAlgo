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
#include "P2_StreamingProcessor.h"
#include "P2_Util.h"
#include <include/mtkcam-core/feature/utils/p2/P2DrawIDMgr.h>

#include <algorithm>
#include <memory>
#include <map>
#include <string>
#include <set>
#include <list>
#include <utility>
#include <unordered_map>
#include <vector>

#include "mtkcam-interfaces/utils/std/ULog.h"
#include "mtkcam-core/feature/pputil/AutoLog.h"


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
using NSCam::Feature::P2Util::P2DrawIDMgr;


namespace P2 {

#include "P2_DebugControl.h"
#define P2_CLASS_TAG StreamingData
#define P2_TRACE TRACE_STREAMING_DATA
#include "P2_LogHeader.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_P2_STR_PROC);

static void p2sDataPrint(const char* str) {
  MY_LOGD("%s", str);
}

static void (*sPrinter)(const char*) = p2sDataPrint;

const char* toStr(const char* str) {
  return str ? str : "";
}

const char* toStr(StreamingProcessor::GroupID gid) {
  switch (gid) {
    case StreamingProcessor::GroupID_A:   return "GID_A";
    case StreamingProcessor::GroupID_B:   return "GID_B";
    default:                              return "unknown";
  }
}

template <typename Log>
void StreamingProcessor::MainIn::print(Log& log, const char* prefix) const {
  log.print("%s", toStr(prefix));
  log.print("s(%d)(%dx%d),F0(%s), F1(%s), ME0(%s), "
            "extF0(%s), extF1(%s), extME(%s)\n",
            mSensorID, mSensorSize.w, mSensorSize.h, mF0.getMirrorName(),
            mF1.getMirrorName(), mME0.getMirrorName(), mExtF0.getMirrorName(),
            mExtF1.getMirrorName(), mExtME0.getMirrorName());
}

template <typename Log>
void StreamingProcessor::GroupInCache::print(Log& log,
                                             const char* prefix) const {
  log.print("%s", toStr(prefix));
  log.print("\n previewF0(%s) GroupIn:\n", mirrorToName(mPreviewF0MirrorID));
  for (const auto& it : mGroupInMap) {
    log.print("%s:", toStr(it.first));
    it.second.print(log);
  }
  log.print("\nMap:\n");
  for (const auto& it : mSensorGroupMap) {
    log.print("s(%d)->%s\n", it.first, toStr(it.second));
  }
  for (const auto& it : mGroupSensorMap) {
    log.print("%s->s(%d)\n", toStr(it.first), it.second);
  }
}

template <typename Log>
void StreamingProcessor::GroupOutCache::print(Log& log,
                                             const char* prefix) const {
  log.print("%s", toStr(prefix));
  for (const auto& it : mGroupOutMap) {
    log.print("%s: ", toStr(it.first));
    for (const auto& img : it.second) {
      MSize s = img.getSize();
      log.print("{%s,%dx%d}, ", img.getName(), s.w, s.h);
    }
    log.print("\n");
  }
}

template <typename Log>
void StreamingProcessor::QueueCache::print(Log& log,
                                           const char* prefix) const {
  for (const auto& it : mSensorQueueMap) {
    log.print("%s Sensor ID(%d):", toStr(prefix), it.first);
    log.print("%s F0s:", toStr(prefix));
    for (const auto& img : it.second.mF0s) {
      log.print("%s, ", img ? img->getHumanName() : "null");
    }
    log.print("\n F1s:");
    for (const auto& img : it.second.mF1s) {
      log.print("%s, ", img ? img->getHumanName() : "null");
    }
    log.print("\n MEs:");
    for (const auto& img : it.second.mME0s) {
      log.print("%s, ", img ? img->getHumanName() : "null");
    }
    log.print("\n PrvMEs:");
    for (const auto& img : it.second.mPrevMEs) {
      log.print("%s, ", img ? img->getHumanName() : "null");
    }
  }
  log.print("\n Outs:");
  for (const auto& img : mOuts) {
    log.print("%s, ", img.getName());
  }
  log.print("\n OutMetas:");
  for (const auto& meta : mOutMetas) {
    log.print("%s, ", meta ? P2Meta::getName(meta->getID()) : "null");
  }
}

/* ===============================================
 *  Request Pack ==================================
 *  ================================================
 */


MVOID StreamingProcessor::P2RequestPack::parseMainInput(
    const P2ConfigInfo& configInfo,
    const std::shared_ptr<P2Request>& req,
    MUINT32 sensorID,
    MainIn& out) {
  const GroupInID& idMap = configInfo.mGroupInIDs.at(sensorID);
  const std::shared_ptr<Cropper>& cropper = req->getCropper(sensorID);
  TRACE_S_FUNC(mLog, "sID=%d, cropper=%p mGroupInIDs.size=%zu", sensorID,
                cropper.get(), configInfo.mGroupInIDs.size());
  out.mSensorID = sensorID;
  out.mSensorSize = cropper->getSensorSize();
#ifdef MAIN_IN_PARSE
#undef MAIN_IN_PARSE
#endif
#define MAIN_IN_PARSE(img, id)                                           \
  out.img = out.img.valid()                                              \
                ? out.img                                                \
                : P2Util::SensorIn::Img(req->getImg(idMap.id, sensorID), \
                                        cropper->getP1Crop(idMap.id)); \
  TRACE_FUNC("out." #img " mcrop p(%f,%f) s(%f,%f)", \
    out.img.mClip.p.x, out.img.mClip.p.y, out.img.mClip.s.w, out.img.mClip.s.h);

  MAIN_IN_PARSE(mF0, mF0);
  MAIN_IN_PARSE(mF1, mF1);
  MAIN_IN_PARSE(mME0, mME0);
  MAIN_IN_PARSE(mExtF0, mExtF0);
  MAIN_IN_PARSE(mExtF1, mExtF1);
  MAIN_IN_PARSE(mExtME0, mExtME0);
#undef MAIN_IN_PARSE
}

MVOID StreamingProcessor::P2RequestPack::parseSensorInput(
    const std::shared_ptr<P2Request>& req,
    MUINT32 sensorID) {
  if (req->isValidImg(IN_FULL, sensorID)) {
    MY_S_LOGF(req->mLog,
              "P2S not allow IMGO in, CR Dispatch to Pipeline! sensor(%d)",
              sensorID);
  }
  P2Util::SensorIn& in = mSensorIns[sensorID];
  const std::shared_ptr<Cropper>& cropper = req->getCropper(sensorID);
  in.setSensorID(sensorID);
  in.mP2Pack = mP2Pack.getP2Pack(sensorID);
#ifdef SENSOR_IN_PARSE
#undef SENSOR_IN_PARSE
#endif
#define SENSOR_IN_PARSE(img, id)                                               \
    in.img = in.img.valid() ? in.img                                           \
                            : P2Util::SensorIn::Img(req->getImg(id, sensorID), \
                                                    cropper->getP1Crop(id));
  bool isMtkSat = req->mP2Pack.getConfigInfo().mUsageHint.mTP &
                  NSCam::NSPipelinePlugin::MTK_FEATURE_MTKSAT;
  bool isMtkEisInlineQ =
      req->mP2Pack.getConfigInfo().mUsageHint.mMCNRProp.mInLine &&
      req->mP2Pack.getConfigInfo().mUsageHint.mEisInfo.supportQ;

  auto FE_IN_RESIZED_1 = isMtkEisInlineQ ? IN_RESIZED_R3 : IN_RESIZED;
  auto FE_IN_RESIZED_2 = isMtkEisInlineQ ? IN_RESIZED_R4 : IN_RESIZED_R2;

  SENSOR_IN_PARSE(mYuv1, IN_RESIZED);
  SENSOR_IN_PARSE(mYuv2, IN_RESIZED_R2);
  SENSOR_IN_PARSE(mYuv3, IN_RESIZED_R3);
  SENSOR_IN_PARSE(mYuv4, IN_RESIZED_R4);
  SENSOR_IN_PARSE(mYuv5, IN_RESIZED_R5);
  SENSOR_IN_PARSE(mME0, IN_ME0);
  SENSOR_IN_PARSE(mExtME0, IN_EXT_ME0);
  SENSOR_IN_PARSE(mFE, isMtkSat ? FE_IN_RESIZED_1 : FE_IN_RESIZED_2);
  SENSOR_IN_PARSE(mSATRef, IN_SAT_REF);
  SENSOR_IN_PARSE(mDepth, IN_DEPTH);
  SENSOR_IN_PARSE(mAIStream, IN_AI_STREAM);
  SENSOR_IN_PARSE(mVainrRaw, IN_VAINRRAW);

#undef SENSOR_IN_PARSE

  in.mP1Stt = in.mP1Stt.valid() ? in.mP1Stt
                                : P2Util::SensorIn::Img(
                                    req->getImg(IN_P1STT, sensorID), MRectF());

  in.mAppIn = in.mAppIn ? in.mAppIn : req->getMeta(IN_APP, sensorID);
  in.mHalIn = in.mHalIn ? in.mHalIn : req->getMeta(IN_P1_HAL, sensorID);
  in.mEarlyHalIn = in.mEarlyHalIn ? in.mEarlyHalIn
                                  : req->getMeta(IN_P1_EARLY_HAL, sensorID);
  // let user can use halInMeta normally
  if (!in.mEarlyHalIn) in.mEarlyHalIn = in.mHalIn;
  in.mP1AppIn = in.mP1AppIn ? in.mP1AppIn : req->getMeta(IN_P1_APP, sensorID);
  in.mAppPhyIn =
      in.mAppPhyIn ? in.mAppPhyIn : req->getMeta(IN_APP_PHY, sensorID);
}

MVOID StreamingProcessor::P2RequestPack::parseOutput(
    const std::shared_ptr<P2Request>& req,
    std::list<P2Util::P2SOutImg>& outs) {
  MUINT32 sID = req->getSensorID();
  for (const auto& img : req->mImgOutArray) {
    outs.emplace_back(sID, img);
  }
  if (req->mImg[OUT_FD] != NULL) {
    P2Util::P2SOutImg img(sID, req->mImg[OUT_FD]);
    img.setIsFD(MTRUE);
    outs.push_back(img);
  }
  if (req->mImg[OUT_FULL] != NULL) {
    P2Util::P2SOutImg img(sID, req->mImg[OUT_FULL]);
    img.setIsFullOut(MTRUE);
    outs.push_back(img);
  }
  if (req->mImg[OUT_APP_DEPTH] != NULL) {
    P2Util::P2SOutImg img(sID, req->mImg[OUT_APP_DEPTH]);
    img.setIsAppDepth(MTRUE);
    outs.push_back(img);
  }

  if (req->isValidMeta(OUT_APP)) {
    mOutMetas[OUT_APP] = req->getMeta(OUT_APP);
    if (mCopyOutMeta) mCopyAppOutMeta = mOutMetas[OUT_APP]->getSharedMeta();
  }
  if (req->isValidMeta(OUT_HAL)) {
    mOutMetas[OUT_HAL] = req->getMeta(OUT_HAL);
    if (mCopyOutMeta) mCopyHalOutMeta = mOutMetas[OUT_HAL]->getSharedMeta();
  }
  for (MUINT32 sID : req->getValidInSensors()) {
    std::shared_ptr<P2Meta> outPhy = req->getMeta(OUT_APP_PHY, sID);
    if (outPhy)
      mOutPhyMeta[sID] = outPhy;
  }
}

MVOID StreamingProcessor::P2RequestPack::decideGroupInCache(
    const std::map<MUINT32, MainIn>& mainIns,
    MUINT32 masterID,
    const std::map<MUINT32, GroupID>& lastGroupMap,
    MBOOL hasRecord) {
  for (const auto& it : mainIns) {
    mInCache.mSensorIDs.insert(it.first);
  }
  if (mGroupInMode == eGroupOne) {
    mInCache.mSensorGroupMap[masterID] = GroupID_A;
    mInCache.mGroupSensorMap[GroupID_A] = masterID;
    mInCache.mGroupInMap[GroupID_A] = mainIns.at(masterID);
    mInCache.mSensorIDs.insert(masterID);
    mInCache.mPreviewF0MirrorID =
                  mInCache.mGroupInMap[GroupID_A].mF0.getMirrorID();
  } else if (mGroupInMode == eGroupDiv) {
    mInCache.mSensorGroupMap[masterID] = GroupID_A;
    mInCache.mGroupSensorMap[GroupID_A] = masterID;
    mInCache.mSensorIDs.insert(masterID);
    const MainIn& in = mainIns.at(masterID);
    MainIn groupA = in;
    groupA.mExtF0 = groupA.mExtF1 = groupA.mExtME0 = P2Util::SensorIn::Img();
    mInCache.mGroupInMap[GroupID_A] = groupA;
    mInCache.mPreviewF0MirrorID = groupA.mF0.getMirrorID();
    if (hasRecord) {
      mInCache.mGroupSensorMap[GroupID_B] = masterID;
      MainIn groupB;
      groupB.mSensorID = masterID;
      groupB.mSensorSize = in.mSensorSize;
      groupB.mF0 = in.mExtF0.valid() ? in.mExtF0 : in.mF0;
      groupB.mF1 = in.mExtF1.valid() ? in.mExtF1 : in.mF1;
      groupB.mME0 = in.mExtF0.valid() ? in.mExtME0 : in.mME0;
      mInCache.mGroupInMap[GroupID_B] = groupB;
    }
  } else if (mGroupInMode == eGroupSensor) {
    // No use masterID to judge anything
    std::set<GroupID> occupiedGids;
    std::set<MUINT32> unAssignSensors;
    for (const auto& it : mainIns) {
      MUINT32 curSensor = it.first;
      mInCache.mSensorIDs.insert(curSensor);
      if (lastGroupMap.count(curSensor)) {
        GroupID gid = lastGroupMap.at(curSensor);
        mInCache.mSensorGroupMap[curSensor] = gid;
        mInCache.mGroupSensorMap[gid] = curSensor;
        mInCache.mGroupInMap[gid] = it.second;
        if (it.second.mF0.valid()) {
          mInCache.mPreviewF0MirrorID = it.second.mF0.getMirrorID();
        }
        occupiedGids.insert(gid);
      } else {
        unAssignSensors.insert(curSensor);
      }
    }

    MY_LOGF_IF(
        ((unAssignSensors.size() && occupiedGids.size() >= 3) ||
         unAssignSensors.size() > 3),
        "assign sensor group in error!, occuSize(%zu), unAssignSensor(%zu)",
        occupiedGids.size(), unAssignSensors.size());

    bool hasPrevious = (occupiedGids.size() != 0);
    for (MUINT32 sID : unAssignSensors) {
      GroupID gid;
      if (hasPrevious) {
        gid = occupiedGids.count(GroupID_A) == 0 ? GroupID_A :
              occupiedGids.count(GroupID_B) == 0 ? GroupID_B : GroupID_C;
      } else {
        gid = (sID == masterID) ? GroupID_A :
              occupiedGids.count(GroupID_B) == 0 ? GroupID_B : GroupID_C;
      }
      const auto& mainIn = mainIns.at(sID);
      mInCache.mSensorGroupMap[sID] = gid;
      mInCache.mGroupSensorMap[gid] = sID;
      mInCache.mGroupInMap[gid] = mainIn;
      if (mainIn.mF0.valid()) {
        mInCache.mPreviewF0MirrorID = mainIn.mF0.getMirrorID();
      }
      occupiedGids.insert(gid);
    }
  } else {
    MY_LOGF("Not support GroupIn Mode (%d)", mGroupInMode);
  }
}

MVOID StreamingProcessor::P2RequestPack::decideGroupOutCache(
    ID_IMG previewSrcMirrorID,
    const std::list<P2Util::P2SOutImg>& outs) {
  if (previewSrcMirrorID == NO_IMG) {
    dump();
    MY_LOGW("Can not find Preview src mirror id!");
  }
  if (mGroupOutMode == eGroupOne) {
    mOutCache.mGroupOutMap[GroupID_A] = outs;
  } else if (mGroupOutMode == eGroupDiv) {
    for (const P2Util::P2SOutImg& out : outs) {
      GroupID gid =
         (out.mImg->getSrcMirrorID() == previewSrcMirrorID && !out.isRecord())
              ? GroupID_A : GroupID_B;
      mOutCache.mGroupOutMap[gid].push_back(out);
      TRACE_FUNC("div groupOutMap[%d] = out.sid %d(%d,%d) %s",
                gid,
                out.getSensorID(),
                out.getSize().w, out.getSize().h,
                out.getName());
    }
  } else if (mGroupOutMode == eGroupSensor) {
    for (const P2Util::P2SOutImg& out : outs) {
      if (mInCache.mSensorGroupMap.count(out.getSensorID())) {
        GroupID gid = mInCache.mSensorGroupMap.at(out.getSensorID());
        mOutCache.mGroupOutMap[gid].push_back(out);
        TRACE_FUNC("sensor groupOutMap[%d] = out.sid %d(%d,%d) %s",
                gid,
                out.getSensorID(),
                out.getSize().w, out.getSize().h,
                out.getName());
      }
    }
  } else {
    MY_LOGF("Not support GroupOut Mode (%d)", mGroupOutMode);
  }
}

MVOID StreamingProcessor::P2RequestPack::prepareQueueCache(MBOOL isP1Q,
                                                         MBOOL isPTPIQ) {
  // out
  if (mGroupOutMode == eGroupDiv && mOutCache.mGroupOutMap.count(GroupID_B)) {
    TRACE_FUNC("mQueueCache.mOuts set GroupID_B");
    mQueueCache.mOuts = mOutCache.mGroupOutMap.at(GroupID_B);
  } else {
    for (const auto& it : mOutCache.mGroupOutMap) {
      for (const P2Util::P2SOutImg& out : it.second) {
        if (out.mImg != NULL && (out.isRecord() || out.isVss())) {
          TRACE_FUNC("mQueueCache push out.sid %d(%d,%d) %s (%p)",
            out.getSensorID(),
            out.getSize().w, out.getSize().h,
            out.getName(),
            out.mImg->getIImageBufferPtr());
          mQueueCache.mOuts.push_back(out);
        }
      }
    }
  }
  bool vssQ = isP1Q || isPTPIQ;
  for (const P2Util::P2SOutImg& out : mQueueCache.mOuts) {
    if (out.isVss() && vssQ && mOutMetas.count(OUT_HAL)) {
      mQueueCache.mOutMetas.push_back(mOutMetas.at(OUT_HAL));
      TRACE_FUNC("mQueueCache.mOutMeta insert OUT_HAL");
      break;
    }
  }

  // Note: Inline always no need to queue P1 PrevME
  //       because it is generated by MCNR
  // in
  // only do PTPI queue when record
  MBOOL hasRecord = MFALSE;
  for (const auto& it : mOutCache.mGroupOutMap) {
    for (const P2Util::P2SOutImg& out : it.second) {
      if (out.isRecord()) {
        hasRecord = MTRUE;
        break;
      }
    }
  }
  if (isP1Q) {
    if (mGroupInMode == eGroupDiv) {
      if (mInCache.mGroupInMap.count(GroupID_B)) {
        const auto& mainIn = mInCache.mGroupInMap.at(GroupID_B);
        auto sensorId = mInCache.mGroupSensorMap.at(GroupID_B);
        QueueCache::SensorQueue& queue = mQueueCache.mSensorQueueMap[sensorId];
        queue.mF0s.push_back(mainIn.mF0.mBuf);
        queue.mF1s.push_back(mainIn.mF1.mBuf);
        if (mainIn.mME0.valid()) {
          queue.mME0s.push_back(mainIn.mME0.mBuf);
          MY_LOGF_IF(mSensorIns.count(mainIn.mSensorID) == 0,
                  "Div groupB sensor(%d) is unavailable in mSensorIns",
                   mainIn.mSensorID);
          const auto& sIn = mSensorIns.at(mainIn.mSensorID);
        }
        TRACE_FUNC("Sensor(%d): mF0s(%zu) mF1s(%zu) mME0s(%zu) mPrevMEs(%zu)",
                 sensorId, queue.mF0s.size(), queue.mF1s.size(),
                 queue.mME0s.size(), queue.mPrevMEs.size());
      }
    } else {
      MY_LOGF("unsupport GroupIn Mode(%d) in inLine!", mGroupInMode);
    }
  } else if (isPTPIQ && hasRecord) {
    // push all sensor due to TPI may queue any image source
    TRACE_FUNC("pretpi push all input sensor to mQueueCache");
#pragma push_macro("PUSH")
#define PUSH(buf, list, str)  \
      if (buf.valid()) {    \
        queue.list.push_back(buf.mBuf); \
        TRACE_FUNC("pretpi mQueueCache " str "(%p)",      \
                  buf.mBuf.get());  \
      }

    for (const auto& it : mInCache.mGroupInMap) {  // push all sensor
      auto sensorId = mInCache.mGroupSensorMap.at(it.first);
      QueueCache::SensorQueue& queue = mQueueCache.mSensorQueueMap[sensorId];
      if (it.second.mExtF0.valid()) {
        PUSH(it.second.mExtF0, mF0s, "mExtF0");
        PUSH(it.second.mExtF1, mF1s, "mExtF1");
        PUSH(it.second.mExtME0, mME0s, "mExtME0");
      } else {
        PUSH(it.second.mF0, mF0s, "mF0");
        PUSH(it.second.mF1, mF1s, "mF1");
        PUSH(it.second.mME0, mME0s, "mME0");
      }

      TRACE_FUNC("Sensor(%d): mF0s(%zu) mF1s(%zu) mME0s(%zu) mPrevMEs(%zu)",
                 sensorId, queue.mF0s.size(), queue.mF1s.size(),
                 queue.mME0s.size(), queue.mPrevMEs.size());
    }
#pragma pop_macro("PUSH")
  }

  TRACE_FUNC("mQueueCache: mSensorQueueMap(%zu) mOuts(%zu)",
    mQueueCache.mSensorQueueMap.size(), mQueueCache.mOuts.size());
}

StreamingProcessor::P2RequestPack::P2RequestPack(
    const P2ConfigInfo& configInfo,
    const std::list<std::shared_ptr<P2Request>>& requests,
    SFPGroupMode groupInMode,
    SFPGroupMode groupOutMode,
    const std::map<MUINT32, GroupID>& lastGroupMap,
    MBOOL copyOutMeta)
    : mAnyRequest(requests.size() ? requests.front() : nullptr),
      mLog(mAnyRequest ? mAnyRequest->mLog : ILog()),
      mFPP(std::make_shared<FeaturePipeParam>()),
      mP2Pack(mAnyRequest ? mAnyRequest->mP2Pack : P2Pack()),
      mMasterID(mP2Pack.getFrameData().mMasterSensorID),
      mGroupInMode(groupInMode),
      mGroupOutMode(groupOutMode),
      mRequests(requests),
      mCopyOutMeta(copyOutMeta) {
  std::map<MUINT32, MainIn> curMainIns;
  std::list<P2Util::P2SOutImg> outs;
  for (const auto& req : requests) {
    for (MUINT32 sID : req->getValidInSensors()) {
      parseMainInput(configInfo, req, sID, curMainIns[sID]);
      parseSensorInput(req, sID);
    }
    parseOutput(req, outs);
  }
  MBOOL hasRecord = MFALSE;
  for (const auto& it : outs) {
    if (it.isRecord()) {
      hasRecord = MTRUE;
      break;
    }
  }
  // Group In Sensor, master may change in SFP so MasterID can be fake.
  MBOOL validReq = (mGroupInMode == eGroupSensor)
           || (mMasterID != INVALID_SENSOR_ID && mSensorIns.count(mMasterID));
  if (mAnyRequest && validReq) {
    mIsValid = MTRUE;
    decideGroupInCache(curMainIns, mMasterID, lastGroupMap, hasRecord);
    decideGroupOutCache(mInCache.mPreviewF0MirrorID, outs);
  } else {
    MY_S_LOGE(mLog,
              "ReqPack invalid! requests size(%zu), master(%d), "
              "sensorIn.count(master)=%zu, hasRec(%d)",
              mRequests.size(), mMasterID, mSensorIns.count(mMasterID),
              hasRecord);
  }
}

StreamingProcessor::P2RequestPack::~P2RequestPack() {
  TRACE_S_FUNC(mLog, "cpy out app(%d)/hal(%d)",
    mCopyAppOutMeta ? mCopyAppOutMeta->count() : -1,
    mCopyHalOutMeta ? mCopyHalOutMeta->count() : -1);
}

MVOID StreamingProcessor::P2RequestPack::updateBufferResult(MBOOL result) {
  MY_S_LOGW_IF(!result, mLog, "Buffer update ERROR!");
  for (auto& it : mOutCache.mGroupOutMap) {
    for (auto& out : it.second) {
      if (out.mImg != NULL) {
        out.mImg->updateResult(result);
      }
    }
  }

  for (auto& it : mQueueCache.mOuts) {
      if (it.mImg != NULL) {
        it.mImg->updateResult(result);
    }
  }
}

MVOID StreamingProcessor::P2RequestPack::updateMetaResult(MBOOL result) {
  MY_S_LOGW_IF(!result, mLog, "Meta update ERROR!");
  for (auto& it : mOutMetas) {
    if (it.second) {
      it.second->updateResult(result);
    }
  }
  for (auto& it : mOutPhyMeta) {
    if (it.second) {
      it.second->updateResult(result);
    }
  }
}

MVOID StreamingProcessor::P2RequestPack::dropRecord() {
  for (auto& it : mOutCache.mGroupOutMap) {
    for (auto& out : it.second) {
      if (out.mImg != NULL && out.mImg->isRecord()) {
        out.mImg->updateResult(MFALSE);
      }
    }
  }
  for (auto& out : mQueueCache.mOuts) {
    if (out.mImg != NULL && out.mImg->isRecord()) {
      out.mImg->updateResult(MFALSE);
    }
  }
}

MVOID StreamingProcessor::P2RequestPack::updateVRTimestamp(MUINT32 run) {
  for (auto& it : mOutCache.mGroupOutMap) {
    for (P2Util::P2SOutImg& out : it.second) {
      if (out.mImg != NULL && out.mImg->isRecord()) {
        out.mImg->updateVRTimestamp(run);
      }
    }
  }
}

MVOID StreamingProcessor::P2RequestPack::updateP2DebugData() {
  if (mAnyRequest && mAnyRequest->mP2Debug
        && mAnyRequest->mP2Debug->mDrawDataMap.empty()) {
    MUINT32 mwFrameNo = mP2Pack.getFrameData().mMWFrameNo;
    for (const auto& it : mSensorIns) {
      const P2Util::SensorIn& sIn = it.second;
      DrawIDData& data = mAnyRequest->mP2Debug->mDrawDataMap[it.first];
      IMetadata* halIn = sIn.mHalIn ? sIn.mHalIn->getIMetadataPtr() : NULL;
      IMetadata* p1App = sIn.mP1AppIn ? sIn.mP1AppIn->getIMetadataPtr() : NULL;
      P2DrawIDMgr::fill(data, mwFrameNo, halIn, p1App);
    }
  }
}

MBOOL StreamingProcessor::P2RequestPack::isValid() const {
  return mIsValid;
}

MVOID StreamingProcessor::P2RequestPack::earlyRelease(
    MUINT32 mask,
    const std::set<MUINT32>& sensorIDs,
    const std::set<MUINT32>& releaseQueueSIDs) {
  for (MUINT32 sID : sensorIDs) {
    P2Util::SensorIn& in = mSensorIns.at(sID);
    if (mask & (RELEASE_ALL_IMG | RELEASE_UN_QUEUE_IMG)) {
      TRACE_FUNC("RELEASE_ALL_IMG | RELEASE_UN_QUEUE_IMG sID(%d)",
                sID);
      in.releaseAllImg();
    }
    if (mask & RELEASE_ME) {
      TRACE_FUNC("RELEASE_ME");
      in.mME0.clear();
      in.mPreME0.clear();
      in.mExtME0.clear();
      in.mPreExtME0.clear();
    }
  }

  if (mask & (RELEASE_ALL_IMG | RELEASE_UN_QUEUE_IMG)) {
    TRACE_FUNC("RELEASE_ALL_IMG | RELEASE_UN_QUEUE_IMG");
    mInCache.clear();
    mOutCache.clear();
  }

  if (mask & RELEASE_UN_SELECT_IMG) {
    for (MUINT32 releaseQueueSID : releaseQueueSIDs) {
      TRACE_FUNC("RELEASE_UN_SELECT_IMG, releaseQueueSID(%d)", releaseQueueSID);
      if (mQueueCache.mSensorQueueMap.count(releaseQueueSID)) {
        mQueueCache.mSensorQueueMap[releaseQueueSID].clear();
      }
    }
  }

  if ((mask & RELEASE_ALL_IMG)) {
    TRACE_FUNC("RELEASE_ALL_IMG");
    mQueueCache.clear();
  }

  if ((mask & RELEASE_QUEUE_VSS_IMG)) {
    TRACE_FUNC("RELEASE_QUEUE_VSS_IMG");
    for (auto it = mQueueCache.mOuts.begin(); it != mQueueCache.mOuts.end();) {
      if ((*it).isVss()) it = mQueueCache.mOuts.erase(it);
      else  ++it;
    }
  }

  if ((mask & RELEASE_OUT_META)) {
    TRACE_FUNC("RELEASE_OUT_META");
    mOutMetas.clear();
  }

  if ((mask & RELEASE_ALL_META)) {
    TRACE_FUNC("RELEASE_ALL_META");
    mOutMetas.clear();
    mOutPhyMeta.clear();
    for (auto& it : mSensorIns) {
      it.second.releaseAllMeta();
    }
  }
}

MUINT32 StreamingProcessor::P2RequestPack::getNumDisplay() const {
  MUINT32 num = 0;
  for (const auto& it : mOutCache.mGroupOutMap) {
    for (const P2Util::P2SOutImg& out : it.second) {
      if (out.mImg != NULL && out.isDisplay()) {
        num = out.mImg->getIImageBufferPtrsCount();
        break;
      }
    }
  }
  return num;
}

MUINT32 StreamingProcessor::P2RequestPack::getNumRecord() const {
  MUINT32 num = 0;
  for (const auto& it : mOutCache.mGroupOutMap) {
    for (const P2Util::P2SOutImg& out : it.second) {
      if (out.mImg != NULL && out.isRecord()) {
        num = out.mImg->getIImageBufferPtrsCount();
        break;
      }
    }
  }
  return num;
}

StreamingProcessor::GenOut StreamingProcessor::P2RequestPack::getGeneralOut()
    const {
  GenOut genOut;
  for (const auto& it : mOutCache.mGroupOutMap) {
    for (const P2Util::P2SOutImg& out : it.second) {
      if (out.mImg != NULL && out.isRecord()) {
        genOut.mRecord = out.mImg;
      } else if (out.mImg != NULL && out.isDisplay()) {
        genOut.mDisplay = out.mImg;
      }
    }
  }
  return genOut;
}

MBOOL StreamingProcessor::P2RequestPack::hasIn(GroupID gid) const {
  return mInCache.mGroupInMap.count(gid);
}
MBOOL StreamingProcessor::P2RequestPack::hasOut(GroupID gid) const {
  return mOutCache.mGroupOutMap.count(gid);
}

IMetadata* StreamingProcessor::P2RequestPack::getOutMetaPtr(ID_META id) const {
  std::shared_ptr<P2Meta> meta =
      mOutMetas.count(id) ? mOutMetas.at(id) : nullptr;
  return meta ? meta->getIMetadataPtr() : nullptr;
}

IMetadata* StreamingProcessor::P2RequestPack::getPhyOutMetaPtr(
    MUINT32 sensorID) const {
  std::shared_ptr<P2Meta> meta =
      mOutPhyMeta.count(sensorID) ? mOutPhyMeta.at(sensorID) : nullptr;
  return meta ? meta->getIMetadataPtr() : nullptr;
}

MVOID StreamingProcessor::P2RequestPack::dump(const char* prefix) const {
  NSCam::PPUtil::AutoLog printer(sPrinter, mLog.getLogStr());
  printer.print("ReqPack: %s master(%d), cpyOutMeta(%d), p2Dbg(%p)",
                prefix ? prefix : "", mMasterID, mCopyOutMeta,
                mAnyRequest ? mAnyRequest->mP2Debug.get() : NULL);
  mInCache.print(printer,    "\nInCache: ");
  mOutCache.print(printer,   "\nOutCache: ");
  mQueueCache.print(printer, "\nQueueCache: ");
  printer.print("\nSensorIn: ");
  for (const auto& it : mSensorIns) {
    printer.print("s(%d)", it.first);
  }
}

}  // namespace P2
