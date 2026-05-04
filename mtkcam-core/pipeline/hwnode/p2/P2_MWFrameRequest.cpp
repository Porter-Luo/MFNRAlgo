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

#include "pipeline/hwnode/p2/P2_MWFrameRequest.h"
#include <include/mtkcam-core/feature/utils/p2/P2DrawIDMgr.h>

#include <algorithm>
#include <list>
#include <memory>
#include <set>
#include <vector>
#include <unordered_map>
#include <utility>
#include <map>

#include "pipeline/hwnode/MyUtils.h"
#include "mtkcam-interfaces/thirdparty/mtk/mtk_streaming_feature_type.h"

#include "P2_DebugControl.h"
#define P2_CLASS_TAG MWFrameRequest
#define P2_TRACE TRACE_MW_FRAME_REQUEST
#include "P2_LogHeader.h"

using NSCam::Feature::P2Util::P2DrawIDMgr;

CAM_ULOG_DECLARE_MODULE_ID(MOD_P2_PROC_COMMON);

namespace P2 {

MWFrameRequest::MWFrameRequest(const ILog& log,
                               const P2Pack& pack,
                               const std::shared_ptr<P2DataObj>& p2Data,
                               const std::shared_ptr<MWInfo>& mwInfo,
                               const std::shared_ptr<MWFrame>& frame,
                               const std::shared_ptr<P2InIDMap>& p2IdMap,
                               MBOOL debugEnable,
                               double fps,
                               MUINT32 duration)
    : P2FrameRequest(log, pack, p2IdMap),
      mP2Data(p2Data),
      mMWInfo(mwInfo),
      mMWFrame(frame),
      mHalInID(mwInfo->useEarlyHalIn() ? IN_P1_EARLY_HAL : IN_P1_HAL),
      mExtracted(MFALSE),
      mImgStreamCount(0),
      mFPS(fps),
      mDuration(duration),
      mDebugEnable(debugEnable) {
  TRACE_S_FUNC_ENTER(mLog);
  if (mMWFrame != NULL) {
    bool print = NSCam::Utils::ULog::isULogDetailsEnabled(
                            NSCam::Utils::ULog::DETAILS_DECISION_KEY);
    initP2FrameData();
    if (debugEnable || mMWInfo->isCapture()) {
      mP2Debug = std::make_shared<P2DebugData>();
    }
    IPipelineFrame::IOMaps ioMap;
    if (mMWFrame->getInfoIOMapSet(ioMap)) {
      if (print) printIOMap(ioMap);
      if (mLog.getLogLevel() >= 1) {
        auto s = mMWFrame->getStreamInfoSets();
        if (s != nullptr)
          mMWFrame->print(mLog, ioMap, *s);
      }
      P2_CAM_TRACE_BEGIN(TRACE_ADVANCED, "createP2MetaMap");
      mMetaMap = createP2MetaMap(ioMap.meta);
      P2_CAM_TRACE_END(TRACE_ADVANCED);
      updateP2InIDMap();
      P2_CAM_TRACE_BEGIN(TRACE_ADVANCED,
                         "updateP2FrameData_updateP2SensorData");
      MUINT32 masterId = decideMasterID();
      if (masterId == INVALID_SENSOR_ID) {
        masterId = mP2Pack.getConfigInfo().mMainSensorID;
      }
      updateP2FrameData(masterId);
      updateP2SensorData();
      updateP2PackMaster(masterId);
      P2_CAM_TRACE_END(TRACE_ADVANCED);
    }
  }
  TRACE_S_FUNC_EXIT(mLog);
}

MWFrameRequest::~MWFrameRequest() {
  TRACE_S_FUNC_ENTER(mLog);
  TRACE_S_FUNC_EXIT(mLog);
}

MVOID MWFrameRequest::beginBatchRelease() {
  TRACE_S_FUNC_ENTER(mLog);
  if (mMWFrame != NULL) {
    mMWFrame->beginBatchRelease();
  }
  TRACE_S_FUNC_EXIT(mLog);
}

MVOID MWFrameRequest::endBatchRelease() {
  TRACE_S_FUNC_ENTER(mLog);
  if (mMWFrame != NULL) {
    mMWFrame->endBatchRelease();
  }
  TRACE_S_FUNC_EXIT(mLog);
}

MVOID MWFrameRequest::earlyDispatch() {
  TRACE_S_FUNC_ENTER(mLog);
  if (mMWFrame != NULL) {
    mMWFrame->earlyDispatch();
  }
  TRACE_S_FUNC_EXIT(mLog);
}

MVOID MWFrameRequest::notifyNextCapture(int requestCnt, MBOOL bSkipCheck) {
  TRACE_S_FUNC_ENTER(mLog);
  if (mMWFrame != NULL) {
    mMWFrame->notifyNextCapture(requestCnt, bSkipCheck);
  }
  TRACE_S_FUNC_EXIT(mLog);
}

MVOID MWFrameRequest::metaResultAvailable(IMetadata* partialMeta) {
  TRACE_S_FUNC_ENTER(mLog);
  if (mMWFrame != NULL) {
    mMWFrame->metaResultAvailable(partialMeta);
  }
  TRACE_S_FUNC_EXIT(mLog);
}

std::vector<std::shared_ptr<P2Request>> MWFrameRequest::extractP2Requests() {
  TRACE_S_FUNC_ENTER(mLog);
  std::vector<std::shared_ptr<P2Request>> requests;
  if (mExtracted) {
    MY_S_LOGE(mLog, "Requests already extracted, should only extracted once");
  } else {
    mExtracted = MTRUE;
    IPipelineFrame::IOMaps ioMap;
    if (mMWFrame->getInfoIOMapSet(ioMap)) {
      requests = createRequests(ioMap);
    }
  }
  TRACE_S_FUNC_EXIT(mLog);
  return requests;
}

MBOOL MWFrameRequest::addP2Img(P2ImgMap& imgMap,
                               const StreamId_T& streamID,
                               IO_DIR dir) {
  TRACE_S_FUNC_ENTER(mLog);
  MBOOL ret = MFALSE;
  if (mStreamSet.count(streamID) == 0) {
    mStreamSet.insert(streamID);
    MBOOL imgCreate = MFALSE;
    P2_CAM_TRACE_FMT_BEGIN(TRACE_ADVANCED, "MWImg %s_0x%" PRIx64 " ",
                           ImgType2Name(mMWInfo->getImgType(streamID)),
                           streamID);
    for (const std::shared_ptr<P2Img>& holder :
         createP2Imgs(mLog, mP2Debug, mP2Pack, mMWInfo, mMWFrame,
                             mInIDMap, streamID, dir,
                             mImgStreamCount++, mNeedImageSWRW)) {
      if (holder == NULL) {
        MY_S_LOGW(mLog, "OOM: cannot create MWImg");
      } else if (!holder->isValid()) {
        MY_S_LOGW(mLog, "MWImg invalid. id(%d), Ignore this img.",
                  holder->getID());
      } else {
        imgCreate = MTRUE;
        if (dir & IO_DIR_OUT) {
          mImgOutMap[streamID] = holder;
        }
        imgMap[holder->getID()] = holder;
        ret = MTRUE;
      }
    }
    P2_CAM_TRACE_END(TRACE_ADVANCED);
    if (!imgCreate) {
      std::list<ID_IMG> imgs = mMWInfo->toImgIDs(streamID, dir);
      mDropImgSet.insert(imgs.begin(), imgs.end());
      mDropDirMask |= dir;
    }
  }
  TRACE_S_FUNC_EXIT(mLog);
  return ret;
}

MWFrameRequest::P2ImgMap MWFrameRequest::createP2ImgMap(
    const std::vector<IOMap>& imgSet) {
  TRACE_S_FUNC_ENTER(mLog);
  P2ImgMap holders;
  for (unsigned i = 0, n = imgSet.size(); i < n; ++i) {
    for (auto streamId : imgSet[i].in) {
      addP2Img(holders, streamId, IO_DIR_IN);
    }
    for (auto streamId : imgSet[i].out) {
      addP2Img(holders, streamId, IO_DIR_OUT);
    }
  }
  TRACE_S_FUNC_EXIT(mLog);
  return holders;
}

MBOOL MWFrameRequest::addP2Meta(P2MetaMap& metaMap,
                                const StreamId_T& sID,
                                ID_META id,
                                IO_DIR dir,
                                const META_INFO& info) {
  TRACE_S_FUNC_ENTER(mLog);
  MBOOL ret = MFALSE;
  auto it = metaMap.find(sID);
  if (it == metaMap.end()) {
    if (id != info.id) {
      MY_S_LOGW(mLog,
                "Invalid img info(0x%09" PRIx64 "/%d:%s) id=(%d)/info.id=(%d)",
                sID, id, info.name.c_str(), id, info.id);
    } else if (!(info.dir & dir)) {
      MY_S_LOGW(mLog,
                "Invalid meta info(0x%09" PRIx64
                "/%d:%s) dir=wanted(%d)/listed(%d)",
                sID, id, info.name.c_str(), dir, info.dir);
    } else if (info.flag & IO_FLAG_INVALID) {
      MY_S_LOGW(mLog,
                "Invalid meta info(0x%09" PRIx64
                "/%d:%s) Invalid IO_INFO: flag(%d)",
                sID, id, info.name.c_str(), info.flag);
    } else {
      // only input meta need to be acquire later.
      MBOOL needLater = !mMWInfo->isCapture() && (dir & IO_DIR_IN);
      P2_CAM_TRACE_BEGIN(TRACE_ADVANCED, "new MWMeta");
      std::shared_ptr<P2Meta> holder = nullptr;
      MBOOL forceNull = mMWInfo->dropMetaIDs.count(info.id);
      if (needLater) {
        holder = std::make_shared<MWCBMeta>(
                  mLog, mP2Debug, mP2Pack, mMWFrame, sID, dir, info, forceNull);
        TRACE_FUNC("NeedLater! Create MWCBMeta(%p), info(0x%09" PRIx64
                   "/%d:%s)", holder.get(), sID, id, info.name.c_str());
      } else {
        holder = std::make_shared<MWMeta>(
                  mLog, mP2Debug, mP2Pack, mMWFrame, sID, dir, info, forceNull);
      }
      P2_CAM_TRACE_END(TRACE_ADVANCED);
      if (holder == NULL) {
        MY_S_LOGW(mLog, "OOM: cannot create MWMeta");
      } else {
        metaMap[sID] = holder;
        ret = MTRUE;
      }
    }
  }
  TRACE_S_FUNC_EXIT(mLog);
  return ret;
}

MBOOL MWFrameRequest::addP2Meta(P2MetaMap& metaMap,
                                const StreamId_T& sID,
                                IO_DIR dir) {
  TRACE_S_FUNC_ENTER(mLog);
  MBOOL ret = MFALSE;
  ID_META id = mMWInfo->toMetaID(sID);
  const META_INFO& info = P2Meta::getMetaInfo(id);
  ret = addP2Meta(metaMap, sID, id, dir, info);
  TRACE_S_FUNC_EXIT(mLog);
  return ret;
}

MBOOL MWFrameRequest::addP2Meta(P2MetaMap& metaMap, ID_META id, IO_DIR dir) {
  TRACE_S_FUNC_ENTER(mLog);
  MBOOL ret = MFALSE;
  auto mwMetaInfo = mMWInfo->findMetaInfo(id);
  if (mwMetaInfo != NULL) {
    const META_INFO& info = P2Meta::getMetaInfo(id);
    ret = addP2Meta(metaMap, mwMetaInfo->getStreamId(), id, dir, info);
  }
  TRACE_S_FUNC_EXIT(mLog);
  return ret;
}

MBOOL MWFrameRequest::removeP2Meta(P2MetaMap& metaMap, ID_META id) {
  TRACE_S_FUNC_ENTER(mLog);
  MBOOL ret = MFALSE;
  auto mwMetaInfo = mMWInfo->findMetaInfo(id);
  if (mwMetaInfo != NULL) {
    StreamId_T sID = mwMetaInfo->getStreamId();
    auto it = metaMap.find(sID);
    if (it != metaMap.end()) {
      metaMap.erase(it);
      ret = MTRUE;
    }
  }
  TRACE_S_FUNC_EXIT(mLog);
  return ret;
}

MWFrameRequest::P2MetaMap MWFrameRequest::createP2MetaMap(
    const std::vector<IOMap>& metaSet) {
  TRACE_S_FUNC_ENTER(mLog);
  P2MetaMap holders;
  for (unsigned i = 0, n = metaSet.size(); i < n; ++i) {
    for (auto streamId : metaSet[i].in) {
      addP2Meta(holders, streamId, IO_DIR_IN);
    }
    for (auto streamId : metaSet[i].out) {
      addP2Meta(holders, streamId, IO_DIR_OUT);
    }
  }
  TRACE_S_FUNC_EXIT(mLog);
  return holders;
}

MVOID MWFrameRequest::configInputBuffer(MUINT32 sensorID,
                                     const std::shared_ptr<Cropper>& cropper) {
  TRACE_S_FUNC_ENTER(mLog);

  for (ID_IMG imgID : P2InIDMap::InputRrzImgIDs) {
    std::shared_ptr<P2Img> img = findP2InImg(mImgMap, mapID(sensorID, imgID));
    if (isValid(img)) {
      img->setImgSize(cropper->getP1OutSize(imgID));
    }
  }
  TRACE_S_FUNC_EXIT(mLog);
}

std::shared_ptr<P2Meta> MWFrameRequest::findP2Meta(const P2MetaMap& map,
                                                   ID_META id) const {
  TRACE_S_FUNC_ENTER(mLog);
  std::shared_ptr<P2Meta> meta;
  auto info = mMWInfo->findMetaInfo(id);
  if (info != NULL) {
    auto it = map.find(info->getStreamId());
    if (it != map.end() && it->second != NULL) {
      meta = it->second;
    }
  }
  TRACE_S_FUNC(mLog, "info = %p meta = %p", info.get(), meta.get());
  TRACE_S_FUNC_EXIT(mLog);
  return meta;
}

std::shared_ptr<P2Meta> MWFrameRequest::findP2Meta(ID_META id) const {
  return findP2Meta(mMetaMap, id);
}

std::shared_ptr<P2Img> MWFrameRequest::findP2InImg(const P2ImgMap& map,
                                                   ID_IMG id) const {
  std::shared_ptr<P2Img> img;
  auto it = map.find(id);
  if (it != map.end()) {
    img = it->second;
  }
  return img;
}

std::shared_ptr<P2Img> MWFrameRequest::findP2InImg(ID_IMG id) const {
  return findP2InImg(mImgMap, id);
}

MVOID MWFrameRequest::initP2FrameData() {
  TRACE_S_FUNC_ENTER(mLog);
  mP2Data->mFrameData.mMWFrameNo = mMWFrame->getMWFrameID();
  mP2Data->mFrameData.mMWFrameRequestNo = mMWFrame->getMWFrameRequestID();
  mP2Data->mFrameData.mP2InFps = mFPS;
  mP2Data->mFrameData.mP2InDur = mDuration;
  TRACE_S_FUNC_EXIT(mLog);
}

MVOID MWFrameRequest::updateP2PackMaster(MUINT32 masterId) {
  TRACE_S_FUNC_ENTER(mLog);
  mP2Pack = P2Pack(mP2Pack, mLog, masterId);
  TRACE_S_FUNC_EXIT(mLog);
}

MVOID MWFrameRequest::updateP2FrameData(MUINT32 masterId) {
  TRACE_S_FUNC_ENTER(mLog);
  P2FrameData& data = mP2Data->mFrameData;
  // Need decide master first
  data.mMasterSensorID = masterId;

  // P1 HAL
  std::shared_ptr<P2Meta> inHalMeta =
      findP2Meta(mMetaMap, mapID(data.mMasterSensorID, mHalInID));
  MINT32 appMode = getMeta<MINT32>(inHalMeta, MTK_FEATUREPIPE_APP_MODE,
                                   MTK_FEATUREPIPE_PHOTO_PREVIEW);
  data.mAppMode = appMode;
  data.mIsRecording = (appMode == MTK_FEATUREPIPE_VIDEO_RECORD) ||
                      (appMode == MTK_FEATUREPIPE_VIDEO_STOP);
  data.mMWUniqueKey = getMeta<MINT32>(inHalMeta, MTK_PIPELINE_UNIQUE_KEY, 0);

  // App
  std::shared_ptr<P2Meta> inApp = findP2Meta(mMetaMap, IN_APP);
  if (inApp == NULL)  {
     inApp = findP2Meta(mMetaMap, mapID(data.mMasterSensorID, IN_APP_PHY));
  }
  std::vector<MINT32> vTargetFps =
      getMetaVector<MINT32>(inApp, MTK_CONTROL_AE_TARGET_FPS_RANGE);
  if (vTargetFps.size() == 2) {
    data.mMinFps = vTargetFps[0];
    data.mMaxFps = vTargetFps[1];
  } else {
    MY_S_LOGW(mLog, "targetFps in App Meta not correct! count(%zu)",
              vTargetFps.size());
  }

  if (MTK_CONTROL_VIDEO_STABILIZATION_MODE_ON ==
          getMeta<MUINT8>(inApp, MTK_CONTROL_VIDEO_STABILIZATION_MODE,
                          MTK_CONTROL_VIDEO_STABILIZATION_MODE_OFF) ||
      MTK_EIS_FEATURE_EIS_MODE_ON ==
          getMeta<MINT32>(inApp, MTK_EIS_FEATURE_EIS_MODE,
                          MTK_EIS_FEATURE_EIS_MODE_OFF)) {
    data.mAppEISOn = MTRUE;
  }

  if (inApp) {
    getSet<MINT32>(inApp->getIMetadataPtr(),
                   MTK_STREAMING_FEATURE_TNR_OFF_BY_PHYSICALIDS,
                   data.mNROffSensorIDs);
  }
  TRACE_S_FUNC_EXIT(mLog);
}

MUINT32 MWFrameRequest::decideMasterID() {
  MUINT32 masterID = INVALID_SENSOR_ID;
  size_t sensorListSize = mP2Pack.getConfigInfo().mAllSensorID.size();

  // there will only be one sensor in ISP HIDL flow
  if (sensorListSize > 1) {
    for (MUINT32 sensorID : mP2Pack.getConfigInfo().mAllSensorID) {
      std::shared_ptr<P2Meta> p1Hal =
          findP2Meta(mMetaMap, mapID(sensorID, mHalInID));
      MUINT32 realMasterId = (MUINT32)getMeta<MINT32>(
          p1Hal, MTK_DUALZOOM_REAL_MASTER, INVALID_SENSOR_ID);
      if (realMasterId != INVALID_SENSOR_ID) {
        masterID = realMasterId;
        break;
      }
    }

    if (masterID == INVALID_SENSOR_ID) {
      MY_S_LOGW(
          mLog,
          "in multicam mode, it cannot find master id. please check flow.");
    }
  }
  TRACE_S_FUNC(mLog, "decide Master(%d)", masterID);
  return masterID;
}

MVOID MWFrameRequest::updateP2SensorData() {
  TRACE_S_FUNC_ENTER(mLog);
  const std::set<MINT32>& nrOffSIDs = mP2Data->mFrameData.mNROffSensorIDs;
  MBOOL allNROff = nrOffSIDs.count(-1);
  for (MUINT32 sensorID : mP2Pack.getConfigInfo().mAllSensorID) {
    std::shared_ptr<P2Meta> p1Hal =
        findP2Meta(mMetaMap, mapID(sensorID, mHalInID));

    if (!isValid(p1Hal)) {
      continue;
    }

    const P2SensorInfo& sensorInfo = mP2Pack.getSensorInfo(sensorID);
    std::shared_ptr<P2Meta> inApp =
        findP2Meta(mMetaMap, mapID(sensorID, IN_APP));
    std::shared_ptr<P2Meta> inPhyApp =
        findP2Meta(mMetaMap, mapID(sensorID, IN_APP_PHY));
    if (inApp == NULL) {
      inApp = inPhyApp;
    }

    TRACE_FUNC(
      "P1HalMeta count(%d), InAppMeta count(%d), InPhyAppMeta count(%d)",
      (toIMetadataPtr(p1Hal) != NULL) ? toIMetadataPtr(p1Hal)->count() : -1,
      (toIMetadataPtr(inApp) != NULL) ? toIMetadataPtr(inApp)->count() : -1,
      (toIMetadataPtr(inPhyApp) != NULL) ?
        toIMetadataPtr(inPhyApp)->count() : -1);

    P2SensorData& data = mP2Data->mSensorDataMap[sensorID];
    // P1 HAL
    data.mSensorID = sensorID;
    data.mStreamingFeatureHint =
              getMeta<MINT64>(p1Hal, MTK_TUNING_FEATURE_STREAMING_HINT, -1);

    // get NDD Data
    if (mP2Debug) {
      P2NDD& nd = mP2Debug->mP2NddMap[sensorID];
      extract(&nd.mNDDHint, toIMetadataPtr(p1Hal));
      extract_by_SensorOpenId(&nd.mNDDHint, sensorID);
      mMWInfo->queryNDDData(nd.mNDDData, toIMetadataPtr(p1Hal),
                            NSCam::TuningUtils::eCategory::kSTREAMING);
      nd.mNDDData.sensorId =
        static_cast<NSCam::TuningUtils::eSensorId>(sensorID);

      if (mMWInfo->isCapture()) {
        MUINT32 mwFrameNo = mP2Pack.getFrameData().mMWFrameNo;
        DrawIDData& data = mP2Debug->mDrawDataMap[sensorID];
        std::shared_ptr<P2Meta> p1App =
          findP2Meta(mMetaMap, mapID(sensorID, IN_P1_APP));
        IMetadata* halIn = p1Hal ? p1Hal->getIMetadataPtr() : NULL;
        IMetadata* p1AppIn = p1App ? p1App->getIMetadataPtr() : NULL;
        P2DrawIDMgr::fill(data, mwFrameNo, halIn, p1AppIn);
      }
    }

    // Cropper
    data.mSensorMode = getMeta<MINT32>(p1Hal, MTK_P1NODE_SENSOR_MODE, 0);
    data.mSensorSize =
        getMeta<MSize>(p1Hal, MTK_HAL_REQUEST_SENSOR_SIZE, MSize());
    std::unordered_map<NSCam::StreamId_T, std::pair<MRect, MSize>> p1Map;
    NSCam::v3::Meta2CropAndDstSize(p1Hal->getIMetadataPtr(), p1Map);
    if (!mMWInfo->isCapture() && p1Map.empty()) {
      MY_S_LOGF(mLog, "s(%d) Get P1 Crop from Hal Meta FAIL!!", sensorID);
    }
    for (const auto& it : p1Map) {
      ID_IMG mid = mMWInfo->toMirrorImgID(it.first, IO_DIR_IN);
      if (!isValidID(mid)) {
        MY_S_LOGW_IF(mLog.getLogLevel(), mLog,
                    "P1 crop sId(0x%09" PRIx64 ") not mapping to ID_IMG, "
                    " maybe not problem",
                  it.first);
      } else {
        P2InInfo& inInfo = data.mP2InMap[mid];
        inInfo.mP1Crop = MRectF(it.second.first.p, it.second.first.s);
        inInfo.mP1OutSize = it.second.second;
        MY_S_LOGF_IF((!inInfo.mP1Crop.s || !inInfo.mP1OutSize), mLog,
                      "Invalid P1 result! s(%d) stream(0x%09" PRIx64 ") "
                      "crop(%f,%f,%fx%f), size(%dx%d)", sensorID, it.first,
                      inInfo.mP1Crop.p.x, inInfo.mP1Crop.p.y,
                      inInfo.mP1Crop.s.w, inInfo.mP1Crop.s.h,
                      inInfo.mP1OutSize.w, inInfo.mP1OutSize.h);
      }
    }

    data.mAppCrop =
        getMeta<MRect>(inApp, MTK_SCALER_CROP_REGION,
                       MRect(MPoint(0, 0), sensorInfo.mActiveArray.s));

    MBOOL ret = tryGetFloat<MFLOAT>(toIMetadataPtr(p1Hal),
                  MTK_SENSOR_SCALER_CROP_REGION, data.mForceSensorCrop);
    MY_LOGW_IF((ret == MFALSE), "Get sensor crop from meta fail!");

    data.mPhysicalAppCrop =
        getMeta<MRect>(inPhyApp, MTK_SCALER_CROP_REGION, MRect(0, 0));

    tryGetFloat<MFLOAT>(toIMetadataPtr(p1Hal), MTK_SENSOR_FD_SCALER_CROP_REGION,
                        data.mFDOutputCrop);

    data.mCropper = std::make_shared<P2Cropper>(mLog, &sensorInfo, &data);

    // NR
    data.mForceTNROff = allNROff || nrOffSIDs.count((MINT32)sensorID);
  }

  TRACE_S_FUNC_EXIT(mLog);
}

MVOID MWFrameRequest::updateP2InIDMap() {
  if (mMWInfo->isDynamicStream()) {
    MUINT32 mainID = mInIDMap->mMainSensorID;
    MUINT32 subID = mInIDMap->get1stSubSensor();
    MBOOL earlyHal = mMWInfo->useEarlyHalIn();
    ID_META hal1MID = earlyHal ? IN_P1_EARLY_HAL_1 : IN_P1_HAL_1;
    ID_META hal2MID = earlyHal ? IN_P1_EARLY_HAL_2 : IN_P1_HAL_2;
    MINT32 hal1SID = getMeta<MINT32>(findP2Meta(mMetaMap, hal1MID),
                                    MTK_HAL_REQUEST_SENSOR_ID, -1);
    MINT32 hal2SID = getMeta<MINT32>(findP2Meta(mMetaMap, hal2MID),
                                    MTK_HAL_REQUEST_SENSOR_ID, -1);
    if (hal1SID >= 0) {
      MUINT32 master = (MUINT32)hal1SID;
      MUINT32 slave = (MUINT32)hal2SID;
      if (master != mainID || slave != subID) {
        std::vector<MUINT32> subIDs;
        if (slave != INVALID_SENSOR_ID) subIDs.push_back(slave);
        mInIDMap = std::make_shared<P2InIDMap>(master, subIDs);
        MY_S_LOGI(mLog, "regen In IDMap, main (%d)->(%d), sub (%d)->(%d)",
                        mainID, master, subID, slave);
      }
    } else {
      MY_S_LOGW(mLog, "In Dynamic Stream, HAL_1 meta invalid!"
                    " Don't check and regen P2InIDMap");
    }
  }
}

MBOOL MWFrameRequest::fillP2Img(const std::shared_ptr<P2Request>& request,
                                const std::shared_ptr<P2Img>& img) {
  TRACE_S_FUNC_ENTER(mLog);
  MBOOL ret = MFALSE;
  if (request != NULL && img != NULL) {
    ID_IMG id = img->getID();
    if (id == OUT_YUV) {
      request->mImgOutArray.push_back(img);
    } else {
      request->mImg[id] = img;
    }
    ret = MTRUE;
  }
  TRACE_S_FUNC_EXIT(mLog);
  return ret;
}

MBOOL MWFrameRequest::fillP2Meta(const std::shared_ptr<P2Request>& request,
                                 const std::shared_ptr<P2Meta>& meta) {
  TRACE_S_FUNC_ENTER(mLog);
  MBOOL ret = MFALSE;
  if (request != NULL && meta != NULL) {
    ID_META id = meta->getID();
    request->mMeta[id] = meta;
    ret = MTRUE;
  }
  TRACE_S_FUNC_EXIT(mLog);
  return ret;
}

MVOID MWFrameRequest::fillP2Img(const std::shared_ptr<P2Request>& request,
                                const IOMap& imgInfoMap,
                                const P2ImgMap& p2ImgMap) {
  TRACE_S_FUNC_ENTER(mLog);
  for (auto streamId : imgInfoMap.in) {
    for (ID_IMG id : mMWInfo->toImgIDs(streamId, IO_DIR_IN)) {
      fillP2Img(request, findP2InImg(p2ImgMap, id));
    }
  }
  for (auto streamId : imgInfoMap.out) {
    auto it = mImgOutMap.find(streamId);
    if (it != mImgOutMap.end()) {
      fillP2Img(request, it->second);
    }
  }
  TRACE_S_FUNC_EXIT(mLog);
}

MVOID MWFrameRequest::fillP2Meta(const std::shared_ptr<P2Request>& request,
                                 const IOMap& metaInfoMap,
                                 const P2MetaMap& p2MetaMap) {
  TRACE_S_FUNC_ENTER(mLog);
  for (auto streamId : metaInfoMap.in) {
    auto it = p2MetaMap.find(streamId);
    if (it != p2MetaMap.end()) {
      fillP2Meta(request, it->second);
    }
  }
  for (auto streamId : metaInfoMap.out) {
    auto it = p2MetaMap.find(streamId);
    if (it != p2MetaMap.end()) {
      fillP2Meta(request, it->second);
    }
  }
  TRACE_S_FUNC_EXIT(mLog);
}

MVOID MWFrameRequest::printIOMap(const IPipelineFrame::IOMaps& ioMap) {
  TRACE_S_FUNC_ENTER(mLog);
  const auto& imgSet = ioMap.image;
  const auto& metaSet = ioMap.meta;
  char buffer[256];
  int used = 0;

  used = snprintf(buffer, sizeof(buffer), "iomap:");
  MY_S_LOGE_IF((used < 0), mLog, "printIomap snprintf failed!");

  unsigned imgSize = imgSet.size();
  unsigned metaSize = metaSet.size();
  unsigned maxSize = (imgSize >= metaSize) ? imgSize : metaSize;
  for (unsigned i = 0; i < maxSize; ++i) {
    unsigned imgIn = 0, imgOut = 0, metaIn = 0, metaOut = 0;
    if (i < imgSize) {
      imgIn = imgSet[i].in.size();
      imgOut = imgSet[i].out.size();
    }
    if (i < metaSize) {
      metaIn = metaSet[i].in.size();
      metaOut = metaSet[i].out.size();
    }
    if (used < sizeof(buffer)) {
      used += snprintf(buffer + used, sizeof(buffer) - used,
                       " [%d]=>img[%d/%d], meta[%d/%d], fps[%.2f]", i, imgIn,
                       imgOut, metaIn, metaOut, mFPS);
    }
  }
  MY_S_LOGDC(mLog, "%s", buffer);
  TRACE_S_FUNC_EXIT(mLog);
}

std::vector<std::shared_ptr<P2Request>> MWFrameRequest::createRequests(
    IPipelineFrame::IOMaps& ioMap) {
  TRACE_S_FUNC_ENTER(mLog);
  std::vector<std::shared_ptr<P2Request>> requests;
  auto& imgSet = ioMap.image;
  auto& metaSet = ioMap.meta;

  if (imgSet.size() == 0 || metaSet.size() == 0 ||
      imgSet.size() != metaSet.size()) {
    MY_S_LOGW(mLog, "iomap image=%zu meta=%zu", imgSet.size(), metaSet.size());
  }

  this->beginBatchRelease();
  P2_CAM_TRACE_BEGIN(TRACE_DEFAULT,
                     "MWFrameRequest::createRequests->createP2ImgMap");
  mImgMap = createP2ImgMap(imgSet);
  P2_CAM_TRACE_END(TRACE_DEFAULT);

  if (!mMWInfo->isCapture()) {
    for (MUINT32 sensorID : mP2Pack.getConfigInfo().mAllSensorID) {
      std::shared_ptr<Cropper> cropper =
          mP2Pack.getSensorData(sensorID).mCropper;
      if (cropper != NULL) {
        configInputBuffer(sensorID, cropper);
      }
    }
  }

  TRACE_S_FUNC(mLog, "imgMap=%zu imgOutMap=%zu metaMap=%zu", mImgMap.size(),
               mImgOutMap.size(), mMetaMap.size());

  P2_CAM_TRACE_BEGIN(TRACE_ADVANCED,
                     "MWFrameRequest::createRequests->doRegisterPlugin");
  doRegisterPlugin();
  P2_CAM_TRACE_END(TRACE_ADVANCED);

  P2_CAM_TRACE_BEGIN(
      TRACE_ADVANCED,
      "MWFrameRequest::createRequests->newP2Request_fillImg_Meta");
  for (unsigned i = 0, n = imgSet.size(); i < n; ++i) {
    ILog reqLog = makeRequestLogger(mLog, i);
    MBOOL errFrame =
      mMWFrame->hasStreamMarkedErr() && !mMWFrame->isPipelineFlush();
    std::shared_ptr<P2Request> request = std::make_shared<P2Request>(
        reqLog, mMWFrame, mP2Debug, mP2Pack, mInIDMap, mDropImgSet,
        mDropDirMask, errFrame);
    if (request == NULL) {
      MY_S_LOGW(reqLog, "OOM: cannot allocate P2Request (%d/%d)", i, n);
      continue;
    }

    fillP2Img(request, imgSet[i], mImgMap);
    if (i < metaSet.size()) {
      fillP2Meta(request, metaSet[i], mMetaMap);
    }

    request->updateRequestInfo(imgSet[i].sensorId);
    request->mDumpType = mDumpType;
    requests.push_back(request);
  }
  P2_CAM_TRACE_END(TRACE_ADVANCED);

  mImgMap.clear();
  mMetaMap.clear();
  mImgOutMap.clear();
  this->endBatchRelease();

  TRACE_S_FUNC_EXIT(mLog);
  return requests;
}

MVOID MWFrameRequest::doRegisterPlugin() {
  TRACE_S_FUNC_ENTER(mLog);
  for (auto it : mImgMap) {
    if (it.second != NULL) {
      it.second->registerPlugin(mImgPlugin);
    }
  }
  for (auto it : mImgOutMap) {
    if (it.second != NULL) {
      it.second->registerPlugin(mImgPlugin);
    }
  }
  TRACE_S_FUNC_EXIT(mLog);
}

}  // namespace P2
