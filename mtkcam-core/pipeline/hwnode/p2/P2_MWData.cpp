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
#include "pipeline/hwnode/p2/P2_MWData.h"

#include <string.h>
#include <algorithm>
#include <list>
#include <map>
#include <memory>
#include <utility>
#include <vector>
#include <unordered_map>

#include "P2_DebugControl.h"

#include "mtkcam-interfaces/feature/utils/DebugTimer.h"
#include "mtkcam-interfaces/pipeline/plugin-stream/types.h"
#include "mtkcam-interfaces/utils/imgbuf/IImageBuffer.h"
#include "mtkcam-interfaces/utils/metadata/client/mtk_metadata_tag.h"
#include "mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h"

using SttInfo = NSCam::plugin::streaminfo::P1STT;
using QueryData = NSCam::v3::IStreamInfo::QueryPrivateData;
using NSCam::TuningUtils::INdd;

#include "P2_VRGralloc.h"

#include "P2_DebugControl.h"
#define P2_CLASS_TAG MWInfo
#define P2_TRACE TRACE_MW_INFO
#include "P2_LogHeader.h"

#define OUT_SRC_MAPPING_BY_USER 1
#define FORCE_CPU_TOUCH MTRUE
namespace P2 {

#define MY_P2_ASSERT(cond, f, arg...) \
  do {                                \
    if (!cond) {                      \
      MY_LOGF(f, ##arg);              \
    }                                 \
  } while (0)

CAM_ULOG_DECLARE_MODULE_ID(MOD_P2_PROC_COMMON);

MBOOL MWInfo::ID_STREAM_PAIR::isValidDir(IO_DIR dir) {
  return (dir == IO_DIR_IN) || (dir == IO_DIR_OUT);
}

MVOID MWInfo::ID_STREAM_PAIR::set(IO_DIR dir, ID_STREAM sID) {
  MY_P2_ASSERT(isValidDir(dir),
               "SID Pair only support pure in or out. dir(%d) sID(%d)", dir,
               sID);
  switch (dir) {
    case IO_DIR_IN:
      mIn = sID;
      break;
    case IO_DIR_OUT:
      mOut = sID;
      break;
    default:
      break;
  }
}

ID_STREAM MWInfo::ID_STREAM_PAIR::get(IO_DIR dir) const {
  MY_P2_ASSERT(isValidDir(dir), "SID Pair only support pure in or out. dir(%d)",
               dir);
  ID_STREAM sID = ID_STREAM_INVALID;
  switch (dir) {
    case IO_DIR_IN:
      sID = mIn;
      break;
    case IO_DIR_OUT:
      sID = mOut;
      break;
    default:
      break;
  }
  return sID;
}

MWInfo::MWInfo(const NSCam::v3::pipeline::P2StreamingNode::ConfigParams& param,
               const std::shared_ptr<P2InIDMap>& idMap) {
  TRACE_FUNC_ENTER();
  if (idMap == NULL) {
    MY_LOGF("IDMap is Null in create P2S MWInfo !");
    return;
  }
  mDefaultSensorID = idMap->mMainSensorID;
  mDispStreamId = param.mUsageHint.mDispStreamId;
  mRecStreamId = param.mUsageHint.mRecStreamId;
  mNDD = NSCam::TuningUtils::INdd::getInstance();
  mCpuTouchStreams = param.mUsageHint.mStreamSetForSWRW;
  mDynamicStream = param.useDynamicStream;
  mUseEarlyHal = param.pInEarlyHalMeta != NULL;
  mForceAppCBImg = (param.mUsageHint.mAppMode ==
                    NSCam::v3::P2Common::APP_MODE_BATCH_SMVR) ?
                      MFALSE : NSP2Util::property_get_int32(
                                "vendor.debug.p2.forceAppCBImg", -1);
  mForceAppCBImg = (mForceAppCBImg != -1) ?
                      mForceAppCBImg : param.mUsageHint.mUseAppCBImg;
  mDropInId = NSP2Util::property_get_int32("vendor.debug.p2s.dropInId", -1);
  mDropAppRec = NSP2Util::property_get_int32("vendor.debug.p2s.dropAppRec", 0);
  mForcePerFrameDrop = NSP2Util::property_get_int32(
                        "vendor.debug.p2s.perframeDropOn", 0);

  MY_LOGD("drop input id(%d), drop App record(%d)", mDropInId, mDropAppRec);

  // not sensor specific meta / image
  initMetaInfo(OUT_APP, param.pOutAppMeta, mDefaultSensorID);
  initMetaInfo(OUT_HAL, param.pOutHalMeta, mDefaultSensorID);
  initImgStreamInfo(IN_S_REPROCESS, param.pInYuvImage, mDefaultSensorID);
  initImgStreamInfo(OUT_S_YUV, param.vOutImage, mDefaultSensorID);
  initImgStreamInfo(OUT_S_FD, param.pOutFDImage, mDefaultSensorID);
  initImgStreamInfo(OUT_S_FULL, param.pOutFullImage, mDefaultSensorID);
  initImgStreamInfo(OUT_S_APP_DEPTH, param.pOutAppDepthImage, mDefaultSensorID);

  // Main Meta & image
  initMetaInfo(IN_APP, param.pInAppMeta, mDefaultSensorID);
  initMetaInfo(IN_P1_APP, param.pInAppRetMeta, mDefaultSensorID);
  initMetaInfo(IN_P1_HAL, param.pInHalMeta, mDefaultSensorID);
  initMetaInfo(IN_P1_EARLY_HAL, param.pInEarlyHalMeta, mDefaultSensorID);

  initImgStreamInfo(IN_S_OPAQUE, param.pvInOpaque, mDefaultSensorID);
  initImgStreamInfo(IN_S_SEAMLESS_FULL, param.pvInSeamlessFullRaw,
                                                              mDefaultSensorID);
  initImgStreamInfo(IN_S_FULL, param.pvInFullRaw, mDefaultSensorID);
  P2InIDMap::imgStreamFp defImgMap = idMap->getImgStreamMap(mDefaultSensorID);
  initResizedImgStreamInfo(defImgMap, param.pInResizeds, mDefaultSensorID);
  initImgStreamInfo(IN_S_P1STT, param.pInP1SttRaw, mDefaultSensorID);
  initImgStreamInfo(IN_S_ME0, param.pInMeRaw, mDefaultSensorID);
  initImgStreamInfo(IN_S_EXT_ME0, param.pInExtMeRaw, mDefaultSensorID);
  initImgStreamInfo(IN_S_SAT_REF, param.pInRefImage, mDefaultSensorID);
  initImgStreamInfo(IN_S_FE, param.pInFeRaw, mDefaultSensorID);
  initImgStreamInfo(IN_S_DEPTH, param.pInDepthRaw, mDefaultSensorID);
  initImgStreamInfo(IN_S_AI_STREAM, param.pInAIStreamRaw, mDefaultSensorID,
                    FORCE_CPU_TOUCH);
  initImgStreamInfo(IN_S_VAINRRAW, param.pInVideoAinrRaw, mDefaultSensorID);

  // Sub Meta & image
  for (const NSCam::v3::pipeline::P2StreamingNode::ConfigParams::P1SubStreams&
           streamSet : param.vP1SubStreamsInfo) {
    P2InIDMap::metaFp metaMap = idMap->getMetaMap(streamSet.sensorId);
    if (metaMap != NULL) {
      initMetaInfo(metaMap(IN_P1_APP), streamSet.pInAppRetMeta_Sub,
                   streamSet.sensorId);
      initMetaInfo(metaMap(IN_P1_HAL), streamSet.pInHalMeta_Sub,
                   streamSet.sensorId);
      initMetaInfo(metaMap(IN_P1_EARLY_HAL), streamSet.pInEarlyHalMeta_Sub,
                   streamSet.sensorId);
    } else {
      MY_LOGF("sensorID(%d) metaMap is NULL in create MWInfo !!",
              streamSet.sensorId);
    }

    P2InIDMap::imgStreamFp imgMap = idMap->getImgStreamMap(streamSet.sensorId);
    if (imgMap != NULL) {
      initImgStreamInfo(imgMap(IN_S_FULL), streamSet.pInFullRaw_Sub,
                        streamSet.sensorId);
      initResizedImgStreamInfo(imgMap, streamSet.pInResizeds_Sub,
                               streamSet.sensorId);
      initImgStreamInfo(imgMap(IN_S_P1STT), streamSet.pInP1SttRaw_Sub,
                        streamSet.sensorId);
      initImgStreamInfo(imgMap(IN_S_ME0), streamSet.pInMeRaw_Sub,
                        streamSet.sensorId);
      initImgStreamInfo(imgMap(IN_S_EXT_ME0), streamSet.pInExtMeRaw_Sub,
                        streamSet.sensorId);
      initImgStreamInfo(imgMap(IN_S_SAT_REF), streamSet.pInRefImage_Sub,
                        streamSet.sensorId);
      initImgStreamInfo(imgMap(IN_S_FE), streamSet.pInFeRaw_Sub,
                        streamSet.sensorId);
      initImgStreamInfo(imgMap(IN_S_DEPTH), streamSet.pInDepth_Sub,
                        streamSet.sensorId);
      initImgStreamInfo(imgMap(IN_S_AI_STREAM), streamSet.pInAIStreamRaw_Sub,
                        streamSet.sensorId, FORCE_CPU_TOUCH);
      initImgStreamInfo(imgMap(IN_S_VAINRRAW), streamSet.pInVideoAinrRaw_Sub,
                        streamSet.sensorId);
    } else {
      MY_LOGF("sensorID(%d) imgStreamMap is NULL in create MWInfo!!",
              streamSet.sensorId);
    }
  }

  // Physical Meta
  for (const NSCam::v3::pipeline::P2StreamingNode::ConfigParams::PhysicalStream&
           streamSet : param.vPhysicalStreamsInfo) {
    P2InIDMap::metaFp metaMap = idMap->getMetaMap(streamSet.sensorId);
    if (metaMap != NULL) {
      initMetaInfo(metaMap(IN_APP_PHY), streamSet.pInAppPhysicalMeta,
                   streamSet.sensorId);
      initMetaInfo(metaMap(OUT_APP_PHY), streamSet.pOutAppPhysicalMeta,
                   streamSet.sensorId);
    } else {
      MY_LOGF("sensorID(%d) metaMap is NULL in create MWInfo !!",
              streamSet.sensorId);
    }
  }

  initOutSrcMapping(param.mUsageHint);
  TRACE_FUNC_EXIT();
}

MWInfo::MWInfo(const NSCam::v3::pipeline::P2CaptureNode::ConfigParams& param,
               const std::shared_ptr<P2InIDMap>& idMap) {
  TRACE_FUNC_ENTER();
  if (idMap == NULL) {
    MY_LOGF("IDMap is Null in create P2C MWInfo !");
    return;
  }
  mNDD = NSCam::TuningUtils::INdd::getInstance();

  mDefaultSensorID = idMap->mMainSensorID;
  initMetaInfo(IN_APP, param.pInAppMeta, mDefaultSensorID);
  initMetaInfo(IN_P1_APP, param.pInAppRetMeta, mDefaultSensorID);
  initMetaInfo(IN_P1_HAL, param.pInHalMeta, mDefaultSensorID);
  initMetaInfo(OUT_APP, param.pOutAppMeta, mDefaultSensorID);
  initMetaInfo(OUT_HAL, param.pOutHalMeta, mDefaultSensorID);
  initImgStreamInfo(IN_S_OPAQUE, param.pvInOpaque, mDefaultSensorID);

  for (const auto& pImgStreamInfo : param.pvInFullRaw) {
    switch (pImgStreamInfo->getStreamUseCase()) {
      case MTK_SCALER_AVAILABLE_STREAM_USE_CASES_CORE_COMMON_ME:
        initImgStreamInfo(IN_S_FULL_ME, pImgStreamInfo, mDefaultSensorID);
        break;
      case MTK_SCALER_AVAILABLE_STREAM_USE_CASES_CORE_COMMON_SE:
        initImgStreamInfo(IN_S_FULL_SE, pImgStreamInfo, mDefaultSensorID);
        break;
      case MTK_SCALER_AVAILABLE_STREAM_USE_CASES_CORE_COMMON_NE:
      default:
        // check if there is physical raw out
        auto phyID = pImgStreamInfo->getPhysicalCameraId();
        if (phyID >= 0) {
          P2InIDMap::imgStreamFp imgMap = idMap->getImgStreamMap(phyID);
          if (imgMap != NULL) {
            initImgStreamInfo(imgMap(IN_S_FULL), pImgStreamInfo, phyID);
          }
        } else {
          initImgStreamInfo(IN_S_FULL, pImgStreamInfo, mDefaultSensorID);
        }
        break;
    }
  }

  initImgStreamInfo(IN_S_FULL_APP, param.pvInFullRaw16, mDefaultSensorID);
  initImgStreamInfo(
      IN_S_SEAMLESS_FULL, param.pvInSeamlessFullRaw, mDefaultSensorID);
  initImgStreamInfo(
      IN_S_CAMSV_QBIN_RESIZED, param.pvInCamsvQBinRaw, mDefaultSensorID);
  P2InIDMap::imgStreamFp defImgMap = idMap->getImgStreamMap(mDefaultSensorID);
  initResizedImgStreamInfo(defImgMap, param.pInResizeds, mDefaultSensorID);
  initImgStreamInfo(IN_S_P1STT, param.pInP1SttRaw, mDefaultSensorID);
  initImgStreamInfo(IN_S_REPROCESS, param.pInFullYuv, mDefaultSensorID);
  initImgStreamInfo(IN_S_REPROCESS2, param.pInFullYuv2, mDefaultSensorID);
  initImgStreamInfo(IN_S_REPROCESS_HAL, param.pInCamsvYuv, mDefaultSensorID);
  initImgStreamInfo(OUT_S_YUV, param.pvOutImage, mDefaultSensorID);
  initImgStreamInfo(OUT_S_JPEG_YUV, param.pOutJpegYuv, mDefaultSensorID,
                      FORCE_CPU_TOUCH);
  initImgStreamInfo(OUT_S_THN_YUV, param.pOutThumbnailYuv, mDefaultSensorID,
                      FORCE_CPU_TOUCH);
  initImgStreamInfo(OUT_S_AISEG_MAP_YUV, param.pOutAisegMapYuv,
                      mDefaultSensorID);
  initImgStreamInfo(OUT_S_JPEG, param.pOutJpeg, mDefaultSensorID);
  initImgStreamInfo(OUT_S_POSTVIEW, param.pOutPostView, mDefaultSensorID);
  initImgStreamInfo(OUT_S_CLEAN, param.pOutClean, mDefaultSensorID);
  initImgStreamInfo(OUT_S_DEPTH, param.pOutDepth, mDefaultSensorID);
  initImgStreamInfo(OUT_S_BOKEH, param.pOutBokeh, mDefaultSensorID);
  // For HDR usecase: output Raw
  for (const auto& pImgStreamInfo : param.pvOutRaw) {
    switch (pImgStreamInfo->getStreamUseCase()) {
      case MTK_SCALER_AVAILABLE_STREAM_USE_CASES_CORE_COMMON_NE:
        initImgStreamInfo(OUT_S_RAW, pImgStreamInfo, mDefaultSensorID);
        break;
      case MTK_SCALER_AVAILABLE_STREAM_USE_CASES_CORE_COMMON_ME:
        initImgStreamInfo(OUT_S_RAW_ME, pImgStreamInfo, mDefaultSensorID);
        break;
      case MTK_SCALER_AVAILABLE_STREAM_USE_CASES_CORE_COMMON_SE:
        initImgStreamInfo(OUT_S_RAW_SE, pImgStreamInfo, mDefaultSensorID);
        break;
      default:
        initImgStreamInfo(OUT_S_RAW, pImgStreamInfo, mDefaultSensorID);
        break;
    }
  }

  // Sub Meta & image
  for (const NSCam::v3::pipeline::P2CaptureNode::ConfigParams::P1SubStreams&
           streamSet : param.vP1SubStreamsInfo) {
    P2InIDMap::metaFp metaMap = idMap->getMetaMap(streamSet.sensorId);
    if (metaMap != NULL) {
      initMetaInfo(metaMap(IN_P1_APP), streamSet.pInAppRetMetaSub,
                   streamSet.sensorId);
      initMetaInfo(metaMap(IN_P1_HAL), streamSet.pInHalMetaSub,
                   streamSet.sensorId);
    } else {
      MY_LOGF("sensorID(%d) metaMap is NULL in create MWInfo !!",
              streamSet.sensorId);
    }

    P2InIDMap::imgStreamFp imgMap = idMap->getImgStreamMap(streamSet.sensorId);
    if (imgMap != NULL) {
      initImgStreamInfo(imgMap(IN_S_FULL), streamSet.pvInFullRawSub,
                        streamSet.sensorId);
      initImgStreamInfo(imgMap(IN_S_SEAMLESS_FULL),
                        streamSet.pInSeamlessFullRawSub, streamSet.sensorId);
      initResizedImgStreamInfo(imgMap, streamSet.pInResizeds_Sub,
                               streamSet.sensorId);
      initImgStreamInfo(imgMap(IN_S_P1STT), streamSet.pInP1SttRawSub,
                        streamSet.sensorId);
    } else {
      MY_LOGF("sensorID(%d) imgMap is NULL in create MWInfo!!",
              streamSet.sensorId);
    }
  }

  // Physical Meta
  for (const NSCam::v3::pipeline::P2CaptureNode::ConfigParams::PhysicalStream&
           streamSet : param.vPhysicalStreamsInfo) {
    P2InIDMap::metaFp metaMap = idMap->getMetaMap(streamSet.sensorId);
    if (metaMap != NULL) {
      initMetaInfo(metaMap(IN_APP_PHY), streamSet.pInAppPhysicalMeta,
                   streamSet.sensorId);
      initMetaInfo(metaMap(OUT_APP_PHY), streamSet.pOutAppPhysicalMeta,
                   streamSet.sensorId);
      initMetaInfo(metaMap(OUT_HAL_PHY), streamSet.pOutHalPhysicalMeta,
                   streamSet.sensorId);
    } else {
      MY_LOGF("sensorID(%d) metaMap is NULL in create MWInfo !!",
              streamSet.sensorId);
    }
  }

  mIsCapture = MTRUE;
  mCustomOption = param.uCustomOption;
  TRACE_FUNC_EXIT();
}
MWInfo::~MWInfo() {
  TRACE_FUNC_ENTER();
  TRACE_FUNC_EXIT();
}

MBOOL MWInfo::isCapture() const {
  return mIsCapture;
}

StreamId_T MWInfo::getRecStreamId() const {
    return mRecStreamId;
}

MBOOL MWInfo::useEarlyHalIn() const {
  return mUseEarlyHal;
}

MBOOL MWInfo::useAppCBImg() const {
  return mForceAppCBImg;
}

MBOOL MWInfo::enablePerFrameDrop() const {
  return mForcePerFrameDrop;
}

MBOOL MWInfo::isDynamicStream() const {
  return mDynamicStream;
}

MBOOL MWInfo::isCpuTouch(StreamId_T sID) const {
  return mCpuTouchStreams.count(sID);
}

MBOOL MWInfo::isValid(const ILog& log) const {
  TRACE_S_FUNC_ENTER_2(log);
  MBOOL ret = MTRUE;
  MBOOL hasFull = hasImgStream(IN_S_FULL);
  MBOOL hasResized = mHasResizedIn;
  MBOOL hasReprYUVInput =
      hasImgStream(IN_S_REPROCESS) ||
      hasImgStream(IN_S_REPROCESS2) ||
      hasImgStream(IN_S_REPROCESS_HAL);
  MBOOL hasFD = hasImgStream(OUT_S_FD);
  MBOOL hasFullO = hasImgStream(OUT_S_FULL);
  MBOOL hasYUV = hasImgStream(OUT_S_YUV) || hasImgStream(OUT_S_JPEG_YUV);
  MBOOL hasOutJpeg = hasImgStream(OUT_S_JPEG);
  MBOOL hasOutRaw = hasImgStream(OUT_S_RAW);
  MBOOL hasInApp = hasMeta(IN_APP);
  MBOOL hasInAppPhy1 = hasMeta(IN_APP_PHY);
  MBOOL hasInHal = hasMeta(IN_P1_HAL);
  if (!(hasFull || hasResized || hasReprYUVInput) ||
      !(hasFD || hasFullO || hasYUV || hasOutRaw || hasOutJpeg) ||
      !(hasInApp || hasInAppPhy1) ||
      !hasInHal) {
    MY_S_LOGW(log,
              "missing necessary stream: full(%d) resized(%d) reproc(%d) "
              "fd(%d) fullOut(%d) yuv(%d) outRaw(%d) outJpeg(%d) "
              "inApp(%d) inAppPhy(%d) inHal(%d)",
              hasFull, hasResized, hasReprYUVInput, hasFD, hasFullO, hasYUV,
              hasOutRaw, hasOutJpeg, hasInApp, hasInAppPhy1, hasInHal);
    ret = MFALSE;
  }
  this->print(log);
  TRACE_S_FUNC_EXIT_2(log);
  return ret;
}

std::shared_ptr<IMetaStreamInfo> MWInfo::findMetaInfo(ID_META id) const {
  TRACE_FUNC_ENTER();
  std::shared_ptr<IMetaStreamInfo> info;
  auto it = mMetaInfoMap.find(id);
  if (it != mMetaInfoMap.end() && it->second.size()) {
    info = it->second[0];
  }
  TRACE_FUNC_EXIT();
  return info;
}

ID_META MWInfo::toMetaID(StreamId_T sID) const {
  ID_META id = ID_META_INVALID;
  auto it = mMetaIDMap.find(sID);
  if (it != mMetaIDMap.end()) {
    id = it->second;
  }
  return id;
}

ID_STREAM MWInfo::toStreamID(StreamId_T sID, IO_DIR dir) const {
  ID_STREAM id = ID_STREAM_INVALID;
  auto it = mImgStreamIDMap.find(sID);
  if (it != mImgStreamIDMap.end()) {
    id = it->second.get(dir);
  }
  return id;
}

std::list<ID_IMG> MWInfo::toImgIDs(StreamId_T sID, IO_DIR dir) const {
  return getImgsFromStream(toStreamID(sID, dir));
}

ID_IMG MWInfo::toMirrorImgID(StreamId_T sID, IO_DIR dir) const {
  std::list<ID_IMG> ids = toImgIDs(sID, dir);
  return ids.size() ? P2Img::getImgInfo(ids.front()).mirror : NO_IMG;
}

MUINT32 MWInfo::toSensorID(StreamId_T sID, IO_DIR dir,
                          const std::shared_ptr<P2InIDMap>& idMap) const {
  MUINT32 id = mDefaultSensorID;
  if (idMap) {
    MUINT32 tmpID = idMap->getSensorID(toStreamID(sID, dir));
    id = (tmpID != INVALID_SENSOR_ID) ? tmpID : id;
  } else {
    MY_LOGE("idMap is NULL");
  }
  return id;
}

IMG_TYPE MWInfo::getImgType(StreamId_T sID) const {
  IMG_TYPE type = IMG_TYPE_UNKNOWN;
  auto it = mAppStreamInfoMap.find(sID);
  if (it != mAppStreamInfoMap.end()) {
    type = it->second.mImageType;
  }
  return type;
}

ID_IMG MWInfo::getSrcImgID(StreamId_T sID) const {
  ID_IMG id = NO_IMG;
  auto it = mOutSrcMirrorMap.find(sID);
  if (it != mOutSrcMirrorMap.end()) {
    id = it->second;
  }
  return id;
}

MBOOL MWInfo::isCaptureIn(StreamId_T sID) const {
  MBOOL ret = MFALSE;
  auto it = mImgStreamIDMap.find(sID);
  if (it != mImgStreamIDMap.end()) {
    ID_STREAM s = it->second.get(IO_DIR_IN);
    ret = (s == IN_S_OPAQUE) || (s == IN_S_FULL) || (s == IN_S_REPROCESS);
  }
  return ret;
}

MUINT32 MWInfo::getBurstNum() const {
  TRACE_FUNC_ENTER();
  TRACE_FUNC_EXIT();
  return mBurstNum;
}

MUINT32 MWInfo::getCustomOption() const {
  TRACE_FUNC_ENTER();
  TRACE_FUNC_EXIT();
  return mCustomOption;
}

MVOID MWInfo::queryNDDData(NSCam::TuningUtils::NddData &nddData,
                           IMetadata* pMeta,
                           NSCam::TuningUtils::eCategory category) const {
  TRACE_FUNC_ENTER();
  if (mNDD && pMeta) {
    mNDD->query_ndd_info(*pMeta, category, nddData);
  } else {
    MY_LOGW("NDD(%p) or Meta(%p) ptr is NULL!", mNDD, pMeta);
  }
  TRACE_FUNC_EXIT();
}

std::vector<P2AppStreamInfo> MWInfo::getAppStreamInfo() const {
  std::vector<P2AppStreamInfo> streamInfo;
  streamInfo.reserve(mAppStreamInfoMap.size());
  for (const auto& info : mAppStreamInfoMap) {
    streamInfo.push_back(info.second);
  }
  return streamInfo;
}

P2AppStreamInfo MWInfo::findAppStreamInfo(StreamId_T sID) const {
  P2AppStreamInfo appStreamInfo;
  auto it = mAppStreamInfoMap.find(sID);
  return (it != mAppStreamInfoMap.end())
             ? it->second
             : appStreamInfo;
}

std::unordered_map<MUINT32, GroupInID> MWInfo::getGroupInIDs() const {
  return mGroupInIDs;
}

MBOOL MWInfo::supportPQ() const {
  TRACE_FUNC_ENTER();
  TRACE_FUNC_EXIT();
  return mCustomOption & NSCam::v3::P2Common::CUSTOM_OPTION_PQ_SUPPORT;
}

MBOOL MWInfo::supportClearZoom() const {
  TRACE_FUNC_ENTER();
  TRACE_FUNC_EXIT();
  return mCustomOption & NSCam::v3::P2Common::CUSTOM_OPTION_CLEAR_ZOOM_SUPPORT;
}

MBOOL MWInfo::supportDRE() const {
  TRACE_FUNC_ENTER();
  TRACE_FUNC_EXIT();
  return mCustomOption & NSCam::v3::P2Common::CUSTOM_OPTION_DRE_SUPPORT;
}

MBOOL MWInfo::supportHFG() const {
  TRACE_FUNC_ENTER();
  TRACE_FUNC_EXIT();
  return mCustomOption & NSCam::v3::P2Common::CUSTOM_OPTION_HFG_SUPPORT;
}

MVOID MWInfo::print(const ILog& log) const {
  TRACE_S_FUNC_ENTER_2(log);
  for (auto& info : P2Img::InfoMap) {
    std::vector<std::shared_ptr<IImageStreamInfo>> mwInfo =
        findStreamInfo(info.second.sID);
    for (unsigned i = 0, size = mwInfo.size(); i < size; ++i) {
      std::shared_ptr<IImageStreamInfo> img = mwInfo[i];
      const char* name = "NA";
      StreamId_T id = 0;
      MUINT64 allocator = 0, consumer = 0;
      MINT imgFmt = 0;
      MBOOL cpuTouch = MFALSE;
      MSize imgSize;
      IMG_TYPE type = IMG_TYPE_EXTRA;
      MINT physicalId = -1;
      ID_IMG srcId = NO_IMG;
      if (img != NULL) {
        // name = img->getStreamName();
        id = img->getStreamId();
        cpuTouch = isCpuTouch(id);
        allocator = img->getUsageForAllocator();
        consumer = img->getUsageForConsumer();
        imgFmt = img->getImgFormat();
        imgSize = img->getImgSize();
        if (img->getPhysicalCameraId() >= 0) {
          physicalId = img->getPhysicalCameraId();
        }
        if (mAppStreamInfoMap.count(id) != 0) {
          type = mAppStreamInfoMap.at(id).mImageType;
        }
        srcId = getSrcImgID(id);
      }
      MY_S_LOGI(log,
                "StreamInfo: [img:0x%09" PRIx64 "] (A/C:0x%09" PRIx64
                "/0x%09" PRIx64
                ") %s[%d]/%s streamSize(%dx%d) (fmt:0x%08x) type(%s) phy(%d) "
                "src(%d/%s) cpuTouch(%d) dynamic(%d) useAppCBImg(%d)",
                id, allocator, consumer, info.second.name.c_str(), i, name,
                imgSize.w, imgSize.h, imgFmt, ImgType2Name(type), physicalId,
                srcId, mirrorToName(srcId), cpuTouch, mDynamicStream,
                mForceAppCBImg);
    }
  }
  for (auto& info : P2Meta::InfoMap) {
    std::vector<std::shared_ptr<IMetaStreamInfo>> mwInfo =
        findStreamInfo(info.first);
    for (unsigned i = 0, size = mwInfo.size(); i < size; ++i) {
      std::shared_ptr<IMetaStreamInfo> meta = mwInfo[i];
      const char* name = "NA";
      StreamId_T id = 0;
      if (meta != NULL) {
        name = meta->getStreamName();
        id = meta->getStreamId();
      }
      MY_S_LOGD(log, "StreamInfo: [meta:0x%09" PRIx64 "] %s[%d]/%s", id,
                info.second.name.c_str(), i, name);
    }
  }
  TRACE_S_FUNC_EXIT_2(log);
}

MVOID MWInfo::initMetaInfo(ID_META id,
                           const std::shared_ptr<IMetaStreamInfo>& info,
                           MUINT32 sensorID) {
  TRACE_FUNC_ENTER();
  if (info != NULL) {
    mMetaInfoMap[id].push_back(info);
    mMetaIDMap[info->getStreamId()] = id;

    if (mDropInId == sensorID) {
      if (id == IN_P1_APP || id == IN_P1_HAL || id == IN_P1_EARLY_HAL) {
        dropMetaIDs.insert(id);
      }
    }
  }
  TRACE_FUNC_EXIT();
}

MVOID MWInfo::initMetaInfo(
    ID_META id,
    const std::vector<std::shared_ptr<IMetaStreamInfo>>& infos,
    MUINT32 sensorID) {
  TRACE_FUNC_ENTER();
  for (auto&& info : infos) {
    if (info != NULL) {
      mMetaInfoMap[id].push_back(info);
      mMetaIDMap[info->getStreamId()] = id;

      if (mDropInId == sensorID) {
        if (id == IN_P1_APP || id == IN_P1_HAL || id == IN_P1_EARLY_HAL) {
          dropMetaIDs.insert(id);
        }
      }
    }
  }
  TRACE_FUNC_EXIT();
}

MVOID MWInfo::initResizedImgStreamInfo(
    const P2InIDMap::imgStreamFp toSIDFn,
    const std::map<MUINT32, std::shared_ptr<IImageStreamInfo>>& infos,
    MUINT32 sensorID) {
  MY_LOGF_IF((!toSIDFn),
             "sensorID(%d) imgStreamMap is NULL in create IN_RESIZED MWInfo!!",
             sensorID);
  for (const auto& it : infos) {
    ID_STREAM sid = NO_STREAM;
    switch (it.first) {
      case 1: sid = toSIDFn(IN_S_RESIZED);      break;
      case 2: sid = toSIDFn(IN_S_RESIZED_R2);   break;
      case 3: sid = toSIDFn(IN_S_RESIZED_R3);   break;
      case 4: sid = toSIDFn(IN_S_RESIZED_R4);   break;
      case 5: sid = toSIDFn(IN_S_RESIZED_R5);   break;
      default: break;
    }
    MY_LOGF_IF((sid == NO_STREAM), "unknown index(%d) in InResized Map!",
               it.first);
    initImgStreamInfo(sid, it.second, sensorID);
    mHasResizedIn = (it.second != NULL) || mHasResizedIn;
  }
}

MVOID MWInfo::initImgStreamInfo(ID_STREAM id,
                                const std::shared_ptr<IImageStreamInfo>& info,
                                MUINT32 sensorID, MBOOL forceCpuTouch) {
  TRACE_FUNC_ENTER();
  if (info != NULL) {
    IO_DIR dir = getDirFromStream(id);
    mImgStreamInfoMap[id].push_back(info);
    mImgStreamIDMap[info->getStreamId()].set(dir, id);
    mAppStreamInfoMap[info->getStreamId()]
        .mDynamicRangeProfile = info->getDynamicRangeProfile();
    if (id == OUT_S_FD || id == OUT_S_FULL) {
      mAppStreamInfoMap[info->getStreamId()].mImageType =
        (id == OUT_S_FD) ? IMG_TYPE_FD : IMG_TYPE_FULL;
    }
    if (forceCpuTouch) mCpuTouchStreams.insert(info->getStreamId());

    // adb control drop sensor
    if (mDropInId == sensorID && dir == IO_DIR_IN) {
      dropIDStreams.insert(info->getStreamId());
    }
  }
  TRACE_FUNC_EXIT();
}

MVOID MWInfo::initImgStreamInfo(
    ID_STREAM id,
    const std::vector<std::shared_ptr<IImageStreamInfo>>& infos,
    MUINT32 sensorID) {
  TRACE_FUNC_ENTER();
  std::list<std::pair<StreamId_T, MSize>> hwDispIds;
  std::list<std::pair<StreamId_T, MSize>> hwEncodeIds;
  std::unordered_map<StreamId_T, MINT64> profileMap;
  std::list<std::pair<StreamId_T, MSize>> otherIds;
  IO_DIR dir = getDirFromStream(id);
  for (auto&& info : infos) {
    if (info != NULL) {
      MUINT32 usage = info->getUsageForAllocator();
      StreamId_T sId = info->getStreamId();
      MSize streamSize = info->getImgSize();
      int64_t dynamicRangeProfile = info->getDynamicRangeProfile();

      MBOOL isUnknown = true;
      mImgStreamInfoMap[id].push_back(info);
      mImgStreamIDMap[sId].set(dir, id);
      profileMap[sId] = dynamicRangeProfile;
      if (info->getPhysicalCameraId() >= 0) {
        mAppStreamInfoMap[sId].mImageType = IMG_TYPE_PHYSICAL;
        mAppStreamInfoMap[sId].mImageSize = streamSize;
        mAppStreamInfoMap[sId].mDynamicRangeProfile = dynamicRangeProfile;
        isUnknown = false;
      }

      if (sId == NSCam::eSTREAMID_IMAGE_PIPE_YUV_JPEG_00) {
        mAppStreamInfoMap[sId].mImageType = IMG_TYPE_VSS;
        mAppStreamInfoMap[sId].mImageSize = streamSize;
        mCpuTouchStreams.insert(sId);
        mAppStreamInfoMap[sId].mDynamicRangeProfile = dynamicRangeProfile;
        isUnknown = false;
      }

      if (sId == NSCam::eSTREAMID_IMAGE_PIPE_YUV_THUMBNAIL_00) {
        mAppStreamInfoMap[sId].mImageType = IMG_TYPE_THUMBNAIL;
        mCpuTouchStreams.insert(sId);
        mAppStreamInfoMap[sId].mDynamicRangeProfile = dynamicRangeProfile;
        isUnknown = false;
      }

      if (mDispStreamId != -1 && sId == mDispStreamId) {
        hwDispIds.push_back(std::make_pair(sId, streamSize));
        isUnknown = false;
      }
      if (usage & mcam::eBUFFER_USAGE_HW_VIDEO_ENCODER) {
        hwEncodeIds.push_back(std::make_pair(sId, streamSize));
        isUnknown = false;
      }

      if (isUnknown) {
        otherIds.push_back(std::make_pair(sId, streamSize));
      }
    }
  }

  auto getUnOccupiedID = [&](std::list<std::pair<StreamId_T, MSize>>& idList,
                             std::unordered_map<StreamId_T, MINT64>& profileMap,
                             StreamId_T& out, MSize& size,
                             int64_t& profile) -> bool {
    for (auto&& id : idList) {
      if (mAppStreamInfoMap.count(id.first) == 0) {
        out = id.first;
        size = id.second;
        if (profileMap.count(id.first)) {
          profile = profileMap.find(id.first)->second;
        }
        return true;
      }
    }
    return false;
  };

  // Record -> Display -> Unknown
  StreamId_T sID = (StreamId_T)(-1);
  MSize streamSize, dispSize, recSize;
  MBOOL hasRecord = false;
  int64_t profile;
  for (auto && recordId : hwEncodeIds) {
    if (getUnOccupiedID(hwEncodeIds, profileMap, sID, streamSize, profile)) {
      mAppStreamInfoMap[sID].mImageType = IMG_TYPE_RECORD;
      mAppStreamInfoMap[sID].mImageSize = streamSize;
      mAppStreamInfoMap[sID].mDynamicRangeProfile = profile;
      recSize = streamSize;
      hasRecord = true;
      if (mDropAppRec && dir == IO_DIR_OUT) {
        dropIDStreams.insert(sID);
      }
    }
  }

  if (getUnOccupiedID(hwDispIds, profileMap, sID, streamSize, profile)) {
    mAppStreamInfoMap[sID].mImageType = IMG_TYPE_DISPLAY;
    mAppStreamInfoMap[sID].mImageSize = streamSize;
    mAppStreamInfoMap[sID].mDynamicRangeProfile = profile;
    dispSize = streamSize;
  }
  // From Unknown type to parse vss buffer
  if (hasRecord) {
    for (auto&& id : otherIds) {
      const auto& profile = profileMap[id.first];
      if (id.second.w <= recSize.w && id.second.w >= dispSize.w &&
          id.second.h <= recSize.h && id.second.h >= dispSize.h) {
        mAppStreamInfoMap[id.first].mImageType = IMG_TYPE_VSS;
        mAppStreamInfoMap[sID].mImageSize = streamSize;
        mCpuTouchStreams.insert(id.first);
        mAppStreamInfoMap[id.first].mDynamicRangeProfile = profile;
      }
    }
  }
  TRACE_FUNC_EXIT();
}

MSize toUnion(const MSize& src, const MSize& newS) {
  return MSize(std::max<MUINT32>(src.w, newS.w),
               std::max<MUINT32>(src.h, newS.h));
}

MVOID MWInfo::initOutSrcMapping(const NSCam::v3::P2Common::UsageHint& usage) {
  TRACE_FUNC_ENTER();
  MY_LOGF_IF(usage.mGroupInMap.empty(), "P2Usage mResizedRawMap is empty!!");

  ID_IMG f0ID = NO_IMG;
  ID_IMG extF0ID = NO_IMG;
  MSize f0Size, extF0Size;
  for (const auto& it : usage.mGroupInMap) {
    GroupInID group;
    group.mF0 = toMirrorImgID(it.second.mF0.mID, IO_DIR_IN);
    group.mF1 = toMirrorImgID(it.second.mF1.mID, IO_DIR_IN);
    group.mME0 = toMirrorImgID(it.second.mME0.mID, IO_DIR_IN);
    group.mExtF0 = toMirrorImgID(it.second.mExtF0.mID, IO_DIR_IN);
    group.mExtF1 = toMirrorImgID(it.second.mExtF1.mID, IO_DIR_IN);
    group.mExtME0 = toMirrorImgID(it.second.mExtME0.mID, IO_DIR_IN);
    mGroupInIDs[it.first] = group;

    f0ID    = (f0ID == NO_IMG) ? group.mF0 : f0ID;
    extF0ID = (extF0ID == NO_IMG) ? group.mExtF0 : extF0ID;
    f0Size    = toUnion(f0Size, it.second.mF0.mP2Size);
    extF0Size = toUnion(extF0Size, it.second.mExtF0.mP2Size);
  }
  MY_LOGD("mirror src F0(%s, %dx%d) extF0(%s, %dx%d)",
          mirrorToName(f0ID), f0Size.w, f0Size.h,
          mirrorToName(extF0ID), extF0Size.w, extF0Size.h);

#if OUT_SRC_MAPPING_BY_USER
  for (const auto& it : usage.mOutSrcMap) {
    ID_IMG in = toMirrorImgID(it.second, IO_DIR_IN);
    MY_P2_ASSERT(isValidID(in), "Out ImgID not valid! 0x%09" PRIx64, it.second);
    mOutSrcMirrorMap[it.first] = in;
  }
#else
  for (const auto& it : mImgStreamInfoMap) {
    IO_DIR dir = getDirFromStream(it.first);
    if (dir == IO_DIR_OUT) {
      for (const auto& info : it.second) {
        MSize s = info->getImgSize();
        if (!!extF0Size && s.size() > f0Size.size()) {
          mOutSrcMirrorMap[info->getStreamId()] = extF0ID;
        } else {
          mOutSrcMirrorMap[info->getStreamId()] = f0ID;
        }
      }
    }
  }
#endif

  TRACE_FUNC_EXIT();
}

std::vector<std::shared_ptr<IMetaStreamInfo>> MWInfo::findStreamInfo(
    ID_META id) const {
  auto it = mMetaInfoMap.find(id);
  return (it != mMetaInfoMap.end())
             ? it->second
             : std::vector<std::shared_ptr<IMetaStreamInfo>>();
}

std::vector<std::shared_ptr<IImageStreamInfo>> MWInfo::findStreamInfo(
    ID_STREAM id) const {
  auto it = mImgStreamInfoMap.find(id);
  return (it != mImgStreamInfoMap.end())
             ? it->second
             : std::vector<std::shared_ptr<IImageStreamInfo>>();
}

MBOOL MWInfo::hasMeta(ID_META id) const {
  auto&& it = mMetaInfoMap.find(id);
  return it != mMetaInfoMap.end() && it->second.size();
}

MBOOL MWInfo::hasImgStream(ID_STREAM id) const {
  auto&& it = mImgStreamInfoMap.find(id);
  return it != mImgStreamInfoMap.end() && it->second.size();
}

#include "P2_DebugControl.h"
#define P2_CLASS_TAG MWMeta
#define P2_TRACE TRACE_MW_META
#include "P2_LogHeader.h"

MWMeta::MWMeta(const ILog& log,
               const std::shared_ptr<P2DebugData>& p2Dbg,
               const P2Pack& p2Pack,
               const std::shared_ptr<MWFrame>& frame,
               const StreamId_T& streamID,
               IO_DIR dir,
               const META_INFO& info, MBOOL forceNull)
    : P2Meta(log, p2Dbg, p2Pack, info.id),
      mMWFrame(frame),
      mReleaseToken(frame != NULL ? frame->getReleaseToken() : NULL),
      mStreamID(streamID),
      mDir(dir),
      mStatus(IO_STATUS_INVALID),
      mMetadata(NULL),
      mLockedMetadata(NULL),
      mMetadataCopy(NULL) {
  TRACE_S_FUNC_ENTER_2(mLog);
  P2_CAM_TRACE_BEGIN(TRACE_ADVANCED, "acquireMeta");
  mStreamBuffer = mMWFrame->acquireMetaStream(mStreamID);
  if (mStreamBuffer != NULL) {
    mLockedMetadata = mMWFrame->acquireMeta(mStreamBuffer, mDir);
  }
  P2_CAM_TRACE_END(TRACE_ADVANCED);
  if (mLockedMetadata != NULL) {
    if (dir == IO_DIR_IN && (info.flag & IO_FLAG_COPY)) {
      mMetadataCopy = new IMetadata();
      *mMetadataCopy = *mLockedMetadata;
      mMetadata = mMetadataCopy;
    } else {
      mMetadata = mLockedMetadata;
    }
    mStatus = IO_STATUS_READY;
    TRACE_S_FUNC(mLog, "meta=%p count= %d", mMetadata, mMetadata->count());
  }
  TRACE_S_FUNC_EXIT_2(mLog);
}

MWMeta::~MWMeta() {
  TRACE_S_FUNC_ENTER_2(
      mLog, "name(%s), count(%d), shareCount(%d)",
      (mStreamBuffer != NULL) ? mStreamBuffer->getName() : "??",
      (mLockedMetadata != NULL) ? mLockedMetadata->count() : -1,
      mSharedCopyMeta ? mSharedCopyMeta->count() : -1);
  if (mSharedCopyMeta && mLockedMetadata) {
    P2_CAM_TRACE_NAME(TRACE_ADVANCED, "~MWMeta->copyShareMeta");
    *mLockedMetadata = *mSharedCopyMeta;
    mSharedCopyMeta = NULL;
  }
  if (mP2Debug && getMetaInfo(mMetaID).mirror == IN_P1_HAL) {
    INdd* ndd = NSCam::TuningUtils::INdd::getInstance();
    if (ndd && ndd->is_enable_ndd()) {
      if (mLockedMetadata != NULL) {
        ndd->dump_buffer(*mLockedMetadata);
      } else {
        MY_LOGW("mLockedMetadata is NULL");
      }
    }
  }
  P2_CAM_TRACE_BEGIN(TRACE_ADVANCED, "~MWMeta->releaseMeta");
  MWFrame::releaseMeta(mReleaseToken, mStreamBuffer, mLockedMetadata);
  mMetadata = mLockedMetadata = NULL;
  MWFrame::releaseMetaStream(mReleaseToken, mStreamBuffer, mDir, mStatus);
  mStreamBuffer = NULL;
  P2_CAM_TRACE_END(TRACE_ADVANCED);
  if (mMWFrame != NULL) {
    mMWFrame->notifyRelease();
    mMWFrame.reset();
  }

  if (mMetadataCopy != NULL) {
    P2_CAM_TRACE_BEGIN(TRACE_ADVANCED, "~MWMeta->freeCopyMeta");
    delete mMetadataCopy;
    mMetadataCopy = NULL;
    P2_CAM_TRACE_END(TRACE_ADVANCED);
  }
  TRACE_S_FUNC_EXIT_2(mLog);
}

std::shared_ptr<IMetadata> MWMeta::getSharedMeta() {
  TRACE_S_FUNC_ENTER_2(mLog);
  if (!mSharedCopyMeta) {
    mSharedCopyMeta = std::make_shared<IMetadata>();
    mMetadata = mSharedCopyMeta.get();
  } else {
    MY_LOGW("(%s) getSharedMeta twice!",
        (mStreamBuffer != NULL) ? mStreamBuffer->getName() : "??");
  }
  TRACE_S_FUNC_EXIT_2(mLog);
  return mSharedCopyMeta;
}

StreamId_T MWMeta::getStreamID() const {
  return mStreamID;
}

MBOOL MWMeta::isValid() const {
  return (mMetadata != NULL);
}

IO_DIR MWMeta::getDir() const {
  return mDir;
}

MVOID MWMeta::updateResult(MBOOL result) {
  TRACE_S_FUNC_ENTER_2(mLog);
  if ((mDir & IO_DIR_OUT) && mStatus != IO_STATUS_INVALID) {
    mStatus = result ? IO_STATUS_OK : IO_STATUS_ERROR;
  }
  TRACE_S_FUNC_EXIT_2(mLog);
}

IMetadata* MWMeta::getIMetadataPtr() const {
  return mMetadata;
}

IMetadata::IEntry MWMeta::getEntry(MUINT32 tag) const {
  IMetadata::IEntry entry;
  if (mMetadata) {
    entry = mMetadata->entryFor(tag);
  }
  return entry;
}

MBOOL MWMeta::setEntry(MUINT32 tag, const IMetadata::IEntry& entry) {
  MBOOL ret = MFALSE;
  if (mMetadata) {
    ret = (mMetadata->update(tag, entry) == 0);
  }
  return ret;
}

MVOID MWMeta::detach() {
  TRACE_S_FUNC_ENTER(mLog, "name(%s)",
                     (mStreamBuffer != NULL) ? mStreamBuffer->getName() : "??");
  if (mMWFrame != NULL) {
    mMWFrame->preReleaseMetaStream(mStreamBuffer, mDir);
    mMWFrame->notifyRelease();
    mMWFrame.reset();
  }
  TRACE_S_FUNC_EXIT(mLog);
}

#include "P2_DebugControl.h"
#define P2_CLASS_TAG MWCBMeta
#define P2_TRACE TRACE_MW_CB_META
#include "P2_LogHeader.h"

MWCBMeta::MWCBMeta(const ILog& log,
               const std::shared_ptr<P2DebugData>& p2Dbg,
               const P2Pack& p2Pack,
               const std::shared_ptr<MWFrame>& frame,
               const StreamId_T& streamID,
               IO_DIR dir,
               const META_INFO& info, MBOOL forceNull)
    : P2Meta(log, p2Dbg, p2Pack, info.id),
      mMWFrame(frame),
      mReleaseToken(frame != NULL ? frame->getReleaseToken() : NULL),
      mStreamID(streamID),
      mDir(dir),
      mStatus(IO_STATUS_INVALID),
      mCBMetaHolder(std::make_shared<P2CBMetaHandler>()),
      mLockedMetadata(NULL) {
  TRACE_S_FUNC_ENTER_2(mLog);
  mStreamBuffer = mMWFrame->acquireMetaStream(mStreamID, forceNull);
  if (mStreamBuffer != NULL && mCBMetaHolder) {
    auto cb = [this, dir, info] () {
      this->mLockedMetadata =
          this->mMWFrame->acquireMeta(this->mStreamBuffer, this->mDir);
      if (this->mLockedMetadata != NULL) {
        this->mCBMetaHolder->mMetadataPtr = this->mLockedMetadata;
        this->mStatus = IO_STATUS_READY;
        TRACE_S_FUNC(mLog, "meta=%p count= %d",
                     this->mCBMetaHolder->mMetadataPtr,
                     this->mCBMetaHolder->mMetadataPtr->count());
      }
      if (this->mStreamBuffer->hasStatus(STREAM_BUFFER_STATUS::ERROR)) {
        this->mStatus = IO_STATUS_ERROR;
      }
      return this->mStatus != IO_STATUS_ERROR;
    };
    mCBMetaHolder->setAcquireCB(std::move(cb));

    auto tsCB = [this] (MUINT32 sensorID,
     NSCam::Feature::P2Util::P1TSInfo& p1TSInfo) {
      return this->mMWFrame->getTimestamp(sensorID, p1TSInfo);
    };
    mCBMetaHolder->setAcquireCBTimestamp(std::move(tsCB));

    TRACE_FUNC("mCBMetaHolder: PrepareMWCallback(%s)",
      (mCBMetaHolder->isValid()) ? "HAS Meta CB" : "NO CB");
  }
  TRACE_S_FUNC_EXIT_2(mLog);
}

MWCBMeta::~MWCBMeta() {
  TRACE_S_FUNC_ENTER_2(
      mLog, "name(%s), count(%d), shareCount(%d)",
      (mStreamBuffer != NULL) ? mStreamBuffer->getName() : "??",
      (mLockedMetadata != NULL) ? mLockedMetadata->count() : -1,
      mSharedCopyMeta ? mSharedCopyMeta->count() : -1);
  if (mSharedCopyMeta && mLockedMetadata) {
    P2_CAM_TRACE_NAME(TRACE_ADVANCED, "~MWCBMeta->copyShareMeta");
    *mLockedMetadata = *mSharedCopyMeta;
    mSharedCopyMeta = NULL;
  }
  if (mP2Debug && getMetaInfo(mMetaID).mirror == IN_P1_HAL) {
    INdd* ndd = NSCam::TuningUtils::INdd::getInstance();
    if (ndd && ndd->is_enable_ndd()) {
      if (mLockedMetadata != NULL) {
          ndd->dump_buffer(*mLockedMetadata);
      } else {
        MY_LOGW("mLockedMetadata is NULL");
      }
    }
  }
  P2_CAM_TRACE_BEGIN(TRACE_ADVANCED, "~MWCBMeta->releaseMeta");
  MWFrame::releaseMeta(mReleaseToken, mStreamBuffer, mLockedMetadata);
  mLockedMetadata = NULL;
  MWFrame::releaseMetaStream(mReleaseToken, mStreamBuffer, mDir, mStatus);
  mStreamBuffer = NULL;
  P2_CAM_TRACE_END(TRACE_ADVANCED);
  if (mMWFrame != NULL) {
    mMWFrame->notifyRelease();
    mMWFrame.reset();
  }

  mCBMetaHolder = nullptr;
  TRACE_S_FUNC_EXIT_2(mLog);
}

std::shared_ptr<IMetadata> MWCBMeta::getSharedMeta() {
  TRACE_S_FUNC_ENTER_2(mLog);
  if (!mSharedCopyMeta) {
    mSharedCopyMeta = std::make_shared<IMetadata>();
    mCBMetaHolder->mMetadataPtr = mSharedCopyMeta.get();
  } else {
    MY_LOGW("(%s) getSharedMeta twice!",
        (mStreamBuffer != NULL) ? mStreamBuffer->getName() : "??");
  }
  TRACE_S_FUNC_EXIT_2(mLog);
  return mSharedCopyMeta;
}

StreamId_T MWCBMeta::getStreamID() const {
  return mStreamID;
}

MBOOL MWCBMeta::isValid() const {
  return (mCBMetaHolder && mCBMetaHolder->isValid() &&
          mStatus != IO_STATUS_ERROR);
}

IO_DIR MWCBMeta::getDir() const {
  return mDir;
}

MVOID MWCBMeta::updateResult(MBOOL result) {
  TRACE_S_FUNC_ENTER_2(mLog);
  if ((mDir & IO_DIR_OUT) && mStatus != IO_STATUS_INVALID) {
    mStatus = result ? IO_STATUS_OK : IO_STATUS_ERROR;
  }
  TRACE_S_FUNC_EXIT_2(mLog);
}

IMetadata* MWCBMeta::getIMetadataPtr() const {
  if (!mCBMetaHolder->isAcquired() &&
     (mCBMetaHolder->mMetadataPtr == nullptr)) {
    mCBMetaHolder->doAcquire();
    TRACE_FUNC("MWCBMeta(%p) : First acquire!", mCBMetaHolder->mMetadataPtr);
  }
  return mCBMetaHolder->mMetadataPtr;
}

IMetadata::IEntry MWCBMeta::getEntry(MUINT32 tag) const {
  IMetadata::IEntry entry;
  if (mCBMetaHolder->mMetadataPtr) {
    return mCBMetaHolder->mMetadataPtr->entryFor(tag);
  } else {
    MY_LOGE("MWCBMeta(tag(%d)) : GET Entry error!", tag);
    return entry;
  }
}

MBOOL MWCBMeta::setEntry(MUINT32 tag, const IMetadata::IEntry& entry) {
  MBOOL ret = MFALSE;
  if (mCBMetaHolder->mMetadataPtr) {
    ret = (mCBMetaHolder->mMetadataPtr->update(tag, entry) == 0);
    if (!ret) {
      MY_LOGE("MWCBMeta(ID(%p))(tag(%d)) : SET Entry error!",
              mCBMetaHolder->mMetadataPtr, tag);
    }
  } else {
    MY_LOGE("MWCBMeta NULL when setEntry!");
  }
  return ret;
}

MVOID MWCBMeta::detach() {
  TRACE_S_FUNC_ENTER(mLog, "name(%s)",
                     (mStreamBuffer != NULL) ? mStreamBuffer->getName() : "??");
  if (mMWFrame != NULL) {
    mMWFrame->preReleaseMetaStream(mStreamBuffer, mDir);
    mMWFrame->notifyRelease();
    mMWFrame.reset();
  }
  TRACE_S_FUNC_EXIT(mLog);
}

std::shared_ptr<P2CBMetaHandler> MWCBMeta::getCBMetaHandler() const {
  return mCBMetaHolder;
}

#include "P2_DebugControl.h"
#define P2_CLASS_TAG MWImg
#define P2_TRACE TRACE_MW_IMG
#include "P2_LogHeader.h"

MWImg::MWImg(const ILog& log,
             const std::shared_ptr<P2DebugData>& p2Dbg,
             const P2Pack& p2Pack,
             const std::shared_ptr<MWStream>& stream,
             const std::vector<std::shared_ptr<mcam::IImageBuffer>>& buffers,
             IMG_TYPE type,
             ID_IMG src,
             const IMG_INFO& info,
             MUINT32 debugIndex,
             const P2AppStreamInfo& appStreamInfo)
    : P2Img(log, p2Dbg, p2Pack, info.id, debugIndex, type),
      mMWStream(stream),
      mImageBuffers(buffers),
      mSrcID(src),
      mAppStreamInfo(appStreamInfo) {
  TRACE_S_FUNC_ENTER_2(mLog);
  if (mMWStream != NULL && mImageBuffers.size()) {
    size_t size = mImageBuffers.size();
    mImageBufferPtrs.resize(size, NULL);
    for (size_t i = 0; i < size; ++i) {
      mImageBufferPtrs[i] = mImageBuffers[i].get();
    }
    mFirstImageBuffer = mImageBuffers[0];

    mTransform = mMWStream->getTransform();
    mUsage = mMWStream->getUsage();
    mDir = mMWStream->getDir();
  }
  TRACE_S_FUNC(log,
               "sID=0x%09" PRIx64
               ", id/name(%d/%s), #Buf(%zu), trans(%d), dir(%d), src(%d/%s)",
               (mMWStream != NULL) ? mMWStream->getStreamID() : 0xfffffff,
               info.id, info.name.c_str(), mImageBuffers.size(), mTransform,
               mDir, mSrcID, mirrorToName(mSrcID));
  TRACE_S_FUNC_EXIT_2(mLog);
}

MWImg::~MWImg() {
  TRACE_S_FUNC_ENTER_2(mLog);
  processPlugin();
  P2_CAM_TRACE_BEGIN(TRACE_ADVANCED, "~MWImg->releaseImage");
  MY_S_LOGI_IF(
      mLog.getLogLevel(), mLog,
      "release Img 0x%09" PRIx64 ", type(%s), name(%s), time(%" PRId64 ")",
      mMWStream->getStreamID(), ImgType2Name(mType), getHumanName(),
      (mFirstImageBuffer != NULL) ? mFirstImageBuffer->getTimestamp() : -1);
  MWFrame::releaseImage(mMWStream->getReleaseToken(), mImageBuffers);
  P2_CAM_TRACE_END(TRACE_ADVANCED);
  mFirstImageBuffer = NULL;
  mImageBufferPtrs.clear();
  mImageBuffers.clear();
  mMWStream = NULL;
  if (isDisplay()) {
    P2_CAM_TRACE_ASYNC_END(TRACE_DEFAULT, "P2Disp",
      getMWFrameNo());
  }
  TRACE_S_FUNC_EXIT_2(mLog);
}

MBOOL MWImg::isValid() const {
  return (mFirstImageBuffer != NULL);
}

IO_DIR MWImg::getDir() const {
  return mDir;
}

MVOID MWImg::registerPlugin(
    const std::list<std::shared_ptr<P2ImgPlugin>>& plugin) {
  TRACE_S_FUNC_ENTER_2(mLog);
  mPlugin = plugin;
  TRACE_S_FUNC_EXIT_2(mLog);
}

MVOID MWImg::updateResult(MBOOL result) {
  TRACE_S_FUNC_ENTER_2(mLog);
  if (mMWStream != NULL) {
    mMWStream->updateResult(result);
  }
  TRACE_S_FUNC_EXIT_2(mLog);
}

MVOID MWImg::updateVRTimestamp(MUINT32 count) {
  TRACE_S_FUNC_ENTER_2(mLog);
  updateGralloc_VRInfo(mLog, mFirstImageBuffer, mImageBufferPtrs, count);
  TRACE_S_FUNC_EXIT_2(mLog);
}

mcam::IImageBuffer* MWImg::getIImageBufferPtr() const {
  return mFirstImageBuffer.get();
}

std::vector<mcam::IImageBuffer*> MWImg::getIImageBufferPtrs() const {
  return mImageBufferPtrs;
}

MUINT32 MWImg::getIImageBufferPtrsCount() const {
  return mImageBufferPtrs.size();
}

MUINT32 MWImg::getTransform() const {
  return mTransform;
}

MUINT32 MWImg::getUsage() const {
  return mUsage;
}

MVOID MWImg::detach() {
  TRACE_S_FUNC_ENTER(mLog, "name=%s", getHumanName());
  mMWStream->detach();
  TRACE_S_FUNC_EXIT(mLog);
}

IMG_TYPE MWImg::getImgType() const {
  return mType;
}

ID_IMG MWImg::getSrcMirrorID() const {
  return mSrcID;
}

MBOOL MWImg::isCapture() const {
  return !(mUsage & (mcam::eBUFFER_USAGE_HW_COMPOSER |
                     mcam::eBUFFER_USAGE_HW_VIDEO_ENCODER));
}

MVOID MWImg::processPlugin() const {
  TRACE_S_FUNC_ENTER_2(mLog);
  if (mMWStream->isStatusValid()) {
    for (auto plugin : mPlugin) {
      plugin->onPlugin(this);
    }
  }
  TRACE_S_FUNC_EXIT_2(mLog);
}

P2AppStreamInfo MWImg::getAppStreamInfo() const {
  return mAppStreamInfo;
}

#include "P2_DebugControl.h"
#define P2_CLASS_TAG MWCBImg
#define P2_TRACE TRACE_MW_CB_IMG
#include "P2_LogHeader.h"

MWCBImg::MWCBImg(const ILog& log,
             const std::shared_ptr<P2DebugData>& p2Dbg,
             const P2Pack& p2Pack,
             const std::shared_ptr<MWStream>& stream,
             ID_IMG src,
             const IMG_INFO& info,
             MUINT32 debugIndex,
             const P2AppStreamInfo& appStreamInfo,
             MBOOL needSWRW)
    : P2Img(log, p2Dbg, p2Pack, info.id, debugIndex, IMG_TYPE_EXTRA),
      mMWStream(stream),
      mCBHolder(std::make_shared<P2CBHandler>()),
      mSrcID(src),
      mAppStreamInfo(appStreamInfo) {
  TRACE_S_FUNC_ENTER_2(mLog);
  if (mMWStream != NULL && mCBHolder) {
    auto cb = [this, info, needSWRW] () {
      // 1. acquire heap first
      if (this->mMWStream->isCBValid()) {
        this->mMWStream->getHeapSettingCB()();
      } else {
        MY_LOGW("HeapSetting CB lost");
      }
      MBOOL hasError = false;
      const auto& streamBuffer = this->mMWStream->getStreamBuffer();
      hasError = streamBuffer->hasStatus(STREAM_BUFFER_STATUS::ERROR);
      // 2. acquireBuffers from heap & fill back to CBImg
      std::vector<std::shared_ptr<mcam::IImageBuffer>> imgBufs =
        this->mMWStream->acquireBuffers(info.id,
                                        info.mirror,
                                        needSWRW);
      if (imgBufs.size()) {
        TRACE_FUNC("CBHolder: Acquirebuffer succeeds!");
        size_t size = imgBufs.size();
        this->mImageBuffers = imgBufs;
        this->mFirstImageBuffer = imgBufs[0];
        if (!hasError) {
          // Not fill in imgbuffer in sfp
          this->mCBHolder->mImageBufferPtrs.resize(size, NULL);
          for (size_t i = 0; i < size; ++i) {
            this->mCBHolder->mImageBufferPtrs[i] =
                                        imgBufs[i].get();
          }
        }
        TRACE_FUNC("CBHolder: acquirebuffer:shard_s(%zu)/first(%p)/raw(%zu)",
                                      this->mImageBuffers.size(),
                                      this->mFirstImageBuffer.get(),
                                      this->mCBHolder->mImageBufferPtrs.size());
      }
      return !hasError;
    };
    mCBHolder->setAcquireCB(std::move(cb));
    TRACE_FUNC("CBHolder: PrepareMWCallback(%s)", (mCBHolder->isValid()) ?
                                                "HASCB" : "NO CB");
    prepareCBHolder();
  }
  mTransform = mMWStream->getTransform();
  mUsage = mMWStream->getUsage();
  mDir = mMWStream->getDir();

  TRACE_S_FUNC(log,
               "sID=0x%09" PRIx64
               ", id/name(%d/%s), #Buf(%zu), trans(%d), dir(%d), src(%d/%s)",
               (mMWStream != NULL) ? mMWStream->getStreamID() : 0xfffffff,
               info.id, info.name.c_str(), mImageBuffers.size(), mTransform,
               mDir, mSrcID, mirrorToName(mSrcID));
  TRACE_S_FUNC_EXIT_2(mLog);
}

MWCBImg::~MWCBImg() {
  TRACE_S_FUNC_ENTER_2(mLog);
  processPlugin();
  P2_CAM_TRACE_BEGIN(TRACE_ADVANCED, "~MWCBImg->releaseImage");
  MY_S_LOGI_IF(
      mLog.getLogLevel(), mLog,
      "release MWCBImg 0x%09" PRIx64 ", name(%s), time(%" PRId64 ")",
      mMWStream->getStreamID(), getHumanName(),
      (mFirstImageBuffer != NULL) ? mFirstImageBuffer->getTimestamp() : -1);
  MWFrame::releaseImage(mMWStream->getReleaseToken(), mImageBuffers);
  P2_CAM_TRACE_END(TRACE_ADVANCED);
  mFirstImageBuffer = NULL;
  mCBHolder = nullptr;
  mImageBuffers.clear();
  mMWStream = NULL;

  TRACE_S_FUNC_EXIT_2(mLog);
}

MBOOL MWCBImg::isValid() const {
  return (mFirstImageBuffer != NULL) ||
          (mCBHolder && mCBHolder->isValid());
}

IO_DIR MWCBImg::getDir() const {
  return mDir;
}

MVOID MWCBImg::registerPlugin(
    const std::list<std::shared_ptr<P2ImgPlugin>>& plugin) {
  TRACE_S_FUNC_ENTER_2(mLog);
  mPlugin = plugin;
  TRACE_S_FUNC_EXIT_2(mLog);
}

MVOID MWCBImg::updateResult(MBOOL result) {
  TRACE_S_FUNC_ENTER_2(mLog);
  if (mMWStream != NULL) {
    mMWStream->updateResult(result);
  }
  TRACE_S_FUNC_EXIT_2(mLog);
}

MVOID MWCBImg::updateVRTimestamp(MUINT32 count) {
  TRACE_S_FUNC_ENTER_2(mLog);
  (void) count;
  TRACE_S_FUNC_EXIT_2(mLog);
}

mcam::IImageBuffer* MWCBImg::getIImageBufferPtr() const {
  if (!mCBHolder->isAcquired() && (mFirstImageBuffer == NULL)) {
    mCBHolder->doAcquire();
  }
  return mFirstImageBuffer.get();
}

std::vector<mcam::IImageBuffer*> MWCBImg::getIImageBufferPtrs() const {
  if (!mCBHolder->isAcquired() && (mCBHolder->mImageBufferPtrs.empty())) {
    mCBHolder->doAcquire();
  }
  return mCBHolder->mImageBufferPtrs;
}

MUINT32 MWCBImg::getIImageBufferPtrsCount() const {
  return mCBHolder->mP2ImgInfo.mBufferCount;
}

MUINT32 MWCBImg::getTransform() const {
  return mTransform;
}

MUINT32 MWCBImg::getUsage() const {
  return mUsage;
}

MVOID MWCBImg::detach() {
  TRACE_S_FUNC_ENTER(mLog, "name=%s", getHumanName());
  mMWStream->detach();
  TRACE_S_FUNC_EXIT(mLog);
}

ID_IMG MWCBImg::getSrcMirrorID() const {
  return mSrcID;
}

MBOOL MWCBImg::isCapture() const {
  return MFALSE;
}

MVOID MWCBImg::processPlugin() const {
  TRACE_S_FUNC_ENTER_2(mLog);
  if (mMWStream->isStatusValid()) {
    for (auto plugin : mPlugin) {
      plugin->onPlugin(this);
    }
  }
  TRACE_S_FUNC_EXIT_2(mLog);
}

MVOID MWCBImg::prepareCBHolder() {
  auto mStreamBuffer = mMWStream->getStreamBuffer();
  if (mStreamBuffer != NULL) {
    const NSCam::ImageBufferInfo& bufInfo =
      mStreamBuffer->getStreamInfo()->getImageBufferInfo();
    mCBHolder->mP2ImgInfo.mSize = MSize(bufInfo.imgWidth,
                                        bufInfo.imgHeight);
    mCBHolder->mP2ImgInfo.mFmt = bufInfo.imgFormat;
    mCBHolder->mP2ImgInfo.mBufferCount = bufInfo.count;
    TRACE_FUNC("mwcb sz(%dx%d), Fmt(%d), Count(%d)",
                                  mCBHolder->mP2ImgInfo.mSize.w,
                                  mCBHolder->mP2ImgInfo.mSize.h,
                                  mCBHolder->mP2ImgInfo.mFmt,
                                  mCBHolder->mP2ImgInfo.mBufferCount);
  } else {
    mCBHolder->mIsStreamBufferValid = MFALSE;
  }
}

P2AppStreamInfo MWCBImg::getAppStreamInfo() const {
  return mAppStreamInfo;
}

MVOID MWCBImg::setImgSize(const MSize& size) {
  mCBHolder->mP2ImgInfo.mSize = size;
}


NSCam::EImageFormat MWCBImg::getImgFormat() const {
  // (TODO)
  return (NSCam::EImageFormat) mCBHolder->mP2ImgInfo.mFmt;
}

MSize MWCBImg::getImgSize() const {
  // (TODO)
  return mCBHolder->mP2ImgInfo.mSize;
}

std::shared_ptr<P2CBHandler> MWCBImg::getCBHandler() const {
  return mCBHolder;
}

#include "P2_DebugControl.h"
#define P2_CLASS_TAG MWAppCBImg
#define P2_TRACE TRACE_MW_APP_CB_IMG
#include "P2_LogHeader.h"

MWAppCBImg::MWAppCBImg(const ILog& log,
             const std::shared_ptr<P2DebugData>& p2Dbg,
             const P2Pack& p2Pack,
             const std::shared_ptr<MWStream>& stream,
             const StreamId_T& streamID,
             IO_DIR dir,
             const std::list<ID_IMG>& imgIDs,
             MBOOL forceNull,
             IMG_TYPE type,
             ID_IMG src,
             const IMG_INFO& info,
             MUINT32 debugIndex,
             const P2AppStreamInfo& appStreamInfo,
             MBOOL needSWRW)
    : P2Img(log, p2Dbg, p2Pack, info.id, debugIndex, type),
      mMWStream(stream),
      mAppCBHolder(std::make_shared<P2AppCBHandler>()),
      mSrcID(src),
      mAppStreamInfo(appStreamInfo) {
  TRACE_S_FUNC_ENTER_2(mLog);
  auto sInfo = mMWStream->getStreamInfo();
  if (!sInfo) {
    MY_LOGF("StreamInfoSets doesn't contain sID=0x%09" PRIx64 "", streamID);
  }
  if (mAppCBHolder) {
    auto cb = [this, imgIDs, forceNull, info, needSWRW] () {
      TRACE_FUNC("AppCBImg: Start callback function!");
      // 1. generate mwstream (acquire imgStream & heap)
      this->mMWStream->realConstruct(imgIDs, MWStream::ALL_LATER, forceNull);
      TRACE_FUNC("AppCBImg: Create MWStream succeeds!");
      const auto& streamBuffer = this->mMWStream->getStreamBuffer();
      MBOOL hasError = (streamBuffer == NULL) ? MTRUE :
                        streamBuffer->hasStatus(STREAM_BUFFER_STATUS::ERROR);
      // 2. acquireBuffers from heap & fill back to CBImg
      this->mImageBuffers = this->mMWStream->acquireBuffers(
                              info.id, info.mirror, needSWRW);
      if (this->mImageBuffers.size()) {
        TRACE_FUNC("AppCBImg: Acquire record buffer succeeds!");
        size_t size = this->mImageBuffers.size();
        this->mFirstImageBuffer = this->mImageBuffers[0];
        if (!hasError) {
          // Not fill in imgbuffer in sfp
          this->mAppCBHolder->mImageBufferPtrs.resize(size, NULL);
          for (size_t i = 0; i < size; ++i) {
            this->mAppCBHolder->mImageBufferPtrs[i] =
                                        this->mImageBuffers[i].get();
          }
        }
        TRACE_FUNC("AppCBImg: acquire buffer:shard_s(%zu)/first(%p)/raw(%zu)",
                    this->mImageBuffers.size(),
                    this->mFirstImageBuffer.get(),
                    this->mAppCBHolder->mImageBufferPtrs.size());
      }
      return !hasError;
    };
    mAppCBHolder->setAcquireCB(std::move(cb));
    TRACE_FUNC("AppCBHolder: PrepareMWCallback(%s)", (mAppCBHolder->isValid()) ?
                                                "HASCB" : "NO CB");
    prepareAppCBHolder(sInfo->getImageBufferInfo());
  } else {
    MY_LOGF("AppCBHolder is not created!");
  }
  mTransform = sInfo->getTransform();
  mUsage = sInfo->getUsageForAllocator();
  mDir = dir;

  TRACE_S_FUNC(log,
               "sID=0x%09" PRIx64
               ", id/name(%d/%s), #Buf(%zu), trans(%d), dir(%d), src(%d/%s)",
               streamID,
               info.id, info.name.c_str(), mImageBuffers.size(), mTransform,
               mDir, mSrcID, mirrorToName(mSrcID));
  TRACE_S_FUNC_EXIT_2(mLog);
}

MWAppCBImg::~MWAppCBImg() {
  TRACE_S_FUNC_ENTER_2(mLog);
  processPlugin();
  P2_CAM_TRACE_BEGIN(TRACE_ADVANCED, "~MWAppCBImg->releaseImage");
  MY_S_LOGI_IF(
      mLog.getLogLevel(), mLog,
      "release MWAppCBImg 0x%09" PRIx64 ", name(%s), time(%" PRId64 ")",
      (mMWStream != NULL) ? mMWStream->getStreamID() : -1, getHumanName(),
      (mFirstImageBuffer != NULL) ? mFirstImageBuffer->getTimestamp() : -1);
  if (!mAppCBHolder->isAcquired()) {
    MY_LOGW("AppCBHolder is not acquired, drop and force to acquire buffer.");
    mAppCBHolder->doAcquire();
    if (mMWStream) mMWStream->updateResult(MFALSE);
  }
  MWFrame::releaseImage(mMWStream->getReleaseToken(), mImageBuffers);
  P2_CAM_TRACE_END(TRACE_ADVANCED);
  mFirstImageBuffer = NULL;
  mAppCBHolder = nullptr;
  mImageBuffers.clear();
  mMWStream = NULL;

  TRACE_S_FUNC_EXIT_2(mLog);
}

MBOOL MWAppCBImg::isValid() const {
  return (mFirstImageBuffer != NULL) ||
          (mAppCBHolder && mAppCBHolder->isValid());
}

IO_DIR MWAppCBImg::getDir() const {
  return mDir;
}

MVOID MWAppCBImg::registerPlugin(
    const std::list<std::shared_ptr<P2ImgPlugin>>& plugin) {
  TRACE_S_FUNC_ENTER_2(mLog);
  mPlugin = plugin;
  TRACE_S_FUNC_EXIT_2(mLog);
}

MVOID MWAppCBImg::updateResult(MBOOL result) {
  TRACE_S_FUNC_ENTER_2(mLog);
  if (mMWStream != NULL) {
    mMWStream->updateResult(result);
  }
  TRACE_S_FUNC_EXIT_2(mLog);
}

MVOID MWAppCBImg::updateVRTimestamp(MUINT32 count) {
  TRACE_S_FUNC_ENTER_2(mLog);
  (void) count;
  TRACE_S_FUNC_EXIT_2(mLog);
}

mcam::IImageBuffer* MWAppCBImg::getIImageBufferPtr() const {
  if (!mAppCBHolder->isAcquired() && (mFirstImageBuffer == NULL)) {
    mAppCBHolder->doAcquire();
  }
  return mFirstImageBuffer.get();
}

std::vector<mcam::IImageBuffer*> MWAppCBImg::getIImageBufferPtrs() const {
  if (!mAppCBHolder->isAcquired() && (mAppCBHolder->mImageBufferPtrs.empty())) {
    mAppCBHolder->doAcquire();
  }
  return mAppCBHolder->mImageBufferPtrs;
}

MUINT32 MWAppCBImg::getIImageBufferPtrsCount() const {
  return mAppCBHolder->mP2ImgInfo.mBufferCount;
}

MUINT32 MWAppCBImg::getTransform() const {
  return mTransform;
}

MUINT32 MWAppCBImg::getUsage() const {
  return mUsage;
}

MVOID MWAppCBImg::detach() {
  TRACE_S_FUNC_ENTER(mLog, "name=%s", getHumanName());
  if (mMWStream != NULL) {
    mMWStream->detach();
  }
  TRACE_S_FUNC_EXIT(mLog);
}

IMG_TYPE MWAppCBImg::getImgType() const {
  return mType;
}

ID_IMG MWAppCBImg::getSrcMirrorID() const {
  return mSrcID;
}

MBOOL MWAppCBImg::isCapture() const {
  return MFALSE;
}

MVOID MWAppCBImg::processPlugin() const {
  TRACE_S_FUNC_ENTER_2(mLog);
  if (mMWStream && mMWStream->isStatusValid()) {
    for (auto plugin : mPlugin) {
      plugin->onPlugin(this);
    }
  }
  TRACE_S_FUNC_EXIT_2(mLog);
}

MVOID MWAppCBImg::prepareAppCBHolder(const NSCam::ImageBufferInfo& bufInfo) {
  mAppCBHolder->mP2ImgInfo.mSize = MSize(bufInfo.imgWidth,
                                      bufInfo.imgHeight);
  mAppCBHolder->mP2ImgInfo.mFmt = bufInfo.imgFormat;
  mAppCBHolder->mP2ImgInfo.mBufferCount = bufInfo.count;
  TRACE_FUNC("mwcb sz(%dx%d), Fmt(%d), Count(%d)",
              mAppCBHolder->mP2ImgInfo.mSize.w,
              mAppCBHolder->mP2ImgInfo.mSize.h,
              mAppCBHolder->mP2ImgInfo.mFmt,
              mAppCBHolder->mP2ImgInfo.mBufferCount);
}

P2AppStreamInfo MWAppCBImg::getAppStreamInfo() const {
  return mAppStreamInfo;
}

MVOID MWAppCBImg::setImgSize(const MSize& size) {
  mAppCBHolder->mP2ImgInfo.mSize = size;
}


NSCam::EImageFormat MWAppCBImg::getImgFormat() const {
  return (NSCam::EImageFormat) mAppCBHolder->mP2ImgInfo.mFmt;
}

MSize MWAppCBImg::getImgSize() const {
  return mAppCBHolder->mP2ImgInfo.mSize;
}

std::shared_ptr<P2AppCBHandler> MWAppCBImg::getAppCBHandler() const {
  return mAppCBHolder;
}

#include "P2_DebugControl.h"
#define P2_CLASS_TAG MWStream
#define P2_TRACE TRACE_MW_STREAM
#include "P2_LogHeader.h"

MWStream::MWStream(const ILog& log,
                   const std::shared_ptr<MWFrame>& frame,
                   const StreamId_T& streamID,
                   IO_DIR dir,
                   const std::list<ID_IMG>& imgIDs,
                   AcquirePolicy acquirePolicy, MBOOL forceNull)
    : mLog(log),
      mMWFrame(frame),
      mReleaseToken(frame != NULL ? frame->getReleaseToken() : NULL),
      mStreamID(streamID),
      mDir(dir),
      mStatus(IO_STATUS_INVALID) {
  if (acquirePolicy != ALL_LATER) {
    realConstruct(imgIDs, acquirePolicy, forceNull);
  }
  MY_S_LOGD_IF(mLog.getLogLevel(), mLog,
                "Generate output stream id:0x%09" PRIx64
                ", acquire state: %d.",
                mStreamID, acquirePolicy);
}

MWStream::~MWStream() {
  TRACE_S_FUNC_ENTER_2(mLog);
  P2_CAM_TRACE_BEGIN(TRACE_ADVANCED, "~MWImg->releaseStreamHeap");
  MWFrame::releaseImageStream(mReleaseToken, mStreamBuffer, mDir, mStatus);
  MWFrame::releaseImageHeap(mReleaseToken, mStreamBuffer, mHeap);
  mStreamBuffer = NULL;

  P2_CAM_TRACE_END(TRACE_ADVANCED);
  if (mMWFrame != NULL) {
    mMWFrame->notifyRelease();
    mMWFrame.reset();
  }
  TRACE_S_FUNC_EXIT_2(mLog);
}

MVOID MWStream::realConstruct(const std::list<ID_IMG>& imgIDs,
                              AcquirePolicy acquirePolicy, MBOOL forceNull) {
  TRACE_S_FUNC_ENTER_2(mLog);
  P2_CAM_TRACE_BEGIN(TRACE_ADVANCED, "acquireImageStreamHeap");
  MY_S_LOGI_IF(mLog.getLogLevel(), mLog, "acquire ImgStream 0x%09" PRIx64,
               mStreamID);
  NSCam::Utils::DebugTimer timer;
  timer.start();
  mStreamBuffer = mMWFrame->acquireImageStream(mStreamID, forceNull);
  if (acquirePolicy == HEAP_LATER) {
    mHeapSetting = [this] () {
      TRACE_FUNC("MWStream Heap CB call");
      this->mHeap = this->mMWFrame->
                        acquireImageHeap(this->mStreamBuffer,
                                        this->mDir);
      if (this->mHeap == NULL) {
        MY_LOGW("Heap Acquisition error!");
      }
    };
  } else {
    mHeap = mMWFrame->acquireImageHeap(mStreamBuffer, mDir);
  }
  timer.stop();
  MY_S_LOGW_IF(timer.getElapsed() >= 10, mLog,
               "Acquire image(stream id:0x%09" PRIx64
               ", name:%s) time too long: %d ms(%d us)",
               mStreamID, P2Img::getName(imgIDs.front()), timer.getElapsed(),
               timer.getElapsedU());

  if (mStreamBuffer != NULL) {
    mPhysicalID = mStreamBuffer->getStreamInfo()->getPhysicalCameraId();
    auto sInfo = mStreamBuffer->getStreamInfo();
    if (sInfo != NULL) {
      mTransform = sInfo->getTransform();
      mUsage = sInfo->getUsageForAllocator();
      mStatus = IO_STATUS_READY;
    } else {
      MY_S_LOGD(mLog, "mStreamBuffer->getStreamInfo return null ");
    }
  }
  P2_CAM_TRACE_END(TRACE_ADVANCED);
  TRACE_S_FUNC_EXIT_2(mLog);
}

std::vector<std::shared_ptr<mcam::IImageBuffer>>
MWStream::acquireBuffers(ID_IMG id, ID_IMG mirrorID, MBOOL needSWRW) {
  std::vector<std::shared_ptr<mcam::IImageBuffer>> imgBufs;

  if (mirrorID == IN_DEPTH || mirrorID == OUT_APP_DEPTH) {
    needSWRW = true;
    MY_S_LOGD_IF(mLog.getLogLevel(), mLog, "force needSWRW in %s",
                 mirrorToName(mirrorID));
  }

  if (mStreamBuffer != NULL) {
    if (mIsComposedType) {
      const QueryData data = mStreamBuffer->getStreamInfo()->queryPrivateData();
      const SttInfo* pStt =
          NSCam::plugin::streaminfo::get_data_if<SttInfo>(data.privData);
      if (pStt) {
        if (pStt->useLcso && mirrorID == IN_P1STT) {
          imgBufs = mMWFrame->acquireImage(
              mStreamBuffer, mHeap, pStt->mLcsoInfo, mDir, needSWRW, MFALSE);
        }
      }
    } else {
      MBOOL isOpaque = (id == IN_OPAQUE);
      const NSCam::ImageBufferInfo& blobInfo =
          mStreamBuffer->getStreamInfo()->getImageBufferInfo();
      imgBufs = mMWFrame->acquireImage(mStreamBuffer, mHeap, blobInfo, mDir,
                                       needSWRW, isOpaque);
    }
  }
  return imgBufs;
}

StreamId_T MWStream::getStreamID() const {
  return mStreamID;
}

IO_DIR MWStream::getDir() const {
  return mDir;
}

MUINT32 MWStream::getTransform() const {
  return mTransform;
}

MUINT32 MWStream::getUsage() const {
  return mUsage;
}

MINT32 MWStream::getPhysicalID() const {
  return mPhysicalID;
}

MBOOL MWStream::isStatusValid() const {
  return (mStatus != IO_STATUS_ERROR && mStatus != IO_STATUS_INVALID);
}


std::shared_ptr<IImageStreamInfo> MWStream::getStreamInfo() const {
  auto& streamImgMap = mMWFrame->getStreamInfoSets()->image;
  auto sInfo = streamImgMap.count(mStreamID) > 0 ?
                streamImgMap.at(mStreamID) : NULL;
  return sInfo;
}

std::shared_ptr<MWFrame::ReleaseToken> MWStream::getReleaseToken() const {
  return mReleaseToken;
}

MVOID MWStream::updateResult(MBOOL result) {
  TRACE_S_FUNC_ENTER_2(mLog);
  if (!mIsComposedType && (mDir & IO_DIR_OUT) && mStatus != IO_STATUS_INVALID) {
    mStatus = result ? IO_STATUS_OK : IO_STATUS_ERROR;
  }
  TRACE_S_FUNC_EXIT_2(mLog);
}

MVOID MWStream::detach() {
  TRACE_S_FUNC_ENTER(mLog, "name(%s)",
                     (mStreamBuffer != NULL) ? mStreamBuffer->getName() : "??");
  if (mMWFrame != NULL) {
    mMWFrame->preReleaseImageStream(mStreamBuffer, mDir);
    mMWFrame->notifyRelease();
    mMWFrame.reset();
  }
  TRACE_S_FUNC_EXIT(mLog);
}

VoidFunc MWStream::getHeapSettingCB() const {
  return mHeapSetting;
}

std::shared_ptr<IImageStreamBuffer> MWStream::getStreamBuffer() const {
  return mStreamBuffer;
}

#include "P2_DebugControl.h"
#define P2_CLASS_TAG P2Img
#define P2_TRACE TRACE_P2_IMG
#include "P2_LogHeader.h"

std::list<std::shared_ptr<P2Img>> createP2Imgs(
    const ILog& log,
    const std::shared_ptr<P2DebugData>& p2Dbg,
    const P2Pack& p2Pack,
    const std::shared_ptr<MWInfo>& mwInfo,
    const std::shared_ptr<MWFrame>& frame,
    const std::shared_ptr<P2InIDMap>& idMap,
    const StreamId_T& streamID,
    IO_DIR dir,
    MUINT32 debugIndex,
    MBOOL needSWRW) {
  // only input buffers need to be acquire later.
  MWStream::AcquirePolicy acquirePolicy =
    (streamID == mwInfo->getRecStreamId() && mwInfo->useAppCBImg()) ?
      MWStream::ALL_LATER : (!mwInfo->isCapture() && (dir & IO_DIR_IN)) ?
        MWStream::HEAP_LATER : MWStream::IMMEDIATE;
  const std::list<ID_IMG> imgIDs = mwInfo->toImgIDs(streamID, dir);

  ID_IMG srcID = (dir == IO_DIR_OUT) ? mwInfo->getSrcImgID(streamID) : NO_IMG;
  MUINT32 sensorID = mwInfo->toSensorID(streamID, dir, idMap);
  MBOOL needPackUpdate =
      (dir & IO_DIR_IN) && (sensorID != p2Pack.getSensorData().mSensorID);
  MBOOL cpuTouch = mwInfo->isCpuTouch(streamID);
  TRACE_S_FUNC(log, "sID=0x%09" PRIx64 ", sensorID=%d, updatePack=%d, "
               "cpuTouch(%d) forceSWRW(%d)",
               streamID, sensorID, needPackUpdate, cpuTouch, needSWRW);
  P2_CAM_TRACE_BEGIN(TRACE_ADVANCED, "createP2Imgs");
  IMG_TYPE type = mwInfo->getImgType(streamID);
  P2AppStreamInfo appStreamInfo = mwInfo->findAppStreamInfo(streamID);
  MBOOL forceNull = (type == IMG_TYPE_RECORD && mwInfo->useAppCBImg()
                      && mwInfo->enablePerFrameDrop()) ?
                        NSP2Util::property_get_int32(
                          "vendor.debug.p2.perframeDropApp", 0) :
                        mwInfo->dropIDStreams.count(streamID);
  std::list<std::shared_ptr<P2Img>> imgs;

  std::shared_ptr<MWStream> stream = std::make_shared<MWStream>(
      log, frame, streamID, dir, imgIDs, acquirePolicy, forceNull);

  for (ID_IMG id : imgIDs) {
    const IMG_INFO& info = P2Img::getImgInfo(id);
    if (!(info.dir & dir)) {
      MY_S_LOGW(log,
                "Invalid img info(0x%09" PRIx64
                "/%d:%s) dir=wanted(%d)/listed(%d)",
                streamID, id, info.name.c_str(), dir, info.dir);
    } else if (info.flag & IO_FLAG_INVALID) {
      MY_S_LOGW(log,
                "Invalid img info(0x%09" PRIx64
                "/%d:%s) Invalid IO_INFO: flag(%d)",
                streamID, id, info.name.c_str(), info.flag);
    } else {
      bool _needSWRW = needSWRW || cpuTouch;
      if (acquirePolicy == MWStream::ALL_LATER) {
        std::shared_ptr<P2Img> img = std::make_shared<MWAppCBImg>(
          log, p2Dbg,
          (needPackUpdate ? p2Pack.getP2Pack(log, sensorID) : p2Pack),
          stream, streamID, dir, imgIDs, forceNull, type,
          srcID, info, debugIndex, appStreamInfo, _needSWRW);
        imgs.push_back(img);
        continue;
      }
      if (acquirePolicy == MWStream::HEAP_LATER) {
        std::shared_ptr<P2Img> img = std::make_shared<MWCBImg>(
            log, p2Dbg,
            (needPackUpdate ? p2Pack.getP2Pack(log, sensorID) : p2Pack),
            stream, srcID, info, debugIndex, appStreamInfo, _needSWRW);
        imgs.push_back(img);
      } else if (acquirePolicy == MWStream::IMMEDIATE) {
        std::vector<std::shared_ptr<mcam::IImageBuffer>> imgBufs =
            stream->acquireBuffers(id, info.mirror, _needSWRW);
        if (!imgBufs.empty()) {
          std::shared_ptr<P2Img> img = std::make_shared<MWImg>(
              log, p2Dbg,
              (needPackUpdate ? p2Pack.getP2Pack(log, sensorID) : p2Pack),
              stream, imgBufs, type, srcID, info, debugIndex, appStreamInfo);
          imgs.push_back(img);
        }
      }
    }
  }
  MY_S_LOGI_IF(log.getLogLevel(), log,
               "acquire Img StreamID=0x%09" PRIx64
               ", type(%s), imgIDCnt(%zu), finalImgsCnt(%zu) "
               "cpuTouch(%d) swRW(%d) forceAppCBImg(%d), forceNull(%d), ",
               streamID, ImgType2Name(type), imgIDs.size(), imgs.size(),
               cpuTouch, needSWRW, mwInfo->useAppCBImg(), forceNull);
  P2_CAM_TRACE_END(TRACE_ADVANCED);
  return imgs;
}

}  // namespace P2
