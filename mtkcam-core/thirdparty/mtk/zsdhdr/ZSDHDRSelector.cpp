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
/* MediaTek Inc. (C) 2020. All rights reserved.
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
 * ACKNOWLEDGES THAT IT IS RECEIVER'S SOLE RESPONSIBILITY TO OBTAIN FROM ANY
 * THIRD PARTY ALL PROPER LICENSES CONTAINED IN MEDIATEK SOFTWARE. MEDIATEK
 * SHALL ALSO NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE RELEASES MADE TO
 * RECEIVER'S SPECIFICATION OR TO CONFORM TO A PARTICULAR STANDARD OR OPEN
 * FORUM. RECEIVER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND
 * CUMULATIVE LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER
 * WILL BE, AT MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT
 * ISSUE, OR REFUND ANY SOFTWARE LICENSE FEES OR SERVICE CHARGE PAID BY RECEIVER
 * TO MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 * The following software/firmware and/or related documentation ("MediaTek
 * Software") have been modified by MediaTek Inc. All revisions are subject to
 * any receiver's applicable license agreements with MediaTek Inc.
 */

#define LOG_TAG "ZSDHDRSelector"

#include "include/ZSDHDRSelector.h"

#include <memory>
#include <map>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include "mtkcam-interfaces/utils/metadata/client/mtk_metadata_tag.h"
#include "mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h"
#include "mtkcam-interfaces/utils/std/Log.h"
#include "mtkcam-interfaces/utils/std/ULog.h"

using mcam::IImageBuffer;
using NSCam::IMetadata;

/******************************************************************************
 *
 ******************************************************************************/
CAM_ULOG_DECLARE_MODULE_ID(MOD_P2_CAPTURE_LIB_ZSDHDR);

#define MY_LOGV(fmt, arg...) \
  CAM_ULOGMV("(%d)[%s] " fmt, ::gettid(), __FUNCTION__, ##arg)
#define MY_LOGD(fmt, arg...) \
  CAM_ULOGMD("(%d)[%s] " fmt, ::gettid(), __FUNCTION__, ##arg)
#define MY_LOGI(fmt, arg...) \
  CAM_ULOGMI("(%d)[%s] " fmt, ::gettid(), __FUNCTION__, ##arg)
#define MY_LOGW(fmt, arg...) \
  CAM_ULOGMW("(%d)[%s] " fmt, ::gettid(), __FUNCTION__, ##arg)
#define MY_LOGE(fmt, arg...) \
  CAM_ULOGME("(%d)[%s] " fmt, ::gettid(), __FUNCTION__, ##arg)
#define MY_LOGF(fmt, arg...) \
  CAM_ULOGM_FATAL("(%d)[%s] " fmt, ::gettid(), __FUNCTION__, ##arg)

#define MY_LOGV_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGV(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGD_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGD(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGI_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGI(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGW_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGW(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGE_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGE(__VA_ARGS__);   \
    }                         \
  } while (0)

#define ASSERT(cond, msg)          \
  do {                             \
    if (!(cond)) {                 \
      printf("Failed: %s\n", msg); \
      return;                      \
    }                              \
  } while (0)

#define LIKELY(exp) (__builtin_expect(!!(exp), true))
#define UNLIKELY(exp) (__builtin_expect(!!(exp), false))

/******************************************************************************
 *
 ******************************************************************************/
namespace NSCam {
namespace NSPipelinePlugin {
/******************************************************************************
 *
 ******************************************************************************/
static void dump(const ZSDHDRSelector::SelectOutputParams& out) {
  auto const& selected = out.selected;
  for (auto const& it : selected) {
    auto const& zslFrameIdx = it.first;
    auto const& zslFrameResult = it.second;
    MY_LOGD(
        "[SelectOutputParams] zslFrameIdx(%d) historyFrameNo(%d) clone(%d)",
        zslFrameIdx, zslFrameResult.frameNo, zslFrameResult.clone);
  }

  auto const& operations = out.operations;
  for (auto it : operations) {
    MY_LOGD("[SelectOutputParams] historyFrameNo(%d) opt(%d)",
        it.first, it.second);
  }
}

static std::string category2Str(const Category& category) {
  std::string str = "";
  switch (category) {
    case Category::eHistory:
      str = "eHistory";
      break;
    case Category::eInflight:
      str = "eInflight";
      break;
    case Category::ePreCollect:
      str = "ePreCollect";
      break;
    default:
      break;
  }

  return str;
}

static std::string exp2Str(const Exposure& exp) {
  std::string str = "";
  switch (exp) {
    case Exposure::eNE:
      str = "eNE";
      break;
    case Exposure::eME:
      str = "eME";
      break;
    case Exposure::eSE:
      str = "eSE";
      break;
    default:
      break;
  }

  return str;
}

/******************************************************************************
 *
 ******************************************************************************/
ZSDHDRSelector::
ZSDHDRSelector(
    const InitParam& param)
    : mvReqSetting(param.mvReqSetting)
    , mSensorId(param.mSensorId)
    , mCfgCHDRHalMode(param.mCfgCHDRHalMode)
    , mCHDRHalMode(param.mCHDRHalMode)
    , mCfgCHDRHalModeSub(param.mCfgCHDRHalModeSub)
    , mCHDRHalModeSub(param.mCHDRHalModeSub)
    , mFeatures(param.mFeatures)
    , mbMultiFDEn(param.mbMultiFDEn)
    , mHistoryCnt(0)
    , mInflightCnt(0)
    , mPreCollectCnt(0)
    , mbFirstSelection(MTRUE)
    , mCollectCnt(0) {
  init();
}

/******************************************************************************
 *
 ******************************************************************************/
const char*
ZSDHDRSelector::
getName() const {
  return LOG_TAG;
}

/******************************************************************************
 *
 ******************************************************************************/
ZSDHDRSelector::SelectOutputParams
ZSDHDRSelector::
select(SelectInputParams const& in) {
  CAM_ULOGM_APILIFE();

  auto const& zslRequest = in.zslRequest;
  auto const& historyFrames = in.curFrames.historyFrames;
  auto const& inflightFrames = in.curFrames.inflightFrames;
  MY_LOGD("reqNo(%d) durationMs(%ld) zsdTimestampNs(%ld) select +",
      zslRequest.requestNo, zslRequest.durationMs, zslRequest.zsdTimestampNs);

  auto requestCnt = zslRequest.frames.size();
  auto historyCnt = historyFrames.size();
  auto inflightCnt = inflightFrames.size();
  MY_LOGD("requestCnt(%zu) historyCnt(%zu) inflightCnt(%zu)",
          requestCnt, historyCnt, inflightCnt);

  SelectOutputParams out;

  bool ret = true;
  if (mbFirstSelection) {
    mHistoryFrameInfo.clear();
    msCollectHisotryFrameNo.clear();
    mCollectCnt = 0;

    updateReqSetting((MINT8)inflightCnt);

    ret = selectFromHistory(
        historyFrames, zslRequest.sensorModes, zslRequest.zsdTimestampNs);
    if (!ret) {
      MY_LOGW("selectFromHistory fail!!!");
      goto lbDone;
    }

    ret = selectFromInFlight(inflightFrames);
    if (!ret) {
      MY_LOGW("selectFromInFlight fail!!!");
      goto lbDone;
    }

    mbFirstSelection = false;
  }

  collectPreCollectFrame(historyFrames, zslRequest.requestNo);

  updateHistoryFrameInfo(historyFrames);

  generateOut(out, zslRequest.frames, historyFrames);

lbDone:
  if (!ret || (zslRequest.durationMs) >= NSCam::ZslPolicy::kTimeoutMs) {
    MY_LOGE("select fail!!! Force ZSL -> NonZSL");

    generateOut_ForceNonZSL(out, zslRequest.frames);
  }

  dump(out);

  MY_LOGD("reqNo(%d) select -", zslRequest.requestNo);

  return out;
}

/******************************************************************************
 *
 ******************************************************************************/
void
ZSDHDRSelector::
init() {
  {
    // extract mHistoryCnt, mInflightCnt, mPreCollectCnt
    mHistoryCnt = 0;
    mInflightCnt = 0;
    mPreCollectCnt = 0;
    for (auto const& reqSetting : mvReqSetting) {
      auto tmp = reqSetting.mIndex + 1;
      switch (reqSetting.mCategory) {
        case Category::eHistory:
          mHistoryCnt = (mHistoryCnt < tmp) ? tmp : mHistoryCnt;
          break;
        case Category::eInflight:
          mInflightCnt = (mInflightCnt < tmp) ? tmp : mInflightCnt;
          break;
        case Category::ePreCollect:
          mPreCollectCnt = (mPreCollectCnt < tmp) ? tmp : mPreCollectCnt;
          break;
        default:
          break;
      }
    }
  }

  MY_LOGD(
      "mHistoryCnt(%d) mInflightCnt(%d) mPreCollectCnt(%d)",
      mHistoryCnt, mInflightCnt, mPreCollectCnt);

  {
    // extract mbClone
    auto disableClone = [&](std::map<MINT8, MINT8>& m) {
      for (auto const& [key, value] : m) {
        mvReqSetting.at(value).mbClone = false;
      }
    };

    std::map<MINT8, MINT8> m_history, m_inflight, m_preCollect;
    for (auto i = 0; i < mvReqSetting.size(); ++i) {
      auto const& reqSetting = mvReqSetting.at(i);
      switch (reqSetting.mCategory) {
        case Category::eHistory:
          m_history[reqSetting.mIndex] = i;
          break;
        case Category::eInflight:
          m_inflight[reqSetting.mIndex] = i;
          break;
        case Category::ePreCollect:
          m_preCollect[reqSetting.mIndex] = i;
          break;
        default:
          break;
      }
    }
    disableClone(m_history);
    disableClone(m_inflight);
    disableClone(m_preCollect);

    dumpReqSetting();
  }
}

/******************************************************************************
 *
 ******************************************************************************/
bool
ZSDHDRSelector::
selectFromHistory(
    const std::map<uint32_t, HistoryFrame>& historyFrames,
    const std::unordered_map<uint32_t, uint32_t>& sensorModes,
    const int64_t& zsdTimestamp) {
  bool ret = true;

  if (mHistoryCnt <= 0) {
    MY_LOGD("No need to select from history frames");
    return ret;
  }

  uint32_t zsdFrameNo = getZSD(historyFrames, zsdTimestamp);

  // prepare candidates
  std::vector<uint32_t> candidates;
  for (auto const& it_frame : historyFrames) {
    auto const& historyFrameNo = it_frame.first;
    auto const& historyFrame = it_frame.second;

    if (historyFrame.locked)
      continue;

    auto const& halMetas = historyFrame.halMetas;
    auto streamId = eSTREAMID_META_PIPE_DYNAMIC_BEGIN
        + static_cast<StreamId_T>(mSensorId);
    auto it_meta = halMetas.find(streamId);
    auto it_mode = sensorModes.find(mSensorId);
    if (it_meta != halMetas.end() && it_mode != sensorModes.end()) {
      auto const& pMeta = it_meta->second;

      int32_t sensorMode = -1;
      if (!IMetadata::getEntry<MINT32>(
          pMeta, MTK_P1NODE_SENSOR_MODE, sensorMode)) {
        MY_LOGW("Can not get MTK_P1NODE_SENSOR_MODE!!!");
      }

      if (sensorMode == sensorModes.at(mSensorId)) {
        candidates.emplace_back(historyFrameNo);
      }
    } else {
      MY_LOGW("no streamId:%ld for historyFrameNo:%d",
          streamId, historyFrameNo);
    }
  }

  // decide historyFrames to select
  if (candidates.size() >= mHistoryCnt) {
    auto shift = candidates.size() - mHistoryCnt;
    std::vector<uint32_t> tmp(candidates.begin() + shift, candidates.end());

    for (auto& reqSetting : mvReqSetting) {
      if (reqSetting.mCategory == Category::eHistory) {
        reqSetting.mHistoryFrameNo = tmp.at(reqSetting.mIndex);
      }
    }
  } else {
    MY_LOGD("No enough valid history frames, "
        "candidates:%zu mHistoryCnt:%d", candidates.size(), mHistoryCnt);
    return false;
  }

  // extract HistoryFrameInfo
  for (auto const& reqSetting : mvReqSetting) {
    if (reqSetting.mCategory == Category::eHistory) {
      auto const& historyFrameNo = reqSetting.mHistoryFrameNo;
      auto const& historyFrame = historyFrames.at(historyFrameNo);
      HistoryFrameInfo historyFrameInfo;

      extractHistoryFrameInfo(historyFrameInfo, historyFrame);

      if (historyFrameNo == zsdFrameNo) {
        historyFrameInfo.isZSD = true;
      }

      mHistoryFrameInfo.emplace(
          historyFrameNo, std::move(historyFrameInfo));
    }
  }

  return ret;
}

/******************************************************************************
 *
 ******************************************************************************/
bool
ZSDHDRSelector::
selectFromInFlight(
    const std::map<uint32_t, InflightFrame>& inflightFrames) {
  bool ret = true;

  if (mInflightCnt <= 0) {
    MY_LOGD("No need to select from inflight frames");
    return ret;
  }

  std::vector<uint32_t> candidates;
  for (auto const& it : inflightFrames) {
    candidates.emplace_back(it.first);
  }

  auto shift = inflightFrames.size() - mInflightCnt;
  std::vector<uint32_t> tmp(candidates.begin() + shift, candidates.end());
  for (auto& reqSetting : mvReqSetting) {
    if (reqSetting.mCategory == Category::eInflight) {
      reqSetting.mHistoryFrameNo = tmp.at(reqSetting.mIndex);
    }
  }

  for (auto const& reqSetting : mvReqSetting) {
    if (reqSetting.mCategory == Category::eInflight) {
      auto const& historyFrameNo = reqSetting.mHistoryFrameNo;
      HistoryFrameInfo historyFrameInfo;
      mHistoryFrameInfo.emplace(
          historyFrameNo, std::move(historyFrameInfo));
    }
  }

  return ret;
}

/******************************************************************************
 *
 ******************************************************************************/
void
ZSDHDRSelector::
collectPreCollectFrame(
    const std::map<uint32_t, HistoryFrame>& historyFrames,
    const uint32_t& requestNo) {
  for (auto const& it_frame : historyFrames) {
    auto const& historyFrame = it_frame.second;
    auto const& historyFrameNo = historyFrame.frameNo;
    auto const& historyRequestNo = historyFrame.requestNo;

    if (historyRequestNo == requestNo) {
      if (!msCollectHisotryFrameNo.count(historyFrameNo)) {
        updateReqSetting(mCollectCnt, historyFrameNo);

        ++mCollectCnt;
        msCollectHisotryFrameNo.insert(historyFrameNo);

        MY_LOGI("found ePreCollect!!! "
            "historyFrameNo:%d mCollectCnt:%d",
            historyFrameNo, mCollectCnt);

        dumpReqSetting();
      }
    }
  }
}

/******************************************************************************
 *
 ******************************************************************************/
void
ZSDHDRSelector::
updateHistoryFrameInfo(
    const std::map<uint32_t, HistoryFrame>& historyFrames) {
  for (auto const& reqSetting : mvReqSetting) {
    auto const& historyFrameNo = reqSetting.mHistoryFrameNo;
    if ((reqSetting.mCategory != Category::eHistory)
        && (historyFrameNo != UINT32_MAX)) {
      auto it_frameInfo = mHistoryFrameInfo.find(historyFrameNo);
      if (it_frameInfo != mHistoryFrameInfo.end()) {
        auto& historyFrameInfo = it_frameInfo->second;
        if (!historyFrameInfo.isChecked) {
          auto it_historyFrame = historyFrames.find(historyFrameNo);
          if (it_historyFrame != historyFrames.end()) {
            auto const& historyFrame = it_historyFrame->second;
            extractHistoryFrameInfo(historyFrameInfo, historyFrame);
          }
        }
      } else {
        auto it_historyFrame = historyFrames.find(historyFrameNo);
        if (it_historyFrame != historyFrames.end()) {
          auto const& historyFrame = it_historyFrame->second;
          HistoryFrameInfo historyFrameInfo;
          extractHistoryFrameInfo(historyFrameInfo, historyFrame);
          mHistoryFrameInfo.emplace(
              historyFrameNo, std::move(historyFrameInfo));
        }
      }
    }
  }

  dumpHistoryFrameInfo();
}

/******************************************************************************
 *
 ******************************************************************************/
void
ZSDHDRSelector::
generateOut(
    SelectOutputParams& out,
    const std::map<int32_t, ZslFrameInfo>& zslRequest,
    const std::map<uint32_t, HistoryFrame>& historyFrames) {
  // generate operations
  for (auto& it : mHistoryFrameInfo) {
    auto const& historyFrameNo = it.first;
    auto& historyFrameInfo = it.second;
    if (historyFrameInfo.isChecked && !historyFrameInfo.isLocked) {
      out.operations.emplace(historyFrameNo, OpT::lock);
      historyFrameInfo.isLocked = true;
    }
  }

  // generate select
  for (auto const& it : zslRequest) {
    auto const& zslFrameIdx = it.first;
    auto const& zslFrameInfo = it.second;
    auto& meta = zslFrameInfo.pInHalMetas->at(mSensorId);

    MINT32 reqIdx = -1;
    if (!IMetadata::getEntry<MINT32>(&meta, MTK_HAL_REQUEST_INDEX, reqIdx)) {
      MY_LOGF("cannot get MTK_HAL_REQUEST_INDEX");
    }
    auto const& reqSetting = mvReqSetting.at(reqIdx);
    auto const& historyFrameNo = reqSetting.mHistoryFrameNo;
    if (historyFrameNo != UINT32_MAX) {
      auto const& historyFrameInfo = mHistoryFrameInfo.at(historyFrameNo);

      if (historyFrameInfo.isLocked) {
        ZslFrameResult zslFrameResult;
        zslFrameResult.frameNo = historyFrameNo;
        zslFrameResult.clone = reqSetting.mbClone;
        if (!mbMultiFDEn) {
          setBufferIndex(meta, reqSetting.mvExp, historyFrameInfo);
        }
        out.selected.emplace(zslFrameIdx, zslFrameResult);
      } else {
        break;  // inflight frame
      }
    } else {
      break;  // preCollect frame
    }
  }
}

/******************************************************************************
 *
 ******************************************************************************/
void
ZSDHDRSelector::
generateOut_ForceNonZSL(
    SelectOutputParams& out,
    const std::map<int32_t, ZslFrameInfo>& zslRequest) {
  for (auto const& it : zslRequest) {
    auto const& zslFrameIdx = it.first;
    auto const& zslFrameInfo = it.second;
    auto& mainCamMeta = zslFrameInfo.pInHalMetas->at(mSensorId);

    MINT32 reqIdx = -1;
    if (!IMetadata::getEntry<MINT32>(
        &mainCamMeta, MTK_HAL_REQUEST_INDEX, reqIdx)) {
      MY_LOGF("cannot get MTK_HAL_REQUEST_INDEX");
    }

    auto const& reqSetting = mvReqSetting.at(reqIdx);
    auto const& historyFrameNo = reqSetting.mHistoryFrameNo;
    if (mHistoryFrameInfo.count(historyFrameNo)) {
      auto const& historyFrameInfo = mHistoryFrameInfo.at(historyFrameNo);
      if (historyFrameInfo.isLocked) {
        out.operations.emplace(historyFrameNo, OpT::unlock);
      }
    }

    ZslFrameResult zslFrameResult;
    zslFrameResult.frameNo = UINT32_MAX;
    zslFrameResult.clone = false;

    IMetadata::setEntry<MINT32>(
        &mainCamMeta, MTK_FEATURE_VALID_IMAGE_INDEX, 0);

    auto updateMeta = [&](
        IMetadata* meta,
        const MUINT32& hdrHalMode,
        const MUINT32& cfgHdrHalMode) -> void {
      switch (hdrHalMode) {
        case MTK_HDR_FEATURE_HDR_HAL_MODE_OFF:
          // TODO(MTK): deal with mstream for sub cam
          if (cfgHdrHalMode &
              MTK_HDR_FEATURE_HDR_HAL_MODE_MSTREAM_CAPTURE_PREVIEW) {
            CHDRPolicyHelper::updateMeta_MStream30FPS(meta);
          } else {
            CHDRPolicyHelper::updateMeta_Rcfg1EXP(meta);
          }
          break;
        case MTK_HDR_FEATURE_HDR_HAL_MODE_STAGGER_2EXP:
          CHDRPolicyHelper::updateMeta_Stagger2EXP(meta);
          break;
        case MTK_HDR_FEATURE_HDR_HAL_MODE_STAGGER_3EXP:
          break;
        case MTK_HDR_FEATURE_HDR_HAL_MODE_MSTREAM_CAPTURE_PREVIEW:
          CHDRPolicyHelper::updateMeta_MStream60FPS(meta);
          break;
        case MTK_HDR_FEATURE_HDR_HAL_MODE_DCG_SENSOR_MERGE_12BIT:
          CHDRPolicyHelper::updateMeta_DCG12BIT(meta);
          break;
        case MTK_HDR_FEATURE_HDR_HAL_MODE_DCG_SENSOR_MERGE_14BIT:
          CHDRPolicyHelper::updateMeta_DCG14BIT(meta);
          break;
        case MTK_HDR_FEATURE_HDR_HAL_MODE_DCG_AP_MERGE_2EXP:
          CHDRPolicyHelper::updateMeta_DCG2EXP(meta);
          break;
        case MTK_HDR_FEATURE_HDR_HAL_MODE_LBMF_2EXP:
          CHDRPolicyHelper::updateMeta_LBMF2EXP(meta);
          break;
        default:
          MY_LOGF("unexpected hdrHalMode:%d", hdrHalMode);
          break;
      }
    };
    updateMeta(&mainCamMeta, mCHDRHalMode, mCfgCHDRHalMode);

    if (mCfgCHDRHalModeSub != MTK_HDR_FEATURE_HDR_HAL_MODE_OFF) {
      if (zslFrameInfo.pReqSensorIdList->size() > 2) {
        MY_LOGF("unexpected size of pReqSensorIdList:%zu",
            zslFrameInfo.pReqSensorIdList->size());
      }

      uint32_t subSensorId = UINT32_MAX;
      for (auto const& sensorId : *(zslFrameInfo.pReqSensorIdList)) {
        if (sensorId != mSensorId) {
          subSensorId = sensorId;
          break;
        }
      }
      if (!zslFrameInfo.pInHalMetas->count(subSensorId)) {
        MY_LOGF("no pInHalMetas for sensorId:%d", subSensorId);
      }
      auto& subCamMeta = zslFrameInfo.pInHalMetas->at(subSensorId);
      updateMeta(&subCamMeta, mCHDRHalModeSub, mCfgCHDRHalModeSub);
    }

    out.selected.emplace(zslFrameIdx, zslFrameResult);
  }
}

/******************************************************************************
 *
 ******************************************************************************/
uint32_t
ZSDHDRSelector::
getZSD(
    const std::map<uint32_t, HistoryFrame>& historyFrames,
    const int64_t& zsdTimestamp) {
  uint32_t zsdFrameNo = UINT32_MAX;
  int64_t pre_diff = -1;
  for (auto const& it : historyFrames) {
    auto const& historyFrameNo = it.first;
    auto const& historyFrame = it.second;
    auto diff = std::abs(historyFrame.sensorTimestampNs - zsdTimestamp);
    if (pre_diff < 0 || diff < pre_diff) {
      pre_diff = diff;
      zsdFrameNo = historyFrameNo;
    }
  }

  return zsdFrameNo;
}

/******************************************************************************
 *
 ******************************************************************************/
void
ZSDHDRSelector::
updateReqSetting(const MINT8& inflightCnt) {
  auto sizeToMove = mInflightCnt - inflightCnt;
  if (sizeToMove > 0) {
    for (auto& reqSetting : mvReqSetting) {
      if (reqSetting.mCategory == Category::eInflight) {
        if (reqSetting.mIndex < sizeToMove) {
          reqSetting.mCategory = Category::eHistory;
          reqSetting.mIndex += mHistoryCnt;
        } else {
          reqSetting.mIndex -= sizeToMove;
        }
      }
    }
    mHistoryCnt += sizeToMove;
    mInflightCnt -= sizeToMove;

    dumpReqSetting();
  }
}

/******************************************************************************
 *
 ******************************************************************************/
void
ZSDHDRSelector::
updateReqSetting(
    const MUINT8& collectCnt,
    const MUINT32& historyFrameNo) {
  for (auto& reqSetting : mvReqSetting) {
    if ((reqSetting.mCategory == Category::ePreCollect)
        && (reqSetting.mIndex == collectCnt)) {
      reqSetting.mHistoryFrameNo = historyFrameNo;
    }
  }
}

/******************************************************************************
 *
 ******************************************************************************/
void
ZSDHDRSelector::
extractHistoryFrameInfo(
  HistoryFrameInfo& historyFrameInfo,
  const HistoryFrame& historyFrame) {
  auto const& halMetas = historyFrame.halMetas;
  auto streamId = eSTREAMID_META_PIPE_DYNAMIC_BEGIN
      + static_cast<StreamId_T>(mSensorId);
  auto it_meta = halMetas.find(streamId);
  if (it_meta != halMetas.end()) {
    auto const& pMeta = it_meta->second;

    IMetadata::getEntry<MINT32>(
        pMeta, MTK_3A_FEATURE_AE_VALID_EXPOSURE_NUM,
        historyFrameInfo.validExpNum);
    IMetadata::getEntry<MINT32>(
        pMeta, MTK_3A_ISP_FUS_NUM,
        historyFrameInfo.ispFusNum);

    extractBlobOrder(historyFrameInfo, *pMeta);

    historyFrameInfo.isChecked = true;
  }
}

/******************************************************************************
 *
 ******************************************************************************/
void
ZSDHDRSelector::
extractBlobOrder(
    HistoryFrameInfo& historyFrameInfo,
    const IMetadata& meta) {
  IMetadata::IEntry entry = meta.entryFor(MTK_HDR_BLOB_IMGO_ORDER);
  if (!entry.isEmpty()) {
    MUINT8 entrySize = entry.count();
    for (int i = 0; i < entrySize; ++i) {
      auto tmp = entry.itemAt(i, Type2Type<MUINT8>());
      switch (tmp) {
        case MTK_HDR_IMGO_NE:
          historyFrameInfo.NEIdx = i;
          break;
        case MTK_HDR_IMGO_ME:
          historyFrameInfo.MEIdx = i;
          break;
        case MTK_HDR_IMGO_SE:
          historyFrameInfo.SEIdx = i;
          break;
        default:
          break;
      }
    }
  } else {
    MY_LOGW("Can not get MTK_HDR_BLOB_IMGO_ORDER!!!");
  }
}

/******************************************************************************
 *
 ******************************************************************************/
void
ZSDHDRSelector::
setBufferIndex(
    IMetadata& meta,
    const std::vector<Exposure>& vExp,
    const HistoryFrameInfo& historyFrameInfo) {
  for (auto const& exp : vExp) {
    MINT32 bufferIndex = 0;
    switch (exp) {
      case Exposure::eNE:
        bufferIndex = historyFrameInfo.NEIdx;
        break;
      case Exposure::eME:
        bufferIndex = historyFrameInfo.MEIdx;
        break;
      case Exposure::eSE:
        bufferIndex = historyFrameInfo.SEIdx;
        break;
      default:
        bufferIndex = historyFrameInfo.NEIdx;
        break;
    }
    IMetadata::setEntry<MINT32>(
        &meta, MTK_FEATURE_VALID_IMAGE_INDEX, bufferIndex);
  }
}

/******************************************************************************
 *
 ******************************************************************************/
void
ZSDHDRSelector::
dumpReqSetting() const {
  for (auto const& reqSetting : mvReqSetting) {
    std::ostringstream oss;
    for (auto const& exp : reqSetting.mvExp) {
      oss << exp2Str(exp) << ',';
    }

    MY_LOGD(
        "[ReqSetting] "
        "mCategory(%s) mIndex(%d) mvExp(%s) "
        "mbClone(%d) mHistoryFrameNo(%d)",
        category2Str(reqSetting.mCategory).c_str(),
        reqSetting.mIndex, oss.str().c_str(),
        reqSetting.mbClone, reqSetting.mHistoryFrameNo);
  }
}

/******************************************************************************
 *
 ******************************************************************************/
void
ZSDHDRSelector::
dumpHistoryFrameInfo() const {
  for (auto const& it : mHistoryFrameInfo) {
    auto const& historyFrameNo = it.first;
    auto const& historyFrameInfo = it.second;
    MY_LOGD(
        "[HistoryFrameInfo] historyFrameNo(%d) "
        "NEIdx(%d) MEIdx(%d) SEIdx(%d) "
        "isChecked(%d) isLocked(%d) isZSD(%d)",
        historyFrameNo,
        historyFrameInfo.NEIdx, historyFrameInfo.MEIdx, historyFrameInfo.SEIdx,
        historyFrameInfo.isChecked, historyFrameInfo.isLocked,
        historyFrameInfo.isZSD);
  }
}

/******************************************************************************
 *
 ******************************************************************************/
};  // namespace NSPipelinePlugin
};  // namespace NSCam
