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

#ifndef THIRDPARTY_MTK_ZSDHDR_INCLUDE_ZSDHDRSELECTOR_H_
#define THIRDPARTY_MTK_ZSDHDR_INCLUDE_ZSDHDRSELECTOR_H_

#include <map>
#include <memory>
#include <set>
#include <unordered_map>
#include <vector>

#include "mtkcam-interfaces/feature/chdr/CHDRPolicyHelper.h"
#include "mtkcam-interfaces/feature/zsl/types.h"
#include "mtkcam-interfaces/thirdparty/plugin/PipelinePlugin.h"
#include "mtkcam-interfaces/thirdparty/plugin/PipelinePluginType.h"
#include "mtkcam-interfaces/utils/metadata/IMetadata.h"

using mcam::IImageBuffer;
using NSCam::IMetadata;
using NSCam::ZslPolicy::ISelector;
using NSCam::v3::pipeline::policy::featuresetting::CHDRPolicyHelper;

/******************************************************************************
 *
 ******************************************************************************/
namespace NSCam {
namespace NSPipelinePlugin {
/******************************************************************************
 *
 ******************************************************************************/
enum Category {
  eHistory,
  eInflight,
  ePreCollect
};

enum Exposure {
  eNE,
  eME,
  eSE
};

/******************************************************************************
 *
 ******************************************************************************/
class ZSDHDRSelector : public ISelector {
 public:
  struct ReqSetting {
    Category mCategory;
    MUINT8 mIndex;
    std::vector<Exposure> mvExp;
    MBOOL mbClone;
    uint32_t mHistoryFrameNo;

    ReqSetting(Category category, MUINT8 index, std::vector<Exposure> vExp)
        : mCategory(category)
        , mIndex(index)
        , mvExp(vExp)
        , mbClone(true)
        , mHistoryFrameNo(UINT32_MAX) {}
  };

  struct InitParam {
    std::vector<ReqSetting> const& mvReqSetting;
    MUINT32 const& mCfgCHDRHalMode;
    MUINT32 const& mCHDRHalMode;
    MUINT32 const& mCfgCHDRHalModeSub;
    MUINT32 const& mCHDRHalModeSub;
    MINT32 const& mSensorId;
    MUINT64 const& mFeatures;
    MBOOL const& mbMultiFDEn;
  };

  explicit ZSDHDRSelector(const InitParam& param);

  virtual const char* getName() const;

  virtual SelectOutputParams select(SelectInputParams const& in);

 private:
  struct HistoryFrameInfo {
    int32_t validExpNum;
    int32_t ispFusNum;
    uint8_t NEIdx;
    uint8_t MEIdx;
    uint8_t SEIdx;
    bool isChecked;
    bool isLocked;
    bool isZSD;

    HistoryFrameInfo()
        : validExpNum(-1)
        , ispFusNum(0)
        , NEIdx(0)
        , MEIdx(0)
        , SEIdx(0)
        , isChecked(false)
        , isLocked(false)
        , isZSD(false) {}
  };

 private:
  void init();

  bool selectFromHistory(
      const std::map<uint32_t, HistoryFrame>& historyFrames,
      const std::unordered_map<uint32_t, uint32_t>& reqSensorModes,
      const int64_t& zsdTimestamp);

  bool selectFromInFlight(
      const std::map<uint32_t, InflightFrame>& inflightFrames);

  void collectPreCollectFrame(
      const std::map<uint32_t, HistoryFrame>& historyFrames,
      const uint32_t& requestNo);

  void updateHistoryFrameInfo(
      const std::map<uint32_t, HistoryFrame>& historyFrames);

  void generateOut(
      SelectOutputParams& out,
      const std::map<int32_t, ZslFrameInfo>& zslRequest,
      const std::map<uint32_t, HistoryFrame>& historyFrames);

  void generateOut_ForceNonZSL(
      SelectOutputParams& out,
      const std::map<int32_t, ZslFrameInfo>& zslRequest);

  uint32_t getZSD(
      const std::map<uint32_t, HistoryFrame>& historyFrames,
      const int64_t& zsdTimestamp);

  void updateReqSetting(const MINT8& inflightCnt);

  void updateReqSetting(
      const MUINT8& collectCnt,
      const MUINT32& historyFrameNo);

  void extractHistoryFrameInfo(
      HistoryFrameInfo& historyFrameInfo,
      const HistoryFrame& historyFrame);

  void extractBlobOrder(
      HistoryFrameInfo& historyFrameInfo,
      const IMetadata& meta);

  void setBufferIndex(
      IMetadata& meta,
      const std::vector<Exposure>& vExp,
      const HistoryFrameInfo& historyFrameInfo);

  void dumpReqSetting() const;

  void dumpHistoryFrameInfo() const;

 private:
  // InitParam
  std::vector<ReqSetting> mvReqSetting;
  MINT32 mSensorId;
  MUINT32 mCfgCHDRHalMode;
  MUINT32 mCHDRHalMode;
  MUINT32 mCfgCHDRHalModeSub;
  MUINT32 mCHDRHalModeSub;
  MUINT64 mFeatures;
  MBOOL mbMultiFDEn;

  MINT8 mHistoryCnt;
  MINT8 mInflightCnt;
  MINT8 mPreCollectCnt;

  MBOOL mbFirstSelection;

  std::map<uint32_t, HistoryFrameInfo> mHistoryFrameInfo;

  std::set<MUINT32> msCollectHisotryFrameNo;
  MUINT8 mCollectCnt;
};
/******************************************************************************
 *
 ******************************************************************************/
};  // namespace NSPipelinePlugin
};  // namespace NSCam

#endif  // THIRDPARTY_MTK_ZSDHDR_INCLUDE_ZSDHDRSELECTOR_H_
