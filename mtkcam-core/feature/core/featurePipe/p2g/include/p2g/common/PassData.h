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

#ifndef FEATURE_CORE_FEATUREPIPE_P2G_INCLUDE_P2G_COMMON_PASSDATA_H_
#define FEATURE_CORE_FEATUREPIPE_P2G_INCLUDE_P2G_COMMON_PASSDATA_H_

#include <mtkcam-interfaces/feature/mcnr/MCNR_type.h>
#include <mtkcam-core/feature/pputil/PPIO_type.h>
#include <mtkcam-core/feature/utils/log/ILogger.h>
#include <mtkcam-interfaces/utils/ndd/INdd.h>
#include <mtkcam-interfaces/utils/odt/IOnDeviceTuning.h>
#include <mtkcam-interfaces/utils/TuningUtils/FileDumpNamingRule.h>
#include <p2g/common/DomainTransform.h>
#include <p2g/common/InfoType.h>
#include <memory>

namespace mtk {
namespace isphal {
struct P2ISPFrameMetadataInfo;
}  // namespace isphal
}  // namespace mtk


namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace P2G {
class ImgStreamCtrlMetaUtil;
enum ZOOM_DOMAIN {ZOOM_DOMAIN_P1F0, ZOOM_DOMAIN_P2F0};

inline const char* toStr(ZOOM_DOMAIN d) {
  switch (d) {
    case ZOOM_DOMAIN_P1F0: return "P1F0";
    case ZOOM_DOMAIN_P2F0: return "P2F0";
  }
}

class StaticPassValue {
 public:
  MCNR::DSMode mDSMode = MCNR::DSMode::UNKNOWN;
  MCNR::ISPVer mHwIspVer = MCNR::ISPVer::UNKNOWN;
  MSize mF0DipInSize;
  MSize mF1DipInSize;
  MSize mP1F1Size;
  MSize mME0Size;
  MSize mWMPSize;
  MSize mGyroMVSize;
  bool mIsNDD = false;
  bool mIsInlineWarp = false;
  bool mPFTEnable = false;
  bool mMMG_Mode = false;
  bool mIDIRemoval = false;
  bool mUseNRXCost = false;
  bool mIsOutME = false;
  bool mIsPureME = false;
  bool mDisableAPL = false;

  MUINT32 mConfScaleRatio = 0;
  MCNR::CostInfo mCostInfo;
  LazyImg mMmapDs1Zero;
  std::shared_ptr<TuningUtils::IOdtUtils> mOdtUtil;  // by sID
  uint8_t mSensorFmtOrder = 0;  // by sID

 public:
  template <typename Log>
  void print(Log& log, const char* prefix = NULL) const {
    log.print("%s dsMode(%s), NDD(%d), inWarp(%d), PFT(%d), MMG_Mode(%d), "
              "UseNRXCost(%d), isOutME(%d), isOutME(%d), disableAPL(%d), "
              "f0DipIn(%dx%d), f1DipIn(%dx%d), "
              "p1f1(%dx%d), me0(%dx%d), "
              "wmp(%dx%d), gyromv(%dx%d), "
              "confScale(%d), MmapDs1Zero(%p), odtUtil(%p)",
               toStr(prefix),
               MCNR::toName(mDSMode), mIsNDD, mIsInlineWarp, mPFTEnable,
               mMMG_Mode, mUseNRXCost, mIsOutME, mIsOutME, mDisableAPL,
               mF0DipInSize.w, mF0DipInSize.h, mF1DipInSize.w, mF1DipInSize.h,
               mP1F1Size.w, mP1F1Size.h, mME0Size.w, mME0Size.h,
               mWMPSize.w, mWMPSize.h, mGyroMVSize.w, mGyroMVSize.h,
               mConfScaleRatio, mMmapDs1Zero.get(), mOdtUtil.get());
    mCostInfo.print(log, "\n CostInfo: ");
  }
};

class PassValue {
 public:
  using SENSOR_ID = PPUtil::SENSOR_ID;
  using ClipInfo = PPUtil::ClipInfo;

 public:
  bool mIsMaster = true;
  bool mForceErase = false;
  bool mNeedDump = false;
  MUINT64 mTimestamp = 0;
  MUINT64 mP1FrameStartTS = 0;  // Always MTK_P1NODE_FRAME_START_TIMESTAMP_BOOT
  unsigned mFPS = 30;
  MINT32 mISO = 0;
  Feature::ILog mLog;
  InputDescription mP1F0Desc;
  MRectF mZoomROI;
  ZOOM_DOMAIN mZoomROIDomain = ZOOM_DOMAIN_P1F0;
  FaceData mNewFD;
  TuningUtils::NddData mNDDData;
  int64_t mSyncID = -1;
  MINT32 mBatchIdx = 0;
  MSize mEISMVSize;
  MSize mSensorSize;
  uint32_t mTuningAction = (uint32_t)-1;
  bool mIsInlineWarpCost = false;

  // Filled by P2GMgr
  MRectF mF1DipZoomROI;
  MRectF mF0DipZoomROI;
  std::shared_ptr<StaticPassValue> mStaticPassValue;
  std::shared_ptr<MCNR::AISegInfo> mAisegInfo;
  std::shared_ptr<mtk::isphal::P2ISPFrameMetadataInfo> mISPFrameMetaInfo;
  std::shared_ptr<ImgStreamCtrlMetaUtil> mCtrlMetaUtil;

 public:
  template <typename Log>
  void print(Log& log, const char* prefix = NULL) const {
    log.print("%sMWFrameID=%d act(%d), TS=%lld, syncID(%lld), "
              "dump(%d), iso(%d), zoomROI(domain:%s)(%.3f,%.3f, %.3fx%.3f),"
              "f0DipRoi(%.3f,%.3f, %.3fx%.3f), "
              "F1DipRoi(%.3f,%.3f, %.3fx%.3f), "
              "newFD/size(%p/%zu), inWarpCost(%d)",
               toStr(prefix), mLog.getLogMWFrameID(), mTuningAction,
               mTimestamp, mSyncID, mNeedDump, mISO, toStr(mZoomROIDomain),
               mZoomROI.p.x, mZoomROI.p.y, mZoomROI.s.w, mZoomROI.s.h,
               mF0DipZoomROI.p.x, mF0DipZoomROI.p.y,
               mF0DipZoomROI.s.w, mF0DipZoomROI.s.h,
               mF1DipZoomROI.p.x, mF1DipZoomROI.p.y,
               mF1DipZoomROI.s.w, mF1DipZoomROI.s.h,
               mNewFD.mData.get(), mNewFD.mSize, mIsInlineWarpCost);
    mP1F0Desc.print(log, "\n P1F0Des: ");
    if (mStaticPassValue) mStaticPassValue->print(log, "\n StaticPassValue: ");
  }
};

using PassData_write = std::shared_ptr<PassValue>;
using PassData_const = std::shared_ptr<const PassValue>;
using PassData = PassData_const;

inline PassData_write makePassData() {
  return std::make_shared<PassValue>();
}

inline PassData_write makePassData(const PassData_const& pass) {
  return pass ? std::make_shared<PassValue>(*pass) :
                std::make_shared<PassValue>();
}

}  // namespace P2G
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam

#endif  // FEATURE_CORE_FEATUREPIPE_P2G_INCLUDE_P2G_COMMON_PASSDATA_H_
