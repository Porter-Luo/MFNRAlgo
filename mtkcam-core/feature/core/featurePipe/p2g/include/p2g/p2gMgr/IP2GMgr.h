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

#ifndef FEATURE_CORE_FEATUREPIPE_P2G_INCLUDE_P2G_P2GMGR_IP2GMGR_H_
#define FEATURE_CORE_FEATUREPIPE_P2G_INCLUDE_P2G_P2GMGR_IP2GMGR_H_

#include <mtkcam-core/feature/pputil/PPIO_type.h>
#include <mtkcam-core/feature/utils/log/ILogger.h>
#include <mtkcam-interfaces/utils/debug/IPrinter.h>
#include <p2g/common/DomainTransform.h>
#include <p2g/pathEngine/PathEngine.h>
#include <p2g/p2gMgr/PhaseProfile.h>
#include <p2g/p2gMgr/RunInfo.h>
#include <p2g/p2gMgr/LogLevel.h>
#include <p2g/wrapper/Wrapper.h>

#include <memory>
#include <vector>

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace P2G {

class IP2GMgr_Config {
 public:
  using SENSOR_ID = PPUtil::SENSOR_ID;
  enum Type {
    TYPE_USER_CUSTOM = 0,
    TYPE_PREVIEW,
    TYPE_RECORD,
    TYPE_INVALID,
  };

 public:
  unsigned mFPS = 30;
  unsigned mPrevFps = 30;
  MSize mMaxInSize;
  SENSOR_ID mMasterID;
  std::vector<SENSOR_ID> mSensorIDs;
  PhaseProfile mPhase = PhaseProfile::DEFAULT;
  bool mOptimizeXTRAW = false;
  bool mUseInXtrF0 = false;
  unsigned mMaxOutNum = 0;
  bool mNeedFull = false;
  bool mFullNoRT = false;  // more than 2 out buffer request not real time
  bool mEnableUFBCYUV = false;
  EImageFormat mP1F0Format = eImgFmt_UNKNOWN;
  EImageFormat mP1F1Format = eImgFmt_UNKNOWN;
  EImageFormat mImg3oFormat = eImgFmt_UNKNOWN;
  MCNR::Property mMCNRProperty;
  MCNR::InSizeMap mMCNRInSizes;
  MCNR::ConfigMap mMCNRConfigs;
  Type mType = TYPE_USER_CUSTOM;
  mcam::Dataspace mColorSpace = mcam::Dataspace::V0_JFIF;
  CameraInfoMapT mCamInfoMap;  // phase out

  union MECliGroup {
    MUINT32 mPack;
    struct {
      bool supportAISS  : 1;
      bool supportDepth : 1;
      bool supportAISeg  : 1;
    } mFlags;
  };

  MUINT32 mProvideME = 0;
  bool mProvideStt = false;
  bool mIsSecure = false;
  NSCam::SecType mSecType = NSCam::SecType::mem_normal;
  bool mHas4K2K = false;

 public:
  static const char* toStr(Type type) {
    switch (type) {
      case TYPE_USER_CUSTOM:    return "user_custom";
      case TYPE_PREVIEW:        return "prev";
      case TYPE_RECORD:         return "rec";
      default:                  return "unknown";
    }
  }
  template <typename Log>
  void print(Log& log) const {
    log.print("type(%s) fps=%d maxSize(%dx%d) master=%d sensors[%zu]=[",
      toStr(mType), mFPS, mMaxInSize.w, mMaxInSize.h, mMasterID.u32(),
      mSensorIDs.size());
    for (const SENSOR_ID& id : mSensorIDs) {
      log.print("%d,", id.u32());
    }
    MECliGroup group = { .mPack = mProvideME };
    log.print("] phase=%d/%s optXTRAW=%d maxOut=%d, needFull=%d, "
              "ProvideME={ aiss=%d depth=%d aiseg=%d } "
              "ProvideStt=%d isSecure=%d p1=(f0:%s/f1:%s) "
              "img3o=%s, has4K2K=%d, fullNoRT=%d",
              mPhase.id(), mPhase.c_str(), mOptimizeXTRAW,
              mMaxOutNum, mNeedFull,
              group.mFlags.supportAISS, group.mFlags.supportDepth,
              group.mFlags.supportAISeg,
              mProvideStt, mIsSecure,
              PPUtil::toFmtName(mP1F0Format), PPUtil::toFmtName(mP1F1Format),
              PPUtil::toFmtName(mImg3oFormat), mHas4K2K, mFullNoRT);
    mMCNRProperty.print(log, "MCNR:");
    for (const auto& it : mMCNRConfigs) {
      log.print(" sID(%d):", it.first.u32());
      it.second.print(log);
    }
    for (const auto& it : mMCNRInSizes) {
      log.print(" sID(%d):", it.first.u32());
      it.second.print(log);
    }
  }
};

class IP2GMgr {
 public:
  using Config = IP2GMgr_Config;
  using UserID = PPUtil::UserID;
  using SENSOR_ID = PPUtil::SENSOR_ID;
  enum BufferType { OUT_BUFFER, WORK_BUFFER };

 public:
  static std::shared_ptr<IP2GMgr> createInstance(const UserID& user);

 public:
  virtual ~IP2GMgr() {}
  virtual bool init(const Config& config) = 0;
  virtual void uninit() = 0;
  virtual LogLevel getLogLevel() const = 0;
  virtual unsigned getNumPhase() const = 0;
  virtual MSize getP2F0Size(const SENSOR_ID& sID) const = 0;
  virtual DomainTransform getP2F0Trans(const SENSOR_ID& sID,
                                       const MSize& inSize,
                                       const MRectF& warpCrop,
                                       const DomainTransform& f0Tran,
                                       const MRectF& warpSrcZoomROI,
                                       const MRectF& warpDstZoomROI,
                                       const Feature::ILog &log) const = 0;
  virtual const MCNR::P2UsageMap getMCNRUsageMap() const = 0;
  virtual IO::LoopData makeInitLoopData() const = 0;

  virtual void allocate(BufferType type) = 0;
  virtual ImgBuffer requestFullImgBuffer() = 0;

  virtual PathTable calcPath(const std::vector<IO> &ioList,
                             const Feature::ILog &log = {}) = 0;
  virtual void recycle(const RefPath& path, unsigned frameID,
                       const char* name) = 0;

  virtual bool callISPHal(const ISPParams& params,
                          const RunInfo& runInfo) = 0;
  virtual bool callFWMVP(const FWMVPParams& params,
                         const RunInfo& runInfo) = 0;
  virtual bool callWMR(const WMRParams& params,
                       const RunInfo& runInfo) = 0;
  virtual bool callGyro(const GyroParams& params,
                        const RunInfo& runInfo) = 0;

  virtual void dumpStatus(IPrinter& printer) const = 0;
};

using P2GMgrPtr = std::shared_ptr<IP2GMgr>;

}  // namespace P2G
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam

#endif  // FEATURE_CORE_FEATUREPIPE_P2G_INCLUDE_P2G_P2GMGR_IP2GMGR_H_
