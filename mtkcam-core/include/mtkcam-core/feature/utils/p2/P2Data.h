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
 * MediaTek Inc. (C) 2018. All rights reserved.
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

#ifndef INCLUDE_MTKCAM_CORE_FEATURE_UTILS_P2_P2DATA_H_
#define INCLUDE_MTKCAM_CORE_FEATURE_UTILS_P2_P2DATA_H_

#include <map>
#include <memory>
#include <vector>
#include <set>
#include <unordered_map>

#include "mtkcam-interfaces/def/common.h"
#include "mtkcam-core/feature/utils/log/ILogger.h"
#include "mtkcam-core/feature/utils/p2/Cropper.h"
#include "mtkcam-core/feature/utils/p2/P2PlatInfo.h"
#include "mtkcam-core/feature/utils/p2/P2HWNodeID.h"
#include "mtkcam-interfaces/feature/eis/EisInfo.h"
#include "mtkcam-interfaces/feature/mcnr/MCNR_type.h"
#include "mtkcam-interfaces/thirdparty/plugin/TPICustomInfo.h"
#include "mtkcam-interfaces/utils/TuningUtils/FileDumpNamingRule.h"
#include "mtkcam-interfaces/utils/metadata/IMetadata.h"
#include "mtkcam-interfaces/utils/metadata/client/mtk_metadata_tag.h"
#include "mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h"
#include "mtkcam-interfaces/utils/ndd/INdd.h"

namespace NSCam {
namespace Feature {
namespace P2Util {

#define INVALID_SENSOR_ID (MUINT32)(-1)

enum P2Type {
  P2_UNKNOWN,
  P2_PREVIEW,
  P2_PHOTO,
  P2_VIDEO,
  P2_HS_VIDEO,
  P2_BATCH_SMVR,
  P2_CAPTURE,
  P2_TIMESHARE_CAPTURE,
  P2_DUMMY
};

enum P2DumpType {
  P2_DUMP_NONE = 0,
  P2_DUMP_NDD = 1,
  P2_DUMP_DEBUG = 2,
  P2_DUMP_PER_FRAME = 3,
};

enum IMG_TYPE {
  IMG_TYPE_UNKNOWN,
  IMG_TYPE_DISPLAY,
  IMG_TYPE_RECORD,
  IMG_TYPE_VSS,
  IMG_TYPE_THUMBNAIL,
  IMG_TYPE_EXTRA,
  IMG_TYPE_FD,
  IMG_TYPE_FULL,
  IMG_TYPE_PHYSICAL,
};

enum MCNRDsMode {
  MCNR_None,
  MCNR_Down2,
  MCNR_Down4,
  MCNR_Down42,
};

enum QueueMode {
  Queue_None,
  Queue_P1Out,
  Queue_PTPIOut,
  Queue_P2Out,
};

struct P2AppStreamInfo {
  IMG_TYPE mImageType = IMG_TYPE_UNKNOWN;
  MSize mImageSize;
  int64_t mDynamicRangeProfile = 0;
};

struct GroupInID {
  P2::ID_IMG mF0 = P2::NO_IMG;
  P2::ID_IMG mF1 = P2::NO_IMG;
  P2::ID_IMG mME0 = P2::NO_IMG;
  P2::ID_IMG mExtF0 = P2::NO_IMG;
  P2::ID_IMG mExtF1 = P2::NO_IMG;
  P2::ID_IMG mExtME0 = P2::NO_IMG;
};

struct GroupInSize {
  MSize mP1F0;
  MSize mP2F0;
  MSize mP1F1;
  MSize mP2F1;
  MSize mP1ME0;
  MSize mP2ME0;
  MSize mP1ExtF0;
  MSize mP2ExtF0;
  MSize mP1ExtF1;
  MSize mP2ExtF1;
  MSize mP1ExtME0;
  MSize mP2ExtME0;
};

struct P2InInfo {
  MRectF mP1Crop;
  MSize mP1OutSize;
};

enum RESGID { RESGID_INVALID, RESGID_A, RESGID_B };

struct P2ResCost {
  int mCurrCostL = -1;
  int mPrevCostL = -1;
  bool mCostLevelChange = false;
};

class P2Res {
 public:
  P2Res() {}
  ~P2Res() {}

  bool setCostLevel(RESGID gid, int currCostL, int prevCostL);

 public:
  P2ResCost mCostGpA;
  P2ResCost mCostGpB;
};

struct P2NDD {
  TuningUtils::FILE_DUMP_NAMING_HINT mNDDHint;
  TuningUtils::NddData mNDDData;
};


struct DrawIDData {
  MINT32 mMWUniqueKey = 0;
  MINT32 mLensPosition = 0;
  MINT32 mPDInfo = 0;
  MINT32 mLV = 0;
  MINT32 mISO = 0;
  MINT64 mEXP = 0;
  MINT32 mFlickerResult = 0;
  MINT32 mFlickerRatio = 0;
  MINT32 mFlickerFrequency = 0;
  MINT32 mValidExpNum = 0;
  IMetadata::Memory mDbScenario;
  MUINT8 mTripodMode = 0;
  MINT32 mMaxGyroMv = -1;
  MINT32 mMWFrameNo = 0;
  MFLOAT tsf_mv_sum_x = 0;
  MFLOAT tsf_mv_sum_y = 0;
  MINT32 mHDRHalMode = 0;
};

struct P2DebugData {
  std::shared_ptr<P2Res> mP2Res;
  std::map<MUINT32, DrawIDData> mDrawDataMap;
  std::map<MUINT32, P2NDD> mP2NddMap;

  P2DebugData() {
    mP2Res = std::make_shared<P2Res>();
  }
};


class P2UsageHint {
 public:
  class OutConfig {
   public:
    MUINT32 mMaxOutNum =
        2;  // max out buffer num in 1 pipeline frame for 1 sensor
    MBOOL mHasPhysical = MFALSE;
    MBOOL mHasLarge = MFALSE;
    MBOOL mHasFull = MFALSE;
    MSize mFDSize;
    MSize mVideoSize;
    MSize mDisplaySize;
    MSize mVssSize;
    MSize mMaxThumbnailSize;
    EImageFormat mVssFmt = eImgFmt_UNKNOWN;
  };
  class InConfig {
   public:
    enum Type {
      RAW_IN,
      P1YUV_IN,
    };
    Type mType = RAW_IN;
    MUINT32 mPrevFps = 30;
    MUINT32 mReqFps = 30;
    MUINT32 mP1Batch = 1;
    EImageFormat mP1F0Fmt = eImgFmt_UNKNOWN;
    EImageFormat mP1F1Fmt = eImgFmt_UNKNOWN;
    EImageFormat mP1ExtF0Fmt = eImgFmt_UNKNOWN;
  };
  struct MCNRProp {
    MBOOL mInLine = MFALSE;
    // 1.2 means output * 1.2 = final rrzo, final rrz / 1.2 = available output
    MFLOAT mMarginRatio = 1.0f;
    MCNR::MayLostMode mMayLostMode = MCNR::MayLostMode::NONE;
  };
  struct MCNRCfg {
    MCNRDsMode mDsMode = MCNR_None;
    MUINT32 mLayer = 1;
    MBOOL mUsePFT = false;
    MBOOL mUseHWMM = false;
    MUINT32 mIsoThreshold = 1;
    MUINT32 mIsoOffset = 800;
    MBOOL mUseAIColor = false;
    MBOOL mPreviousTNC = true;
    MBOOL mUseAISeg = false;
    MCNRDsMode mExtDsMode = MCNR_None;
    MUINT32 mExtLayer = 1;
    MBOOL mExtUsePFT = false;
    MBOOL mExtUseHWMM = false;
    MUINT32 mExtIsoThreshold = 1;
    MUINT32 mExtIsoOffset = 800;
    MBOOL mExtUseAIColor = false;
    MBOOL mExtPreviousTNC = true;
    MBOOL mExtUseAISeg = false;
  };
  struct ImgDataSpace {
    MUINT32 displayDataSpace = static_cast<MUINT32>(mcam::Dataspace::UNKNOWN);
    MUINT32 recordDataSpace = static_cast<MUINT32>(mcam::Dataspace::UNKNOWN);
  };
  MSize mStreamingSize;
  MSize mExtStreamingSize;
  NSCam::MSizeF mWarpoutRatio;
  std::vector<P2AppStreamInfo> mAppStreamVector;
  std::vector<MSize> mOutSizeVector;
  NSCam::EIS::EisInfo mEisInfo;
  MUINT32 mDsdnHint = 0;
  MUINT32 m3DNRMode = 0;
  MUINT32 mAISSMode = 0;
  MUINT32 mAISegMode = 0;
  MBOOL   mProvideStt = MFALSE;
  MUINT32 mFSCMode = 0;
  MUINT32 mDualMode = 0;
  MUINT32 mSMVRSpeed = 1;
  MUINT32 mFSCMaxFactor = 100;
  MUINT32 mVhdrExposureBase = 0;
  QueueMode mQueueMode = Queue_None;
  //
  MBOOL mEnableUFBCYUV = MFALSE;
  MBOOL mUseEarlyVSS = MFALSE;
  MBOOL mUseTSQ = MFALSE;
  MBOOL mDynamicTuning = MFALSE;
  MBOOL mForceFdNoCrop = MFALSE;
  MUINT64 mTP = 0;
  MBOOL mIsMultiBundle = MFALSE;
  // mTPMarginRatio: Fixed TPI margin ratio.
  // e.g.  1.2 means output * 1.2 = final rrzo, final rrz / 1.2 = available
  // output area
  MFLOAT mFSCMaxMarginRatio = 1.0f;
  MFLOAT mTPMarginRatio = 1.0f;
  MFLOAT mTotalMarginRatio = 1.0f;
  IMetadata mAppSessionMeta;
  SensorMap<IMetadata> mHalMetadataMap;
  OutConfig mOutCfg;
  InConfig mInCfg;
  MCNRProp mMCNRProp;
  std::map<MUINT32, MCNRCfg> mMCNRCfgMap;
  NSPipelinePlugin::TPICustomConfig mTPICustomConfig;
  // for multi-cam
  MUINT32 mSensorModule = 0;
  std::map<MUINT32, GroupInSize> mGroupInSizeMap;
  NSCam::SecType mSecType = NSCam::SecType::mem_normal;
  //
  MBOOL mBGPreRelease = MFALSE;
  MINT32 mPluginUniqueKey = 0;
  MBOOL mIsHidlIsp = MFALSE;
  MBOOL mIsCustomNode = MFALSE;
  MBOOL mHasVideo = MFALSE;
  MBOOL mIsHdr10 = MFALSE;
  MINT32 mHdr10Spec = 0;
  ImgDataSpace mImgDataSpace;
  mcam::Dataspace mColorSpace = mcam::Dataspace::V0_JFIF;
  //
  MBOOL mSupportStagger = MFALSE;
  // P2Disp tag begin condition
  MBOOL mEarlyDispatch = false;
};

class P2ConfigInfo {
 public:
  P2ConfigInfo();
  explicit P2ConfigInfo(const ILog& log);
  ~P2ConfigInfo() {}

 public:
  static const P2ConfigInfo Dummy;

 public:
  ILog mLog;
  MUINT32 mLogLevel = 0;
  P2Type mP2Type = P2_UNKNOWN;
  P2UsageHint mUsageHint;
  MUINT32 mMainSensorID = -1;
  std::vector<MUINT32> mAllSensorID;
  std::vector<P2AppStreamInfo> mAppStreamInfo;
  std::unordered_map<MUINT32, GroupInID> mGroupInIDs;
  MUINT32 mBurstNum = 0;
  MUINT32 mCustomOption = 0;
  MBOOL mSupportPQ = MFALSE;
  MBOOL mSupportClearZoom = MFALSE;
  MBOOL mSupportDRE = MFALSE;
  MBOOL mSupportHFG = MFALSE;
  MBOOL mUseScenarioRecorder = MFALSE;
};

class P2SensorInfo {
 public:
  P2SensorInfo();
  P2SensorInfo(const ILog& log,
               const MUINT32& id,
               const CameraInfo& cameraInfo);
  ~P2SensorInfo() {}

 public:
  static const P2SensorInfo Dummy;

 public:
  ILog mLog;
  MUINT32 mSensorID = INVALID_SENSOR_ID;
  const P2PlatInfo* mPlatInfo = NULL;
  MRect mActiveArray;
  CameraInfo mCameraInfo;
};

class P2FrameData {
 public:
  P2FrameData();
  explicit P2FrameData(const ILog& log);
  ~P2FrameData() {}

 public:
  static const P2FrameData Dummy;

 public:
  ILog mLog;
  MUINT32 mP2FrameNo = 0;
  MINT32 mMWFrameNo = 0;
  MINT32 mMWUniqueKey = 0;
  MINT32 mMWFrameRequestNo = 0;
  MUINT32 mAppMode = 0;
  MBOOL mIsRecording = MFALSE;
  MUINT32 mMasterSensorID = INVALID_SENSOR_ID;
  MINT32 mMinFps = 0;
  MINT32 mMaxFps = 0;
  double mP2InFps = 0;
  MUINT32 mP2InDur = 0;
  MBOOL mAppEISOn = MFALSE;
  std::set<MINT32> mNROffSensorIDs;
};

/* IMPORTANT NOTE!!
 * It only support data from P1 Early Hal Metadata and AppIn in Streaming
 * DONT set any data not in early hal meta and appIn.
*/

class P2SensorData {
 public:
  P2SensorData();
  explicit P2SensorData(const ILog& log);
  ~P2SensorData() {}

 public:
  static const P2SensorData Dummy;

 public:
  MUINT32 mSensorID = INVALID_SENSOR_ID;
  MINT64 mStreamingFeatureHint = -1;

  MINT32 mSensorMode = 0;
  MSize mSensorSize;
  std::map<P2::ID_IMG/*Mirror ID*/, P2InInfo> mP2InMap;

  MRect mAppCrop;
  MRectF mForceSensorCrop;
  MRect mPhysicalAppCrop;
  MRectF mFDOutputCrop = MRectF(0, 0);

  std::shared_ptr<Cropper> mCropper;
  MBOOL mForceTNROff = MFALSE;
};

}  // namespace P2Util
}  // namespace Feature
}  // namespace NSCam

#endif  // INCLUDE_MTKCAM_CORE_FEATURE_UTILS_P2_P2DATA_H_
