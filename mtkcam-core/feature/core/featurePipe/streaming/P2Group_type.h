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
 * MediaTek Inc. (C) 2019. All rights reserved.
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

#ifndef FEATURE_CORE_FEATUREPIPE_STREAMING_P2GROUP_TYPE_H_
#define FEATURE_CORE_FEATUREPIPE_STREAMING_P2GROUP_TYPE_H_

#include <p2g/p2gMgr/IP2GMgr.h>

#include <NextIO_StreamSet.h>
#include <map>
#include <memory>
#include <vector>

#include "BasicImg.h"
#include "HandleDataInfo.h"

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {

using NSCam::PPUtil::PPIO;
using P2G::GImg;
using P2G::GroupSync;
using P2G::LazyImg;
using P2G::LazySyncHub;

enum GID { GID_INVALID, GID_A, GID_B, GID_C };

class SyncHubPair {
 public:
  LazySyncHub mP;  // Preview
  LazySyncHub mR;  // Record

 public:
  static SyncHubPair make(int debugID);
};

class P2GIn {
 public:
  bool isValid() const { return mValid; }
  MSize getInImgSize() const {
    return !mInF0s.empty() ? P2G::getImgSize(mInF0s[0]) : MSize();
  }

 public:
  MUINT64 mP1TS = 0;
  MUINT64 mP1FrameStartTS = 0;
  MINT32 mISO = 0;
  SENSOR_ID mSensorID;
  IMetadata* mAppInMeta = NULL;
  IMetadata* mHalInMeta = NULL;
  IMetadata* mAppOutMeta = NULL;
  IMetadata* mHalOutMeta = NULL;

  ClipInfo mTGClip;
  MSize    mTGClipOut;

  P2G::DomainTransform mInTrans;

  std::vector<LazyImg> mInF0s;
  std::vector<LazyImg> mInF1s;
  LazyImg mInExF0;       // for pretpi sat
  LazyImg mInExF1;       // for pretpi sat
  LazyImg mInExME_CURR;  // for pretpi sat
  LazyImg mInExME_PREV;  // for pretpi sat
  std::vector<LazyImg> mInME_CURRs;
  std::vector<LazyImg> mInP1STTs;
  std::vector<LazyImg> mInME_PREVs;

  MRect mInF0Clip;
  MRect mInF1Clip;
  MRect mInExF0Clip;  // for pretpi sat
  MRect mInExF1Clip;  // for pretpi sat

  MSizeF mWarpInputSize;           // for pretpi warp
  MRectF mWarpInputCrop;           // for pretpi warp
  PPUtil::ClipInfo mWarpClipInfo;  // for pretpi warp
  MRectF mWarpZoomROI;             // for pretpi warp

  LazyImg mInWMP_F0;
  LazyImg mInWMP_F1;
  LazyImg mInWMP_ME;

  LazyImg mInEISMV;
  MSize   mInEISMVSize;

  LazyImg mInXTRAW_F0;
  LazyImg mOutXTRAW_F0;
  LazyImg mOutXTRAW_F1;
  LazyImg mOutXTRAW_ME;

  LazyImg mBMP_F0;
  LazyImg mBMP_F1;

 public:
  bool mValid = false;
  GroupSync mGroupSync;
  bool mXtrSyncWait = false;
  bool mXtrSyncNotify = false;
};

class P2GOut {
 public:
  BasicImg mFull;
  HandleDataInfo mHandleDataInfo;
  BasicImg mDisplay;
  BasicImg mRecord;
  BasicImg mVSS;
  BasicImg mThumbnail;
  BasicImg mDummyVSS;
  BasicImg mDummyThumbnail;
};

class P2GRes {
 public:
  P2G::RefPath mPath;
  std::shared_ptr<P2GOut> mOut;
};

}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam

#endif  // FEATURE_CORE_FEATUREPIPE_STREAMING_P2GROUP_TYPE_H_
