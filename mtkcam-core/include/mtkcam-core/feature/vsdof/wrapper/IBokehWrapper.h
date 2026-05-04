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
#ifndef INCLUDE_MTKCAM_CORE_FEATURE_VSDOF_WRAPPER_IBOKEHWRAPPER_H_
#define INCLUDE_MTKCAM_CORE_FEATURE_VSDOF_WRAPPER_IBOKEHWRAPPER_H_

#include <vector>

#include "mtkcam-interfaces/def/common.h"
#include "mtkcam-interfaces/utils/TuningUtils/FileDumpNamingRule.h"
#include "mtkcam-interfaces/feature/stereo/hal/stereo_common.h"

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace NSDepthMap {

class BokehEnqueData_Base {
 public:
  using CALLBACK_T = MBOOL (*)(BokehEnqueData_Base&);

  explicit BokehEnqueData_Base(CALLBACK_T cb) : mCallback(cb) {}

  MUINT32 mRequestNo = 0;
  MUINT32 mMWFrameNo = 0;
  MUINT32 mMasterID = 0;

  // buffer
  mcam::IImageBuffer* mYUVImg = nullptr;
  mcam::IImageBuffer* mDMBG = nullptr;
  mcam::IImageBuffer* mBokYUV = nullptr;

  // meta
  IMetadata *mHalIn = nullptr;
  IMetadata *mHalOut = nullptr;
  IMetadata *mAppIn = nullptr;
  IMetadata *mAppOut = nullptr;

  // cookie to store user's this pointer
  MVOID* mCookie = nullptr;

  // cb function pointer
  CALLBACK_T mCallback;
};

class IBokehWrapper {
 public:
  enum eBokehMode {
    MODE_DEFAULT = 0,
    MODE_CUSTOM_ZONE,
    MODE_INVALID
  };

  class UsageHint {
   public:
    explicit UsageHint(const char* name) : mUser(name) {}

    const char* mUser;
    eBokehMode mMode = MODE_DEFAULT;
    std::vector<MUINT32> mSensorIDs;
    MUINT32 mMasterID = 0;
    TuningUtils::FILE_DUMP_NAMING_HINT mDumpHint;
    MUINT32 mReqFPS = 30;
    MBOOL mSupportInlineEIS = MFALSE;
    MSize mStreamingSize;
    StereoHAL::ENUM_STEREO_SCENARIO mScenario =
                        StereoHAL::eSTEREO_SCENARIO_UNKNOWN;
  };

 public:
  IBokehWrapper() {}
  virtual ~IBokehWrapper() {}

  static IBokehWrapper* createInstance(const UsageHint& hint);
  MBOOL destroyInstance();

  virtual MBOOL enque(const BokehEnqueData_Base& data) = 0;
};

}  // namespace NSDepthMap
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam

#endif  // INCLUDE_MTKCAM_CORE_FEATURE_VSDOF_WRAPPER_IBOKEHWRAPPER_H_
