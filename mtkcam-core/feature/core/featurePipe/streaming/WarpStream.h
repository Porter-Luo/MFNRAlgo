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
 * MediaTek Inc. (C) 2010. All rights reserved.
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

#ifndef FEATURE_CORE_FEATUREPIPE_STREAMING_WARPSTREAM_H_
#define FEATURE_CORE_FEATUREPIPE_STREAMING_WARPSTREAM_H_

#include <memory>
#include <utility>
#include <vector>

#include "MDPWrapper.h"
#include "StreamingFeatureData.h"

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {

class WarpParam {
 public:
  typedef void (*CB_FUNC)(const std::shared_ptr<WarpParam>& param);
  typedef MDPWrapper::MDPOutput MDPOutput;
  typedef MDPWrapper::OUTPUT_ARRAY OUTPUT_ARRAY;

  MBOOL mResult = MTRUE;
  RequestPtr mRequest = NULL;
  ImgBuffer mIn = NULL;
  WarpImg mWarpMap;
  /*
   * 1. WPE-MDP direct link -> this buffer is used ONLY when mdp out is empty
   * 2. WPE stand alone or GPU -> this buffer will be used
   */
  ImgBuffer mWarpOut = NULL;
  MSize mInSize;
  MSize mOutSize;
  MSizeF mWarpOutSize;
  MRectF mDisplayCrop;
  MDPWrapper::PPIO_OUTPUT_ARRAY mMDPOut;
  MBOOL mByPass = MFALSE;
  MBOOL mIsRecord = MFALSE;
  MBOOL mNeedWPEO = MFALSE;
  MUINT32 mEndTimeMs = 0;
  MUINT32 mScenarioFPS = 0;
  std::shared_ptr<TuningUtils::NddData> mNddData;
  PPUtil::IPQInfo_const mInputPQInfo = NULL;
  MBOOL mIsFlush = MFALSE;

  CB_FUNC mCallback = NULL;
  void* mCookie = NULL;

  WarpParam() {}
  ~WarpParam() {}
};

class WarpStream {
 public:
  virtual ~WarpStream();
  virtual MVOID destroyInstance();
  virtual MBOOL init(const MUINT32& sensorIdx,
                     const MUINT32& timerIdx,
                     const MSize& maxImageSize,
                     const MSize& maxWarpSize,
                     bool isPreview) = 0;
  virtual MVOID uninit() = 0;
  virtual MBOOL enque(const std::shared_ptr<WarpParam>& param) = 0;
};

}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam

#endif  // FEATURE_CORE_FEATUREPIPE_STREAMING_WARPSTREAM_H_
