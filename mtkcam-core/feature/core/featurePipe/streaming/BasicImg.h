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
#ifndef FEATURE_CORE_FEATUREPIPE_STREAMING_BASICIMG_H_
#define FEATURE_CORE_FEATUREPIPE_STREAMING_BASICIMG_H_

#include <p2g/common/DomainTransform.h>

#include <memory>

#include "mtkcam-interfaces/utils/imgbuf/IImageBuffer.h"
#include "MtkHeader.h"
#include "featurePipe/core/include/IIBuffer.h"
#include "mtkcam-core/feature/pputil/PQInfo.h"

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {

class SensorClipInfo {
 public:
  SensorClipInfo();
  ~SensorClipInfo();
  SensorClipInfo(const SENSOR_ID& sensorID,
                 const ClipInfo& clip);
  MVOID accumulate(const char* name,
                   const Feature::ILog& log,
                   const MSize& inputSize,
                   const MRectF& cropInInput);
  MVOID accumulate(const char* name,
                   const Feature::ILog& log,
                   const MSizeF& inputSize,
                   const MRectF& cropInInput);
 public:
  SENSOR_ID mSensorID;
  ClipInfo mTGClip;
};

class BasicImg {
 public:
  using IPQInfo_const = PPUtil::IPQInfo_const;
  std::shared_ptr<IIBuffer> mBuffer;
  IPQInfo_const mPQInfo;
  PPUtil::PQTccsoPtr mTccso;
  P2G::DomainTransform mTransform;
  SensorClipInfo mSensorClipInfo;
  MBOOL mIsReady = MTRUE;
  int32_t mRotate = 0;
  PPUtil::StreamInfo mStreamInfo;

 public:
  BasicImg();
  explicit BasicImg(const std::shared_ptr<IIBuffer>& img,
                    MBOOL isReady = MTRUE);

 public:
  ~BasicImg() {}

  operator bool() const;
  MBOOL operator==(const BasicImg& rhs) const;
  MBOOL operator!=(const BasicImg& rhs) const;

  MBOOL isValid() const;
  mcam::IImageBuffer* getBufPtr() const;
  MVOID setAllInfo(const BasicImg& img, const MSize& size = MSize(0, 0));
  IPQInfo_const getPQInfo() const;
  MVOID setPQInfo(const IPQInfo_const& pqInfo);
  PPUtil::PQTccsoPtr getTccso() const;
  MVOID setTccso(PPUtil::PQTccsoPtr tccso);
  MVOID setExtParam(const MSize& size);
  MBOOL syncCache(mcam::CacheCtrl ctrl);
  MVOID accumulate(const char* name,
                   const Feature::ILog& log,
                   const MSize& inSize,
                   const MRectF& crop,
                   const MSize& outSize);
  MVOID accumulate(const char* name,
                   const Feature::ILog& log,
                   const MSizeF& inSize,
                   const MRectF& crop,
                   const MRectF& inZoomROI,
                   const MRectF& outZoomROI,
                   const MSizeF& outSize);
};

}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam

#endif  // FEATURE_CORE_FEATUREPIPE_STREAMING_BASICIMG_H_
