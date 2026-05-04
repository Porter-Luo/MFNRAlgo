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
 * MediaTek Inc. (C) 2022. All rights reserved.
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

#ifndef FEATURE_CORE_FEATUREPIPE_P2G_INCLUDE_P2G_COMMON_INFOTYPE_H_
#define FEATURE_CORE_FEATUREPIPE_P2G_INCLUDE_P2G_COMMON_INFOTYPE_H_
#include <memory>

class MtkCameraFaceMetadata;

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace P2G {

#ifndef P2G_TO_STR
#define P2G_TO_STR
inline const char* toStr(const char* str) {
  return str ? str : "";
}
#endif

class WarpInfo {
 public:
  using ClipInfo = PPUtil::ClipInfo;

 public:
  MSize mInSize;
  MSize mOutSize;
  ClipInfo mPts;
  bool mAutoGen = false;

 public:
  bool valid() const { return !!mInSize && !!mOutSize; }

  template <typename Log>
  void print(Log& log, const char* prefix = NULL) const {
    log.print("%s In(%dx%d), Out(%dx%d), x0y0(%.3f,%.3f), x0y1(%.3f,%.3f), "
              "x1y0(%.3f,%.3f) ,x1y1(%.3f,%.3f), autoGen(%d)",
               toStr(prefix), mInSize.w, mInSize.h, mOutSize.w, mOutSize.h,
               mPts.mX0Y0.x, mPts.mX0Y0.y, mPts.mX0Y1.x, mPts.mX0Y1.y,
               mPts.mX1Y0.x, mPts.mX1Y0.y, mPts.mX1Y1.x, mPts.mX1Y1.y,
               mAutoGen);
  }
};

class InlineTrans {
 public:
  MRectF mWarpCrop;
  MRectF mWarpZoomRoi;  // If warp zoom roi set, it will use it to gen trans
};

class InputDescription {
 public:
  using ClipInfo = PPUtil::ClipInfo;

 public:
  ClipInfo mTGClip;
  MSize    mTGClipOut;
  ClipInfo mPostClip;  // Currently not support yet
  WarpInfo mWarpInfo;  // If user not set but inline warp, p2gmgr will gen it
  InlineTrans mInlineTrans;  // F0 Transform need apply warp crop or not

 public:
  template <typename Log>
  void print(Log& log, const char* prefix = NULL) const {
    MRect tg = mTGClip.toMRect();
    MRect post = mPostClip.toMRect();
    log.print("%s TGClipOffset(%dx%d)out(%dx%d), PostOffset(%dx%d), "
              "warpCrop(%.3f,%.3f, %.3fx%.3f), "
              "warpZoomRoi(%.3f, %.3f, %.3fx%.3f)",
               toStr(prefix), tg.s.w, tg.s.h, mTGClipOut.w, mTGClipOut.h,
               post.s.w, post.s.h,
               mInlineTrans.mWarpCrop.p.x, mInlineTrans.mWarpCrop.p.y,
               mInlineTrans.mWarpCrop.s.w, mInlineTrans.mWarpCrop.s.h,
               mInlineTrans.mWarpZoomRoi.p.x, mInlineTrans.mWarpZoomRoi.p.y,
               mInlineTrans.mWarpZoomRoi.s.w, mInlineTrans.mWarpZoomRoi.s.h);
    mWarpInfo.print(log, "\nWarpInfo: ");
  }

  bool valid() const {
    return mTGClip.valid() && mTGClipOut.size();
  }
};

class FaceData {
 public:
  std::shared_ptr<MtkCameraFaceMetadata> mData;
  size_t mSize = 0;

 public:
  FaceData(const std::shared_ptr<MtkCameraFaceMetadata>& data, size_t size)
    : mData(data), mSize(size) {}
  FaceData() {}

  bool valid() const { return mData && mSize; }

  intptr_t getFaceMetaPtr() const {
    return reinterpret_cast<intptr_t>(mData.get());
  }
};

}  // namespace P2G
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam

#endif  // FEATURE_CORE_FEATUREPIPE_P2G_INCLUDE_P2G_COMMON_INFOTYPE_H_
