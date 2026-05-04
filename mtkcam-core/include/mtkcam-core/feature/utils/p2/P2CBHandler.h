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

#ifndef INCLUDE_MTKCAM_CORE_FEATURE_UTILS_P2_P2CBHANDLER_H_
#define INCLUDE_MTKCAM_CORE_FEATURE_UTILS_P2_P2CBHANDLER_H_


#include <mtkcam-interfaces/def/common.h>
#include <mtkcam-interfaces/utils/imgbuf/IImageBuffer.h>
#include <mtkcam-interfaces/utils/metadata/IMetadata.h>
#include <memory>
#include <vector>

namespace NSCam {
namespace Feature {
namespace P2Util {

template <typename T>
using FUNC = std::function<T>;
using VoidFunc = FUNC<void()>;
using BOOLFunc = FUNC<bool()>;

struct P1TSInfo {
  MINT64 mTS = 0;
  std::vector<MINT64> mTSVector;
  MINT64 mFrameStartTS = 0;
};

class P2CBHandler {
 public:
  struct P2ImgInfo {
    // size has to be set if setExtparam
    MSize mSize = MSize();
    MINT mFmt = 0;
    MINT32 mBufferCount = 0;
    P2ImgInfo() {}
  };
  P2CBHandler(/* args */);
  ~P2CBHandler();
  MVOID setAcquireCB(BOOLFunc&& func);
  inline MBOOL isValid() const { return (mAcquireCB && mIsStreamBufferValid)
                                        ? MTRUE : MFALSE;}
  inline MBOOL isAcquired() const { return mIsAcquired; }
  inline MBOOL isFetchError() const { return (mState == STATE::FAIL ||
                                              mImageBufferPtrs.empty()); }
  inline MSize getImgSize() const { return mP2ImgInfo.mSize; }
  inline MINT32 getBufferCount() const { return mP2ImgInfo.mBufferCount; }
  MVOID doAcquire();

 public:
  P2ImgInfo mP2ImgInfo;
  std::vector<mcam::IImageBuffer*> mImageBufferPtrs;
  MBOOL mIsStreamBufferValid = MTRUE;

 private:
  MBOOL mIsAcquired = MFALSE;
  enum STATE { NONE, SUCCEED, FAIL };
  STATE mState = NONE;
  BOOLFunc mAcquireCB;
};

class P2CBMetaHandler {
 public:
  P2CBMetaHandler(/* args */);
  ~P2CBMetaHandler();
  MVOID setAcquireCB(BOOLFunc&& func);
  MVOID setAcquireCBTimestamp(std::function<void(MUINT32, P1TSInfo&)>&& func);
  inline MBOOL isValid() const { return (mAcquireCB) ? MTRUE : MFALSE; }
  inline MBOOL isAcquired() const { return mIsAcquired; }
  inline MBOOL isFetchError() const { return (mState == STATE::FAIL ||
                                              mMetadataPtr == nullptr); }
  MVOID doAcquire();
  MVOID getTimestamp(MUINT32 sensorID, P1TSInfo& p1TSInfo);

 public:
  IMetadata* mMetadataPtr = nullptr;

 private:
  MBOOL mIsAcquired = MFALSE;
  enum STATE { NONE, SUCCEED, FAIL };
  STATE mState = NONE;
  BOOLFunc mAcquireCB;
  std::function<void(MUINT32, P1TSInfo&)> mAcquireCBTimestamp;
};

class P2AppCBHandler {
 public:
  struct P2ImgInfo {
    // size has to be set if setExtparam
    MSize mSize = MSize();
    MINT mFmt = 0;
    MINT32 mBufferCount = 0;
    P2ImgInfo() {}
  };
  P2AppCBHandler(/* args */);
  ~P2AppCBHandler();
  MVOID setAcquireCB(BOOLFunc&& func);
  inline MBOOL isValid() const { return (mAcquireCB) ? MTRUE : MFALSE;}
  inline MBOOL isAcquired() const { return mIsAcquired; }
  inline MBOOL isFetchError() const { return (mState == STATE::FAIL ||
                                              mImageBufferPtrs.empty()); }
  inline MSize getImgSize() const { return mP2ImgInfo.mSize; }
  inline MINT32 getBufferCount() const { return mP2ImgInfo.mBufferCount; }
  MVOID doAcquire();

 public:
  P2ImgInfo mP2ImgInfo;
  std::vector<mcam::IImageBuffer*> mImageBufferPtrs;

 private:
  MBOOL mIsAcquired = MFALSE;
  enum STATE { NONE, SUCCEED, FAIL };
  STATE mState = NONE;
  BOOLFunc mAcquireCB;
};

}  // namespace P2Util
}  // namespace Feature
}  // namespace NSCam

#endif  // INCLUDE_MTKCAM_CORE_FEATURE_UTILS_P2_P2CBHANDLER_H_
