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
 * MediaTek Inc. (C) 2021. All rights reserved.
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

#ifndef FEATURE_CORE_FEATUREPIPE_STREAMING_NEXTIO_TYPE_H_
#define FEATURE_CORE_FEATUREPIPE_STREAMING_NEXTIO_TYPE_H_

#include <fpipe/IIBuffer.h>
#include <fpipe/BufferPool.h>
#include <mtkcam-core/feature/pputil/PPIO_type.h>
#include <SFPDataID.h>
#include "NextIO_StreamSet.h"

#include <list>
#include <memory>
#include <mutex>
namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {

using PPUtil::P2AppCBHandler;

class StreamingFeatureNode;

class SrcDesc {
 public:
  SrcDesc();
  explicit SrcDesc(const PPUtil::SENSOR_ID& sensorID, unsigned batchIndex = 0);
  bool operator==(const SrcDesc& rhs) const;

  template <typename Log>
  void print(Log& log, const char* prefix = NULL) const {
    log.print("%ssrc=s%db%d",
              prefix ? prefix : "", mSensorID.u32(), mBatchIndex);
  }

 public:
  PPUtil::SENSOR_ID mSensorID;
  unsigned mBatchIndex = 0;
};

class NextAttr {
 public:
  NextAttr();
  bool operator==(const NextAttr& rhs) const;

 public:
  template <typename Log>
  void print(Log& log, const char* prefix = NULL) const {
    log.print("%sIQ/RO/DZcrop/LL/HP=%d/%d/%d/%d/%d",
              prefix ? prefix : "",
              mHighQuality, mReadOnly, mRatioCrop,
              mLoselessCrop, mHighPriority);
    mOutAttr.print(log);
  }

 public:
  PPUtil::OutAttr mOutAttr = PPUtil::OutAttr();
  bool mHighQuality = true;
  bool mReadOnly = false;
  bool mRatioCrop = false;
  bool mLoselessCrop = false;
  bool mHighPriority = false;
};

class NextBufHolder {
 public:
  using Pool_T = std::shared_ptr<IBufferPool>;

 public:
  NextBufHolder();
  explicit NextBufHolder(const Pool_T& pool);
  ImgBuffer acquire(const unsigned poolID = 0);
 private:
  Pool_T mPool = nullptr;
  ImgBuffer mSave;
  std::mutex mMutex;
};

class NextIO {
 public:
  using NODE_T = StreamingFeatureNode;

 public:
  NextIO();
  explicit NextIO(const PPUtil::SENSOR_ID& sensor);
  NextIO(const SrcDesc& src, const NextAttr& attr);
  NextIO(const NextIO_Stream& stream, const SrcDesc& src, const NextAttr& attr);
  operator bool() const;
  bool needCrop() const;
  bool isShareable(const NextIO& rhs) const;
  bool isHighPriority() const;
  void acquireBuffer();

  template <typename Log>
  void print(Log& log) const {
    log.print("valid=%d stream=%s%s buffer=%p/%p",
              mIsValid, mStream.c_str(), mIsAppOut ? "(out)" : "(work)",
              mNextBufHolder.get(), mBuffer ? mBuffer->getBufPtr() : NULL);
    mSrc.print(log, " ");
    mAttr.print(log, " ");
  }

 public:
  const NODE_T *mUser = NULL;
  bool mIsValid = false;
  bool mIsAppOut = false;
  // for sharedBufferPool
  unsigned mPoolID = 0;
  NextIO_Stream mStream;
  DataID mNextID = ID_INVALID;
  SrcDesc mSrc;
  NextAttr mAttr;
  ImgBuffer mBuffer;
  int mBufIdx = 0;
  EImageFormat mFormat = eImgFmt_UNKNOWN;
  std::shared_ptr<P2AppCBHandler> mAppCBHolder = NULL;
  std::shared_ptr<NextBufHolder> mNextBufHolder;
  PPUtil::PQTccsoPtr mTccso;
};

using NextIOList = std::list<NextIO>;

}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam

#endif  // FEATURE_CORE_FEATUREPIPE_STREAMING_NEXTIO_TYPE_H_
