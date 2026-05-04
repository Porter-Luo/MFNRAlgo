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

#include "featurePipe/streaming/NextIO_Type.h"

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {

SrcDesc::SrcDesc() {
}

SrcDesc::SrcDesc(const PPUtil::SENSOR_ID& sensorID, unsigned batchIndex)
  : mSensorID(sensorID)
  , mBatchIndex(batchIndex) {
}

bool SrcDesc::operator==(const SrcDesc& rhs) const {
  return (mSensorID == rhs.mSensorID) &&
         (mBatchIndex == rhs.mBatchIndex);
}

bool NextAttr::operator==(const NextAttr& rhs) const {
  return (mOutAttr == rhs.mOutAttr) &&
         (mHighQuality == rhs.mHighQuality) &&
         (mReadOnly == rhs.mReadOnly) &&
         (mRatioCrop == rhs.mRatioCrop);
}

NextBufHolder::NextBufHolder() {
}

NextBufHolder::NextBufHolder(const Pool_T& pool)
  :mPool(pool) {
}

ImgBuffer NextBufHolder::acquire(const unsigned poolID) {
  std::lock_guard<std::mutex> lk(mMutex);
    if (mPool && !mSave) {
      mSave = mPool->requestIIBuffer(poolID);
    }
    return mSave;
}

NextAttr::NextAttr() {
}

NextIO::NextIO() {
}

NextIO::NextIO(const PPUtil::SENSOR_ID& sensor)
  : mIsValid(true)
  , mSrc(sensor) {
}

NextIO::NextIO(const SrcDesc& src, const NextAttr& attr)
  : mIsValid(true)
  , mSrc(src)
  , mAttr(attr) {
}

NextIO::NextIO(const NextIO_Stream& stream,
               const SrcDesc& src, const NextAttr& attr)
  : mIsValid(true)
  , mStream(stream)
  , mSrc(src)
  , mAttr(attr) {
}

NextIO::operator bool() const {
  return mIsValid;
}

bool NextIO::needCrop() const {
  return mAttr.mRatioCrop || mAttr.mOutAttr.isCropValid();
}

bool NextIO::isShareable(const NextIO& rhs) const {
  return mAttr.mReadOnly && (mSrc == rhs.mSrc) &&
        (mAttr == rhs.mAttr) && (mFormat == rhs.mFormat);
}

bool NextIO::isHighPriority() const {
  return mAttr.mHighPriority;
}

void NextIO::acquireBuffer() {
  if (!mBuffer) {
    mAppCBHolder->doAcquire();
    mBuffer = mAppCBHolder->isFetchError() ? NULL :
                makeIIBuffer(mAppCBHolder->mImageBufferPtrs[mBufIdx]);
  }
}

}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam
