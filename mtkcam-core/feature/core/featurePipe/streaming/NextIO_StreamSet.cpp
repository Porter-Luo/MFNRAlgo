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

#include "featurePipe/streaming/NextIO_StreamSet.h"

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {

decltype(NextIO_Stream::mAllIDs) NextIO_Stream::mAllIDs;

NextIO_Stream::NextIO_Stream() {
  static_assert(static_cast<std::underlying_type<ID>::type>(ID::UNKNOWN) < 30,
                "number of stream ID exceeds mask limit");
}

NextIO_Stream::NextIO_Stream(ID id)
  : mID(id) {
}

bool NextIO_Stream::isValid() const {
  return isValid(mID);
}

uint32_t NextIO_Stream::u32() const {
  return u32(mID);
}

const char* NextIO_Stream::c_str() const {
  return toName(mID);
}

NextIO_Stream::operator bool() const {
  return isValid();
}

bool NextIO_Stream::operator==(const NextIO_Stream& rhs) const {
  return mID == rhs.mID;
}

bool NextIO_Stream::operator!=(const NextIO_Stream& rhs) const {
  return mID != rhs.mID;
}

bool NextIO_Stream::operator<(const NextIO_Stream& rhs) const {
  return mID < rhs.mID;
}

bool NextIO_Stream::isPreview() const {
  return (mID == ID::PREVIEW) || (mID == ID::PREVIEW_2);
}

bool NextIO_Stream::isRecord() const {
  return (mID == ID::RECORD) || (mID == ID::RECORD_2);
}

bool NextIO_Stream::isPhysical() const {
  return (mID == ID::PHYSICAL) || (mID == ID::PHYSICAL_2);
}

bool NextIO_Stream::isAsync() const {
  return (mID == ID::ASYNC);
}

unsigned NextIO_Stream::toMask() const {
  return toMask(mID);
}

bool NextIO_Stream::isValid(ID id) {
  return (id != ID::UNKNOWN);
}

uint32_t NextIO_Stream::u32(ID id) {
  return static_cast<std::underlying_type<ID>::type>(id);
}

unsigned NextIO_Stream::toMask(ID id) {
  unsigned mask = 0;
  if (isValid(id)) {
    mask = 1 << u32(id);
  }
  return mask;
}

NextIO_StreamSet::NextIO_StreamSet() {
}

NextIO_StreamSet::NextIO_StreamSet(const Stream_T& stream) {
  insert(stream);
}

bool NextIO_StreamSet::empty() const {
  return USE_MASK ? !mStreamSetO2 : mStreamSet.empty();
}

size_t NextIO_StreamSet::size() const {
  return USE_MASK ? doSizeO2() : doSize();
}

void NextIO_StreamSet::insert(const Stream_T& stream) {
  return USE_MASK ? doInsertO2(stream) : doInsert(stream);
}

size_t NextIO_StreamSet::count(const Stream_T& stream) const {
  return USE_MASK ? doCountO2(stream) : doCount(stream);
}

bool NextIO_StreamSet::has(const NextIO_StreamSet& rhs) const {
  return USE_MASK ? doHasO2(rhs) : doHas(rhs);
}

size_t NextIO_StreamSet::doSize() const {
  return mStreamSet.size();
}

size_t NextIO_StreamSet::doSizeO2() const {
  size_t size = 0;
  for (unsigned mask = mStreamSetO2; mask; mask >>= 1) {
    if (mask & 0x01) {
      ++size;
    }
  }
  return size;
}

void NextIO_StreamSet::doInsert(const Stream_T& stream) {
  mStreamSet.insert(stream);
}

void NextIO_StreamSet::doInsertO2(const Stream_T& stream) {
  mStreamSetO2 |= stream.toMask();
}

size_t NextIO_StreamSet::doCount(const Stream_T& stream) const {
  return mStreamSet.count(stream);
}

size_t NextIO_StreamSet::doCountO2(const Stream_T& stream) const {
  return !!(mStreamSetO2 & stream.toMask());
}

bool NextIO_StreamSet::doHas(const NextIO_StreamSet& rhs) const {
  bool ret = false;
  for (const auto& target : mStreamSet) {
    if (rhs.mStreamSet.count(target)) {
      ret = true;
      break;
    }
  }
  return ret;
}

bool NextIO_StreamSet::doHasO2(const NextIO_StreamSet& rhs) const {
  return !!(mStreamSetO2 & rhs.mStreamSetO2);
}

}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam
