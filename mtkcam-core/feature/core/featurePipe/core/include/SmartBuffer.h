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

#ifndef FEATURE_CORE_FEATUREPIPE_CORE_INCLUDE_SMARTBUFFER_H_
#define FEATURE_CORE_FEATUREPIPE_CORE_INCLUDE_SMARTBUFFER_H_

#include <memory>

#define COMPARE(op)                                                     \
  inline bool operator op(const sb<T>& o) const {                       \
    return mPtr.get() op o.mPtr;                                        \
  }                                                                     \
  inline bool operator op(const T* o) const { return mPtr.get() op o; } \
  template <typename U>                                                 \
  inline bool operator op(const sb<U>& o) const {                       \
    return mPtr.get() op o.mPtr;                                        \
  }                                                                     \
  template <typename U>                                                 \
  inline bool operator op(const U* o) const {                           \
    return mPtr.get() op o;                                             \
  }

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {

template <typename T>
class sb {
 public:
  sb() {}

  sb(const sb<T>& other);
  explicit sb(const std::shared_ptr<T>& other);
  explicit sb(nullptr_t);
  ~sb();

  sb& operator=(const sb<T>& other);
  sb& operator=(const std::shared_ptr<T>& other);
  sb& operator=(nullptr_t);

  inline T& operator*() const { return *mPtr; }
  inline T* operator->() const { return mPtr.get(); }
  inline T* get() const { return mPtr.get(); }

  inline explicit operator bool() const { return (mPtr != NULL); }

  COMPARE(==);
  COMPARE(!=);

 private:
  void inc(const std::shared_ptr<T>& ptr);
  void dec(const std::shared_ptr<T>& ptr);
  std::shared_ptr<T> mPtr;
};

template <typename T>
void sb<T>::inc(const std::shared_ptr<T>& ptr) {
  if (ptr != NULL) {
    ptr->incSbCount();
  }
}

template <typename T>
void sb<T>::dec(const std::shared_ptr<T>& ptr) {
  if (ptr != NULL) {
    ptr->decSbCount();
  }
}

template <typename T>
sb<T>::sb(const sb<T>& other) : mPtr(other.mPtr) {
  inc(mPtr);
}

template <typename T>
sb<T>::sb(const std::shared_ptr<T>& other) : mPtr(other) {
  inc(mPtr);
}

template <typename T>
sb<T>::sb(nullptr_t) : mPtr(nullptr) {}

template <typename T>
sb<T>::~sb() {
  dec(mPtr);
}

template <typename T>
sb<T>& sb<T>::operator=(const sb<T>& other) {
  std::shared_ptr<T> otherPtr(other.mPtr);
  inc(otherPtr);
  dec(mPtr);
  mPtr = otherPtr;
  return *this;
}

template <typename T>
sb<T>& sb<T>::operator=(const std::shared_ptr<T>& other) {
  inc(other);
  dec(mPtr);
  mPtr = other;
  return *this;
}

template <typename T>
sb<T>& sb<T>::operator=(nullptr_t) {
  dec(mPtr);
  mPtr = nullptr;
  return *this;
}

#undef COMPARE

}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam

#endif  // FEATURE_CORE_FEATUREPIPE_CORE_INCLUDE_SMARTBUFFER_H_
