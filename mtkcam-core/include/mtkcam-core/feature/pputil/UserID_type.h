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
 * MediaTek Inc. (C) 2016. All rights reserved.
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

#ifndef INCLUDE_MTKCAM_CORE_FEATURE_PPUTIL_USERID_TYPE_H_
#define INCLUDE_MTKCAM_CORE_FEATURE_PPUTIL_USERID_TYPE_H_

#include <cstddef>
#include <cstdint>
#include <cstring>
#include <functional>

#pragma push_macro("_implicit")
#define _implicit

// define makeUserID begin
#define makeUserID(name)                                                      \
([]() -> NSCam::PPUtil::UserID {                                        \
  constexpr NSCam::PPUtil::UserID id(name);                                   \
  return id;                                                                  \
})()                                                                          \
// define makeUserID end

namespace NSCam {
namespace PPUtil {

#pragma push_macro("_implicit")
#define _implicit

class UserID {
 public:
  constexpr UserID() {
  }

  template <size_t N, typename = std::enable_if_t< N >= 1>>
  _implicit constexpr UserID(const char (&str)[N])
    : UserID(str, std::make_index_sequence<N-1>{}) {
    static_assert(N >= 1 && N <= 8, "Invalid UserID length (1~8) bytes");
  }

  explicit operator bool() const {
    return !!mStr[0];
  }

  bool operator <(const UserID& rhs) const {
    return u64() < rhs.u64();
  }

  bool isValid() const {
    return !!mStr[0];
  }

  bool match(const char* str) const {
    return str && (strcmp(mStr, str) == 0);
  }

  const char* c_str() const {
    return mStr;
  }

  uint64_t u64() const {
    static_assert(sizeof(uint64_t) >= sizeof(mStr));
    return *(reinterpret_cast<const uint64_t*>(&mStr));
  }

  size_t toHash() const {
    return static_cast<size_t>(u64());
  }

 private:
  template <size_t N, size_t... I>
  constexpr UserID(const char (&str)[N], std::index_sequence<I...>)
    : mStr{str[I]..., '\0'} {
  }

 private:
  char mStr[8] = { 0 };
};

}  // namespace PPUtil
}  // namespace NSCam

namespace std {

template <>
struct hash<NSCam::PPUtil::UserID> {
  std::size_t operator()(const NSCam::PPUtil::UserID& id) const {
    return id.toHash();
  }
};

}  // namespace std

#pragma pop_macro("_implicit")
#endif  // INCLUDE_MTKCAM_CORE_FEATURE_PPUTIL_USERID_TYPE_H_

