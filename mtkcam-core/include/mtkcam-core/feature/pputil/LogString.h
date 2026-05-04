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

#ifndef INCLUDE_MTKCAM_CORE_FEATURE_PPUTIL_LOGSTRING_H_
#define INCLUDE_MTKCAM_CORE_FEATURE_PPUTIL_LOGSTRING_H_

#include <mtkcam-interfaces/def/common.h>

#include <stdarg.h>
#include <stdio.h>

#include <algorithm>
#include <functional>
#include <string>

namespace NSCam {
namespace PPUtil {

template <unsigned N = 2048>
class LogStringN {
 private:
  typedef std::function<int(char*, size_t)> PRINTF_ARGS_FN;
  PRINTF_ARGS_FN TO_PRINTF_ARGS_FN(const char* fmt) {
    return [=](char* buf, size_t n) -> int {
      return fmt ? snprintf(buf, n, "%s", fmt) : -1;
    };
  }
  template <typename... Args>
  PRINTF_ARGS_FN TO_PRINTF_ARGS_FN(const char* fmt, Args... args) {
    return [=](char* buf, size_t n) -> int {
      return fmt ? snprintf(buf, n, fmt, args...) : -1;
    };
  }
  int mySnprintf(char* buf, size_t n, const PRINTF_ARGS_FN& argsFn) {
    return argsFn ? argsFn(buf, n) : -1;
  }

 public:
  LogStringN();
  explicit LogStringN(size_t size);
  LogStringN(const LogStringN& src);
  LogStringN& operator=(const LogStringN& src);
  ~LogStringN();

  template <typename... Args> int print(const char* fmt, Args... args);
  template <typename LIST, typename PRINT_T>
  void printList(const LIST& list, const char* prefix,
                 const PRINT_T& printT, const char* suffix = "");
  template <typename LIST, typename PRINT_T>
  void printValidList(const LIST& list, const char* prefix,
                      const PRINT_T& printT, const char* suffix = "");
  template <typename T> void printSizes(const char* nama, const T& sizes);
  void clear();

  const char* c_str() const;
  size_t length() const;
  size_t size() const;

 private:
  void copy(const LogStringN& src);
  int _append(const PRINTF_ARGS_FN& argsFn);

 private:
  constexpr static size_t mSize = N > 1 ? N : 1;
  char mStr[mSize] = {0};
  size_t mLen = 0;
  bool mFull = false;
};

template <unsigned N>
LogStringN<N>::LogStringN() {}

template <unsigned N>
LogStringN<N>::LogStringN(const LogStringN& src) {
  copy(src);
}

template <unsigned N>
LogStringN<N>& LogStringN<N>::operator=(
    const LogStringN<N>& src) {
  copy(src);
  return *this;
}

template <unsigned N>
LogStringN<N>::~LogStringN() {
}

template <unsigned N>
template <typename... Args>
int LogStringN<N>::print(const char* fmt, Args... args) {
  return _append(TO_PRINTF_ARGS_FN(fmt, args...));
}

template <unsigned N>
int LogStringN<N>::_append(const PRINTF_ARGS_FN& argsFn) {
  int len = 0;
  if (!mFull) {
    len = mySnprintf(mStr + mLen, mSize - mLen, argsFn);
    if (len < 0) {
      mFull = true;
      mLen = strlen(mStr);
    } else {
      mLen += len;
      if (mLen >= mSize) {
        mFull = true;
        mLen = mSize - 1;
      }
    }
  }
  return len;
}

template <unsigned N>
template <typename LIST, typename PRINT_T>
void LogStringN<N>::printList(const LIST& list, const char* prefix,
                              const PRINT_T& printT, const char* suffix) {
  print("%s[%zu]=[", prefix ? prefix : "", list.size());
  int i = 0;
  for (const auto& element : list) {
    printT(*this, i++ ? ", " : "", element);
  }
  print("]%s", suffix ? suffix : "");
}

template <unsigned N>
template <typename LIST, typename PRINT_T>
void LogStringN<N>::printValidList(const LIST& list, const char* prefix,
                                   const PRINT_T& printT, const char* suffix) {
  if (!list.empty()) {
    printList(list, prefix, printT, suffix);
  }
}

template <unsigned N>
template <typename T>
void LogStringN<N>::printSizes(const char* name, const T& sizes) {
  print("%s[%zu]=[", name, sizes.size());
  for (size_t i = 0, n = sizes.size(); i < n; ++i) {
    print("%s(%dx%d)", i ? "," : "", sizes[i].w, sizes[i].h);
  }
  print("]");
}

template <unsigned N>
void LogStringN<N>::clear() {
  mStr[0] = '\0';
  mLen = 0;
  mFull = false;
}

template <unsigned N>
const char* LogStringN<N>::c_str() const {
  return mStr;
}

template <unsigned N>
size_t LogStringN<N>::length() const {
  return mLen;
}

template <unsigned N>
size_t LogStringN<N>::size() const {
  return mSize;
}

template <unsigned N>
void LogStringN<N>::copy(const LogStringN<N>& src) {
  if (mStr != src.mStr) {
    memcpy(mStr, src.mStr, std::min(src.mLen+1, mSize));
    mLen = src.mLen;
    mFull = src.mFull;
  }
}

using LogString = LogStringN<>;

}  // namespace PPUtil
}  // namespace NSCam

#endif  // INCLUDE_MTKCAM_CORE_FEATURE_PPUTIL_LOGSTRING_H_
