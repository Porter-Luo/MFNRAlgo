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

#ifndef INCLUDE_MTKCAM_CORE_FEATURE_PPUTIL_AUTOLOG_H_
#define INCLUDE_MTKCAM_CORE_FEATURE_PPUTIL_AUTOLOG_H_

#include <mtkcam-interfaces/def/common.h>

#include <stdarg.h>
#include <stdio.h>

#include <algorithm>
#include <functional>
#include <string>

namespace NSCam {
namespace PPUtil {

template <unsigned N = 900>
class AutoLogN {
 public:
  using FUNC_PRINTER = std::function<void(const char* str)>;

 public:
  template <typename PRINTER_T>
  explicit AutoLogN(const PRINTER_T& printer, const char* str = NULL);
  AutoLogN(const AutoLogN& src) = delete;
  AutoLogN& operator=(const AutoLogN& src) = delete;
  ~AutoLogN();

  template <typename... Args> int print(const char* fmt, Args... args);
  template <typename LIST, typename PRINT_T>
  void printList(const LIST& list, const char* prefix,
                 const PRINT_T& printT, const char* suffix = "");
  template <typename LIST, typename PRINT_T>
  void printValidList(const LIST& list, const char* prefix,
                      const PRINT_T& printT, const char* suffix = "");
  template <typename T> void printSizes(const char* nama, const T& sizes);
  void flush();
  size_t length() const;

 private:
  typedef std::function<int(char*, size_t)> PRINTF_ARGS_FN;
  int append(const PRINTF_ARGS_FN& argsFn);
  void callPrinter(const char* str);
  void flushLine();

 private:
  template <typename... Args>
  PRINTF_ARGS_FN TO_PRINTF_ARGS_FN(const char* fmt, Args... args) const {
    return [=](char* buf, size_t n) -> int {
      return fmt ? snprintf(buf, n, fmt, args...) : -1;
    };
  }

  PRINTF_ARGS_FN TO_PRINTF_ARGS_FN(const char* fmt) const {
    return [=](char* buf, size_t n) -> int {
      return fmt ? snprintf(buf, n, "%s", fmt) : -1;
    };
  }

  int mySnprintf(char* buf, size_t n, const PRINTF_ARGS_FN& argsFn) const {
    return argsFn ? argsFn(buf, n) : -1;
  }

 private:
  constexpr static size_t S_SIZE = N + 1024;
  constexpr static size_t S_THRESHOLD_100 = N;
  constexpr static size_t S_THRESHOLD_90 = N * 0.9;
  char mStr[S_SIZE] = {0};
  size_t mLen = 0;
  FUNC_PRINTER mPrinter;
};

template <unsigned N>
template <typename PRINTER_T>
AutoLogN<N>::AutoLogN(const PRINTER_T& printer, const char* str)
  : mPrinter(printer) {
  if (str) {
    print("%s", str);
  }
}

template <unsigned N>
AutoLogN<N>::~AutoLogN() {
  flush();
}

template <unsigned N>
template <typename... Args>
int AutoLogN<N>::print(const char* fmt, Args... args) {
  return append(TO_PRINTF_ARGS_FN(fmt, args...));
}

template <unsigned N>
template <typename LIST, typename PRINT_T>
void AutoLogN<N>::printList(const LIST& list, const char* prefix,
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
void AutoLogN<N>::printValidList(const LIST& list, const char* prefix,
                                 const PRINT_T& printT, const char* suffix) {
  if (!list.empty()) {
    printList(list, prefix, printT, suffix);
  }
}

template <unsigned N>
template <typename T>
void AutoLogN<N>::printSizes(const char* name, const T& sizes) {
  print("%s[%zu]=[", name, sizes.size());
  for (size_t i = 0, n = sizes.size(); i < n; ++i) {
    print("%s(%dx%d)", i ? "," : "", sizes[i].w, sizes[i].h);
  }
  print("]");
}

template <unsigned N>
void AutoLogN<N>::flush() {
  callPrinter(mStr);
  mStr[0] = '\0';
  mLen = 0;
}

template <unsigned N>
size_t AutoLogN<N>::length() const {
  return mLen;
}

template <unsigned N>
int AutoLogN<N>::append(const PRINTF_ARGS_FN& argsFn) {
  int len = mySnprintf(mStr + mLen, S_SIZE - mLen, argsFn);
  if (len < 0) {
    flush();
    len = mySnprintf(mStr + mLen, S_SIZE - mLen, argsFn);
  }
  if (len > 0) {
    mLen += len;
    flushLine();
  }
  return len;
}

template <unsigned N>
void AutoLogN<N>::flushLine() {
  if (mLen && mLen > S_THRESHOLD_90) {
    size_t last = 0;
    for (last = mLen-1; last > 0; --last) {
      if (mStr[last] == '\n') {
        break;
      }
    }
    if (mLen - last > S_THRESHOLD_100) {
      flush();
    } else if (last > S_THRESHOLD_90) {
      mStr[last] = '\0';
      callPrinter(mStr);
      memcpy(mStr, mStr+last+1, mLen - last);
      mLen = mLen - last - 1;
    }
  }
}

template <unsigned N>
void AutoLogN<N>::callPrinter(const char* str) {
  if (mPrinter && str) {
    mPrinter(str);
  }
}

using AutoLog = AutoLogN<>;

}  // namespace PPUtil
}  // namespace NSCam

#endif  // INCLUDE_MTKCAM_CORE_FEATURE_PPUTIL_AUTOLOG_H_
