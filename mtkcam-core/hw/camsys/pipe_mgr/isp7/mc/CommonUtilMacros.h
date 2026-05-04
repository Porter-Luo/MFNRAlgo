/*
 * Copyright (C) 2014-2017 Intel Corporation
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *      http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

#ifndef HW_CAMSYS_PIPE_MGR_ISP7_MC_COMMONUTILMACROS_H_
#define HW_CAMSYS_PIPE_MGR_ISP7_MC_COMMONUTILMACROS_H_

#include <errno.h>

#include <algorithm>
#include <string>

#if 0
enum class EV4L2Api : int {
  OK = 0,                             // Naming reviewed
  NO_ERROR = OK,                      // Naming reviewed
  UNKNOWN_ERROR = (-2147483647 - 1),  // Naming reviewed
  INVALID_OPERATION = -ENOSYS,        // Naming reviewed
  PERMISSION_DENIED = -EPERM,         // Naming reviewed
  NO_INIT = -ENODEV,                  // Naming reviewed
};
#endif

/**
 * Use to check input parameter and if failed, return err_code and print error
 * message
 */
#define VOID_VALUE
#define CheckError(condition, err_code, err_msg, args...) \
  do {                                                    \
    if (condition) {                                      \
      LOGE(err_msg, ##args);                              \
      return err_code;                                    \
    }                                                     \
  } while (0)

/**
 * Use to check input parameter and if failed, return err_code and print warning
 * message, this should be used for non-vital error checking.
 */
#define CheckWarning(condition, err_code, err_msg, args...) \
  do {                                                      \
    if (condition) {                                        \
      LOGW(err_msg, ##args);                                \
      return err_code;                                      \
    }                                                       \
  } while (0)

// macro for memcpy
#ifndef MEMCPY_S
#define MEMCPY_S(dest, dmax, src, smax) \
  memcpy((dest), (src), std::min((size_t)(dmax), (size_t)(smax)))
#endif

#define STDCOPY(dst, src, size) std::copy((src), ((src) + (size)), (dst))

#define CLEAR(x) memset(&(x), 0, sizeof(x))

#define CLEAR_N(x, n) memset(&(x), 0, sizeof(x) * n)

#define STRLEN_S(x) std::char_traits<char>::length(x)

#define PROPERTY_VALUE_MAX 92

#define MAX(a, b) ((a) > (b) ? (a) : (b))
#define MIN(a, b) ((a) < (b) ? (a) : (b))

#define ARRAY_SIZE(array) (sizeof(array) / sizeof((array)[0]))

/**
 * \macro UNUSED
 *  applied to parameters not used in a method in order to avoid the compiler
 *  warning
 */
#define UNUSED(x) (void)(x)

#define UNUSED1(a) (void)(a)
#define UNUSED2(a, b) (void)(a), UNUSED1(b)

#endif  // HW_CAMSYS_PIPE_MGR_ISP7_MC_COMMONUTILMACROS_H_
