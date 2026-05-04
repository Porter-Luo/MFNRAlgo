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
 * MediaTek Inc. (C) 2020. All rights reserved.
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
#ifndef IPC_WRAPPER_COMMON_INC_IPCLOG_H_
#define IPC_WRAPPER_COMMON_INC_IPCLOG_H_

#include <mtkcam-interfaces/utils/std/ULog.h>
#include <chrono>

#define IPC_DEBUG_LOG_PROPERTY "vendor.debug.ipc.log"
#define IPC_DEBUG_EXETIME_PROPERTY "vendor.debug.ipc.exetime.log"

namespace NSCam {
namespace ipc {
namespace wrapper {

CAM_ULOG_DECLARE_MODULE_ID(MOD_HALIPC_BASIC);

#define IPC_LOGD(FMT, ARG...)                          \
  do {                                                 \
    CAM_ULOGMD("[%s] " FMT "\n", __FUNCTION__, ##ARG); \
  } while (0)

#define IPC_LOGW(FMT, ARG...) \
  do {                        \
    CAM_ULOGMW(               \
        "[%s] "               \
        "warning:" FMT "\n",  \
        __FUNCTION__, ##ARG); \
  } while (0)

#define IPC_LOGE(FMT, ARG...) \
  do {                        \
    CAM_ULOGME(               \
        "[%s] "               \
        "error: " FMT "\n",   \
        __FUNCTION__, ##ARG); \
  } while (0)

#define IPC_LOGA(FMT, COND, ARG...)        \
  do {                                     \
    CAM_ULOGM_ASSERT(COND,                 \
                     "[%s] "               \
                     "error: " FMT "\n",   \
                     __FUNCTION__, ##ARG); \
  } while (0)

#define IPC_LOGD_IF(EN, FMT, ARG...)                     \
  do {                                                   \
    if (EN) {                                            \
      CAM_ULOGMD("[%s] " FMT "\n", __FUNCTION__, ##ARG); \
    }                                                    \
  } while (0)

#define EXECUTION_TIME_TRACE_BEGIN(EN)              \
  typedef std::chrono::high_resolution_clock Clock; \
  typedef std::chrono::milliseconds milliseconds;   \
  Clock::time_point __t0;                           \
  do {                                              \
    if (EN) {                                       \
      __t0 = Clock::now();                          \
    }                                               \
  } while (0)

#define EXECUTION_TIME_TRACE_END(EN)                                           \
  do {                                                                         \
    if (EN) {                                                                  \
      Clock::time_point __t1 = Clock::now();                                   \
      milliseconds ms = std::chrono::duration_cast<milliseconds>(__t1 - __t0); \
      CAM_ULOGMD("[TIMETRACE][%s] %" PRId64 " ms", __FUNCTION__, ms.count());  \
    }                                                                          \
  } while (0)

/**
 * Use to check input parameter and if failed, return err_code and print error
 * message
 */
#define VOID_VALUE
#define CheckError(condition, err_code, err_msg, args...) \
  do {                                                    \
    if (condition) {                                      \
      IPC_LOGE(err_msg, ##args);                          \
      return err_code;                                    \
    }                                                     \
  } while (0)

}  // namespace wrapper
}  // namespace ipc
}  // namespace NSCam

#endif  // IPC_WRAPPER_COMMON_INC_IPCLOG_H_
