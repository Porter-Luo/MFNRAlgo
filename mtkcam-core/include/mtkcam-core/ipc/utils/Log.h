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

#ifndef INCLUDE_MTKCAM_CORE_IPC_UTILS_LOG_H_
#define INCLUDE_MTKCAM_CORE_IPC_UTILS_LOG_H_

#include "mtkcam-interfaces/utils/std/ULog.h"

namespace NSCam {
namespace ipc {
namespace utils {

class LogSetting {
 public:
  static int32_t logLevel();

 private:
  static int32_t sLogLevel;
};

#ifdef SB_LOGD
#undef SB_LOGD
#endif

#ifdef SB_LOGD2
#undef SB_LOGD2
#endif

#ifdef SB_LOGW
#undef SB_LOGW
#endif

#ifdef SB_LOGE
#undef SB_LOGE
#endif

#ifdef SB_LOGV
#undef SB_LOGV
#endif

#ifdef SB_LOGI
#undef SB_LOGI
#endif

// debug log level one
// (general info)
#define SB_LOGD(fmt, arg...)                         \
  do {                                               \
    if (ipc::utils::LogSetting::logLevel() >= 1) {   \
      CAM_ULOGMD("[%s] " fmt, __FUNCTION__, ##arg);  \
    }                                                \
  } while (0)

// debug log level two [for future purpose]
// (more detailed info)
#define SB_LOGD2(fmt, arg...)                        \
  do {                                               \
    if (ipc::utils::LogSetting::logLevel() >= 2) {   \
      CAM_ULOGMD("[%s] " fmt, __FUNCTION__, ##arg);  \
    }                                                \
  } while (0)

// warning log level
#define SB_LOGW(fmt, arg...)                         \
  do {                                               \
    if (ipc::utils::LogSetting::logLevel() >= 1) {   \
      CAM_ULOGMW("[%s] " fmt, __FUNCTION__, ##arg);  \
    }                                                \
  } while (0)

// error log level
#define SB_LOGE(fmt, arg...)                         \
  do {                                               \
    if (ipc::utils::LogSetting::logLevel() >= 1) {   \
      CAM_ULOGME("[%s] " fmt, __FUNCTION__, ##arg);  \
    }                                                \
  } while (0)

// verbose log level
#define SB_LOGV(fmt, arg...)                         \
  do {                                               \
    if (ipc::utils::LogSetting::logLevel() >= 1) {   \
      CAM_ULOGMV("[%s] " fmt, __FUNCTION__, ##arg);  \
    }                                                \
  } while (0)

// info log level
#define SB_LOGI(fmt, arg...)                         \
  do {                                               \
    if (ipc::utils::LogSetting::logLevel() >= 1) {   \
      CAM_ULOGMI("[%s] " fmt, __FUNCTION__, ##arg);  \
    }                                                \
  } while (0)

}  // namespace utils
}  // namespace ipc
}  // namespace NSCam

#endif  // INCLUDE_MTKCAM_CORE_IPC_UTILS_LOG_H_
