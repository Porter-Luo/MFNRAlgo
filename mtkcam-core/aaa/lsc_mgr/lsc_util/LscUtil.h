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

#ifndef AAA_LSC_MGR_LSC_UTIL_LSCUTIL_H_
#define AAA_LSC_MGR_LSC_UTIL_LSCUTIL_H_

#include <errno.h>
#include <mtkcam-interfaces/utils/debug/Properties.h>
#include <mtkcam-interfaces/utils/std/Log.h>
#include <mtkcam-interfaces/utils/std/Trace.h>
#include <mtkcam-interfaces/utils/std/ULog.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <vector>
// #include <utils/StrongPointer.h>

#define MAX(a, b) ((a) < (b) ? (b) : (a))
#define MIN(a, b) ((a) < (b) ? (a) : (b))
#define ABS(a) ((a) > 0 ? (a) : -(a))
#define ROUND(a) \
  ((a) > 0.0f ? static_cast<int>(a + 0.5f) : static_cast<int>(a - 0.5f))

#define LSC_LOG_BEGIN(fmt, arg...) \
  CAM_ULOGI(NSCam::Utils::ULog::MOD_HALISP_REQUEST, \
    "[%s +] " fmt, __FUNCTION__, ##arg)
#define LSC_LOG_END(fmt, arg...) \
  CAM_ULOGI(NSCam::Utils::ULog::MOD_HALISP_REQUEST, \
    "[%s -] " fmt, __FUNCTION__, ##arg)
#define LSC_LOG(fmt, arg...) \
  CAM_ULOGD(NSCam::Utils::ULog::MOD_HALISP_REQUEST, \
    "[%s] " fmt, __FUNCTION__, ##arg)
#define LSC_LOGI(fmt, arg...) \
  CAM_ULOGI(NSCam::Utils::ULog::MOD_HALISP_REQUEST, \
    "[%s] " fmt, __FUNCTION__, ##arg)
#define LSC_ERR(fmt, arg...) \
  CAM_ULOGE(NSCam::Utils::ULog::MOD_HALISP_REQUEST, \
    "[%s] " fmt, __FUNCTION__, ##arg)
#define LSC_WRN(fmt, arg...) \
  CAM_ULOGW(NSCam::Utils::ULog::MOD_HALISP_REQUEST, \
    "[%s] " fmt, __FUNCTION__, ##arg)
#define LSC_LOG_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      LSC_LOG(__VA_ARGS__);   \
    }                         \
  } while (0)

#define LSC_ASSERT(cond, fmt, arg...) \
      CAM_ULOG_ASSERT(NSCam::Utils::ULog::MOD_HALISP_REQUEST, cond, fmt, ##arg)

#define LSC_FPRINTF(...)\
    if (fprintf(__VA_ARGS__) < 0)\
    {\
        CAM_LOGD("fprintf return negative result.");\
    }

#define LSC_FCLOSE(...)\
    if (fclose(__VA_ARGS__) < 0)\
    {\
        CAM_LOGD("fclose return negative result.");\
    }

#define LSC_SNPRINTF(...)        \
  if (snprintf(__VA_ARGS__) < 0) \
  { LSC_WRN("snprintf return negative result."); }

#if MTKCAM_HAVE_AEE_FEATURE == 1
#include <mtkcam-interfaces/utils/std/Aee.h>
#define LSC_ASSERT_CHECK_FAIL(message, arg...) \
    do { \
        NSCam::Utils::Aee::triggerAeeException( \
            "LscMgr", \
            NULL, \
            message, ##arg); \
        int ret = raise(SIGKILL); \
        if (ret != 0) { \
          LSC_ERR("raise(SIGKILL %d)", ret); \
        }  \
    } while (0)
#else
#define LSC_ASSERT_CHECK_FAIL(message, arg...) \
    LSC_ERR(message, ##arg);
#endif

#endif  // AAA_LSC_MGR_LSC_UTIL_LSCUTIL_H_
