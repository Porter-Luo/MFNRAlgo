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
#ifndef HW_AIE_3_0_STREAM_LOG_H_
#define HW_AIE_3_0_STREAM_LOG_H_

#undef __func__
#define __func__ __FUNCTION__

///////////////////////////////////////////////////////////////////////////
//                          Default Settings.                            //
///////////////////////////////////////////////////////////////////////////
#ifndef DBG_LOG_TAG  // Set default DBG_LOG_TAG.
#define DBG_LOG_TAG "AIE_D"
#endif  // DBG_LOG_TAG
#include <log/log.h>

#define LOG_TAG "AIE_D"
#include <mtkcam-interfaces/utils/std/Log.h>
#include <mtkcam-interfaces/utils/std/ULog.h>

#define LDVT_USED 0

CAM_ULOG_DECLARE_MODULE_ID(MOD_DRV_AIE);

///////////////////////////////////////////////////////////////////////////
//                      Base Debug Log Functions                         //
///////////////////////////////////////////////////////////////////////////
#if LDVT_USED
#define BASE_LOG_VRB(fmt, arg...) \
  printf("(%d)[%s] " fmt , ::gettid(), __FUNCTION__, ##arg)
#define BASE_LOG_DBG(fmt, arg...) \
  printf("(%d)[%s] " fmt , ::gettid(), __FUNCTION__, ##arg)
#define BASE_LOG_INF(fmt, arg...) \
  printf("(%d)[%s] " fmt , ::gettid(), __FUNCTION__, ##arg)
#define BASE_LOG_WRN(fmt, arg...) \
  printf("(%d)[%s] " fmt , ::gettid(), __FUNCTION__, ##arg)
#define BASE_LOG_ERR(fmt, arg...) \
  printf("(%d)[%s] " fmt , ::gettid(), __FUNCTION__, ##arg)
#define BASE_LOG_AST(cond, fmt, arg...)                                  \
  do {                                                                   \
    if (!(cond))                                                         \
      printf("[%s, %s, line%04d] ASSERTION FAILED! : " fmt NEW_LINE_CHAR, \
            __FILE__, __func__, __LINE__, ##arg);                        \
  } while (0)
#else
#define BASE_LOG_VRB(fmt, arg...) \
  ALOGI("(%d)[%s] " fmt , ::gettid(), __FUNCTION__, ##arg)
#define BASE_LOG_DBG(fmt, arg...) \
  ALOGI("(%d)[%s] " fmt , ::gettid(), __FUNCTION__, ##arg)
#define BASE_LOG_INF(fmt, arg...) \
  ALOGI("(%d)[%s] " fmt , ::gettid(), __FUNCTION__, ##arg)
#define BASE_LOG_WRN(fmt, arg...) \
  ALOGI("(%d)[%s] " fmt , ::gettid(), __FUNCTION__, ##arg)
#define BASE_LOG_ERR(fmt, arg...) \
  ALOGI("(%d)[%s] " fmt , ::gettid(), __FUNCTION__, ##arg)
#define BASE_LOG_AST(cond, fmt, arg...)                                  \
  do {                                                                   \
    if (!(cond))                                                         \
      XLOGE("[%s, %s, line%04d] ASSERTION FAILED! : " fmt NEW_LINE_CHAR, \
            __FILE__, __func__, __LINE__, ##arg);                        \
  } while (0)
#endif
///////////////////////////////////////////////////////////////////////////
//          Macros for dynamically changing debug log level              //
///////////////////////////////////////////////////////////////////////////
// [Set default debug log level here] (when DBG_LOG_LEVEL_SET() is not called.)
// Change the desired level (and following levels) to true.
// e.g. Change DEBUG and all level below DEBUG to true, then debug level is
// DEBUG.
#define DECLARE_DBG_LOG_VARIABLE(ModuleName)     \
  bool ModuleName##_DbgLogEnable_VERBOSE = true; \
  bool ModuleName##_DbgLogEnable_DEBUG = true;   \
  bool ModuleName##_DbgLogEnable_INFO = true;    \
  bool ModuleName##_DbgLogEnable_WARN = true;    \
  bool ModuleName##_DbgLogEnable_ERROR = true;   \
  bool ModuleName##_DbgLogEnable_ASSERT = true;

#define EXTERN_DBG_LOG_VARIABLE(ModuleName)      \
  extern bool ModuleName##_DbgLogEnable_VERBOSE; \
  extern bool ModuleName##_DbgLogEnable_DEBUG;   \
  extern bool ModuleName##_DbgLogEnable_INFO;    \
  extern bool ModuleName##_DbgLogEnable_WARN;    \
  extern bool ModuleName##_DbgLogEnable_ERROR;   \
  extern bool ModuleName##_DbgLogEnable_ASSERT;

// [Set default debug log level here] (when DBG_LOG_LEVEL_SET() is called.)
// Note: The default value in the property_get() does not controls the default
//       debug log level. It's the position of "default:" in the switch()
//       controls the default debug log level. E.g. put "default:" to case '5'
//       will make default debug level to WARN.
// PropertyStr: the Android property name you will use to control the debug
// level.

#define DBG_LOG_CONFIG(GroupName, ModuleName)

#endif  // HW_AIE_3_0_STREAM_LOG_H_
