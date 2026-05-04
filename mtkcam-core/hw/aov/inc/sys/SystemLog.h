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

#ifndef HW_AOV_INC_SYS_SYSTEMLOG_H_
#define HW_AOV_INC_SYS_SYSTEMLOG_H_

// Vent@20120615: Don't know why "__func__" and "__FUNCTION__" act like
//     "__PRETTY_FUNCTION__". Add following lines as a workaround to make
//     their behavior correct.
#undef __func__
#define __func__ __FUNCTION__

#ifndef LOG_TAG
#define LOG_TAG "AOV"
#endif  // LOG_TAG

///////////////////////////////////////////////////////////////////////////
//                          Default Settings.                            //
///////////////////////////////////////////////////////////////////////////
#ifndef DBG_LOG_TAG  // Set default DBG_LOG_TAG.
#define DBG_LOG_TAG ""
#endif  // DBG_LOG_TAG

///////////////////////////////////////////////////////////////////////////
//                      Base Debug Log Functions                         //
///////////////////////////////////////////////////////////////////////////
#ifndef USING_MTK_LDVT  // Not using LDVT.
#ifdef MTK_LOG_ENABLE
#undef MTK_LOG_ENABLE
#endif
#define MTK_LOG_ENABLE    (1)

#include "mtkcam-interfaces/utils/debug/Properties.h"
#include "mtkcam-interfaces/utils/std/ULog.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_AOV_HAL);

/* XLOG?() already includes a new line char at the end of
 * line, so don't have to add one. */
#define NEW_LINE ""

/* <Verbose>: Show more detail debug information. E.g. Entry/exit
 * of private function; contain of local variable in function or
 * code block; return value of system function/API... */
#define LOG_VRB(fmt, arg...)                                  \
  do {                                                             \
    CAM_ULOGMV(DBG_LOG_TAG "[%s] " fmt NEW_LINE, __func__, ##arg); \
  } while (0)

/*
 * <Debug>: Show general debug information. E.g. Change of state machine;
 * entry point or parameters of Public function or OS callback; Start/end
 * of process thread... */
#define LOG_DBG(fmt, arg...)                                  \
  do {                                                             \
    CAM_ULOGMD(DBG_LOG_TAG "[%s] " fmt NEW_LINE, __func__, ##arg); \
  } while (0)

/*
 * <Info>: Show general system information. Like OS version, start/end
 * of Service... */
#define LOG_INF(fmt, arg...)                                  \
  do {                                                             \
    CAM_ULOGMD(DBG_LOG_TAG "[%s] " fmt NEW_LINE, __func__, ##arg); \
  } while (0)

/* <Warning>: Some errors are encountered, but after exception handling,
 * user won't notice there were errors happened. */
#define LOG_WRN(fmt, arg...)                                           \
  do {                                                                      \
    CAM_ULOGMW(DBG_LOG_TAG "[%s] WARNING: " fmt NEW_LINE, __func__, ##arg); \
  } while (0)

/* When MP, will only show log of this level. // <Fatal>: Serious error
 * that cause program can not execute. <Error>: Some error that causes
 * some part of the functionality can not operate normally. */
#define LOG_ERR(fmt, arg...)                                             \
  CAM_ULOGME(DBG_LOG_TAG "[%s, %s, line%04d] ERROR: " fmt NEW_LINE, __FILE__, \
             __func__, __LINE__, ##arg)

#define LOG_AST(cond, fmt, arg...)                                       \
  do {                                                                        \
    if (!(cond))                                                              \
      XLOGE("[%s, %s, line%04d] ASSERTION FAILED! : " fmt NEW_LINE, __FILE__, \
            __func__, __LINE__, ##arg);                                       \
  } while (0)

#else  // Using LDVT.
#include "mtkcam-interfaces/utils/debug/Properties.h"

#define NEW_LINE "\n"

/*
 * <Verbose>: Show more detail debug information. E.g. Entry/exit of
 * private function; contain of local variable in function or code block;
 * return value of system function/API... */
#define BASE_LOG_VRB(fmt, arg...) \
  printf(DBG_LOG_TAG "[%s] " fmt NEW_LINE, __func__, ##arg)

#define LOG_DBG(fmt, arg...)                                              \
  {                                                                            \
    struct timespec tt1;                                                       \
    clock_gettime(CLOCK_REALTIME, &tt1);                                       \
    printf(DBG_LOG_TAG "[%d][%d.%ld][%s] " fmt NEW_LINE, gettid(), tt1.tv_sec, \
           tt1.tv_nsec, __func__, ##arg);                                      \
  }

#define LOG_INF(fmt, arg...)                                              \
  {                                                                            \
    struct timespec tt1;                                                       \
    clock_gettime(CLOCK_REALTIME, &tt1);                                       \
    printf(DBG_LOG_TAG "[%d][%d.%ld][%s] " fmt NEW_LINE, gettid(), tt1.tv_sec, \
           tt1.tv_nsec, __func__, ##arg);                                      \
  }

/* <Warning>: Some errors are encountered, but after exception handling,
 * user won't notice there were errors happened. */
#define LOG_WRN(fmt, arg...) \
  printf(DBG_LOG_TAG "[%s] WARNING: " fmt NEW_LINE, __func__, ##arg)

#define LOG_ERR(fmt, arg...)                                             \
  {                                                                           \
    struct timespec tt1;                                                      \
    clock_gettime(CLOCK_REALTIME, &tt1);                                      \
    printf(DBG_LOG_TAG "[%d][%d.%ld][%s, %s, line%04d] ERROR: " fmt NEW_LINE, \
           gettid(), tt1.tv_sec, tt1.tv_nsec, __FILE__, __func__, __LINE__,   \
           ##arg);                                                            \
  }

#define LOG_AST(cond, fmt, arg...)                                        \
  do {                                                                         \
    if (!(cond))                                                               \
      printf("[%s, %s, line%04d] ASSERTION FAILED! : " fmt NEW_LINE, __FILE__, \
             __func__, __LINE__, ##arg);                                       \
  } while (0)

#define ISP_TRACE_CALL()

#endif  // USING_MTK_LDVT

///////////////////////////////////////////////////////////////////////////
//          Macros for dynamically changing debug log level              //
///////////////////////////////////////////////////////////////////////////
// [Set default log level here] (when DBG_LOG_LEVEL_SET() is not called.)
// Change the desired level (and following levels) to true.
// e.g. Change DEBUG and all level below it to be true, then debug level is
// DEBUG.
#define DECLARE_DBG_LOG_VARIABLE(ModuleName)       \
  bool ModuleName##_DbgLogEnable_VERBOSE = false;  \
  bool ModuleName##_DbgLogEnable_DEBUG = false;    \
  bool ModuleName##_DbgLogEnable_ADBDEBUG = false; \
  bool ModuleName##_DbgLogEnable_INFO = true;      \
  bool ModuleName##_DbgLogEnable_WARN = true;      \
  bool ModuleName##_DbgLogEnable_ERROR = true;     \
  bool ModuleName##_DbgLogEnable_ASSERT = true;

#define EXTERN_DBG_LOG_VARIABLE(ModuleName)       \
  extern bool ModuleName##_DbgLogEnable_VERBOSE;  \
  extern bool ModuleName##_DbgLogEnable_DEBUG;    \
  extern bool ModuleName##_DbgLogEnable_ADBDEBUG; \
  extern bool ModuleName##_DbgLogEnable_INFO;     \
  extern bool ModuleName##_DbgLogEnable_WARN;     \
  extern bool ModuleName##_DbgLogEnable_ERROR;    \
  extern bool ModuleName##_DbgLogEnable_ASSERT;

// [Set default log level here] (when DBG_LOG_LEVEL_SET() is called.)
// Note: The default value in the property_get() does not controls the
// default debug log level. It's the position of "default:" in the switch()
// controls the default debug log level. E.g. put "default:" to case '5'
// will make default debug level to WARN.
// PropertyStr: the Android property name you will use to control the debug
// level.
#define DBG_LOG_CONFIG(GroupName, ModuleName)                         \
  do {                                                                \
    int ImgLogLevel = NSCam::Utils::Properties::property_get_int32(   \
        "vendor.aovstream.debug.loglevel", 0);                        \
    int acDbgLogLevel = NSCam::Utils::Properties::property_get_int32( \
        "vendor.debuglog." #GroupName "." #ModuleName, 0);            \
    ModuleName##_DbgLogEnable_VERBOSE = false;                        \
    ModuleName##_DbgLogEnable_DEBUG = false;                          \
    ModuleName##_DbgLogEnable_ADBDEBUG = false;                       \
    ModuleName##_DbgLogEnable_INFO = false;                           \
    ModuleName##_DbgLogEnable_WARN = false;                           \
    ModuleName##_DbgLogEnable_ERROR = false;                          \
    ModuleName##_DbgLogEnable_ASSERT = false;                         \
    if (acDbgLogLevel == 0) {                                         \
      acDbgLogLevel = NSCam::Utils::Properties::property_get_int32(   \
          "vendor.debuglog." #GroupName, 9);                          \
    }                                                                 \
    ModuleName##_DbgLogEnable_ADBDEBUG = ImgLogLevel;                 \
    switch (acDbgLogLevel) {                                          \
      case 2:                                                         \
        ModuleName##_DbgLogEnable_VERBOSE = true;                     \
      case 3:                                                         \
        ModuleName##_DbgLogEnable_DEBUG = true;                       \
      default:                                                        \
      case 4:                                                         \
        ModuleName##_DbgLogEnable_INFO = true;                        \
      case 5:                                                         \
        ModuleName##_DbgLogEnable_WARN = true;                        \
      case 6:                                                         \
        ModuleName##_DbgLogEnable_ERROR = true;                       \
      case 7:                                                         \
        ModuleName##_DbgLogEnable_ASSERT = true;                      \
      case 8:                                                         \
        break;                                                        \
    }                                                                 \
  } while (0)

///////////////////////////////////////////////////////////////////////////
//                          Other Definition.                            //
///////////////////////////////////////////////////////////////////////////

// #if (S_DbgLogEnable_DEBUG)
//   #define DBG_ISP_REG_DUMP  // Control whether Reg will be dumped or not
// #endif

#endif  // HW_AOV_INC_SYS_SYSTEMLOG_H_
