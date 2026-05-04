/*
 * MediaTek Inc. (C) 2021. All rights reserved.
 *
 * Copyright Statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein is
 * confidential and proprietary to MediaTek Inc. and/or its licensors. Without
 * the prior written permission of MediaTek inc. and/or its licensors, any
 * reproduction, modification, use or disclosure of MediaTek Software, and
 * information contained herein, in whole or in part, shall be strictly
 * prohibited.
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
/********************************************************************************************
 *     LEGAL DISCLAIMER
 *
 *     (Header of MediaTek Software/Firmware Release or Documentation)
 *
 *     BY OPENING OR USING THIS FILE, BUYER HEREBY UNEQUIVOCALLY ACKNOWLEDGES AND AGREES
 *     THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK SOFTWARE") RECEIVED
 *     FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO BUYER ON AN "AS-IS" BASIS
 *     ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL WARRANTIES, EXPRESS OR IMPLIED,
 *     INCLUDING BUT NOT LIMITED TO THE IMPLIED WARRANTIES OF MERCHANTABILITY, FITNESS FOR
 *     A PARTICULAR PURPOSE OR NONINFRINGEMENT. NEITHER DOES MEDIATEK PROVIDE ANY WARRANTY
 *     WHATSOEVER WITH RESPECT TO THE SOFTWARE OF ANY THIRD PARTY WHICH MAY BE USED BY,
 *     INCORPORATED IN, OR SUPPLIED WITH THE MEDIATEK SOFTWARE, AND BUYER AGREES TO LOOK
 *     ONLY TO SUCH THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO. MEDIATEK SHALL ALSO
 *     NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE RELEASES MADE TO BUYER'S SPECIFICATION
 *     OR TO CONFORM TO A PARTICULAR STANDARD OR OPEN FORUM.
 *
 *     BUYER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND CUMULATIVE LIABILITY WITH
 *     RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER WILL BE, AT MEDIATEK'S OPTION,
TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT ISSUE, OR REFUND ANY SOFTWARE LICENSE
 *     FEES OR SERVICE CHARGE PAID BY BUYER TO MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 *     THE TRANSACTION CONTEMPLATED HEREUNDER SHALL BE CONSTRUED IN ACCORDANCE WITH THE LAWS
 *     OF THE STATE OF CALIFORNIA, USA, EXCLUDING ITS CONFLICT OF LAWS PRINCIPLES.
 ************************************************************************************************/
///////////////////////////////////////////////////////////////////////////
//                          Default Settings.                            //
///////////////////////////////////////////////////////////////////////////
#ifndef AAA_PERIPHERALDRIVER_CCU_LOG_SRC_CCU_LOG_H_
#define AAA_PERIPHERALDRIVER_CCU_LOG_SRC_CCU_LOG_H_

#ifndef DBG_LOG_TAG     // Set default DBG_LOG_TAG.
#define DBG_LOG_TAG     ""
#endif  // DBG_LOG_TAG

#define CONFIG_FOR_SYSTRACE     0   // default:0
#define LAYER_CCU    0x00800000


///////////////////////////////////////////////////////////////////////////
//                      Base Debug Log Functions                         //
///////////////////////////////////////////////////////////////////////////
#ifdef MTK_LOG_ENABLE
#undef MTK_LOG_ENABLE
#endif
#define MTK_LOG_ENABLE 1
#include <mtkcam-interfaces/utils/debug/Properties.h>
#include <mtkcam-interfaces/utils/std/Log.h>
#include <mtkcam-interfaces/utils/std/ULog.h>
#include <mtkcam-interfaces/utils/std/ULogDef.h>

#define NEW_LINE_CHAR   ""
CAM_ULOG_DECLARE_MODULE_ID(MOD_PHASED_OUT);
#define BASE_LOG_VRB(fmt, arg...)      \
    do { CAM_ULOGV(mUserModuleId, "[%s] " fmt NEW_LINE_CHAR, \
        __func__, ##arg); } while (0)
#define BASE_LOG_DBG(fmt, arg...)      \
    do { CAM_ULOGD(mUserModuleId, "[%s] " fmt NEW_LINE_CHAR, \
        __func__, ##arg); } while (0)
#define BASE_LOG_INF(fmt, arg...)      \
    do { CAM_ULOGI(mUserModuleId, "[%s] " fmt NEW_LINE_CHAR, \
        __func__, ##arg); } while (0)
#define BASE_LOG_WRN(fmt, arg...)      \
    CAM_ULOGW(mUserModuleId, "[%s] WARNING: " fmt NEW_LINE_CHAR, \
        __func__, ##arg)
#define BASE_LOG_ERR(fmt, arg...)      \
    CAM_ULOGE(mUserModuleId, "[%s, %s, line%04d] ERROR: " fmt NEW_LINE_CHAR, \
        __FILE__, __func__, __LINE__, ##arg)
#define BASEM_LOG_VRB(mUserModuleId, fmt, arg...)      \
    do { CAM_ULOGV(mUserModuleId, "[%s] " fmt NEW_LINE_CHAR, \
        __func__, ##arg); } while (0)
#define BASEM_LOG_DBG(mUserModuleId, fmt, arg...)      \
    do { CAM_ULOGD(mUserModuleId, "[%s] " fmt NEW_LINE_CHAR, \
        __func__, ##arg); } while (0)
#define BASEM_LOG_INF(mUserModuleId, fmt, arg...)      \
    do { CAM_ULOGI(mUserModuleId, "[%s] " fmt NEW_LINE_CHAR, \
        __func__, ##arg); } while (0)
#define BASEM_LOG_WRN(mUserModuleId, fmt, arg...)      \
    CAM_ULOGW(mUserModuleId, "[%s] WARNING: " fmt NEW_LINE_CHAR, \
        __func__, ##arg)
#define BASEM_LOG_ERR(mUserModuleId, fmt, arg...)      \
    CAM_ULOGE(mUserModuleId, "[%s, %s, line%04d] ERROR: " fmt NEW_LINE_CHAR, \
        __FILE__, __func__, __LINE__, ##arg)

///////////////////////////////////////////////////////////////////////////
//          Macros for dynamically changing debug log level              //
///////////////////////////////////////////////////////////////////////////
// [Set default debug log level here] (when DBG_LOG_LEVEL_SET() is not called.)
// Change the desired level (and following levels) to true.
#define DECLARE_DBG_LOG_VARIABLE(ModuleName)    \
    bool ModuleName ## _DbgLogEnable_VERBOSE   = true; \
    bool ModuleName ## _DbgLogEnable_DEBUG     = true; \
    bool ModuleName ## _DbgLogEnable_INFO      = true; \
    bool ModuleName ## _DbgLogEnable_WARN      = true;  \
    bool ModuleName ## _DbgLogEnable_ERROR     = true;  \
    bool ModuleName ## _DbgLogEnable_ASSERT    = true;  \
    bool CcuDefaultLogV3 = false; \
    bool CcuIsUserLoad = false; \

#define EXTERN_DBG_LOG_VARIABLE(ModuleName)    \
    extern bool ModuleName ## _DbgLogEnable_VERBOSE;    \
    extern bool ModuleName ## _DbgLogEnable_DEBUG;      \
    extern bool ModuleName ## _DbgLogEnable_INFO;       \
    extern bool ModuleName ## _DbgLogEnable_WARN;       \
    extern bool ModuleName ## _DbgLogEnable_ERROR;      \
    extern bool ModuleName ## _DbgLogEnable_ASSERT;     \
    extern bool CcuDefaultLogV3; \
    extern bool CcuIsUserLoad; \

// [Set default debug log level here] (when DBG_LOG_LEVEL_SET() is called.)
// Note: The default value in the property_get() does not controls the default
//       debug log level. It's the position of "default:" in the switch()
//       controls the default debug log level. E.g. put "default:" to case '5'
//       will make default debug level to WARN.
#define DBG_LOG_CONFIG(GroupName, ModuleName)                                  \
    do {                                                                       \
        int acDbgLogLevel = 0;                                                 \
                                                                               \
        if (CcuDefaultLogV3) {                                                 \
            acDbgLogLevel = NSCam::Utils::Properties::property_get_int32(      \
                "vendor.debug." #GroupName "." #ModuleName, 3);                \
        } else {                                                               \
            acDbgLogLevel = NSCam::Utils::Properties::property_get_int32(      \
                "vendor.debug." #GroupName "." #ModuleName, 4);                \
        }                                                                      \
                                                                               \
        ModuleName ## _DbgLogEnable_VERBOSE   = false;                         \
        ModuleName ## _DbgLogEnable_DEBUG     = false;                         \
        ModuleName ## _DbgLogEnable_INFO      = false;                         \
        ModuleName ## _DbgLogEnable_WARN      = false;                         \
        ModuleName ## _DbgLogEnable_ERROR     = false;                         \
        ModuleName ## _DbgLogEnable_ASSERT    = false;                         \
        BASE_LOG_INF("property_get log level:%d\n", acDbgLogLevel);            \
        switch (acDbgLogLevel)                                                 \
        {                                                                      \
            case 6:                                                            \
                ModuleName ## _DbgLogEnable_VERBOSE   = true;                  \
            case 5:                                                            \
                ModuleName ## _DbgLogEnable_DEBUG     = true;                  \
            default:                                                           \
            case 4:                                                            \
                ModuleName ## _DbgLogEnable_INFO      = true;                  \
            case 3:                                                            \
                ModuleName ## _DbgLogEnable_WARN      = true;                  \
            case 2:                                                            \
                ModuleName ## _DbgLogEnable_ERROR     = true;                  \
            case 1:                                                            \
                ModuleName ## _DbgLogEnable_ASSERT    = true;                  \
            case 0:                                                            \
                break;                                                         \
        }                                                                      \
    } while (0)

#define DBG_LOG_SET_DEFAULT_LV3() do {CcuDefaultLogV3 = true;} while (0)
#define DBG_LOG_SET_IS_USER_LOAD() do {CcuIsUserLoad = true;} while (0)

#define DEBUG_LOAD_ONLY(STATEMENT) \
    { \
        if (!CcuIsUserLoad) \
        { STATEMENT; } \
    } \

#define CCU_MODULE_ID(logtag, ModuleId)                                      \
    do {                                                                     \
        unsigned int groups = (logtag & NSCam::Utils::ULog::ULOG_GROUP_MASK) \
                                >> 12;                                       \
                                                                             \
        if (groups & 0x1)                                                    \
            ModuleId = NSCam::Utils::ULog::MOD_CCU_BASIC;                    \
        else if (groups & 0x2)                                               \
            ModuleId = NSCam::Utils::ULog::MOD_CCU_INTEGRITY;                \
        else if (groups & 0x4)                                               \
            ModuleId = NSCam::Utils::ULog::MOD_CCU_QUALITY;                  \
        else if (groups & 0x8)                                               \
            ModuleId = NSCam::Utils::ULog::MOD_CCU_REQUEST;                  \
        else if (groups & 0x10)                                              \
            ModuleId = NSCam::Utils::ULog::MOD_CCU_RESULT;                   \
        else if (groups & 0x20)                                              \
            ModuleId = NSCam::Utils::ULog::MOD_CCU_CAT;                      \
        else                                                                 \
            ModuleId = NSCam::Utils::ULog::MOD_CCU_BASIC;                    \
    } while (0)

// Clear previous define, use our own define.
#undef LOG_VRB
#undef LOG_DBG
#undef LOG_INF
#undef LOG_WRN
#undef LOG_ERR
#undef LOG_AST
#undef LOG_VRB_MUST
#undef LOG_DBG_MUST
#undef LOG_INF_MUST
#undef LOG_WRN_MUST
#undef LOG_ERR_MUST
#undef LOG_AST_MUST

#ifndef USING_MTK_LDVT   // Not using LDVT.
#define LOG_VRB(fmt, arg...)                                                   \
    do {                                                                       \
        if (logEnabled && ccu_drv_DbgLogEnable_VERBOSE) {                      \
            BASE_LOG_VRB(fmt, ##arg);                                          \
        }                                                                      \
    } while (0)
#define LOG_DBG(fmt, arg...)                                                   \
    do {                                                                       \
        if (logEnabled && ccu_drv_DbgLogEnable_DEBUG) {                        \
            BASE_LOG_DBG(fmt, ##arg);                                          \
        }                                                                      \
    } while (0)
#define LOG_INF(fmt, arg...)                                                   \
    do {                                                                       \
        if (logEnabled && ccu_drv_DbgLogEnable_INFO) {                         \
            BASE_LOG_INF(fmt, ##arg);                                          \
        }                                                                      \
    } while (0)
#define LOG_WRN(fmt, arg...)                                                   \
    do {                                                                       \
        if (logEnabled && ccu_drv_DbgLogEnable_WARN) {                         \
            BASE_LOG_WRN(fmt, ##arg);                                          \
        }                                                                      \
    } while (0)
#define LOG_ERR(fmt, arg...)                                                   \
    do {                                                                       \
        if (logEnabled && ccu_drv_DbgLogEnable_ERROR) {                        \
            BASE_LOG_ERR(fmt, ##arg);                                          \
        }                                                                      \
    } while (0)
#define LOG_VRB_BASE(logEnabled, mUserModuleId, fmt, arg...)                   \
    do {                                                                       \
        if (logEnabled && ccu_drv_DbgLogEnable_VERBOSE) {                      \
            BASEM_LOG_VRB(mUserModuleId, fmt, ##arg);                          \
        }                                                                      \
    } while (0)
#define LOG_DBG_BASE(logEnabled, mUserModuleId, fmt, arg...)                   \
    do {                                                                       \
        if (logEnabled && ccu_drv_DbgLogEnable_DEBUG) {                        \
            BASEM_LOG_DBG(mUserModuleId, fmt, ##arg);                          \
        }                                                                      \
    } while (0)
#define LOG_INF_BASE(logEnabled, mUserModuleId, fmt, arg...)                   \
    do {                                                                       \
        if (logEnabled && ccu_drv_DbgLogEnable_INFO) {                         \
            BASEM_LOG_INF(mUserModuleId, fmt, ##arg);                          \
        }                                                                      \
    } while (0)
#define LOG_WRN_BASE(logEnabled, mUserModuleId, fmt, arg...)                   \
    do {                                                                       \
        if (logEnabled && ccu_drv_DbgLogEnable_WARN) {                         \
            BASEM_LOG_WRN(mUserModuleId, fmt, ##arg);                          \
        }                                                                      \
    } while (0)
#define LOG_ERR_BASE(logEnabled, mUserModuleId, fmt, arg...)                   \
    do {                                                                       \
        if (logEnabled && ccu_drv_DbgLogEnable_ERROR) {                        \
            BASEM_LOG_ERR(mUserModuleId, fmt, ##arg);                          \
        }                                                                      \
    } while (0)


#define LOG_VRB_MUST(fmt, arg...) do { BASE_LOG_VRB(fmt, ##arg); } while (0)
#define LOG_DBG_MUST(fmt, arg...) do { BASE_LOG_DBG(fmt, ##arg); } while (0)
#define LOG_INF_MUST(fmt, arg...) do { BASE_LOG_INF(fmt, ##arg); } while (0)
#define LOG_WRN_MUST(fmt, arg...) do { BASE_LOG_WRN(fmt, ##arg); } while (0)
#define LOG_ERR_MUST(fmt, arg...) do { BASE_LOG_ERR(fmt, ##arg); } while (0)
#define LOGM_INF_MUST(mUserModuleId, fmt, arg...) do { \
    BASEM_LOG_INF(mUserModuleId, fmt, ##arg); } while (0)
#else   // Using LDVT.
#define LOG_VRB printf
#define LOG_DBG printf
#define LOG_INF printf
#define LOG_WRN printf
#define LOG_ERR printf
#define LOG_AST(cond, fmt, arg...)
#define LOG_VRB_MUST printf
#define LOG_DBG_MUST printf
#define LOG_INF_MUST printf
#define LOG_WRN_MUST printf
#define LOG_ERR_MUST printf
#endif
///////////////////////////////////////////////////////////////////////////
//                          Other Definition.                            //
///////////////////////////////////////////////////////////////////////////
/*notify : tag number cannot over 16 now*/
typedef enum {
    CCU_FLOW_BASIC_LOGTAG = 0,
    CCU_MUST_LOGTAG,
    CCU_SENSOR_LOGTAG,
    CCU_LENS_LOGTAG,
    CCU_AE_FLOW_LOGTAG,
    CCU_AE_ALGO_LOGTAG,
    CCU_AE_SYNC_ALGO_LOGTAG,
    CCU_AF_FLOW_LOGTAG,
    CCU_AF_ALGO_LOGTAG,
    CCU_AF_SYNC_ALGO_LOGTAG,
    CCU_FSCTRL_LOGTAG,
    CCU_LTM_ALGO_LOGTAG,
    CCU_I2C_LOGTAG,
    CCU_VERBOSE_LOGTAG,  // placeholder
    CCU_CAMSYS_LOGTAG,  // placeholder
    CCU_RESERVE1_LOGTAG,  // placeholder
} ccu_log_tag;
/*notify : tag number cannot over 16 now*/

#define PRINT_S 1
#define IGNORE_S 2
#define DISABLE_S 0

#define PRINT 0x1
#define IGNORE 0x2
#define DISABLE 0x0

#define CCU_LOG_MASK(TAG_NAME) (0x3 << CCU_LOG_MASK_OFFSET((TAG_NAME)))
#define CCU_LOG_MASK_OFFSET(TAG_NAME) ((TAG_NAME)*2)
#endif  // AAA_PERIPHERALDRIVER_CCU_LOG_SRC_CCU_LOG_H_
