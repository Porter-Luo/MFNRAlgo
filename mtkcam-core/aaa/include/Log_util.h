/* Copyright Statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein
 * is confidential and proprietary to MediaTek Inc. and/or its licensors.
 * Without the prior written permission of MediaTek inc. and/or its licensors,
 * any reproduction, modification, use or disclosure of MediaTek Software,
 * and information contained herein, in whole or in part, shall be strictly
 * prohibited.
 */
/* MediaTek Inc. (C) 2010. All rights reserved.
 *
 * BY OPENING THIS FILE, RECEIVER HEREBY UNEQUIVOCALLY ACKNOWLEDGES AND AGREES
 * THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK SOFTWARE")
 * RECEIVED FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO RECEIVER ON
 * AN "AS-IS" BASIS ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL WARRANTIES,
 * EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE IMPLIED WARRANTIES OF
 * MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE OR NONINFRINGEMENT.
 * NEITHER DOES MEDIATEK PROVIDE ANY WARRANTY WHATSOEVER WITH RESPECT TO THE
 * SOFTWARE OF ANY THIRD PARTY WHICH MAY BE USED BY, INCORPORATED IN, OR
 * SUPPLIED WITH THE MEDIATEK SOFTWARE, AND RECEIVER AGREES TO LOOK ONLY TO SUCH
 * THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO. RECEIVER EXPRESSLY
 * ACKNOWLEDGES THAT IT IS RECEIVER'S SOLE RESPONSIBILITY TO OBTAIN FROM ANY
 * THIRD PARTY ALL PROPER LICENSES CONTAINED IN MEDIATEK SOFTWARE. MEDIATEK
 * SHALL ALSO NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE RELEASES MADE TO
 * RECEIVER'S SPECIFICATION OR TO CONFORM TO A PARTICULAR STANDARD OR OPEN
 * FORUM. RECEIVER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND
 * CUMULATIVE LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER
 * WILL BE, AT MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT
 * ISSUE, OR REFUND ANY SOFTWARE LICENSE FEES OR SERVICE CHARGE PAID BY RECEIVER
 * TO MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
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
 *     BY OPENING OR USING THIS FILE, BUYER HEREBY UNEQUIVOCALLY ACKNOWLEDGES
AND AGREES
 *     THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK SOFTWARE")
RECEIVED
 *     FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO BUYER ON AN
"AS-IS" BASIS
 *     ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL WARRANTIES, EXPRESS OR
IMPLIED,
 *     INCLUDING BUT NOT LIMITED TO THE IMPLIED WARRANTIES OF MERCHANTABILITY,
FITNESS FOR
 *     A PARTICULAR PURPOSE OR NONINFRINGEMENT. NEITHER DOES MEDIATEK PROVIDE
ANY WARRANTY
 *     WHATSOEVER WITH RESPECT TO THE SOFTWARE OF ANY THIRD PARTY WHICH MAY BE
USED BY,
 *     INCORPORATED IN, OR SUPPLIED WITH THE MEDIATEK SOFTWARE, AND BUYER AGREES
TO LOOK
 *     ONLY TO SUCH THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO.
MEDIATEK SHALL ALSO
 *     NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE RELEASES MADE TO BUYER'S
SPECIFICATION
 *     OR TO CONFORM TO A PARTICULAR STANDARD OR OPEN FORUM.
 *
 *     BUYER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND CUMULATIVE
LIABILITY WITH
 *     RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER WILL BE, AT
MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT ISSUE, OR
REFUND ANY SOFTWARE LICENSE
 *     FEES OR SERVICE CHARGE PAID BY BUYER TO MEDIATEK FOR SUCH MEDIATEK
SOFTWARE AT ISSUE.
 *
 *     THE TRANSACTION CONTEMPLATED HEREUNDER SHALL BE CONSTRUED IN ACCORDANCE
WITH THE LAWS
 *     OF THE STATE OF CALIFORNIA, USA, EXCLUDING ITS CONFLICT OF LAWS
PRINCIPLES.
 ************************************************************************************************/
#ifndef AAA_INCLUDE_LOG_UTIL_H_
#define AAA_INCLUDE_LOG_UTIL_H_

#define HAL_LOG_EN (1)

#if HAL_LOG_EN

#include "mtkcam-interfaces/utils/std/ULog.h"

/******************************************************************************
 *                                  Rule
 * 1. LOG Module ID : need to signed it before user log util header
 *                    because module ID is difference
 * 2. LOG Level 0 : define life cycle
 *                  - define sensor index
 *                  - non-define sensor index: multi camera or others class
 *    LOG Level 1 : define hand shake
 *                  - define sensor index
 *                  - non-define sensor index: multi camera or others class
 *    LOG Level 2 : define per-frame (use propperty)
 *                  - define sensor index
 *                  - non-define sensor index: multi camera or others class
 *    LOG Level ASSERT : ASSERT
 * 3. LOG Level design : HAL_LLSUD0 -> HAL Log Level SensorIndex UserId typeD level0
 *                       HAL_LLUD0 -> HAL Log Level UserId typeD level0
 *                       HAL_LLSD0 -> HAL Log Level SensorIndex typeD level0
 *                       HAL_LLD0  -> HAL Log Level typeD level0
 ******************************************************************************/

/******************************************************************************
 * LOG Module ID
 ******************************************************************************/
// EX: CAM_ULOG_DECLARE_MODULE_ID(MOD_3A_FRAMEWORK);
// EX: CAM_ULOG_DECLARE_MODULE_ID(MOD_EXIF);

/******************************************************************************
 * LOG Level 0 : define life cycle
 ******************************************************************************/
// Has sensor index & user id
#ifdef HAL_LLSUD0
#undef HAL_LLSUD0
#endif
#define HAL_LLSUD0(fmt, arg...)                                           \
  CAM_ULOGMD("[%s] [idx(%d)] [user(%#lx)] LIFE_CYCLE " fmt, __FUNCTION__, \
             static_cast<int32_t>(m_sensor_index), m_user_id, ##arg)

#ifdef HAL_LLSUW0
#undef HAL_LLSUW0
#endif
#define HAL_LLSUW0(fmt, arg...)                                           \
  CAM_ULOGMW("[%s] [idx(%d)] [user(%#lx)] LIFE_CYCLE " fmt, __FUNCTION__, \
             static_cast<int32_t>(m_sensor_index), m_user_id, ##arg)

#ifdef HAL_LLSUE0
#undef HAL_LLSUE0
#endif
#define HAL_LLSUE0(fmt, arg...)                                           \
  CAM_ULOGME("[%s] [idx(%d)] [user(%#lx)] LIFE_CYCLE " fmt, __FUNCTION__, \
             static_cast<int32_t>(m_sensor_index), m_user_id, ##arg)

#ifdef HAL_LLSUI0
#undef HAL_LLSUI0
#endif
#define HAL_LLSUI0(fmt, arg...)                                           \
  CAM_ULOGMI("[%s] [idx(%d)] [user(%#lx)] LIFE_CYCLE " fmt, __FUNCTION__, \
             static_cast<int32_t>(m_sensor_index), m_user_id, ##arg)

// Has user id
#ifdef HAL_LLUD0
#undef HAL_LLUD0
#endif
#define HAL_LLUD0(fmt, arg...)                                             \
  CAM_ULOGMD("[%s] [user(%#lx)] LIFE_CYCLE " fmt, __FUNCTION__, m_user_id, \
             ##arg)

#ifdef HAL_LLUW0
#undef HAL_LLUW0
#endif
#define HAL_LLUW0(fmt, arg...)                                             \
  CAM_ULOGMW("[%s] [user(%#lx)] LIFE_CYCLE " fmt, __FUNCTION__, m_user_id, \
             ##arg)

#ifdef HAL_LLUE0
#undef HAL_LLUE0
#endif
#define HAL_LLUE0(fmt, arg...)                                             \
  CAM_ULOGME("[%s] [user(%#lx)] LIFE_CYCLE " fmt, __FUNCTION__, m_user_id, \
             ##arg)

#ifdef HAL_LLUI0
#undef HAL_LLUI0
#endif
#define HAL_LLUI0(fmt, arg...)                                             \
  CAM_ULOGMI("[%s] [user(%#lx)] LIFE_CYCLE " fmt, __FUNCTION__, m_user_id, \
             ##arg)

// Has sensor index
#ifdef HAL_LLSD0
#undef HAL_LLSD0
#endif
#define HAL_LLSD0(fmt, arg...)                               \
  CAM_ULOGMD("[%s] [idx(%d)] LIFE_CYCLE " fmt, __FUNCTION__, \
             static_cast<int32_t>(m_sensor_index), ##arg)

#ifdef HAL_LLSW0
#undef HAL_LLSW0
#endif
#define HAL_LLSW0(fmt, arg...)                               \
  CAM_ULOGMW("[%s] [idx(%d)] LIFE_CYCLE " fmt, __FUNCTION__, \
             static_cast<int32_t>(m_sensor_index), ##arg)

#ifdef HAL_LLSE0
#undef HAL_LLSE0
#endif
#define HAL_LLSE0(fmt, arg...)                               \
  CAM_ULOGME("[%s] [idx(%d)] LIFE_CYCLE " fmt, __FUNCTION__, \
             static_cast<int32_t>(m_sensor_index), ##arg)

#ifdef HAL_LLSI0
#undef HAL_LLSI0
#endif
#define HAL_LLSI0(fmt, arg...)                               \
  CAM_ULOGMI("[%s] [idx(%d)] LIFE_CYCLE " fmt, __FUNCTION__, \
             static_cast<int32_t>(m_sensor_index), ##arg)

// no sensor index: multi camera or others class
#ifdef HAL_LLD0
#undef HAL_LLD0
#endif
#define HAL_LLD0(fmt, arg...) \
  CAM_ULOGMD("[%s] LIFE_CYCLE " fmt, __FUNCTION__, ##arg)

#ifdef HAL_LLW0
#undef HAL_LLW0
#endif
#define HAL_LLW0(fmt, arg...) \
  CAM_ULOGMW("[%s] LIFE_CYCLE " fmt, __FUNCTION__, ##arg)

#ifdef HAL_LLE0
#undef HAL_LLE0
#endif
#define HAL_LLE0(fmt, arg...) \
  CAM_ULOGME("[%s] LIFE_CYCLE " fmt, __FUNCTION__, ##arg)

#ifdef HAL_LLI0
#undef HAL_LLI0
#endif
#define HAL_LLI0(fmt, arg...) \
  CAM_ULOGMI("[%s] LIFE_CYCLE " fmt, __FUNCTION__, ##arg)

/******************************************************************************
 * LOG Level 1 : define hand shake
 ******************************************************************************/
// Has sensor index & user id
#ifdef HAL_LLSUD1
#undef HAL_LLSUD1
#endif
#define HAL_LLSUD1(fmt, arg...) \
  CAM_ULOGMD("[%s] [idx(%d)] [user(%#lx)] " fmt, __FUNCTION__, \
             static_cast<int32_t>(m_sensor_index), m_user_id, ##arg)

#ifdef HAL_LLSUW1
#undef HAL_LLSUW1
#endif
#define HAL_LLSUW1(fmt, arg...) \
  CAM_ULOGMW("[%s] [idx(%d)] [user(%#lx)] " fmt, __FUNCTION__, \
             static_cast<int32_t>(m_sensor_index), m_user_id, ##arg)

#ifdef HAL_LLSUE1
#undef HAL_LLSUE1
#endif
#define HAL_LLSUE1(fmt, arg...) \
  CAM_ULOGME("[%s] [idx(%d)] [user(%#lx)] " fmt, __FUNCTION__, \
             static_cast<int32_t>(m_sensor_index), m_user_id, ##arg)

#ifdef HAL_LLSUI1
#undef HAL_LLSUI1
#endif
#define HAL_LLSUI1(fmt, arg...) \
  CAM_ULOGMI("[%s] [idx(%d)] [user(%#lx)] " fmt, __FUNCTION__, \
             static_cast<int32_t>(m_sensor_index), m_user_id, ##arg)

// Has user id
#ifdef HAL_LLUD1
#undef HAL_LLUD1
#endif
#define HAL_LLUD1(fmt, arg...) \
  CAM_ULOGMD("[%s] [user(%#lx)] " fmt, __FUNCTION__, m_user_id, ##arg)

#ifdef HAL_LLUW1
#undef HAL_LLUW1
#endif
#define HAL_LLUW1(fmt, arg...) \
  CAM_ULOGMW("[%s] [user(%#lx)] " fmt, __FUNCTION__, m_user_id, ##arg)

#ifdef HAL_LLUE1
#undef HAL_LLUE1
#endif
#define HAL_LLUE1(fmt, arg...) \
  CAM_ULOGME("[%s] [user(%#lx)] " fmt, __FUNCTION__, m_user_id, ##arg)

#ifdef HAL_LLUI1
#undef HAL_LLUI1
#endif
#define HAL_LLUI1(fmt, arg...) \
  CAM_ULOGMI("[%s] [user(%#lx)] " fmt, __FUNCTION__, m_user_id, ##arg)

// Has sensor index
#ifdef HAL_LLSD1
#undef HAL_LLSD1
#endif
#define HAL_LLSD1(fmt, arg...) \
  CAM_ULOGMD("[%s] [idx(%d)] " fmt, __FUNCTION__, \
             static_cast<int32_t>(m_sensor_index), ##arg)

#ifdef HAL_LLSW1
#undef HAL_LLSW1
#endif
#define HAL_LLSW1(fmt, arg...) \
  CAM_ULOGMW("[%s] [idx(%d)] " fmt, __FUNCTION__, \
             static_cast<int32_t>(m_sensor_index), ##arg)

#ifdef HAL_LLSE1
#undef HAL_LLSE1
#endif
#define HAL_LLSE1(fmt, arg...) \
  CAM_ULOGME("[%s] [idx(%d)] " fmt, __FUNCTION__, \
             static_cast<int32_t>(m_sensor_index), ##arg)

#ifdef HAL_LLSI1
#undef HAL_LLSI1
#endif
#define HAL_LLSI1(fmt, arg...) \
  CAM_ULOGMI("[%s] [idx(%d)] " fmt, __FUNCTION__, \
             static_cast<int32_t>(m_sensor_index), ##arg)

// no sensor index: multi camera or others class
#ifdef HAL_LLD1
#undef HAL_LLD1
#endif
#define HAL_LLD1(fmt, arg...) CAM_ULOGMD("[%s] " fmt, __FUNCTION__, ##arg)

#ifdef HAL_LLW1
#undef HAL_LLW1
#endif
#define HAL_LLW1(fmt, arg...) CAM_ULOGMW("[%s] " fmt, __FUNCTION__, ##arg)

#ifdef HAL_LLE1
#undef HAL_LLE1
#endif
#define HAL_LLE1(fmt, arg...) CAM_ULOGME("[%s] " fmt, __FUNCTION__, ##arg)

#ifdef HAL_LLI1
#undef HAL_LLI1
#endif
#define HAL_LLI1(fmt, arg...) CAM_ULOGMI("[%s] " fmt, __FUNCTION__, ##arg)

/******************************************************************************
 * LOG Level 2 : define per-frame
 ******************************************************************************/
// Has sensor index & user id
#ifdef HAL_LLSUD2_IF
#undef HAL_LLSUD2_IF
#endif
#define HAL_LLSUD2_IF(cond, ...) \
  do {                           \
    if ((cond)) {                \
      HAL_LLSUD1(__VA_ARGS__);   \
    }                            \
  } while (0)

#ifdef HAL_LLSUW2_IF
#undef HAL_LLSUW2_IF
#endif
#define HAL_LLSUW2_IF(cond, ...) \
  do {                           \
    if ((cond)) {                \
      HAL_LLSUW1(__VA_ARGS__);   \
    }                            \
  } while (0)

#ifdef HAL_LLSUE2_IF
#undef HAL_LLSUE2_IF
#endif
#define HAL_LLSUE2_IF(cond, ...) \
  do {                           \
    if ((cond)) {                \
      HAL_LLSUE1(__VA_ARGS__);   \
    }                            \
  } while (0)

#ifdef HAL_LLSUI2_IF
#undef HAL_LLSUI2_IF
#endif
#define HAL_LLSUI2_IF(cond, ...) \
  do {                           \
    if ((cond)) {                \
      HAL_LLSUI1(__VA_ARGS__);   \
    }                            \
  } while (0)

// Has user id
#ifdef HAL_LLUD2_IF
#undef HAL_LLUD2_IF
#endif
#define HAL_LLUD2_IF(cond, ...) \
  do {                          \
    if ((cond)) {               \
      HAL_LLUD1(__VA_ARGS__);   \
    }                           \
  } while (0)

#ifdef HAL_LLUW2_IF
#undef HAL_LLUW2_IF
#endif
#define HAL_LLUW2_IF(cond, ...) \
  do {                          \
    if ((cond)) {               \
      HAL_LLUW1(__VA_ARGS__);   \
    }                           \
  } while (0)

#ifdef HAL_LLUE2_IF
#undef HAL_LLUE2_IF
#endif
#define HAL_LLUE2_IF(cond, ...) \
  do {                          \
    if ((cond)) {               \
      HAL_LLUE1(__VA_ARGS__);   \
    }                           \
  } while (0)

#ifdef HAL_LLUI2_IF
#undef HAL_LLUI2_IF
#endif
#define HAL_LLUI2_IF(cond, ...) \
  do {                          \
    if ((cond)) {               \
      HAL_LLUI1(__VA_ARGS__);   \
    }                           \
  } while (0)

// Has sensor index
#ifdef HAL_LLSD2_IF
#undef HAL_LLSD2_IF
#endif
#define HAL_LLSD2_IF(cond, ...) \
  do {                          \
    if ((cond)) {               \
      HAL_LLSD1(__VA_ARGS__);   \
    }                           \
  } while (0)

#ifdef HAL_LLSW2_IF
#undef HAL_LLSW2_IF
#endif
#define HAL_LLSW2_IF(cond, ...) \
  do {                          \
    if ((cond)) {               \
      HAL_LLSW1(__VA_ARGS__);   \
    }                           \
  } while (0)

#ifdef HAL_LLSE2_IF
#undef HAL_LLSE2_IF
#endif
#define HAL_LLSE2_IF(cond, ...) \
  do {                          \
    if ((cond)) {               \
      HAL_LLSE1(__VA_ARGS__);   \
    }                           \
  } while (0)

#ifdef HAL_LLSI2_IF
#undef HAL_LLSI2_IF
#endif
#define HAL_LLSI2_IF(cond, ...) \
  do {                          \
    if ((cond)) {               \
      HAL_LLSI1(__VA_ARGS__);   \
    }                           \
  } while (0)

// no sensor index: multi camera or others class
#ifdef HAL_LLD2_IF
#undef HAL_LLD2_IF
#endif
#define HAL_LLD2_IF(cond, ...) \
  do {                         \
    if ((cond)) {              \
      HAL_LLD1(__VA_ARGS__);   \
    }                          \
  } while (0)

#ifdef HAL_LLW2_IF
#undef HAL_LLW2_IF
#endif
#define HAL_LLW2_IF(cond, ...) \
  do {                         \
    if ((cond)) {              \
      HAL_LLW1(__VA_ARGS__);   \
    }                          \
  } while (0)

#ifdef HAL_LLE2_IF
#undef HAL_LLE2_IF
#endif
#define HAL_LLE2_IF(cond, ...) \
  do {                         \
    if ((cond)) {              \
      HAL_LLE1(__VA_ARGS__);   \
    }                          \
  } while (0)

#ifdef HAL_LLI2_IF
#undef HAL_LLI2_IF
#endif
#define HAL_LLI2_IF(cond, ...) \
  do {                         \
    if ((cond)) {              \
      HAL_LLI1(__VA_ARGS__);   \
    }                          \
  } while (0)

/******************************************************************************
 * LOG Level ASSERT : ASSERT
 ******************************************************************************/
#ifdef HAL_ASSERT
#undef HAL_ASSERT
#endif
#define HAL_ASSERT(x)                                                      \
  do {                                                                     \
    bool __x = (x);                                                        \
    if (!__x) {                                                            \
      CAM_ULOGME("[%s:%d] ASSERT FAILED: %s", __FUNCTION__, __LINE__, #x); \
    }                                                                      \
  } while (0);

#ifdef HALISP_ASSERT
#undef HALISP_ASSERT
#endif
#define HALISP_ASSERT(cond, fmt, arg...) \
      CAM_ULOG_ASSERT(NSCam::Utils::ULog::MOD_HALISP_RESULT, cond, fmt, ##arg)

#else

#include <cstdio>

/******************************************************************************
 * LOG Level 0 : define life cycle
 ******************************************************************************/
// Has sensor index & user id
#ifdef HAL_LLSUD0
#undef HAL_LLSUD0
#endif
#define HAL_LLSUD0(FMT, ARG...)                                                \
  do {                                                                         \
    ::printf("[%s] [idx(%d)] [user(%#lx)] LIFE_CYCLE " FMT "\n", __FUNCTION__, \
             static_cast<int32_t>(m_sensor_index), m_user_id, ##ARG);          \
  } while (0)

#ifdef HAL_LLSUW0
#undef HAL_LLSUW0
#endif
#define HAL_LLSUW0(FMT, ARG...)                                          \
  do {                                                                   \
    ::printf("[%s] [idx(%d)] [user(%#lx)] LIFE_CYCLE warning:" FMT "\n", \
             __FUNCTION__, static_cast<int32_t>(m_sensor_index),         \
             m_user_id, ##ARG);                                          \
  } while (0)

#ifdef HAL_LLSUE0
#undef HAL_LLSUE0
#endif
#define HAL_LLSUE0(FMT, ARG...)                                         \
  do {                                                                  \
    ::printf("[%s] [idx(%d)] [user(%#lx)] LIFE_CYCLE error: " FMT "\n", \
             __FUNCTION__, static_cast<int32_t>(m_sensor_index),        \
             m_user_id, ##ARG);                                         \
  } while (0)

#ifdef HAL_LLSUI0
#undef HAL_LLSUI0
#endif
#define HAL_LLSUI0(FMT, ARG...)                                        \
  do {                                                                 \
    ::printf("[%s] [idx(%d)] [user(%#lx)] LIFE_CYCLE info: " FMT "\n", \
             __FUNCTION__, static_cast<int32_t>(m_sensor_index),       \
             m_user_id, ##ARG);                                        \
  } while (0)

// Has user id
#ifdef HAL_LLUD0
#undef HAL_LLUD0
#endif
#define HAL_LLUD0(FMT, ARG...)                                       \
  do {                                                               \
    ::printf("[%s] [user(%#lx)] LIFE_CYCLE " FMT "\n", __FUNCTION__, \
             m_user_id, ##ARG);                                      \
  } while (0)

#ifdef HAL_LLUW0
#undef HAL_LLUW0
#endif
#define HAL_LLUW0(FMT, ARG...)                                               \
  do {                                                                       \
    ::printf("[%s] [user(%#lx)] LIFE_CYCLE warning:" FMT "\n", __FUNCTION__, \
             m_user_id, ##ARG);                                              \
  } while (0)

#ifdef HAL_LLUE0
#undef HAL_LLUE0
#endif
#define HAL_LLUE0(FMT, ARG...)                                              \
  do {                                                                      \
    ::printf("[%s] [user(%#lx)] LIFE_CYCLE error: " FMT "\n", __FUNCTION__, \
             m_user_id, ##ARG);                                             \
  } while (0)

#ifdef HAL_LLUI0
#undef HAL_LLUI0
#endif
#define HAL_LLUI0(FMT, ARG...)                                             \
  do {                                                                     \
    ::printf("[%s] [user(%#lx)] LIFE_CYCLE info: " FMT "\n", __FUNCTION__, \
             m_user_id, ##ARG);                                            \
  } while (0)

// Has sensor index
#ifdef HAL_LLSD0
#undef HAL_LLSD0
#endif
#define HAL_LLSD0(FMT, ARG...)                                    \
  do {                                                            \
    ::printf("[%s] [idx(%d)] LIFE_CYCLE " FMT "\n", __FUNCTION__, \
             static_cast<int32_t>(m_sensor_index), ##ARG);        \
  } while (0)

#ifdef HAL_LLSW0
#undef HAL_LLSW0
#endif
#define HAL_LLSW0(FMT, ARG...)                                            \
  do {                                                                    \
    ::printf("[%s] [idx(%d)] LIFE_CYCLE warning:" FMT "\n", __FUNCTION__, \
             static_cast<int32_t>(m_sensor_index), ##ARG);                \
  } while (0)

#ifdef HAL_LLSE0
#undef HAL_LLSE0
#endif
#define HAL_LLSE0(FMT, ARG...)                                           \
  do {                                                                   \
    ::printf("[%s] [idx(%d)] LIFE_CYCLE error: " FMT "\n", __FUNCTION__, \
             static_cast<int32_t>(m_sensor_index), ##ARG);               \
  } while (0)

#ifdef HAL_LLSI0
#undef HAL_LLSI0
#endif
#define HAL_LLSI0(FMT, ARG...)                                          \
  do {                                                                  \
    ::printf("[%s] [idx(%d)] LIFE_CYCLE info: " FMT "\n", __FUNCTION__, \
             static_cast<int32_t>(m_sensor_index), ##ARG);              \
  } while (0)

// no sensor index: multi camera or others class
#ifdef HAL_LLD0
#undef HAL_LLD0
#endif
#define HAL_LLD0(FMT, ARG...)                                   \
  do {                                                          \
    ::printf("[%s] LIFE_CYCLE " FMT "\n", __FUNCTION__, ##ARG); \
  } while (0)

#ifdef HAL_LLW0
#undef HAL_LLW0
#endif
#define HAL_LLW0(FMT, ARG...)                                           \
  do {                                                                  \
    ::printf("[%s] LIFE_CYCLE warning:" FMT "\n", __FUNCTION__, ##ARG); \
  } while (0)

#ifdef HAL_LLE0
#undef HAL_LLE0
#endif
#define HAL_LLE0(FMT, ARG...)                                          \
  do {                                                                 \
    ::printf("[%s] LIFE_CYCLE error: " FMT "\n", __FUNCTION__, ##ARG); \
  } while (0)

#ifdef HAL_LLI0
#undef HAL_LLI0
#endif
#define HAL_LLI0(FMT, ARG...)                                         \
  do {                                                                \
    ::printf("[%s] LIFE_CYCLE info: " FMT "\n", __FUNCTION__, ##ARG); \
  } while (0)

/******************************************************************************
 * LOG Level 1 : define hand shake
 ******************************************************************************/
// Has sensor index & user id
#ifdef HAL_LLSUD1
#undef HAL_LLSUD1
#endif
#define HAL_LLSUD1(FMT, ARG...)                                       \
  do {                                                                \
    ::printf("[%s] [idx(%d)] [user(%#lx)] " FMT "\n", __FUNCTION__,   \
             static_cast<int32_t>(m_sensor_index), m_user_id, ##ARG); \
  } while (0)

#ifdef HAL_LLSUW1
#undef HAL_LLSUW1
#endif
#define HAL_LLSUW1(FMT, ARG...)                                             \
  do {                                                                      \
    ::printf("[%s] [idx(%d)] [user(%#lx)] warning:" FMT "\n", __FUNCTION__, \
             static_cast<int32_t>(m_sensor_index), m_user_id, ##ARG);       \
  } while (0)

#ifdef HAL_LLSUE1
#undef HAL_LLSUE1
#endif
#define HAL_LLSUE1(FMT, ARG...)                                            \
  do {                                                                     \
    ::printf("[%s] [idx(%d)] [user(%#lx)] error: " FMT "\n", __FUNCTION__, \
             static_cast<int32_t>(m_sensor_index), m_user_id, ##ARG);      \
  } while (0)

#ifdef HAL_LLSUI1
#undef HAL_LLSUI1
#endif
#define HAL_LLSUI1(FMT, ARG...)                                           \
  do {                                                                    \
    ::printf("[%s] [idx(%d)] [user(%#lx)] info: " FMT "\n", __FUNCTION__, \
             static_cast<int32_t>(m_sensor_index), m_user_id, ##ARG);     \
  } while (0)

// Has user id
#ifdef HAL_LLUD1
#undef HAL_LLUD1
#endif
#define HAL_LLUD1(FMT, ARG...)                                               \
  do {                                                                       \
    ::printf("[%s] [user(%#lx)] " FMT "\n", __FUNCTION__, m_user_id, ##ARG); \
  } while (0)

#ifdef HAL_LLUW1
#undef HAL_LLUW1
#endif
#define HAL_LLUW1(FMT, ARG...)                                               \
  do {                                                                       \
    ::printf("[%s] [user(%#lx)] warning:" FMT "\n", __FUNCTION__, m_user_id, \
             ##ARG);                                                         \
  } while (0)

#ifdef HAL_LLUE1
#undef HAL_LLUE1
#endif
#define HAL_LLUE1(FMT, ARG...)                                              \
  do {                                                                      \
    ::printf("[%s] [user(%#lx)] error: " FMT "\n", __FUNCTION__, m_user_id, \
             ##ARG);                                                        \
  } while (0)

#ifdef HAL_LLUI1
#undef HAL_LLUI1
#endif
#define HAL_LLUI1(FMT, ARG...)                                             \
  do {                                                                     \
    ::printf("[%s] [user(%#lx)] info: " FMT "\n", __FUNCTION__, m_user_id, \
             ##ARG);                                                       \
  } while (0)

// Has sensor index
#ifdef HAL_LLSD1
#undef HAL_LLSD1
#endif
#define HAL_LLSD1(FMT, ARG...)                             \
  do {                                                     \
    ::printf("[%s] [idx(%d)] " FMT "\n", __FUNCTION__,     \
             static_cast<int32_t>(m_sensor_index), ##ARG); \
  } while (0)

#ifdef HAL_LLSW1
#undef HAL_LLSW1
#endif
#define HAL_LLSW1(FMT, ARG...)                                 \
  do {                                                         \
    ::printf("[%s] [idx(%d)] warning:" FMT "\n", __FUNCTION__, \
             static_cast<int32_t>(m_sensor_index), ##ARG);     \
  } while (0)

#ifdef HAL_LLSE1
#undef HAL_LLSE1
#endif
#define HAL_LLSE1(FMT, ARG...)                                \
  do {                                                        \
    ::printf("[%s] [idx(%d)] error: " FMT "\n", __FUNCTION__, \
             static_cast<int32_t>(m_sensor_index), ##ARG);    \
  } while (0)

#ifdef HAL_LLSI1
#undef HAL_LLSI1
#endif
#define HAL_LLSI1(FMT, ARG...)                               \
  do {                                                       \
    ::printf("[%s] [idx(%d)] info: " FMT "\n", __FUNCTION__, \
             static_cast<int32_t>(m_sensor_index), ##ARG);   \
  } while (0)

// no sensor index: multi camera or others class
#ifdef HAL_LLD1
#undef HAL_LLD1
#endif
#define HAL_LLD1(FMT, ARG...)                        \
  do {                                               \
    ::printf("[%s] " FMT "\n", __FUNCTION__, ##ARG); \
  } while (0)

#ifdef HAL_LLW1
#undef HAL_LLW1
#endif
#define HAL_LLW1(FMT, ARG...)                                \
  do {                                                       \
    ::printf("[%s] warning:" FMT "\n", __FUNCTION__, ##ARG); \
  } while (0)

#ifdef HAL_LLE1
#undef HAL_LLE1
#endif
#define HAL_LLE1(FMT, ARG...)                               \
  do {                                                      \
    ::printf("[%s] error: " FMT "\n", __FUNCTION__, ##ARG); \
  } while (0)

#ifdef HAL_LLI1
#undef HAL_LLI1
#endif
#define HAL_LLI1(FMT, ARG...)                              \
  do {                                                     \
    ::printf("[%s] info: " FMT "\n", __FUNCTION__, ##ARG); \
  } while (0)

/******************************************************************************
 * LOG Level 2 : define per-frame
 ******************************************************************************/
// Has sensor index & user id
#ifdef HAL_LLSUD2_IF
#undef HAL_LLSUD2_IF
#endif
#define HAL_LLSUD2_IF(cond, FMT, ARG...) \
  do {                                   \
    if ((cond)) {                        \
      HAL_LLSUD1(__VA_ARGS__);           \
    }                                    \
  } while (0)

#ifdef HAL_LLSUW2_IF
#undef HAL_LLSUW2_IF
#endif
#define HAL_LLSUW2_IF(cond, FMT, ARG...) \
  do {                                   \
    if ((cond)) {                        \
      HAL_LLSUW1(__VA_ARGS__);           \
    }                                    \
  } while (0)

#ifdef HAL_LLSUE2_IF
#undef HAL_LLSUE2_IF
#endif
#define HAL_LLSUE2_IF(cond, FMT, ARG...) \
  do {                                   \
    if ((cond)) {                        \
      HAL_LLSUE1(__VA_ARGS__);           \
    }                                    \
  } while (0)

#ifdef HAL_LLSUI2_IF
#undef HAL_LLSUI2_IF
#endif
#define HAL_LLSUI2_IF(cond, FMT, ARG...) \
  do {                                   \
    if ((cond)) {                        \
      HAL_LLSUI1(__VA_ARGS__);           \
    }                                    \
  } while (0)

// Has user id
#ifdef HAL_LLUD2_IF
#undef HAL_LLUD2_IF
#endif
#define HAL_LLUD2_IF(cond, FMT, ARG...) \
  do {                                  \
    if ((cond)) {                       \
      HAL_LLUD1(__VA_ARGS__);           \
    }                                   \
  } while (0)

#ifdef HAL_LLUW2_IF
#undef HAL_LLUW2_IF
#endif
#define HAL_LLUW2_IF(cond, FMT, ARG...) \
  do {                                  \
    if ((cond)) {                       \
      HAL_LLUW1(__VA_ARGS__);           \
    }                                   \
  } while (0)

#ifdef HAL_LLUE2_IF
#undef HAL_LLUE2_IF
#endif
#define HAL_LLUE2_IF(cond, FMT, ARG...) \
  do {                                  \
    if ((cond)) {                       \
      HAL_LLUE1(__VA_ARGS__);           \
    }                                   \
  } while (0)

#ifdef HAL_LLUI2_IF
#undef HAL_LLUI2_IF
#endif
#define HAL_LLUI2_IF(cond, FMT, ARG...) \
  do {                                  \
    if ((cond)) {                       \
      HAL_LLUI1(__VA_ARGS__);           \
    }                                   \
  } while (0)

// Has sensor index
#ifdef HAL_LLSD2_IF
#undef HAL_LLSD2_IF
#endif
#define HAL_LLSD2_IF(cond, FMT, ARG...) \
  do {                                  \
    if ((cond)) {                       \
      HAL_LLSD1(__VA_ARGS__);           \
    }                                   \
  } while (0)

#ifdef HAL_LLSW2_IF
#undef HAL_LLSW2_IF
#endif
#define HAL_LLSW2_IF(cond, FMT, ARG...) \
  do {                                  \
    if ((cond)) {                       \
      HAL_LLSW1(__VA_ARGS__);           \
    }                                   \
  } while (0)

#ifdef HAL_LLSE2_IF
#undef HAL_LLSE2_IF
#endif
#define HAL_LLSE2_IF(cond, FMT, ARG...) \
  do {                                  \
    if ((cond)) {                       \
      HAL_LLSE1(__VA_ARGS__);           \
    }                                   \
  } while (0)

#ifdef HAL_LLSI2_IF
#undef HAL_LLSI2_IF
#endif
#define HAL_LLSI2_IF(cond, FMT, ARG...) \
  do {                                  \
    if ((cond)) {                       \
      HAL_LLSI1(__VA_ARGS__);           \
    }                                   \
  } while (0)

// no sensor index: multi camera or others class
#ifdef HAL_LLD2_IF
#undef HAL_LLD2_IF
#endif
#define HAL_LLD2_IF(cond, FMT, ARG...) \
  do {                                 \
    if ((cond)) {                      \
      HAL_LLD1(__VA_ARGS__);           \
    }                                  \
  } while (0)

#ifdef HAL_LLW2_IF
#undef HAL_LLW2_IF
#endif
#define HAL_LLW2_IF(cond, FMT, ARG...) \
  do {                                 \
    if ((cond)) {                      \
      HAL_LLW1(__VA_ARGS__);           \
    }                                  \
  } while (0)

#ifdef HAL_LLE2_IF
#undef HAL_LLE2_IF
#endif
#define HAL_LLE2_IF(cond, FMT, ARG...) \
  do {                                 \
    if ((cond)) {                      \
      HAL_LLE1(__VA_ARGS__);           \
    }                                  \
  } while (0)

#ifdef HAL_LLI2_IF
#undef HAL_LLI2_IF
#endif
#define HAL_LLI2_IF(cond, FMT, ARG...) \
  do {                                 \
    if ((cond)) {                      \
      HAL_LLI1(__VA_ARGS__);           \
    }                                  \
  } while (0)

/******************************************************************************
 * LOG Level ASSERT : ASSERT
 ******************************************************************************/
#ifdef HAL_ASSERT
#undef HAL_ASSERT
#endif
#define HAL_ASSERT(x)                                                   \
  do {                                                                  \
    bool __x = (x);                                                     \
    if (!__x) {                                                         \
      ::printf("[%s:%d] ASSERT FAILED: %s", __FUNCTION__, __LINE__, #x) \
    }                                                                   \
  } while (0);

#ifdef HALISP_ASSERT
#undef HALISP_ASSERT
#endif
#define HALISP_ASSERT(cond, fmt, arg...) \
      CAM_ULOG_ASSERT(NSCam::Utils::ULog::MOD_HALISP_RESULT, cond, fmt, ##arg)

#endif

#endif  // AAA_INCLUDE_LOG_UTIL_H_
