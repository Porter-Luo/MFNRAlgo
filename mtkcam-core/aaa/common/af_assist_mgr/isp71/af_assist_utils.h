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
#ifndef AAA_COMMON_AF_ASSIST_MGR_ISP71_AF_ASSIST_UTILS_H_
#define AAA_COMMON_AF_ASSIST_MGR_ISP71_AF_ASSIST_UTILS_H_

#define _GET_TIME_STAMP_US_()                             \
  ({                                                      \
    int64_t _ts = 0;                                      \
    struct timespec t;                                    \
    t.tv_sec = t.tv_nsec = 0;                             \
    clock_gettime(CLOCK_MONOTONIC, &t);                   \
    _ts = ((t.tv_sec) * 1000000000LL + t.tv_nsec) / 1000; \
    _ts;                                                  \
  })

#define AFASST_LOGD(fmt, arg...)                              \
  {                                                           \
    int len = 0;                                              \
    len = snprintf(m_log_str, sizeof(m_log_str), fmt, ##arg); \
    if (m_util_list.LogOut != nullptr && len > 0) {           \
      m_log_str[2047] = '\0';                                 \
      m_util_list.LogOut(0, LOG_TAG, m_log_str);              \
    }                                                         \
  }
#define AFASST_LOGI(fmt, arg...)                              \
  {                                                           \
    int len = 0;                                              \
    len = snprintf(m_log_str, sizeof(m_log_str), fmt, ##arg); \
    if (m_util_list.LogOut != nullptr && len > 0) {           \
      m_log_str[2047] = '\0';                                 \
      m_util_list.LogOut(1, LOG_TAG, m_log_str);              \
    }                                                         \
  }
#define AFASST_LOGW(fmt, arg...)                              \
  {                                                           \
    int len = 0;                                              \
    len = snprintf(m_log_str, sizeof(m_log_str), fmt, ##arg); \
    if (m_util_list.LogOut != nullptr && len > 0) {           \
      m_log_str[2047] = '\0';                                 \
      m_util_list.LogOut(2, LOG_TAG, m_log_str);              \
    }                                                         \
  }
#define AFASST_LOGE(fmt, arg...)                              \
  {                                                           \
    int len = 0;                                              \
    len = snprintf(m_log_str, sizeof(m_log_str), fmt, ##arg); \
    if (m_util_list.LogOut != nullptr && len > 0) {           \
      m_log_str[2047] = '\0';                                 \
      m_util_list.LogOut(3, LOG_TAG, m_log_str);              \
    }                                                         \
  }
#define AFA_T_LOGD(fmt, arg...)                                             \
  {                                                                         \
    int len = 0;                                                            \
    len = snprintf(_this->m_log_str, sizeof(_this->m_log_str), fmt, ##arg); \
    if (_this->m_util_list.LogOut != nullptr && len > 0) {                  \
      _this->m_log_str[2047] = '\0';                                        \
      _this->m_util_list.LogOut(0, LOG_TAG, _this->m_log_str);              \
    }                                                                       \
  }

#define AFASST_LOGD_IF(cond, ...) \
  do {                            \
    if ((cond)) {                 \
      AFASST_LOGD(__VA_ARGS__);   \
    }                             \
  } while (0)
#define AFASST_LOGI_IF(cond, ...) \
  do {                            \
    if ((cond)) {                 \
      AFASST_LOGI(__VA_ARGS__);   \
    }                             \
  } while (0)
#define AFASST_LOGW_IF(cond, ...) \
  do {                            \
    if ((cond)) {                 \
      AFASST_LOGW(__VA_ARGS__);   \
    }                             \
  } while (0)
#define AFASST_LOGE_IF(cond, ...) \
  do {                            \
    if ((cond)) {                 \
      AFASST_LOGE(__VA_ARGS__);   \
    }                             \
  } while (0)

#define PROPERTY_GET(STR, VAL) \
  ((m_util_list.PropertyGet != nullptr) ? m_util_list.PropertyGet(STR, VAL) : 0)
#define PROPERTY_SET(STR, VAL) \
  ((m_util_list.PropertySet != nullptr) ? m_util_list.PropertySet(STR, VAL) : 0)

///////////////////////////////////////////////////////////////////////////
//! Error code type definition : aaa_error_code.h
///////////////////////////////////////////////////////////////////////////
#ifndef MODULE_MTK_3A
#define MODULE_MTK_3A (0)
#endif

#ifndef S_3A_OK
#define OK_CODE_DEFINE(modid, okid)                                      \
  ((int32_t)((uint32_t)(0x00000000) | (uint32_t)((modid & 0x7f) << 24) | \
             (uint32_t)(okid & 0xffff)))

#define MTK3A_OKCODE(errid) OK_CODE_DEFINE(MODULE_MTK_3A, errid)

#define S_3A_OK MTK3A_OKCODE(0x0000)
#endif

#ifndef E_3A_ERR
#define ERROR_CODE_DEFINE(modid, errid)                                  \
  ((int32_t)((uint32_t)(0x80000000) | (uint32_t)((modid & 0x7f) << 24) | \
             (uint32_t)(errid & 0xffff)))

#define MTK3A_ERRCODE(errid) ERROR_CODE_DEFINE(MODULE_MTK_3A, errid)

#define E_3A_ERR MTK3A_ERRCODE(0x0100)
#endif

#ifndef MFALSE
#define MFALSE 0
#endif

#ifndef MTRUE
#define MTRUE 1
#endif

#endif  // AAA_COMMON_AF_ASSIST_MGR_ISP71_AF_ASSIST_UTILS_H_
