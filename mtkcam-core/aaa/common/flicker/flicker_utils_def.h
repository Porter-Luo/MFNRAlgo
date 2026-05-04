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
 *     BY OPENING OR USING THIS FILE, BUYER HEREBY UNEQUIVOCALLY ACKNOWLEDGES
 *AND AGREES THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK
 *SOFTWARE") RECEIVED FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO
 *BUYER ON AN "AS-IS" BASIS ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL
 *WARRANTIES, EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE IMPLIED
 *WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE OR
 *NONINFRINGEMENT. NEITHER DOES MEDIATEK PROVIDE ANY WARRANTY WHATSOEVER WITH
 *RESPECT TO THE SOFTWARE OF ANY THIRD PARTY WHICH MAY BE USED BY, INCORPORATED
 *IN, OR SUPPLIED WITH THE MEDIATEK SOFTWARE, AND BUYER AGREES TO LOOK ONLY TO
 *SUCH THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO. MEDIATEK SHALL ALSO
 *     NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE RELEASES MADE TO BUYER'S
 *SPECIFICATION OR TO CONFORM TO A PARTICULAR STANDARD OR OPEN FORUM.
 *
 *     BUYER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND CUMULATIVE
 *LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER WILL BE, AT
 *MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT ISSUE, OR
 *REFUND ANY SOFTWARE LICENSE FEES OR SERVICE CHARGE PAID BY BUYER TO MEDIATEK
 *FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 *     THE TRANSACTION CONTEMPLATED HEREUNDER SHALL BE CONSTRUED IN ACCORDANCE
 *WITH THE LAWS OF THE STATE OF CALIFORNIA, USA, EXCLUDING ITS CONFLICT OF LAWS
 *PRINCIPLES.
 ************************************************************************************************/

#ifndef AAA_COMMON_FLICKER_FLICKER_UTILS_DEF_H_
#define AAA_COMMON_FLICKER_FLICKER_UTILS_DEF_H_

#include <mutex>
#include <memory>

/* android property */
#define PROP_FLK_VERBOSE_EN "vendor.debug.flicker_mgr.log.level"

#ifndef MODULE_MTK_3A
#define MODULE_MTK_3A (0)
#endif

#ifndef S_3A_OK
#define OK_CODE_DEFINE(modid, okid)             \
  ((int32_t)                              \
    ((uint32_t)(0x00000000) |             \
     (uint32_t)((modid & 0x7f) << 24) |   \
     (uint32_t)(okid & 0xffff))           \
  )

#define MTK3A_OKCODE(errid)   OK_CODE_DEFINE(MODULE_MTK_3A, errid)

#define S_3A_OK               MTK3A_OKCODE(0x0000)
#endif

#ifndef MFALSE
#define MFALSE 0
#endif

#ifndef MTRUE
#define MTRUE 1
#endif

#define FLK_LOGD(fmt, arg...)                            \
  {char str[4096];                                       \
  int log_len = snprintf(str, sizeof(str), fmt, ##arg); \
  if (m_util_list.LogOut != nullptr && log_len >= 0) {                   \
    m_util_list.LogOut(0, LOG_TAG, str);                   \
  }}
#define FLK_LOGI(fmt, arg...)                            \
  {char str[4096];                                       \
  int log_len = snprintf(str, sizeof(str), fmt, ##arg); \
  if (m_util_list.LogOut != nullptr && log_len >= 0) {                   \
    m_util_list.LogOut(1, LOG_TAG, str);                   \
  }}
#define FLK_LOGW(fmt, arg...)                            \
  {char str[4096];                                       \
  int log_len = snprintf(str, sizeof(str), fmt, ##arg); \
  if (m_util_list.LogOut != nullptr && log_len >= 0) {                   \
    m_util_list.LogOut(2, LOG_TAG, str);                   \
  }}
#define FLK_LOGE(fmt, arg...)                            \
  {char str[4096];                                       \
  int log_len = snprintf(str, sizeof(str), fmt, ##arg); \
  if (m_util_list.LogOut != nullptr && log_len >= 0) {                   \
    m_util_list.LogOut(3, LOG_TAG, str);                   \
  }}
#define FLK_T_LOGD(fmt, arg...)                          \
  {char str[4096];                                       \
  int log_len = snprintf(str, sizeof(str), fmt, ##arg); \
  if (m_util_list.LogOut != nullptr && log_len >= 0) {            \
    m_util_list.LogOut(0, LOG_TAG, str);            \
  }}

#define logD(level, ...)      \
  do {                         \
    if (level <= isDebug)               \
      FLK_LOGD(__VA_ARGS__); \
  } while (0)
#define algo_logD(fmt, arg...)      \
  do {                         \
    FLK_LOGD(fmt, ##arg); \
  } while (0)
#define logI(fmt, arg...)    \
  do {                       \
    FLK_LOGI(fmt, ##arg); \
  } while (0)
#define logE(fmt, arg...)    \
  do {                       \
    FLK_LOGE(fmt, ##arg); \
  } while (0)

#define PROPERTY_GET(STR, VAL) \
  ((m_util_list.PropertyGet != nullptr) ? m_util_list.PropertyGet(STR, VAL) : 0)
#define PROPERTY_SET(STR, VAL) \
  ((m_util_list.PropertySet != nullptr) ? m_util_list.PropertySet(STR, VAL) : 0)
// #define GET_PARA(sensor_id, sensor_type, sensor_mode, bin_ratio, buf)   \
//  (if (m_util_list.GetPara != nullptr)                                 \
//    m_util_list.GetPara(sensor_id, sensor_type,                       \
//      sensor_mode, bin_ratio, buf);)                                   \

template <typename T>
struct INST_T {
  std::once_flag onceFlag;
  std::unique_ptr<T> instance;
};

#define FLK_SENSOR_IDX_MAX 8

#endif  // AAA_COMMON_FLICKER_FLICKER_UTILS_DEF_H_
