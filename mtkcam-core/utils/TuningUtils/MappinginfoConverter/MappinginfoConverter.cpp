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

#define LOG_TAG "MappinginfoConverter"

#include <MappinginfoConverter/MappinginfoConverter.h>

#include <mtkcam-interfaces/utils/std/ULog.h>
#include <mtkcam-interfaces/utils/debug/Properties.h>

#include <EFeature_string.h>
#include <ECustomFeature_string.h>
#include <ESensorFeature_string.h>
#include <ESensorMode_string.h>
#include <EStage_string.h>
#include <EAction_string.h>
#include <EApp_string.h>
#include <EFlash_string.h>
#include <EDBModule_string.h>

CAM_ULOG_DECLARE_MODULE_ID(MOD_TUNING_UTIL_BASIC);

#define MY_LOGV(fmt, arg...) CAM_ULOGMV("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGD(fmt, arg...) CAM_ULOGMD("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGI(fmt, arg...) CAM_ULOGMI("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGW(fmt, arg...) CAM_ULOGMW("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGE(fmt, arg...) CAM_ULOGME("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGA(fmt, arg...) CAM_ULOGM_ASSERT("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGF(fmt, arg...) CAM_ULOGM_FATAL("[%s] " fmt, __FUNCTION__, ##arg)

#define MY_LOGV_IF(cond, ...) \
  do {                        \
    if ((cond))               \
      MY_LOGV(__VA_ARGS__);   \
  } while (0)
#define MY_LOGD_IF(cond, ...) \
  do {                        \
    if ((cond))               \
      MY_LOGD(__VA_ARGS__);   \
  } while (0)
#define MY_LOGI_IF(cond, ...) \
  do {                        \
    if ((cond))               \
      MY_LOGI(__VA_ARGS__);   \
  } while (0)
#define MY_LOGW_IF(cond, ...) \
  do {                        \
    if ((cond))               \
      MY_LOGW(__VA_ARGS__);   \
  } while (0)
#define MY_LOGE_IF(cond, ...) \
  do {                        \
    if ((cond))               \
      MY_LOGE(__VA_ARGS__);   \
  } while (0)
#define MY_LOGA_IF(cond, ...) \
  do {                        \
    if ((cond))               \
      MY_LOGA(__VA_ARGS__);   \
  } while (0)
#define MY_LOGF_IF(cond, ...) \
  do {                        \
    if ((cond))               \
      MY_LOGF(__VA_ARGS__);   \
  } while (0)


static const char* const err_string = "not valid";

MappinginfoConverter* MappinginfoConverter::createInstance() {
  static MappinginfoConverter singleton;
  return &singleton;
}

MappinginfoConverter::MappinginfoConverter()
  : m_bIsLogEnable(false) {
  m_bIsLogEnable = NSCam::Utils::Properties::property_get_int32(
                       "vendor.debug.mappinginfoConverter.enable", 0);
}

MappinginfoConverter::~MappinginfoConverter() {}

bool MappinginfoConverter::isFactorValid(NSIspTuning::EDim_T dim,
                             uint32_t factor,
                             uint32_t factor_max_num) {
  if (factor < factor_max_num) {
    return true;
  } else {
    MY_LOGD_IF(m_bIsLogEnable,
        "dim(%d) factor(%d) exceeds max num(%d)", dim, factor, factor_max_num);
    return false;
  }
}

const char* MappinginfoConverter::factorToString(NSIspTuning::EDim_T dim,
                                                 uint32_t factor) {
  MY_LOGD_IF(m_bIsLogEnable, "dim(%d) factor(%d)", dim, factor);

  switch (dim) {
  case NSIspTuning::EDim_Action:
    return isFactorValid(dim, factor, NSIspTuning::EAction_NUM) ?
        strEAction[factor] : err_string;

  case NSIspTuning::EDim_App:
    return isFactorValid(dim, factor, NSIspTuning::EApp_NUM) ?
        strEApp[factor] : err_string;

  case NSIspTuning::EDim_Flash:
    return isFactorValid(dim, factor, NSIspTuning::EFlash_NUM) ?
        strEFlash[factor] : err_string;

  case NSIspTuning::EDim_Feature:
    return isFactorValid(dim, factor, NSIspTuning::EFeature_NUM) ?
        strEFeature[factor] : err_string;

  case NSIspTuning::EDim_Stage:
    return isFactorValid(dim, factor, NSIspTuning::EStage_NUM) ?
        strEStage[factor] : err_string;

  case NSIspTuning::EDim_CustomFeature:
    return isFactorValid(dim, factor, NSIspTuning::ECustomFeature_NUM) ?
        strECustomFeature[factor] : err_string;

  case NSIspTuning::EDim_SensorFeature:
    return isFactorValid(dim, factor, NSIspTuning::ESensorFeature_NUM) ?
        strESensorFeature[factor] : err_string;

  case NSIspTuning::EDim_SensorMode:
    return isFactorValid(dim, factor, NSIspTuning::ESensorMode_NUM) ?
        strESensorMode[factor] : err_string;

  default:
    MY_LOGD_IF(m_bIsLogEnable, "dim(%d) not supported", dim);
    return err_string;
  }
}

const char* MappinginfoConverter:: factorToStringModule(uint32_t module) {
  MY_LOGD_IF(m_bIsLogEnable, "[factorToStringModule] module(%d)", module);
    return (module < NSIspTuning::EModuleDB_NUM) ?
        strEModuleDB[module] : err_string;
}

