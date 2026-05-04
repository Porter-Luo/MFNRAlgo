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
/* MediaTek Inc. (C) 2020. All rights reserved.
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

/*******************************************************************************
 *     LEGAL DISCLAIMER
 *
 *     (Header of MediaTek Software/Firmware Release or Documentation)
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
 ******************************************************************************/
#ifdef LOG_TAG
#undef LOG_TAG
#endif
#define LOG_TAG "StereoTuningProvider_HWFE"

#include "internal/hw_fe_tuning.h"

#include "mtkcam-interfaces/utils/std/ULog.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_MULTICAM_PROVIDER);

using StereoHAL::ENUM_STEREO_SENSOR;

#if defined(__func__)
#undef __func__
#endif
#define __func__ __FUNCTION__

#define MY_LOGD(fmt, arg...) CAM_ULOGMD("[%s]" fmt, __func__, ##arg)
#define MY_LOGI(fmt, arg...) CAM_ULOGMI("[%s]" fmt, __func__, ##arg)
#define MY_LOGW(fmt, arg...) \
  CAM_ULOGMW("[%s] WRN(%5d):" fmt, __func__, __LINE__, ##arg)
#define MY_LOGE(fmt, arg...) \
  CAM_ULOGME("[%s] %s ERROR(%5d):" fmt, __func__, __FILE__, __LINE__, ##arg)

#define MY_LOGD_IF(cond, arg...) \
  if (cond) {                    \
    MY_LOGD(arg);                \
  }
#define MY_LOGI_IF(cond, arg...) \
  if (cond) {                    \
    MY_LOGI(arg);                \
  }
#define MY_LOGW_IF(cond, arg...) \
  if (cond) {                    \
    MY_LOGW(arg);                \
  }
#define MY_LOGE_IF(cond, arg...) \
  if (cond) {                    \
    MY_LOGE(arg);                \
  }

HW_FETuning::HW_FETuning(const _JSON_TYPE& tuningJson) {
  __feinfoMap[8] = NSCam::NSImgStream::FEInfo();
  __feinfoMap[16] = NSCam::NSImgStream::FEInfo();

  _init(tuningJson);
}

HW_FETuning::~HW_FETuning() {}

bool HW_FETuning::retrieveTuningParams(StereoHAL::TuningQuery_T& query) {
  NSCam::NSImgStream::FEInfo* feInfo =
      reinterpret_cast<NSCam::NSImgStream::FEInfo*>(
          query.results[QUERY_KEY_HWFE_INFO]);

  if (NULL == feInfo) {
    MY_LOGE("Cannot get %s", QUERY_KEY_HWFE_INFO);
    return false;
  }

  bool result = true;
  int blockSize = query.intParams[QUERY_KEY_HWFE_BLOCKSIZE];
  ENUM_STEREO_SENSOR sensor =
      static_cast<ENUM_STEREO_SENSOR>(query.intParams[QUERY_KEY_HWFE_SENSOR]);
  if (__feinfoMap.find(blockSize) != __feinfoMap.end()) {
    ::memcpy(feInfo, &__feinfoMap[blockSize],
             sizeof(NSCam::NSImgStream::FEInfo));

    if (feInfo->mFEIN_HT == 0 ||
        feInfo->mFEIN_WD == 0) {
      ENUM_BUFFER_NAME stage;
      if (StereoHAL::eSTEREO_SENSOR_MAIN1 == sensor) {
        stage = (16 == blockSize) ?  E_FEB_M : E_FEC_M;
      } else {
        stage = (16 == blockSize) ?  E_FEB_S : E_FEC_S;
      }
      result = __getFEOInputInfo(stage, *feInfo);
    }
  } else {
    MY_LOGE("Unknown block size: %d", blockSize);
    result = false;
  }

  return result;
}

void HW_FETuning::_initDefaultValues() {
  {
    NSCam::NSImgStream::FEInfo& feInfo = __feinfoMap[16];
    feInfo.mFEMODE = 1;
    feInfo.mFEPARAM = 4;
    feInfo.mFEFLT_EN = 1;
    feInfo.mFETH_G = 1;
    feInfo.mFETH_C = 0;
    feInfo.mFEDSCR_SBIT = 3;
    feInfo.mFEXIDX = 0;
    feInfo.mFEYIDX = 0;
    feInfo.mFESTART_X = 0;
    feInfo.mFESTART_Y = 0;
    feInfo.mFEIN_HT = 0;
    feInfo.mFEIN_WD = 0;
  }

  {
    NSCam::NSImgStream::FEInfo& feInfo = __feinfoMap[8];
    feInfo.mFEMODE = 2;
    feInfo.mFEPARAM = 4;
    feInfo.mFEFLT_EN = 1;
    feInfo.mFETH_G = 1;
    feInfo.mFETH_C = 0;
    feInfo.mFEDSCR_SBIT = 3;
    feInfo.mFEXIDX = 0;
    feInfo.mFEYIDX = 0;
    feInfo.mFESTART_X = 0;
    feInfo.mFESTART_Y = 0;
    feInfo.mFEIN_HT = 0;
    feInfo.mFEIN_WD = 0;
  }
}

void HW_FETuning::log(FastLogger& logger, bool inJSON) {
  if (inJSON) {
    return StereoTuningBase::log(logger, inJSON);
  }

  logger.FastLogD("%s", "======== FE Parameters ========");
  for (FE_MAP_T::iterator it = __feinfoMap.begin(); it != __feinfoMap.end();
       ++it) {
    int blockSize = it->first;
    NSCam::NSImgStream::FEInfo& feInfo = it->second;

    logger.FastLogD("BlockSize: %d", blockSize)
        .FastLogD("mFEMODE:      %d", feInfo.mFEMODE)
        .FastLogD("mFEPARAM:     %d", feInfo.mFEPARAM)
        .FastLogD("mFEFLT_EN:    %d", feInfo.mFEFLT_EN)
        .FastLogD("mFETH_G:      %d", feInfo.mFETH_G)
        .FastLogD("mFETH_C:      %d", feInfo.mFETH_C)
        .FastLogD("mFEDSCR_SBIT: %d", feInfo.mFEDSCR_SBIT)
        .FastLogD("mFEXIDX:      %d", feInfo.mFEXIDX)
        .FastLogD("mFEYIDX:      %d", feInfo.mFEYIDX)
        .FastLogD("mFESTART_X:   %d", feInfo.mFESTART_X)
        .FastLogD("mFESTART_Y:   %d", feInfo.mFESTART_Y)
        .FastLogD("mFEIN_HT:     %d", feInfo.mFEIN_HT)
        .FastLogD("mFEIN_WD:     %d", feInfo.mFEIN_WD)
        .FastLogD("%s", "-------------------------------");
  }

  logger.print();
}

void HW_FETuning::_loadValuesFromDocument(const _JSON_TYPE& feValues) {
  for (auto& feValue : feValues) {
    int blockSize = feValue[VALUE_KEY_PARAMETERS][QUERY_KEY_HWFE_BLOCKSIZE];
    if (__feinfoMap.find(blockSize) == __feinfoMap.end()) {
      MY_LOGE("Unkown block size %d", blockSize);
      continue;
    }

    NSCam::NSImgStream::FEInfo& feInfo = __feinfoMap[blockSize];
    const _JSON_TYPE& tuningValues = feValue[VALUE_KEY_VALUES];
    feInfo.mFEMODE      = _getInt(tuningValues, "mFEMODE");
    feInfo.mFEPARAM     = _getInt(tuningValues, "mFEPARAM");
    feInfo.mFEFLT_EN    = _getInt(tuningValues, "mFEFLT_EN");
    feInfo.mFETH_G      = _getInt(tuningValues, "mFETH_G");
    feInfo.mFETH_C      = _getInt(tuningValues, "mFETH_C");
    feInfo.mFEDSCR_SBIT = _getInt(tuningValues, "mFEDSCR_SBIT");
    feInfo.mFEXIDX      = _getInt(tuningValues, "mFEXIDX");
    feInfo.mFEYIDX      = _getInt(tuningValues, "mFEYIDX");
    feInfo.mFESTART_X   = _getInt(tuningValues, "mFESTART_X");
    feInfo.mFESTART_Y   = _getInt(tuningValues, "mFESTART_Y");
    feInfo.mFEIN_HT     = _getInt(tuningValues, "mFEIN_HT");
    feInfo.mFEIN_WD     = _getInt(tuningValues, "mFEIN_WD");
  }
}

bool HW_FETuning::__getFEOInputInfo(const ENUM_BUFFER_NAME stage,
                                    NSCam::NSImgStream::FEInfo& feInfo) {
  StereoHAL::StereoArea area;
  area = IStereoSizeProvider::getInstance()->getBufferSize(stage);

  feInfo.mFEIN_WD   = area.contentSize().w;
  feInfo.mFEIN_HT   = area.contentSize().h;

  return true;
}
