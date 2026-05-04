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
/* MediaTek Inc. (C) 2021. All rights reserved.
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
#define LOG_TAG "GF_HAL"

#include "internal/gf_hal_imp.h"

#include <memory>

#include "mtkcam-interfaces/feature/stereo/hal/stereo_setting_provider.h"
#include "mtkcam-interfaces/feature/stereo/hal/stereo_size_provider.h"
#include "mtkcam-interfaces/utils/std/ULog.h"

#include "internal/common/stereo_dp_util.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_VSDOF_HAL);

namespace StereoHAL {

GF_HAL_COMMON::GF_HAL_COMMON()
    : LOG_ENABLED(StereoSettingProvider::isLogEnabled(LOG_PERPERTY)),
      _DUMP_DUAL_NDD(StereoSettingProvider::isDualFeatureNDDEnabled()),
      _main1SensorScenario(StereoSettingProvider::getSensorScenarioMain1()),
      _moduleRot(StereoSettingProvider::getModuleRotation()) {
  ::memset(&_initInfo, 0, sizeof(_initInfo));
  ::memset(&_procInfo, 0, sizeof(_procInfo));
  ::memset(&_resultInfo, 0, sizeof(_resultInfo));
  _MIN_P1_CROP_RATIO =
    IStereoSizeProvider::getInstance()->getVSDoFMinPass1CropRatio();
}

GF_HAL_COMMON::~GF_HAL_COMMON() {
  StereoDpUtil::freeImageBuffer(LOG_TAG, _workingBuffer);
  _p3AAssist = nullptr;

  if (_pGfDrv) {
    _pGfDrv->Reset();
    _pGfDrv->destroyInstance(_pGfDrv);
    _pGfDrv = nullptr;
  }
}

void GF_HAL_COMMON::init(const GF_HAL_INIT_DATA& inData,
                         FastLogger* const logger) {
  _eScenario = inData.eScenario;
  _fastLogger = logger;
  int32_t main2Idx;
  StereoSettingProvider::getStereoSensorIndex(_sensorIndex, main2Idx);
  _p3AAssist = mtk::hal3a::IHal3AAssist::createInstance(_sensorIndex);
  _basePreviewCropRatio = StereoSettingProvider::getBasePreviewCropRatio();
}

void GF_HAL_COMMON::setParam(const GF_HAL_IN_DATA_COMMON& inData) {
  _dumpHint = inData.dumpHint;
  _pHalMeta = inData.pHalMeta;
  _frameNumber = (inData.frameNumber > 0) ? inData.frameNumber : 0;
  _requestNumber = (inData.requestNumber > 0) ? inData.requestNumber : 0;
}

void GF_HAL_COMMON::_logBufferInfo(const GFBufferInfo& buffer,
                                   const size_t index,
                                   const char* prefix) {
  if (!LOG_ENABLED) {
    return;
  }

  FAST_LOGD("%s[%d][Type]          %d", prefix, index, buffer.type);
  FAST_LOGD("%s[%d][Format]        %d", prefix, index, buffer.format);
  FAST_LOGD("%s[%d][Width]         %d", prefix, index, buffer.width);
  FAST_LOGD("%s[%d][Height]        %d", prefix, index, buffer.height);
  FAST_LOGD("%s[%d][Stride]        %d", prefix, index, buffer.stride);
  FAST_LOGD("%s[%d][PlaneAddr0]    %p", prefix, index, buffer.planeAddr0);
  FAST_LOGD("%s[%d][PlaneAddr1]    %p", prefix, index, buffer.planeAddr1);
  FAST_LOGD("%s[%d][PlaneAddr2]    %p", prefix, index, buffer.planeAddr2);
  FAST_LOGD("%s[%d][PlaneAddr3]    %p", prefix, index, buffer.planeAddr3);

  FAST_LOG_PRINT;
}

void GF_HAL_COMMON::_logBufferInfo(const DVGFBufferInfo& buffer,
                                   const size_t index,
                                   const char* prefix) {
  if (!LOG_ENABLED) {
    return;
  }

  FAST_LOGD("%s[%d][Width]         %d", prefix, index, buffer.width);
  FAST_LOGD("%s[%d][Height]        %d", prefix, index, buffer.height);
  FAST_LOGD("%s[%d][Stride]        %d", prefix, index, buffer.stride);
  FAST_LOGD("%s[%d][VA]            %p", prefix, index, buffer.va);

  FAST_LOG_PRINT;
}

void GF_HAL_COMMON::_dumpWorkingBuffer() {
  if (!_dumpHint || GETPROP("vendor.STEREO.dump.gf_wb") < 1) {
    return;
  }

  char dumpPath[PATH_MAX];
  genFileName_VSDOF_BUFFER(dumpPath, PATH_MAX, _dumpHint, "GF_WORKING_BUFFER");
  FILE* fp = fopen(dumpPath, "wb");
  if (NULL == fp) {
    MY_LOGE("Cannot dump GF working buffer to %s, error: %s", dumpPath,
            strerror(errno));
    return;
  }

  MY_LOGE_IF(
      fwrite(_initInfo.workingBuffAddr, 1, _initInfo.workingBuffSize, fp) == 0,
      "Write failed");
  MY_LOGE_IF(fflush(fp), "Flush failed");
  MY_LOGE_IF(fclose(fp), "Close failed");
}

};  // namespace StereoHAL
