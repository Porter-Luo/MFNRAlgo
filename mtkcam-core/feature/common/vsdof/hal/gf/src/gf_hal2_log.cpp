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
#include <string>

#include "internal/gf_hal_imp.h"

namespace StereoHAL {

void GF2_HAL::_logInitInfo() {
  if (!LOG_ENABLED || !_fastLogger) {
    return;
  }

  FAST_LOGD("========= GF2 Init Info =========");
  // _initInfo
  FAST_LOGD("[GF Mode]      %d", _initInfo.gfMode);
  FAST_LOGD("[Stage]        %d", _initInfo.stage);
  FAST_LOGD("[InputWidth]   %d", _initInfo.inputWidth);
  FAST_LOGD("[InputHeight]  %d", _initInfo.inputHeight);
  //
  FAST_LOGD("[OutputWidth]  %d", _initInfo.outputWidth);
  FAST_LOGD("[OutputHeight] %d", _initInfo.outputHeight);
  //=== Init tuning info ===
  FAST_LOGD("[CoreNumber]   %d", _initInfo.pTuningInfo->coreNumber);

  std::ostringstream oss;
  for (int i = 0; i < _initInfo.pTuningInfo->clrTblSize; ++i) {
    oss << _initInfo.pTuningInfo->clrTbl[i] << " ";
  }
  FAST_LOGD("[Tuning Table] %s", oss.str().c_str());

  oss.clear();
  oss.str("");
  for (int i = 0; i < _initInfo.pTuningInfo->ctrlPointNum; ++i) {
    oss << _initInfo.pTuningInfo->dispCtrlPoints[i] << " ";
  }
  FAST_LOGD("[dispCtrlPoints] %s", oss.str().c_str());

  oss.clear();
  oss.str("");
  for (int i = 0; i < _initInfo.pTuningInfo->ctrlPointNum; ++i) {
    oss << _initInfo.pTuningInfo->blurGainTable[i] << " ";
  }
  FAST_LOGD("[blurGainTable] %s", oss.str().c_str());

#ifdef GF_CUSTOM_PARAM
  FAST_LOGD("[TuningInfo.NumOfParam]    %d", _initInfo.pTuningInfo->NumOfParam);
  for (MUINT32 j = 0; j < _initInfo.pTuningInfo->NumOfParam; ++j) {
    FAST_LOGD("[TuningInfo.params][%d]     %s: %d", j,
              _initInfo.pTuningInfo->params[j].key,
              _initInfo.pTuningInfo->params[j].value);
  }
#endif

  FAST_LOG_PRINT;
}

void GF2_HAL::_logProcInfo(const char* prefix  __unused) {
  if (!LOG_ENABLED || !_fastLogger) {
    return;
  }

  FAST_LOGD("========= GF2 Params Data =========");
  // __pDVGFParam
  FAST_LOGD("[Frame]        %d", _frameNumber);
  FAST_LOGD("[Request]      %d", _requestNumber);

  // Input buffer
  for (unsigned int i = 0; i < __pDVGFParam->numOfInBuffer; i++) {
    _logBufferInfo(__pDVGFParam->bufferInInfo[i],
                   static_cast<int>(i), "[In]");
  }
  // Output buffer
  for (unsigned int i = 0; i < __pDVGFParam->numOfOutBuffer; i++) {
    _logBufferInfo(__pDVGFParam->bufferOutInfo[i],
                   static_cast<int>(i), "[Out]");
  }

  FAST_LOG_PRINT;
}

void GF2_HAL::_logResultInfo() {
  if (!LOG_ENABLED || !_fastLogger) {
    return;
  }

  FAST_LOGD("========= GF2 Result =========");
  // Output buffer
  for (unsigned int i = 0; i < __pDVGFParam->numOfOutBuffer; i++) {
    _logBufferInfo(__pDVGFParam->bufferOutInfo[i],
                   static_cast<int>(i), "[Out]");
  }

  FAST_LOG_PRINT;
}

};  // namespace StereoHAL
