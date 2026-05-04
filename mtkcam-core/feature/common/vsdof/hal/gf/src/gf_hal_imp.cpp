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
/* MediaTek Inc. (C) 2019. All rights reserved.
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

#include <af_param.h>

#include <algorithm>
#include <memory>

#include "mtkcam-core/feature/vsdof/hal/gf_hal.h"
#include "mtkcam-core/feature/vsdof/providers/tuning_provider/stereo_tuning_provider.h"
#include "mtkcam-interfaces/feature/stereo/hal/stereo_aaa_info_provider.h"
#include "mtkcam-interfaces/utils/std/ULog.h"
#include "internal/common/stereo_dp_util.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_VSDOF_HAL);

namespace StereoHAL {

std::unique_ptr<GF_HAL> GF_HAL::createInstance(const ENUM_GF_STAGE& stage) {
  return std::make_unique<GF_HAL_IMP>(stage);
}

GF_HAL_IMP::GF_HAL_IMP(const ENUM_GF_STAGE& stage)
    : __fastLogger(NSCam::Utils::ULog::MOD_VSDOF_HAL, LOG_TAG, LOG_PERPERTY) {
  if (E_GF_STAGE_1 == stage) {
    __pGF1 = std::make_shared<GF1_HAL>();
  } else if (E_GF_STAGE_2 == stage) {
    __pGF2 = std::make_shared<GF2_HAL>();
  } else if (E_GF_STAGE_DPP == stage) {
    __pGF2_DPP = std::make_shared<GF2_DPP_HAL>();
  } else if (E_GF_STAGE_LEGACY == stage) {
    __pGF1 = std::make_shared<GF1_HAL>();
    __pGF2 = std::make_shared<GF2_HAL>();
    NSCam::MSize outSize(GF_HAL::getGF1OutputBufferSize(), 1);
    __gf1Output = StereoDpUtil::allocImageBuffer(
        LOG_TAG, "GF1_OUT", NSCam::eImgFmt_Y8, outSize);
    if (!__gf1Output.get()) {
      MY_LOGE("Fail to alloc GF output buffer");
    }
  } else {
    MY_LOGD("Unknown GF stage: %d", stage);
  }
  MY_LOGD("ctor, this:%p", this);
}

void GF_HAL_IMP::init(const GF_HAL_INIT_DATA& initData) {
  MY_LOGD("+");
  if (__pGF1) {
    __pGF1->init(initData, &__fastLogger);
  }

  if (__pGF2) {
    __pGF2->init(initData, &__fastLogger);
  }

  if (__pGF2_DPP) {
    __pGF2_DPP->init(initData, &__fastLogger);
  }
  MY_LOGD("-");
}

GF_HAL_IMP::~GF_HAL_IMP() {
  __pGF1 = nullptr;
  __pGF2 = nullptr;
  __pGF2_DPP = nullptr;

  StereoDpUtil::freeImageBuffer(LOG_TAG, __gf1Output);
  MY_LOGD("dtor, this:%p", this);
}

bool GF_HAL_IMP::GF1Run(const GF1_IN_DATA& inData, GF1_OUT_DATA& outData) {
  if (__pGF1) {
    return __pGF1->GF1Run(inData, outData);
  }

  MY_LOGE("Please create GF1 first");
  return false;
}

bool GF_HAL_IMP::GF2PreProcRun(const GF2_PRE_PROC_IN_DATA& inData,
                               GF2_PRE_PROC_OUT_DATA& outData) {
  if (__pGF2_DPP) {
    return __pGF2_DPP->GF2PreProcRun(inData, outData);
  }

  MY_LOGE("Please create GF2_DPP first");
  return false;
}

bool GF_HAL_IMP::GF2Run(const GF2_IN_DATA& inData, GF2_OUT_DATA& outData) {
  if (__pGF2) {
    return __pGF2->GF2Run(inData, outData);
  }

  MY_LOGE("Please create GF2 first");
  return false;
}

bool GF_HAL_IMP::GF2PostProcRun(const GF2_POST_PROC_IN_DATA& inData,
                                GF2_POST_PROC_OUT_DATA& outData) {
  if (__pGF2_DPP) {
    return __pGF2_DPP->GF2PostProcRun(inData, outData);
  }

  MY_LOGE("Please create GF2_DPP first");
  return false;
}

bool GF_HAL_IMP::GFHALRun(const GF_HAL_IN_DATA &inData,
                          GF_HAL_OUT_DATA &outData) {
  GF1_OUT_DATA gf1Out;
  gf1Out.dvgf = __gf1Output.get();
  if (GF1Run(inData, gf1Out)) {
    __gf2Input.gf1Output = gf1Out.dvgf;
    __gf2Input.guidedImage = inData.guidedImage;
    __gf2Input.confidenceMap = inData.confidenceMap;
    __gf2Input.dmwMap = inData.dmwMap;
    if (GF2Run(__gf2Input, outData)) {
      return true;
    }
  }

  return false;
}

};  // namespace StereoHAL
