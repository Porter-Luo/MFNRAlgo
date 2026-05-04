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
#define LOG_TAG "GF_HAL2_DEPTH_POST_PROC"

#include "internal/gf_hal_imp.h"

#include "mtkcam-interfaces/utils/std/ULog.h"
#include "internal/common/stereo_dp_util.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_VSDOF_HAL);

namespace StereoHAL {

GF2_DPP_HAL::GF2_DPP_HAL() : GF_HAL_COMMON() {
  ::memset(&__initInfo, 0, sizeof(__initInfo));
  ::memset(&__preprocInfo, 0, sizeof(__preprocInfo));
  ::memset(&__postprocInfo, 0, sizeof(__postprocInfo));
  MY_LOGI("ctor, this:%p", this);
}

GF2_DPP_HAL::~GF2_DPP_HAL() {
  if (__pDvGfDrv) {
    AutoProfileUtil profile(NSCam::Utils::ULog::MOD_VSDOF_HAL, LOG_TAG,
                            "Delete MTKGF");
    __pDvGfDrv->DestroyInstance(__pDvGfDrv);
    __pDvGfDrv = nullptr;
  }

  MY_LOGI("dtor, this:%p", this);
}

void GF2_DPP_HAL::init(const GF_HAL_INIT_DATA& initData,
                       FastLogger* const logger) {
  GF_HAL_COMMON::init(initData, logger);

  __pDvGfDrv = MTKDVGF::CreateInstance();
  CAM_ULOG_ASSERT(NSCam::Utils::ULog::MOD_VSDOF_HAL, __pDvGfDrv != nullptr,
                  "GF instance is NULL!");
  // Init first
  {
    AutoProfileUtil profile(NSCam::Utils::ULog::MOD_VSDOF_HAL, LOG_TAG,
                            "Init MTKGF");
    const auto pSize = IStereoSizeProvider::getInstance();
    const auto depthSize = pSize->getBufferSize(E_DMBG, _eScenario, false);
    __initInfo.width = depthSize.size.w;
    __initInfo.height = depthSize.size.h;

    if (S_DVGF_OK != __pDvGfDrv->Init(&__initInfo)) {
      MY_LOGE("Fail to Init");
      return;
    }
  }
  // Get working buffer size
  {
    const auto size = __pDvGfDrv->GetWorkingBufSize();
    if (size > 0) {
      _workingBuffer = StereoDpUtil::allocImageBuffer(
            LOG_TAG, "GF2_HAL_WORKING_BUFFER", NSCam::eImgFmt_Y8,
            NSCam::MSize(size, 1));
      MY_LOGI("[GF_HAL2_DPP] Alloc %d bytes for GF working buffer", size);
    }
    if (S_DVGF_OK != __pDvGfDrv->SetWorkingBufAddr(
            reinterpret_cast<uint8_t*>(_workingBuffer->getBufVA(0)))) {
      MY_LOGE("Fail to SetWorkingBufAddr");
      return;
    }
  }
  _logInitInfo();
  return;
}

bool GF2_DPP_HAL::GF2PreProcRun(const GF2_PRE_PROC_IN_DATA& inData,
                                GF2_PRE_PROC_OUT_DATA& outData) {
  AutoProfileUtil profile(NSCam::Utils::ULog::MOD_VSDOF_HAL, LOG_TAG,
                          "PreProc");

  GF_HAL_COMMON::setParam(inData);
  ::memset(&__preprocInfo, 0, sizeof(__preprocInfo));

  auto SetInImage = [&](const DVGF_PRE_INPUT_ENUM id,
                        mcam::IImageBuffer* const buffer) {
    __preprocInfo.inputBufNum++;

    __preprocInfo.input[id].width = buffer->getImgSize().w;
    __preprocInfo.input[id].height = buffer->getImgSize().h;
    __preprocInfo.input[id].stride = buffer->getBufStridesInPixel(0);
    __preprocInfo.input[id].va = reinterpret_cast<void*>(buffer->getBufVA(0));
  };

  auto SetOutImage = [&](const DVGF_PRE_OUTPUT_ENUM id,
                        mcam::IImageBuffer* const buffer) {
    __preprocInfo.outputBufNum++;

    __preprocInfo.output[id].width = buffer->getImgSize().w;
    __preprocInfo.output[id].height = buffer->getImgSize().h;
    __preprocInfo.output[id].stride = buffer->getBufStridesInPixel(0);
    __preprocInfo.output[id].va = reinterpret_cast<void*>(buffer->getBufVA(0));
  };

  __preprocInfo.dvgfParams =
          reinterpret_cast<DVGFParams*>(inData.gf1Output->getBufVA(0));
  SetInImage(DVGF_PRE_INPUT_DEPTH, inData.dmwMap);
  SetOutImage(DVGF_PRE_OUTPUT_DEPTH, outData.dmwMap);

  return (S_DVGF_OK == __pDvGfDrv->Preprocess(&__preprocInfo));
}

bool GF2_DPP_HAL::GF2PostProcRun(const GF2_POST_PROC_IN_DATA& inData,
                                 GF2_POST_PROC_OUT_DATA& outData) {
  AutoProfileUtil profile(NSCam::Utils::ULog::MOD_VSDOF_HAL, LOG_TAG,
                          "PostProc");

  GF_HAL_COMMON::setParam(inData);
  ::memset(&__postprocInfo, 0, sizeof(__postprocInfo));

  auto SetInImage = [&](const DVGF_POST_INPUT_ENUM id,
                        mcam::IImageBuffer* const buffer) {
    __postprocInfo.inputBufNum++;

    __postprocInfo.input[id].width = buffer->getImgSize().w;
    __postprocInfo.input[id].height = buffer->getImgSize().h;
    __postprocInfo.input[id].stride = buffer->getBufStridesInPixel(0);
    __postprocInfo.input[id].va = reinterpret_cast<void*>(buffer->getBufVA(0));
  };

  auto SetOutImage = [&](const DVGF_POST_OUTPUT_ENUM id,
                        mcam::IImageBuffer* const buffer) {
    __postprocInfo.outputBufNum++;

    __postprocInfo.output[id].width = buffer->getImgSize().w;
    __postprocInfo.output[id].height = buffer->getImgSize().h;
    __postprocInfo.output[id].stride = buffer->getBufStridesInPixel(0);
    __postprocInfo.output[id].va = reinterpret_cast<void*>(buffer->getBufVA(0));
  };

  __postprocInfo.dvgfParams =
          reinterpret_cast<DVGFParams*>(inData.gf1Output->getBufVA(0));
  SetInImage(DVGF_POST_INPUT_BLUR, inData.blurMap);
  SetOutImage(DVGF_POST_OUTPUT_BLUR, outData.blurMap);

  _logProcInfo("");

  return (S_DVGF_OK == __pDvGfDrv->Postprocess(&__postprocInfo));
}

};  // namespace StereoHAL
