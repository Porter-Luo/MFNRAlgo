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
#ifndef FEATURE_COMMON_VSDOF_HAL_VIDEOAIDEPTH_INCLUDE_INTERNAL_VIDEOAIDEPTH_HAL_IMP_H_
#define FEATURE_COMMON_VSDOF_HAL_VIDEOAIDEPTH_INCLUDE_INTERNAL_VIDEOAIDEPTH_HAL_IMP_H_

#include "mtkcam-core/feature/vsdof/hal/videoaidepth_hal.h"

#include <MTKVideoAIDepth.h>

#include <memory>
#include <vector>
#include <string>

#include "mtkcam-interfaces/feature/stereo/hal/FastLogger.h"
#include "mtkcam-interfaces/feature/stereo/hal/stereo_common.h"
#include "mtkcam-interfaces/feature/stereo/hal/stereo_setting_provider.h"
#include "mtkcam-interfaces/feature/stereo/hal/stereo_size_provider.h"

namespace StereoHAL {

#define DUMP_PATH_SIZE (128)

class VIDEO_AIDEPTH_HAL_IMP : public VIDEO_AIDEPTH_HAL {
 public:
  explicit VIDEO_AIDEPTH_HAL_IMP(VIDEO_AIDEPTH_HAL_INIT_PARAMS param);
  virtual ~VIDEO_AIDEPTH_HAL_IMP();

  bool VideoAIDepthHALRun(const VIDEO_AIDEPTH_HAL_PARAMS& param,
                          VIDEO_AIDEPTH_HAL_OUTPUT& output) override;

 private:
  void __init();
  bool __runAIDepth(const VIDEO_AIDEPTH_HAL_PARAMS& param,
                    VIDEO_AIDEPTH_HAL_OUTPUT& output);

  void __logInitData();
  void __logMainData();

 private:
  MTKVideoAIDepth* __pAIDepth = nullptr;
  VideoAIDepthInitInfo __initInfo;
  std::vector<VideoAIDepthCustomParam> __tuningInfo;
  VideoAIDepthWrkBuf __workingBufferInfo;
  VideoAIDepthInput __inputBufferInfo;
  VideoAIDepthOutput __outputBufferInfo;

  const bool __isMEEnabled;
  ENUM_STEREO_SCENARIO __eScenario = eSTEREO_SCENARIO_UNKNOWN;
  int __mainCamPos = 0;
  StereoArea __inputArea;
  StereoArea __inputDepthArea;
  NSCam::MSize __imgSize;
  std::vector<std::shared_ptr<mcam::IImageBuffer>> __workingBuffers;

  const bool LOG_ENABLED;
  char __dumpPrefix[DUMP_PATH_SIZE];
  NSCam::TuningUtils::FILE_DUMP_NAMING_HINT* __dumpHint = NULL;

  FastLogger __fastLogger;
};

}  // namespace StereoHAL

#endif  // FEATURE_COMMON_VSDOF_HAL_VIDEOAIDEPTH_INCLUDE_INTERNAL_VIDEOAIDEPTH_HAL_IMP_H_
