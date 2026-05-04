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
#ifndef INCLUDE_MTKCAM_CORE_FEATURE_VSDOF_HAL_VIDEOAIDEPTH_HAL_H_
#define INCLUDE_MTKCAM_CORE_FEATURE_VSDOF_HAL_VIDEOAIDEPTH_HAL_H_

#include <mtkcam-interfaces/feature/stereo/hal/stereo_common.h>
#include <mtkcam-interfaces/utils/TuningUtils/FileDumpNamingRule.h>

namespace StereoHAL {

struct VIDEO_AIDEPTH_HAL_INIT_PARAMS {
  MUINT32 previewFPS = 30;
  bool isMEEnabled = false;
};

struct VIDEO_AIDEPTH_HAL_PARAMS {
  int mainCamPos =
      0;  // From StereoSettingProvider::getSensorRelativePosition(), 0 is lhs
  mcam::IImageBuffer* imageMain1 = NULL;
  mcam::IImageBuffer* imageMain2 = NULL;
  mcam::IImageBuffer* disparityMap = NULL;
  mcam::IImageBuffer* confidenceMap = NULL;
  mcam::IImageBuffer* coloredImage = NULL;

  mcam::IImageBuffer* preImageMain1 = nullptr;
  mcam::IImageBuffer* preDepthMap = nullptr;
  bool noPreBuffer = false;

  int iso = 0;
  int64_t exposureTime = 0;

  // Dump buffers & settings
  NSCam::TuningUtils::FILE_DUMP_NAMING_HINT* dumpHint = NULL;
  int dumpLevel = 2;
};

struct VIDEO_AIDEPTH_HAL_OUTPUT {
  mcam::IImageBuffer* depthMap = NULL;
  mcam::IImageBuffer* confidenceMap = NULL;
};

class VIDEO_AIDEPTH_HAL {
 public:
  /**
   * \brief Create a new instance
   * \details Create instance, callers should delete them after used
   * \return A new instance
   */
  static VIDEO_AIDEPTH_HAL* createInstance(VIDEO_AIDEPTH_HAL_INIT_PARAMS param);

  /**
   * \brief Default destructor
   * \details Default destructor, callers should delete them after used
   */
  virtual ~VIDEO_AIDEPTH_HAL() {}

  /**
   * \brief Run Video AIDepth algorithm
   * \details Run Video AIDepth algorithm
   *
   * \param param Video AIDepth input parameter
   * \param output Video AIDepth output parameter
   *
   * \return True if success
   */
  virtual bool VideoAIDepthHALRun(const VIDEO_AIDEPTH_HAL_PARAMS& param,
                                  VIDEO_AIDEPTH_HAL_OUTPUT& output) = 0;

 protected:
  VIDEO_AIDEPTH_HAL() {}
};

}  // namespace StereoHAL

#endif  // INCLUDE_MTKCAM_CORE_FEATURE_VSDOF_HAL_VIDEOAIDEPTH_HAL_H_
