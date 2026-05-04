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
#ifndef INCLUDE_MTKCAM_CORE_THIRDPARTY_CORE_PREVIEWQUALITYCHECKER_H_
#define INCLUDE_MTKCAM_CORE_THIRDPARTY_CORE_PREVIEWQUALITYCHECKER_H_
//
#include <mtkcam-interfaces/def/common.h>
#include "mtkcam-interfaces/utils/metadata/IMetadata.h"
//
/******************************************************************************
 *
 ******************************************************************************/
namespace NSCam {
namespace thirdparty {

enum SwitchAeOption {
  kQualityMode = 0,
  kPerformanceMode,
};

class PreviewQualityChecker {
 public:
  struct InputParam {
    uint32_t requestNo;
    uint32_t masterId;
    SensorMap<IMetadata*> *pvHalMeta;
  };

 public:
  PreviewQualityChecker(PreviewQualityChecker const&) = delete;
  PreviewQualityChecker& operator=(PreviewQualityChecker const&) = delete;
  /*
   * singleton
   */
  static PreviewQualityChecker& getInstance();
  /*
   * true: at least 1 sensor is qualified for preview,
   *　　　　request will send to StreamingFeaturePipe.
   * false: no sensor is qualified for preview, need drop
   */
  auto evaluateRequest(InputParam const& param) -> bool;
  /*
   * true:  if MTK_MULTI_CAM_3AAE_DISPLAY_INVALID is 0
   * false: if MTK_MULTI_CAM_3AAE_DISPLAY_INVALID is 1 or sensorId isn't found.
   */
  auto isValidAE(uint32_t sensorId, IMetadata const* pHalMeta) -> bool;

 private:
  PreviewQualityChecker();

  auto checkAeQuality(InputParam const& param) -> bool;

 private:
  int32_t mLogLevel = 0;
  int32_t mSwitchAeMode = 0;
};

/******************************************************************************
 *
 ******************************************************************************/
static bool evaluateFrameProcessing(
  NSCam::thirdparty::PreviewQualityChecker::InputParam const& inputParam) {
  // get singleton instance
  auto& checker = NSCam::thirdparty::PreviewQualityChecker::getInstance();
  return checker.evaluateRequest(inputParam);
}

/******************************************************************************
 *
 ******************************************************************************/
};      // namespace thirdparty
};      // namespace NSCam
#endif  // INCLUDE_MTKCAM_CORE_THIRDPARTY_CORE_PREVIEWQUALITYCHECKER_H_
