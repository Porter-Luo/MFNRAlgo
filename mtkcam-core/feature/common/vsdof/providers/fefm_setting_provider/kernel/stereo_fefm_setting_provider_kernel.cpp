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
#define LOG_TAG "StereoFeFmSettingProviderKernel"

#include "internal/kernel/stereo_fefm_setting_provider_kernel.h"

#include "mtkcam-interfaces/utils/std/ULog.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_MULTICAM_PROVIDER);

#define MY_LOGI(fmt, arg...) CAM_ULOGMI("[%s]" fmt, __FUNCTION__, ##arg)
#define MY_LOGE(fmt, arg...) \
  CAM_ULOGME("[%s] %s ERROR(%5d):" fmt, __FUNCTION__, __FILE__, __LINE__, ##arg)
#define MY_LOGE_IF(cond, arg...) \
  if (cond) {                    \
    MY_LOGE(arg);                \
  }

namespace StereoHAL {

StereoFeFmSettingProviderKernel::StereoFeFmSettingProviderKernel() {
  MY_LOGI("+, this:%p", this);
  MY_LOGI("-");
}

StereoFeFmSettingProviderKernel::~StereoFeFmSettingProviderKernel() {
  MY_LOGI("+, this:%p", this);
  MY_LOGI("-");
}

void StereoFeFmSettingProviderKernel::init(const bool isMainAF,
                                           const bool isAuxiAF) {
  __focus_type_main = (isMainAF) ? eFeFmFocusType::FOCUS_AF
                                 : eFeFmFocusType::FOCUS_FF;
  __focus_type_auxi = (isAuxiAF) ? eFeFmFocusType::FOCUS_AF
                                 : eFeFmFocusType::FOCUS_FF;

  auto _p = std::memset(__afQueue, 0, sizeof(__afQueue));
  _p = std::memset(__ffQueue, 0, sizeof(__ffQueue));

  __ffQueue[0].isTrigger = false;
  __ffQueue[0].frameNumber = -1;

  __afQueue[0].isAFValid[0] = false;
  __afQueue[0].isAFValid[1] = false;
  __afQueue[0].frameNumber[0] = -1;
  __afQueue[0].frameNumber[1] = -1;

  MY_LOGI("focus type: main %s auxi %s",
           toFeFmFocusTypeStr(__focus_type_main).c_str(),
           toFeFmFocusTypeStr(__focus_type_auxi).c_str());
}

bool StereoFeFmSettingProviderKernel::queryFeFmTrigger(
    const int32_t mainFrameNo,
    const int32_t auxiFrameNo,
    const bool isMainAfValid,
    const bool isAuxiAfValid) {

  if (__focus_type_main == eFeFmFocusType::FOCUS_FF) {  // FF+FF
    return __queryFF(mainFrameNo);
  } else {
    return __queryAF(mainFrameNo, auxiFrameNo, isMainAfValid, isAuxiAfValid);
  }
}

int StereoFeFmSettingProviderKernel::__queryAF(const int32_t mainFrameNo,
                                               const int32_t auxiFrameNo,
                                               const bool isMainAfValid,
                                               const bool isAuxiAfValid) {
  size_t currentIndex = 0;
  if (mainFrameNo > __afQueue[__curIndex].frameNumber[0]) {
    // Insert mode
    if (__curIndex + 1 < CHECK_QUEUE_SIZE) {
      __curIndex++;
    } else {
      __curIndex = 0;
    }

    CheckQueueElement& elm = __afQueue[__curIndex];
    elm.frameNumber[0] = mainFrameNo;
    elm.frameNumber[1] = auxiFrameNo;
    elm.isAFValid[0] = isMainAfValid;
    elm.isAFValid[1] = isAuxiAfValid;

    currentIndex = __curIndex;
  } else {
    // Search mode
    currentIndex = __curIndex;
    bool isFound = false;
    for (int32_t si = CHECK_QUEUE_SIZE - 1; si >= 0; --si) {
      if (__afQueue[currentIndex].frameNumber[0] == mainFrameNo &&
          __afQueue[currentIndex].frameNumber[1] == auxiFrameNo) {
        isFound = true;
        break;
      }

      currentIndex--;
      if (currentIndex <= 0) {
        currentIndex = CHECK_QUEUE_SIZE - 1;
      }
    }

    MY_LOGE_IF(!isFound, "Cannot find frameNo %d %d in check list",
               mainFrameNo, auxiFrameNo);
  }

  size_t preIndex = (currentIndex > 0) ? currentIndex - 1 : 0;
  bool af_valid_main_pre = __afQueue[preIndex].isAFValid[0];
  bool af_valid_main_now = __afQueue[currentIndex].isAFValid[0];

  bool af_valid_auxi_pre = __afQueue[preIndex].isAFValid[1];
  bool af_valid_auxi_now = __afQueue[currentIndex].isAFValid[1];

  if (__focus_type_auxi == eFeFmFocusType::FOCUS_FF) {  // AF+FF
    if (af_valid_main_pre == false && af_valid_main_now == true) {
      return true;
    } else {
      return false;
    }
  } else {  // AF+AF
    if ((af_valid_main_pre == false && af_valid_main_now == true &&
                                       af_valid_auxi_now == true) ||
        (af_valid_auxi_pre == false && af_valid_auxi_now == true &&
                                       af_valid_main_now == true)) {
      return true;
    } else {
      return false;
    }
  }
}

int StereoFeFmSettingProviderKernel::__queryFF(const int32_t mainFrameNo) {
  size_t currentIndex = 0;
  if (mainFrameNo > __ffQueue[__curIndex].frameNumber) {
    // Insert mode
    if (__curIndex + 1 < CHECK_QUEUE_SIZE) {
      __curIndex++;
    } else {
      __curIndex = 0;
    }

    CheckQueueElement_FF& elm = __ffQueue[__curIndex];
    elm.frameNumber = mainFrameNo;
    __reqular_trigger_count++;
    if (__reqular_trigger_count >= REQULAR_TRIGGER_COUNT_DEFAULT) {
      elm.isTrigger = true;
      __reqular_trigger_count = 0;
    } else {
      elm.isTrigger = false;
    }

    currentIndex = __curIndex;
  } else {
    // Search mode
    currentIndex = __curIndex;
    bool isFound = false;
    for (int32_t si = CHECK_QUEUE_SIZE - 1; si >= 0; --si) {
      if (__ffQueue[currentIndex].frameNumber == mainFrameNo) {
        isFound = true;
        break;
      }

      currentIndex--;
      if (currentIndex <= 0) {
        currentIndex = CHECK_QUEUE_SIZE - 1;
      }
    }

    MY_LOGE_IF(!isFound, "Cannot find frameNo %d in check list", mainFrameNo);
  }

  return __ffQueue[currentIndex].isTrigger;
}

}  // namespace StereoHAL
