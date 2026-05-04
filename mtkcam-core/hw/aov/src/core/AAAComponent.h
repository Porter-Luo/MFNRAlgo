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
 * MediaTek Inc. (C) 2010. All rights reserved.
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

#ifndef HW_AOV_SRC_CORE_AAACOMPONENT_H_
#define HW_AOV_SRC_CORE_AAACOMPONENT_H_

#include <mtkcam-interfaces/aaahal/aov_assist/IAOVAssist.h>

#include <memory>

#include "Component.h"
#include "SystemLog.h"

class AAAComponent: public Component<AAAComponent> {
 public:
  AAAComponent()
    : assist_(nullptr),
      buffer_(nullptr) {
    buffer_ = new uint8_t[AOV_MAX_AAA_SIZE];
  }

  ~AAAComponent() {
    resetAssist();

    if (buffer_) {
      delete[] buffer_;
      buffer_ = nullptr;
    }
  }

  int startImpl(UserParam& userParam) {
    LOG_INF("AAA component start(%p)+", &userParam);

    assist_ = mtk::hal3a::IAOVAssist::createInstance(userParam.sensor_id);

    mtk::hal3a::mtk_aov_init_input sensor;
    sensor.sensor_mode = userParam.sensor_scene;
    sensor.sensor_width = userParam.sensor_width;
    sensor.sensor_height = userParam.sensor_height;
    sensor.fps = userParam.frame_rate;
    sensor.app_mode = userParam.frame_mode;

    int32_t size = assist_->getAOVInitBufSize(sensor);
    if (size > AOV_MAX_AAA_SIZE) {
      LOG_ERR("failed to prepare aaa(%d)", size);
      return -1;
    }

    LOG_INF("AAA start data size(%d)", size);

    assist_->getAOVInitInfo(
      reinterpret_cast<intptr_t>(buffer_), size);

    userParam.aaa_size = size;
    userParam.aaa_info = buffer_;

    LOG_INF("AAA component start(%p)-", &userParam);

    return 0;
  }

  int stopImpl() {
    LOG_INF("AAA component stop+");
    resetAssist();
    LOG_INF("AAA component stop-");

    return 0;
  }

 private:
  void resetAssist() {
    if (assist_) {
      assist_->unInitAOVAssist();
      assist_.reset();
    }
  }

  std::shared_ptr<mtk::hal3a::IAOVAssist> assist_;
  uint8_t *buffer_;
};

#endif  // HW_AOV_SRC_CORE_AAACOMPONENT_H_
