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

#ifndef HW_AOV_SRC_CORE_TUNECOMPONENT_H_
#define HW_AOV_SRC_CORE_TUNECOMPONENT_H_

#include <ITuningDataProvider.h>

#include <memory>

#include "Component.h"
#include "IAOVSensor.h"
#include "SystemLog.h"

class TuneComponent: public Component<TuneComponent> {
 public:
  TuneComponent()
    : sensor_(IAOVSensor::getInstance()),
      tune_(nullptr),
      buffer_(nullptr) {
    buffer_ = new uint8_t[AOV_MAX_TUNING_SIZE];
  }

  ~TuneComponent() {
    resetTune();

    if (buffer_) {
      delete[] buffer_;
      buffer_ = nullptr;
    }
  }

  int startImpl(UserParam& userParam) {
    LOG_INF("tune component start(%p)+", &userParam);

    int device = sensor_.getSensorDev(userParam.sensor_id);

    tune_ = mtk::isphal::v1::ITuningDataProvider::
      createInstance(userParam.sensor_id, device);

    int64_t size;

    // Read tuune size
    int ret = tune_->sendcmd(mtk::isphal::v1::
      ITuningDataProvider::kTuningProviderCmd_get_AOV_tuning_size,
      reinterpret_cast<intptr_t>(&(size)), sizeof(size),
        reinterpret_cast<intptr_t>(&(userParam.frame_mode)),
        sizeof(userParam.frame_mode));
    if (ret < 0) {
      LOG_ERR("failed to read tune size");
      return -1;
    }

    LOG_INF("tune start data size(%ld)", size);

    if (size > AOV_MAX_TUNING_SIZE) {
      LOG_ERR("failed to prepare tune(%ld)", size);
      return -1;
    }

    // Read tune data
    ret = tune_->sendcmd(
      mtk::isphal::v1::ITuningDataProvider::kTuningProviderCmd_get_AOV_tuning,
      reinterpret_cast<intptr_t>(buffer_), size,
        reinterpret_cast<intptr_t>(&(userParam.frame_mode)),
        sizeof(userParam.frame_mode));
    if (ret < 0) {
      userParam.tuning_size = 0;

      LOG_ERR("failed to read tune data");
      return -1;
    }

    userParam.tuning_size = size;
    userParam.tuning_info = buffer_;

    LOG_INF("tune component start(%p)-", &userParam);

    return 0;
  }

  int stopImpl() {
    LOG_INF("tune component stop+");
    resetTune();
    LOG_INF("tune component stop-");

    return 0;
  }

 private:
  void resetTune() {
    if (tune_) {
      tune_.reset();
    }
  }

  IAOVSensor &sensor_;
  std::shared_ptr<mtk::isphal::v1::ITuningDataProvider> tune_;
  uint8_t *buffer_;
};

#endif  // HW_AOV_SRC_CORE_TUNECOMPONENT_H_
