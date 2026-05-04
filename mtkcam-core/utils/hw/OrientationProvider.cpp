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
 * MediaTek Inc. (C) 2020. All rights reserved.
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

#define LOG_TAG "OrientationProvider"

#include <mtkcam-interfaces/utils/std/ULog.h>
#include <mtkcam-interfaces/utils/sys/SensorProvider.h>
#include <mtkcam-interfaces/utils/hw/OrientationProvider.h>
#include <mtkcam-interfaces/utils/debug/Properties.h>

#include <math.h>
#include <mutex>
#include <atomic>
#include <memory>

CAM_ULOG_DECLARE_MODULE_ID(MOD_UTILITY);

#define MY_LOGV(fmt, arg...) CAM_ULOGMV("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGD(fmt, arg...) CAM_ULOGMD("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGI(fmt, arg...) CAM_ULOGMI("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGW(fmt, arg...) CAM_ULOGMW("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGE(fmt, arg...) CAM_ULOGME("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGF(fmt, arg...) CAM_ULOGM_FATAL("[%s] " fmt, __FUNCTION__, ##arg)

#define MY_LOGD_IF(cond, ...)      \
  do {                             \
    if (cond) {                    \
      MY_LOGD(__VA_ARGS__);        \
    }                              \
  } while (0)

#define MY_LOGW_IF(cond, ...)      \
  do {                             \
    if (cond) {                    \
      MY_LOGW(__VA_ARGS__);        \
    }                              \
  } while (0)

using NSCam::Utils::SensorProvider;
static int32_t g_log_enable = NSCam::Utils::Properties::property_get_int32(
        "vendor.debug.camera.OrientationProvider.log", 0);

namespace NSCam {

class OrientationProviderImpl : public OrientationProvider {
 public:
  bool getOrientation(int32_t& ori);

 public:
  OrientationProviderImpl(const char* user, int32_t ori, int32_t facing);
  ~OrientationProviderImpl();

 private:
  int32_t mSensorOri;
  int32_t mSensorFacing;
  std::shared_ptr<SensorProvider> mSensorProvider;

  std::atomic<int32_t> mOri;
};

std::shared_ptr<OrientationProvider>
OrientationProvider::createInstance(const char* user,
        int32_t ori, int32_t facing) {
  return std::make_shared<OrientationProviderImpl>(user, ori, facing);
}

OrientationProviderImpl::OrientationProviderImpl(
        const char* user, int32_t ori, int32_t facing) {
  mSensorProvider = SensorProvider::createInstance(user);

  if (mSensorProvider == nullptr) {
    MY_LOGF("cannot create SensorProvider");
  }

  if (!mSensorProvider->enableSensor(Utils::SENSOR_TYPE_ACCELERATION, 60)) {
    MY_LOGF("cannot enable SensorProvider");
  }

  mOri = 0;
  mSensorOri = ori;
  mSensorFacing = facing;

  if (facing == MTK_LENS_FACING_BACK) {
    mSensorOri -= 90;
  } else if (facing == MTK_LENS_FACING_FRONT) {
    mSensorOri -= 270;
  } else {
    mSensorOri = 0;
  }
}

bool OrientationProviderImpl::getOrientation(int32_t& output) {
  // get the latest acceleration data
  NSCam::Utils::SensorData data;
  if (!mSensorProvider->getLatestSensorData(
       Utils::SENSOR_TYPE_ACCELERATION, data) || !data.timestamp) {
    output = mOri;
    MY_LOGW_IF(g_log_enable,
            "fail to getLatestSensorData, return latest:%d",
            output);
    return false;
  }

  // calculate orientation
  float X, Y, Z;
  float OneEightyOverPi = 57.29577957855f;
  float magnitude;

  X = -(data.acceleration[0]);
  Y = -(data.acceleration[1]);
  Z = -(data.acceleration[2]);
  magnitude = X * X + Y * Y;

  if (magnitude * 4 >= Z * Z) {
    float angle = atan2(-Y, X) * OneEightyOverPi;
    int32_t ori = 180 - round(angle);

    while (ori >= 360) {
      ori -= 360;
    }
    while (ori < 0) {
      ori += 360;
    }
    if (ori >= 45 && ori < 135) {
      ori = 90;
    } else if (ori >= 135 && ori < 225) {
      ori = 180;
    } else if (ori >= 225 && ori < 315) {
      ori = 270;
    } else {
      ori = 0;
    }

    // output is the raw orientation
    if (mSensorFacing == MTK_LENS_FACING_BACK) {
      output = ori + mSensorOri;
    } else if (mSensorFacing == MTK_LENS_FACING_FRONT) {
      output = (360 - ori) + mSensorOri;
    }

    while (output >= 360) {
      output -= 360;
    }
    while (output < 0) {
      output += 360;
    }

    // update the latest orienation
    mOri = output;

    MY_LOGD_IF(g_log_enable,
            "sensor facing/ori:%d/%d, new orientation:%d",
            mSensorFacing, mSensorOri, output);
  } else {
    output = mOri;
    MY_LOGW_IF(g_log_enable,
            "magnitude is not strong enough, return latest:%d",
            output);
    return false;
  }

  return true;
}

OrientationProviderImpl::~OrientationProviderImpl() {
  if (mSensorProvider) {
    mSensorProvider->disableSensor(Utils::SENSOR_TYPE_ACCELERATION);
  }
}

};  // namespace NSCam
