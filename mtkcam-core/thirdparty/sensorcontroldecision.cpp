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

#define LOG_TAG "mtkcam-SensorControlDecision"
//
#include <mtkcam-interfaces/utils/debug/Properties.h>
#include <mtkcam-interfaces/utils/std/Log.h>
#include <mtkcam-interfaces/utils/std/ULog.h>
#include <mtkcam-interfaces/custom/policy/sensorcontrol/CustomerSensorControlDecision.h>
#include <mtkcam-core/thirdparty/customzone/sensorcontroldecision/CustomZoneSensorControlDecision.h>
#include <mtkcam-core/thirdparty/mtk/sensorcontroldecision/MtkSensorControlDecision.h>
//
#include <memory>

CAM_ULOG_DECLARE_MODULE_ID(MOD_SENSOR_CONTROL);
//
#define MY_LOGD(fmt, arg...) CAM_ULOGMD("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGI(fmt, arg...) CAM_ULOGMI("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGW(fmt, arg...) CAM_ULOGMW("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGE(fmt, arg...) CAM_ULOGME("[%s] " fmt, __FUNCTION__, ##arg)
//
#define MY_LOGD_IF(c, ...) do { if (c) { MY_LOGD(__VA_ARGS__); } } while (0)
#define MY_LOGI_IF(c, ...) do { if (c) { MY_LOGI(__VA_ARGS__); } } while (0)
#define MY_LOGW_IF(c, ...) do { if (c) { MY_LOGW(__VA_ARGS__); } } while (0)
#define MY_LOGE_IF(c, ...) do { if (c) { MY_LOGE(__VA_ARGS__); } } while (0)
//
#define CHECK_NOT_NULLPTR(_x_, _errmsg_)    \
  do {                                      \
    if (_x_ == nullptr) {                   \
      MY_LOGE("%s", _errmsg_);              \
    }                                       \
  } while (0);

#define CHECK_OK(_x_, _errmsg_)             \
  do {                                      \
    auto result = _x_;                      \
    if (result != 0) {                      \
      MY_LOGE("%s", _errmsg_);              \
      return result;                        \
    }                                       \
  } while (0);
//
namespace NSCam {
namespace sensorcontrol {
namespace decision {
/******************************************************************************
 *
 ******************************************************************************/
auto ISensorControlDecision::create(const CreationInfo& creationInfo)
    -> std::shared_ptr<ISensorControlDecision> {
  // If custom zone sensor control flow, MTK_HALCORE_PHYSICAL_MASTER_ID and
  // MTK_HALCORE_PHYSICAL_SENSOR_STATUS must be set in configure time.
  auto isCustomZoneCtrl = [&creationInfo]() -> bool {
    auto masterEntry = creationInfo.configureSetting->entryFor(
                        MTK_HALCORE_PHYSICAL_MASTER_ID);
    auto statusEntry = creationInfo.configureSetting->entryFor(
                        MTK_HALCORE_PHYSICAL_SENSOR_STATUS);
    return !masterEntry.isEmpty() && !statusEntry.isEmpty();
  };
  MY_LOGD("CustomZoneCtrl(%d)", isCustomZoneCtrl());

  std::shared_ptr<ISensorControlDecision> decision = nullptr;
  if (isCustomZoneCtrl()) {
    decision = CustomZoneSensorControlDecision::create(creationInfo);
    CHECK_NOT_NULLPTR(decision, "CustomZoneSensorControlDecision is null");

  } else {
    decision = CustomerSensorControlDecision::create(creationInfo);
    if (decision == nullptr) {
      decision = MtkSensorControlDecision::create(creationInfo);
      CHECK_NOT_NULLPTR(decision, "MtkSensorControlDecision is null");
    }
  }
  return decision;
}
};  // namespace decision
};  // namespace sensorcontrol
};  // namespace NSCam
