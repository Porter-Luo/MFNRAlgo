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
#define LOG_TAG "Stereo3AInfoProvider"

#include "aaa_info_provider/stereo_aaa_info_provider_imp.h"

#include <inttypes.h>

#include <memory>
#include <utility>
#include <algorithm>

#include "mtkcam-interfaces/aaahal/aaa_hal_ctrl/IHal3AAssist.h"
#include "mtkcam-interfaces/aaahal/aaa_hal_ctrl/IHal3ACommon.h"
#include "mtkcam-interfaces/hw/sensor/IHalSensor.h"
#include "mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h"
#include "mtkcam-interfaces/utils/LogicalCam/ILogicalCamInfoProvider.h"
#include "mtkcam-interfaces/utils/debug/Properties.h"
#include "mtkcam-interfaces/utils/std/ULog.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_MULTICAM_PROVIDER);

#define MY_LOGD(fmt, arg...) CAM_ULOGMD("[%s]" fmt, __func__, ##arg)
#define MY_LOGI(fmt, arg...) CAM_ULOGMI("[%s]" fmt, __func__, ##arg)
#define MY_LOGW(fmt, arg...) \
  CAM_ULOGMW("[%s] WRN(%5d):" fmt, __func__, __LINE__, ##arg)
#define MY_LOGE(fmt, arg...) \
  CAM_ULOGME("[%s] %s ERROR(%5d):" fmt, __func__, __FILE__, __LINE__, ##arg)

#define MY_LOGD_IF(cond, arg...) \
  if (cond) {                    \
    MY_LOGD(arg);                \
  }

namespace StereoHAL {

std::unordered_map<int32_t, StereoAFStaticInfo> __afStaticInfo;
std::mutex __instanceLock;
std::weak_ptr<IStereo3AInfoProvider> __pInstance;

std::shared_ptr<IStereo3AInfoProvider> IStereo3AInfoProvider::getInstance() {
  std::unique_lock<std::mutex> lock(__instanceLock);
  auto ptr = __pInstance.lock();
  if (!ptr) {
    ptr.reset(new Stereo3AInfoProvider());
    __pInstance = ptr;
  }
  return ptr;
}

Stereo3AInfoProvider::Stereo3AInfoProvider()
    : LOG_ENABLED(GETPROP("vendor.STEREO.log", 0)) {
  // Construct map and queue vector by number of sensors
  auto pCamProvider = NSCam::ILogicalCamInfoProvider::getInstance();
  if (pCamProvider) {
    DEVICE_COUNT = pCamProvider->queryNumberOfDevices();
    __afInfoList.resize(DEVICE_COUNT);
    for (auto &infoList : __afInfoList) {
      infoList.resize(QUEUE_SIZE);
    }
  } else {
    MY_LOGE("Cannot get sneosr list");
  }
  MY_LOGI("ctor, this:%p cache size: %zu", this, sizeof(__afInfoList));
}

Stereo3AInfoProvider::~Stereo3AInfoProvider() {
  MY_LOGI("dtor, this:%p", this);
}

bool Stereo3AInfoProvider::setMetadata(int sensorId,
                                       FRAME_NUM_T frameNumber,
                                       NSCam::IMetadata *meta) {
  if (nullptr == meta || sensorId < 0 || sensorId >= DEVICE_COUNT) {
    MY_LOGE("Invalid param: sensor ID %d, meta %p", sensorId, meta);
    return false;
  }

  std::unique_lock<std::mutex> lock(__instanceLock);

  auto &storedAFInfo = __afInfoList[sensorId][__getQueueIndex(frameNumber)];
  storedAFInfo.frameNumber = frameNumber;
  AF_INFO_TO_VSDOF &afInfo = storedAFInfo.afInfo;

  // 1. Extract AF info from metadata
  NSCam::IMetadata::Memory afOutput;

  if (NSCam::IMetadata::getEntry<NSCam::IMetadata::Memory>(
          meta, MTK_3A_AF_PERFRAME_RESULT, afOutput)) {
    const mtk::hal3a::mtk_hal3a_af_info *pAFOutput =
        reinterpret_cast<const mtk::hal3a::mtk_hal3a_af_info *>(
            afOutput.array());
    if (!pAFOutput) {
      MY_LOGE("Cannot cast pointer");
      return false;
    }
    afInfo.dac_min      = pAFOutput->ref_dac_min;
    afInfo.dac_max      = pAFOutput->ref_dac_max;
    afInfo.cur_dac      = pAFOutput->ref_cur_dac;
    afInfo.posture_dac  = pAFOutput->ref_posture_dac;
    afInfo.is_af_stable = pAFOutput->ref_is_af_stable;
    afInfo.roi_left     = pAFOutput->ref_roi_left;
    afInfo.roi_top      = pAFOutput->ref_roi_top;
    afInfo.roi_right    = pAFOutput->ref_roi_right;
    afInfo.roi_bottom   = pAFOutput->ref_roi_bottom;
    afInfo.roi_type     = pAFOutput->ref_roi_type;
  } else {
    MY_LOGW("Cannot get MTK_3A_AF_PERFRAME_RESULT");
  }

  if (NSCam::IMetadata::getEntry<NSCam::IMetadata::Memory>(
          meta, MTK_3A_PD_PERFRAME_RESULT, afOutput)) {
    const mtk::hal3a::mtk_hal3a_pd_info *pPDOutput =
        reinterpret_cast<const mtk::hal3a::mtk_hal3a_pd_info *>(
            afOutput.array());
    if (!pPDOutput) {
      MY_LOGE("Cannot cast pointer");
      return false;
    }

    afInfo.pdCoverage.w = (pPDOutput->active_x1 - pPDOutput->active_x0 + 1);
    afInfo.pdCoverage.h = (pPDOutput->active_y1 - pPDOutput->active_y0 + 1);
    afInfo.pdGridNum.w = pPDOutput->map_width;
    afInfo.pdGridNum.h = pPDOutput->map_height;
    auto _p = std::memcpy(afInfo.pdLable, pPDOutput->map, afInfo.pdLableSize);
  } else {
    MY_LOGW("Cannot get MTK_3A_AF_PERFRAME_RESULT");
  }

  MY_LOGI("Sensor %d, frameNumber %d, stable %d, dac: min %d cur %d max %d "
          "posture %d, roi (%d, %d) (%d, %d) type %d, PD Coverage %dx%d, PD "
          "GridNum %dx%d, PD Label %p, PD Label Size %zu",
            sensorId, frameNumber, afInfo.is_af_stable, afInfo.dac_min,
            afInfo.cur_dac, afInfo.dac_max, afInfo.posture_dac,
            afInfo.roi_left, afInfo.roi_top, afInfo.roi_right,
            afInfo.roi_bottom, afInfo.roi_type, afInfo.pdCoverage.w,
            afInfo.pdCoverage.h, afInfo.pdGridNum.w, afInfo.pdGridNum.h,
            afInfo.pdLable, afInfo.pdLableSize);

  return true;
}

void Stereo3AInfoProvider::initAFStaticInfo(int sensorId,
                                            const StereoAFStaticInfo &afInfo) {
  if (sensorId < 0 ||
      sensorId >= DEVICE_COUNT) {
    MY_LOGE("Invalid sensor ID: %d", sensorId);
    return;
  }

  auto it = __afStaticInfo.find(sensorId);
  if (it != __afStaticInfo.end()) {
    return;
  }

  if (afInfo.is_af) {
    MY_LOGD("SensorID %d: AF, Distance: %d-%d mm, DAC: %d-%d(inf-mcr)",
            sensorId, afInfo.af_dist_mcr, afInfo.af_dist_inf, afInfo.af_dac_min,
            afInfo.af_dac_max);
  } else {
    MY_LOGD("SensorID %d: FF", sensorId);
  }
  __afStaticInfo.emplace(sensorId, afInfo);
}

const StereoAFStaticInfo* Stereo3AInfoProvider::getAFStaticInfo(
      int sensorId) const {
  if (sensorId < 0 ||
      sensorId >= DEVICE_COUNT) {
    MY_LOGE("Invalid sensor ID: %d", sensorId);
    return nullptr;
  }

  auto it = __afStaticInfo.find(sensorId);
  if (it == __afStaticInfo.end()) {
    // MY_LOGI("Need to call initAFStaticInfo first");
    return nullptr;
  }

  return &(it->second);
}

const AF_INFO_TO_VSDOF* Stereo3AInfoProvider::getAFInfo(
      AFInfoQueryParam param) const {
  if (param.sensorId < 0 ||
      param.sensorId >= DEVICE_COUNT) {
    return nullptr;
  }

  auto pStoredAFInfo =
      &(__afInfoList[param.sensorId][__getQueueIndex(param.frameNumber)]);

  if (pStoredAFInfo->frameNumber != param.frameNumber) {
    MY_LOGW("Cannot find frame %d for sensor %d", param.frameNumber,
            param.sensorId);
    return nullptr;
  }

  return &(pStoredAFInfo->afInfo);
}

void Stereo3AInfoProvider::reset() {
  MY_LOGI("this:%p", this);
}

}  // end namespace StereoHAL
