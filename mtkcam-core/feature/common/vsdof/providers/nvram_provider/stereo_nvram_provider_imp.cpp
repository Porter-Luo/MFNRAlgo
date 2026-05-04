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
#define LOG_TAG "StereoNvRamProvider"

#include "internal/stereo_nvram_provider_imp.h"

#include <memory>
#include <vector>

#include "mtkcam-core/nvram/INvBufUtil.h"
#include "mtkcam-interfaces/feature/stereo/hal/stereo_common.h"
#include "mtkcam-interfaces/utils/debug/Properties.h"
#include "mtkcam-interfaces/utils/std/ULog.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_MULTICAM_PROVIDER);

#define MY_LOGI(fmt, arg...) CAM_ULOGMI("[%s]" fmt, __FUNCTION__, ##arg)
#define MY_LOGD(fmt, arg...) CAM_ULOGMD("[%s]" fmt, __FUNCTION__, ##arg)
#define MY_LOGE(fmt, arg...) \
  CAM_ULOGME("[%s] %s ERROR(%5d):" fmt, __FUNCTION__, __FILE__, __LINE__, ##arg)
#define MY_LOGD_IF(cond, arg...) \
  if (cond) {                    \
    MY_LOGD(arg);                \
  }

namespace StereoHAL {

std::mutex g_nvram_instanceLock;
std::weak_ptr<IStereoNvRamProvider> wp_nvram_instance;

std::shared_ptr<IStereoNvRamProvider> IStereoNvRamProvider::getInstance() {
  std::lock_guard<std::mutex> _l(g_nvram_instanceLock);
  auto ptr = wp_nvram_instance.lock();
  if (!ptr) {
    ptr.reset(new StereoNvRamProviderImp());
    wp_nvram_instance = ptr;
  }
  return ptr;
}

StereoNvRamProviderImp::StereoNvRamProviderImp()
  : LOG_ENABLED(GETPROP("vendor.STEREO.log", 0)),
    NVRAM_RESET_ENABLED(GETPROP("vendor.STEREO.reset_nvram", 0)) {
  MY_LOGI("ctor, this:%p", this);
}

StereoNvRamProviderImp::~StereoNvRamProviderImp() {
  __cacheMap.clear();
  MY_LOGI("dtor, this:%p", this);
}

bool StereoNvRamProviderImp::getLearnInfo(LearnInfoQueryParam& query) const {
  std::shared_lock _l(__cacheLock);
  auto search = __cacheMap.find(query._n3dInfo._source);  // source=main
  if (search != __cacheMap.end()) {
    const auto& container = search->second;
    const auto pCachedLearnInfo = &(container[__getCacheIndex(query._frameNo)]);
    __copy(&(pCachedLearnInfo->n3dInfo), &(query._n3dInfo));
  }
  MY_LOGD_IF(LOG_ENABLED, "LearnInfoQueryParam={%s}", query.toStr().c_str());
  return true;
}

bool StereoNvRamProviderImp::setLearnInfo(const FRAME_NUM_T frameNo,
                                          const N3D_INFO_TO_SAT& src) {
  std::unique_lock _l(__cacheLock);
  const SENSOR_ID_T key = src._source;  // source=main, target=auxi
  auto search = __cacheMap.find(key);
  if (search == __cacheMap.end()) {
    std::vector<__LEARN_INFO_INTERNAL> temp(CACHE_SIZE);
    __cacheMap.emplace(key, temp);
  }
  auto& container = __cacheMap[key];
  auto& cachedLearnInfo = container[__getCacheIndex(frameNo)];
  {
    cachedLearnInfo.frameNo = frameNo;
    N3D_INFO_TO_SAT& n3dInfo = cachedLearnInfo.n3dInfo;
    __copy(&src, &n3dInfo);
  }
  MY_LOGD_IF(LOG_ENABLED, "frameNo=%d N3D_INFO_TO_SAT={%s}",
             frameNo, cachedLearnInfo.n3dInfo.toStr().c_str());
  return true;
}

bool StereoNvRamProviderImp::_readNvRamBuffer(
    const CAMERA_DATA_TYPE_ENUM nvRamId,
    const int sensorDev,
    void*& pBuffer) const {
  bool ret = false;
  {
    std::unique_lock _l(__nvramLock);
    // get instance from INvBufUtil
    // getBufAndRead() will return 0 if read successfully
    auto pInstance = INvBufUtil::getInstance();
    if (pInstance == NULL ||
        pInstance->getBufAndRead(nvRamId, sensorDev, pBuffer) != 0) {
      MY_LOGE("Read NVRAM Failed, data(%p) pInstance(%p)", pBuffer, pInstance);
    } else {
      // check if needs to reset nvram
      if (NVRAM_RESET_ENABLED) {
        auto search = __isResetMap.find(sensorDev);
        if (search == __isResetMap.end()) {
          __isResetMap.emplace(sensorDev, true);
          (void)std::memset(pBuffer, 0, sizeof(NVRAM_CAMERA_GEOMETRY_STRUCT));
          MY_LOGD("Reset NVRAM of sensor %d", sensorDev);
        }
      }
      ret = true;
    }
  }
  return ret;
}

bool StereoNvRamProviderImp::_writeNvRamBuffer(
    const CAMERA_DATA_TYPE_ENUM nvRamId,
    const int sensorDev) const {
  bool ret = false;
  {
    std::unique_lock _l(__nvramLock);
    // get instance from INvBufUtil
    // write() will return 0 if write successfully
    auto pInstance = INvBufUtil::getInstance();
    if (pInstance == NULL ||
        pInstance->write(nvRamId, sensorDev) != 0) {
      MY_LOGE("Write NVRAM Failed, pInstance(%p)", pInstance);
    } else {
      ret = true;
    }
  }
  return ret;
}

void StereoNvRamProviderImp::__copy(const N3D_INFO_TO_SAT* const pSrc,
                                    N3D_INFO_TO_SAT* const pDst) const {
  auto _ret = std::memcpy(pDst, pSrc, sizeof(N3D_INFO_TO_SAT));
  return;
}

}  // namespace StereoHAL
