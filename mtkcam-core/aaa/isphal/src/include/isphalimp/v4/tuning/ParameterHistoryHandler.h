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
 * ACKNOWLEDGES
 * THAT IT IS RECEIVER'S SOLE RESPONSIBILITY TO OBTAIN FROM ANY THIRD PARTY ALL
 * PROPER LICENSES
 * CONTAINED IN MEDIATEK SOFTWARE. MEDIATEK SHALL ALSO NOT BE RESPONSIBLE FOR
 * ANY MEDIATEK
 * SOFTWARE RELEASES MADE TO RECEIVER'S SPECIFICATION OR TO CONFORM TO A
 * PARTICULAR
 * STANDARD OR OPEN FORUM. RECEIVER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S
 * ENTIRE AND
 * CUMULATIVE LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER
 * WILL BE,
 * AT MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT ISSUE,
 * OR REFUND ANY SOFTWARE LICENSE FEES OR SERVICE CHARGE PAID BY RECEIVER TO
 * MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 * The following software/firmware and/or related documentation ("MediaTek
 * Software")
 * have been modified by MediaTek Inc. All revisions are subject to any
 * receiver's
 * applicable license agreements with MediaTek Inc.
 */
#ifndef AAA_ISPHAL_SRC_INCLUDE_ISPHALIMP_V4_TUNING_PARAMETERHISTORYHANDLER_H_
#define AAA_ISPHAL_SRC_INCLUDE_ISPHALIMP_V4_TUNING_PARAMETERHISTORYHANDLER_H_

// mtk / isphal
#include <ITuningDataProvider.h>
#include <ispblocks/IspBlockControls.h>
#include <tuning/TuningDataProvider_def.h>

// mtkcam
#include <mtkcam-interfaces/utils/std/ULog.h>

// stl
#include <memory>  // std::shared_ptr
#include <string>
#include <vector>
#include <map>
#include <deque>
#include "BasicModule/auto/isp/isp_db_Type.h"
#include "isp_interpInfo_db.h"

#ifndef LOG_TAG
  #define LOG_TAG ""
#endif

namespace mtk {
namespace isphal {
namespace v1_0 {

class ParameterHistoryHandler {
 public:
  static std::shared_ptr<ParameterHistoryHandler> createInstance(
      size_t sensor_index,
      size_t sensor_dev_id,
      uint64_t user_id = 0);

  ParameterHistoryHandler(size_t sensor_index,
                     size_t sensor_dev_id,
                     uint64_t user_id);

  ~ParameterHistoryHandler();

  template <typename T>
  uint64_t getHistoryByMappingInfo(
      const NSIspTuning::CAM_IDX_QRY_COMB_ISP7& qry,
      EModuleDB_T module, T** history,
      IspPerframeControl::TRIPOD_OUTPUT_T& tripodOutput) {
    uint64_t key = -1;
    if (1 == sizeof(T)) {
      if (m_debugEnable) {
        CAM_ULOGD(NSCam::Utils::ULog::MOD_HALISP_REQUEST,
          "[ParaHistory][%s] module(%d), history(%p), sizeofT(%lu), "
          "the history of the module is empty", __FUNCTION__,
          module, *history, sizeof(T));
      }
    } else if (false == tripodOutput.storeMeta_flag) {
      if (m_debugEnable) {
        CAM_ULOGD(NSCam::Utils::ULog::MOD_HALISP_REQUEST,
          "[ParaHistory][%s] module(%d), history(%p), "
          "tripodOutput.storeMeta_flag(%d), is not store stage", __FUNCTION__,
          module, *history, tripodOutput.storeMeta_flag);
      }
    } else {
      key = getTemporalSmoothKey(qry);
      const bool found = findOrAllocHistoryByKey(key, module, history);
      if (!found) {
        tripodOutput.smooth_flag = false;
      }
      if (m_debugEnable) {
        CAM_ULOGD(NSCam::Utils::ULog::MOD_HALISP_REQUEST, "[ParaHistory][%s] "
          "key(%" PRIu64 "), module(%d), history(%p), sizeofT(%lu), found(%d), "
          "smooth_flag(%d)", __FUNCTION__, key, module, *history, sizeof(T),
          found, tripodOutput.smooth_flag);
      }
    }
    return key;
  }

 private:
  template <typename T>
  bool findOrAllocHistoryByKey(uint64_t key, EModuleDB_T module, T** history) {
    std::lock_guard<std::mutex> lock(mutex_lock);
    std::map<uint64_t, std::shared_ptr<void>>::iterator it;
    it = m_historyMapDeque[module].find(key);
    if (it != m_historyMapDeque[module].end()) {  // found
      *history = reinterpret_cast<T*>(m_historyMapDeque[module][key].get());
      if (m_debugEnable) {
        CAM_ULOGD(NSCam::Utils::ULog::MOD_HALISP_REQUEST, "[ParaHistory][%s] "
          "found history(%p), module(%d), map size(%lu)",
          __FUNCTION__, *history, module, m_historyMapDeque[module].size());
      }
    } else {
      m_historyMapDeque[module][key] = std::make_shared<T>();
      *history = reinterpret_cast<T*>(m_historyMapDeque[module][key].get());
      CAM_ULOGD(NSCam::Utils::ULog::MOD_HALISP_REQUEST,
        "[ParaHistory][%s] not found, create history(%p), module(%d), "
        "map size(%lu)",
        __FUNCTION__, *history, module, m_historyMapDeque[module].size());
      return false;
    }
    return true;
  }

 private:
  size_t m_sensorid;  // current sensor id (not sensor index)
  int32_t m_sensor_index;
  uint64_t m_user_id;
  int32_t m_debugEnable;
  std::deque<std::map<uint64_t, std::shared_ptr<void>>> m_historyMapDeque;
  std::mutex mutex_lock;

 private:
  void init();
  uint64_t getTemporalSmoothKey(const NSIspTuning::CAM_IDX_QRY_COMB_ISP7& qry);
};

};  // namespace v1_0
};  // namespace isphal
};  // namespace mtk

#endif  // AAA_ISPHAL_SRC_INCLUDE_ISPHALIMP_V4_TUNING_PARAMETERHISTORYHANDLER_H_
