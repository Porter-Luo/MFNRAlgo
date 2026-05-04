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
#ifndef AAA_ISPHAL_SRC_INCLUDE_ISPHALIMP_V3_TUNING_TUNINGDBHANDLER_H_
#define AAA_ISPHAL_SRC_INCLUDE_ISPHALIMP_V3_TUNING_TUNINGDBHANDLER_H_

// mtk / isphal
#include <ispblocks/IspBlockControls.h>

// mtkcam
#include <mtkcam-core/utils/mapping_mgr/cam_idx_mgr.h>

// custom
#include <DBAccessor/auto/isp/isp_db_DBHandle.h>
#include <camera_custom_isp_nvram.h>
#include <ispif_fw_db.h>

// libcamera_ext
#include <BasicModule/debug/debug_CameraDebugType.h>

// stl
#include <memory>  // std::shared_ptr
#include <thread>  // std::thread
#include <type_traits>

#include <string>
#include <vector>
#include "BasicModule/auto/isp/isp_db_Type.h"
#include "isp_interpInfo_db.h"

namespace mtk {
namespace isphal {
namespace v1_0 {
/**
 * Tuning DB Handler is a class to provide the ISP tuning data.
 **/
class TuningDBHandler {
 public:
  static std::shared_ptr<mtk::isphal::v1_0::TuningDBHandler> createInstance(
      size_t sensor_index,
      size_t sensor_dev_id,
      uint64_t user_id = 0);

  TuningDBHandler(size_t sensor_index,
                  size_t sensor_dev_id,
                  uint64_t user_id);

  virtual ~TuningDBHandler();

 public:
  void releaseSensorTuningDB(size_t sensor_index, size_t sensor_dev_id);
  void setDNGisReleaseDBEnabled(bool isReleaseDBEnabled);
  void get_module_tuning(EModuleDB_T module,
                         int32_t& idxBase,
                         void** param,
                         int& param_size);

  static int reloadDBParam(void* object, const debug_PropValues_int* input);
  static int assignDBID(void* object, const debug_PropValues_int* values);
  int runCameraDebugSample();

 private:
  size_t m_sensor_dev_id;  // current sensor id (not sensor index)
  size_t m_sensor_index;
  uint64_t m_user_id;
  int32_t m_debugEnable;
  int32_t m_debugScenarioEnable;
  std::string path;
  bool DNGisReleaseDBEnabled;
  bool m_sensorReleaseMemory;

 private:
  void init();
};
};  // namespace v1_0
};  // namespace isphal
};  // namespace mtk
#endif  // AAA_ISPHAL_SRC_INCLUDE_ISPHALIMP_V3_TUNING_TUNINGDBHANDLER_H_
