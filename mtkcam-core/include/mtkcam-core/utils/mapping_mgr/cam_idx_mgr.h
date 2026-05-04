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
#ifndef INCLUDE_MTKCAM_CORE_UTILS_MAPPING_MGR_CAM_IDX_MGR_H_
#define INCLUDE_MTKCAM_CORE_UTILS_MAPPING_MGR_CAM_IDX_MGR_H_

#include <mtkcam-interfaces/def/common.h>
#include <isp_tuning/ver1/isp_tuning_custom.h>
#include <isp_tuning_custom.h>
#include <camera_custom_nvram.h>
#include <cam_idx_mgr_impl.h>

#include <stdarg.h>
#include <vector>
#include <list>
#include <atomic>
#include <mutex>
#include <map>
#include <string>
#include <memory>

#include "isp_tuning/isp_tuning_cam_info.h"
#include "tuning_mapping/cam_idx_struct_ext.h"

#include "SQLiteModule/sqlitemod_CFunction.h"
#include "SQLiteModule/sqlitemod_Handle.h"

/*
extra include path needed to use isp_tuning_cam_info.h
LOCAL_C_INCLUDES += $(MTKCAM_PATH_CUSTOM_PLATFORM)/hal/inc/$(MTK_CAM_SW_VERSION)
LOCAL_C_INCLUDES += $(MTKCAM_PATH_CUSTOM_PLATFORM)/hal/inc/aaa
LOCAL_C_INCLUDES +=
$(MTKCAM_PATH_CUSTOM_PLATFORM)/hal/inc/aaa/$(MTK_CAM_SW_VERSION) LOCAL_C_INCLUDES
+= $(MTKCAM_PATH_CUSTOM_PLATFORM)/hal/inc/isp_tuning LOCAL_C_INCLUDES +=
$(MTKCAM_PATH_CUSTOM_PLATFORM)/hal/inc/isp_tuning/$(MTK_CAM_SW_VERSION)
*/
#include "isp_tuning/isp_tuning_sensor.h"

class IdxMgr {
 public:
  static IdxMgr* createInstance(MUINT32 eSensorDev);

  IdxMgr();
  virtual ~IdxMgr();

  virtual MUINT16 queryAllModuleIdxFromDB(MUINT32 eSensorDev,
                                          const CAM_IDX_QRY_COMB_ISP7& qry,
                                          AllModuleQueryResult& all_result);

  MVOID updateLatestMappingInfo(MUINT32 eSensorDev,
                                const CAM_IDX_QRY_COMB_ISP7& input);
  MVOID getLatestMappingInfo(MUINT32 eSensorDev,
                             CAM_IDX_QRY_COMB_ISP7& output);

  MVOID updateLatestMappingInfo(MUINT32 eSensorDev,
                                const CAM_IDX_QRY_COMB_WITH_SYSTEM_INFO& input);
  MVOID getLatestMappingInfo(MUINT32 eSensorDev,
                             CAM_IDX_QRY_COMB_WITH_SYSTEM_INFO& output);

  virtual std::string& getSensorDBfilePath(uint32_t sensorIdx);

  virtual MBOOL getSensorReleaseMemoryHint(uint32_t sensorIdx);

  virtual std::string& getSensorName(uint32_t sensorIdx);

  MVOID getScenarioInfo(MUINT32 eSensorDev,
                        MUINT16& scenarioNs);
  MVOID getEnv(MUINT32 eSensorDev,
               ALL_ISP_INTERVAL& all_interval);
  MVOID releaseSensorMappingDB(MUINT32 eSensorDev);
  MVOID updateMergeKeyInfo(MUINT32 eSensorDev,
                           CAM_IDX_QRY_COMB_ISP7& sQry);

 private:
  std::shared_ptr<IdxMgrImplBase> m_pIdxMgrImpBase[SENSOR_IDX_MAX];
  std::atomic<MBOOL> m_flag[SENSOR_IDX_MAX];
  std::string m_error_msg;
};

#endif  // INCLUDE_MTKCAM_CORE_UTILS_MAPPING_MGR_CAM_IDX_MGR_H_
