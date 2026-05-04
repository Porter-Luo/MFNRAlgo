/********************************************************************************************
 *     Copyright [2020] <MediaTek>
 *     LEGAL DISCLAIMER
 *
 *     (Header of MediaTek Software/Firmware Release or Documentation)
 *
 *     BY OPENING OR USING THIS FILE, BUYER HEREBY UNEQUIVOCALLY ACKNOWLEDGES
 AND AGREES
 *     THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK SOFTWARE")
 RECEIVED
 *     FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO BUYER ON AN
 "AS-IS" BASIS
 *     ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL WARRANTIES, EXPRESS OR
 IMPLIED,
 *     INCLUDING BUT NOT LIMITED TO THE IMPLIED WARRANTIES OF MERCHANTABILITY,
 FITNESS FOR
 *     A PARTICULAR PURPOSE OR NONINFRINGEMENT. NEITHER DOES MEDIATEK PROVIDE
 ANY WARRANTY
 *     WHATSOEVER WITH RESPECT TO THE SOFTWARE OF ANY THIRD PARTY WHICH MAY BE
 USED BY,
 *     INCORPORATED IN, OR SUPPLIED WITH THE MEDIATEK SOFTWARE, AND BUYER AGREES
 TO LOOK
 *     ONLY TO SUCH THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO.
 MEDIATEK SHALL ALSO
 *     NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE RELEASES MADE TO BUYER'S
 SPECIFICATION
 *     OR TO CONFORM TO A PARTICULAR STANDARD OR OPEN FORUM.
 *
 *     BUYER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND CUMULATIVE
 LIABILITY WITH
 *     RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER WILL BE, AT
 MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT ISSUE, OR
 REFUND ANY SOFTWARE LICENSE
 *     FEES OR SERVICE CHARGE PAID BY BUYER TO MEDIATEK FOR SUCH MEDIATEK
 SOFTWARE AT ISSUE.
 *
 *     THE TRANSACTION CONTEMPLATED HEREUNDER SHALL BE CONSTRUED IN ACCORDANCE
 WITH THE LAWS
 *     OF THE STATE OF CALIFORNIA, USA, EXCLUDING ITS CONFLICT OF LAWS
 PRINCIPLES.
 ************************************************************************************************/
#ifndef AAA_LSC_MGR_INCLUDE_LSCMGRAPISTRUCT_H_
#define AAA_LSC_MGR_INCLUDE_LSCMGRAPISTRUCT_H_

// C/C++ Headers
#include <cstdint>
#include <string>
#include <vector>
#include <memory>

// Other Headers
#include "camsys/mtk_cam_metabuf.h"
#include "common/include/aaa_mgr_public_if.h"
#include "./isp_tuning_cam_info.h"  // db mapping info
#include "mgr_3a_adapter/MgrOutputCtrl.h"
#include "mtkcam-interfaces/hw/mem/cam_cal_drv.h"



#include "mtkcam-core/aaa/lsc_mgr/include/LscMgrCommonStruct.h"
#include "LscMgrDepStruct.h"

enum LSC_API_MODE {
  E_TEST_MODE = 0,
  E_LSC_API_MTK_MODE = 1,
  E_LSC_API_CUSTOM_MODE = 2,
};

struct lsc_static_info {};
struct lsc_init_info {
  MUINT32 eSensorDev;
  MINT32 i4SensorIdx;
  NSCam::SensorStaticInfo sensorStaticInfo;
  std::array<SensorCropWinInfo, SENSOR_SCENARIO_ID_MAX> sensorCropInfo;
  CAM_CAL_LSC_DATA_STRUCT calData;
  uint32_t mockMode;
};

typedef struct {
  GET_SENSOR_RESOLUTION_OUTPUT_T& sensorResolution;
  ILscTable::TransformCfg_T (&transformCfg)[SENSOR_SCENARIO_ID_MAX];
  std::unique_ptr<CAM_CAL_LSC_DATA_STRUCT> CalData_16_9 = nullptr;
} PRE_PROCESS_OUT_T;

struct lsc_start_info {};

struct lsc_config_info {
  // setSensorMode
  SENSOR_SCENARIO_ID_ENUM eSensorMode;
  unsigned int u4Width;
  unsigned int u4Height;
  // DB Mapping Key
  NSIspTuning::CAM_IDX_QRY_COMB_ISP7 mapping_info;
  bool ishighFrameRate;
  bool isAovEnable;
  int32_t eisMargin;
  bool isRgbwEn;
};

struct lsc_input_info {
  // setOnOff
  bool fgLscOnOff;

  uint64_t request_id;
  bool fgSeamlessCap;

  std::array<int32_t, 3> gyroValue;
  SENSOR_SCENARIO_ID_ENUM seamlessSensorMode;
  bool fglockLsc;
  bool fgfdEnable;
  void* pFaces;
  int32_t orientation;
};

struct lsc_calc_info {
  // setRatio
  uint32_t rto;
  // updateTsf
  TSF_INPUT_INFO_T rInputInfo;
};

struct lsc_output_info {
  mtk_cam_uapi_tsf_param tsf_stat_config;
  mtk_cam_uapi_lsc_param_prot lsc_param;
  mtk_cam_uapi_slk_param_prot slk_param;
  mtk_cam_uapi_regmap_raw_tsfs tsfs_r1;

  mtk_cam_uapi_lsc_param_prot lsc_param_w;
  mtk_cam_uapi_slk_param_prot slk_param_w;
  lsc_isp_info_t lsc_isp_info;
  bool fgLscOnOff;
  bool fgTsfOnOff;

  SHADING_DEBUG_INFO_T exif_debug_info;

  ILscTable::Config curCfgData;
  ILscTable::RsvdData curRsvData;

  bool isHqc;
  mtk_cam_uapi_lsc_param_prot lsc_param_cap;
  void* lsc_output_info_custom = nullptr;
};

struct lsc_stop_info {};

struct lsc_uninit_info {};

struct lsc_fast_switch_transform_info {
  SENSOR_SCENARIO_ID_ENUM eCurSensorMode;
};

struct lsc_sync_info {
  uint32_t previous_master_idx = 0;
};

struct lsc_output_ctrl : public MgrOutputCtrl<lsc_output_info,
                                              AAA_OUTPUT_CTRL_SIZE> {
  virtual std::string GetModuleName() const { return "LSC"; }
};

#endif  // AAA_LSC_MGR_INCLUDE_LSCMGRAPISTRUCT_H_
