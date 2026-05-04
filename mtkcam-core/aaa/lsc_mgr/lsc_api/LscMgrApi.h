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
#ifndef AAA_LSC_MGR_LSC_API_LSCMGRAPI_H_
#define AAA_LSC_MGR_LSC_API_LSCMGRAPI_H_

// C/C++ Headers
#include <cstdint>
#include <vector>
#include <memory>

// Other Headers
#include "ILscMgrApi.h"
#include "mtkcam-interfaces/hw/mem/cam_cal_drv.h"
#include "LscMgrCommon.h"
#include "lsc_mtk/ILscMgrAsst.h"
#include "LscMgrCommonStruct.h"

class LscMgrApi : public ILscMgrApi {
 public:
  explicit LscMgrApi(uint32_t sensorIdx);
  ~LscMgrApi() {}

  static ILscMgrApi* GetInstance(uint32_t sensorIdxd);
  bool Init(const lsc_init_info& initInfo) final;
  bool Start(const lsc_start_info& startInfo) final;
  bool Config(const lsc_config_info& configInfo) final;
  bool SetParam(const lsc_input_info& inputInfo) final;
  bool DoCalculation(const lsc_calc_info& calcInfo) final;
  bool GetResult(std::vector<uint8_t>* const output) final;
  bool getRaTable(const uint8_t* inputTbl,
                  std::vector<float>* const output,
                  ILscTable::TBL_TYPE_T eType,
                  const bool clip1 = true) final;
  bool Stop(const lsc_stop_info& stopInfo) final;
  bool Uninit(const lsc_uninit_info& uninitInfo) final;
  bool FastSwitchTransform(
      const lsc_fast_switch_transform_info& fastswitchtransforminfo,
      const lsc_output_info* lsc_info,
      std::vector<uint8_t>* const output) final;
  bool SyncSetting(const lsc_sync_info& info) final;

 protected:
  LscMgrCommon* m_pLscMgrApiImp;
  bool m_bLogEn;
  bool m_bLogEnAlg;
  static LSC_API_MODE m_lscApiMode;

  uint32_t m_u4SensorIdx = 0;
  uint32_t m_eFullSensorMode;
  uint32_t m_u4NumSensorModes;
  uint32_t m_rawFmtType;
  SensorCropInfo_T m_rSensorCropWin[SENSOR_SCENARIO_ID_MAX];
  ILscTable::TransformCfg_T m_rTransformCfg[SENSOR_SCENARIO_ID_MAX];
  NSCam::TuningUtils::NddData m_ndd_data = {};
  NSCam::TuningUtils::eCategory m_ndd_category =
                                NSCam::TuningUtils::eCategory::kSTREAMING;
  bool m_rgbwEn = false;
  std::unique_ptr<ILscMgrAsst> m_lsc_asst = nullptr;

  // LscMgrApiProcess
  bool preProcess(const lsc_init_info& initInfo,
                  PRE_PROCESS_OUT_T& preProcessOut);
  bool postProcess(const lsc_calc_info& calcInfo);
};

#endif  // AAA_LSC_MGR_LSC_API_LSCMGRAPI_H_
