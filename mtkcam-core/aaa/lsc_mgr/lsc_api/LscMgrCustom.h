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
#ifndef AAA_LSC_MGR_LSC_API_LSCMGRCUSTOM_H_
#define AAA_LSC_MGR_LSC_API_LSCMGRCUSTOM_H_

// C/C++ Headers
#include <cstdint>
#include <string>
#include <vector>
#include <memory>

// Other Headers
#include "ShadingTblTransform.h"
#include "mtkcam-interfaces/hw/mem/cam_cal_drv.h"
#include "ILscTbl.h"
#include "mtkcam-core/aaa/lsc_mgr/lsc_util/SampleGainTable.h"
#include "lsc_mtk/ILscMgrAsst.h"
#include "LscMgrCommon.h"

class LscMgrCustom : public LscMgrCommon {
 public:
  explicit LscMgrCustom(uint32_t sensorIdx)
      : LscMgrCommon(sensorIdx),
        m_dumpDataCount(0),
        m_dumpTableCount(0),
        m_sensorIdx(sensorIdx),
        m_sensorMode(0),
        m_u4FrmId(0),
        m_width(4000),
        m_height(3000),
        m_gridX(SAMPLE_GRID_X),
        m_gridY(SAMPLE_GRID_Y),
        m_customGain1x(SAMPLE_GAIN_1X),
        m_u4NumSensorModes(0),
        m_rSensorCropWin{},
        m_resultGainTable(),
        m_resultCoefTable(),
        m_transformWorkingBuffer(),
        m_transformWorkingBufferIsInit(false),
        m_sl2Param(),
        m_CurTblForHW(),
        m_tsfsoStatR1(),
        m_Tsf3AInfo{} { m_tsfsoStatR1.resize(TSFSO_R1_SIZE);
                        m_tsfsoStatR2.resize(TSFSO_R2_SIZE); }
  ~LscMgrCustom() {}
  static LscMgrCommon* GetInstance(uint32_t sensorIdx);

  bool initImp(const lsc_init_info& initInfo,
               const PRE_PROCESS_OUT_T& preProcessOut);
  bool configImp(const lsc_config_info& config);
  bool setParamImp(const lsc_input_info& inputInfo);
  bool calculateImp(const lsc_calc_info& calcInfo);
  bool getResultImp(std::vector<uint8_t>* const output);
  bool uninitImp();
  bool syncSettingImp(const lsc_sync_info& syncInfo) override;

 private:
  // Custom Util
  void setDebugInfo(SHADING_DEBUG_INFO_T& rShadingDbgInfo);
  bool dumpData(const std::vector<uint8_t>& data,
                const std::string& postfix);
  void setAndDumpTable(const std::string& postfix);

  uint32_t m_dumpDataCount;
  uint32_t m_dumpTableCount;
  uint32_t m_sensorIdx;
  uint32_t m_sensorMode;
  uint32_t m_u4FrmId;
  uint32_t m_width;
  uint32_t m_height;
  uint32_t m_gridX;
  uint32_t m_gridY;
  uint32_t m_customGain1x;
  uint32_t m_u4NumSensorModes;
  SensorCropInfo_T m_rSensorCropWin[SENSOR_SCENARIO_ID_MAX];
  std::vector<unsigned int> m_resultGainTable;
  std::vector<uint8_t> m_resultCoefTable;
  std::unique_ptr<int[]> m_transformWorkingBuffer;
  bool m_transformWorkingBufferIsInit;
  SL2_CFG_T m_sl2Param;
  ILscTbl m_CurTblForHW;
  std::vector<uint8_t> m_tsfsoStatR1;
  std::vector<uint8_t> m_tsfsoStatR2;
  TSF_3A_INFO m_Tsf3AInfo;
  std::unique_ptr<ILscMgrAsst> m_lsc_asst = nullptr;
};

#endif  // AAA_LSC_MGR_LSC_API_LSCMGRCUSTOM_H_
