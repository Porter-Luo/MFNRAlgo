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
#ifndef AAA_LSC_MGR_LSC_API_LSCMGRMTK_H_
#define AAA_LSC_MGR_LSC_API_LSCMGRMTK_H_

// Other Headers
#include "LscMgrApi.h"

// C/C++ Headers
#include <cstdint>
#include <vector>

#include "mtkcam-core/aaa/lsc_mgr/lsc_mtk/ILscMgr.h"

class LscMgrMTK : public LscMgrCommon {
 public:
  explicit LscMgrMTK(uint32_t sensorIdx)
      : LscMgrCommon(sensorIdx),
        m_pLscMgr(nullptr),
        m_eSensorDev(0),
        m_sensorIdx(0),
        m_bLogEn(false) {}
  ~LscMgrMTK() {}
  static LscMgrCommon* GetInstance(uint32_t sensorIdx);

  bool initImp(const lsc_init_info& initInfo,
               const PRE_PROCESS_OUT_T& preProcessOut);
  bool configImp(const lsc_config_info& config);
  bool setParamImp(const lsc_input_info& inputInfo);
  bool calculateImp(const lsc_calc_info& calcInfo);
  bool getResultImp(std::vector<uint8_t>* const output);
  bool uninitImp();
  bool fastSwitchTransformImp(
      const lsc_fast_switch_transform_info& fastswitchtransforminfo,
      const lsc_output_info* lsc_info,
      std::vector<uint8_t>* const output);

 private:
  ILscMgr* m_pLscMgr;
  uint32_t m_eSensorDev;
  uint32_t m_sensorIdx;
  bool m_bLogEn;
};

#endif  // AAA_LSC_MGR_LSC_API_LSCMGRMTK_H_
