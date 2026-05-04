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
#ifndef AAA_LSC_MGR_INCLUDE_ILSCMGRAPI_H_
#define AAA_LSC_MGR_INCLUDE_ILSCMGRAPI_H_

// C/C++ Headers
#include <cstdint>
#include <vector>

// Other Headers
#include "mtkcam-core/aaa/lsc_mgr/include/LscMgrApiStruct.h"

class ILscMgrApi {
 public:
  static ILscMgrApi* GetInstance(uint32_t sensorIdx);
  virtual bool Init(const lsc_init_info& initInfo);
  virtual bool Start(const lsc_start_info& startInfo);
  virtual bool Config(const lsc_config_info& configInfo);
  virtual bool SetParam(const lsc_input_info& inputInfo);
  virtual bool DoCalculation(const lsc_calc_info& calcInfo);
  virtual bool GetResult(std::vector<uint8_t>* const output);
  virtual bool getRaTable(const uint8_t* inputTbl,
                          std::vector<float>* const output,
                          ILscTable::TBL_TYPE_T eType,
                          const bool clip1 = true);
  virtual bool Stop(const lsc_stop_info& stopInfo);
  virtual bool Uninit(const lsc_uninit_info& uninitInfo);
  virtual bool FastSwitchTransform(
      const lsc_fast_switch_transform_info& fastswitchtransforminfo,
      const lsc_output_info* lsc_info,
      std::vector<uint8_t>* const output);
  virtual bool SyncSetting(const lsc_sync_info& info);

 protected:
  virtual ~ILscMgrApi() {}
};

#endif  // AAA_LSC_MGR_INCLUDE_ILSCMGRAPI_H_
