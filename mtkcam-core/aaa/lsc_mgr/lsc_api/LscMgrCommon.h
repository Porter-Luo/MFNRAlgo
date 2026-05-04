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
#ifndef AAA_LSC_MGR_LSC_API_LSCMGRCOMMON_H_
#define AAA_LSC_MGR_LSC_API_LSCMGRCOMMON_H_

// Other Headers
#include <LscMgrApiStruct.h>
#include <mtkcam-interfaces/hw/mem/cam_cal_drv.h>

// C/C++ Headers
#include <cstdint>
#include <vector>

#include <LscMgrCommonStruct.h>

class LscMgrCommon {
 public:
  explicit LscMgrCommon(uint32_t /*sensorIdx*/) {}

  static LscMgrCommon* GetInstance(uint32_t /*sensorIdx*/) { return nullptr; }

  virtual bool initImp(const lsc_init_info& initInfo,
                       const PRE_PROCESS_OUT_T& preProcessOut);
  virtual bool configImp(const lsc_config_info& config);
  virtual bool setParamImp(const lsc_input_info& inputInfo);
  virtual bool calculateImp(const lsc_calc_info& calcInfo);
  virtual bool getResultImp(std::vector<uint8_t>* const output);
  virtual bool uninitImp();
  virtual bool fastSwitchTransformImp(
      const lsc_fast_switch_transform_info& /* fastswitchtransforminfo */,
      const lsc_output_info* /* lsc_info */,
      std::vector<uint8_t>* const /* output */) {
    return true;
  }
  virtual bool syncSettingImp(const lsc_sync_info& syncInfo __unused) {
    return true;
  }

 protected:
  virtual ~LscMgrCommon() {}
};

#endif  // AAA_LSC_MGR_LSC_API_LSCMGRCOMMON_H_
