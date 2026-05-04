/********************************************************************************************
 *     LEGAL DISCLAIMER
 *     Copyright [2020] <MediaTek>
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
#ifndef AAA_LSC_MGR_LSC_MTK_ILSCMGR_H_
#define AAA_LSC_MGR_LSC_MTK_ILSCMGR_H_

#include <lsc/ILscTable.h>

#include <Local.h>
#include <aaa_types.h>
#include <camera_custom_nvram.h>
#include <isp_tuning.h>
#include <public/aaa_hal_common.h>

#include <isp_tuning_cam_info.h>  // db mapping info
#include <mtkcam-interfaces/utils/ndd/INdd.h>

#include <camsys/mtk_cam_metabuf.h>

#include <mtkcam-core/aaa/lsc_mgr/include/LscMgrCommonStruct.h>
#include <mtkcam-core/aaa/lsc_mgr/lsc_util/SensorInfoUtil.h>
#include <mtkcam-core/aaa/lsc_mgr/lsc_mtk/ILscDataPool.h>
#include <mtkcam-interfaces/hw/mem/cam_cal_drv.h>

#include <string>
#include <vector>

/*******************************************************************************
 * Interface of LSC Manager
 *******************************************************************************/
class ILscMgr {
 public:
  static ILscMgr* createInstance(uint32_t const sensor_idx,
                                 uint64_t const user_id);
  static ILscMgr* getInstance(uint32_t const sensor_idx,
                              uint64_t const user_id);

  virtual bool destroyInstance() = 0;

  virtual bool init(const LSC_INIT_INFO_T& initInfo) = 0;
  virtual bool initWithLscTuningProvider() = 0;
  virtual bool config(const LSC_CONFIG_INFO_T& configInfo) = 0;
  virtual bool setParam(const LSC_PARAM_INFO_T& paramInfo) = 0;
  virtual bool uninit() = 0;
  virtual bool setSensorMode(SENSOR_SCENARIO_ID_ENUM eSensorMode) = 0;
  virtual void setOnOff(bool fgOnOff) = 0;
  virtual bool getOnOff() const = 0;
  virtual void setRatio(uint32_t rto) = 0;

  virtual bool getResult(std::vector<uint8_t>* const output) = 0;

  virtual bool update(const TSF_INPUT_INFO_T& rInputInfo) = 0;
  virtual void setTsfOnOff(bool fgOnOff) = 0;
  virtual bool getTsfOnOff() const = 0;
  virtual bool fastSwitchTransform(
      const LSC_FASTTRANSFORM_INFO_T& fastswitchtransforminfo,
      const void* lsc_info,
      std::vector<uint8_t>* const output) = 0;
  virtual bool updateTsfPlus(const void* pTsfso,
                             uint32_t* pInput,
                             uint32_t* pOutput) = 0;
  virtual bool oneShotLsc(const LSC_ONESHOT_INFO_T& oneShotInfo,
                          uint8_t* tsf_prior2_gain,
                          uint32_t* pOutput,
                          void* pShadingDbgInfo) = 0;
  virtual bool oneShotConfig(const LSC_CONFIG_INFO_T& configInfo) = 0;
  virtual ILscDataPool* getDataPool() = 0;

 protected:
  virtual ~ILscMgr() {}
};
#endif  // AAA_LSC_MGR_LSC_MTK_ILSCMGR_H_
