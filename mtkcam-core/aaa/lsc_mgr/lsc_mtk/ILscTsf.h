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
#ifndef AAA_LSC_MGR_LSC_MTK_ILSCTSF_H_
#define AAA_LSC_MGR_LSC_MTK_ILSCTSF_H_

#include <ILscTbl.h>
#include <public/aaa_hal_common.h>
#include <memory>
#include <string>
#include <vector>

#include <LscMgrCommonStruct.h>

#include "mtkcam-core/aaa/lsc_mgr/lsc_mtk/LscDataPool.h"

namespace NSIspTuning {
class ILscTsf {
 public:
  typedef enum {
    E_LSC_TSF_TYPE_0 = 0,
    E_LSC_TSF_TYPE_1,
    E_LSC_TSF_TYPE_2
  } E_LSC_TSF_TYPE_T;

  typedef struct {
    uint32_t u4FullW;
    uint32_t u4FullH;
    bool isOtpOnOff;
    uint32_t u4Rot;
    uint32_t mockMode;
    const int32_t eisMargin;
    const bool rgbwEn;
    const uint32_t bitDepth;
    LscDataPool* dataPool;
  } TSF_INIT_INFO_T;

  typedef struct {
    SENSOR_SCENARIO_ID_ENUM eSensorMode;
    ILscTbl* pBaseTbl;
    ILscTbl* pConfigTsfTbl;
    bool fgResetTsf;
    ILscTbl* pGoldenHWtbl;
    ILscTbl* pGUAlignTbl;
    ILscTbl* pFlashTbl;
    ILscTable::TransformCfg_T TransformCfg;
    SL2_CFG_T Sl2Cfg;
  } TSF_CONFIG_INFO_T;

  static ILscTsf* createInstance(uint32_t const sensorIdx,
                                 uint64_t const userId);
  virtual void destroyInstance() = 0;
  virtual bool init(const TSF_INIT_INFO_T& input) = 0;
  virtual bool uninit() = 0;
  virtual bool setOnOff(bool fgOnOff) = 0;
  virtual bool getOnOff() const = 0;
  virtual bool setConfig(const TSF_CONFIG_INFO_T& cfg) = 0;
  virtual bool update(const TSF_INPUT_INFO_T& rInputInf) = 0;
  virtual void updateTable(ILscTbl*& result, ILscTbl*& resultCap) = 0;
  virtual bool updateSl2(SL2_CFG_T& rSl2Cfg) const = 0;
  virtual uint32_t getTsfsGain() const = 0;
  virtual void getTsfo(uint8_t* pOutput) const = 0;
  virtual bool setDebugInfo(void* pDbgInfo) const = 0;
  virtual bool isInit() const = 0;
  virtual bool getTsfsConfig(uint32_t& u4StatW, uint32_t& u4StatH) const = 0;
  virtual void setIsMonoSensor(bool fgOnOff) = 0;
  virtual void setUpdateFrameRate(const bool isHighFrameRate) = 0;
  virtual void setFDInfo(bool fdEnable, void* pFaces) = 0;
  virtual void setFDInfoViaArea(uint32_t faceNum,
                                const int32_t (&faceRect)[15][4]) = 0;
  virtual void getTsfPrior2Gain(uint8_t* out_ptr) const = 0;

 protected:
  ILscTsf() {}
  virtual ~ILscTsf() {}
};
};      // namespace NSIspTuning
#endif  // AAA_LSC_MGR_LSC_MTK_ILSCTSF_H_
