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

#ifndef AAA_COMMON_FLASH_MGR_PLATFORM_FLASH_ALGO_ADAPTER_H_
#define AAA_COMMON_FLASH_MGR_PLATFORM_FLASH_ALGO_ADAPTER_H_

#include <FlashAlg.h>
#include <flash_awb_param.h>  // needed by FlashAlg.h
#include <flash_param.h>      // needed by FlashAlg.h
#include <flash_mgr.h>

#ifdef __cplusplus
extern "C" {
#endif
#include <flash_ae_interface_control.h>
#include <flash_awb_interface_control.h>
#include <flash_cal_interface_control.h>
#ifdef __cplusplus
}
#endif

#include <flash_db_general_type.h>
#include <flash_db_interface_control.h>

#include <dbg_flash_param.h>

/* flash algo adapter */
class FlashAlgoAdapter {
 public:
  explicit FlashAlgoAdapter(int sensor);
  ~FlashAlgoAdapter();

  /** init/uninit */
  void init(flash_util_ptr utilPtr, const char *db_Path);
  void unInit();

  static FlashAlgoAdapter* getInstance(int sensor);

  int setMappingInfo(flash_ParamMapKey *pInfo);
  int Estimate(FlashAlgExpPara* exp, FlashAlgFacePos* pFaceInfo, int* isLowRef,
               SlowSyncParaIn* pParaIn,
               SlowSyncParaOut* pParaOut);
  int setFlashType(int type);
  int Reset();
  int AddStaData10(FlashAlgStaData* pData,
                   FlashAlgExpPara* pExp,
                   int* pIsNeedNext,
                   FlashAlgExpPara* pExpNext,
                   int last);

  int CalFirstEquAEPara(FlashAlgExpPara* exp, FlashAlgExpPara* EquExp);
  int setFlashProfile(FlashAlgStrobeProfile* pr, FlashAlgDutyInfo *dutyInfo);
  int setCapturePLine(PLine* p, int isoAtGain1x);
  int setPreflashPLine(PLine* p, int isoAtGain1x);
  int convertMultipleExp(AIFlashParaIn* pAIFlashParaIn,
                         AIFlashParaOut* pAIFlashParaOut);

  int setEVCompEx(float ev_comp, float tar, float evLevel);

  int setDefaultPreferences();
  int setTuningPreferences(FLASH_TUNING_PARA* tuning_p, int lv);

  int setFlashInfo(FlashAlgInputInfoStruct* pFlashInfo);
  int setAAOHistogram(FlashAlgAAOHistogram* pAAOHistogram);
  int setIsAIFlashFlow(int isAIFlash);

  int Flash_Awb_Init(FLASH_AWB_INIT_T* FlashAwbInit);
  int Flash_Awb_Algo(int Exp, int Iso, uint32_t* FlashResultWeight);
  int DecideCalFlashComb(int CalNum,
                             int totalStep,
                             int totalStepLT,
                             ChooseResult* pChoose,
                             int dualFlashEnable);

  int InterpolateCalData(int CalNum,
                             int16_t* dutyI,
                             int16_t* dutyLtI,
                             CalData* pCalData,
                             int totalStep,
                             int totalStepLT,
                             AWB_GAIN_T* outWB,
                             int16_t* outYTab,
                             int dualFlashEnable);

  int setIsSaveSimBinFile(int isSaveBin);
  int setDebugDir(const char* DirName, const char* PrjName);
  int getDbgData(FLASH_DEBUG_INFO_T* pDebugInfo);
  int checkInputParaError(int* num, int* errBuf);
  int getFlashAEEngLevel(FlashAEEngLevel *engLevel,
                         FlashAEEngLevel *engLevelLt);
  int getFlashFlowTuning(int *bvTrigger);
  void getFlashCaliDB(FlashCaliDBDataType* pCaliDBDataType,
                      FlashCalibrationData* pClaibrationData);
  void setFlashCaliDB(FlashCaliDBDataType* pCaliDBDataType,
                      FlashCalibrationData* pClaibrationData,
                      const char *db_path);
  int getPlineAnchorTable(Flash_PlineAnchorTable *anchorTable);

 private:
  inline void setDebugTag(FLASH_DEBUG_INFO_T* a_rFlashInfo,
                          int32_t a_i4ID,
                          int32_t a_i4Value) {
    if (a_i4ID < 0)
      return;
    a_rFlashInfo->Tag[a_i4ID].u4FieldID =
        FLASHTAG(FLASH_DEBUG_FLASH_MODULE_ID, a_i4ID, 0);
    a_rFlashInfo->Tag[a_i4ID].u4FieldValue = a_i4Value;
  }

  int mSensorIdx;
  int mSensorAlgo;
  flash_util_ptr m_util_list;
};

#endif  // AAA_COMMON_FLASH_MGR_PLATFORM_FLASH_ALGO_ADAPTER_H_
