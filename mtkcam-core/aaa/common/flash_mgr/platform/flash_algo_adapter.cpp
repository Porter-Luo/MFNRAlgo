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

#define LOG_TAG "FlashAlgoAdapter"
#define LOG_TAG_ALGO "FlashAlgo"

/* flash headers */
#include <flash_utils.h>
#include <flash_tuning_custom.h>
#include <flash_ae_general_type.h>
#include <platform/flash_algo_adapter.h>
#include <flash_awb_general_type.h>
#include <flash_cal_general_type.h>
#include <platform/flash_custom_adapter.h>
#include <flash_db_general_type.h>
#include <flash_db_interface_control.h>

#include "BasicModule/db_Type.h"
#include "SQLiteModule/sqlitemod_Function.h"

#ifdef __cplusplus
extern "C" {
#endif
#include <flash_ae_interface_control.h>
#include <flash_awb_interface_control.h>
#include <flash_cal_interface_control.h>
#ifdef __cplusplus
}
#endif

#include <array>
#include <memory>

static flash_util_ptr gFlashUtilPtr;

static int flashAlgoLog(const char* format, ...) {
  int err = 0;
  char buffer[2048];

  va_list args;
  va_start(args, format);
  size_t len = vsnprintf(buffer, sizeof(buffer), format, args);
  // logI("[ALG]%.*s", static_cast<int>(len), buffer);
  gFlashUtilPtr.LogOut(1, LOG_TAG_ALGO, buffer);
  va_end(args);

  return err;
}

FlashAlgoAdapter::FlashAlgoAdapter(int sensorIdx)
    : mSensorIdx(sensorIdx) {
  mSensorAlgo = sensorIdx;
  // setDebug();

  setFlashLog(flashAlgoLog);
  // setFlashPropGet(__system_property_get);
  memset(&m_util_list, 0, sizeof(flash_util_ptr));
}

FlashAlgoAdapter::~FlashAlgoAdapter() {}

void FlashAlgoAdapter::init(flash_util_ptr utilPtr,
                            const char *db_Path) {
  FlashAEGroup groupIn;
  FlashAEGroup groupOut;
  FlashDBGroup dbGroupIn;
  FlashDBGroup dbGroupOut;
  FlashAEUnit unitIn;
  int isDBFlow = 1;

  m_util_list = utilPtr;
  gFlashUtilPtr = utilPtr;

  logD("%s+", __func__);

  flashAEAlgoCtrl(MTK_FLASH_AE_INIT, &groupIn, &groupOut, mSensorAlgo);

  FlashDBType DBType = FLASH_DB_TYPE_FLASH;
  FlashDBInput_ConstCharPtr map_db_path;
  FlashDBInput_ConstCharPtr param_db_path;
  FlashDBUnit dbunitIn[3];
  FlashDBUnit dbunitOut;
  dbunitIn[0].data = &DBType;
  dbunitIn[0].size = sizeof(FlashDBType);

  map_db_path.input = sqlitemod::getDBPathFromInstall(db_Path);
  dbunitIn[1].data = &map_db_path;
  dbunitIn[1].size = sizeof(FlashDBInput_ConstCharPtr);

  param_db_path.input = sqlitemod::getDBPathFromInstall
                        <db_kIdx_flash>(db_Path);
  dbunitIn[2].data = &param_db_path;
  dbunitIn[2].size = sizeof(FlashDBInput_ConstCharPtr);

  dbGroupIn.number = 3;
  dbGroupIn.units = dbunitIn;

  flashDBCtrl(MTK_FLASH_DB_INIT, &dbGroupIn, &dbGroupOut, mSensorAlgo);

  DBType = FLASH_DB_TYPE_FLASHCALI;
  dbunitIn[0].data = &DBType;
  dbunitIn[0].size = sizeof(FlashDBType);

  dbunitIn[1].data = &map_db_path;
  dbunitIn[1].size = sizeof(FlashDBInput_ConstCharPtr);

  param_db_path.input = sqlitemod::getDBPathFromInstall
                        <db_kIdx_flashcali>(db_Path);
  dbunitIn[2].data = &param_db_path;
  dbunitIn[2].size = sizeof(FlashDBInput_ConstCharPtr);

  dbGroupIn.number = 3;
  dbGroupIn.units = dbunitIn;

  flashDBCtrl(MTK_FLASH_DB_INIT, &dbGroupIn, &dbGroupOut, mSensorAlgo);

  unitIn.type = FLASH_AE_INPUT_IS_DB_FLOW;
  unitIn.data = &isDBFlow;
  unitIn.size = sizeof(FlashAEInput_Int);

  groupIn.number = 1;
  groupIn.units = &unitIn;

  flashAEAlgoCtrl(MTK_FLASH_AE_SET_IS_FLASH_DB_FLOW,
                  &groupIn, &groupOut, mSensorAlgo);

  unitIn.type = FLASH_AWB_INPUT_IS_DB_FLOW;
  unitIn.data = &isDBFlow;
  unitIn.size = sizeof(FlashAWBInput_Int);

  groupIn.number = 1;
  groupIn.units = &unitIn;

  flashAWBAlgoCtrl(mSensorAlgo, MTK_FLASH_AWB_SET_IS_FLASH_DB_FLOW,
                   &groupIn, &groupOut);

  unitIn.type = FLASH_CAL_INPUT_IS_DB_FLOW;
  unitIn.data = &isDBFlow;
  unitIn.size = sizeof(FlashCalInput_Int);

  groupIn.number = 1;
  groupIn.units = &unitIn;

  flashCalAlgoCtrl(mSensorAlgo, MTK_FLASH_CAL_SET_IS_FLASH_DB_FLOW,
                   &groupIn, &groupOut);
}

void FlashAlgoAdapter::unInit() {
  FlashAEGroup groupIn;
  FlashAEGroup groupOut;

  logD("%s+", __func__);

  flashAEAlgoCtrl(MTK_FLASH_AE_UNINIT, &groupIn, &groupOut, mSensorAlgo);
}

#define MY_INST INST_T<FlashAlgoAdapter>
static std::array<MY_INST, FLASH_SENSOR_IDX_MAX> gMultiton;

FlashAlgoAdapter* FlashAlgoAdapter::getInstance(int sensorIdx) {
  if (sensorIdx >= FLASH_SENSOR_IDX_MAX || sensorIdx < 0) {
    // logE("[%s] Unsupport sensor Index: %d -> %d\n", __FUNCTION__,
    //            sensorIdx, FLASH_SENSOR_IDX_MAX - 1);
    sensorIdx = FLASH_SENSOR_IDX_MAX - 1;
  }

  MY_INST& rSingleton = gMultiton[sensorIdx];
  std::call_once(rSingleton.onceFlag, [&] {
    rSingleton.instance = std::make_unique<FlashAlgoAdapter>(sensorIdx);
  });

  return rSingleton.instance.get();
}

int FlashAlgoAdapter::setMappingInfo(flash_ParamMapKey *pInfo) {
  FlashDBGroup groupIn;
  FlashDBGroup groupOut;
  FlashDBUnit unitIn[2];

  FlashDBInput_FlashParamMapKey ParamMapKey;
  FlashDBInput_FlashCaliParamMapKey FlashCaliParamMapKey;
  flash_ParamMapKey pParamMapKey = {0};
  flashcali_ParamMapKey pFlashCaliParamMapKey = {0};
  {
    const int32_t kIDOffset = 1;  // If ID starts from 0, ID offset equal to 1.
    const int32_t kIDDefault = 0;  // If ID starts from 0, ID default is 0.

    // Modify kIDDefault to a real value.
    pParamMapKey.db_ProjectIDFlash      = pInfo->db_ProjectIDFlash;
    pParamMapKey.db_SensorIDFlash       = pInfo->db_SensorIDFlash;
    pFlashCaliParamMapKey.db_ProjectIDFlashCali      = pInfo->db_ProjectIDFlash;
    pFlashCaliParamMapKey.db_SensorIDFlashCali       = pInfo->db_SensorIDFlash;
  }
  // ID starts from 1
  {
    const int32_t kIDOffset = 0;  // If ID starts from 1, ID offset equal to 0.
    const int32_t kIDDefault = 1;  // If ID starts from 1, ID default is 1.

    // Modify kIDDefault to a real value.
    pParamMapKey.db_CustomIDFlash    = pInfo->db_CustomIDFlash;
    pParamMapKey.db_ActionIDFlash    = pInfo->db_ActionIDFlash;
    pParamMapKey.db_SensorModeIDFlash   = pInfo->db_SensorModeIDFlash;
    pParamMapKey.db_AppIDFlash          = pInfo->db_AppIDFlash;
    pParamMapKey.db_CameraModuleIDFlash = pInfo->db_CameraModuleIDFlash;
    pFlashCaliParamMapKey.db_CustomIDFlashCali    = pInfo->db_CustomIDFlash;
    pFlashCaliParamMapKey.db_ActionIDFlashCali    = pInfo->db_ActionIDFlash;
    pFlashCaliParamMapKey.db_SensorModeIDFlashCali
                                    = pInfo->db_SensorModeIDFlash;
    pFlashCaliParamMapKey.db_AppIDFlashCali          = pInfo->db_AppIDFlash;
    pFlashCaliParamMapKey.db_CameraModuleIDFlash =
      pInfo->db_CameraModuleIDFlash;
  }
  ParamMapKey.input = &pParamMapKey;
  FlashDBType DBType = FLASH_DB_TYPE_FLASH;

  unitIn[0].data = &DBType;
  unitIn[0].size = sizeof(FlashDBType);

  unitIn[1].data = &ParamMapKey;
  unitIn[1].size = sizeof(flash_ParamMapKey);

  groupIn.number = 2;
  groupIn.units = unitIn;
  flashDBCtrl(MTK_FLASH_DB_SET_MAPPING_INFO, &groupIn, &groupOut, mSensorAlgo);

  FlashCaliParamMapKey.input = &pFlashCaliParamMapKey;
  DBType = FLASH_DB_TYPE_FLASHCALI;

  unitIn[0].data = &DBType;
  unitIn[0].size = sizeof(FlashDBType);

  unitIn[1].data = &ParamMapKey;
  unitIn[1].size = sizeof(flash_ParamMapKey);

  groupIn.number = 2;
  groupIn.units = unitIn;
  flashDBCtrl(MTK_FLASH_DB_SET_MAPPING_INFO, &groupIn, &groupOut, mSensorAlgo);

  return 0;
}

int FlashAlgoAdapter::Estimate(FlashAlgExpPara* exp,
                               FlashAlgFacePos* pFaceInfo,
                               int* isLowRef,
                               SlowSyncParaIn* pParaIn,
                               SlowSyncParaOut* pParaOut) {
  FlashAEGroup groupIn;
  FlashAEGroup groupOut;

  FlashAEUnit unitIn[2];
  FlashAEUnit unitOut[3];

  FlashAEInput_SlowSyncPara syncParaIn;
  FlashAEInput_FlashAlgFacePos faceInfoIn;
  FlashAEOutput_SlowSyncPara syncParaOut;
  FlashAEOutput_FlashAlgExpPara expOut;
  FlashAEOutput_IntPtr isLowRefOut;

  logD("%s+", __func__);

  syncParaIn.input = pParaIn;
  faceInfoIn.input = pFaceInfo;
  syncParaOut.output = pParaOut;
  expOut.output = exp;
  isLowRefOut.output = isLowRef;

  unitIn[0].type = static_cast<int>(FLASH_AE_INPUT_P_FACE_INFO);
  unitIn[0].data = &faceInfoIn;
  unitIn[0].size = sizeof(FlashAEInput_FlashAlgFacePos);

  unitIn[1].type = static_cast<int>(FLASH_AE_INPUT_P_SLOW_SYNC);
  unitIn[1].data = &syncParaIn;
  unitIn[1].size = sizeof(FlashAEInput_SlowSyncPara);

  unitOut[0].type = static_cast<int>(FLASH_AE_OUTPUT_P_EXP);
  unitOut[0].data = &expOut;
  unitOut[0].size = sizeof(FlashAEOutput_FlashAlgExpPara);

  unitOut[1].type = static_cast<int>(FLASH_AE_OUTPUT_P_IS_LOW_REF);
  unitOut[1].data = &isLowRefOut;
  unitOut[1].size = sizeof(FlashAEOutput_IntPtr);

  unitOut[2].type = static_cast<int>(FLASH_AE_OUTPUT_P_SLOW_SYNC);
  unitOut[2].data = &syncParaOut;
  unitOut[2].size = sizeof(FlashAEOutput_SlowSyncPara);

  groupIn.number = 2;
  groupIn.units = unitIn;

  groupOut.number = 3;
  groupOut.units = unitOut;

  flashAEAlgoCtrl(MTK_FLASH_AE_ESTIMATE, &groupIn, &groupOut, mSensorAlgo);
  logD("[Estimate out] %p %p %p %p %p", exp, pFaceInfo, isLowRef,
       pParaIn, pParaOut);
  return 0;
}

int FlashAlgoAdapter::setFlashType(int type) {
  FlashAEGroup groupIn;
  FlashAEGroup groupOut;

  FlashAEUnit unitIn;

  FlashAEInput_Int flashType;
  flashType.input = type;

  unitIn.type = FLASH_AE_INPUT_FLASH_TYPE;
  unitIn.data = &flashType;
  unitIn.size = sizeof(FlashAEInput_Int);

  groupIn.number = 1;
  groupIn.units = &unitIn;

  logD("%s+", __func__);

  flashAEAlgoCtrl(MTK_FLASH_AE_SET_FLASH_TYPE, &groupIn, &groupOut,
                  mSensorAlgo);
  return 0;
}

int FlashAlgoAdapter::Reset() {
  FlashAEGroup groupIn;
  FlashAEGroup groupOut;

  logD("%s+", __func__);

  flashAEAlgoCtrl(MTK_FLASH_AE_RESET, &groupIn, &groupOut, mSensorAlgo);
  return 0;
}

int FlashAlgoAdapter::AddStaData10(FlashAlgStaData* pData,
                                   FlashAlgExpPara* pExp,
                                   int* pIsNeedNext,
                                   FlashAlgExpPara* pExpNext,
                                   int last) {
  FlashAEGroup groupIn;
  FlashAEGroup groupOut;
  FlashAEUnit unitIn[3];
  FlashAEUnit unitOut[2];
  FlashAEInput_FlashAlgStaData staData;
  FlashAEInput_FlashAlgExpPara expPara;
  FlashAEOutput_FlashAlgExpPara expParaNext;
  FlashAEOutput_IntPtr isNeedNext;
  FlashAEInput_Int isLast;

  logD("%s+", __func__);

  staData.input = pData;
  expPara.input = pExp;
  isNeedNext.output = pIsNeedNext;
  isLast.input = last;
  expParaNext.output = pExpNext;

  unitIn[0].type = static_cast<int>(FLASH_AE_INPUT_P_STA_DATA);
  unitIn[0].data = &staData;
  unitIn[0].size = sizeof(FlashAEInput_FlashAlgStaData);

  unitIn[1].type = static_cast<int>(FLASH_AE_INPUT_P_EXP);
  unitIn[1].data = &expPara;
  unitIn[1].size = sizeof(FlashAEInput_FlashAlgExpPara);

  unitIn[2].type = static_cast<int>(FLASH_AE_INPUT_P_LAST_FRAME);
  unitIn[2].data = &isLast;
  unitIn[2].size = sizeof(FlashAEInput_Int);

  unitOut[0].type = static_cast<int>(FLASH_AE_OUTPUT_P_IS_NEED_NEXT);
  unitOut[0].data = &isNeedNext;
  unitOut[0].size = sizeof(FlashAEOutput_IntPtr);

  unitOut[1].type = static_cast<int>(FLASH_AE_OUTPUT_P_EXP_NEXT);
  unitOut[1].data = &expParaNext;
  unitOut[1].size = sizeof(FlashAEOutput_FlashAlgExpPara);

  groupIn.number = 3;
  groupIn.units = unitIn;

  groupOut.number = 2;
  groupOut.units = unitOut;

  flashAEAlgoCtrl(MTK_FLASH_AE_ADDSTADATA10, &groupIn, &groupOut, mSensorAlgo);
  logD("[AddStaData10 out] %p %p %d %p %d", pData, pExp, *pIsNeedNext, pExpNext,
       last);

  return 0;
}

int FlashAlgoAdapter::CalFirstEquAEPara(FlashAlgExpPara* exp,
                                        FlashAlgExpPara* EquExp) {
  FlashAEGroup groupIn;
  FlashAEGroup groupOut;

  FlashAEUnit unitIn;
  FlashAEUnit unitOut;

  FlashAEInput_FlashAlgExpPara expIn;
  FlashAEOutput_FlashAlgExpPara expOut;

  logD("%s+", __func__);
  expIn.input = exp;
  expOut.output = EquExp;

  unitIn.type = static_cast<int>(FLASH_AE_INPUT_P_EXP);
  unitIn.data = &expIn;
  unitIn.size = sizeof(FlashAEOutput_FlashAlgExpPara);

  unitOut.type = static_cast<int>(FLASH_AE_OUTPUT_P_EXP);
  unitOut.data = &expOut;
  unitOut.size = sizeof(FlashAEOutput_FlashAlgExpPara);

  groupIn.number = 1;
  groupIn.units = &unitIn;

  groupOut.number = 1;
  groupOut.units = &unitOut;

  flashAEAlgoCtrl(MTK_FLASH_AE_CAL_FIRST_EQU_AE_PARA, &groupIn, &groupOut,
                  mSensorAlgo);
  logD("[CalFirstEquAEPara out] %p %p", exp, EquExp);
  return 0;
}

int FlashAlgoAdapter::setFlashProfile(FlashAlgStrobeProfile* pr,
                                      FlashAlgDutyInfo* dutyInfo) {
  FlashAEGroup groupIn;
  FlashAEGroup groupOut;

  FlashAEUnit unitIn[2];

  FlashAEInput_FlashAlgStrobeProfile prIn;
  FlashAEInput_FlashAlgDutyInfo dutyInfoIn;

  logD("%s+", __func__);
  prIn.input = pr;
  dutyInfoIn.input = dutyInfo;

  unitIn[0].type = FLASH_AE_INPUT_P_STROBE_PROFILE;
  unitIn[0].data = &prIn;
  unitIn[0].size = sizeof(FlashAEInput_FlashAlgStrobeProfile);

  unitIn[1].type = FLASH_AE_INPUT_P_FLASH_DUTY_INFO;
  unitIn[1].data = &dutyInfoIn;
  unitIn[1].size = sizeof(FlashAEInput_FlashAlgDutyInfo);

  groupIn.number = 2;
  groupIn.units = unitIn;

  flashAEAlgoCtrl(MTK_FLASH_AE_SET_FLASH_PROFILE, &groupIn, &groupOut,
                  mSensorAlgo);
  logD("[%s out] %p", __func__, pr);
  return 0;
}

int FlashAlgoAdapter::setCapturePLine(PLine* p, int isoAtGain1x) {
  FlashAEGroup groupIn;
  FlashAEGroup groupOut;

  FlashAEUnit unitIn[2];

  FlashAEInput_PLine pIn;
  FlashAEInput_Int isoAtGain1xIn;
  logD("%s+", __func__);

  pIn.input = p;
  isoAtGain1xIn.input = isoAtGain1x;

  unitIn[0].type = FLASH_AE_INPUT_P_PLINE;
  unitIn[0].data = &pIn;
  unitIn[0].size = sizeof(FlashAEInput_FlashAlgStrobeProfile);

  unitIn[1].type = FLASH_AE_INPUT_ISO_AT_GAIN1X;
  unitIn[1].data = &isoAtGain1xIn;
  unitIn[1].size = sizeof(FlashAEInput_Int);

  groupIn.number = 2;
  groupIn.units = unitIn;

  flashAEAlgoCtrl(MTK_FLASH_AE_SET_CAPTURE_PLINE, &groupIn, &groupOut,
                  mSensorAlgo);
  logD("[%s out] %p %d", __func__, p, isoAtGain1x);
  return 0;
}

int FlashAlgoAdapter::setPreflashPLine(PLine* p, int isoAtGain1x) {
  FlashAEGroup groupIn;
  FlashAEGroup groupOut;

  FlashAEUnit unitIn[2];

  FlashAEInput_PLine pIn;
  FlashAEInput_Int isoAtGain1xIn;
  logD("%s+", __func__);

  pIn.input = p;
  isoAtGain1xIn.input = isoAtGain1x;

  unitIn[0].type = FLASH_AE_INPUT_P_PLINE;
  unitIn[0].data = &pIn;
  unitIn[0].size = sizeof(FlashAEInput_FlashAlgStrobeProfile);

  unitIn[1].type = FLASH_AE_INPUT_ISO_AT_GAIN1X;
  unitIn[1].data = &isoAtGain1xIn;
  unitIn[1].size = sizeof(FlashAEInput_Int);

  groupIn.number = 2;
  groupIn.units = unitIn;

  flashAEAlgoCtrl(MTK_FLASH_AE_SET_PREFLASH_PLINE, &groupIn, &groupOut,
                  mSensorAlgo);
  logD("[%s out] %p %d", __func__, p, isoAtGain1x);
  return 0;
}

int FlashAlgoAdapter::setEVCompEx(float ev_comp, float tar, float evLevel) {
  FlashAEGroup groupIn;
  FlashAEGroup groupOut;

  FlashAEUnit unitIn[3];
  FlashAEInput_Float ev_compIn, tarIn, evLevelIn;
  logD("%s+", __func__);

  ev_compIn.input = ev_comp;
  tarIn.input = tar;
  evLevelIn.input = evLevel;

  unitIn[0].type = FLASH_AE_INPUT_EV_COMP;
  unitIn[0].data = &ev_compIn;
  unitIn[0].size = sizeof(FlashAEInput_Float);

  unitIn[1].type = FLASH_AE_INPUT_TAR;
  unitIn[1].data = &tarIn;
  unitIn[1].size = sizeof(FlashAEInput_Float);

  unitIn[2].type = FLASH_AE_INPUT_EV_LEVEL;
  unitIn[2].data = &evLevelIn;
  unitIn[2].size = sizeof(FlashAEInput_Float);

  groupIn.number = 3;
  groupIn.units = unitIn;

  flashAEAlgoCtrl(MTK_FLASH_AE_SET_EV_COMP_EX, &groupIn, &groupOut,
                  mSensorAlgo);
  logD("[%s out] %f %f %f", __func__, ev_comp, tar, evLevel);
  return 0;
}

int FlashAlgoAdapter::setDefaultPreferences() {
  FlashAEGroup groupIn;
  FlashAEGroup groupOut;

  logD("%s+", __func__);

  flashAEAlgoCtrl(MTK_FLASH_AE_SET_DEFAULT_PREFERENCES, &groupIn, &groupOut,
                  mSensorAlgo);
  return 0;
}

int FlashAlgoAdapter::setTuningPreferences(FLASH_TUNING_PARA* tuning_p,
                                           int lv) {
  FlashAEGroup groupIn;
  FlashAEGroup groupOut;

  FlashAEUnit unitIn[2];

  FlashAEInput_FLASH_TUNING_PARA tuningIn;
  FlashAEInput_Int lvIn;

  logD("%s+", __func__);

  tuningIn.input = tuning_p;
  lvIn.input = lv;

  unitIn[0].type = FLASH_AE_INPUT_P_TUNING;
  unitIn[0].data = &tuningIn;
  unitIn[0].size = sizeof(FlashAEInput_FLASH_TUNING_PARA);

  unitIn[1].type = FLASH_AE_INPUT_LV;
  unitIn[1].data = &lvIn;
  unitIn[1].size = sizeof(FlashAEInput_Int);

  groupIn.number = 2;
  groupIn.units = unitIn;

  flashAEAlgoCtrl(MTK_FLASH_AE_SET_TUNING_PREFERENCES, &groupIn, &groupOut,
                  mSensorAlgo);
  logD("[%s out] %p %d", __func__, tuning_p, lv);
  return 0;
}

int FlashAlgoAdapter::setAAOHistogram(FlashAlgAAOHistogram* pAAOHistogram) {
  FlashAEGroup groupIn;
  FlashAEGroup groupOut;

  FlashAEUnit unitIn;

  FlashAEInput_FlashAlgAAOHistogram aaoHistogram;

  logD("%s+", __func__);

  aaoHistogram.input = pAAOHistogram;

  unitIn.type = FLASH_AE_INPUT_P_AAO_HISTOGRAM;
  unitIn.data = &aaoHistogram;
  unitIn.size = sizeof(FlashAEInput_FlashAlgAAOHistogram);

  groupIn.number = 1;
  groupIn.units = &unitIn;

  flashAEAlgoCtrl(MTK_FLASH_AE_SET_AAO_HISTOGRAM_DATA, &groupIn, &groupOut,
                  mSensorAlgo);
  logD("[%s out] %p", __func__, pAAOHistogram);
  return 0;
}

int FlashAlgoAdapter::setIsAIFlashFlow(int isAIFlash) {
  FlashAEGroup groupIn;
  FlashAEGroup groupOut;

  FlashAEUnit unitIn;

  FlashAEInput_Int isAIFlashIn;

  logD("%s+", __func__);

  isAIFlashIn.input = isAIFlash;

  unitIn.type = FLASH_AE_INPUT_IS_AI_FLASH;
  unitIn.data = &isAIFlashIn;
  unitIn.size = sizeof(FlashAEInput_Int);

  groupIn.number = 1;
  groupIn.units = &unitIn;

  flashAEAlgoCtrl(MTK_FLASH_AE_SET_IS_AI_FLASH, &groupIn, &groupOut,
                  mSensorAlgo);
  logD("[%s out] %d", __func__, isAIFlash);
  return 0;
}

int FlashAlgoAdapter::convertMultipleExp(AIFlashParaIn* pAIFlashParaIn,
                                         AIFlashParaOut* pAIFlashParaOut) {
  FlashAEGroup groupIn;
  FlashAEGroup groupOut;

  FlashAEUnit unitIn;
  FlashAEUnit unitOut;

  FlashAEInput_AIFlashPara paraIn;
  FlashAEOutput_AIFlashPara paraOut;
  logD("%s+", __func__);

  paraIn.input = pAIFlashParaIn;
  paraOut.output = pAIFlashParaOut;

  unitIn.type = FLASH_AE_INPUT_P_AI_FLASH_PARA;
  unitIn.data = &paraIn;
  unitIn.size = sizeof(FlashAEInput_AIFlashPara);

  unitOut.type = FLASH_AE_OUTPUT_P_AI_FLASH_PARA;
  unitOut.data = &paraOut;
  unitOut.size = sizeof(FlashAEOutput_AIFlashPara);

  groupIn.number = 1;
  groupIn.units = &unitIn;

  groupOut.number = 1;
  groupOut.units = &unitOut;

  flashAEAlgoCtrl(MTK_FLASH_AE_CONVERT_MULTIPLE_EXP, &groupIn, &groupOut,
                  mSensorAlgo);
  return 0;
}

int FlashAlgoAdapter::setFlashInfo(FlashAlgInputInfoStruct* pFlashInfo) {
  FlashAWBGroup groupIn;
  FlashAWBGroup groupOut;

  FlashAWBUnit unitIn;

  FlashAWBInput_FlashAlgInputInfoStruct flashInfoIn;
  logD("%s+", __func__);

  flashInfoIn.input = pFlashInfo;

  unitIn.type = FLASH_AWB_INPUT_P_FLASH_INFO;
  unitIn.data = &flashInfoIn;
  unitIn.size = sizeof(FlashAWBInput_FlashAlgInputInfoStruct);

  groupIn.number = 1;
  groupIn.units = &unitIn;

  flashAWBAlgoCtrl(mSensorAlgo, MTK_FLASH_AWB_SET_FLASH_INFO, &groupIn,
                   &groupOut);
  logD("[%s out] %p", __func__, pFlashInfo);
  return 0;
}

int FlashAlgoAdapter::Flash_Awb_Init(FLASH_AWB_INIT_T* FlashAwbInit) {
  FlashAWBGroup groupIn;
  FlashAWBGroup groupOut;

  FlashAWBUnit unitIn;

  FlashAWBInput_FLASH_AWB_INIT_T flashAwbInitIn;

  logD("%s+", __func__);

  flashAwbInitIn.input = FlashAwbInit;

  unitIn.type = FLASH_AWB_INPUT_FLASH_AWB_INIT_T;
  unitIn.data = &flashAwbInitIn;
  unitIn.size = sizeof(FlashAWBInput_FLASH_AWB_INIT_T);

  groupIn.number = 1;
  groupIn.units = &unitIn;

  flashAWBAlgoCtrl(mSensorAlgo, MTK_FLASH_AWB_INIT, &groupIn, &groupOut);
  logD("[%s out] %p", __func__, FlashAwbInit);
  return 0;
}

int FlashAlgoAdapter::Flash_Awb_Algo(int Exp,
                                     int Iso,
                                     uint32_t* FlashResultWeight) {
  FlashAWBGroup groupIn;
  FlashAWBGroup groupOut;

  FlashAWBUnit unitIn[2];
  FlashAWBUnit unitOut;
  FlashAWBInput_Int exp, iso;
  FlashAWBOutput_RESULT_WEIGHT flashResultWeightOut;

  logD("%s+", __func__);
  exp.input = Exp;
  iso.input = Iso;
  flashResultWeightOut.output = FlashResultWeight;

  unitIn[0].type = FLASH_AWB_INPUT_EXP;
  unitIn[0].data = &exp;
  unitIn[0].size = sizeof(FlashAWBInput_Int);
  unitIn[1].type = FLASH_AWB_INPUT_ISO;
  unitIn[1].data = &iso;
  unitIn[1].size = sizeof(FlashAWBInput_Int);

  unitOut.type = FLASH_AWB_OUTPUT_P_RESULT_WEIGHT;
  unitOut.data = &flashResultWeightOut;
  unitOut.size = sizeof(FlashAWBOutput_RESULT_WEIGHT);

  groupIn.number = 2;
  groupIn.units = unitIn;
  groupOut.number = 1;
  groupOut.units = &unitOut;

  flashAWBAlgoCtrl(mSensorAlgo, MTK_FLASH_AWB_ALGO, &groupIn, &groupOut);
  logD("[%s out] %d %d %p", __func__, Exp, Iso, FlashResultWeight);
  return 0;
}

int FlashAlgoAdapter::DecideCalFlashComb(
    int CalNum,
    int totalStep,
    int totalStepLT,
    ChooseResult* pChoose,
    int dualFlashEnable) {
  FlashCalGroup groupIn;
  FlashCalGroup groupOut;

  FlashCalUnit unitIn[5];
  FlashCalUnit unitOut;

  FlashCalInput_Int calNumIn, totalStepIn, totalStepLTIn;
  FlashCalInput_ShortPtr yTabIn;
  FlashCalInput_Int dualFlashEnableIn;
  FlashCalOutput_ChooseResult chooseOut;

  logD("%s+", __func__);

  calNumIn.input = CalNum;
  totalStepIn.input = totalStep;
  totalStepLTIn.input = totalStepLT;
  dualFlashEnableIn.input = dualFlashEnable;
  chooseOut.output = pChoose;

  unitIn[0].type = static_cast<int>(FLASH_CAL_INPUT_CAL_NUM);
  unitIn[0].data = &calNumIn;
  unitIn[0].size = sizeof(FlashCalInput_Int);

  unitIn[1].type = static_cast<int>(FLASH_CAL_INPUT_P_YTAB);
  unitIn[1].data = &yTabIn;
  unitIn[1].size = sizeof(FlashCalInput_ShortPtr);

  unitIn[2].type = static_cast<int>(FLASH_CAL_INPUT_TOTAL_STEP);
  unitIn[2].data = &totalStepIn;
  unitIn[2].size = sizeof(FlashCalInput_Int);

  unitIn[3].type = static_cast<int>(FLASH_CAL_INPUT_TOTAL_STEP_LT);
  unitIn[3].data = &totalStepLTIn;
  unitIn[3].size = sizeof(FlashCalInput_Int);

  unitIn[4].type = static_cast<int>(FLASH_CAL_INPUT_DUAL_FLASH_ENABLE);
  unitIn[4].data = &dualFlashEnableIn;
  unitIn[4].size = sizeof(FlashCalInput_Int);

  unitOut.type = static_cast<int>(FLASH_CAL_OUTPUT_P_CHOOSE);
  unitOut.data = &chooseOut;
  unitOut.size = sizeof(FlashCalOutput_ChooseResult);

  groupIn.number = 5;
  groupIn.units = unitIn;

  groupOut.number = 1;
  groupOut.units = &unitOut;

  logD("[%s out] %d %p %d %d %p %d", __func__, CalNum, yTabIn.input, totalStep,
       totalStepLT, pChoose, dualFlashEnable);
  return flashCalAlgoCtrl(mSensorAlgo, MTK_FLASH_CAL_DECIDE_CAL_FLASH_COMB,
                          &groupIn, &groupOut);
}

int FlashAlgoAdapter::InterpolateCalData(
    int CalNum,
    int16_t* dutyI,
    int16_t* dutyLtI,
    CalData* pCalData,
    int totalStep,
    int totalStepLT,
    AWB_GAIN_T* outWB,
    int16_t* outYTab,
    int dualFlashEnable) {
  FlashCalGroup groupIn;
  FlashCalGroup groupOut;

  FlashCalUnit unitIn[9];
  FlashCalUnit unitOut[2];

  FlashCalInput_Int calNumIn, totalStepIn, totalStepLTIn;
  FlashCalInput_ShortPtr dutyIIn, dutyLtIIn, yTabIn;
  FlashCalInput_CalData calDataIn;
  FlashCalInput_FLASH_AWB_ALGO_GAIN_N_T goldenWBGainIn;
  FlashCalInput_Int dualFlashEnableIn;
  FlashCalOutput_AWB_GAIN_T outWBOut;
  FlashCalOutput_ShortPtr outYTabOut;

  logD("%s+", __func__);

  calNumIn.input = CalNum;
  dutyIIn.input = dutyI;
  dutyLtIIn.input = dutyLtI;
  calDataIn.input = pCalData;
  totalStepIn.input = totalStep;
  totalStepLTIn.input = totalStepLT;
  dualFlashEnableIn.input = dualFlashEnable;

  outWBOut.output = outWB;
  outYTabOut.output = outYTab;

  unitIn[0].type = static_cast<int>(FLASH_CAL_INPUT_CAL_NUM);
  unitIn[0].data = &calNumIn;
  unitIn[0].size = sizeof(FlashCalInput_Int);

  unitIn[1].type = static_cast<int>(FLASH_CAL_INPUT_P_DUTY_I);
  unitIn[1].data = &dutyIIn;
  unitIn[1].size = sizeof(FlashCalInput_ShortPtr);

  unitIn[2].type = static_cast<int>(FLASH_CAL_INPUT_P_DUTY_LTI);
  unitIn[2].data = &dutyLtIIn;
  unitIn[2].size = sizeof(FlashCalInput_ShortPtr);

  unitIn[3].type = static_cast<int>(FLASH_CAL_INPUT_P_CAL_DATA);
  unitIn[3].data = &calDataIn;
  unitIn[3].size = sizeof(FlashCalInput_CalData);

  unitIn[4].type = static_cast<int>(FLASH_CAL_INPUT_P_YTAB);
  unitIn[4].data = &yTabIn;
  unitIn[4].size = sizeof(FlashCalInput_ShortPtr);

  unitIn[5].type = static_cast<int>(FLASH_CAL_INPUT_P_GOLDEN_WB_GAIN);
  unitIn[5].data = &goldenWBGainIn;
  unitIn[5].size = sizeof(FlashCalInput_FLASH_AWB_ALGO_GAIN_N_T);

  unitIn[6].type = static_cast<int>(FLASH_CAL_INPUT_TOTAL_STEP);
  unitIn[6].data = &totalStepIn;
  unitIn[6].size = sizeof(FlashCalInput_Int);

  unitIn[7].type = static_cast<int>(FLASH_CAL_INPUT_TOTAL_STEP_LT);
  unitIn[7].data = &totalStepLTIn;
  unitIn[7].size = sizeof(FlashCalInput_Int);

  unitIn[8].type = static_cast<int>(FLASH_CAL_INPUT_DUAL_FLASH_ENABLE);
  unitIn[8].data = &dualFlashEnableIn;
  unitIn[8].size = sizeof(FlashCalInput_Int);

  unitOut[0].type = static_cast<int>(FLASH_CAL_OUTPUT_P_OUT_WB);
  unitOut[0].data = &outWBOut;
  unitOut[0].size = sizeof(FlashCalOutput_AWB_GAIN_T);

  unitOut[1].type = static_cast<int>(FLASH_CAL_OUTPUT_P_OUT_YTAB);
  unitOut[1].data = &outYTabOut;
  unitOut[1].size = sizeof(FlashCalOutput_ShortPtr);

  groupIn.number = 9;
  groupIn.units = unitIn;

  groupOut.number = 2;
  groupOut.units = unitOut;

  logD("[%s out] %d %p %p %p %d %d %p %p %d", __func__, CalNum, dutyI,
       dutyLtI, pCalData, totalStep, totalStepLT,
       outWB, outYTab, dualFlashEnable);
  return flashCalAlgoCtrl(mSensorAlgo, MTK_FLASH_CAL_INTERPOLATE_CAL_DATA,
                          &groupIn, &groupOut);
}

int FlashAlgoAdapter::setIsSaveSimBinFile(int isSaveBin) {
  FlashAEGroup groupIn;
  FlashAEGroup groupOut;

  FlashAEUnit unitIn;

  FlashAEInput_Int isSaveBinIn;

  logD("%s+", __func__);

  isSaveBinIn.input = isSaveBin;

  unitIn.type = FLASH_AE_INPUT_IS_SAVE_BIN;
  unitIn.data = &isSaveBinIn;
  unitIn.size = sizeof(FlashAEInput_Int);

  groupIn.number = 1;
  groupIn.units = &unitIn;

  flashAEAlgoCtrl(MTK_FLASH_AE_SET_IS_SAVE_BIN_FILE, &groupIn, &groupOut,
                  mSensorAlgo);
  logD("[%s out] %d", __func__, isSaveBin);
  return 0;
}

int FlashAlgoAdapter::setDebugDir(const char* DirName, const char* PrjName) {
  FlashAEGroup groupIn;
  FlashAEGroup groupOut;

  FlashAEUnit unitIn[2];

  FlashAEInput_ConstCharPtr dirNameIn, prjNameIn;

  logD("%s+", __func__);

  dirNameIn.input = DirName;
  prjNameIn.input = PrjName;

  unitIn[0].type = FLASH_AE_INPUT_P_DIR_NAME;
  unitIn[0].data = &dirNameIn;
  unitIn[0].size = sizeof(FlashAEInput_ConstCharPtr);

  unitIn[1].type = FLASH_AE_INPUT_P_PRJ_NAME;
  unitIn[1].data = &prjNameIn;
  unitIn[1].size = sizeof(FlashAEInput_ConstCharPtr);

  groupIn.number = 2;
  groupIn.units = unitIn;

  flashAEAlgoCtrl(MTK_FLASH_AE_SET_DEBUG_DIR, &groupIn, &groupOut, mSensorAlgo);
  logD("[%s out] %p %p", __func__, DirName, PrjName);
  return 0;
}

int FlashAlgoAdapter::getDbgData(FLASH_DEBUG_INFO_T* pDebugInfo) {
  FlashAEGroup groupIn;
  FlashAEGroup groupOut;

  FlashAEUnit unitOut;

  FlashAEOutput_FLASH_DEBUG_INFO_T debugInfoOut;

  logD("%s+", __func__);
  FLASH_DEBUG_INFO_T debugInfo;

  debugInfoOut.output = &debugInfo;

  unitOut.type = FLASH_AE_OUTPUT_P_DEBUG_INFO;
  unitOut.data = &debugInfoOut;
  unitOut.size = sizeof(FlashAEOutput_FLASH_DEBUG_INFO_T);

  groupOut.number = 1;
  groupOut.units = &unitOut;
  flashAEAlgoCtrl(MTK_FLASH_AE_GET_DBG_DATA, &groupIn, &groupOut, mSensorAlgo);
  for (int i = FLASH_DEBUG_TAG_ALG_START;
        i < FLASH_TAG_NUM - FLASH_DEBUG_TAG_ALG_START; i++) {
    FlashAEUnit* unitIn1 = groupOut.units;
    FLASH_DEBUG_INFO_T* pDebugInfoOut =
        (reinterpret_cast<FlashAEOutput_FLASH_DEBUG_INFO_T*>(
             unitIn1->data))
            ->output;
    setDebugTag(pDebugInfo, i, pDebugInfoOut->Tag[i].u4FieldValue);
  }
  logD("[%s out] %p", __func__, &debugInfo);
  return 0;
}

int FlashAlgoAdapter::checkInputParaError(int* num, int* errBuf) {
  FlashAEGroup groupIn;
  FlashAEGroup groupOut;

  FlashAEUnit unitIn[2];

  FlashAEInput_IntPtr numIn, errBufIn;
  logD("%s+", __func__);

  numIn.input = num;
  errBufIn.input = errBuf;

  unitIn[0].type = FLASH_AE_INPUT_P_NUM;
  unitIn[0].data = &numIn;
  unitIn[0].size = sizeof(FlashAEInput_IntPtr);

  unitIn[1].type = FLASH_AE_INPUT_P_ERR_BUF;
  unitIn[1].data = &errBufIn;
  unitIn[1].size = sizeof(FlashAEInput_IntPtr);

  groupIn.number = 2;
  groupIn.units = unitIn;

  logD("[%s out] %p %p", __func__, num, errBuf);
  return flashAEAlgoCtrl(MTK_FLASH_AE_CHECK_INPUT_PARA_ERROR, &groupIn,
                         &groupOut, mSensorAlgo);
}

int FlashAlgoAdapter::getFlashAEEngLevel(FlashAEEngLevel *engLevel,
                                         FlashAEEngLevel *engLevelLt) {
  FlashDBGroup groupIn;
  FlashDBGroup groupOut;

  FlashDBUnit unitIn;
  FlashDBUnit unitOut;

  FlashDBOutput_FlashHalInfo halInfo;

  logD("%s+", __func__);
  halInfo.output = engLevel;
  halInfo.output_LT = engLevelLt;

  unitOut.type = FLASH_DB_OUTPUT_P_ENGLEVEL_DATA;
  unitOut.data = &halInfo;
  unitOut.size = sizeof(FlashDBOutput_FlashHalInfo);

  groupOut.number = 1;
  groupOut.units = &unitOut;

  flashDBCtrl(MTK_FLASH_DB_GET_DATA, &groupIn, &groupOut, mSensorAlgo);
  logD("[getFlashAEEngLevel out] %d %d", engLevel->pfDuty, engLevelLt->pfDuty);
  return 0;
}

int FlashAlgoAdapter::getFlashFlowTuning(int *bvTrigger) {
  FlashDBGroup groupIn;
  FlashDBGroup groupOut;

  FlashDBUnit unitIn;
  FlashDBUnit unitOut;

  FlashDBOutput_FlashFlowTuningPara tuningPara;
  FlashFlowTuningData tuningData;

  logD("%s+", __func__);
  tuningPara.output = &tuningData;

  unitOut.type = FLASH_DB_OUTPUT_P_FLOW_TUNING_DATA;
  unitOut.data = &tuningPara;
  unitOut.size = sizeof(FlashFlowTuningData);

  groupOut.number = 1;
  groupOut.units = &unitOut;

  flashDBCtrl(MTK_FLASH_DB_GET_DATA, &groupIn, &groupOut, mSensorAlgo);
  *bvTrigger = tuningData.strobeBVTrigger;
  logD("[getFlashFlowTuning out] %d", *bvTrigger);
  return 0;
}

void FlashAlgoAdapter::getFlashCaliDB(FlashCaliDBDataType* pCaliDBDataType,
                                      FlashCalibrationData* pClaibrationData) {
  FlashDBGroup groupIn;
  FlashDBGroup groupOut;

  FlashDBUnit unitIn;
  FlashDBUnit unitOut;

  FlashDB_FlashCaliData caliOut;
  caliOut.calidata = pClaibrationData;
  caliOut.calidatatype = pCaliDBDataType;

  unitOut.type = FLASH_DB_OUTPUT_P_CAL_DATA;
  unitOut.data = &caliOut;
  unitOut.size = sizeof(FlashDB_FlashCaliData);

  groupOut.number = 1;
  groupOut.units = &unitOut;

  flashDBCtrl(MTK_FLASH_DB_GET_DATA, &groupIn, &groupOut, mSensorAlgo);
  logI("getFlashCaliDB(): sensorDev(%d).\n", mSensorAlgo);
}

void FlashAlgoAdapter::setFlashCaliDB(FlashCaliDBDataType* pCaliDBDataType,
                                      FlashCalibrationData* pClaibrationData,
                                      const char *db_path) {
  FlashDBGroup groupIn;
  FlashDBGroup groupOut;

  FlashDBUnit unitIn[2];
  FlashDBUnit unitOut;

  FlashDB_FlashCaliData caliIn;
  FlashDBInput_ConstCharPtr map_db_path;
  caliIn.calidata = pClaibrationData;
  caliIn.calidatatype = pCaliDBDataType;

  unitIn[0].type = FLASH_DB_INPUT_P_CAL_DATA;
  unitIn[0].data = &caliIn;
  unitIn[0].size = sizeof(FlashDB_FlashCaliData);

  map_db_path.input = sqlitemod::getDBPathFromInstall(db_path);
  unitIn[1].data = &map_db_path;
  unitIn[1].size = sizeof(FlashDBInput_ConstCharPtr);

  groupIn.number = 2;
  groupIn.units = unitIn;

  flashDBCtrl(MTK_FLASH_DB_SET_DATA, &groupIn, &groupOut, mSensorAlgo);
  logI("setFlashCaliDB(): sensorDev(%d).\n", mSensorAlgo);
}

int FlashAlgoAdapter::getPlineAnchorTable(Flash_PlineAnchorTable *anchorTable) {
  FlashDBGroup groupIn;
  FlashDBGroup groupOut;

  FlashDBUnit unitIn;
  FlashDBUnit unitOut;

  FlashDBOutput_PlineAnchorTable anchorTableOut;

  Flash_PlineAnchorTable plineAnchorTable;
  anchorTableOut.plineAnchorTable = anchorTable;
  unitOut.type = FLASH_DB_OUTPUT_P_PLINE_DATA;
  unitOut.data = &anchorTableOut;
  unitOut.size = sizeof(FlashDBOutput_PlineAnchorTable);

  groupOut.number = 1;
  groupOut.units = &unitOut;

  flashDBCtrl(MTK_FLASH_DB_GET_DATA, &groupIn, &groupOut, mSensorAlgo);

  logD("[getPlineAnchorTable out] cnt:%d", anchorTable->cnt);
  return 0;
}

