/* Copyright Statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein
 * is confidential and proprietary to MediaTek Inc. and/or its licensors.
 * Without the prior written permission of MediaTek inc. and/or its licensors,
 * any reproduction, modification, use or disclosure of MediaTek Software,
 * and information contained herein, in whole or in part, shall be strictly
 * prohibited.
 */
/* MediaTek Inc. (C) 2010. All rights reserved.
 *
 * BY OPENING THIS FILE, RECEIVER HEREBY UNEQUIVOCALLY ACKNOWLEDGES AND AGREES
 * THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK SOFTWARE")
 * RECEIVED FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO RECEIVER ON
 * AN "AS-IS" BASIS ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL WARRANTIES,
 * EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE IMPLIED WARRANTIES OF
 * MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE OR NONINFRINGEMENT.
 * NEITHER DOES MEDIATEK PROVIDE ANY WARRANTY WHATSOEVER WITH RESPECT TO THE
 * SOFTWARE OF ANY THIRD PARTY WHICH MAY BE USED BY, INCORPORATED IN, OR
 * SUPPLIED WITH THE MEDIATEK SOFTWARE, AND RECEIVER AGREES TO LOOK ONLY TO SUCH
 * THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO. RECEIVER EXPRESSLY
 * ACKNOWLEDGES THAT IT IS RECEIVER'S SOLE RESPONSIBILITY TO OBTAIN FROM ANY
 * THIRD PARTY ALL PROPER LICENSES CONTAINED IN MEDIATEK SOFTWARE. MEDIATEK
 * SHALL ALSO NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE RELEASES MADE TO
 * RECEIVER'S SPECIFICATION OR TO CONFORM TO A PARTICULAR STANDARD OR OPEN
 * FORUM. RECEIVER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND
 * CUMULATIVE LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER
 * WILL BE, AT MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT
 * ISSUE, OR REFUND ANY SOFTWARE LICENSE FEES OR SERVICE CHARGE PAID BY RECEIVER
 * TO MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 * The following software/firmware and/or related documentation ("MediaTek
 * Software") have been modified by MediaTek Inc. All revisions are subject to
 * any receiver's applicable license agreements with MediaTek Inc.
 */

/********************************************************************************************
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
/**
 * @file af_mgr.h
 * @brief AF manager, do focusing for raw sensor.
 */
#ifndef AAA_COMMON_AF_MGR_ISP71_AF_CXU_AF_CPU_IMP_H_
#define AAA_COMMON_AF_MGR_ISP71_AF_CXU_AF_CPU_IMP_H_

#include <af_cxu/af_cxu_if.h>

// #include "mtkcam-interfaces/utils/debug/Properties.h"
// #include "mtkcam-interfaces/utils/std/ULog.h"

//=== LOG SYSTEM ===
// CAM_ULOG_DECLARE_MODULE_ID(MOD_3A_FRAMEWORK);

// #define AFMGR_LOGI(fmt, arg...) CAM_ULOGMI("[%d][MGR] " fmt, m_sensorIdx,
// ##arg)
#define AFMGR_LOGI(fmt, arg...)                              \
  {                                                          \
    int len = 0;                                             \
    len = snprintf(m_log_str, sizeof(m_log_str), fmt, ##arg);\
    if (m_util_list.LogOut != nullptr && len >= 0) {         \
      m_util_list.LogOut(1, LOG_TAG, m_log_str);             \
  }}

// #define AFMGR_LOGD(fmt, arg...) CAM_ULOGMD("[%d][MGR] " fmt, m_sensorIdx,
// ##arg)
#define AFMGR_LOGD(fmt, arg...)                              \
  {                                                          \
    int len = 0;                                             \
    len = snprintf(m_log_str, sizeof(m_log_str), fmt, ##arg);\
    if (m_util_list.LogOut != nullptr && len >= 0) {         \
      m_util_list.LogOut(0, LOG_TAG, m_log_str);             \
  }}

// #define AFMGR_LOGW(fmt, arg...) CAM_ULOGMW("[%d][MGR] " fmt, m_sensorIdx,
// ##arg)
#define AFMGR_LOGW(fmt, arg...)                              \
  {                                                          \
    int len = 0;                                             \
    len = snprintf(m_log_str, sizeof(m_log_str), fmt, ##arg);\
    if (m_util_list.LogOut != nullptr && len >= 0) {         \
      m_util_list.LogOut(2, LOG_TAG, m_log_str);             \
  }}

// #define AFMGR_LOGE(fmt, arg...) CAM_ULOGME("[%d][MGR] " fmt, m_sensorIdx,
// ##arg)
#define AFMGR_LOGE(fmt, arg...)                              \
  {                                                          \
    int len = 0;                                             \
    len = snprintf(m_log_str, sizeof(m_log_str), fmt, ##arg);\
    if (m_util_list.LogOut != nullptr && len >= 0) {         \
      m_util_list.LogOut(3, LOG_TAG, m_log_str);             \
  }}

#define AFMGR_LOGD_IF(cond, ...) \
  do {                           \
    if ((cond)) {                \
      AFMGR_LOGD(__VA_ARGS__);   \
    }                            \
  } while (0)
#define PROPERTY_GET(STR, VAL) \
  ((m_util_list.PropertyGet != nullptr) ? m_util_list.PropertyGet(STR, VAL) : 0)
#define PROPERTY_SET(STR, VAL) \
  ((m_util_list.PropertySet != nullptr) ? m_util_list.PropertySet(STR, VAL) : 0)

//=== LOG SYSTEM ===

/**
 * @brief AF manager class
 */
class AfCPU : IAfCxU {
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //                                 Ctor/Dtor.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 private:
  /*  Copy constructor is disallowed. */
  AfCPU(AfCPU const&);

  /*  Copy-assignment operator is disallowed. */
  AfCPU& operator=(AfCPU const&);

 public:
  explicit AfCPU(int32_t idx) {
    memset(&a_sAFHwInitInput, 0, sizeof(af_HwInitInput));
    memset(&a_sAFHwInitOutput, 0, sizeof(af_HwInitOutput));
    m_i4DgbLogLv = 0;
    m_i4DgbOneLineLv = 0;
    // m_pMcuDrv = NULL;
    m_sensorIdx = idx;
    m_sensorDev = idx;
    c_sensorAlgoID = (af_SensorDevEnum)idx;
    memset(&m_sCommand, 0, sizeof(AlgoCommand_T));
    motorDisable = 0;
    motorMFPos = 0;
    motorMFPosPre = 0;
    targetPosPre = 0;
    m_u8MvLensTS = 0;
    TGSize_W = 0;
    TGSize_H = 0;
    BINSize_W = 0;
    BINSize_H = 0;

    memset(&m_util_list, 0, sizeof(struct AFUtilFuncPtr));
    memset(m_log_str, 0, sizeof(char) * 2048);
  }
  virtual ~AfCPU() {}

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //                                  Operations.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  /**
   * @Brief :
   *          Get AF manager instance.
   * @Param :
   *          [ in] i4SensorDev - sensor devices.
   * @Return:
   *          [out] return instance.
   */
  static IAfCxU* getInstance(int32_t sensorDev, int32_t sensorIdx);
  int32_t init(int32_t sensorDev,
               int32_t sensorIdx,
               const AFUtilFuncPtr& func_ptr);
  int32_t config(ConfigAFInput_T& configInput, ConfigAFOutput_T& configOutput);
  int32_t start(StartAFInput_T& StartInput, StartAFOutput_T& StartOutput);

  int32_t stop(af_LensInfo& LensInfo);
  int32_t uninit();

  int32_t doAF(DoAFInput_T& afInput,
               DoAFOutput_T& afOutput,
               const void* afoBuf);
  int32_t updateOutput(DoAFOutput_T& afOutput __unused) { return 0; }
  int32_t updateNVRAM(StartAFInput_T& input, StartAFOutput_T& output);
  // set nvidx and db key to algo, get db data from algo
  int32_t updateTuningInfo(AFTuningInfo_T& inTuningInfo,
                           AFTuningSet_T* outTuningSet);
  int32_t getPdBlocks(af_GetPdBlockInputV2 pdBlockInut,
                      af_GetPdBlockOutputV2& pdBlockOutput);
  int32_t getDebugInfo(AF_DEBUG_INFO_T& rAFDebugInfo);

  int32_t resume();
  int32_t suspend();
  int32_t abort();
  int32_t isCCUAF() { return 0; }
  // SyncAF
  int32_t SyncAF_getSensorInfoForCCU(int32_t& slaveDevCCU __unused,
                                     int32_t& slaveIdxCCU __unused) {
    return 1;
  }
  int32_t SyncAF_process(int32_t slaveDevCCU __unused,
                         int32_t slaveIdxCCU __unused,
                         int32_t sync2AMode __unused,
                         af_SyncInfo syncInfo __unused) {
    return 0;
  }
  int32_t SyncAF_setSyncMode(int32_t syncMode);
  int32_t SyncAF_motorRange(af_SyncInfo& sCamInfo);
  int32_t SyncAF_getSyncInfo(af_SyncInfo& sCamInfo);
  int32_t SyncAF_setSyncInfo(int32_t pos, af_SyncInfo& sCamInfo);
  int32_t SyncAF_getMain2CalibPos(af_SyncInfo& sCamInfo);
  int32_t SyncAF_calibPos(af_SyncInfo& sCamInfo);
  uint64_t SyncAF_moveLensSyncAF(int32_t targetPos);
  int32_t updateAFOTPInfo(af_OtpInfo& S2aAF_t);

 private:
  int32_t doAlgoCommand(AlgoCommand_T command);
  uint64_t getTimeStamp_us();
  uint64_t MoveLensTo(int32_t targetPos);
  int32_t getLensInfo(af_LensInfo& a_rLensInfo);
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //                                 member
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 private:
  af_HwInitInput a_sAFHwInitInput;
  af_HwInitOutput a_sAFHwInitOutput;

  int32_t m_i4DgbOneLineLv;
  int32_t m_i4DgbLogLv;
  // MCUDrv*        m_pMcuDrv;
  int32_t m_sensorDev;
  af_SensorDevEnum c_sensorAlgoID;  // af_SensorDevEnum c_sensorDev;
  int32_t m_sensorIdx;
  AlgoCommand_T m_sCommand;
  int32_t motorDisable;
  int32_t motorMFPos;
  int32_t motorMFPosPre;
  int32_t targetPosPre;
  uint64_t m_u8MvLensTS;

  int32_t TGSize_W;
  int32_t TGSize_H;
  int32_t BINSize_W;
  int32_t BINSize_H;

  AFUtilFuncPtr m_util_list;
  char m_log_str[2048];
};

#endif  // AAA_COMMON_AF_MGR_ISP71_AF_CXU_AF_CPU_IMP_H_
