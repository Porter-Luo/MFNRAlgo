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
#ifndef AAA_COMMON_AF_MGR_ISP71_AF_CXU_AF_CXU_IF_H_
#define AAA_COMMON_AF_MGR_ISP71_AF_CXU_AF_CXU_IF_H_
extern "C" {
#include <af_algo_if.h>
}
// #include <af_define.h>
// #include "../af_mgr_if.h"
#include <af_mgr_if.h>
// #include <isp_config/af_config.h> /* AF config */
#include <af_cxu/af_cxu_param.h>

/**
 * @brief AF manager class
 */
class IAfCxU {
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //                                 Ctor/Dtor.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 private:
  /*  Copy constructor is disallowed. */
  IAfCxU(IAfCxU const&);
  /*  Copy-assignment operator is disallowed. */
  IAfCxU& operator=(IAfCxU const&);

 public:
  IAfCxU() {}
  virtual ~IAfCxU() {}

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //                                  Operations.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  /**
   * @Brief :
   *          Get AF manager instance.
   * @Param :
   *          [ in] i4SensorDev - sensor devices.
   * @Return:
   *          [out] return instance.
   */
  static IAfCxU* getInstance(int32_t sensorDev, int32_t sensorIdx);

  virtual int32_t init(int32_t sensorDev,
                       int32_t sensorIdx,
                       const AFUtilFuncPtr& func_ptr);
  virtual int32_t config(ConfigAFInput_T& configInput,
                         ConfigAFOutput_T& configOutput);
  virtual int32_t start(StartAFInput_T& StartInput,
                        StartAFOutput_T& StartOutput);

  virtual int32_t stop(af_LensInfo& LensInfo);
  virtual int32_t uninit();

  virtual int32_t doAF(DoAFInput_T& afInput,
                       DoAFOutput_T& afOutput,
                       const void* afoBuf);
  virtual int32_t updateOutput(DoAFOutput_T& afOutput);

  virtual int32_t updateNVRAM(StartAFInput_T& input, StartAFOutput_T& output);
  virtual int32_t updateTuningInfo(AFTuningInfo_T& inTuningInfo,
                                   AFTuningSet_T* outTuningSet);
  virtual int32_t getDebugInfo(AF_DEBUG_INFO_T& rAFDebugInfo);
  virtual int32_t getPdBlocks(af_GetPdBlockInputV2 pdBlockInut,
                              af_GetPdBlockOutputV2& pdBlockOutput);
  virtual int32_t isCCUAF();

  virtual int32_t resume();
  virtual int32_t suspend();
  virtual int32_t abort();

  virtual int32_t SyncAF_process(int32_t slaveDevCCU,
                                 int32_t slaveIdxCCU,
                                 int32_t sync2AMode,
                                 af_SyncInfo syncInfo);
  virtual int32_t SyncAF_getSensorInfoForCCU(int32_t& slaveDevCCU,
                                             int32_t& slaveIdx);
  virtual int32_t SyncAF_setSyncMode(int32_t syncMode);
  virtual int32_t SyncAF_motorRange(af_SyncInfo& sCamInfo);
  virtual int32_t SyncAF_getSyncInfo(af_SyncInfo& sCamInfo);
  virtual int32_t SyncAF_setSyncInfo(int32_t pos, af_SyncInfo& sCamInfo);
  virtual int32_t SyncAF_getMain2CalibPos(af_SyncInfo& sCamInfo);
  virtual int32_t SyncAF_calibPos(af_SyncInfo& sCamInfo);
  virtual uint64_t SyncAF_moveLensSyncAF(int32_t targetPos);
  virtual int32_t updateAFOTPInfo(af_OtpInfo& S2aAF_t);

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //                                 member
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
};

#endif  // AAA_COMMON_AF_MGR_ISP71_AF_CXU_AF_CXU_IF_H_
