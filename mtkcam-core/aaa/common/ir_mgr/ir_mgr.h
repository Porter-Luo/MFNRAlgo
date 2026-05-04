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
#ifndef AAA_COMMON_IR_MGR_IR_MGR_H_
#define AAA_COMMON_IR_MGR_IR_MGR_H_

#include <dlfcn.h>
#include <fcntl.h>
#include <unistd.h>
#include <sys/prctl.h>
#include <pthread.h>
#include <semaphore.h>
#include <stdint.h>  // int8_t, int32_t, ...
#include <ir_mgr_if.h>
#include <memory>
#include <utility>
#include <thread>
#include <array>
#include <mutex>
#include <vector>
#include "mtkcam-interfaces/utils/debug/Properties.h"
#include "mtkcam-interfaces/utils/std/ULog.h"
#include "mtkcam-interfaces/def/PriorityDefs.h"
#include "mtkcam-interfaces/utils/std/Misc.h"


CAM_ULOG_DECLARE_MODULE_ID(MOD_PHASED_OUT);

#define IR_LOGV(fmt, arg...) CAM_ULOGMV("[%s] " fmt, __FUNCTION__, ##arg)
#define IR_LOGD(fmt, arg...) CAM_ULOGMD("[%s] " fmt, __FUNCTION__, ##arg)
#define IR_LOGI(fmt, arg...) CAM_ULOGMI("[%s] " fmt, __FUNCTION__, ##arg)
#define IR_LOGW(fmt, arg...) CAM_ULOGMW("[%s] " fmt, __FUNCTION__, ##arg)
#define IR_LOGE(fmt, arg...) CAM_ULOGME("[%s] " fmt, __FUNCTION__, ##arg)
#define IR_LOGA(fmt, arg...) CAM_ULOGMA("[%s] " fmt, __FUNCTION__, ##arg)
#define IR_LOGF(fmt, arg...) CAM_ULOGMF("[%s] " fmt, __FUNCTION__, ##arg)

#define IR_LOGV_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      IR_LOGV(__VA_ARGS__);   \
    }                         \
  } while (0)
#define IR_LOGD_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      IR_LOGD(__VA_ARGS__);   \
    }                         \
  } while (0)
#define IR_LOGI_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      IR_LOGI(__VA_ARGS__);   \
    }                         \
  } while (0)
#define IR_LOGW_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      IR_LOGW(__VA_ARGS__);   \
    }                         \
  } while (0)
#define IR_LOGE_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      IR_LOGE(__VA_ARGS__);   \
    }                         \
  } while (0)
#define IR_LOGA_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      IR_LOGA(__VA_ARGS__);   \
    }                         \
  } while (0)
#define IR_LOGF_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      IR_LOGF(__VA_ARGS__);   \
    }                         \
  } while (0)

typedef int32_t (*CustProcess_FUNC)(IR_ProcessEnum_T, void*);


class IrMgr : public IIrMgr {
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //                                 Ctor/Dtor.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 private:
  /*  Copy constructor is disallowed. */
  IrMgr(IrMgr const&);

  /*  Copy-assignment operator is disallowed. */
  IrMgr& operator=(IrMgr const&);

 public:
  explicit IrMgr(int32_t eSensorDev);
  virtual ~IrMgr();

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //                                  Operations.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  static IrMgr& getInstance(int32_t sensor_index);

  // =====Init===== //
  int32_t Init(const struct ir_init_info_t& init_data);
  int32_t Config(const struct ir_config_info_t& config_data);
  int32_t Start(const struct ir_start_info_t& start_data);
  // =====Per-frame===== //
  int32_t SetParam(const struct ir_input_info_t& input_data);
  int32_t DoCalculation(const struct ir_calc_info_t& calc_data);
  int32_t GetInfo(std::vector<uint8_t>* const ir_output);
  // =====Uninit===== //
  int32_t Stop();
  int32_t Uninit();

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Private function
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 private:
  int32_t doIRalgo();
  int32_t updateIR();
  int32_t getLuxInfo();
  int32_t getIRstatus(IR_STATUS_T &result);
  int32_t getISPmode(ISP_MODE_T &result);
  int32_t getIRmode(IR_MODE_T &result);
  int32_t setIRmode(IR_MODE_T input);
  int32_t getSensitivity(int32_t &result);
  int32_t setSensitivity(int32_t input);
  int32_t getIRBWMode(IR_BW_MODE_T &result);
  int32_t setIRBWMode(IR_BW_MODE_T input);
  void createIrCalcThread();
  void destroyIrCalcThread();
  void changeIrCalcThreadSetting();
  static void* onIrCalcThreadLoop(void* arg);

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //                                 member
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 private:
  bool              m_i4AdbControl;
  int32_t           m_i4SensorIdx;
  int32_t           internalAlgoSelect;
  bool              m_ir_supported;
  uint32_t          m_mock_mode;
  IR_MODE_T         m_IR_mode;
  IR_STATUS_T       m_IR_status;
  ISP_MODE_T        m_ISP_mode;
  IR_BW_MODE_T      m_IR_bw_mode;
  int32_t           m_IR_sensitivity;
  bool              m_need_updateIR;
  bool              m_need_doIRalgo;
  bool              m_need_luxInfo;
  int32_t           m_lux_info;
  struct ir_calc_info_t m_IR_calc_info;
  int32_t           m_Fd_IR_CUT;
  int32_t           m_Fd_IR_LED;
  int32_t           m_Fd_Light_Sensor;
  std::thread       m_IrCalcThread;
  std::atomic_flag  m_IrCalcThread_alive;
  std::mutex        mLock;
  bool              m_IrCalcThreadEnd;
  // Customer IR.so
  void*             m_custLibhandle;    // handle of shared library.
  CustProcess_FUNC  m_pfunCustProcess;  // function pointer
};

#endif  // AAA_COMMON_IR_MGR_IR_MGR_H_
