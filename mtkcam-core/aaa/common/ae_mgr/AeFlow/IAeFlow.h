/* Copyright Statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein
 * is confidential and proprietary to MediaTek Inc. and/or its licensors.
 * Without the prior written permission of MediaTek inc. and/or its licensors,
 * any reproduction, modification, use or disclosure of MediaTek Software,
 * and information contained herein, in whole or in part, shall be strictly
 * prohibited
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
#ifndef AAA_COMMON_AE_MGR_AEFLOW_IAEFLOW_H_
#define AAA_COMMON_AE_MGR_AEFLOW_IAEFLOW_H_

/* Property & log & Trace */
#include <aaa_trace.h>
#include <mtkcam-interfaces/utils/debug/Properties.h>
#include <mtkcam-interfaces/utils/std/Trace.h>
#include <mtkcam-interfaces/utils/std/ULog.h>

/* AE flow */
#include <ae_mgr/common_types.h>
#include <IAeFlowParams.h>

/* AE algo */
#include <ae_algo_if.h>
#include <ae_pipe_if.h>

/* std */
#include <sys/stat.h>
#include <stdlib.h>
#include <array>
#include <mutex>
#include <memory>

#ifndef ENABLE_MY_LOG
#define ENABLE_MY_LOG (1)
#endif

#ifndef SENSOR_IDX_MAX
#define SENSOR_IDX_MAX (20)
#endif

#ifndef AE_ULOG_MODULE_ID
#define AE_ULOG_MODULE_ID
CAM_ULOG_DECLARE_MODULE_ID(MOD_AE_BASIC);
#endif

template <typename T>
struct INST_T {
  std::once_flag onceFlag;
  std::unique_ptr<T> instance;
};

#define AE_FLOW_LOG(loglevel, ...)   \
  do {                               \
    if (m_i4AELogLevel & loglevel) { \
        AE_FLOW_LOGD(__VA_ARGS__);   \
    }                                \
  } while (0)

#define AE_FLOW_LOGD(fmt, arg...) \
  CAM_ULOGMD("[%d][%s] " fmt, m_i4SensorIdx, __FUNCTION__, ##arg)
#define AE_FLOW_LOGW(fmt, arg...) \
  CAM_ULOGMW("[%d][%s] " fmt, m_i4SensorIdx, __FUNCTION__, ##arg)
#define AE_FLOW_LOGE(fmt, arg...) \
  CAM_ULOGME("[%d][%s] " fmt, m_i4SensorIdx, __FUNCTION__, ##arg)

#define AE_FLOW_LOG_IF(cond, ...) \
  do {                            \
    if ((cond)) {                 \
      AE_FLOW_LOGD(__VA_ARGS__);  \
    }                             \
  } while (0)
#define AE_FLOW_LOGE_IF(cond, ...) \
  do {                             \
    if ((cond)) {                  \
      AE_FLOW_LOGE(__VA_ARGS__);   \
    }                              \
  } while (0)

// using namespace NSIspTuning;

#define PACKAGE_INFO_IN_GROUP(GROUP, UNIT, DATA, dataType, dataEnum) \
  if (GROUP->count == 0)GROUP->group = UNIT;                          \
  UNIT[GROUP->count].header = dataEnum;                              \
  UNIT[GROUP->count].size = sizeof(dataType);                        \
  UNIT[GROUP->count].ptr = &(DATA);                                  \
  GROUP->count++;

#define PACK_INFO_IN_GROUP(GROUP, DATA, dataType, dataEnum) \
  GROUP->group[GROUP->count].header = dataEnum;             \
  GROUP->group[GROUP->count].size = sizeof(dataType);       \
  GROUP->group[GROUP->count].ptr = &(DATA);                 \
  GROUP->count++;

#define CLEAR_GROUP_INFO(GROUP) GROUP->count = 0;

// namespace NS3Av3
// {
class IAeFlow {
 public:
  typedef enum {
    E_AE_FLOW_TYPE_DFT = 0,
  } E_AE_FLOW_TYPE_T;

  static IAeFlow* getInstance(E_AE_FLOW_TYPE_T etype, MINT32 sensor_idx);
  virtual MVOID init(MVOID* input, E_AE_ALGO_TYPE_T algo_type) = 0;
  virtual MVOID uninit() = 0;
  virtual MVOID getInitSetting(MVOID* ae_set_input, MVOID* ae_ext_output) = 0;
  virtual MVOID start(MVOID* input) = 0;
  virtual MVOID stop() = 0;

  virtual MBOOL queryStatus(MUINT32 index) = 0;
  virtual MVOID controltrigger(MUINT32 index, MBOOL btrigger = MFALSE) = 0;
  virtual MBOOL calculateAE(MVOID* input, MVOID* output) = 0;
  virtual MVOID getAEInfoForISP(AE_ALGO_INFO& ae_info,
                                ae_pipe_pf_cust& pipe_cust) = 0;
  virtual MVOID getDebugInfo(AE_ALGO_EXIF* exif_debug_info) = 0;
  virtual MVOID setLastResult2Algo(MVOID* last_result) = 0;
  // protected:
  virtual ~IAeFlow() {}
};
#define MY_INST_AEFLOW INST_T<IAeFlow>
// };
#endif  // AAA_COMMON_AE_MGR_AEFLOW_IAEFLOW_H_
