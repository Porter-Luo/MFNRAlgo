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

#ifndef FEATURE_COMMON_AISEG_AISEG_TEST_H_
#define FEATURE_COMMON_AISEG_AISEG_TEST_H_

#include <pthread.h>
#include <stdlib.h>
#include <string.h>

// #include <aifs_if.h>

// feature db
#include <feature_ctrl_if.h>
#include <aiseg_common.h>

// for NVRAM
#include <nvbuf_util.h>

// Face seg
// #include <faces.h>

#include <semaphore.h>

// for systrace
#include <mtkcam-interfaces/utils/std/Trace.h>

// for sensor
#include <math.h>
#include <mtkcam-interfaces/utils/sys/SensorProvider.h>

// ndd
#include <mtkcam-interfaces/utils/ndd/INdd.h>

#include <sys/mman.h>
#include <sys/stat.h>

#include <sys/system_properties.h>

// P1ggm
#include <p1ggm_if.h>

#include <memory>
#include <vector>

#include <ThreadAiseg.h>
#include "mtkcam-core/feature/aiseg/aiseg_hal.h"

// ME info
// #include "mtkcam-core/feature/sys/MECli.h"


/*
#define AISEG_TRACE_D(fmt, arg...)     \
  do {                                 \
    CAM_TRACE_FMT_BEGIN(fmt, ##arg);   \
  } while (0)

#define AISEG_TRACE_END_D  \
  do {                     \
    CAM_TRACE_FMT_END();   \
  } while (0)


*/

struct aiseg_test_init_t {
};

struct aiseg_test_uninit_t {
};

struct aiseg_test_start_t {
};

struct aiseg_test_stop_t {
};

struct aiseg_test_config_t {
  aiseg_p2_setting_t map_setting[AISEG_MAP_INDEX_NUM];
  int32_t p2_num;
};

struct aiseg_test_process_t {
  int64_t request_id;
  int32_t is_dropframe;
};

struct aiseg_test_query_t {
  int64_t request_id = 0;
};

struct aiseg_tester_t {
  int32_t query_frame;
  int32_t query_unlock_frame;
  std::vector<int64_t> query_req_id;
};


class AisegTest {
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Ctor/Dtor.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  AisegTest(AisegTest const&);
  AisegTest& operator=(AisegTest const&);

 public:
  explicit AisegTest(int32_t const i4SensorIndex);
  ~AisegTest();

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Operations.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  static std::shared_ptr<AisegTest> getInstance(int32_t sensor_idx);
  int32_t Init(aiseg_test_init_t& init_info);
  int32_t Uninit(aiseg_test_uninit_t& uninit_info);
  int32_t Start(aiseg_test_start_t& start_info);
  int32_t Stop(aiseg_test_stop_t& stop_info);
  int32_t Config(aiseg_test_config_t& config_info);
  int32_t Process(aiseg_test_process_t& process_info);
  int32_t Query(aiseg_test_query_t& query_info);
  int32_t QueryUnlock(aiseg_test_query_t& query_info);

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Private function
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  // private:
  // int32_t readAIFeatureDB(const aiseg_db_key_t& db);
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Data member
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 private:
  int32_t m_sensor_idx;
  int32_t m_log;
  int32_t m_ptr_log;
  int32_t m_tester_num;
  int32_t m_query_delay;
  std::vector<aiseg_tester_t> m_tester;

  std::shared_ptr<IAisegContainer> m_container_inst;

 /*
  AITHREAD_CTRL_T aisa_thrd;
  AITHREAD_CTRL_T aiga_thrd;
  AITHREAD_CTRL_T aifs_thrd;
  AITHREAD_CTRL_T aisa_cap;
  int32_t m_i4MasterIdx;
  int32_t m_i4SensorDev;
  
  int32_t m_i4LogLevel;
  int32_t m_i4LogType;
  int32_t m_i4ptr_log;
  */
};

#endif  // FEATURE_COMMON_AISEG_AISEG_TEST_H_
