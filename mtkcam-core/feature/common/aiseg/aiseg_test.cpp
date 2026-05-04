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
*     BY OPENING OR USING THIS FILE, BUYER HEREBY UNEQUIVOCALLY ACKNOWLEDGES AND
AGREES
*     THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK SOFTWARE")
RECEIVED
*     FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO BUYER ON AN
"AS-IS" BASIS
*     ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL WARRANTIES, EXPRESS OR
IMPLIED,
*     INCLUDING BUT NOT LIMITED TO THE IMPLIED WARRANTIES OF MERCHANTABILITY,
FITNESS FOR
*     A PARTICULAR PURPOSE OR NONINFRINGEMENT. NEITHER DOES MEDIATEK PROVIDE ANY
WARRANTY
*     WHATSOEVER WITH RESPECT TO THE SOFTWARE OF ANY THIRD PARTY WHICH MAY BE
USED BY,
*     INCORPORATED IN, OR SUPPLIED WITH THE MEDIATEK SOFTWARE, AND BUYER AGREES
TO LOOK
*     ONLY TO SUCH THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO. MEDIATEK
SHALL ALSO
*     NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE RELEASES MADE TO BUYER'S
SPECIFICATION
*     OR TO CONFORM TO A PARTICULAR STANDARD OR OPEN FORUM.
*
*     BUYER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND CUMULATIVE
LIABILITY WITH
*     RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER WILL BE, AT MEDIATEK'S
OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT ISSUE, OR REFUND ANY
SOFTWARE LICENSE
*     FEES OR SERVICE CHARGE PAID BY BUYER TO MEDIATEK FOR SUCH MEDIATEK
SOFTWARE AT ISSUE.
*
*     THE TRANSACTION CONTEMPLATED HEREUNDER SHALL BE CONSTRUED IN ACCORDANCE
WITH THE LAWS
*     OF THE STATE OF CALIFORNIA, USA, EXCLUDING ITS CONFLICT OF LAWS
PRINCIPLES.
************************************************************************************************/
#define LOG_TAG "aiseg_test"

#ifndef ENABLE_MY_LOG
#define ENABLE_MY_LOG (1)
#endif

// Properties
#include <mtkcam-interfaces/utils/debug/Properties.h>

// NVRAM
// #include <nvbuf_util.h>

// fd info
// #include <faces.h>

#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>

// for check MDLA
// #include <fcntl.h>

#include <sys/types.h>
// #define APUSYS_DBGFS_QUEUE_MDLA "/d/apusys_midware/device/mdla/queue"
// #define APUSYS_DBGFS_QUEUE_VPU "/d/apusys_midware/device/vpu/queue"

#include <math.h>
#include <aiseg_test.h>

// #include <mtkcam-interfaces/utils/metadata/client/mtk_metadata_tag.h>

#include <private/aaa_utils.h>

// ulog
#include <mtkcam-interfaces/utils/std/ULog.h>

#include <array>
#include <algorithm>
#include <vector>
#include <utility>
#include <map>
#include <memory>


// db path
// #include "BasicModule/db_Type.h"
// #include "SQLiteModule/sqlitemod_Function.h"


CAM_ULOG_DECLARE_MODULE_ID(MOD_AISEG_BASIC);
/******************************************************************************
 *
 ******************************************************************************/
#define MY_LOGV(fmt, arg...) CAM_ULOGMV("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGD(fmt, arg...) CAM_ULOGMD("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGI(fmt, arg...) CAM_ULOGMI("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGW(fmt, arg...) CAM_ULOGMW("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGE(fmt, arg...) CAM_ULOGME("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGA(fmt, arg...) CAM_ULOGMA("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGF(fmt, arg...) CAM_ULOGMF("[%s] " fmt, __FUNCTION__, ##arg)


#define AISEG_TEST_LOG(fmt, arg...)                                    \
  do {                                                           \
    MY_LOGD(fmt, ##arg); \
  } while (0)

#define AI3A_TEST_LOG_IF(cond, ...)                                      \
  do {                                                              \
    if (cond) {                                               \
      AISEG_TEST_LOG(__VA_ARGS__); \
    }                                                               \
  } while (0)

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
static std::map<int32_t, std::shared_ptr<AisegTest>> g_multiton;
static std::mutex g_multition_lock = {};
/*static int32_t m_cap_init_user = 0;
static std::shared_ptr<NSCam::Utils::SensorProvider> SensorProvider_cap = NULL;
*/

std::shared_ptr<AisegTest> AisegTest::getInstance(int32_t sensor_idx) {
  std::lock_guard<std::mutex> lock(g_multition_lock);
  auto iter = g_multiton.find(sensor_idx);
  if (iter != g_multiton.end()) {
    return iter->second;
  } else {
    g_multiton[sensor_idx] = std::make_unique<AisegTest>(sensor_idx);
    return g_multiton[sensor_idx];
  }
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
AisegTest::AisegTest(MINT32 const i4SensorIndex)
    : m_log(0),
      m_ptr_log(0),
      m_tester_num(0),
      m_query_delay(0) {
  m_sensor_idx = i4SensorIndex;

  m_log = NSCam::Utils::Properties::property_get_int32(
    "vendor.debug.aiseg_log.enable", 0);

  m_ptr_log = NSCam::Utils::Properties::property_get_int32(
    "vendor.debug.aiseg_ptr_log.enable", 0);
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
AisegTest::~AisegTest() {
  AISEG_TEST_LOG("[%d] deconstruct aiseg_test\n",
    m_sensor_idx);
}

int32_t AisegTest::Init(aiseg_test_init_t& init_info) {
  AISEG_TEST_LOG("[%d] init success!", m_sensor_idx);

  return MTRUE;
}

int32_t AisegTest::Uninit(aiseg_test_uninit_t& uninit_info) {
  AISEG_TEST_LOG("[%d] uninit success!", m_sensor_idx);

  return MTRUE;
}

int32_t AisegTest::Start(aiseg_test_start_t& start_info) {
  AISEG_TEST_LOG("[%d] start ", m_sensor_idx);

  // create aiseg container instance
  char user_id[20] = "AISegTest_";
  int32_t n = snprintf(user_id, sizeof(user_id), "AISegTest_%d", 0);
  if (n < 0) {
    AISEG_TEST_LOG("[%d] Fail to snprintf", m_sensor_idx);
  }

  m_container_inst = IAisegContainer::createInstance(
    user_id, IAisegContainer::eAISegContainer_Opt_RW);

  m_container_inst->register_user(user_id);

  // create tester
  m_tester_num = NSCam::Utils::Properties::property_get_int32(
    "vendor.debug.aiseg_test.query_users", 1);
  int32_t query_frame = NSCam::Utils::Properties::property_get_int32(
    "vendor.debug.aiseg_test.query_frame", 2);
  int32_t query_unlock_frame = NSCam::Utils::Properties::property_get_int32(
    "vendor.debug.aiseg_test.query_unlock_frame", 2);
  m_query_delay = NSCam::Utils::Properties::property_get_int32(
    "vendor.debug.aiseg_test.query_delay", 2);

  for (int32_t i = 0; i < m_tester_num; i++) {
    aiseg_tester_t tester = {};
    tester.query_frame = query_frame + i;
    tester.query_unlock_frame = query_unlock_frame + i;
    m_tester.push_back(tester);
  }

  return MTRUE;
}

int32_t AisegTest::Stop(aiseg_test_stop_t& stop_info) {
  AISEG_TEST_LOG("[%d] stop ", m_sensor_idx);

  // query unlock remaining frame
  for (int32_t i = 0; i < m_tester.size(); i++) {
    for (int32_t j = 0; j < m_tester[i].query_req_id.size(); j++) {
      aiseg_con_query_info_t query_con_info = {0};
      query_con_info.sensor_idx = m_sensor_idx;
      query_con_info.request_id = m_tester[i].query_req_id[0];
      m_container_inst->query_unlock(query_con_info);
      m_tester[i].query_req_id.erase(m_tester[i].query_req_id.begin() + 0);
    }
  }

  // container
  char user_id[20] = "AISegTest_";
  int32_t n = snprintf(user_id, sizeof(user_id), "AISegTest_%d", 0);
  if (n < 0) {
    AISEG_TEST_LOG("[%d] Fail to snprintf", m_sensor_idx);
  }

  m_container_inst->unregister_user(user_id);

  // clear tester
  for (int32_t i = 0; i < m_tester.size(); i++) {
    m_tester[i].query_req_id.erase
      (m_tester[i].query_req_id.begin(), m_tester[i].query_req_id.end());
    m_tester[i].query_req_id.shrink_to_fit();
  }
  m_tester.erase(m_tester.begin(), m_tester.end());
  m_tester.shrink_to_fit();

  return MTRUE;
}

int32_t AisegTest::Config(aiseg_test_config_t& config_info) {
  AISEG_TEST_LOG("[%d] config ", m_sensor_idx);

  int32_t p1_enable = NSCam::Utils::Properties::property_get_int32(
    "vendor.debug.aiseg_test.p1_enable", 1);
  int32_t p2_r1_enable = NSCam::Utils::Properties::property_get_int32(
    "vendor.debug.aiseg_test.p2_r1_enable", 1);
  int32_t p2_r3_enable = NSCam::Utils::Properties::property_get_int32(
    "vendor.debug.aiseg_test.p2_r3_enable", 0);
  int32_t buffer_depth = NSCam::Utils::Properties::property_get_int32(
    "vendor.debug.aiseg_test.buffer_depth", DEFAULT_BUF_DEPTH);

  // P1
  config_info.map_setting[AISEG_MAP_P1].enable = p1_enable;

  // P2-R1
  config_info.map_setting[AISEG_MAP_P2_R1].enable = p2_r1_enable;
  config_info.p2_num = (p2_r1_enable == 1) ? (config_info.p2_num + 1) :
    config_info.p2_num;

  // P2-R3
  config_info.map_setting[AISEG_MAP_P2_R3].enable = p2_r3_enable;
  config_info.p2_num = (p2_r3_enable == 1) ? (config_info.p2_num + 1) :
    config_info.p2_num;

  for (int32_t i = 0; i < AISEG_MAP_INDEX_NUM; i++) {
    config_info.map_setting[i].buffer_depth = buffer_depth;
    config_info.map_setting[i].width = 0;
    config_info.map_setting[i].height = 0;
    config_info.map_setting[i].map_width =
      aiseg_map_config[i][AISEG_MAP_CONFIG_WIDTH];
    config_info.map_setting[i].map_height =
      aiseg_map_config[i][AISEG_MAP_CONFIG_WIDTH];
  }

  AISEG_TEST_LOG("[%d]p2_num(%d) [P1] en(%d) buf_depth(%d) map(%dx%d) "
    "[P2_R1] en(%d) buf_depth(%d) map(%dx%d) "
    "[P2_R3] en(%d) buf_depth(%d) map(%dx%d) ",
    m_sensor_idx, config_info.p2_num,
    config_info.map_setting[AISEG_MAP_P1].enable,
    config_info.map_setting[AISEG_MAP_P1].buffer_depth,
    config_info.map_setting[AISEG_MAP_P1].map_width,
    config_info.map_setting[AISEG_MAP_P1].map_height,
    // P2_R1
    config_info.map_setting[AISEG_MAP_P2_R1].enable,
    config_info.map_setting[AISEG_MAP_P2_R1].buffer_depth,
    config_info.map_setting[AISEG_MAP_P2_R1].map_width,
    config_info.map_setting[AISEG_MAP_P2_R1].map_height,
    // P2_R3
    config_info.map_setting[AISEG_MAP_P2_R3].enable,
    config_info.map_setting[AISEG_MAP_P2_R3].buffer_depth,
    config_info.map_setting[AISEG_MAP_P2_R3].map_width,
    config_info.map_setting[AISEG_MAP_P2_R3].map_height);

  return MTRUE;
}

int32_t AisegTest::Process(aiseg_test_process_t& proc_info) {
  AISEG_TEST_LOG("[%d] req_id(%" PRId64 ")  ",
    m_sensor_idx, proc_info.request_id);

  aiseg_test_query_t test_query = {};
  test_query.request_id = proc_info.request_id;
  AisegTest::getInstance(m_sensor_idx)->Query(test_query);
  AisegTest::getInstance(m_sensor_idx)->QueryUnlock(test_query);

  return MTRUE;
}


int32_t AisegTest::Query(aiseg_test_query_t& query_info) {
  aiseg_con_query_info_t query_con_info = {};

  query_con_info.sensor_idx = m_sensor_idx;
  query_con_info.request_id = query_info.request_id & 0x00000000FFFFFFFF;

  if (query_con_info.request_id <= 0)
    return MTRUE;

  for (int32_t i = 0; i < m_tester.size(); i++) {
    if (query_con_info.request_id % m_tester[i].query_frame == 0) {
      aiseg_con_query_out_t query_con_out = {};
      m_container_inst->query_output(query_con_info, query_con_out);
      m_tester[i].query_req_id.push_back(query_con_out.aiseg_output.request_id);
      AISEG_TEST_LOG("[%d] tester[%d] query output req_id(%" PRId64 ") "
        "by req_id(%" PRId64 ") mapsize(%d/%d) ",
        m_sensor_idx, i,
        query_con_out.aiseg_output.request_id,
        query_con_info.request_id,
        query_con_out.aiseg_output.map_width,
        query_con_out.aiseg_output.map_height);
    }
  }

  return MTRUE;
}

int32_t AisegTest::QueryUnlock(aiseg_test_query_t& query_info) {
  int64_t req_id = query_info.request_id & 0x00000000FFFFFFFF;
  for (int32_t i = 0; i < m_tester.size(); i++) {
    if (req_id - (m_tester[i].query_unlock_frame + m_query_delay) <= 0) {
      continue;
    } else {
      if (req_id % m_tester[i].query_unlock_frame == 0) {
        aiseg_con_query_info_t query_con_info = {0};
        query_con_info.sensor_idx = m_sensor_idx;
        if (m_tester[i].query_req_id.size() > 0) {
          query_con_info.request_id = m_tester[i].query_req_id[0];
          m_container_inst->query_unlock(query_con_info);
          m_tester[i].query_req_id.erase(m_tester[i].query_req_id.begin() + 0);
        }
        AISEG_TEST_LOG("[%d] tester[%d] query unlock req_id(%" PRId64 ")",
        m_sensor_idx, i,
        query_con_info.request_id);
      }
    }
  }

  return MTRUE;
}

