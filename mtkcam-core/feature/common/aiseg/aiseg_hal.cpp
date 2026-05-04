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
#define LOG_TAG "aiseg_hal"

#ifndef ENABLE_MY_LOG
#define ENABLE_MY_LOG (1)
#endif

// #include "mtkcam-core/feature/aiseg/aiseg_hal.h"
// included in IISP3ADataPool.h

#include <string.h>
#include <aiseg_mgr.h>

// aiseg test
#include <aiseg_test.h>

// aiseg containter
#include <aisegContainer.h>

// properties
#include <mtkcam-interfaces/utils/debug/Properties.h>

// image formate
#include <mtkcam-interfaces/def/ImageFormat.h>

// data pool
#include <mtkcam-core/aaa/aaahal/include/IISP3ADataPool.h>

// ulog
#include <mtkcam-interfaces/utils/std/Log.h>
#include <mtkcam-interfaces/utils/std/ULog.h>

// ndd
// #include <mtkcam-interfaces/utils/ndd/INdd.h>

// db path
#include <mtkcam-interfaces/def/common.h>
#include <isp_tuning/ver1/isp_tuning_custom.h>

#include <map>
#include <memory>
#include <algorithm>
#include <utility>
#include <vector>

// metadata
#include "mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h"
#include "mtkcam-interfaces/utils/metadata/IMetadata.h"
#include "mtkcam-interfaces/utils/metadata/client/mtk_metadata_tag.h"
#include "mtkcam-interfaces/utils/ndd/ndd_autogen_def.h"

// get sensor id by sensor static info
#include "peripheralcontroller/include/IPeripheralController.h"

// static meta (sensor orientation)
// #include <mtkcam-android/utils/metastore/metadataprovider/MetadataProvider.h>


int32_t aiseg_fo_enable = 0;

uint32_t test_histogram[P1GGM_HIST_BIN] = {0};

static int32_t default_dump = 0x66;

static int32_t count = 0;

CAM_ULOG_DECLARE_MODULE_ID(MOD_AISEG_BASIC);
/******************************************************************************
 *
 ******************************************************************************/
typedef enum {
  AISEG_LOG_LV0 = 1,
  AISEG_LOG_LV1 = 2,
  AISEG_LOG_LV2 = 4,
} AISEG_LOG_LEVEL;

#define MY_LOGV(fmt, arg...) CAM_ULOGMV("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGD(fmt, arg...) CAM_ULOGMD("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGI(fmt, arg...) CAM_ULOGMI("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGW(fmt, arg...) CAM_ULOGMW("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGE(fmt, arg...) CAM_ULOGME("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGA(fmt, arg...) CAM_ULOGMA("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGF(fmt, arg...) CAM_ULOGMF("[%s] " fmt, __FUNCTION__, ##arg)

#define AISEG_LOG(fmt, arg...)                                    \
  do {                                                            \
    MY_LOGD(fmt, ##arg);                                          \
  } while (0)

#define AISEG_LOG_IF(cond, ...)                                   \
  do {                                                            \
    if (cond) {                                                   \
      AISEG_LOG(__VA_ARGS__);                                     \
    }                                                             \
  } while (0)

#define AISEG_LOG_LV(level, ...)                                  \
  do {                                                            \
    if (level & m_i4LogLevel) {                                   \
      if (1 == m_i4LogType) {                                     \
        MY_LOGI(__VA_ARGS__);                                     \
      } else {                                                    \
        MY_LOGD(__VA_ARGS__);                                     \
      }                                                           \
     }                                                             \
  } while (0)

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
static std::map<int32_t, std::shared_ptr<AisegHal>> g_multiton;
static std::mutex g_multition_lock = {};

std::shared_ptr<AisegHal> AisegHal::createInstance(int32_t sensor_idx) {
  std::lock_guard<std::mutex> lock(g_multition_lock);
  auto iter = g_multiton.find(sensor_idx);
  if (iter != g_multiton.end()) {
    return iter->second;
  } else {
    g_multiton[sensor_idx] = std::make_unique<AisegHal>(sensor_idx);
    return g_multiton[sensor_idx];
  }
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
AisegHal::AisegHal(int32_t const sensor_idx)
  :m_sensor_idx(sensor_idx),
   m_tg_size_w(0),
   m_tg_size_h(0),
   m_ai3ao_size_w(AISEG_AI3AO_WIDTH),
   m_ai3ao_size_h(AISEG_AI3AO_HEIGHT),
   m_aao_width(0),
   m_aao_height(0),
   m_aao_winnum_x(AAO_WINDOW_NUM_X),
   m_aao_winnum_y(AAO_WINDOW_NUM_Y),
   m_i4log(0),
   m_i4dbg_cat(0),
   m_i4ptr_log(0),
   m_test_mode(0),
   m_ptr_idx(0),
   m_i4LogLevel(AISEG_LOG_LV0),
   m_i4LogType(0),
   m_latest_reqid(0),
   m_dump_count(0),
   m_max_bufdepth(0),
   m_p2_num(0),
   m_container_inst(NULL),
   m_disable_users(0),
   m_i4DumpMapEnable(0),
   m_i4trace_enable(0),
   m_default_buffer_depth(DEFAULT_BUF_DEPTH),
   m_max_depth(0),
   m_malloc_depth(0) {
  memset(&m_ai3ao_crop, 0, sizeof(crop_t));
  memset(&m_mgr_out, 0, sizeof(aiseg_info_t));
  memset(&map_setting, 0, sizeof(aiseg_p2_setting_t) * AISEG_MAP_INDEX_NUM);
  memset(&m_p1ggm_out, 0, sizeof(p1ggm_setting_t));

  m_test_mode = NSCam::Utils::Properties::property_get_int32(
    "vendor.debug.aiseg_test.enable", 0);
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

MBOOL AisegHal::dumpAISeg(char* fileName,
                        char* folderName,
                        void* pBuf,
                        MUINT32 u4Size) {
  FILE* fp = fopen(fileName, "w");
  MINT32 ret = 0;
  if (NULL == fp) {
    CAM_ULOGE(NSCam::Utils::ULog::MOD_AISEG_BASIC,
              "fail to open file to save img: %s", fileName);
    MINT32 err = mkdir(folderName, S_IRWXU | S_IRWXG | S_IRWXO);
    MY_LOGD("err = %d", err);
    return MFALSE;
  } else {
    ret = fwrite(reinterpret_cast<void*>(pBuf), 1, u4Size, fp);
    if (ret == MFALSE)
      MY_LOGD("fwrite err = %d", ret);

    ret = fclose(fp);
    if (ret == 0)
      return MTRUE;
    else
      return MFALSE;
  }
}

int32_t AisegHal::getConfig(aiseg_config_info_t& aiseg_config_info) {
  aiseg_mgr_init_t info = {};
  info.sensor_idx = m_sensor_idx;
  AisegMgr::getInstance(m_sensor_idx)->Init(info);

  aiseg_fo_enable = NSCam::Utils::Properties::property_get_int32(
    "vendor.debug.aiseg.enable", MTKCAM_AISEG_SUPPORT);

  m_ai3ao_size_w = NSCam::Utils::Properties::property_get_int32(
    "vendor.debug.ai3ao.width", AISEG_AI3AO_WIDTH);
  m_ai3ao_size_h = NSCam::Utils::Properties::property_get_int32(
    "vendor.debug.ai3ao.height", AISEG_AI3AO_HEIGHT);

  aiseg_mgr_config_t config_info = {};
  AisegMgr::getInstance(m_sensor_idx)->Config(config_info);

  aiseg_config_info.aiseg_enable = aiseg_fo_enable;
  aiseg_config_info.ai3ao_format = NSCam::eImgFmt_YUY2;
  aiseg_config_info.ai3ao_depth = AISEG_AI3AO_DEPTH;
  aiseg_config_info.ai3ao_width = m_ai3ao_size_w;
  aiseg_config_info.ai3ao_height = m_ai3ao_size_h;
  aiseg_config_info.ai3ao_stride_size = m_ai3ao_size_h * 2;
  aiseg_config_info.p2_map_width = P2_MAP_SIZE_WIDTH;
  aiseg_config_info.p2_map_height = P2_MAP_SIZE_HEIGHT;

  AISEG_LOG_LV(AISEG_LOG_LV1,
    "[%d] enable(%d) ai3ao_size(%d/%d) "
    " p2_map_size(%d/%d) \n",
    m_sensor_idx, aiseg_config_info.aiseg_enable,
    aiseg_config_info.ai3ao_width, aiseg_config_info.ai3ao_height,
    aiseg_config_info.p2_map_width, aiseg_config_info.p2_map_height);

  return 0;
}

int32_t AisegHal::config(aiseg_config_setting_t& aiseg_config_setting) {
  if (m_test_mode) {
    aiseg_test_config_t test_config = {};
    AisegTest::getInstance(m_sensor_idx)->Config(test_config);
    memcpy(map_setting, test_config.map_setting, sizeof(aiseg_p2_setting_t) *
      AISEG_MAP_INDEX_NUM);
    m_p2_num = test_config.p2_num;
  } else {
    if (aiseg_config_setting.r1.enable == 1) {
      map_setting[AISEG_MAP_P2_R1] = aiseg_config_setting.r1;
      map_setting[AISEG_MAP_P2_R1].buffer_depth =
        std::max(map_setting[AISEG_MAP_P2_R1].buffer_depth,
        m_default_buffer_depth);
      if (map_setting[AISEG_MAP_P2_R1].buffer_depth > MAX_BUF_DEPTH)
        map_setting[AISEG_MAP_P2_R1].buffer_depth = MAX_BUF_DEPTH;

      map_setting[AISEG_MAP_P2_R1].map_width =
        aiseg_map_config[AISEG_MAP_P2_R1][AISEG_MAP_CONFIG_WIDTH];
      map_setting[AISEG_MAP_P2_R1].map_height =
        aiseg_map_config[AISEG_MAP_P2_R1][AISEG_MAP_CONFIG_HEIGHT];
    }
    if (aiseg_config_setting.r3.enable == 1) {
      map_setting[AISEG_MAP_P2_R3] = aiseg_config_setting.r3;
      map_setting[AISEG_MAP_P2_R3].buffer_depth =
        std::max(map_setting[AISEG_MAP_P2_R3].buffer_depth,
        m_default_buffer_depth);
      if (map_setting[AISEG_MAP_P2_R3].buffer_depth > MAX_BUF_DEPTH)
        map_setting[AISEG_MAP_P2_R3].buffer_depth = MAX_BUF_DEPTH;

      map_setting[AISEG_MAP_P2_R3].map_width =
        aiseg_map_config[AISEG_MAP_P2_R3][AISEG_MAP_CONFIG_WIDTH];
      map_setting[AISEG_MAP_P2_R3].map_height =
        aiseg_map_config[AISEG_MAP_P2_R3][AISEG_MAP_CONFIG_HEIGHT];
    }
  }
  m_p2_num = 0;
  for (int32_t i = AISEG_MAP_IMAGEBUF; i < AISEG_MAP_INDEX_NUM; i++) {
    if (map_setting[i].enable == 1) {
      m_p2_num++;
    }
  }

  AISEG_LOG_LV(AISEG_LOG_LV1, "[%d][r1] en(%d) buf_depth(%d) size(%d/%d)"
    "[r3] en(%d) buf_depth(%d) size(%d/%d) [map_num]p2(%d)", m_sensor_idx,
    map_setting[AISEG_MAP_P2_R1].enable,
    map_setting[AISEG_MAP_P2_R1].buffer_depth,
    map_setting[AISEG_MAP_P2_R1].width, map_setting[AISEG_MAP_P2_R1].height,
    map_setting[AISEG_MAP_P2_R3].enable,
    map_setting[AISEG_MAP_P2_R3].buffer_depth,
    map_setting[AISEG_MAP_P2_R3].width, map_setting[AISEG_MAP_P2_R3].height,
    m_p2_num);

  return 0;
}

int32_t AisegHal::init(aiseg_init_info_t& aiseg_init_info) {
  aiseg_mgr_init_t info = {};
  info.sensor_idx = aiseg_init_info.sensor_idx;
  AISEG_LOG_LV(AISEG_LOG_LV1, "[%d] ", m_sensor_idx);

  AisegMgr::getInstance(m_sensor_idx)->Init(info);

  return 0;
}

int32_t AisegHal::uninit(aiseg_uninit_info_t& aiseg_uninit_info) {
  aiseg_mgr_uninit_t uninit_info = {};
  AISEG_LOG_LV(AISEG_LOG_LV1, "[%d] ", m_sensor_idx);
  AisegMgr::getInstance(m_sensor_idx)->Uninit(uninit_info);
  return 0;
}

int32_t AisegHal::start(aiseg_start_info_t& aiseg_start_info) {
  // AISeg test
  if (m_test_mode) {
    aiseg_test_start_t test_start = {};
    AisegTest::getInstance(m_sensor_idx)->Start(test_start);
  }

  m_i4log = NSCam::Utils::Properties::property_get_int32(
    "vendor.debug.aiseg_log.enable", 0);

  m_i4ptr_log = NSCam::Utils::Properties::property_get_int32(
    "vendor.debug.aiseg_ptr_log.enable", 0);

  // Log level
  m_i4LogLevel = NSCam::Utils::Properties::property_get_int32(
    "vendor.debug.aiseg_hal.log.level", 0);
  switch (m_i4LogLevel) {
    case 0:
      m_i4LogLevel = AISEG_LOG_LV0 | AISEG_LOG_LV1;
      break;
    case 1:
      m_i4LogLevel = AISEG_LOG_LV1;
      break;
    case 2:
      m_i4LogLevel = AISEG_LOG_LV0 | AISEG_LOG_LV1 | AISEG_LOG_LV2;
      break;
    default:
      m_i4LogLevel = AISEG_LOG_LV0 | AISEG_LOG_LV1 | AISEG_LOG_LV2;
      break;
  }
  // Log type
  m_i4LogType = NSCam::Utils::Properties::property_get_int32(
    "vendor.debug.aiseg_hal.log.type", 0);

  m_i4dbg_cat = NSCam::Utils::Properties::property_get_int32(
    "vendor.autotesttool.enable", 0);

  m_disable_users = NSCam::Utils::Properties::property_get_int32(
    "vendor.debug.aiseg.disable_users", 0);
  m_disable_users = (m_test_mode == 1) ? (1) : m_disable_users;

  m_i4DumpMapEnable = NSCam::Utils::Properties::property_get_int32(
    "vendor.aiseg.dumpMap.enable", 0);

  m_i4trace_enable = NSCam::Utils::Properties::property_get_int32(
    "vendor.ai3a.aaatrace.enable", 0);

  m_default_buffer_depth = NSCam::Utils::Properties::property_get_int32(
    "vendor.debug.aiseg_test.buffer_depth", DEFAULT_BUF_DEPTH);

  m_dump_count = m_dump_count + 1;

#if 0
  for (int32_t i =0 ; i < BUF_DEPTH; i++) {
    m_map_buffer[i] = std::make_shared<aiseg_map_t>();
  }
  m_buf_idx = 0;
#endif
  aiseg_mgr_start_t start_info = {};
  m_tg_size_w = start_info.tg_size_w = aiseg_start_info.tg_size_w;
  m_tg_size_h = start_info.tg_size_h = aiseg_start_info.tg_size_h;
  m_aao_width = 0;
  m_aao_height = 0;

  // get db key
  aiseg_db_key_t db_key = {};
  getDBkey(db_key);
  start_info.db_key = db_key;

  //*** get sensor facing and orientation
#if 0
  IMetadataProvider* pMetadataProvider =
      NSCam::NSMetadataProviderManager::valueFor(m_sensor_idx);
  if (pMetadataProvider) {
    NSCam::IMetadata r_static_meta =
      pMetadataProvider->getMtkStaticCharacteristics();
    NSCam::IMetadata::IEntry entry =
      r_static_meta->entryFor(MTK_SENSOR_INFO_FACING);
    if (!entry.isEmpty()) {
      start_info.sensor_facing = entry.itemAt(0, NSCam::Type2Type<int32_t>());
    }

    entry = r_static_meta->entryFor(MTK_SENSOR_ORIENTATION);
    if (!entry.isEmpty()) {
      start_info.sensor_orientation =
        entry.itemAt(0, NSCam::Type2Type<int32_t>());
    }
  }
#endif

  //*** get AOV
  NSCam::IMetadata* app_meta = aiseg_start_info.app_meta;
  int32_t aov_mode = 0;
  NSCam::IMetadata::IEntry entry =
    app_meta->entryFor(MTK_AOVSERVICE_FEATURE_AOV_MODE);
  if (!entry.isEmpty()) {
    aov_mode = entry.itemAt(0, NSCam::Type2Type<int32_t>());
  }
  start_info.aov_enable= (aov_mode == MTK_AOVSERVICE_FEATURE_AOV_ON);

  start_info.aiseg_listener = aiseg_start_info.aiseg_listener;
  start_info.p2_map_num = m_p2_num;

  AisegMgr::getInstance(m_sensor_idx)->Start(start_info);

  //*** P1GGM default setting
  mtk::hal3a::IISP3ADataPool* pool =
    mtk::hal3a::IISP3ADataPool::GetInstance(m_sensor_idx);
  AisegMgr::getInstance(m_sensor_idx)->getP1GGMSetting(m_p1ggm_out);
  // set p1ggm setting to data pool
  data_aiseg data_aiseg_info = {};
  memcpy(&data_aiseg_info.ggm_table, &m_p1ggm_out,
    sizeof(uint32_t) * P1GGM_HIST_BIN);
  if (pool)
    pool->setLastData(data_aiseg_info);

  //*** get TG size and return ai3ao crop setting to P1 node
  m_tg_size_w = aiseg_start_info.tg_size_w;
  m_tg_size_h = aiseg_start_info.tg_size_h;
  aiseg_start_info.ai3ao_config.width = m_tg_size_w;
  aiseg_start_info.ai3ao_config.height = m_tg_size_h;
  aiseg_start_info.ai3ao_config.x = 0;
  aiseg_start_info.ai3ao_config.y = 0;

  AISEG_LOG_LV(AISEG_LOG_LV1, "[%d] tg_size(%d/%d) slave_fps(%d)"
    "[sensor] facing/ori(%d/%d) [AOV] en(%d) "
    "[dubug] test_mode(%d) disable_users(%d)\n",
    m_sensor_idx, m_tg_size_w, m_tg_size_h, start_info.slave_fps,
    start_info.sensor_facing, start_info.sensor_orientation,
    start_info.aov_enable,
    m_test_mode, m_disable_users);

  // create aiseg container instance
  char user_id[10] = "AISeg_";
  int32_t n = snprintf(user_id, sizeof(user_id), "AISeg_%d", m_sensor_idx);
  if (n < 0) {
    AISEG_LOG("[%d] Fail to snprintf", m_sensor_idx);
  }

  m_container_inst = IAisegContainer::createInstance(
    user_id, IAisegContainer::eAISegContainer_Opt_RW);

  m_container_inst->register_user(user_id);

  map_setting[AISEG_MAP_P1].enable = 1;

  m_malloc_depth = 0;
  // allocate P2 buffer
  for (int32_t i = AISEG_MAP_IMAGEBUF; i < AISEG_MAP_INDEX_NUM; i++) {
    if (map_setting[i].enable == 1) {
      aiseg_buffer_setting_t buf_setting = {};
      buf_setting.map_idx = (aiseg_map_index_t)i;
      buf_setting.buf_size = map_setting[i].map_width *
        map_setting[i].map_height * 2;
      buf_setting.buf_depth = map_setting[i].buffer_depth;
      buf_setting.buf_width = map_setting[i].map_width;
      buf_setting.buf_height = map_setting[i].map_height;
      // m_container_inst->allocate_buffer(buf_setting);
      m_max_depth = std::max(m_max_depth, buf_setting.buf_depth +
                             (start_info.slave_fps * DEFAULT_BUF_DEPTH / 15));
    }
  }

  // allocate P1 buffer
  aiseg_buffer_setting_t buf_setting = {};
  buf_setting.map_idx = AISEG_MAP_P1;
  buf_setting.buf_size =
    aiseg_map_config[AISEG_MAP_P1][AISEG_MAP_CONFIG_WIDTH] *
    aiseg_map_config[AISEG_MAP_P1][AISEG_MAP_CONFIG_HEIGHT] * 2;
  buf_setting.buf_depth = m_max_depth =
    std::max(m_max_depth, m_default_buffer_depth);
  buf_setting.buf_width =
    aiseg_map_config[AISEG_MAP_P1][AISEG_MAP_CONFIG_WIDTH];
  buf_setting.buf_height =
    aiseg_map_config[AISEG_MAP_P1][AISEG_MAP_CONFIG_HEIGHT];
  // m_container_inst->allocate_buffer(buf_setting);

  return 0;
}

int32_t AisegHal::stop(aiseg_stop_info_t& aiseg_stop_info) {
  m_tg_size_w = 0;
  m_tg_size_h = 0;

  aiseg_mgr_stop_t stop_info = {};
  AISEG_LOG_LV(AISEG_LOG_LV1, "[%d] ", m_sensor_idx);
  AisegMgr::getInstance(m_sensor_idx)->Stop(stop_info);

  aiseg_mgr_uninit_t uninit_info = {};
  AisegMgr::getInstance(m_sensor_idx)->Uninit(uninit_info);

  mtk::hal3a::IISP3ADataPool* pool =
    mtk::hal3a::IISP3ADataPool::GetInstance(m_sensor_idx);
  if (pool) {
    pool->clearData(mtk::hal3a::kDataAISEG);
  }
  pool = NULL;

  m_mgr_out.map_sp = NULL;

  // AISeg test
  if (m_test_mode) {
    aiseg_test_stop_t test_stop = {};
    AisegTest::getInstance(m_sensor_idx)->Stop(test_stop);
  }

  // container
  char user_id[10] = "AISeg_";
  int32_t n = snprintf(user_id, sizeof(user_id), "AISeg_%d", m_sensor_idx);
  if (n < 0) {
    AISEG_LOG("[%d] Fail to snprintf", m_sensor_idx);
  }

  m_container_inst->unregister_user(user_id);
  for (int32_t i = 0; i < AISEG_MAP_INDEX_NUM; i++) {
    memset(&map_setting[i], 0, sizeof(aiseg_p2_setting_t));
  }

  m_max_bufdepth = 0;
  m_p2_num = 0;

  return 0;
}

int32_t AisegHal::lightweightReconfig(aiseg_reconfig_info_t& reconfig_info) {
  AISEG_LOG_LV(AISEG_LOG_LV1, "[%d] tg_size(%d/%d)", m_sensor_idx,
    reconfig_info.tg_size_w, reconfig_info.tg_size_h);

  //*** get TG size and return ai3ao crop setting to P1 node
  m_tg_size_w = reconfig_info.tg_size_w;
  m_tg_size_h = reconfig_info.tg_size_h;
  reconfig_info.ai3ao_config.width = m_tg_size_w;
  reconfig_info.ai3ao_config.height = m_tg_size_h;
  reconfig_info.ai3ao_config.x = 0;
  reconfig_info.ai3ao_config.y = 0;
  return 0;
}

int32_t AisegHal::process(aiseg_process_info_t& aiseg_process_info) {
  int32_t ret = 0;

  if (m_test_mode) {
    aiseg_test_process_t proc_info = {};
    proc_info.request_id = aiseg_process_info.ai3ao_info.ai3ao_req_id;
    AisegTest::getInstance(m_sensor_idx)->Process(proc_info);
  }

  if (m_i4trace_enable)
    AISEG_TRACE_D("read_meta");

  // allocate buffer
  if (m_max_depth > 0) {
    m_malloc_depth = m_malloc_depth + 1;
    AISEG_LOG_IF(m_i4log, "[%d]m_max_depth(%d) m_malloc_depth(%d)",
      m_sensor_idx, m_max_depth, m_malloc_depth);
    // allocate P2 buffer
    for (int32_t i = AISEG_MAP_IMAGEBUF; i < AISEG_MAP_INDEX_NUM; i++) {
      if (map_setting[i].enable == 1) {
        aiseg_buffer_setting_t buf_setting = {};
        buf_setting.map_idx = (aiseg_map_index_t)i;
        buf_setting.buf_size = map_setting[i].map_width *
          map_setting[i].map_height * 2;
        buf_setting.buf_depth = m_malloc_depth;
        buf_setting.buf_width = map_setting[i].map_width;
        buf_setting.buf_height = map_setting[i].map_height;
        m_container_inst->allocate_buffer(buf_setting);
      }
    }

    // allocate P1 buffer
    aiseg_buffer_setting_t buf_setting = {};
    buf_setting.map_idx = AISEG_MAP_P1;
    buf_setting.buf_size =
      aiseg_map_config[AISEG_MAP_P1][AISEG_MAP_CONFIG_WIDTH] *
      aiseg_map_config[AISEG_MAP_P1][AISEG_MAP_CONFIG_HEIGHT] * 2;
    buf_setting.buf_depth = m_malloc_depth;
    buf_setting.buf_width =
      aiseg_map_config[AISEG_MAP_P1][AISEG_MAP_CONFIG_WIDTH];
    buf_setting.buf_height =
      aiseg_map_config[AISEG_MAP_P1][AISEG_MAP_CONFIG_HEIGHT];
    m_container_inst->allocate_buffer(buf_setting);

    m_max_depth = m_max_depth - 1;
  }

  //*** read data from metadata
  NSCam::IMetadata* hal_meta = aiseg_process_info.hal_meta;
  NSCam::IMetadata* app_meta = aiseg_process_info.app_meta;

  // max_fps : MTK_CONTROL_AE_TARGET_FPS_RANGE at (1)
  int32_t max_fps = 0;
  NSCam::IMetadata::IEntry entry =
    app_meta->entryFor(MTK_CONTROL_AE_TARGET_FPS_RANGE);
  if (!entry.isEmpty()) {
    max_fps = entry.itemAt(1, NSCam::Type2Type<int32_t>());
  }

  // master idx : MTK_DUALZOOM_REAL_MASTER at (0)
  int32_t master_idx = 0;
  entry =
    hal_meta->entryFor(MTK_DUALZOOM_REAL_MASTER);
  if (!entry.isEmpty()) {
    master_idx = entry.itemAt(0, NSCam::Type2Type<int32_t>());
  }

  //*** read data from data pool
  mtk::hal3a::data_2a data_2a_t = {};
  mtk::hal3a::IISP3ADataPool* pool =
    mtk::hal3a::IISP3ADataPool::GetInstance(m_sensor_idx);
  if (pool) {
    pool->getLastData(&data_2a_t);
  }
  m_aao_width = data_2a_t.stt_isp_info.aao_width;
  m_aao_height = data_2a_t.stt_isp_info.aao_height;

  if (m_i4trace_enable)
    AISEG_TRACE_END_D;

  //*** AISeg calculation
  aiseg_mgr_calc_t calc_info = {};

  calc_info.ai3ao_info.ai3ao_buf = aiseg_process_info.ai3ao_info.ai3ao_buf;
  calc_info.ai3ao_info.ai3ao_req_id =
    aiseg_process_info.ai3ao_info.ai3ao_req_id;
  calc_info.ai3ao_info.ai3ao_fd = aiseg_process_info.ai3ao_info.ai3ao_fd;
  calc_info.sensor_idx = m_sensor_idx;
  calc_info.master_idx = master_idx;
  calc_info.exposure_time =
    data_2a_t.ae_isp_info.isp_data.u8FrameDuration_ns / 1000;
  calc_info.iso = data_2a_t.ae_isp_info.exp_table.table[AE_EXP_MODE_NE_T].iso;
  calc_info.max_fps = max_fps * 1000;
  calc_info.sensor_ori = data_2a_t.ai3a_isp_info.sensor_ori;
  calc_info.sensor_facing = data_2a_t.ai3a_isp_info.facing;
  calc_info.aao_windownum_x = m_aao_winnum_x =
    data_2a_t.stt_isp_info.aao_size_w;
  calc_info.aao_windownum_y = m_aao_winnum_y =
    data_2a_t.stt_isp_info.aao_size_h;
  calc_info.r_avg_sum = data_2a_t.stt_isp_info.r_avg_sum;
  calc_info.gr_avg_sum = data_2a_t.stt_isp_info.gb_avg_sum;
  calc_info.gb_avg_sum = data_2a_t.stt_isp_info.gb_avg_sum;
  calc_info.b_avg_sum = data_2a_t.stt_isp_info.b_avg_sum;
  calc_info.segcache_hit = data_2a_t.ai3a_isp_info.segcache_hit;
  calc_info.motionpixel = data_2a_t.ai3a_isp_info.motionpixel;
  calc_info.me_valid = data_2a_t.ai3a_isp_info.me_valid;

  // Check: calculate or skip
  int32_t is_skip = 0;
  int32_t need_free_buf = 0;
  if (m_i4trace_enable)
    AISEG_TRACE_D("isFrameSkip");
  is_skip = AisegMgr::getInstance(m_sensor_idx)->isFrameSkip(calc_info);
  if (m_i4trace_enable)
    AISEG_TRACE_END_D;

  AISEG_LOG_IF(m_i4log, "[%d]frame is_skip(%d) ", m_sensor_idx, is_skip);

  if (is_skip == 0) {
    // ai3ao size setting
    calc_info.ai3ao_size.width = m_ai3ao_size_w;
    calc_info.ai3ao_size.height = m_ai3ao_size_h;
    calc_info.ai3ao_size.x = 0;
    calc_info.ai3ao_size.y = 0;

    // ai3ao crop setting
    calc_info.ai3ao_crop = m_ai3ao_crop;

    // p1 crop setting
    calAAOCrop(calc_info.p1_crop);

    AISEG_TRACE_D("prepare_buffer");
    aiseg_buffer_info_t buf_info[AISEG_MAP_INDEX_NUM] = {};
    // Prepare P1 output buffer
    buf_info[AISEG_MAP_P1].sensor_idx = m_sensor_idx;
    buf_info[AISEG_MAP_P1].map_idx = AISEG_MAP_P1;
    m_container_inst->get_buffer(buf_info[AISEG_MAP_P1]);
    calc_info.map_sp = buf_info[AISEG_MAP_P1].buf_P1;

    // Prepare P2 map output
    for (int32_t i = AISEG_MAP_IMAGEBUF; i < AISEG_MAP_INDEX_NUM; i++) {
      if (map_setting[i].enable == 1) {
        buf_info[i].sensor_idx = m_sensor_idx;
        buf_info[i].map_idx = (aiseg_map_index_t)i;
        m_container_inst->get_buffer(buf_info[i]);

        calc_info.map_buf[i].enable = 1;
        calc_info.map_buf[i].semantic_buf = buf_info[i].buf_P2;
        calc_info.map_buf[i].map_width = map_setting[i].map_width;
        calc_info.map_buf[i].map_height = map_setting[i].map_height;
        if (i == AISEG_MAP_P2_R1) {
          calc_info.map_buf[i].crop = aiseg_process_info.p2_r1_crop;
        } else if (i == AISEG_MAP_P2_R3) {
          calc_info.map_buf[i].crop = aiseg_process_info.p2_r3_crop;
        } else {
          calc_info.map_buf[i].crop.x = calc_info.map_buf[i].crop.y = 0;
          calc_info.map_buf[i].crop.width = map_setting[i].width;
          calc_info.map_buf[i].crop.height = map_setting[i].height;
        }

        AISEG_LOG_IF(m_i4log, "[%d][calc_info] buf[%d](%#" PRIxPTR ") "
        "map_size(%d/%d) "
        "cvoffset/label(%lu/%lu) crop(%d/%d/%d/%d)",
        m_sensor_idx, i,
        (calc_info.map_buf[i].semantic_buf == NULL) ? (NULL) :
        (calc_info.map_buf[i].semantic_buf->getBufVA(0)),
        calc_info.map_buf[i].map_width, calc_info.map_buf[i].map_height,
        calc_info.map_buf[i].cv_offset, calc_info.map_buf[i].label_offset,
        calc_info.map_buf[i].crop.x, calc_info.map_buf[i].crop.y,
        calc_info.map_buf[i].crop.width, calc_info.map_buf[i].crop.height);

        if (calc_info.map_buf[i].semantic_buf != NULL) {
          AISEG_LOG_IF(m_i4ptr_log, "[%d][calc_info] ptr_use_cnt(%ld)",
          m_sensor_idx, calc_info.map_buf[i].semantic_buf.use_count());
        }
      }
    }
    AISEG_TRACE_END_D;

    AISEG_TRACE_D("AISeg_doCal");
    need_free_buf =
      AisegMgr::getInstance(m_sensor_idx)->DoCalculation(calc_info);
    AISEG_TRACE_END_D;

    if (need_free_buf) {
      for (int32_t i = 0; i < AISEG_MAP_INDEX_NUM; i++) {
        if (map_setting[i].enable == 1) {
          m_container_inst->update_buffer(buf_info[i]);

          if (calc_info.map_buf[i].semantic_buf != NULL) {
            AISEG_LOG_IF(m_i4ptr_log, "[%d][calc_info] after update_buffer: "
              "ptr_use_cnt P2(%ld)",
              m_sensor_idx, calc_info.map_buf[i].semantic_buf.use_count());

            calc_info.map_buf[i].semantic_buf = NULL;
            buf_info[i].buf_P2 = NULL;
          }
          if (calc_info.map_sp != NULL) {
            AISEG_LOG_IF(m_i4ptr_log, "[%d][calc_info] after update_buffer: "
              "ptr_use_cnt P1(%ld)",
              m_sensor_idx, calc_info.map_sp.use_count());
            calc_info.map_sp = NULL;
            buf_info[i].buf_P1 = NULL;
          }
        }
      }
      calc_info.map_sp = NULL;
    }

    //*** P1GGM calculation
    AISEG_TRACE_D("p1ggm");
    p1ggm_input_t p1ggm_input = {};

    memcpy(&p1ggm_input.histogram, &data_2a_t.stt_isp_info.hist_y,
      sizeof(uint32_t) * P1GGM_HIST_BIN);
    p1ggm_input.lv = data_2a_t.ae_isp_info.isp_data.i4LightValue_x10;
    p1ggm_input.ae_stable = data_2a_t.ae_isp_info.isp_data.bAEStable;

    AisegMgr::getInstance(m_sensor_idx)->setP1GGMInfo(p1ggm_input);
    AisegMgr::getInstance(m_sensor_idx)->getP1GGMSetting(m_p1ggm_out);
    AISEG_TRACE_END_D;
  }

  //*** update result to data pool
  // set p1ggm setting to data pool
  data_aiseg data_aiseg_info = {};
  memcpy(&data_aiseg_info.ggm_table, &m_p1ggm_out,
    sizeof(uint32_t) * P1GGM_HIST_BIN);

  // set aiseg output to data pool
  m_mgr_out.map_sp = NULL;
  for (int32_t i = 0; i < AISEG_MAP_INDEX_NUM; i++) {
    m_mgr_out.map_buf[i].semantic_buf = NULL;
  }

  if (m_i4trace_enable)
    AISEG_TRACE_D("get_aiseg_outupt");
  AisegMgr::getInstance(m_sensor_idx)->getAisegOutput(m_mgr_out);

  data_aiseg_info.aiseg_output.is_enabled = m_mgr_out.i4SAenable;
  if (data_aiseg_info.aiseg_output.is_enabled == 1) {
    data_aiseg_info.aiseg_output.request_id = m_mgr_out.u4MagicNum_SA;
    AISEG_LOG_IF(m_i4log, "[%d] u4MagicNum_SA: req_id(req %" PRId64 ")",
      m_sensor_idx, data_aiseg_info.aiseg_output.request_id);
  } else {
    data_aiseg_info.aiseg_output.request_id =
      aiseg_process_info.ai3ao_info.ai3ao_req_id & 0x00000000FFFFFFFF;
    AISEG_LOG_IF(m_i4log, "[%d] ai3ao_req_id: req_id(req %" PRId64 ")",
      m_sensor_idx, data_aiseg_info.aiseg_output.request_id);
  }
  data_aiseg_info.aiseg_output.is_output_valid = m_mgr_out.i4OutputValid;
  data_aiseg_info.aiseg_output.map_width = data_2a_t.stt_isp_info.aao_size_w;
  data_aiseg_info.aiseg_output.map_height = data_2a_t.stt_isp_info.aao_size_h;
  data_aiseg_info.aiseg_output.map_size = m_mgr_out.i4sa_bufsize;
  data_aiseg_info.aiseg_output.map_ptr = std::move(m_mgr_out.map_sp);
  data_aiseg_info.aiseg_output.semantic_class_ver =
    m_mgr_out.semantic_class_ver;
  data_aiseg_info.aiseg_output.person_class_ver = m_mgr_out.person_class_ver;
  data_aiseg_info.aiseg_output.fd_num = m_mgr_out.fd_num;
  memcpy(&data_aiseg_info.aiseg_output.fd_area, &m_mgr_out.fd_area,
    sizeof(aiseg_fd_area_t) * m_mgr_out.fd_num);
  data_aiseg_info.aiseg_output.genderNum = m_mgr_out.genderNum;
  data_aiseg_info.aiseg_output.poseNum = m_mgr_out.poseNum;
  data_aiseg_info.aiseg_output.landmarkNum = m_mgr_out.landmarkNum;

  data_aiseg_info.aiseg_output.ai3ao_crop.x = m_ai3ao_crop.x;
  data_aiseg_info.aiseg_output.ai3ao_crop.y = m_ai3ao_crop.y;
  data_aiseg_info.aiseg_output.ai3ao_crop.width = m_ai3ao_crop.width;
  data_aiseg_info.aiseg_output.ai3ao_crop.height = m_ai3ao_crop.height;
  // aifs
  data_aiseg_info.aiseg_output.fs_req_id = m_mgr_out.u4MagicNum_SA;
  data_aiseg_info.aiseg_output.fs_is_output_valid = m_mgr_out.i4OutputValid;
  data_aiseg_info.aiseg_output.aifs_max_fd_num = AIFA_MAX_FD_SUPPORT;
  data_aiseg_info.aiseg_output.aifs_fd_num = m_mgr_out.fs_count;
  // person detection
  data_aiseg_info.aiseg_output.det_info = m_mgr_out.det_info;

  memcpy(&data_aiseg_info.aiseg_output.fs_info, &m_mgr_out.fs_info,
    sizeof(aifs_fd_info_t) * m_mgr_out.fd_num);

  if (data_aiseg_info.aiseg_output.map_ptr.get() == NULL) {
    data_aiseg_info.aiseg_output.request_id =
      aiseg_process_info.ai3ao_info.ai3ao_req_id & 0x00000000FFFFFFFF;
    data_aiseg_info.aiseg_output.is_output_valid = 0;
    data_aiseg_info.aiseg_output.fs_is_output_valid = 0;
  }

  if (m_i4log) {
    int32_t fd_count = std::min(AISEG_MAX_FD_METER_AREAS, m_mgr_out.fs_count);
    for (int32_t fd_idx = 0; fd_idx < fd_count; fd_idx++) {
    AISEG_LOG("[%d]fs_info[%d] fs_enable(%d) fd_idx(%d) int x/y(%d/%d) "
      "end x/y(%d/%d) w/h(%d/%d)",
      m_sensor_idx, fd_idx,
      data_aiseg_info.aiseg_output.fs_info[fd_idx].fs_enable,
      data_aiseg_info.aiseg_output.fs_info[fd_idx].fd_idx,
      data_aiseg_info.aiseg_output.fs_info[fd_idx].fs_area.crop_int_x,
      data_aiseg_info.aiseg_output.fs_info[fd_idx].fs_area.crop_int_y,
      data_aiseg_info.aiseg_output.fs_info[fd_idx].fs_area.crop_end_x,
      data_aiseg_info.aiseg_output.fs_info[fd_idx].fs_area.crop_end_y,
      data_aiseg_info.aiseg_output.fs_info[fd_idx].fs_area.crop_width,
      data_aiseg_info.aiseg_output.fs_info[fd_idx].fs_area.crop_height);
    }
  }

  // get p2 r1/r3 map output
  for (int32_t i = 0; i < AISEG_MAP_INDEX_NUM; i++) {
    data_aiseg_info.aiseg_output.map_buf[i] = m_mgr_out.map_buf[i];
    data_aiseg_info.aiseg_output.map_buf[i].cv_offset =
      map_setting[i].map_width * map_setting[i].map_height;
    data_aiseg_info.aiseg_output.map_buf[i].label_offset = 0;
    AISEG_LOG_IF(m_i4log, "[%d]map_idx(%d) buf(%#" PRIxPTR ") map_size(%d/%d) "
    "cvoffset/label(%lu/%lu) crop(%d/%d/%d/%d) ver(%d)",
    m_sensor_idx, i,
    (data_aiseg_info.aiseg_output.map_buf[i].semantic_buf == NULL) ? (NULL) :
    (data_aiseg_info.aiseg_output.map_buf[i].semantic_buf->getBufVA(0)),
    data_aiseg_info.aiseg_output.map_buf[i].map_width,
    data_aiseg_info.aiseg_output.map_buf[i].map_height,
    data_aiseg_info.aiseg_output.map_buf[i].cv_offset,
    data_aiseg_info.aiseg_output.map_buf[i].label_offset,
    data_aiseg_info.aiseg_output.map_buf[i].crop.x,
    data_aiseg_info.aiseg_output.map_buf[i].crop.y,
    data_aiseg_info.aiseg_output.map_buf[i].crop.width,
    data_aiseg_info.aiseg_output.map_buf[i].crop.height,
    data_aiseg_info.aiseg_output.map_buf[i].semantic_class_ver);
  }
  if (m_i4trace_enable)
    AISEG_TRACE_END_D;

  int32_t log_idx1 = AISEG_MAP_P2_R1;
  int32_t log_idx2 = AISEG_MAP_P2_R3;

  AISEG_LOG_LV(AISEG_LOG_LV1,
    "[%d] req_id(req %" PRId64 ") en(%d) is_output_valid(%d) "
    "map w/h(%d/%d) map_size(%d)"
    "semantic_map(%p) ver(%d)"
    "person_map(%p) ver(%d) "
    "[fd] num(%d) genderNum(%d) poseNum(%d) landmarkNum(%d) "
    "fd_area left [0/1/2/3](%d/%d/%d/%d) "
    "[person detect]det_count(%d) class_ver(%d) det_area[0]%d/%d/%d/%d/%d/%d "
    "[ai3ao crop] x/y(%d/%d/) w/h(%d/%d) "
    "[aifs] fs_req_id(req %#lx) fs_is_output_valid(%d) aifs_fd_num(%d) "
    "[fs_info][0] fs_enable(%d) fd_idx(%d) int x/y(%d/%d) end x/y(%d/%d) "
    "w/h(%d/%d) [1/2/3] w(%d/%d/%d) map_ptr_object(%p) "
    "[p2_r1_map] buf(%#" PRIxPTR ") crop(%d/%d/%d/%d) size(%d/%d) "
    "cv/label(%lu/%lu) ver(%d)"
    "[p2_r3_map] buf(%#" PRIxPTR ") crop(%d/%d/%d/%d) size(%d/%d) "
    "cv/label(%lu/%lu) ver(%d) [map_ndd] valid_size(%d/%d)\n",
    m_sensor_idx,
    data_aiseg_info.aiseg_output.request_id,
    data_aiseg_info.aiseg_output.is_enabled,
    data_aiseg_info.aiseg_output.is_output_valid,
    data_aiseg_info.aiseg_output.map_width,
    data_aiseg_info.aiseg_output.map_height,
    data_aiseg_info.aiseg_output.map_size,
    data_aiseg_info.aiseg_output.map_ptr->semantic_map,
    data_aiseg_info.aiseg_output.semantic_class_ver,
    data_aiseg_info.aiseg_output.map_ptr->person_map,
    data_aiseg_info.aiseg_output.person_class_ver,
    // fd
    data_aiseg_info.aiseg_output.fd_num,
    data_aiseg_info.aiseg_output.genderNum,
    data_aiseg_info.aiseg_output.poseNum,
    data_aiseg_info.aiseg_output.landmarkNum,
    data_aiseg_info.aiseg_output.fd_area[0].left,
    data_aiseg_info.aiseg_output.fd_area[1].left,
    data_aiseg_info.aiseg_output.fd_area[2].left,
    data_aiseg_info.aiseg_output.fd_area[3].left,
    // person detection
    data_aiseg_info.aiseg_output.det_info.detect_count,
    data_aiseg_info.aiseg_output.det_info.class_ver,
    data_aiseg_info.aiseg_output.det_info.det_area[0].left,
    data_aiseg_info.aiseg_output.det_info.det_area[0].top,
    data_aiseg_info.aiseg_output.det_info.det_area[0].right,
    data_aiseg_info.aiseg_output.det_info.det_area[0].bottom,
    data_aiseg_info.aiseg_output.det_info.det_area[0].score,
    data_aiseg_info.aiseg_output.det_info.det_area[0].type,
    // ai3ao crop
    data_aiseg_info.aiseg_output.ai3ao_crop.x,
    data_aiseg_info.aiseg_output.ai3ao_crop.y,
    data_aiseg_info.aiseg_output.ai3ao_crop.width,
    data_aiseg_info.aiseg_output.ai3ao_crop.height,
    // aifs
    data_aiseg_info.aiseg_output.fs_req_id,
    data_aiseg_info.aiseg_output.fs_is_output_valid,
    data_aiseg_info.aiseg_output.aifs_fd_num,
    data_aiseg_info.aiseg_output.fs_info[0].fs_enable,
    data_aiseg_info.aiseg_output.fs_info[0].fd_idx,
    data_aiseg_info.aiseg_output.fs_info[0].fs_area.crop_int_x,
    data_aiseg_info.aiseg_output.fs_info[0].fs_area.crop_int_y,
    data_aiseg_info.aiseg_output.fs_info[0].fs_area.crop_end_x,
    data_aiseg_info.aiseg_output.fs_info[0].fs_area.crop_end_y,
    data_aiseg_info.aiseg_output.fs_info[0].fs_area.crop_width,
    data_aiseg_info.aiseg_output.fs_info[0].fs_area.crop_height,
    data_aiseg_info.aiseg_output.fs_info[1].fs_area.crop_width,
    data_aiseg_info.aiseg_output.fs_info[2].fs_area.crop_width,
    data_aiseg_info.aiseg_output.fs_info[3].fs_area.crop_width,
    data_aiseg_info.aiseg_output.map_ptr.get(),
    (data_aiseg_info.aiseg_output.map_buf[log_idx1].semantic_buf == NULL) ?
    (NULL) :
    (data_aiseg_info.aiseg_output.map_buf[log_idx1].semantic_buf->getBufVA(0)),
    data_aiseg_info.aiseg_output.map_buf[log_idx1].crop.x,
    data_aiseg_info.aiseg_output.map_buf[log_idx1].crop.y,
    data_aiseg_info.aiseg_output.map_buf[log_idx1].crop.width,
    data_aiseg_info.aiseg_output.map_buf[log_idx1].crop.height,
    data_aiseg_info.aiseg_output.map_buf[log_idx1].map_width,
    data_aiseg_info.aiseg_output.map_buf[log_idx1].map_height,
    data_aiseg_info.aiseg_output.map_buf[log_idx1].cv_offset,
    data_aiseg_info.aiseg_output.map_buf[log_idx1].label_offset,
    data_aiseg_info.aiseg_output.map_buf[log_idx1].semantic_class_ver,
    (data_aiseg_info.aiseg_output.map_buf[log_idx2].semantic_buf == NULL) ?
    (NULL) :
    (data_aiseg_info.aiseg_output.map_buf[log_idx2].semantic_buf->getBufVA(0)),
    data_aiseg_info.aiseg_output.map_buf[log_idx2].crop.x,
    data_aiseg_info.aiseg_output.map_buf[log_idx2].crop.y,
    data_aiseg_info.aiseg_output.map_buf[log_idx2].crop.width,
    data_aiseg_info.aiseg_output.map_buf[log_idx2].crop.height,
    data_aiseg_info.aiseg_output.map_buf[log_idx2].map_width,
    data_aiseg_info.aiseg_output.map_buf[log_idx2].map_height,
    data_aiseg_info.aiseg_output.map_buf[log_idx2].cv_offset,
    data_aiseg_info.aiseg_output.map_buf[log_idx2].label_offset,
    data_aiseg_info.aiseg_output.map_buf[log_idx2].semantic_class_ver,
    m_mgr_out.map_ndd[log_idx1].buf_size,
    m_mgr_out.map_ndd[log_idx2].buf_size);

  if (m_i4dbg_cat) {
    AISEG_LOG_LV(AISEG_LOG_LV1,
    "[CAT][AWB] sensor_index:%d output_enable:%d is_output_valid:%d "
    "output_map_w:%d output_map_h:%d output_map_size:%d "
    "semantic_map:%d semantic_ver:%d "
    "person_map:%d person_ver:%d "
    "fd_num:%d genderNum:%d poseNum:%d landmarkNum:%d "
    "fd_area_0:%d fd_area_1:%d fd_area_2:%d fd_area_3:%d "
    "out_ai3ao_x:%d out_ai3ao_y:%d out_ai3ao_w:%d out_ai3ao_h:%d ",
    m_sensor_idx,
    data_aiseg_info.aiseg_output.is_enabled,
    data_aiseg_info.aiseg_output.is_output_valid,
    data_aiseg_info.aiseg_output.map_width,
    data_aiseg_info.aiseg_output.map_height,
    data_aiseg_info.aiseg_output.map_size,
    (data_aiseg_info.aiseg_output.map_ptr->semantic_map == NULL) ? 0 : 1,
    data_aiseg_info.aiseg_output.semantic_class_ver,
    (data_aiseg_info.aiseg_output.map_ptr->person_map == NULL) ? 0 : 1,
    data_aiseg_info.aiseg_output.person_class_ver,
    // fd
    data_aiseg_info.aiseg_output.fd_num,
    data_aiseg_info.aiseg_output.genderNum,
    data_aiseg_info.aiseg_output.poseNum,
    data_aiseg_info.aiseg_output.landmarkNum,
    data_aiseg_info.aiseg_output.fd_area[0].left,
    data_aiseg_info.aiseg_output.fd_area[1].left,
    data_aiseg_info.aiseg_output.fd_area[2].left,
    data_aiseg_info.aiseg_output.fd_area[3].left,
    // ai3ao crop
    data_aiseg_info.aiseg_output.ai3ao_crop.x,
    data_aiseg_info.aiseg_output.ai3ao_crop.y,
    data_aiseg_info.aiseg_output.ai3ao_crop.width,
    data_aiseg_info.aiseg_output.ai3ao_crop.height);
  }

  // dump aiseg semantic map
  int32_t frame_id = m_mgr_out.u4MagicNum_SA;
  void* ret_ptr = NULL;
  if (m_i4DumpMapEnable) {
    char fileName[64];
    char folderName[64];
    MINT32 size;
    size = m_mgr_out.semantic_ndd.buf_size;
    AISEG_LOG(
      "[%s()] dump size = %d\n", __FUNCTION__, size);
    ret_ptr = strncpy(folderName, "/data/vendor/camera_dump/map", 64);

    ret = snprintf(fileName, sizeof(fileName),
      "/data/vendor/camera_dump/map/sa_ndd_out_%d_%d.raw", m_dump_count,
       frame_id);
    if ((ret > 0) && ret_ptr) {
       if (dumpAISeg(fileName, folderName,
           reinterpret_cast<void*>(m_mgr_out.semantic_ndd.buf), size)) {
          AISEG_LOG(
          "[%s()][dump map] %s\n", __FUNCTION__, fileName);
       }
    }
  }
  // dump aiseg person map
  if (m_i4DumpMapEnable) {
    char fileName[64];
    char folderName[64];
    MINT32 size;
    size = m_mgr_out.person_ndd.buf_size;
    AISEG_LOG(
      "[%s()] dump size = %d\n", __FUNCTION__, size);
    ret_ptr = strncpy(folderName, "/data/vendor/camera_dump/map", 64);
        if (ret == 0)
      AISEG_LOG("[%s()]strncpy error\n", __FUNCTION__);
    ret = snprintf(fileName, sizeof(fileName),
      "/data/vendor/camera_dump/map/sa_map2_out_%d_%d.raw", m_dump_count,
       frame_id);
    if ((ret > 0) && ret_ptr) {
       if (dumpAISeg(fileName, folderName,
           reinterpret_cast<void*>(m_mgr_out.person_ndd.buf), size)) {
          AISEG_LOG(
          "[%s()][dump map2] %s\n", __FUNCTION__, fileName);
       }
    }
  }

  // dump p2 map ndd
  if (m_i4DumpMapEnable) {
    for (int32_t i = 0; i < AISEG_MAP_INDEX_NUM; i++) {
      MINT32 size;
      size = m_mgr_out.map_ndd[i].buf_size;
      if (size == 0)
        break;

      char fileName[64];
      char folderName[64];
      AISEG_LOG(
        "[%s()] dump size = %d\n", __FUNCTION__, size);
      ret_ptr = strncpy(folderName, "/data/vendor/camera_dump/map", 64);
      ret = snprintf(fileName, sizeof(fileName),
        "/data/vendor/camera_dump/map/map_ndd_idx%d_%d_%" PRId64 ".raw",
        i, m_dump_count, m_mgr_out.u4MagicNum_SA);
      if ((ret > 0) && ret_ptr) {
        if (dumpAISeg(fileName, folderName,
          reinterpret_cast<void*>(m_mgr_out.map_ndd[i].buf), size)) {
          AISEG_LOG(
          "[%s()][dump p2 map ndd](%d) %s\n", __FUNCTION__, i, fileName);
        }
      }
    }
  }

  // ndd dump
  dumpResult(*hal_meta, m_mgr_out);

  // update aiseg output container
  if ((m_mgr_out.u4MagicNum_SA > 0) &&
      (m_latest_reqid != m_mgr_out.u4MagicNum_SA)) {
    m_latest_reqid = m_mgr_out.u4MagicNum_SA;

    m_container_inst->update_output(m_sensor_idx,
      data_aiseg_info.aiseg_output);

    // clear map buf shared_ptr
    for (int32_t i = 0; i < AISEG_MAP_INDEX_NUM; i++) {
      if (data_aiseg_info.aiseg_output.map_buf[i].semantic_buf != NULL) {
        AISEG_LOG_IF(m_i4log, "[%d][end of process] map_buf[%d] "
          "ptr_use_cnt(%ld)", m_sensor_idx, i,
          data_aiseg_info.aiseg_output.map_buf[i].semantic_buf.use_count());
      }
      m_mgr_out.map_buf[i].semantic_buf = NULL;
      data_aiseg_info.aiseg_output.map_buf[i].semantic_buf = NULL;
    }
  } else {
    // clear map buf shared_ptr
    for (int32_t i = 0; i < AISEG_MAP_INDEX_NUM; i++) {
      if (data_aiseg_info.aiseg_output.map_buf[i].semantic_buf != NULL) {
        AISEG_LOG_IF(m_i4log, "[%d][end of process] map_buf[%d] "
          "ptr_use_cnt(%ld)", m_sensor_idx, i,
          data_aiseg_info.aiseg_output.map_buf[i].semantic_buf.use_count());
      }
      m_mgr_out.map_buf[i].semantic_buf = NULL;
      data_aiseg_info.aiseg_output.map_buf[i].semantic_buf = NULL;
    }
    AISEG_LOG_IF(m_i4log, "[%d] No update by req_id(%#lx) m_p2_num(%d)",
      m_sensor_idx, m_latest_reqid, m_p2_num);
  }

  if (m_disable_users == 0) {
    if (m_i4trace_enable)
      AISEG_TRACE_D("aiseg_setData");
    AISEG_LOG_IF(m_i4log, "[%d] set to datapool: req_id(req %" PRId64 ")"
      "en(%d) output_valid(%d)",
      m_sensor_idx, data_aiseg_info.aiseg_output.request_id,
      data_aiseg_info.aiseg_output.is_enabled,
      data_aiseg_info.aiseg_output.is_output_valid);

    pool->setData(data_aiseg_info.aiseg_output.request_id, data_aiseg_info);
    if (m_i4trace_enable)
      AISEG_TRACE_END_D;
  } else {
    AISEG_LOG_IF(m_i4log, "[%d] disable_users", m_sensor_idx);
  }

  return 0;
}

int32_t AisegHal::queryAi3aoCrop(crop_t& crop) {
  // set full FOV for ai3ao setting
  crop.x = 0;
  crop.y = 0;
  crop.width = m_tg_size_w;
  crop.height = m_tg_size_h;

  m_ai3ao_crop = crop;

  AISEG_LOG_IF(m_i4log, "[%d] crop setting w/h(%d/%d) x/y(%d/%d)",
    m_sensor_idx, crop.width, crop.height, crop.x, crop.y);

  return 0;
}

int32_t AisegHal::calAAOCrop(crop_t& crop) {
  // AI3AO crop info to align HW_AAO FOV
  int32_t pitch = 0;
  int32_t qbin_ratio = 0;
  crop_t aao_crop = {};

  if ((m_aao_width ==0 ) || (m_aao_height == 0) ||
      (m_aao_winnum_x == 0) || (m_aao_winnum_y == 0)) {
    return 0;
  }

  qbin_ratio = m_tg_size_w / m_aao_width;

  pitch = m_aao_width / m_aao_winnum_x;
  aao_crop.x = ((m_aao_width -
    (pitch * m_aao_winnum_x)) / 2) * qbin_ratio;
  aao_crop.width = pitch * m_aao_winnum_x * qbin_ratio;

  pitch = m_aao_height / m_aao_winnum_y;
  aao_crop.y = (m_aao_height -
    (pitch * m_aao_winnum_y)) / 2;
  aao_crop.height = pitch * m_aao_winnum_y;

  // crop setting should be <= tg size
  if ((aao_crop.width == 0) ||
      ((aao_crop.x + aao_crop.width) > m_tg_size_w)) {
    AISEG_LOG_IF(m_i4log, "[%d] change ai3ao crop x/w: (%d/%d)->(%d/%d)",
      m_sensor_idx,
      aao_crop.x, aao_crop.width,
      0, m_tg_size_w);

    aao_crop.x = 0;
    aao_crop.width = m_tg_size_w;
  }

  if ((aao_crop.height == 0) ||
      ((aao_crop.y + aao_crop.height) > m_tg_size_h)) {
    AISEG_LOG_IF(m_i4log, "[%d] change ai3ao crop y/h: (%d/%d)->(%d/%d)",
      m_sensor_idx,
      aao_crop.y, aao_crop.height,
      0, m_tg_size_h);

    aao_crop.y = 0;
    aao_crop.height = m_tg_size_h;
  }

  crop = aao_crop;

  AISEG_LOG_IF(m_i4log, "[%d] crop setting w/h(%d/%d) x/y(%d/%d) tg(%d/%d) "
    "aao(%d/%d)",
    m_sensor_idx,
    crop.width, crop.height, crop.x, crop.y,
    m_tg_size_w, m_tg_size_h, m_aao_width, m_aao_height);
  return 0;
}

int32_t AisegHal::queryOutput(aiseg_query_info_t& aiseg_query_info) {
  return 0;
}

bool AisegHal::isEnabled() {
  int32_t enable_setting = 0;
  aiseg_fo_enable = NSCam::Utils::Properties::property_get_int32(
    "vendor.debug.aiseg.enable", MTKCAM_AISEG_SUPPORT);

  enable_setting = aiseg_fo_enable ||
    (AisegMgr::getInstance(m_sensor_idx)->isEnabled());

  AISEG_LOG("[%d] enable_setting(%d)", m_sensor_idx, enable_setting);

  return static_cast<bool>(enable_setting);
}

int32_t AisegHal::processCap(aiseg_process_cap_in_t& cap_in,
  aiseg_process_cap_out_t& cap_out) {
  aiseg_mgr_calc_t cap_info = {};

  cap_out.frame_id = cap_in.frame_id;

  // get db key
  getDBkey(cap_info.db_key);

#if 0
  if (cap_out.semantic_map != NULL) {
    memset(cap_out.semantic_map.map_ptr, 0, mgr_out.i4sa_bufsize);
  }
  if (cap_out.person_map.map_ptr != NULL) {
    memset(cap_out.person_map.map_ptr, 0, mgr_out.i4sa_bufsize);
  }
#else
  cap_info.aao_windownum_x = CAP_MAP_SIZE_WIDTH;
  cap_info.aao_windownum_y = CAP_MAP_SIZE_HEIGHT;
  cap_info.ai3ao_size.width = CAP_YUV_SIZE_WIDTH;
  cap_info.ai3ao_size.height = CAP_YUV_SIZE_HEIGHT;
  cap_info.ai3ao_size.x = 0;
  cap_info.ai3ao_size.y = 0;
  cap_info.yuv = cap_in.yuv;
  cap_info.yuv_fd = cap_in.yuv_fd;
  cap_info.semantic_map = cap_out.semantic_map.map_ptr;
  cap_info.person_map = cap_out.person_map.map_ptr;
  AisegMgr::getInstance(m_sensor_idx)->doAISegCap(cap_info);
  cap_out.semantic_map.cv_offset = CAP_MAP_SIZE_WIDTH * CAP_MAP_SIZE_HEIGHT;
  cap_out.semantic_map.label_offset = 0;
  cap_out.person_map.cv_offset = CAP_MAP_SIZE_WIDTH * CAP_MAP_SIZE_HEIGHT;
  cap_out.person_map.label_offset = 0;
#endif

  AISEG_LOG(
    "[%d][yuv] buf(%p) fd(%d) [map_buf] semantic(%p) person(%p) "
    "[aao_windownum] x/y(%d/%d) "
    "[ai3ao_size] x/y(%d/%d) w/h(%d/%d)\n",
    m_sensor_idx, cap_info.yuv, cap_info.yuv_fd,
    cap_info.semantic_map, cap_info.person_map,
    cap_info.aao_windownum_x, cap_info.aao_windownum_y,
    cap_info.ai3ao_size.x, cap_info.ai3ao_size.y,
    cap_info.ai3ao_size.width, cap_info.ai3ao_size.height);

  int32_t m_i4DumpMapEnable = NSCam::Utils::Properties::property_get_int32(
    "vendor.aiseg.cap.dumpMap.enable", 0);

  // dump aiseg map
  if (m_i4DumpMapEnable) {
    static MUINT32 count = 0;
    char fileName[64];
    char folderName[64];
    int32_t size = 0;
    int32_t ret = 0;
    void* ret_ptr = NULL;

    size = CAP_MAP_SIZE_WIDTH * CAP_MAP_SIZE_HEIGHT * 2;
    AISEG_LOG(
      "[%s()] dump size = %d\n", __FUNCTION__, size);
    ret_ptr = strncpy(folderName, "/data/vendor/camera_dump/map", 64);
    ret = snprintf(fileName, sizeof(fileName),
      "/data/vendor/camera_dump/map/sa_cap_map_out_%d.raw", count++);
    if ((ret > 0) && ret_ptr) {
       if (dumpAISeg(fileName, folderName,
           reinterpret_cast<void*>(cap_info.semantic_map), size)) {
          AISEG_LOG(
          "[%s()][dump map] %s\n", __FUNCTION__, fileName);
       }
    }
  }
  return 0;
}

int32_t AisegHal::processCap_init(aiseg_init_cap_in_t& cap_in,
  aiseg_init_cap_out_t& cap_out) {
  aiseg_mgr_calc_t cap_info = {};
  int32_t ret = 0;

  cap_info.aao_windownum_x = CAP_MAP_SIZE_WIDTH;
  cap_info.aao_windownum_y = CAP_MAP_SIZE_HEIGHT;
  cap_info.ai3ao_size.width = CAP_YUV_SIZE_WIDTH;
  cap_info.ai3ao_size.height = CAP_YUV_SIZE_HEIGHT;
  cap_info.ai3ao_size.x = 0;
  cap_info.ai3ao_size.y = 0;
  cap_info.buf_size = CAP_MAP_SIZE_WIDTH * CAP_MAP_SIZE_HEIGHT * CAP_MAP_NUM;

  // get db key
  int32_t ret_db = getDBkey(cap_info.db_key);

  if (ret_db == 1) {
    cap_out.aiseg_param = NULL;
    ret = -1;
  } else {
    cap_out.aiseg_param =
      AisegMgr::getInstance(m_sensor_idx)->doAISegCap_init(cap_info);

    ret = (cap_out.aiseg_param != NULL) ? (0) : (-1);
  }

  MY_LOGD(
    "[%d] aiseg_param(%p) ret(%d) [aao_windownum] x/y(%d/%d) "
    "[ai3ao_size] x/y(%d/%d) w/h(%d/%d)\n",
    m_sensor_idx, cap_out.aiseg_param, ret,
    cap_info.aao_windownum_x, cap_info.aao_windownum_y,
    cap_info.ai3ao_size.x, cap_info.ai3ao_size.y,
    cap_info.ai3ao_size.width, cap_info.ai3ao_size.height);

  return ret;  // 0: init success, -1: init fail
}

int32_t AisegHal::processCap_run(aiseg_process_cap_in_t& cap_in,
  aiseg_process_cap_out_t& cap_out) {
  //*** read data from data pool
  mtk::hal3a::data_2a data_2a_t = {};
  mtk::hal3a::IISP3ADataPool* pool =
    mtk::hal3a::IISP3ADataPool::GetInstance(cap_in.sensor_idx);
  if (pool) {
    pool->getLastData(&data_2a_t);
  }

  aiseg_mgr_calc_t cap_info = {};
  int32_t ret = 0;
  cap_out.frame_id = cap_in.frame_id;

  cap_info.aiseg_param = cap_in.aiseg_param;
  cap_info.aao_windownum_x = CAP_MAP_SIZE_WIDTH;
  cap_info.aao_windownum_y = CAP_MAP_SIZE_HEIGHT;
  cap_info.ai3ao_size.width = CAP_YUV_SIZE_WIDTH;
  cap_info.ai3ao_size.height = CAP_YUV_SIZE_HEIGHT;
  cap_info.ai3ao_size.x = 0;
  cap_info.ai3ao_size.y = 0;
  cap_info.yuv = cap_in.yuv;
  cap_info.yuv_fd = cap_in.yuv_fd;
  cap_info.semantic_map = cap_out.semantic_map.map_ptr;
  cap_info.person_map = cap_out.person_map.map_ptr;
  cap_info.buf_size = CAP_MAP_SIZE_WIDTH * CAP_MAP_SIZE_HEIGHT * CAP_MAP_NUM;
  cap_info.yuv_crop = cap_in.yuv_crop;

  // sensor orientation
  cap_info.sensor_ori = data_2a_t.ai3a_isp_info.sensor_ori;
  cap_info.sensor_facing = data_2a_t.ai3a_isp_info.facing;

  AisegMgr::getInstance(cap_in.sensor_idx)->doAISegCap_run(cap_info);

  cap_out.semantic_map.class_ver = cap_info.semantic_class_ver;
  cap_out.semantic_map.cv_offset = CAP_MAP_SIZE_WIDTH * CAP_MAP_SIZE_HEIGHT;
  cap_out.semantic_map.label_offset = 0;
  cap_out.person_map.class_ver = cap_info.person_class_ver;
  cap_out.person_map.cv_offset = CAP_MAP_SIZE_WIDTH * CAP_MAP_SIZE_HEIGHT;
  cap_out.person_map.label_offset = 0;

  cap_out.det_info = cap_info.det_info;

  AISEG_LOG(
    "[%d] real_sensor_idx[%d] aiseg_param(%p) [yuv] buf(%p) fd(%d) "
    "crop(%d/%d/%d/%d)"
    "[map_buf] semantic(%p) ver(%d) person(%p) ver(%d) buf_size(%d) "
    "[offset] cv/label(%lu/%lu)"
    "[aao_windownum] x/y(%d/%d) "
    "[ai3ao_size] x/y(%d/%d) w/h(%d/%d) "
    "[person detect]det_count(%d) class_ver(%d) det_area[0]%d/%d/%d/%d/%d/%d ",
    m_sensor_idx, cap_in.sensor_idx, cap_info.aiseg_param,
    cap_info.yuv, cap_info.yuv_fd,
    cap_info.yuv_crop.p.x, cap_info.yuv_crop.p.y,
    cap_info.yuv_crop.s.w, cap_info.yuv_crop.s.h,
    cap_info.semantic_map, cap_out.semantic_map.class_ver,
    cap_info.person_map, cap_out.person_map.class_ver,
    cap_info.buf_size,
    cap_out.semantic_map.cv_offset, cap_out.semantic_map.label_offset,
    cap_info.aao_windownum_x, cap_info.aao_windownum_y,
    cap_info.ai3ao_size.x, cap_info.ai3ao_size.y,
    cap_info.ai3ao_size.width, cap_info.ai3ao_size.height,
    // person detection
    cap_out.det_info.detect_count,
    cap_out.det_info.class_ver,
    cap_out.det_info.det_area[0].left,
    cap_out.det_info.det_area[0].top,
    cap_out.det_info.det_area[0].right,
    cap_out.det_info.det_area[0].bottom,
    cap_out.det_info.det_area[0].score,
    cap_out.det_info.det_area[0].type);

  int32_t m_i4DumpCapEnable = NSCam::Utils::Properties::property_get_int32(
    "vendor.ai3a.dumpCap.enable", 0);

  // dump aiseg semantic map
  if (m_i4DumpCapEnable) {
    static MUINT32 count = 0;
    char fileName[64];
    char folderName[64];
    int32_t size;
    void* ret_ptr = NULL;
    size = CAP_MAP_SIZE_WIDTH * CAP_MAP_SIZE_HEIGHT * CAP_MAP_NUM;
    AISEG_LOG(
      "[%s()] dump size = %d\n", __FUNCTION__, size);
    ret_ptr = strncpy(folderName, "/data/vendor/camera_dump/map", 64);
    ret = snprintf(fileName, sizeof(fileName),
      "/data/vendor/camera_dump/map/sa_cap_map_out_%d.raw", count++);
    if ((ret > 0) && ret_ptr) {
      if (dumpAISeg(fileName, folderName,
        reinterpret_cast<void*>(cap_info.semantic_map), size)) {
        AISEG_LOG(
          "[%s()][dump map] %s\n", __FUNCTION__, fileName);
      }
    }
  }

  // dump person map
  if (m_i4DumpCapEnable) {
    static MUINT32 count = 0;
    char fileName[64];
    char folderName[64];
    int32_t size;
    void* ret_ptr = NULL;
    size = CAP_MAP_SIZE_WIDTH * CAP_MAP_SIZE_HEIGHT * CAP_MAP_NUM;
    AISEG_LOG(
      "[%s()] dump size = %d\n", __FUNCTION__, size);
      ret_ptr = strncpy(folderName, "/data/vendor/camera_dump/map", 64);
      ret = snprintf(fileName, sizeof(fileName),
        "/data/vendor/camera_dump/map/sa_cap_map2_out_%d.raw", count++);
    if ((ret > 0) && ret_ptr) {
      if (dumpAISeg(fileName, folderName,
        reinterpret_cast<void*>(cap_info.person_map), size)) {
          AISEG_LOG(
          "[%s()][dump map] %s\n", __FUNCTION__, fileName);
        }
    }
  }

  // ndd dump
  NSCam::TuningUtils::INdd* ndd = NSCam::TuningUtils::INdd::getInstance();

  if (ndd == NULL)
    AISEG_LOG("[%d] ndd is NULL\n", m_sensor_idx);

  if (ndd && ndd->is_enable_ndd()) {
    AISEG_LOG("[%d] ndd_enable(%d)\n", m_sensor_idx, ndd->is_enable_ndd());
    // update input
    NSCam::TuningUtils::NddData ndd_data;
    NSCam::TuningUtils::eCategory category;
    ndd->query_ndd_info(cap_in.hal_meta, category, ndd_data);
    ndd_data.stage = EStage_P1;
    ndd_data.sensorId =
      static_cast<NSCam::TuningUtils::eSensorId>(cap_in.sensor_idx);
    ndd_data.version = 9;

    // dump AISA data
    if (cap_info.semantic_map_ndd != NULL) {
      if (ndd->is_enable_dump(ndd_data, category,
        NSCam::TuningUtils::eModule::kAISA)) {
          ndd->submit_request(category, NSCam::TuningUtils::eModule::kAISA,
            ndd_data, cap_info.semantic_map_ndd, cap_info.cap_ndd_size);

        AISEG_LOG("[%d] dump aisa data buf(%p) size(%d)\n", cap_in.sensor_idx,
          cap_info.semantic_map_ndd, cap_info.cap_ndd_size);
      }
    } else {
      ndd->submit_request(category, NSCam::TuningUtils::eModule::kAISA,
        ndd_data, &default_dump, sizeof(default_dump));

      AISEG_LOG("[%d] dump aisa is NULL: dump default buf(%p) size(%lu)\n",
        cap_in.sensor_idx, &default_dump, sizeof(default_dump));
    }

    // dump AIFA data - person map
    if (cap_info.person_map_ndd != NULL) {
      if (ndd->is_enable_dump(ndd_data, category,
        NSCam::TuningUtils::eModule::kAIFA)) {
          ndd->submit_request(category, NSCam::TuningUtils::eModule::kAIFA,
            ndd_data, cap_info.person_map_ndd, cap_info.cap_ndd_size);

        AISEG_LOG("[%d] dump aifa data buf(%p) size(%d)\n", cap_in.sensor_idx,
          cap_info.person_map_ndd, cap_info.cap_ndd_size);
      }
    } else {
      ndd->submit_request(category, NSCam::TuningUtils::eModule::kAIFA,
        ndd_data, &default_dump, sizeof(default_dump));

      AISEG_LOG("[%d] dump aifa is NULL: dump default buf(%p) size(%lu)\n",
        cap_in.sensor_idx, &default_dump, sizeof(default_dump));
    }
  }
  return 0;
}

int32_t AisegHal::processCap_deinit(aiseg_deinit_cap_in_t& cap_in,
  aiseg_deinit_cap_out_t& cap_out) {
  aiseg_mgr_calc_t cap_info = {};

  cap_info.aiseg_param = cap_in.aiseg_param;
  AISEG_LOG("[%d]aiseg_param(%p)\n", m_sensor_idx, cap_in.aiseg_param);

  AisegMgr::getInstance(m_sensor_idx)->doAISegCap_deinit(cap_info);
  return 0;
}

int32_t AisegHal::queryCap(query_cap_in_t& cap_in, query_cap_out_t& cap_out) {
  int32_t enable_setting = 0;
  aiseg_fo_enable = NSCam::Utils::Properties::property_get_int32(
    "vendor.debug.aiseg.enable", MTKCAM_AISEG_SUPPORT);

  enable_setting = aiseg_fo_enable;

  cap_out.enable = enable_setting;
  cap_out.yuv_width = CAP_YUV_SIZE_WIDTH;
  cap_out.yuv_height = CAP_YUV_SIZE_HEIGHT;
  cap_out.map_width = CAP_MAP_SIZE_WIDTH;
  cap_out.map_height = CAP_MAP_SIZE_HEIGHT;
  cap_out.map_size =
    CAP_MAP_SIZE_WIDTH * CAP_MAP_SIZE_HEIGHT * CAP_MAP_NUM;

  AISEG_LOG("[%d] enable_setting(%d) - aiseg_fo(%d)"
    " [Size] yuv(%d/%d) map(%d/%d) map_size(%d)",
    m_sensor_idx, enable_setting, aiseg_fo_enable,
    cap_out.yuv_width, cap_out.yuv_height,
    cap_out.map_width, cap_out.map_height, cap_out.map_size);

  return enable_setting;
}

int32_t AisegHal::dumpResult(NSCam::IMetadata& hal_meta,
                                 aiseg_info_t& result) {
  NSCam::TuningUtils::INdd* ndd = NSCam::TuningUtils::INdd::getInstance();

  if (ndd == NULL)
    AISEG_LOG("[%d] ndd is NULL\n", m_sensor_idx);

  if (ndd && ndd->is_enable_ndd()) {
    // update input
    NSCam::TuningUtils::NddData ndd_data;
    NSCam::TuningUtils::eCategory category;
    ndd->query_ndd_info(hal_meta, category, ndd_data);
    ndd_data.stage = EStage_P1;
    ndd_data.sensorId =
      static_cast<NSCam::TuningUtils::eSensorId>(m_sensor_idx);
    AISEG_LOG("[%d] ndd_enable(%d) category(%d)\n",
      m_sensor_idx, ndd->is_enable_ndd(), category);

    //*** P1 NDD
    ndd_data.version = 1;
    // dump AISA data
    if (result.semantic_ndd.buf != NULL) {
      if (ndd->is_enable_dump(ndd_data, category,
        NSCam::TuningUtils::eModule::kAISA)) {
          ndd->push_buffer(category,
          NSCam::TuningUtils::eModule::kAISA, ndd_data,
          result.semantic_ndd.buf, result.semantic_ndd.buf_size, hal_meta);

        AISEG_LOG("[%d] dump aisa data buf(%p) size(%d)\n", m_sensor_idx,
          result.semantic_ndd.buf, result.semantic_ndd.buf_size);
      }
    } else {
      ndd->push_buffer(category,
          NSCam::TuningUtils::eModule::kAISA, ndd_data,
          &default_dump, sizeof(default_dump), hal_meta);
      AISEG_LOG("[%d] dump aisa is NULL \n", m_sensor_idx);
    }

    // dump AIFA data
    if (result.person_ndd.buf != NULL) {
      if (ndd->is_enable_dump(ndd_data, category,
        NSCam::TuningUtils::eModule::kAIFA)) {
        ndd->push_buffer(category,
          NSCam::TuningUtils::eModule::kAIFA, ndd_data,
          result.person_ndd.buf, result.person_ndd.buf_size, hal_meta);

        AISEG_LOG("[%d] dump aifa data buf(%p) size(%d)\n", m_sensor_idx,
          result.person_ndd.buf, result.person_ndd.buf_size);
      }
    } else {
        ndd->push_buffer(category,
          NSCam::TuningUtils::eModule::kAIFA, ndd_data,
          &default_dump, sizeof(default_dump), hal_meta);
      AISEG_LOG("[%d] dump aifa is NULL\n", m_sensor_idx);
    }

    //*** P2 NDD
    for (int32_t i = 0; i < AISEG_MAP_INDEX_NUM; i++) {
      NSCam::TuningUtils::NddData ndd_data_p2;
      NSCam::TuningUtils::eCategory category;
      ndd->query_ndd_info(hal_meta, category, ndd_data_p2);
      ndd_data_p2.stage = EStage_P1;
      ndd_data_p2.sensorId =
        static_cast<NSCam::TuningUtils::eSensorId>(m_sensor_idx);
      ndd_data_p2.version = 2 + i;

      if (result.map_ndd[i].buf != NULL) {
        if ((ndd->is_enable_dump(ndd_data_p2, category,
          NSCam::TuningUtils::eModule::kAISA)) &&
           (category == NSCam::TuningUtils::eCategory::kSTREAMING)) {
            ndd->submit_request(category, NSCam::TuningUtils::eModule::kAISA,
            ndd_data_p2, result.map_ndd[i].buf, result.map_ndd[i].buf_size);

            MY_LOGD("[%d] dump P2 aisa idx(%d) ver(%d) buf(%p) size(%d)\n",
              m_sensor_idx, i, ndd_data_p2.version,
              result.map_ndd[i].buf, result.map_ndd[i].buf_size);
         }
       } else {
         MY_LOGD("[%d] dump P2 aisa idx(%d) ver(%d) is NULL\n",
           m_sensor_idx, i, ndd_data_p2.version);
       }
    }
  }
  return 0;
}

int32_t AisegHal::setFDinfo(void* faces) {
  if ((m_tg_size_w > 0) && (m_tg_size_h > 0)) {
    AisegMgr::getInstance(m_sensor_idx)->setFDInfo
      (faces, m_tg_size_w, m_tg_size_h);
  } else {
    MY_LOGD("[%d] Skip! m_tg_size_w(%d) m_tg_size_h(%d)\n",
      m_sensor_idx, m_tg_size_w, m_tg_size_h);
  }

  return 0;
}

int32_t AisegHal::suspend() {
  AisegMgr::getInstance(m_sensor_idx)->suspend();

  // clear buffer
  aiseg_clear_t clear_info = {};
  clear_info.sensor_idx = m_sensor_idx;
  m_container_inst->clear_buffer(clear_info);
  return 0;
}

int32_t AisegHal::resume() {
  return 0;
}

int32_t AisegHal::queryInfo(
  aiseg_info_in_t& info_in, aiseg_info_out_t& info_out) {
  // enable
  int32_t enable_setting = 0;
  aiseg_fo_enable = NSCam::Utils::Properties::property_get_int32(
    "vendor.debug.aiseg.enable", MTKCAM_AISEG_SUPPORT);

  enable_setting = aiseg_fo_enable &&
    (AisegMgr::getInstance(m_sensor_idx)->isEnabled() && (!m_test_mode));
  info_out.enable = static_cast<bool>(enable_setting);

  // map_index for output container
  info_out.p2_map_index = AISEG_MAP_NOT_SUPPORT;

  if ((info_in.p2_size.w == 0) && (info_in.p2_size.h == 0)) {
      info_out.p2_map_index = AISEG_MAP_P1;
  } else {
    for (int32_t i = 0; i < AISEG_MAP_INDEX_NUM; i++) {
      if ((map_setting[i].enable == 1) &&
        (info_in.p2_size.w == map_setting[i].width) &&
        (info_in.p2_size.h == map_setting[i].height)) {
        info_out.p2_map_index = (aiseg_map_index_t)i;
        break;
      }
    }
  }

  AISEG_LOG("[%d][in]size(%d/%d) [out]enable(%d) map_index(%d)",
    m_sensor_idx,
    info_in.p2_size.w, info_in.p2_size.h,
    info_out.enable, info_out.p2_map_index);

  return 0;
}

int32_t AisegHal::getDBkey(aiseg_db_key_t &db_key) {
  std::array<mtk::hal3a::SensorStaticInfo,
           kMaxSensorCnt> sensor_static_info_array;
  std::shared_ptr<mtk::hal3a::IPeripheralController> peripheral_ctrl;
  mtk::hal3a::SensorStaticInfo staticInfo;

  // db path
  db_key.db_path = IspTuningCustom::GET_CAMERA_DB_PATH();

  // get sensor id
  peripheral_ctrl =
    mtk::hal3a::IPeripheralController::GetInstance(m_sensor_idx);

  if (peripheral_ctrl == NULL) {
    MY_LOGE("m_peripheral_ctrl is NULL!");
    return 1;
  }

  peripheral_ctrl->NotifyEvent(
    mtk::hal3a::IPeripheralController::kGetSensorStaticInfo,
    (intptr_t)(&sensor_static_info_array), 0, 0, 0);
  staticInfo = sensor_static_info_array.at(m_sensor_idx);

  // get db key from datapool
  CAM_IDX_QRY_COMB_ISP7 qry_db_key = {};
  mtk::hal3a::data_2a data_2a_t = {};
  mtk::hal3a::IISP3ADataPool* pool =
  mtk::hal3a::IISP3ADataPool::GetInstance(m_sensor_idx);
  if (pool) {
    pool->getLastData(&data_2a_t);
  }
  qry_db_key = data_2a_t.mapping_info;

  db_key.db_sensor_id = staticInfo.sensor_id;
  db_key.db_action = qry_db_key.eAction;
  db_key.db_project = qry_db_key.eProject;
  db_key.db_sensor_mode = qry_db_key.eSensorMode;
  db_key.db_custom_00 = qry_db_key.eCustom;
  db_key.db_app = qry_db_key.eApp;
  db_key.db_camera_module = qry_db_key.eCameraModule;
  db_key.db_sensor_feature = qry_db_key.eSensorFeature;
  db_key.db_custom_feature = qry_db_key.eCustomFeature;
  db_key.db_custom_feature2 = qry_db_key.eCustomFeature2;
  db_key.db_app_size = 0;
  db_key.db_feature = qry_db_key.eFeature;
  db_key.db_YUVSize = qry_db_key.eYUVSize;
  db_key.db_FPS = qry_db_key.eFPS;

  AISEG_LOG(
    "[%d][DB_key] sensor_id(0x%x) action(%d) project(%d) "
    "sensor_mode(%d) custom_00(%d) app(%d) "
    "cameramodule(%d) sensorfeature(%d) "
    "customfeature(%d) customfeature2(%d) feature(%d) YUVSize(%d) FPS(%d)\n",
    m_sensor_idx,
    db_key.db_sensor_id, db_key.db_action, db_key.db_project,
    db_key.db_sensor_mode, db_key.db_custom_00, db_key.db_app,
    db_key.db_camera_module, db_key.db_sensor_feature,
    db_key.db_custom_feature, db_key.db_custom_feature2, db_key.db_feature,
    db_key.db_YUVSize, db_key.db_FPS);

  return 0;
}

