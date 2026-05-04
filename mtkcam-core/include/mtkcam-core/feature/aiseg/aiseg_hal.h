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

#ifndef INCLUDE_MTKCAM_CORE_FEATURE_AISEG_AISEG_HAL_H_
#define INCLUDE_MTKCAM_CORE_FEATURE_AISEG_AISEG_HAL_H_

/**
 * @file aiseg_hal.h
 * @brief AISEG hal interface
 */
#include <stdint.h>

// ImageFormat
#include <mtkcam-interfaces/def/ImageFormat.h>

// shared_ptr
#include <memory>

#include <array>

// metadata
#include "mtkcam-interfaces/utils/metadata/IMetadata.h"

#include "../../../../feature/common/aiseg/aiseg_common.h"

// aiseg containter
#include "../../../../feature/common/aiseg/IAisegContainer.h"

struct aiseg_config_info_t {
  int32_t aiseg_enable = 0;
  NSCam::EImageFormat ai3ao_format;
  int32_t ai3ao_depth = 0;
  int32_t ai3ao_width = 0;
  int32_t ai3ao_height = 0;
  int32_t ai3ao_stride_size = 0;
  int32_t p2_map_width = 0;
  int32_t p2_map_height = 0;
};

struct aiseg_init_info_t {
  int32_t sensor_idx = 0;
};

struct aiseg_uninit_info_t {
};

struct aiseg_p2_setting_t {
  bool enable = 0;
  int32_t buffer_depth = 0;
  int32_t width = 0;
  int32_t height = 0;
  int32_t map_width = 0;
  int32_t map_height = 0;
};

struct aiseg_config_setting_t {
  aiseg_p2_setting_t r1;
  aiseg_p2_setting_t r3;
};

struct aiseg_start_info_t {
  crop_t ai3ao_config;  //  return ai3ao config to p1 node
  NSCam::IMetadata* hal_meta = NULL;
  NSCam::IMetadata* app_meta = NULL;
  IAisegListener* aiseg_listener = NULL;
  int32_t tg_size_w = 0;
  int32_t tg_size_h = 0;
};

struct aiseg_stop_info_t {
};

struct aiseg_reconfig_info_t {
  crop_t ai3ao_config;  //  return ai3ao config to p1 node
  NSCam::IMetadata* hal_meta = NULL;
  NSCam::IMetadata* app_meta = NULL;
  int32_t tg_size_w = 0;
  int32_t tg_size_h = 0;
};

struct aiseg_process_info_t {
  ai3ao_buf_info_t ai3ao_info;
  crop_t p2_crop;   // will be removed
  crop_t p2_r1_crop;
  crop_t p2_r3_crop;
  NSCam::IMetadata* hal_meta = NULL;
  NSCam::IMetadata* app_meta = NULL;
};

struct aiseg_result_t {
  int64_t req_id = 0;
  NSCam::IMetadata* hal_meta = NULL;
  NSCam::IMetadata* app_meta = NULL;
};

struct aiseg_query_info_t {
  int32_t request_id = 0;
  aiseg_output_t aiseg_output;
};

struct aiseg_init_cap_in_t {
};

struct aiseg_init_cap_out_t {
  void* aiseg_param = NULL;
};

struct aiseg_process_cap_in_t {
  int32_t sensor_idx = 0;  // real sensor index
  void* aiseg_param = NULL;   // model param
  int64_t frame_id = 0;    // capture frame id
  int32_t yuv_fd = 0;      // DMA fd
  unsigned char* yuv = NULL;  // yuv420 8bit from TR_AISEG output
  NSCam::IMetadata& hal_meta;  // for NDD dump
  NSCam::MRect yuv_crop;  // yuv crop setting in tg domain
};

struct map_t {
  unsigned char* map_ptr = NULL;  //  map buffer address
  int32_t class_ver = 0;       //  class version
  size_t cv_offset = 0;        // confidence start address in map
  size_t label_offset = 0;     // label start address in map
};

struct aiseg_process_cap_out_t {
  int64_t frame_id = 0;    // capture frame id
  map_t semantic_map;  // size is map_size in query_cap_out_t
  map_t person_map;    // size is map_size in query_cap_out_t
  // person detection
  aiseg_detinfo_t det_info;  // detection area in tg domain
};

struct aiseg_deinit_cap_in_t {
  void* aiseg_param = NULL;
};

struct aiseg_deinit_cap_out_t {
};

struct query_cap_in_t {
  int32_t iso = 0;         // current iso
};

struct query_cap_out_t {
  bool enable = 0;         // segmentation enable or not
  int32_t yuv_width = 0;   // capture input yuv width
  int32_t yuv_height = 0;  // capture input yuv height
  int32_t map_width = 0;   // capture output map width
  int32_t map_height = 0;  // capture output map height
  int32_t map_size = 0;    // capture output map size
};

struct aiseg_info_in_t {
  NSCam::MSize p2_size;  // p2 size to query if r1 or r3
};

struct aiseg_info_out_t {
  bool enable = 0;                     // segmentation enable or not
  aiseg_map_index_t p2_map_index;  // index for r1 r3 output container
};

// for data pool
struct data_aiseg {
  aiseg_output_t aiseg_output;  // aiseg output for 3A/ISP data pool
  uint32_t ggm_table[256] = {0};      // ggm setting for ai3ao path
};

class AisegHal {
  // +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Ctor/Dtor.
  // +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 private:
  AisegHal(AisegHal const&);
  AisegHal& operator=(AisegHal const&);

 public:
  explicit AisegHal(int32_t const sensor_idx);
  ~AisegHal() {}

  // +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Operations.
  // +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  static std::shared_ptr<AisegHal> createInstance(int32_t sensor_idx);
  static AisegHal& getInstance(int32_t sensor_idx);
  int32_t getConfig(aiseg_config_info_t& aiseg_config_info);
  int32_t config(aiseg_config_setting_t& aiseg_config_setting);
  int32_t init(aiseg_init_info_t& aiseg_init_info);
  int32_t uninit(aiseg_uninit_info_t& aiseg_uninit_info);
  int32_t start(aiseg_start_info_t& aiseg_start_info);
  int32_t stop(aiseg_stop_info_t& aiseg_stop_info);
  int32_t lightweightReconfig(aiseg_reconfig_info_t& reconfig_info);
  int32_t process(aiseg_process_info_t& aiseg_process_info);
  int32_t queryAi3aoCrop(crop_t& crop);
  int32_t calAAOCrop(crop_t& crop);
  int32_t queryOutput(aiseg_query_info_t& aiseg_query_info);
  bool isEnabled();
  MBOOL dumpAISeg(char* fileName, char* folderName, void* pBuf, MUINT32 u4Size);
  int32_t suspend();
  int32_t resume();
  int32_t queryInfo(aiseg_info_in_t& info_in, aiseg_info_out_t& info_out);
  int32_t getDBkey(aiseg_db_key_t& db_key);

  /*** Calculate AISeg map for capture  ***/
  int32_t processCap(aiseg_process_cap_in_t& cap_in,
    aiseg_process_cap_out_t& cap_out);
  int32_t queryCap(query_cap_in_t& cap_in, query_cap_out_t& cap_out);
  int32_t processCap_init(aiseg_init_cap_in_t& cap_in,
    aiseg_init_cap_out_t& cap_out);
  int32_t processCap_run(aiseg_process_cap_in_t& cap_in,
    aiseg_process_cap_out_t& cap_out);
  int32_t processCap_deinit(aiseg_deinit_cap_in_t& cap_in,
    aiseg_deinit_cap_out_t& cap_out);
  int32_t dumpResult(NSCam::IMetadata& hal_meta, aiseg_info_t& result);
  int32_t setFDinfo(void* faces);

  // +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Data member
  // +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 private:
  int32_t m_sensor_idx;
  int32_t m_tg_size_w;
  int32_t m_tg_size_h;
  crop_t m_ai3ao_crop;
  int32_t m_ai3ao_size_w;
  int32_t m_ai3ao_size_h;
  uint32_t m_aao_width;
  uint32_t m_aao_height;
  uint32_t m_aao_winnum_x;
  uint32_t m_aao_winnum_y;
  aiseg_info_t m_mgr_out;
  int32_t m_i4log;
  int32_t m_i4dbg_cat;
#if 0
  std::array<std::shared_ptr<aiseg_map_t>, BUF_DEPTH> m_map_buffer;
  int32_t m_buf_idx;
#endif
  int32_t m_i4ptr_log;
  // std::array<std::shared_ptr<aiseg_map_t>, PTR_LIST_DEPTH> m_ptr_list;
  int32_t m_test_mode;
  int32_t m_ptr_idx;
  int32_t m_i4LogLevel;
  int32_t m_i4LogType;
  aiseg_p2_setting_t map_setting[AISEG_MAP_INDEX_NUM];
  int32_t m_p2_num;
  char m_user_id[10];
  int64_t m_latest_reqid;
  uint32_t m_dump_count;
  int32_t m_max_bufdepth;
  // for aiseg output container
  std::shared_ptr<IAisegContainer> m_container_inst;
  int32_t m_disable_users;
  int32_t m_i4DumpMapEnable;
  int32_t m_i4trace_enable;
  int32_t m_default_buffer_depth;
  int32_t m_max_depth;
  int32_t m_malloc_depth;
  p1ggm_setting_t m_p1ggm_out;
};

#endif  // INCLUDE_MTKCAM_CORE_FEATURE_AISEG_AISEG_HAL_H_
