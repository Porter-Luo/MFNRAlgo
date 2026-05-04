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

#ifndef FEATURE_COMMON_AISEG_AISEG_COMMON_H_
#define FEATURE_COMMON_AISEG_AISEG_COMMON_H_

#include <stdint.h>

// shared_ptr
#include <memory>

// ai3ao release
#include "AisegListener.h"

// image buffer
#include "mtkcam-interfaces/utils/imgbuf/IImageBuffer.h"

#define AIFA_MAX_FD_SUPPORT 3
#define AISEG_MAX_FD_METER_AREAS 15
#define FD_RACE_CV_CNT 4
#define AISEG_MAX_DETECT_AREAS 16


#define AISEG_AI3AO_DEPTH 8
#define AISEG_AI3AO_WIDTH 324
#define AISEG_AI3AO_HEIGHT 324

#define AAO_WINDOW_NUM_X 128
#define AAO_WINDOW_NUM_Y 96
#define PV_MAP_SIZE 32996  //  128x128x2 + dump info

#define CAP_YUV_SIZE_WIDTH 512
#define CAP_YUV_SIZE_HEIGHT 512
#define CAP_MAP_SIZE_WIDTH 400
#define CAP_MAP_SIZE_HEIGHT 400
#define CAP_MAP_NUM 5  //  conf:4 label:1

#define P2_MAP_SIZE_WIDTH 128
#define P2_MAP_SIZE_HEIGHT 128

#define DEFAULT_BUF_DEPTH 8
#define PTR_LIST_DEPTH 20
#define MAX_BUF_DEPTH 30

// default valid aiseg map output num
#define P1_MAP_NUM 1

struct crop_t {
  int32_t x = 0;
  int32_t y = 0;
  int32_t width = 0;
  int32_t height = 0;
};

struct ai3ao_buf_info_t {
  int64_t ai3ao_req_id = 0;
  void* ai3ao_buf = 0;
  int32_t ai3ao_fd = 0;
};

struct aiseg_map_t {
  // semantic label and confidence
  unsigned char semantic_map[PV_MAP_SIZE] = {0};
  // person label and confidence
  unsigned char person_map[PV_MAP_SIZE] = {0};
};

struct p1ggm_setting_t {
  int32_t i4GGMtable[256];
};

// for face
typedef enum {
  AISEG_LANDMARK_LEFT_EYE = 0, /*!<Landmark left eye */
  AISEG_LANDMARK_RIGHT_EYE,    /*!<Landmark right eye */
  AISEG_LANDMARK_MOUTH,        /*!<Landmark mouth */
  AISEG_LANDMARK_NOSE,         /*!<Landmark nose */
  AISEG_LANDMARK_INDEX_NUM     /*!<Number of Landmark */
} aiseg_landmark_index_t;

typedef enum {
  AISEG_LANDMARK_X0 = 0,   /*!<left point x */
  AISEG_LANDMARK_Y0,       /*!<left point y */
  AISEG_LANDMARK_X1,       /*!<lright point x */
  AISEG_LANDMARK_Y1,       /*!<lright point y */
  AISEG_LANDMARK_UX,       /*!<up point x */
  AISEG_LANDMARK_UY,       /*!<up point y */
  AISEG_LANDMARK_DX,       /*!<bottom point x */
  AISEG_LANDMARK_DY,       /*!<bottom point y */
  AISEG_LANDMARK_POINT_NUM /*!<number of landmark point */
} aiseg_landmark_point_t;

typedef enum {
  AISEG_MAP_NOT_SUPPORT = -1,
  AISEG_MAP_P1 = 0,
  AISEG_MAP_IMAGEBUF = 1,
  AISEG_MAP_P2_R1 = 1,
  AISEG_MAP_P2_R3,
  AISEG_MAP_INDEX_NUM
} aiseg_map_index_t;

typedef enum {
  AISEG_MAP_CONFIG_WIDTH = 0,
  AISEG_MAP_CONFIG_HEIGHT,
  AISEG_MAP_CONFIG_NUM
} aiseg_map_config_index_t;


struct aiseg_fd_area_t {
  int32_t left = 0;      /*!<left point */
  int32_t top = 0;       /*!<top point */
  int32_t right = 0;     /*!<right point */
  int32_t bottom = 0;    /*!<bottom point */
  int32_t weight = 0;    /*!<metering weight */
  int32_t score = 0;     /*!<score */
  int32_t id = 0;        /*!< id */
  int32_t type = 0;      /*!< meterint type 0:GFD, 1:LFD, 2:OT */
  int32_t motion[2] = {0}; /*!< motion 0: X-axis, 1: Y-axis */
  int32_t landmark[AISEG_LANDMARK_INDEX_NUM][AISEG_LANDMARK_POINT_NUM] = {};
  int32_t landmark_cv = 0;  /*!< confidence value of landmark */
  int32_t landmark_rip = 0; /*!< roll angle */
  int32_t landmark_rop = 0; /*!< Pitch/Yaw angle */
  int32_t gender_info = 0;  /*!<  0: Not sure  1: Male  2: Female */
  uint8_t race_label = 0;
  uint8_t race_cv[FD_RACE_CV_CNT] = {0};
};

struct aiseg_buf_t {
  unsigned char* buf = NULL;
  int32_t max_size = 0;
  int32_t buf_size = 0;
};

struct aifs_crop_t {
  int32_t crop_int_x = 0;
  int32_t crop_int_y = 0;
  int32_t crop_end_x = 0;
  int32_t crop_end_y = 0;
  int32_t crop_width = 0;
  int32_t crop_height = 0;
};

struct aifs_fd_info_t {
  int32_t fs_enable = 0;
  int32_t fd_idx = 0;
  aifs_crop_t fs_area;
};

struct aiseg_map_buf_t {
  int32_t enable = 0;
  std::shared_ptr<aiseg_map_t> map_ptr = NULL;  // P1 semantic/person buffer
  std::shared_ptr<mcam::IImageBuffer> semantic_buf = NULL;  // semantic buffer
  uint32_t semantic_class_ver = 0;  // label class by version
  size_t cv_offset = 0;             // confidence start address in map
  size_t label_offset = 0;          // label start address in map
  crop_t crop;
  int32_t map_width = 0;
  int32_t map_height = 0;
};

struct aiseg_det_area_t {
  int32_t left = 0;
  int32_t top = 0;
  int32_t right = 0;
  int32_t bottom = 0;
  int32_t score = 0;
  int32_t type = 0;
};

struct aiseg_detinfo_t {
  int32_t detect_count = 0;
  aiseg_det_area_t det_area[AISEG_MAX_DETECT_AREAS];  // in tg domain
  unsigned int class_ver = 0;
};

struct aiseg_info_t {
  int32_t i4SensorDev = 0;
  // SA
  int32_t i4SAenable = 0;
  uint64_t u4MagicNum_SA = 0;
  uint32_t i4orientation = 0;
  aiseg_buf_t semantic_ndd;
  aiseg_buf_t person_ndd;
  void* p_sa_buf = NULL;
  void* p_sa_ndd_bu = NULL;
  void* p_sa_buf2 = NULL;
  void* p_sa_ndd_buf2 = NULL;
  int32_t i4sa_bufsize = 0;
  int32_t i4sa_dumpsize = 0;
  int32_t i4OutputValid = 0;
  uint32_t aao_magic_num = 0;
  std::shared_ptr<aiseg_map_t> map_sp = NULL;
  unsigned int semantic_class_ver = 0;
  unsigned int person_class_ver = 0;
  int32_t fd_num = 0;
  aiseg_fd_area_t fd_area[AISEG_MAX_FD_METER_AREAS];
  int32_t genderNum = 0;
  int32_t poseNum = 0;
  int32_t landmarkNum = 0;
  // FS
  int32_t fs_count = 0;
  aifs_fd_info_t fs_info[AISEG_MAX_FD_METER_AREAS];
  // p2 output map
  aiseg_map_buf_t map_buf[AISEG_MAP_INDEX_NUM];
  aiseg_buf_t map_ndd[AISEG_MAP_INDEX_NUM];
  // person detection
  aiseg_detinfo_t det_info;
  int32_t len = 0;  // queueLen
};

struct aiseg_output_t {
  int64_t request_id = 0;                    // aiseg semantic frame id
  int32_t is_enabled = 0;                    // aiseg is enabled or not
  int32_t is_output_valid = 0;               // aiseg output is valid or not
  int32_t map_width = 0;                     // P1 map width, ex: 128
  int32_t map_height = 0;                    // P1 map height, ex: 96
  int32_t map_size = 0;                      // P1 map size in byte
  uint32_t semantic_class_ver = 0;           // label class by version
  uint32_t person_class_ver = 0;             // label class by version
  crop_t ai3ao_crop;                         // ai3ao crop setting in tg domain
  int32_t fd_num = 0;                            // current valid fd num
  aiseg_fd_area_t fd_area[AISEG_MAX_FD_METER_AREAS];  // fd info in -1000~1000
  int32_t genderNum = 0;                     // gender num from fd info
  int32_t poseNum = 0;                       // pose num from fd info
  int32_t landmarkNum = 0;                   // landmark num from fd info
  // semantic map and person map-P1
  std::shared_ptr<aiseg_map_t> map_ptr = NULL;
  aiseg_map_buf_t map_buf[AISEG_MAP_INDEX_NUM];  // semantic map for P2
  // for aifs
  int64_t fs_req_id = 0;                     // aifs frame id
  int32_t fs_is_output_valid = 0;            // aifs output is valid or not
  int32_t aifs_max_fd_num = 0;               // aifs max support fd num
  int32_t aifs_fd_num = 0;                   // aifs current valid fd num
  aifs_fd_info_t fs_info[AISEG_MAX_FD_METER_AREAS];  // aifs info
  // person detection
  aiseg_detinfo_t det_info;                  // detection area in tg domain
};

struct aiseg_db_key_t {
  int32_t db_sensor_id = 0;
  int32_t db_action = 0;
  int32_t db_project = 0;
  int32_t db_sensor_mode = 0;
  int32_t db_custom_00 = 0;
  int32_t db_app = 0;
  int32_t db_camera_module = 0;
  int32_t db_sensor_feature = 0;
  int32_t db_custom_feature = 0;
  int32_t db_custom_feature2 = 0;
  int32_t db_app_size = 0;
  int32_t db_feature = 0;
  int32_t db_YUVSize = 0;
  int32_t db_FPS = 0;
  const char *db_path = NULL;
};

static int32_t aiseg_map_config[AISEG_MAP_INDEX_NUM][AISEG_MAP_CONFIG_NUM] ={
  /* {map_width ,  map_height} */
  {128, 128},  // AISEG_MAP_P1: max size, changed for AAO window size
  {128, 128},  // AISEG_MAP_P2_R1
  {128, 128},  // AISEG_MAP_P2_R3
};

#endif  // FEATURE_COMMON_AISEG_AISEG_COMMON_H_
