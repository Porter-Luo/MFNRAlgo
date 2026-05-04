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
/* MediaTek Inc. (C) 2020. All rights reserved.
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
#ifndef AAA_COMMON_INCLUDE_AI3A_MGR_PUBLIC_IF_H_
#define AAA_COMMON_INCLUDE_AI3A_MGR_PUBLIC_IF_H_

#include <mgr_3a_adapter/MgrOutputCtrl.h>
#include <vector>
#include <array>
#include <string>

struct ai3ao_t {
  int32_t crop_rect_x;
  int32_t crop_rect_y;
  int32_t crop_rect_width;
  int32_t crop_rect_height;
};

typedef enum {
  AI3A_LANDMARK_LEFT_EYE = 0, /*!<Landmark left eye */
  AI3A_LANDMARK_RIGHT_EYE,    /*!<Landmark right eye */
  AI3A_LANDMARK_MOUTH,        /*!<Landmark mouth */
  AI3A_LANDMARK_NOSE,         /*!<Landmark nose */
  AI3A_LANDMARK_INDEX_NUM     /*!<Number of Landmark */
} ai3a_landmark_index_t;

typedef enum {
  AI3A_LANDMARK_X0 = 0,   /*!<left point x */
  AI3A_LANDMARK_Y0,       /*!<left point y */
  AI3A_LANDMARK_X1,       /*!<lright point x */
  AI3A_LANDMARK_Y1,       /*!<lright point y */
  AI3A_LANDMARK_UX,       /*!<up point x */
  AI3A_LANDMARK_UY,       /*!<up point y */
  AI3A_LANDMARK_DX,       /*!<bottom point x */
  AI3A_LANDMARK_DY,       /*!<bottom point y */
  AI3A_LANDMARK_POINT_NUM /*!<number of landmark point */
} ai3a_landmark_point_t;

struct ai3a_fd_area_t {
  int32_t left;      /*!<left point */
  int32_t top;       /*!<top point */
  int32_t right;     /*!<right point */
  int32_t bottom;    /*!<bottom point */
  int32_t weight;    /*!<metering weight */
  int32_t score;     /*!<score */
  int32_t id;        /*!< id */
  int32_t type;      /*!< meterint type 0:GFD, 1:LFD, 2:OT */
  int32_t motion[2]; /*!< motion 0: X-axis, 1: Y-axis */
  int32_t landmark[AI3A_LANDMARK_INDEX_NUM][AI3A_LANDMARK_POINT_NUM];
  int32_t landmark_cv;  /*!< confidence value of landmark */
  int32_t landmark_rip; /*!< roll angle */
  int32_t landmark_rop; /*!< Pitch/Yaw angle */
  int32_t gender_info;  /*!<  0: Not sure  1: Male  2: Female */
  uint8_t race_label;
  uint8_t race_cv[4];
};

#define AI3A_MAX_FD_METER_AREAS 16

struct sa_output_t {
  int32_t sa_enable;
  uint32_t sa_req_id;
  uint32_t orientation;
  void* sa_buf;         // sa output
  int32_t sa_bufsize;   // sa output size
  int32_t sa_dumpsize;  // aisa dump size
  int32_t sa_output_valid;
  uint32_t aao_magic_num;
};

#define AIFA_MAX_FD_SUPPORT 3
struct fs_output_t {
  int32_t fs_enable;
  uint32_t fs_req_id;
  uint32_t orientation;
  // fs buf
  void* fs_buf;
  int32_t fs_bufsize;
  int32_t fs_dumpsize;
  int32_t fs_output_valid;
  // fs fd info
  int32_t fs_count;
  int32_t fs_fd_enable[AI3A_MAX_FD_METER_AREAS];
  int32_t fd_idx[AI3A_MAX_FD_METER_AREAS];
  int32_t fs_crop_x[AI3A_MAX_FD_METER_AREAS];
  int32_t fs_crop_y[AI3A_MAX_FD_METER_AREAS];
  int32_t fs_crop_x_end[AI3A_MAX_FD_METER_AREAS];
  int32_t fs_crop_y_end[AI3A_MAX_FD_METER_AREAS];
  int32_t* fs_r_buf[AIFA_MAX_FD_SUPPORT];
  int32_t* fs_g_buf[AIFA_MAX_FD_SUPPORT];
  int32_t* fs_b_buf[AIFA_MAX_FD_SUPPORT];
  int32_t* fs_y_buf[AIFA_MAX_FD_SUPPORT];
  int32_t fs_labelsize;
  // fd info
  int32_t fd_area_count;
  ai3a_fd_area_t fd_area[AI3A_MAX_FD_METER_AREAS];
  int32_t genderNum;
  int32_t poseNum;
  int32_t landmarkNum;
  // ai3ao info
  ai3ao_t ai3ao_cfg;
  std::vector<uint64_t> ai3ao_release_id;
  // aao info
  void* stat_buf;
  int32_t stat_size;
  uint32_t aao_magic_num;
};

#define AI3AO_DEPTH 8
struct ai3ao_info_t {
  ai3ao_t ai3ao_cfg;
  std::array<uint64_t, AI3AO_DEPTH> ai3ao_release_id;
};

struct ga_output_t {
  int32_t ga_enable;
  uint32_t ga_req_id;
  void* ga_buf;        // ga output
  int32_t ga_bufsize;  // ga output size
};

struct ai3a_isp_info_t {
  // for ISP7
  uint32_t ggm_table[256];
  // for ISP7s AISeg
  int32_t segcache_hit;
  int32_t motionpixel;
  int32_t me_valid;
  int32_t sensor_ori;
  uint8_t facing;
};

struct ai3a_output_info {
  int32_t sensor_idx;
  sa_output_t sa_output;
  fs_output_t fs_output;
  ai3ao_info_t ai3ao_info;
  ga_output_t ga_output;
  ai3a_isp_info_t ai3a_isp_info;

  // Custom output, defined in ai3a_custom.h
  void* ai3a_output_info_custom = nullptr;  // ai3a_output_info_custom_t
};

struct ai3a_output_ctrl : public MgrOutputCtrl<ai3a_output_info,
                                               AAA_OUTPUT_CTRL_SIZE> {
  virtual std::string GetModuleName() const { return "Ai3a"; }
};

#endif  // AAA_COMMON_INCLUDE_AI3A_MGR_PUBLIC_IF_H_
