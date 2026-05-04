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

#ifndef FEATURE_COMMON_AISEG_IAISEGCONTAINER_H_
#define FEATURE_COMMON_AISEG_IAISEGCONTAINER_H_

/**
 * @file Iaiseg_container.h
 * @brief IAISEG container interface
 */

#include <stdint.h>
#include <vector>
#include <memory>

#include "../../../../feature/common/aiseg/aiseg_common.h"

#define AISEG_QUEUE_MAX 6

struct aiseg_buffer_setting_t {
  aiseg_map_index_t map_idx;
  int32_t buf_size;
  int32_t buf_depth;
  int32_t buf_width;
  int32_t buf_height;
};

struct aiseg_con_query_info_t {
  int32_t sensor_idx;
  int64_t request_id;
};

struct aiseg_con_query_out_t {
  aiseg_output_t aiseg_output;
  std::shared_ptr<mcam::IImageBuffer> default_map;
};

struct aiseg_buffer_info_t {
  aiseg_map_index_t map_idx;
  int32_t sensor_idx;
  int32_t buf_idx;
  int32_t buf_fd;
  aiseg_output_t aiseg_out;
  std::shared_ptr<aiseg_map_t> buf_P1;
  std::shared_ptr<mcam::IImageBuffer> buf_P2;  // image buffer
};

struct aiseg_clear_t {
  int32_t sensor_idx;
};

class IAisegContainer {
 public:
  enum eAISegContainer_Opt {
    eAISegContainer_Opt_Read = 0x01,
    eAISegContainer_Opt_Write = 0x10,
    eAISegContainer_Opt_RW =
      eAISegContainer_Opt_Read | eAISegContainer_Opt_Write
  };

 public:
  virtual ~IAisegContainer() {}

 public:
  static std::shared_ptr<IAisegContainer> createInstance(
         char const* user_id, eAISegContainer_Opt opt);

 public:
  virtual int32_t  register_user(char const* user_id) = 0;

  virtual int32_t unregister_user(char const* user_id) = 0;

  virtual int32_t query_output(aiseg_con_query_info_t& query_info,
    aiseg_con_query_out_t& query_out) = 0;

  virtual int32_t query_unlock(aiseg_con_query_info_t& query_info) = 0;

  virtual int32_t allocate_buffer(aiseg_buffer_setting_t& buffer_setting) = 0;

  virtual int32_t get_buffer(aiseg_buffer_info_t& buffer_info) = 0;

  virtual int32_t update_buffer(aiseg_buffer_info_t& buffer_info) = 0;

  virtual int32_t update_output(int32_t sensor_idx,
    aiseg_output_t& aiseg_out) = 0;

  virtual int32_t clear_buffer(aiseg_clear_t& info) = 0;

  // +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Data member
  // +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 private:
  int32_t m_sensor_idx;
  char const* m_user_id;
};

#endif  // FEATURE_COMMON_AISEG_IAISEGCONTAINER_H_
