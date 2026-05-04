/* Copyright Statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein is
 * confidential and proprietary to MediaTek Inc. and/or its licensors. Without
 * the prior written permission of MediaTek inc. and/or its licensors, any
 * reproduction, modification, use or disclosure of MediaTek Software, and
 * information contained herein, in whole or in part, shall be strictly
 * prohibited.
 *
 * MediaTek Inc. (C) 2020. All rights reserved.
 *
 * BY OPENING THIS FILE, RECEIVER HEREBY UNEQUIVOCALLY ACKNOWLEDGES AND AGREES
 * THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK SOFTWARE")
 * RECEIVED FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO RECEIVER
 * ON AN "AS-IS" BASIS ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL
 * WARRANTIES, EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE IMPLIED
 * WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE OR
 * NONINFRINGEMENT. NEITHER DOES MEDIATEK PROVIDE ANY WARRANTY WHATSOEVER WITH
 * RESPECT TO THE SOFTWARE OF ANY THIRD PARTY WHICH MAY BE USED BY,
 * INCORPORATED IN, OR SUPPLIED WITH THE MEDIATEK SOFTWARE, AND RECEIVER AGREES
 * TO LOOK ONLY TO SUCH THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO.
 * RECEIVER EXPRESSLY ACKNOWLEDGES THAT IT IS RECEIVER'S SOLE RESPONSIBILITY TO
 * OBTAIN FROM ANY THIRD PARTY ALL PROPER LICENSES CONTAINED IN MEDIATEK
 * SOFTWARE. MEDIATEK SHALL ALSO NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE
 * RELEASES MADE TO RECEIVER'S SPECIFICATION OR TO CONFORM TO A PARTICULAR
 * STANDARD OR OPEN FORUM. RECEIVER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S
 * ENTIRE AND CUMULATIVE LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE
 * RELEASED HEREUNDER WILL BE, AT MEDIATEK'S OPTION, TO REVISE OR REPLACE THE
 * MEDIATEK SOFTWARE AT ISSUE, OR REFUND ANY SOFTWARE LICENSE FEES OR SERVICE
 * CHARGE PAID BY RECEIVER TO MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 * The following software/firmware and/or related documentation ("MediaTek
 * Software") have been modified by MediaTek Inc. All revisions are subject to
 * any receiver's applicable license agreements with MediaTek Inc.
 */

/**
 * @file IHal3AFlowCtrl.h
 * @brief Declarations of Abstraction of 3A Hal Class and Top Data Structures
 */

#ifndef UTILS_TUNINGUTILS_ODT_ODT_H_
#define UTILS_TUNINGUTILS_ODT_ODT_H_

#include <mtkcam-interfaces/utils/odt/IOnDeviceTuning.h>
#include <ndd/inc/ndd_autogen.h>

#include <map>
#include <mutex>
#include <string>
#include <vector>
#include <utility>

using std::map;
using std::mutex;
using std::pair;
using std::string;
using std::vector;

namespace NSCam {
namespace TuningUtils {
#define TOTAL_SIZE 256

struct mtk_tuning_cfg_frame {
  // <module, item>
  map<string, mtk_tuning_cfg_item> items;
  // Prefix
  int32_t timestamp = 0;
  int32_t request_id = 0;
  int32_t frame_id = 0;

  int32_t video_timestamp = 0;
  int32_t video_request_id = 0;
  int32_t video_frame_id = 0;

  // this frame id is from current software flow, not configure file.
  vector<uint32_t> sw_frame_ids;
};

/**
 * @brief Interface of OnDeviceTuning Class
 */
class OdtUtils : public IOdtUtils {
 public:
  virtual bool is_enable();
  virtual bool is_enable(uint32_t frame_id);
  virtual bool is_enable(eModule module,
                         int32_t stage,
                         int32_t layer,
                         int32_t action);
  virtual bool is_enable(uint32_t frame_id,
                         eModule module,
                         int32_t stage,
                         int32_t layer,
                         int32_t action);
  virtual bool is_enable_rawi();
  virtual bool get_rawi_info(int& rawi_format);
  virtual bool get_rawi_info(map<int, mtk_tuning_cfg_subitem>& formats);
  virtual size_t get_cfg_count();
  virtual size_t get_repeat_count();
  virtual void stream_on();
  virtual void stream_off();
  virtual void frame_begin(uint32_t frame_id);
  virtual void frame_end(uint32_t frame_id);
  virtual mtk_tuning_cfg_prefix get_cfg_prefix(uint32_t frame_id,
                                               int32_t action);
  virtual mtk_tuning_cfg_info get_cfg_info(uint32_t frame_id,
                                           eModule module,
                                           int32_t stage,
                                           int32_t layer,
                                           int32_t action);
  virtual mtk_tuning_cfg_info get_cfg_info(eModule module,
                                           int32_t stage,
                                           uint32_t index,
                                           int32_t layer,
                                           int32_t action);
  virtual void create_config_file(uint32_t uniqueKey);
  virtual void write_frame_data(const mtk_tuning_cfg_item& item);
  virtual void write_frame_end(uint32_t frame_id);
  virtual void write_frame_order(vector<uint32_t> order);

 public:
  explicit OdtUtils(uint32_t sensor_idx);
  virtual ~OdtUtils();

 private:
  virtual void readProperty();
  virtual void parsingFile();
  virtual void write_info(string file);

 private:
  bool m_enable;
  bool m_disable_rawi;
  bool m_streaming_dump;
  string m_cfg_path;
  string m_dumpin_cfg;
  uint32_t m_sensor_id;
  uint32_t m_index;
  uint32_t m_start_count;
  uint32_t m_repeat_count;
  mutex mutex_cfg;
  mutex mutex_dumpin_cfg;
  vector<mtk_tuning_cfg_frame> m_cfg_frames;
  map<int, mtk_tuning_cfg_subitem> formats;
  NddAutoGenExcel2C* autogen_ins = 0;
};

};      // namespace TuningUtils
};      // namespace NSCam
#endif  // UTILS_TUNINGUTILS_ODT_ODT_H_
