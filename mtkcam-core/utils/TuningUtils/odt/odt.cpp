/* Copyright Statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein
 * is confidential and proprietary to MediaTek Inc. and/or its licensors.
 * Without the prior written permission of MediaTek inc. and/or its licensors,
 * any reproduction, modification, use or disclosure of MediaTek Software,n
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
 * ACKNOWLEDGES
 * THAT IT IS RECEIVER'S SOLE RESPONSIBILITY TO OBTAIN FROM ANY THIRD PARTY ALL
 * PROPER LICENSES
 * CONTAINED IN MEDIATEK SOFTWARE. MEDIATEK SHALL ALSO NOT BE RESPONSIBLE FOR
 * ANY MEDIATEK
 * SOFTWARE RELEASES MADE TO RECEIVER'S SPECIFICATION OR TO CONFORM TO A
 * PARTICULAR
 * STANDARD OR OPEN FORUM. RECEIVER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S
 * ENTIRE AND
 * CUMULATIVE LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER
 * WILL BE,
 * AT MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT ISSUE,
 * OR REFUND ANY SOFTWARE LICENSE FEES OR SERVICE CHARGE PAID BY RECEIVER TO
 * MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 * The following software/firmware and/or related documentation ("MediaTek
 * Software")
 * have been modified by MediaTek Inc. All revisions are subject to any
 * receiver's
 * applicable license agreements with MediaTek Inc.
 */
#define LOG_TAG "OdtUtils"

#include <mtkcam-interfaces/utils/debug/Properties.h>
#include <mtkcam-interfaces/utils/std/Log.h>
#include <mtkcam-interfaces/utils/std/ULog.h>
#include <tuning_mapping/cam_idx_struct_ext.h>

#include <EStage_string.h>
#include <odt/odt.h>

#include <stdio.h>
#include <algorithm>
#include <fstream>
#include <memory>
#include <shared_mutex>
#include <sstream>
#include <string>
#include <regex>
#include <utility>

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  define
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
CAM_ULOG_DECLARE_MODULE_ID(MOD_UTILITY);
#define MY_LOGV(fmt, arg...) CAM_ULOGMV("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGD(fmt, arg...) CAM_ULOGMD("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGI(fmt, arg...) CAM_ULOGMI("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGW(fmt, arg...) CAM_ULOGMW("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGE(fmt, arg...) CAM_ULOGME("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGA(fmt, arg...) CAM_ULOGM_ASSERT("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGF(fmt, arg...) CAM_ULOGM_FATAL("[%s] " fmt, __FUNCTION__, ##arg)

#define CFG_VERSION_STR "CFG_Version"
#define CFG_MAIN_VERSION 1
#define CFG_SUB_VERSION 1

using std::istringstream;
using std::make_pair;
using std::map;
using std::mutex;
using std::pair;
using std::string;
using std::smatch;
using std::sregex_iterator;
using std::regex;
using std::vector;

namespace NSCam {
namespace TuningUtils {

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  Implement of IHal3AFlowCtrl
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
class OdtMultiton {
  static const uint32_t array_size = 12;
  std::array<std::shared_ptr<IOdtUtils>, array_size> array_multiton;
  std::array<std::once_flag, array_size> once_flags;
  std::map<uint32_t, std::shared_ptr<IOdtUtils>> map_multiton;
  std::shared_mutex map_lock;
  std::shared_ptr<IOdtUtils> getMapMultiton(uint32_t sensor_idx) {
    {
      std::shared_lock<std::shared_mutex> lock(map_lock);
      auto iter = map_multiton.find(sensor_idx);
      if (__builtin_expect(iter != map_multiton.end(), 1))
        return iter->second;
    }
    std::unique_lock<std::shared_mutex> lock(map_lock);
    if (map_multiton.find(sensor_idx) != map_multiton.end()) {
      return map_multiton[sensor_idx];
    } else {
      map_multiton[sensor_idx] = std::make_unique<OdtUtils>(sensor_idx);
      return map_multiton[sensor_idx];
    }
  }
  inline std::shared_ptr<IOdtUtils> getArrayMultiton(uint32_t sensor_idx) {
    std::call_once(once_flags[sensor_idx], [&]() {
      array_multiton[sensor_idx] = std::make_unique<OdtUtils>(sensor_idx);
      MY_LOGD("OdtUtils instance sensor:%u is created", sensor_idx);
    });
    return array_multiton[sensor_idx];
  }

 public:
  inline std::shared_ptr<IOdtUtils> operator[](uint32_t sensor_index) {
    if (sensor_index < array_size)
      return getArrayMultiton(sensor_index);
    return getMapMultiton(sensor_index);
  }
};

static OdtMultiton g_miltiton;
std::shared_ptr<IOdtUtils> IOdtUtils::getInstance(uint32_t sensor_idx) {
  return g_miltiton[sensor_idx];
}

static inline void Extract_Prefix(string* pStr,
                                  int32_t& timestamp,
                                  int32_t& request_id,
                                  int32_t& frame_id) {
  string str_timestamp;
  string str_request_id;
  string str_frame_id;
  string::size_type i = 0;

  i = pStr->find_last_of("/\\");

  *pStr = pStr->substr(i + 1, pStr->length());
  i = pStr->find_first_of("-");
  str_timestamp = pStr->substr(0, i);

  *pStr = pStr->substr(i + 1, pStr->length());
  i = pStr->find_first_of("-");
  str_request_id = pStr->substr(0, i);

  *pStr = pStr->substr(i + 1, pStr->length());
  i = pStr->find_first_of("-");
  str_frame_id = pStr->substr(0, i);

  if (timestamp == 0)
    timestamp = std::stoi(str_timestamp);
  if (request_id == 0)
    request_id = std::stoi(str_request_id);
  if (frame_id == 0)
    frame_id = std::stoi(str_frame_id);

  /*
  MY_LOGD("timestamp(%d), request_id(%d), frame_id(%d)",
          timestamp, request_id, frame_id);
  */
}

static inline void Extract_Version(string* pStr,
                                   uint32_t& main_version,
                                   uint32_t& sub_version) {
  string main_ver;
  string sub_ver;
  string space_str = " ";

  // example of pStr = "// CFG_Version : 1.1\n"

  // remove space character => output : "//CFG_Version:1.1\n"
  size_t pos = string::npos;
  while ((pos = pStr->find(space_str)) != string::npos) {
    pStr->erase(pos, space_str.length());
  }

  // get substring by ":" "." "\n"
  size_t pos_1 = pStr->find_first_of(":");
  size_t pos_2 = pStr->find_first_of(".");
  size_t pos_3 = pStr->find_first_of("\n");
  main_ver = pStr->substr(pos_1 + 1, pos_2);
  sub_ver = pStr->substr(pos_2 + 1, pos_3);

  main_version = std::stoi(main_ver);
  sub_version = std::stoi(sub_ver);
}

static inline void Extract_Configure_Item(string* pStr,
                                          mtk_tuning_cfg_item& item) {
  // example of pStr = "Module,FrameNo,Stage,Layer,Action;File;" +
  //                   "Format,Bits,SensorMode,FeatureMode;\n",

  regex str_expr("[a-zA-Z0-9\\/._-]+");
  auto start = sregex_iterator(pStr->begin(), pStr->end(), str_expr);
  auto end = std::sregex_iterator();
  vector<string> item_list;
  for (auto it = start; it!= end; ++it) {
    for (int i = 0; i < it->size(); i++)
      item_list.push_back(it->str(i));
  }
  if (item_list.size() > 0) {
    // ===== common information =====
    // "Module,FrameNo,Stage,Layer,Action;File;"
    item.module = item_list[0];
    item.frameNo = std::stoi(item_list[1]);
    item.stage = item_list[2];
    item.layer = std::stoi(item_list[3]);
    item.action = std::stoi(item_list[4]);
    item.answer = item_list[5];
    /*MY_LOGD("module(%s), frameNo(%d), stage(%s), layer(%d), "
            "action(%d), file(%s)",
            item.module.c_str(), item.frameNo, item.stage.c_str(),
            item.layer, item.action, item.answer.c_str());*/
  }
  if (item_list.size() > 6) {
    // ===== image buffer information =====
    // "Format,Bits,SensorMode,FeatureMode;\n"
    item.subitem.imageFormat = std::stoi(item_list[6]);
    item.subitem.imageBits = std::stoi(item_list[7]);
    item.subitem.sensorMode = std::stoi(item_list[8]);
    item.subitem.featureMode = std::stoi(item_list[9]);
    item.subitem.valid = true;

    regex str_expr("BW[0-9]+__[0-9]+x[0-9]+");
    regex int_expr("[0-9]+");
    smatch str_sm;
    smatch int_sm;
    bool success = regex_search(item.answer, str_sm, str_expr);
    if (success && str_sm.size()) {
        string substr = str_sm.str(0);
        auto start = sregex_iterator(substr.begin(), substr.end(), int_expr);
        auto end = sregex_iterator();
        vector<string> subitem_list;
        for (auto it = start; it!= end; ++it) {
          for (int i = 0; i < it->size(); i++)
            subitem_list.push_back(it->str(i));
        }
        if (subitem_list.size() != 0) {
          item.subitem.imageStride = std::stoi(subitem_list[0]);
          item.subitem.imageWidth = std::stoi(subitem_list[1]);
          item.subitem.imageHeight = std::stoi(subitem_list[2]);
        } else {
          item.subitem.imageStride = -1;
          item.subitem.imageWidth = -1;
          item.subitem.imageHeight = -1;
        }
    }
    /*MY_LOGD("module(%s), frameNo(%d), stage(%s), layer(%d), action(%d), "
            "file(%s), format(%d), Bits(%d), SensorMode(%d), FeatueMode(%d), "
            "stride(%d), width(%d), height(%d)",
            item.module.c_str(), item.frameNo, item.stage.c_str(),
            item.layer, item.action, item.answer.c_str(),
            item.subitem.imageFormat, item.subitem.imageBits,
            item.subitem.sensorMode, item.subitem.featureMode,
            item.subitem.imageStride, item.subitem.imageWidth,
            item.subitem.imageHeight);*/
  }
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  Implement of OdtUtils
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
OdtUtils::OdtUtils(uint32_t sensor_idx)
    : m_enable(false),
      m_disable_rawi(false),
      m_streaming_dump(false),
      m_sensor_id(sensor_idx),
      m_index(0),
      m_start_count(0),
      m_repeat_count(0) {
  readProperty();
}

OdtUtils::~OdtUtils() {}

bool OdtUtils::is_enable() {
  return m_enable;
}

bool OdtUtils::is_enable(uint32_t frame_id) {
  if (!m_enable)
    return false;

  for (uint32_t i = 0; i < m_cfg_frames.size(); i++) {
    vector<uint32_t>& sw_frame_ids = m_cfg_frames[i].sw_frame_ids;
    for (vector<uint32_t>::iterator it = sw_frame_ids.begin();
         it != sw_frame_ids.end(); ++it) {
      if (*it == frame_id) {
        return true;
      }
    }
  }
  return false;
}

bool OdtUtils::is_enable(eModule module,
                         int32_t stage,
                         int32_t layer,
                         int32_t action) {
  if (!m_enable || stage < 0)
    return false;

  string s_module = autogen_ins->mapModule[module];
  string s_stage = strEStage[stage];
  string key = s_module + "," + s_stage + "," + std::to_string(layer) + "," +
               std::to_string(action);

  size_t size = m_cfg_frames.size();
  for (size_t i = 0; i < size; i++) {
    if (m_cfg_frames[i].items.find(key) != m_cfg_frames[i].items.end())
      return true;
  }
  return false;
}

bool OdtUtils::is_enable(uint32_t frame_id,
                         eModule module,
                         int32_t stage,
                         int32_t layer,
                         int32_t action) {
  if (!m_enable || stage < 0)
    return false;

  string s_module = autogen_ins->mapModule[module];
  string s_stage = strEStage[stage];
  string key = s_module + "," + s_stage + "," + std::to_string(layer) + "," +
               std::to_string(action);

  for (uint32_t i = 0; i < m_cfg_frames.size(); i++) {
    vector<uint32_t>& sw_frame_ids = m_cfg_frames[i].sw_frame_ids;
    for (vector<uint32_t>::iterator it = sw_frame_ids.begin();
         it != sw_frame_ids.end(); ++it) {
      if (*it == frame_id) {
        if (m_cfg_frames[i].items.find(key) != m_cfg_frames[i].items.end()) {
          return true;
        }
      }
    }
  }
  return false;
}

bool OdtUtils::is_enable_rawi() {
  if (m_disable_rawi)
    return false;
  MY_LOGD("S:%d - streaming(%d), fmt.size(%zu)",
          m_sensor_id, m_streaming_dump, formats.size());
  return (m_streaming_dump && m_enable && formats.size());
}

bool OdtUtils::get_rawi_info(int& rawi_format) {
  rawi_format = eImgFmt_BAYER10;
  return true;
}

bool OdtUtils::get_rawi_info(map<int, mtk_tuning_cfg_subitem>& output) {
  if (formats.size() == 0)
    return false;

  output = formats;

  // print log
  map<int, mtk_tuning_cfg_subitem>::iterator it;
  for (it = output.begin(); it != output.end(); it++)
    MY_LOGD("sensor mode[%d] : format(%d), stride(%d), size(%dx%d)", it->first,
            it->second.imageFormat, it->second.imageStride,
            it->second.imageWidth, it->second.imageHeight);

  return true;
}

size_t OdtUtils::get_cfg_count() {
  return m_cfg_frames.size();
}

size_t OdtUtils::get_repeat_count() {
  return m_repeat_count;
}

void OdtUtils::stream_on() {
  autogen_ins = NddAutoGenExcel2C::getInstance();
  readProperty();

  if (!m_enable)
    return;

  parsingFile();
  return;
}

void OdtUtils::stream_off() {
  if (!m_enable) {
    m_streaming_dump = false;
    m_index = 0;
    m_start_count = 0;
    m_repeat_count = 0;
    autogen_ins = 0;
  }
  return;
}

void OdtUtils::frame_begin(uint32_t frame_id) {
  if (m_enable) {
    if (m_streaming_dump && (m_start_count == 0)) {
      m_start_count = NSCam::Utils::Properties::property_get_int32(
          "vendor.debug.odt.start", 0);
      if (m_start_count) {
        MY_LOGD("m_start_count(%d)", m_start_count);
        m_repeat_count = m_start_count;
      }
    }

    bool preview_enable = m_streaming_dump && m_start_count;

    std::lock_guard<mutex> lock(mutex_cfg);
    uint32_t size = m_cfg_frames.size();
    if (size && preview_enable) {
      // add frame id
      vector<uint32_t>& sw_frame_ids = m_cfg_frames[m_index].sw_frame_ids;
      sw_frame_ids.push_back(frame_id);
      MY_LOGD("cfg_frames[%d].sw_frame_ids add (%d), size=(%zu)", m_index,
              frame_id, sw_frame_ids.size());
      m_index = (m_index + 1) % size;

      // remove oldest frame id
      if (sw_frame_ids.size() > TOTAL_SIZE)
        sw_frame_ids.erase(sw_frame_ids.begin());

      if (m_index == 0 && m_start_count) {
        m_start_count--;
        std::string s = std::to_string(m_start_count);
        NSCam::Utils::Properties::property_set("vendor.debug.odt.start",
                                               s.c_str());
        MY_LOGD("repeat count=%s", s.c_str());
        if (m_start_count == 0)
          m_repeat_count = 0;
      }
    }
  }
  return;
}

void OdtUtils::frame_end(uint32_t frame_id) {
  std::lock_guard<mutex> lock(mutex_cfg);
  for (uint32_t i = 0; i < m_cfg_frames.size(); i++) {
    vector<uint32_t>& sw_frame_ids = m_cfg_frames[i].sw_frame_ids;
    for (vector<uint32_t>::iterator it = sw_frame_ids.begin();
         it != sw_frame_ids.end(); ++it) {
      if (*it == frame_id) {
        MY_LOGD("cfg_frames[%d].sw_frame_id=%d", i, frame_id);
        return;
      }
    }
  }
  return;
}

mtk_tuning_cfg_prefix OdtUtils::get_cfg_prefix(uint32_t frame_id,
                                               int32_t action) {
  mtk_tuning_cfg_prefix cfg_prefix;
  cfg_prefix.error = kNotEnable;

  if (m_enable) {
    bool preview_enable = m_streaming_dump;
    string s_module, s_stage, key;

    std::lock_guard<mutex> lock(mutex_cfg);
    uint32_t size = m_cfg_frames.size();
    if (size && preview_enable) {
      for (uint32_t i = 0; i < size; i++) {
        vector<uint32_t>& sw_frame_ids = m_cfg_frames[i].sw_frame_ids;
        for (vector<uint32_t>::iterator it = sw_frame_ids.begin();
             it != sw_frame_ids.end(); ++it) {
          if (*it == frame_id) {
            if (action == NSIspTuning::EAction_Video) {
              cfg_prefix.timestamp = m_cfg_frames[i].video_timestamp;
              cfg_prefix.request_id = m_cfg_frames[i].video_request_id;
              cfg_prefix.frame_id = m_cfg_frames[i].video_frame_id;
            } else {
              cfg_prefix.timestamp = m_cfg_frames[i].timestamp;
              cfg_prefix.request_id = m_cfg_frames[i].request_id;
              cfg_prefix.frame_id = m_cfg_frames[i].frame_id;
            }
            cfg_prefix.error = kOK;
            return cfg_prefix;
          } else {
            cfg_prefix.error = kNotFound;
          }
        }
      }
    }
  }
  return cfg_prefix;
}

mtk_tuning_cfg_info OdtUtils::get_cfg_info(uint32_t frame_id,
                                           eModule module,
                                           int32_t stage,
                                           int32_t layer,
                                           int32_t action) {
  mtk_tuning_cfg_info cfg_info = {};
  cfg_info.error = kNotEnable;

  if (m_enable && (stage >= 0)) {
    bool preview_enable = m_streaming_dump;
    string s_module, s_stage, key;

    std::lock_guard<mutex> lock(mutex_cfg);
    uint32_t size = m_cfg_frames.size();
    if (size && preview_enable) {
      for (uint32_t i = 0; i < size; i++) {
        vector<uint32_t>& sw_frame_ids = m_cfg_frames[i].sw_frame_ids;
        for (vector<uint32_t>::iterator it = sw_frame_ids.begin();
             it != sw_frame_ids.end(); ++it) {
          if (*it == frame_id) {
            mtk_tuning_cfg_item item;
            s_module = autogen_ins->mapModule[module];
            s_stage = strEStage[stage];
            key = s_module + "," + s_stage + "," + std::to_string(layer) + "," +
                  std::to_string(action);
            item = m_cfg_frames[i].items[key];

            if (item.module.size() && item.answer.size()) {
              cfg_info.file_path = item.answer;
              cfg_info.imgInfo = item.subitem;
              cfg_info.error = kOK;
              MY_LOGD("[%d] straming:key(%s) module(%s) file(%s)", m_sensor_id,
                      key.c_str(), item.module.c_str(), item.answer.c_str());
              write_info(item.answer);
            } else {
              cfg_info.error = kNotFound;
              MY_LOGD("[%d] straimg not found:key(%s) module(%s)", m_sensor_id,
                      key.c_str(), item.module.c_str());
            }
            return cfg_info;
          }
          /*cfg_info.error = kNotFound;
          MY_LOGD("straimg not found:module(%s)",
                  autogen_ins->mapModule[module].c_str());*/
        }
      }
    }
  }
  return cfg_info;
}

mtk_tuning_cfg_info OdtUtils::get_cfg_info(eModule module,
                                           int32_t stage,
                                           uint32_t index,
                                           int32_t layer,
                                           int32_t action) {
  mtk_tuning_cfg_info cfg_info = {};
  cfg_info.error = kNotEnable;

  if (m_enable && (stage >= 0)) {
    bool capture_enable = !m_streaming_dump;
    string s_module, s_stage, key;

    std::lock_guard<mutex> lock(mutex_cfg);
    uint32_t size = m_cfg_frames.size();
    if (size && capture_enable && index < size) {
      mtk_tuning_cfg_item item;
      s_module = autogen_ins->mapModule[module];
      s_stage = strEStage[stage];
      key = s_module + "," + s_stage + "," + std::to_string(layer) + "," +
            std::to_string(action);
      item = m_cfg_frames[index].items[key];

      if (item.module.size() && item.answer.size()) {
        cfg_info.file_path = item.answer;
        cfg_info.imgInfo = item.subitem;
        cfg_info.error = kOK;
        MY_LOGD("[%d] capture:key(%s) module(%s) file(%s)", m_sensor_id,
                key.c_str(), item.module.c_str(), item.answer.c_str());
        write_info(item.answer);
      } else {
        cfg_info.error = kNotFound;
        MY_LOGD("[%d] capture not found:key(%s) module(%s) index(%u)",
                m_sensor_id, key.c_str(), item.module.c_str(), index);
      }
      return cfg_info;
    }
    cfg_info.error = kNotFound;
    MY_LOGD("capture not found:module(%s) index(%u)",
            autogen_ins->mapModule[module].c_str(), index);
  }
  return cfg_info;
}

void OdtUtils::create_config_file(uint32_t uniqueKey) {
  std::lock_guard<mutex> lock(mutex_dumpin_cfg);
  char file_path[1024] = {};
  int ret = 0;
  ret = snprintf(file_path, sizeof(file_path),
               "/data/vendor/camera_dump/%09d-0000-0000_dumpin.cfg", uniqueKey);

  if ((access(file_path, F_OK)) != -1) {
    m_dumpin_cfg = string(file_path);
    return;
  }

  FILE* p_file;
  p_file = fopen(file_path, "w");
  if (p_file != NULL) {
    // write note at cfg file
    char note[1024];
    ret = snprintf(note, sizeof(note),
                   "// %s : %d.%d\n"
                   "// Format : ODT_INPUT;FILE;IMG_INFO;\n"
                   "// Detail : Module,FrameNo,Stage,Layer,Action;"
                   "File;Format,Bits,SensorMode,FeatureMode;\n",
                   CFG_VERSION_STR, CFG_MAIN_VERSION, CFG_SUB_VERSION);

    if (fputs(note, p_file) < 0)
      MY_LOGD("fputs fail, errno(%d):%s", errno, strerror(errno));

    if (fclose(p_file))
      MY_LOGD("fclose fail, errno(%d):%s", errno, strerror(errno));

    m_dumpin_cfg = string(file_path);
    MY_LOGD("dump-in cfg = %s", file_path);
  } else {
    m_dumpin_cfg = "";
    MY_LOGD("fopen fail, errno(%d):%s", errno, strerror(errno));
  }

  return;
}

void OdtUtils::write_frame_data(const mtk_tuning_cfg_item& item) {
  std::lock_guard<mutex> lock(mutex_dumpin_cfg);

  if (m_dumpin_cfg.size()) {
    FILE* p_file;
    p_file = fopen(m_dumpin_cfg.c_str(), "a");
    if (p_file != NULL) {
      string dump_data;
      dump_data = item.module + "," + std::to_string(item.frameNo) + "," +
                  item.stage + "," + std::to_string(item.layer) + "," +
                  std::to_string(item.action) + ";" +
                  item.answer + ";";
      if (item.subitem.valid) {
        dump_data += std::to_string(item.subitem.imageFormat) + "," +
                     std::to_string(item.subitem.imageBits) + "," +
                     std::to_string(item.subitem.sensorMode) + "," +
                     std::to_string(item.subitem.featureMode) + ";";
      }
      dump_data += "\n";

      if (fputs(dump_data.c_str(), p_file) >= 0)
        MY_LOGD("%s", dump_data.c_str());
      if (fclose(p_file))
        MY_LOGD("<%s> fclose file error!!!", dump_data.c_str());
    }
  }
  return;
}

void OdtUtils::write_frame_end(uint32_t frame_id) {
  MY_LOGD("frame(%d)", frame_id);
  return;
}

void OdtUtils::write_frame_order(vector<uint32_t> order) {
  std::lock_guard<mutex> lock(mutex_dumpin_cfg);
  if (m_dumpin_cfg.size()) {
    FILE* p_file;
    p_file = fopen(m_dumpin_cfg.c_str(), "a");
    if (p_file != NULL) {
      string str_order = "order:";
      for (int i = 0; i < order.size(); i++) {
        str_order += " " + std::to_string(order[i]);
      }
      str_order += "\n";

      if (fputs(str_order.c_str(), p_file))
        MY_LOGD("%s", str_order.c_str());
      if (fclose(p_file))
        MY_LOGD("<%s> fclose file error!!!", m_dumpin_cfg.c_str());
    }
  }
  return;
}

void OdtUtils::readProperty() {
  int sensor_id = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.odt.sensorid", 0);
  int enable = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.odt.enable", 0);

  m_disable_rawi = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.odt.disable_rawi", 0);
  m_streaming_dump = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.odt.streaming", 0);
  m_start_count =
      NSCam::Utils::Properties::property_get_int32("vendor.debug.odt.start", 0);

  m_enable = enable;
  MY_LOGD("sensor(%d) : enable(%d), rawi(%d), straming(%d), start_count(%d)",
          m_sensor_id, m_enable, m_disable_rawi, m_streaming_dump,
          m_start_count);
}

template <typename t>
void move(vector<t>& v, size_t oldIndex, size_t newIndex) {
  if (oldIndex > newIndex)
    std::rotate(v.rend() - oldIndex - 1, v.rend() - oldIndex,
                v.rend() - newIndex);
  else
    std::rotate(v.begin() + oldIndex, v.begin() + oldIndex + 1,
                v.begin() + newIndex + 1);
}

void OdtUtils::parsingFile() {
  m_index = 0;

  char config[1024] = {'\0'};
  NSCam::Utils::Properties::property_get("vendor.debug.odt.config", config, "");

  m_cfg_path = string(config);
  std::lock_guard<mutex> lock(mutex_cfg);
  std::ifstream infile(config);
  string str;
  string str_comment_out = "//";
  string str_order = "order:";

  // list sensor id for dumpin.cfg of dual camera
  string str_sensor_id;

  str_sensor_id = autogen_ins->mapSensorId[static_cast<eSensorId>(m_sensor_id)];
  str_sensor_id = "-" + str_sensor_id + "-";

  m_cfg_frames.clear();

  // parsing cfg file for items and request numbers
  vector<int> requests;
  vector<mtk_tuning_cfg_item> items;
  vector<uint32_t> order_list;
  uint32_t main_verion = 0;
  uint32_t sub_version = 0;
  while (std::getline(infile, str)) {
    if (string::npos != str.find(str_order) && str.length() > 3) {
      // parsing frame order
      istringstream in(str.substr(str_order.length(), str.length()));

      string frame_id;
      while (getline(in, frame_id, ' ')) {
        if (frame_id.length())
          order_list.push_back(std::stoi(frame_id));
      }
    } else if (string::npos != str.find(CFG_VERSION_STR) && str.length() > 3) {
      Extract_Version(&str, main_verion, sub_version);
    } else if (string::npos == str.find(str_comment_out) && str.length() > 3) {
      // parsing items
      mtk_tuning_cfg_item item = {};
      Extract_Configure_Item(&str, item);
      items.push_back(item);
      requests.push_back(item.frameNo);
    }
  }

  // sort the request numbers
  map<int, int> request_to_index;
  std::sort(requests.begin(), requests.end());
  requests.erase(std::unique(requests.begin(), requests.end()), requests.end());

  // order the framd id
  if (order_list.size() != 0) {
    for (int i = 0; i < order_list.size(); i++) {
      for (int j = 0; j < requests.size(); j++) {
        if ((requests[j] == order_list[i]) && (j != i)) {
          move(requests, j, i);
          break;
        }
      }
    }
  }

  // for example : request_to_index[123] = 0, request_to_index[124] = 1
  for (int i = 0; i < requests.size(); i++) {
    request_to_index[requests[i]] = i;
    // MY_LOGD("request_to_index[%d]=%d", requests[i], i);
  }

  m_cfg_frames.resize(requests.size());

  // Use request number to update m_cfg_frames
  for (int i = 0; i < items.size(); i++) {
    bool is_current_camera = false;

    if (string::npos != items[i].answer.find(str_sensor_id))
      is_current_camera = true;
    else
      is_current_camera = false;

    if (is_current_camera) {
      int index = request_to_index[items[i].frameNo];
      string key;
      key = items[i].module + "," + items[i].stage + "," +
            std::to_string(items[i].layer) + "," +
            std::to_string(items[i].action);
      m_cfg_frames[index].items[key] = items[i];
      if ((items[i].module.find("IMGO")) != string::npos) {
        if (items[i].subitem.valid && items[i].subitem.sensorMode >= 0) {
          formats[items[i].subitem.sensorMode] = items[i].subitem;
          MY_LOGD("%s : v(%d) fmt(%d) Bits(%d) SensorM(%d) FeatueM(%d)",
            items[i].answer.c_str(), items[i].subitem.valid,
            items[i].subitem.imageFormat, items[i].subitem.imageBits,
            items[i].subitem.sensorMode, items[i].subitem.featureMode);
        }
      }
      if (items[i].action == NSIspTuning::EAction_Video) {
        Extract_Prefix(&items[i].answer, m_cfg_frames[index].video_timestamp,
                       m_cfg_frames[index].video_request_id,
                       m_cfg_frames[index].video_frame_id);
      } else {
        Extract_Prefix(&items[i].answer, m_cfg_frames[index].timestamp,
                       m_cfg_frames[index].request_id,
                       m_cfg_frames[index].frame_id);
      }
    }
  }

  /*for (int i = 0; i < m_cfg_frames.size(); i++) {
    map<string, mtk_tuning_cfg_item>::iterator it;
    for (it = m_cfg_frames[i].items.begin(); it != m_cfg_frames[i].items.end();
         it++) {
      MY_LOGD("m_cfg_frames[%d].items[%s]->module=%s, file=%s", i,
              it->first.c_str(), it->second.module.c_str(),
              it->second.answer.c_str());
    }
  }*/
  MY_LOGD("cfg_frames.size(%zu)", m_cfg_frames.size());
  return;
}

void OdtUtils::write_info(string file) {
  if (m_cfg_path.size()) {
    string log_file = m_cfg_path + "_log";
    FILE* p_file;
    p_file = fopen(log_file.c_str(), "a");
    if (p_file != NULL) {
      string data = file + "\n";

      if (fputs(data.c_str(), p_file))
        MY_LOGD("%s", data.c_str());
      if (fclose(p_file))
        MY_LOGD("<%s> fclose file error!!!", log_file.c_str());
    }
  }
  return;
}

}  // namespace TuningUtils
}  // namespace NSCam
