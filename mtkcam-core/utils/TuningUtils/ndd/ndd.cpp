/* Copyright Statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein
 * is confidential and proprietary to MediaTek Inc. and/or its licensors.
 * Without the prior written permission of MediaTek inc. and/or its licensors,
 * any reproduction, modification, use or disclosure of MediaTek Software,
 * and information contained herein, in whole or in part, shall be strictly
 * prohibited.
 *
 * MediaTek Inc. (C) 2020. All rights reserved.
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

#define LOG_TAG "NDD"

#include <EAction_string.h>
#include <EFeature_string.h>
#include <EStage_string.h>
#include <assert.h>
#include <mtkcam-interfaces/hw/camsys/pipe_mgr/PipeMgrDefs.h>
#include <mtkcam-interfaces/utils/ScenarioRecorder/IScenarioRecorder.h>
#include <mtkcam-interfaces/utils/ScenarioRecorder/ScenarioRecorderDef.h>
#include <mtkcam-interfaces/utils/TuningUtils/CommonRule.h>
#include <mtkcam-interfaces/utils/debug/Properties.h>
#include <mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h>
#include <mtkcam-interfaces/utils/ndd/INdd.h>
#include <mtkcam-interfaces/utils/odt/IOnDeviceTuning.h>
#include <mtkcam-interfaces/utils/std/Time.h>
#include <mtkcam-interfaces/utils/std/Trace.h>
#include <mtkcam-interfaces/utils/std/ULog.h>

#include <ndd/inc/ndd.h>
#include <ndd/inc/ndd_limit_speed.h>

#include <dirent.h>
#include <stdlib.h>
#include <sys/prctl.h>
#include <sys/stat.h>
#include <sys/types.h>

#include <ctime>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <memory>
#include <queue>
#include <sstream>
#include <string>
#include <utility>
#include <vector>
#include <regex>

CAM_ULOG_DECLARE_MODULE_ID(MOD_UTILITY);

#define NDD_LOGV(fmt, arg...) CAM_ULOGMV("[%s] " fmt, __FUNCTION__, ##arg)
#define NDD_LOGD(fmt, arg...) CAM_ULOGMD("[%s] " fmt, __FUNCTION__, ##arg)
#define NDD_LOGI(fmt, arg...) CAM_ULOGMI("[%s] " fmt, __FUNCTION__, ##arg)
#define NDD_LOGW(fmt, arg...) CAM_ULOGMW("[%s] " fmt, __FUNCTION__, ##arg)
#define NDD_LOGE(fmt, arg...) CAM_ULOGME("[%s] " fmt, __FUNCTION__, ##arg)
#define NDD_LOGA(fmt, arg...) CAM_ULOGM_ASSERT("[%s] " fmt, __FUNCTION__, ##arg)
#define NDD_LOGF(fmt, arg...) CAM_ULOGM_FATAL("[%s] " fmt, __FUNCTION__, ##arg)
#define NDD_DEBUG(fmt, arg...) \
  if (debuging)                \
  NDD_LOGD(fmt, ##arg)

#define PROPERTY_VALUE_MAX 256
#define MAP_SIZE 20
#define EFEATURE_ARR_SIZE ((sizeof(strEFeature)) / sizeof(char*))
#define ESTAGE_ARR_SIZE ((sizeof(strEStage)) / sizeof(char*))

#define PROPERTY_ROOT_PATH "vendor.debug.ndd.rootpath"
#define PROPERTY_CFG_PATH "vendor.debug.ndd.cfgpath"
#define PROPERTY_SENSOR_LIST "vendor.debug.ndd.sensor_list"
#define PROPERTY_SENSOR_DUMP "vendor.debug.ndd.sensor_dump"
#define PROPERTY_SUB_FOLDER "vendor.debug.ndd.subdir"
#define PROPERTY_DIRECT_WRITE "vendor.debug.ndd.direct_write"
#define PROPERTY_DEBUG "vendor.debug.ndd.debuging"
#define PROPERTY_PREVIEW_COUNT "vendor.debug.ndd.prv_ready"
#define PROPERTY_GEN_CFG "vendor.debug.ndd.gen_cfg"
#define PROPERTY_LIMITED_SIZE "vendor.debug.ndd.limited_size"
#define PROPERTY_ENABLE_MERGE "vendor.debug.ndd.enable_merge"
#define PROPERTY_DUMP_SIZE_1 "vendor.debug.ndd.dump_size"
#define PROPERTY_DUMP_SIZE_2 "vendor.debug.file_cache.dump_size"
#define PROPERTY_AFTER_LSC "vendor.debug.ndd.after_lsc"
#define PROPERTY_AFTER_BPC "vendor.debug.ndd.after_bpc"
#define PROPERTY_AFTER_LTM "vendor.debug.ndd.after_ltm"
#define PROPERTY_IMGO_BIT "vendor.debug.ndd.imgo_bit"
#define PROPERTY_KEPP_COUNT "vendor.debug.ndd.keep_count"
#define PROPERTY_CHECK_COUNT "vendor.debug.ndd.check_count"

// short solution : filter action
#define PROPERTY_ACTION_ENABLE "vendor.debug.ndd.action_enable"

#define ROOT_FOLDER "/data/vendor/camera_dump/"
#define DEFAULT_FOLDER "default_dump"

#define MERGE_FORMAT "find . -not -ipath '.*IMGO*' -a " \
                     "-not -ipath '.*IMGI_T1*' -a "     \
                     "-not -ipath '.*.tar' "            \
                     "| grep -E '%s-[0-9]{4}-%s' "      \
                     "| xargs tar -cf '%s.tar' && "     \
                     "find . -not -ipath '.*IMGO*' -a " \
                     "-not -ipath '.*IMGI_T1*' -a "     \
                     "-not -ipath '.*.tar' "            \
                     "| grep -E '%s-[0-9]{4}-%s' "      \
                     "| xargs rm -rf"

using NSCam::camsys::pipemgr::isp7::MainStreamPathControl;
using NSCam::TuningUtils::IOdtUtils;
using NSCam::TuningUtils::scenariorecorder::DebugSerialNumInfo;
using NSCam::TuningUtils::scenariorecorder::ResultParam;
using std::atomic;
using std::chrono::microseconds;
using std::chrono::system_clock;
using std::condition_variable;
using std::fstream;
using std::lock_guard;
using std::make_pair;
using std::make_unique;
using std::mutex;
using std::ostringstream;
using std::queue;
using std::string;
using std::stringstream;
using std::thread;
using std::to_string;
using std::unique_lock;
using std::unique_ptr;
using std::unordered_map;
using std::vector;
using std::regex;
using std::sregex_iterator;

namespace NSCam {
namespace TuningUtils {

Ndd::Ndd() {
  autogen_ins = NddAutoGenExcel2C::getInstance();
}

Ndd* Ndd::getInstance() {
  static Ndd instance;

  return &instance;
}

INdd* INdd::getInstance() {
  return Ndd::getInstance();
}

void Ndd::stream_on(vector<int32_t> sensor_id, uint32_t uniqueKey) {
  if (thd_num == 0) {
    return;
  }

  /* Debuging Related*/
  debuging = NSCam::Utils::Properties::property_get_int32(PROPERTY_DEBUG, 0);
  gen_cfg = NSCam::Utils::Properties::property_get_int32(PROPERTY_GEN_CFG, 0);
  limited_size =\
      NSCam::Utils::Properties::property_get_int32(PROPERTY_LIMITED_SIZE, 0);
  enable_merge =\
      NSCam::Utils::Properties::property_get_int32(PROPERTY_ENABLE_MERGE, 0);
  keep_count =\
      NSCam::Utils::Properties::property_get_int32(PROPERTY_KEPP_COUNT, 0);
  check_upper_bound =\
      NSCam::Utils::Properties::property_get_int32(PROPERTY_CHECK_COUNT, 10);

  string sensor_id_list = "";
  for (int32_t sensor_idx : sensor_id) {
    sensor_id_list += to_string(sensor_idx) + ',';
    allowed_dump_sensor_id_set.insert(sensor_idx);
    if (!keep_count) {
      prv_dump_counter_map[sensor_idx] = 0;
      allowed_dump_prv_id_map[sensor_idx].clear();
    }
  }

  sensor_id_list.pop_back();  // remove the last redundant comma
  NSCam::Utils::Properties::property_set(PROPERTY_SENSOR_LIST,
                                         sensor_id_list.c_str());
  NDD_LOGD("This config has sensor id list: %s", sensor_id_list.c_str());

  {
    lock_guard<mutex> lock(conveyormtx);

    /* Config File Related */
    char cfg_file[PROPERTY_VALUE_MAX] = {'\0'};
    NSCam::Utils::Properties::property_get(PROPERTY_CFG_PATH, cfg_file, "");
    parse_config(string(cfg_file));

    /* Root directory Related */
    char root_file[PROPERTY_VALUE_MAX] = {'\0'};
    NSCam::Utils::Properties::property_get(PROPERTY_ROOT_PATH, root_file,
                                           ROOT_FOLDER);
    root_path = string(root_file);

    /* Sub directory Related */
    subdirectory =
        NSCam::Utils::Properties::property_get_int32(PROPERTY_SUB_FOLDER, 0);

    /* memcpy or direct fwrite() to storage Related */
    direct_write =
        NSCam::Utils::Properties::property_get_int32(PROPERTY_DIRECT_WRITE, 0);

    action_enable = NSCam::Utils::Properties::property_get_int32(
        PROPERTY_ACTION_ENABLE, -1);

    stringstream ss;
    ss << std::setw(9) << std::setfill('0') << uniqueKey;

    if (subdirectory) {
      file_path = root_path + "UKey" + ss.str();
    } else {
      file_path = root_path + DEFAULT_FOLDER;
    }
  }

  alive_count++;
  return;
}

void Ndd::stream_off(vector<int32_t> sensor_id) {
  if (thd_num == 0) {
    return;
  }

  if (alive_count < 2) {
    lock_guard<mutex> lock(conveyormtx);

    string sensor_id_list = "";
    for (int32_t sensor_idx : sensor_id) {
      sensor_id_list += to_string(sensor_idx) + ',';
    }
    sensor_id_list.pop_back();

    NDD_LOGD("Remove sensor id list %s", sensor_id_list.c_str());

    allowed_dump_sensor_id_set.clear();
    allowed_dump_prv_id_map.clear();
    if (!keep_count) {
      prv_dump_counter_map.clear();
      dump_rules.clear();
    }

    // guarantee all buffer are written to file.
    rwcv_write.notify_all();
    rwcv_clone.notify_all();
  }

  alive_count--;
  return;
}

void Ndd::extra_device_on() {
  if (thd_num == 0) {
    return;
  }

  NDD_LOGD("alive_count(%d)", alive_count.load());
  alive_count++;
}

void Ndd::extra_device_off() {
  if (thd_num == 0) {
    return;
  }

  if (alive_count < 2) {
    lock_guard<mutex> lock(conveyormtx);

    allowed_dump_sensor_id_set.clear();
    allowed_dump_prv_id_map.clear();
    if (!keep_count) {
      prv_dump_counter_map.clear();
      dump_rules.clear();
    }

    // guarantee all buffer are written to file.
    rwcv_write.notify_all();
    rwcv_clone.notify_all();
  }

  NDD_LOGD("alive_count(%d)", alive_count.load());
  alive_count--;
}

void Ndd::frame_begin(int32_t sensor_idx, int32_t frm_no) {
  if (thd_num == 0) {
    return;
  }

  // Handle properties mainly in frame_begin()
  int32_t preview_ready = 0;
  char sensor_permission[PROPERTY_VALUE_MAX] = {'\0'};

  preview_ready =
      NSCam::Utils::Properties::property_get_int32(PROPERTY_PREVIEW_COUNT, 0);

  NSCam::Utils::Properties::property_get(PROPERTY_SENSOR_DUMP,
                                         sensor_permission, "0");

  if (string(sensor_permission) != last_property_sensor_permission) {
    last_property_sensor_permission = string(sensor_permission);
    NDD_LOGW("Sensor Permission Received (%s)",
             last_property_sensor_permission.c_str());

    if (last_property_sensor_permission[0] == '-') {
      allowed_dump_sensor_id_set.erase(abs(atoi(sensor_permission)));
    } else {
      allowed_dump_sensor_id_set.insert(atoi(sensor_permission));
    }
  }

  if (preview_ready != last_property_prv_dump_count) {
    last_property_prv_dump_count = preview_ready;
    NDD_LOGW("Preview Dump Request Count Received (%d)",
             last_property_prv_dump_count.load());

    // All the counters must be renewed
    for (auto& it : prv_dump_counter_map)
      it.second = last_property_prv_dump_count;

    // All the allowed dump frm_id must be recounted
    for (auto& it : allowed_dump_prv_id_map)
      it.second.clear();
  }

  // multi-camera dynamic open camera, then count of new camera
  // align the count of existed camera.
  if (prv_dump_counter_map[sensor_idx] == 0 &&
      last_property_prv_dump_count != 0) {
    int32_t align_count = 0;
    for (auto& it : prv_dump_counter_map) {
      if (it.second != 0 && it.second > align_count)
        align_count = it.second;
    }
    if (align_count != 0 && align_count != preview_ready) {
      prv_dump_counter_map[sensor_idx] = align_count;
      NDD_LOGD("sensor(%d) align count(%d)", sensor_idx, align_count);
    }
  }

  if (prv_dump_counter_map[sensor_idx]-- > 0) {
    allowed_dump_prv_id_map[sensor_idx].insert(frm_no);
  } else {
    if (allowed_dump_sensor_id_set.find(sensor_idx) !=
        allowed_dump_sensor_id_set.end()) {
      if (last_property_prv_dump_count != 0) {
        last_property_prv_dump_count = 0;
        NSCam::Utils::Properties::property_set(PROPERTY_PREVIEW_COUNT, "0");
        NDD_LOGD("sensor(%d) :Reset prv_ready to 0", sensor_idx);
        if (enable_merge) {
          trigger_count++;
          rwcv_merge.notify_all();
          NDD_LOGD("Start merge after prv_ready = 0, count = %d",
                   trigger_count.load());
        }
      }
    }
  }

  return;
}

void Ndd::frame_end(int32_t sensor_idx, int32_t frm_no) {
  if (thd_num == 0) {
    return;
  }

  auto odt = IOdtUtils::getInstance(sensor_idx);
  if (odt && gen_cfg)
    odt->write_frame_end(frm_no);

  return;
}

void Ndd::extra_frame_begin(int32_t /* sensor_idx */, int32_t /* frm_no */) {
  return;
}

void Ndd::extra_frame_end(int32_t sensor_idx, int32_t frm_no) {
  frame_end(sensor_idx, frm_no);
  return;
}

int Ndd::query_file_path(eCategory category,
                         eModule module,
                         NddData& data,
                         char* output,
                         const char* file,
                         int line) {
  if (!is_ndd_data_valid(category, module, data)) {
    return 1;
  }

  bool is_rename = false;
  int32_t timestamp = 0;
  int32_t request_id = 0;
  int32_t frame_id = 0;
  auto odt = IOdtUtils::getInstance((int32_t)data.sensorId);
  if (odt) {
    mtk_tuning_cfg_prefix prefix = odt->get_cfg_prefix(data.frameNo,
                                                       data.action);
    if (!prefix.error) {
      timestamp = data.timestamp;
      request_id = data.requestNo;
      frame_id = data.frameNo;
      is_rename = true;

      data.timestamp = prefix.timestamp;
      data.requestNo = prefix.request_id;
      data.frameNo = prefix.frame_id;
    }
  }

  string file_name = get_filename(category, module, data, nullptr);
  string write_name = file_path + '/' + file_name;

  if (!strncpy(output, write_name.c_str(), write_name.size())) {
    NDD_DEBUG("strncpy error");
  }

  dumpInfo query_req =
      dumpInfo(unique_ptr<vector<char>>(nullptr), nullptr, category,
               module, data, write_name, nullptr, string(file), line);

  dump_info_scenario_recorder(query_req);

  NDD_DEBUG("Queried File Path: %s", write_name.c_str());

  if (is_rename) {
    data.timestamp = timestamp;
    data.requestNo = request_id;
    data.frameNo = frame_id;
  }
  return 0;
}

void Ndd::submit_request(eCategory category,
                         eModule module,
                         NddData& data,
                         const void* buffer,
                         int size,
                         INddCloneListener* listener,
                         const char* file,
                         int line) {
  if (!is_ndd_data_valid(category, module, data)) {
    return;
  }

  make_ndd_dir((int32_t)data.sensorId, data.timestamp);

  bool is_rename = false;
  int32_t timestamp = data.timestamp;
  int32_t request_id = data.requestNo;
  int32_t frame_id = data.frameNo;
  auto odt = IOdtUtils::getInstance((int32_t)data.sensorId);
  if (odt) {
    mtk_tuning_cfg_prefix prefix = odt->get_cfg_prefix(data.frameNo,
                                                       data.action);
    if (!prefix.error) {
      is_rename = true;

      data.timestamp = prefix.timestamp;
      data.requestNo = prefix.request_id;
      data.frameNo = prefix.frame_id;
    }
  }

  string file_name = get_filename(category, module, data, nullptr);
  string write_name = file_path + '/' + file_name;

  microseconds start_time =
      duration_cast<microseconds>(system_clock::now().time_since_epoch());
  CAM_TRACE_FMT_BEGIN("NDD_BUFFER_%s", autogen_ins->mapModule[module].c_str());

  bool limited_write = false;
  if (limited_size && (heap_size > limited_size))
    limited_write = true;

  bool merge_write = false;
  if (enable_merge && module != eModule::kREG_P1 &&
      category == eCategory::kSTREAMING)
    merge_write = true;

  if (!direct_write && !limited_write) {
    dumpInfo req = dumpInfo(transfer(buffer, size), nullptr, category,
                            module, data, write_name, listener,
                            string(file), line);

    if (req.buffer != nullptr) {
      unique_lock<mutex> lock(conveyormtx);

      conveyor_write.push(std::move(req));
      rwcv_write.notify_all();
    } else {
      NDD_LOGE("Allocation failed, hence dump right away, heap size: %"
               PRId64, heap_size.load());
      FILE* fp = fopen(write_name.c_str(), "wb");

      if (fp == NULL) {
        NDD_LOGE("FILE open errorno: %s", ::strerror(errno));
        CAM_TRACE_FMT_END();
        return;
      } else {
        int n = fwrite(buffer, sizeof(char), size, fp);
        if (n != size)
          NDD_LOGE("<%s> write error!!!", write_name.c_str());

        if (fclose(fp))
          NDD_LOGE("<%s> fclose file error!!!", write_name.c_str());
      }
    }
  } else {
    FILE* fp = fopen(write_name.c_str(), "wb");

    if (fp == NULL) {
      NDD_LOGE("Direct Dump FILE open errorno: %s", ::strerror(errno));
      CAM_TRACE_FMT_END();
      return;
    } else {
      CAM_TRACE_FMT_BEGIN("direct write");
      int n = fwrite(buffer, sizeof(char), size, fp);

      if (n != size)
        NDD_LOGE("<%s> write error!!!", write_name.c_str());

      if (fclose(fp))
        NDD_LOGE("<%s> fclose file error!!!", write_name.c_str());
      CAM_TRACE_FMT_END();
    }
  }
  CAM_TRACE_FMT_END();
  microseconds end_time =
      duration_cast<microseconds>(system_clock::now().time_since_epoch());

  dump_info_odt_cfg(data, category, module, write_name);

  // reset check count for merge file
  if (check_count) {
    NDD_LOGD("reset check_count(%d -> 0)", check_count.load());
    check_count = 0;
  }

  if (data.feature >= 0) {
    NDD_DEBUG("Listener(%p) "
      "(%s/%d,%s/%d,%s/%d) time(%lldns) size(%d) heap(%" PRId64 ") "
      "Upcoming write_name: %s",
      listener, strEFeature[data.feature], data.feature,
      autogen_ins->mapCategory[category].c_str(), category,
      autogen_ins->mapModule[module].c_str(), module,
      (end_time.count() - start_time.count()), size, heap_size.load(),
      write_name.c_str());
  } else {
    NDD_DEBUG("data.feature < 0 is invalid");
  }

  if (is_rename) {
    data.timestamp = timestamp;
    data.requestNo = request_id;
    data.frameNo = frame_id;
  }
  return;
}

void Ndd::submit_request(eCategory category,
                         eModule module,
                         NddData& data,
                         mcam::IImageBuffer* buffer,
                         INddCloneListener* listener,
                         const char* file,
                         int line) {
  if (!is_ndd_data_valid(category, module, data)) {
    if (listener != nullptr)
      listener->notify(module, data, reinterpret_cast<void*>(buffer));
    return;
  }

  make_ndd_dir((int32_t)data.sensorId, data.timestamp);

  bool is_rename = false;
  int32_t timestamp = data.timestamp;
  int32_t request_id = data.requestNo;
  int32_t frame_id = data.frameNo;

  // if ODT is enable, the rename the file name from ODT utils
  auto odt = IOdtUtils::getInstance((int32_t)data.sensorId);
  if (odt) {
    mtk_tuning_cfg_prefix prefix = odt->get_cfg_prefix(data.frameNo,
                                                       data.action);
    if (!prefix.error) {
      is_rename = true;

      data.timestamp = prefix.timestamp;
      data.requestNo = prefix.request_id;
      data.frameNo = prefix.frame_id;
    }
  }

  // The following function call will modify variable: data
  shared_ptr<mcam::IImageBuffer> extract = handleimgbuf(data, buffer);

  // get the file name and  file path
  string file_name = get_filename(category, module, data, buffer);
  string write_name = file_path + '/' + file_name;

  // record the dump file to odt cfg
  dump_info_odt_cfg(data, category, module, write_name, buffer);

  // restore NDD data
  if (is_rename) {
    data.timestamp = timestamp;
    data.requestNo = request_id;
    data.frameNo = frame_id;
  }

  dumpInfo req = dumpInfo(unique_ptr<vector<char>>(nullptr), buffer, category,
                          module, data, write_name, listener,
                          string(file), line);

  // clone data from source
  microseconds start_time =
      duration_cast<microseconds>(system_clock::now().time_since_epoch());
  CAM_TRACE_FMT_BEGIN("NDD_IMAGE_%s", autogen_ins->mapModule[module].c_str());
  if (listener != nullptr) {
    NDD_DEBUG("imgbuf(%p) bufferheap(%p) listener(%p)",
      req.imgbuf, req.imgbuf->getImageBufferHeap().get(), req.listener);
    unique_lock<mutex> lock(conveyormtx);

    conveyor_clone.push(std::move(req));
    rwcv_clone.notify_all();
  } else {
    // TODO(MTK): REFINE dump ImageBuffer here: filename regenerate?
    buffer->saveToFile(req.write_name.c_str());
    dump_info_scenario_recorder(req);
  }
  CAM_TRACE_FMT_END();
  microseconds end_time =
      duration_cast<microseconds>(system_clock::now().time_since_epoch());

  // reset check count for merge file
  if (check_count) {
    NDD_LOGD("reset check_count(%d -> 0)", check_count.load());
    check_count = 0;
  }

  size_t size = 0;
  for (size_t i = 0; i < buffer->getPlaneCount(); i++)
    size += buffer->getBufSizeInBytes(i);
  if (data.feature >= 0) {
    NDD_DEBUG("Listener(%p) "
        "(%s/%d,%s/%d,%s/%d) time(%lluns) size(%zu) Upcoming image buffer: %s",
        listener, strEFeature[data.feature], data.feature,
        autogen_ins->mapCategory[category].c_str(), category,
        autogen_ins->mapModule[module].c_str(), module,
        (end_time.count() - start_time.count()), size, write_name.c_str());
  } else {
    NDD_DEBUG("data.feature < 0 is invalid");
  }

  if (enable_merge && module == eModule::kJPG) {
    trigger_count++;
    rwcv_merge.notify_all();
    NDD_LOGD("Start merge after JPG, count = %d", trigger_count.load());
  }
  return;
}

void Ndd::consume_request(int thd_idx) {
  std::string cur_thd_name = "NDD_THD_" + std::to_string(thd_idx);
  if (!::prctl(PR_SET_NAME, cur_thd_name.c_str(), 0, 0, 0)) {
    NDD_DEBUG("prctl error");
  }

  NDD_LOGD("+");
  while (1) {
    unique_lock<mutex> lock(conveyormtx);

    condition_variable* rwcv =
      (thd_idx == 0) ? &rwcv_write : &rwcv_clone;
    queue<dumpInfo>* conveyor =
      (thd_idx == 0) ? &conveyor_write : &conveyor_clone;

    if (conveyor->empty() && alive)
      rwcv->wait(lock);

    if (!conveyor->empty()) {
      CAM_TRACE_FMT_BEGIN("write");
      dumpInfo takeaway = std::move(conveyor->front());
      conveyor->pop();
      lock.unlock();

      int ret = dump_to_file(takeaway);

      CAM_TRACE_FMT_BEGIN("scenario");
      if (ret == 0) {
        dump_info_scenario_recorder(takeaway);
      } else {
        NDD_LOGE("Dump Failed");
      }
      CAM_TRACE_FMT_END();

      if (takeaway.buffer != nullptr) {
        heap_size -= (*(takeaway.buffer)).size();
        NSCam::Utils::Properties::property_set(
          PROPERTY_DUMP_SIZE_1, std::to_string(heap_size).c_str());
      }
      CAM_TRACE_FMT_END();

      /*CAM_TRACE_FMT_BEGIN("sh");
      if (heap_size == 0) {
        ret = system("/data/vendor/camera_dump/camsys_converter.sh");
        ret = system("/data/vendor/camera_dump/rm_log.sh");
      }
      CAM_TRACE_FMT_END();*/
    } else {
      lock.unlock();
    }

    if (!alive)
      break;
  }

  NDD_LOGD("-");
  return;
}

void Ndd::consume_merge_file(int thd_idx) {
  std::string cur_thd_name = "NDD_THD_" + std::to_string(thd_idx);
  if (!::prctl(PR_SET_NAME, cur_thd_name.c_str(), 0, 0, 0)) {
    NDD_DEBUG("prctl error");
  }

  NDD_LOGD("+");

  while (1) {
    unique_lock<mutex> lock(conveyormtx);

    if (alive && (trigger_count == 0))
      rwcv_merge.wait(lock);
    trigger_count = 0;
    lock.unlock();

    CAM_TRACE_FMT_BEGIN("Merge");
    // check dump size is 0, then merge files
    int bin_size =
      NSCam::Utils::Properties::property_get_int32(PROPERTY_DUMP_SIZE_1, 0);
    int img_size =
      NSCam::Utils::Properties::property_get_int32(PROPERTY_DUMP_SIZE_2, 0);

    while (bin_size || img_size || check_count < check_upper_bound) {
      NDD_LOGD("bin_size(%d), img_size(%d), check_count(%d < %d)",
        bin_size, img_size, check_count.load(), check_upper_bound.load());
      usleep(50000);
      bin_size =
        NSCam::Utils::Properties::property_get_int32(PROPERTY_DUMP_SIZE_1, 0);
      img_size =
        NSCam::Utils::Properties::property_get_int32(PROPERTY_DUMP_SIZE_2, 0);
      if (bin_size || img_size)
        check_count = 0;
      else
        check_count++;
    }

    mergeFiles();

    CAM_TRACE_FMT_END();

    if (!alive)
      break;
  }

  NDD_LOGD("-");
  return;
}

string Ndd::get_filename(eCategory category,
                         eModule module,
                         NddData& data,
                         mcam::IImageBuffer* imgbuf) {
  string filename = "";
  if (data.feature >=0) {
  string key = string(strEFeature[data.feature]) + ',' +
               string(strEStage[data.stage]) + ',' +
               autogen_ins->mapCategory[category] + ',' +
               autogen_ins->mapModule[module];
  string format = dump_rules[key].format;

  size_t left = string::npos;

  /* The following block is for substitution for invalid elements*/
  /* Still need to dump the file, yet with warning filename */
  if ((int32_t)data.stage < 0 || data.stage >= ESTAGE_ARR_SIZE - 1) {
    NDD_LOGE("Invalid Stage(%d), force it to -1", data.stage);
    // data.stage = -1;
  }

  if ((int32_t)data.sensorId < 0 ||
      (int32_t)data.sensorId > autogen_ins->mapSensorId.size() - 1) {
    NDD_LOGE("Invalid SensorId(%d), force it to -1", data.sensorId);
    // data.sensorId = -1;
  }

  while ((left = format.find('[')) != string::npos) {
    size_t right = string::npos;

    if ((right = format.find(']', left)) != string::npos) {
      string pattern = format.substr(left + 1, right - left - 1);

      if (pattern == "Format") {  // "format": extension from CommonRule.h
        if (imgbuf == nullptr) {
          NDD_LOGE("FORMAT is not allowed used for simple array!");
        } else {
          filename += format.substr(0, left) +
                      string(IMAGE_FORMAT_TO_FILE_EXT(imgbuf->getImgFormat()));
        }
      } else {
        // Get the pointer to member function
        string (NddAutoGenExcel2C::*pmfn)(NddData&) =
            (autogen_ins->convert_names[pattern]);

        // Call the member function via member function pointer
        filename += format.substr(0, left) + (autogen_ins->*pmfn)(data);
      }
      format = format.substr(right + 1);
    } else {
      NDD_LOGE("Wrong string format!");
    }
  }

  filename += format.size() ? format : "";

  return filename;
  } else {
    NDD_DEBUG("data.feature < 0 is invalid");
    return "";
  }
}

int Ndd::is_enable_ndd() {
  return thd_num;
}

int Ndd::is_enable_dump(const NddData& data,
                        eCategory category,
                        eModule module) {
  if (!is_filename_valid(category, module, data))
    return 0;

  unique_lock<mutex> lock(configmtx);
  int enable = 0;
  int isBssFrame = 0;
  int bss_enable = 0;
  if (data.feature >= 0) {
    string key = string(strEFeature[data.feature]) + ',' +
                 strEStage[data.stage] + ',' +
                 autogen_ins->mapCategory[category] + ',' +
                 autogen_ins->mapModule[module];

    enable = dump_rules[key].enable;
    isBssFrame = dump_rules[key].isBssFrame;

    if ((!isBssFrame) || (isBssFrame && data.isBssFrame == 1)) {
      bss_enable = 1;
    }

    if (!(enable && bss_enable)) {
      NDD_DEBUG("Data Dump disabled under given conditions: (%s, %s, %s, %s)"
                ", enable(%d) isBssFrame(%d,%d)",
                strEFeature[data.feature],
                strEStage[data.stage],
                (autogen_ins->mapCategory[category]).c_str(),
                (autogen_ins->mapModule[module]).c_str(),
                enable, isBssFrame, data.isBssFrame);
    }
    return enable && bss_enable;
  } else {
    NDD_DEBUG("data.feature < 0 is invalid");
    return 0;
  }
}

int Ndd::is_enable_dumpin(const NddData& data,
                          eCategory category,
                          eModule module) {
  if (!is_filename_valid(category, module, data))
    return 0;

  unique_lock<mutex> lock(configmtx);
  if (data.feature >= 0) {
  string key = string(strEFeature[data.feature]) + ',' + strEStage[data.stage] +
               ',' + autogen_ins->mapCategory[category] + ',' +
               autogen_ins->mapModule[module];
  return dump_rules[key].dumpin;
  } else {
    NDD_DEBUG("data.feature < 0 is invalid");
      return 0;
  }
}

void Ndd::notify_disable(NddData data, eCategory category, eModule module) {
  if (!is_ndd_data_valid(category, module, data)) {
    return;
  }

  auto odt = IOdtUtils::getInstance((int32_t)data.sensorId);
  if (odt) {
    mtk_tuning_cfg_prefix prefix = odt->get_cfg_prefix(data.frameNo,
                                                       data.action);
    if (!prefix.error) {
      data.timestamp = prefix.timestamp;
      data.requestNo = prefix.request_id;
      data.frameNo = prefix.frame_id;
    }
  }

  disabled_info_scenario_recorder(data, module);

  return;
}

int Ndd::align_uniquekey(const IMetadata& src, IMetadata& dest) {
  int ret = 0;
  int32_t src_timestamp, src_request_id, src_frame_id = 0;
  int32_t dest_timestamp, dest_request_id, dest_frame_id = 0;

  ret = query_uniquekey(src, src_timestamp, src_request_id, src_frame_id);
  if (ret != 0)
    return -1;
  ret = query_uniquekey(dest, dest_timestamp, dest_request_id, dest_frame_id);
  if (ret != 0)
    return -1;
  ret = update_uniquekey(dest, src_timestamp, src_request_id, dest_frame_id);
  return ret;
}

int Ndd::update_uniquekey(IMetadata& dest,
                          int32_t timestamp,
                          int32_t request_id,
                          int32_t frame_id) {
  IMetadata::IEntry entry(MTK_NDD_INFORMATION_KEY);
  int64_t ndd_key = 0;
  ndd_key = compose_ndd_key(timestamp, request_id, frame_id);
  entry.push_back(ndd_key, Type2Type<MINT64>());
  return dest.update(entry.tag(), entry);
}

int Ndd::query_uniquekey(const IMetadata& src,
                         int32_t& timestamp,
                         int32_t& request_id,
                         int32_t& frame_id) {
  MINT64 ndd_key = 0;
  NSCam::IMetadata::IEntry entry = src.entryFor(MTK_NDD_INFORMATION_KEY);
  if ((entry.tag() != NSCam::IMetadata::IEntry::BAD_TAG) &&
      (!entry.isEmpty())) {
    ndd_key = entry.itemAt(0, NSCam::Type2Type<MINT64>());
  }

  if (ndd_key != 0) {
    timestamp = static_cast<int32_t>(ndd_key >> NDD_TIMESTAMP_SHIFT);
    request_id =
        static_cast<int32_t>((ndd_key >> NDD_REQUEST_ID_SHIFT) & 0xffff);
    frame_id = static_cast<int32_t>((ndd_key >> NDD_FRAME_ID_SHIFT) & 0xffff);
  } else {
    NSCam::IMetadata::IEntry pipeline_key_entry =
        src.entryFor(MTK_PIPELINE_UNIQUE_KEY);
    if ((pipeline_key_entry.tag() != NSCam::IMetadata::IEntry::BAD_TAG) &&
        (!pipeline_key_entry.isEmpty())) {
      timestamp = pipeline_key_entry.itemAt(0, NSCam::Type2Type<MINT32>());
    } else {
      return -1;
    }

    NSCam::IMetadata::IEntry req_entry =
        src.entryFor(MTK_PIPELINE_REQUEST_NUMBER);
    if ((req_entry.tag() != NSCam::IMetadata::IEntry::BAD_TAG) &&
        (!req_entry.isEmpty())) {
      request_id = req_entry.itemAt(0, NSCam::Type2Type<MINT32>());
    } else {
      return -1;
    }

    NSCam::IMetadata::IEntry frame_entry =
        src.entryFor(MTK_PIPELINE_FRAME_NUMBER);
    if ((frame_entry.tag() != NSCam::IMetadata::IEntry::BAD_TAG) &&
        (!frame_entry.isEmpty())) {
      frame_id = frame_entry.itemAt(0, NSCam::Type2Type<MINT32>());
    }
  }

  return 0;
}

int Ndd::query_uniquekey(const int64_t nddKey,
                         int32_t& timestamp,
                         int32_t& request_id,
                         int32_t& frame_id) {
  timestamp = static_cast<int32_t>(nddKey >> NDD_TIMESTAMP_SHIFT);
  request_id = static_cast<int32_t>((nddKey >> NDD_REQUEST_ID_SHIFT) & 0xffff);
  frame_id = static_cast<int32_t>((nddKey >> NDD_FRAME_ID_SHIFT) & 0xffff);
  return 0;
}

int Ndd::query_ndd_info(const IMetadata& src,
                        eCategory& category,
                        NddData& data) {
  int ret = 0;
  ret = query_uniquekey(src, data.timestamp, data.requestNo, data.frameNo);
  data.platform = PLATFORM_ID;

  // get capture hint and streaming hint to decide category
  NSCam::IMetadata::IEntry entry;
  MINT64 capture_hint = -1;
  MINT64 streaming_hint = -1;

  entry = src.entryFor(MTK_TUNING_FEATURE_CAPTURE_HINT);
  if ((entry.tag() != NSCam::IMetadata::IEntry::BAD_TAG) &&
      (!entry.isEmpty())) {
    capture_hint = entry.itemAt(0, NSCam::Type2Type<MINT64>());
  }
  entry = src.entryFor(MTK_TUNING_FEATURE_STREAMING_HINT);
  if ((entry.tag() != NSCam::IMetadata::IEntry::BAD_TAG) &&
      (!entry.isEmpty())) {
    streaming_hint = entry.itemAt(0, NSCam::Type2Type<MINT64>());
  }
  entry = src.entryFor(MTK_NDD_ACTION_VALUE);
  if ((entry.tag() != NSCam::IMetadata::IEntry::BAD_TAG) &&
      (!entry.isEmpty())) {
    data.action = entry.itemAt(0, NSCam::Type2Type<MINT32>());
  }
  entry = src.entryFor(MTK_NDD_CUSTOM_HINT);
  if ((entry.tag() != NSCam::IMetadata::IEntry::BAD_TAG) &&
      (!entry.isEmpty())) {
    data.customFeature = entry.itemAt(0, NSCam::Type2Type<MINT32>());
  }
  entry = src.entryFor(MTK_NDD_CORE_ENGINE_ID);
  if ((entry.tag() != NSCam::IMetadata::IEntry::BAD_TAG) &&
      (!entry.isEmpty())) {
    data.engineId = entry.itemAt(0, NSCam::Type2Type<MINT32>());
  }
  entry = src.entryFor(MTK_NDD_CORE_ENGINE_FUNC);
  if ((entry.tag() != NSCam::IMetadata::IEntry::BAD_TAG) &&
      (!entry.isEmpty())) {
    data.functionId = entry.itemAt(0, NSCam::Type2Type<MINT32>());
  }
  entry = src.entryFor(MTK_FEATURE_BSS_ISGOLDEN);
  if ((entry.tag() != NSCam::IMetadata::IEntry::BAD_TAG) &&
      (!entry.isEmpty())) {
    data.isBssFrame = entry.itemAt(0, NSCam::Type2Type<MBOOL>());
  }
  if (capture_hint != -1) {
    if (capture_hint == NSIspTuning::EFeature_Preview)
      category = eCategory::kSTREAMING;
    else
      category = eCategory::kCAPTURE;
    data.feature = capture_hint;
  } else {
    category = eCategory::kSTREAMING;
    data.feature = streaming_hint;
  }

  return ret;
}

bool Ndd::force_buffer_format(NddFormat& output) {
  bool ret = false;
  int32_t after_lsc = 0;
  int32_t after_bpc = 0;
  int32_t after_ltm = 0;
  int32_t imgo_bit = 0;
  after_lsc =
      NSCam::Utils::Properties::property_get_int32(PROPERTY_AFTER_LSC, 0);
  after_bpc =
      NSCam::Utils::Properties::property_get_int32(PROPERTY_AFTER_BPC, 0);
  after_ltm =
      NSCam::Utils::Properties::property_get_int32(PROPERTY_AFTER_LTM, 0);
  imgo_bit = NSCam::Utils::Properties::property_get_int32(PROPERTY_IMGO_BIT, 0);

  if (after_lsc) {
    output.format = eImgFmt_BAYER22_PAK;
    output.selector = (int32_t)MainStreamPathControl::AFTER_LSC;
    ret = true;
  } else if (after_bpc) {
    output.format = eImgFmt_BAYER12;
    output.selector = (int32_t)MainStreamPathControl::AFTER_BPC;
    ret = true;
  } else if (after_ltm) {
    output.format = eImgFmt_BAYER12;
    output.selector = (int32_t)MainStreamPathControl::AFTER_LTM;
    ret = true;
  } else {
    output.format = 0;
    output.selector = 0;
    ret = false;
  }
  if (ret)
    NDD_DEBUG("format(%d) selector(%d)", output.format, output.selector);

  if (imgo_bit) {
    switch (imgo_bit) {
      case 10:
        output.format = eImgFmt_BAYER10;
        break;
      case 12:
        output.format = eImgFmt_BAYER12;
        break;
      case 14:
        output.format = eImgFmt_BAYER14;
        break;
      case 16:
        output.format = eImgFmt_BAYER16_UNPAK;
        break;
    }
    NDD_DEBUG("force change format(%d)", output.format);
  }
  return ret;
}

void Ndd::force_frame_order(int32_t sensor_id, vector<uint32_t> order) {
  auto odt = IOdtUtils::getInstance(sensor_id);
  if (odt && gen_cfg) {
    odt->write_frame_order(order);
  }
  return;
}

template <typename T = NSIspTuning::EStage_T, typename U>
static auto eStageParam_W(const U& stage)
-> decltype(T::EStage_P1_W, bool()) {
  return (stage == T::EStage_P1_W);
}

template <typename... Args>
static bool eStageParam_W(Args...) {
  static_assert(sizeof...(Args) == 1);
  return false;
}

void Ndd::push_buffer(eCategory category,
                      eModule module,
                      NddData& data,
                      void* buffer,
                      int size,
                      IMetadata& output,
                      const char* /* file */,
                      int /* line */) {
  int32_t tag = 0;
  if (module == eModule::kAAO) {
    if (eStageParam_W(data.stage) == false)
      tag = MTK_NDD_AAO_BUFFER;
    else
      tag = MTK_NDD_AAO_W_BUFFER;
  } else if (module == eModule::kAAHO) {
    if (eStageParam_W(data.stage) == false)
      tag = MTK_NDD_AAHO_BUFFER;
    else
      tag = MTK_NDD_AAHO_W_BUFFER;
  } else if (module == eModule::kAISA) {
    tag = MTK_NDD_AISA_BUFFER;
  } else if (module == eModule::kAIMA) {
    tag = MTK_NDD_AIMA_BUFFER;
  } else if (module == eModule::kAIFA) {
    tag = MTK_NDD_AIFA_BUFFER;
  } else if (module == eModule::kLTMSO) {
    if (eStageParam_W(data.stage) == false)
      tag = MTK_NDD_LTMSO_BUFFER;
    else
      tag = MTK_NDD_LTMSO_W_BUFFER;
  } else if (module == eModule::kLTMSHO) {
    if (eStageParam_W(data.stage) == false)
      tag = MTK_NDD_LTMSHO_BUFFER;
    else
      tag = MTK_NDD_LTMSHO_W_BUFFER;
  } else if (module == eModule::kLTM_OUT) {
    tag = MTK_NDD_LTM_ALG_BUFFER;
  } else if (module == eModule::kAE_OUT) {
    tag = MTK_NDD_AE_ALG_BUFFER;
  } else if (module == eModule::kCAC) {
    tag = MTK_NDD_CAC_TBL_BUFFER;
  } else if (module == eModule::kREG_P1) {
    tag = MTK_NDD_P1_OUT_BUFFER;
  } else {
    return;
  }

  IMetadata::IEntry entry;
  entry.push_back(reinterpret_cast<MUINT8*>(&category), sizeof(category),
                  Type2Type<MUINT8>());
  entry.push_back(reinterpret_cast<MUINT8*>(&module), sizeof(module),
                  Type2Type<MUINT8>());
  entry.push_back(reinterpret_cast<MUINT8*>(&data), sizeof(data),
                  Type2Type<MUINT8>());
  entry.push_back(reinterpret_cast<MUINT8*>(buffer), size, Type2Type<MUINT8>());

  NDD_DEBUG(
      "category(%s/%d) module(%s/%d) ndd(%09d-%04d-%04d) size(%d) entry "
      "size(%d)",
      autogen_ins->mapCategory[category].c_str(), category,
      autogen_ins->mapModule[module].c_str(), module, data.timestamp,
      data.requestNo, data.frameNo, size, entry.count());
  if (output.update(tag, entry) != 0)
    NDD_DEBUG("metadata update fail");
  return;
}

void Ndd::dump_buffer(const IMetadata& input) {
  vector<int> dump_list;
  dump_list.push_back(MTK_NDD_AAO_BUFFER);
  dump_list.push_back(MTK_NDD_AAHO_BUFFER);
  dump_list.push_back(MTK_NDD_AAO_W_BUFFER);
  dump_list.push_back(MTK_NDD_AAHO_W_BUFFER);
  dump_list.push_back(MTK_NDD_AISA_BUFFER);
  dump_list.push_back(MTK_NDD_AIMA_BUFFER);
  dump_list.push_back(MTK_NDD_AIFA_BUFFER);
  dump_list.push_back(MTK_NDD_LTMSO_BUFFER);
  dump_list.push_back(MTK_NDD_LTMSO_W_BUFFER);
  dump_list.push_back(MTK_NDD_LTMSHO_BUFFER);
  dump_list.push_back(MTK_NDD_LTMSHO_W_BUFFER);
  dump_list.push_back(MTK_NDD_LTM_ALG_BUFFER);
  dump_list.push_back(MTK_NDD_AE_ALG_BUFFER);
  dump_list.push_back(MTK_NDD_CAC_TBL_BUFFER);
  dump_list.push_back(MTK_NDD_P1_OUT_BUFFER);

  for (int i = 0; i < dump_list.size(); i++) {
    const IMetadata::IEntry& entry = input.entryFor(dump_list[i]);
    if (!entry.isEmpty()) {
      const void* category = 0;
      const void* module = 0;
      const void* ndd_data = 0;
      const void* buffer = 0;
      int size = entry.count();

      category = entry.data();
      if (category != 0) {
        module = reinterpret_cast<const char*>(category) + sizeof(eCategory);
        ndd_data = reinterpret_cast<const char*>(module) + sizeof(eModule);
        buffer = reinterpret_cast<const char*>(ndd_data) + sizeof(NddData);
        size = size - sizeof(eCategory) - sizeof(eModule) - sizeof(NddData);

        eCategory new_category = *reinterpret_cast<const eCategory*>(category);
        eModule new_module = *reinterpret_cast<const eModule*>(module);
        NddData new_ndd_data = *reinterpret_cast<const NddData*>(ndd_data);

        query_ndd_info(input, new_category, new_ndd_data);

        submit_request(new_category, new_module, new_ndd_data, buffer, size);
      }
    }
  }

  return;
}

int Ndd::dump_to_file(dumpInfo& context) {
  if (context.buffer != nullptr) {
    CAM_TRACE_FMT_BEGIN("buffer");
    FILE* fp = fopen(context.write_name.c_str(), "wb");

    if (fp == NULL) {
      NDD_LOGE("FILE open errorno: %s", ::strerror(errno));
      CAM_TRACE_FMT_END();
      return 1;
    } else {
      int n = fwrite(&((*(context.buffer))[0]), sizeof(char),
                     (*(context.buffer)).size(), fp);

      if (n != (*(context.buffer)).size())
        NDD_LOGE("<%s> write error!!!", context.write_name.c_str());

      if (fclose(fp))
        NDD_LOGE("<%s> fclose file error!!!", context.write_name.c_str());
    }
    CAM_TRACE_FMT_END();
    return 0;
  } else if (context.imgbuf != nullptr) {
    NDD_DEBUG("imgbuf(%p) bufferheap(%p) listener(%p)",
      context.imgbuf, context.imgbuf->getImageBufferHeap().get(),
      context.listener);
    CAM_TRACE_FMT_BEGIN("image");
    context.imgbuf->saveToFile(context.write_name.c_str());
    CAM_TRACE_FMT_END();
    if (context.listener != nullptr)
      context.listener->notify(context.module,
                               context.data,
                               reinterpret_cast<void*>(context.imgbuf));
    return 0;
  }

  return -1;
}

void Ndd::init() {
  lock_guard<mutex> lock(conveyormtx);

  heap_size = 0;
  alive = true;

  char thread_num[PROPERTY_VALUE_MAX] = {'\0'};
  NSCam::Utils::Properties::property_get("vendor.debug.ndd.thdnum", thread_num,
                                         "0");

  thd_num = stoi(string(thread_num));

  if (thd_num == 0) {
    NDD_LOGD(
        "NDD is initialized as disabled since vendor.debug.ndd.thdnum is set "
        "to 0");
  } else {
    NDD_LOGD("NDD is enabled with thread_num (%d)", thd_num.load());
    if (thd_num) {
      // thread for write file
      consuming_threads.push_back(thread(&Ndd::consume_request, this, 0));
      // thread for clone image buffer
      consuming_threads.push_back(thread(&Ndd::consume_request, this, 1));
      // thread for merge file
      consuming_threads.push_back(thread(&Ndd::consume_merge_file, this, 2));
    }
  }

  return;
}

void Ndd::uninit() {
  {
    unique_lock<mutex> lock(conveyormtx);

    alive = false;
    rwcv_write.notify_all();
    rwcv_clone.notify_all();
    rwcv_merge.notify_all();
  }

  for (auto& it : consuming_threads)
    if (it.joinable())
      it.join();

  NDD_LOGD("Remaining size after joining all thread: %" PRId64,
           heap_size.load());
  consuming_threads.clear();
}

void Ndd::dump_info_scenario_recorder(const dumpInfo& context) {
  scenariorecorder::ExecResultInput resultParam = {};
  resultParam.staticInfo.sensorId = (int32_t)context.data.sensorId;
  resultParam.staticInfo.moduleId = Utils::ULog::MOD_UTILITY;

  // resultParam.magicNum // Unaccessable here by now
  resultParam.decisionType =
      scenariorecorder::DecisionType::DECISION_NORMAL_DATA_DUMP;
  resultParam.stageId = context.data.stage;
  if (context.category == eCategory::kCAPTURE ||
      context.data.action == NSIspTuning::EAction_Capture)
    resultParam.isCapture = true;

  int64_t ndd_key = 0;
  ndd_key = compose_ndd_key(context.data.timestamp, context.data.requestNo,
                            context.data.frameNo);
  WRITE_EXECUTION_LOG_INTO_FILE(ndd_key, resultParam, "%s",
                                context.write_name.c_str());

  return;
}

void Ndd::disabled_info_scenario_recorder(const NddData& data, eModule module) {
  scenariorecorder::ExecResultInput resultParam = {};
  resultParam.staticInfo.sensorId = (int32_t)data.sensorId;
  resultParam.staticInfo.moduleId = Utils::ULog::MOD_UTILITY;

  // resultParam.magicNum // Unaccessable here by now
  resultParam.decisionType =
      scenariorecorder::DecisionType::DECISION_NORMAL_DATA_DUMP;
  resultParam.stageId = data.stage;

  int64_t ndd_key = 0;
  ndd_key = compose_ndd_key(data.timestamp, data.requestNo, data.frameNo);
  WRITE_EXECUTION_LOG_INTO_FILE(ndd_key, resultParam, "skip %s",
                                (autogen_ins->mapModule[module]).c_str());

  return;
}

void Ndd::dump_info_odt_cfg(const NddData& data, eCategory category,
                         eModule module, const string& file_name,
                         mcam::IImageBuffer* buffer) {
  if (is_enable_dumpin(data, category, module)) {
    auto odt = IOdtUtils::getInstance((int32_t)data.sensorId);
    if (odt && gen_cfg) {
      mtk_tuning_cfg_item cfg_item;
      cfg_item.module = autogen_ins->mapModule[module];
      cfg_item.frameNo = data.frameNo;
      if (data.stage >= 0) {
        cfg_item.stage = strEStage[data.stage];
      }
      cfg_item.layer = data.layer;
      cfg_item.action = data.action;
      cfg_item.answer = file_name;

      if (buffer != NULL) {
        // write image information
        cfg_item.subitem.valid = true;
        cfg_item.subitem.imageFormat = buffer->getImgFormat();
        cfg_item.subitem.imageBits = data.bitResultion;
        cfg_item.subitem.sensorMode = data.sensorMode;
        cfg_item.subitem.featureMode = static_cast<int>(data.hdrMode);
      }

      odt->write_frame_data(cfg_item);
    }
  }
}

bool Ndd::is_filename_valid(eCategory category,
                            eModule module,
                            const NddData& data) {
  if ((int32_t)category < 0 ||
      (int32_t)category > autogen_ins->mapCategory.size() - 1 ||
      (int32_t)module < 0 ||
      (int32_t)module > autogen_ins->mapModule.size() - 1 || data.feature < 0 ||
      data.feature >= EFEATURE_ARR_SIZE - 1 || data.stage < 0 ||
      data.stage >= ESTAGE_ARR_SIZE - 1) {
    // YES! data.feature ">=" EFEATURE_ARR_SIZE-1 is correct!
    // Cuz strEFeature has NUM as the last element

    return false;
  }

  return true;
}

bool Ndd::is_ndd_data_valid(eCategory category,
                            eModule module,
                            const NddData& data) {
  if (thd_num == 0) {
    return false;
  }

  if (!is_filename_valid(category, module, data)) {
    return false;
  }

  if (is_enable_dump(data, category, module) == 0) {
    return false;
  }

  if (allowed_dump_sensor_id_set.find((int32_t)data.sensorId) ==
      allowed_dump_sensor_id_set.end()) {
    NDD_DEBUG("Data Dump of this sensorId (%d) has been disabled!",
              (int32_t)data.sensorId);
    return false;
  }

  if (category == eCategory::kSTREAMING &&
      data.action != NSIspTuning::EAction_Capture) {
    if (allowed_dump_prv_id_map[(int32_t)data.sensorId].find(data.frameNo) ==
        allowed_dump_prv_id_map[(int32_t)data.sensorId].end()) {
      NDD_DEBUG("[%s] Given FrameNo(%d) doesn't exist in permission list",
                __FUNCTION__, data.frameNo);
      return false;
    }
  }

  if (category == eCategory::kCAPTURE &&
      data.action == NSIspTuning::EAction_Preview) {
    NDD_DEBUG(
      "Capture disabled under given conditions: (%s, %s, %s, %s)",
      strEFeature[data.feature], (autogen_ins->mapCategory[category]).c_str(),
      (autogen_ins->mapModule[module]).c_str(), strEAction[data.action]);
    return false;
  }

  if (action_enable >= 0 && data.action >= 0 && action_enable != data.action) {
    if (data.feature >= 0) {
      NDD_DEBUG(
        "Data Dump disabled under given conditions: (%s, %s, %s, %s)",
        strEFeature[data.feature], (autogen_ins->mapCategory[category]).c_str(),
        (autogen_ins->mapModule[module]).c_str(), strEAction[data.action]);
    } else {
      NDD_DEBUG("data.feature < 0 is invalid");
    }
    return false;
  }

  return true;
}

void Ndd::make_ndd_dir(int32_t sensor_id, int32_t timestamp) {
  unique_lock<mutex> lock(foldermtx);
  bool is_dir_exist = false;

  // check dir is existed or not
  struct stat info;
  if (stat(file_path.c_str(), &info) == 0 && info.st_mode & S_IFDIR)
    is_dir_exist = true;

  auto odt = IOdtUtils::getInstance(sensor_id);
  if (odt && gen_cfg)
    odt->create_config_file(timestamp);

  if (!is_dir_exist) {
    /* Config File Related */
    char cfg_file[PROPERTY_VALUE_MAX] = {'\0'};
    NSCam::Utils::Properties::property_get(PROPERTY_CFG_PATH, cfg_file, "");

    NDD_LOGD("file directory path: %s", file_path.c_str());

    int err = mkdir(file_path.c_str(), S_IRWXU | S_IRWXG | S_IRWXO);

    if (err && errno != EEXIST) {
      NDD_LOGE("Fail to create directory %s : %d[%s]", file_path.c_str(), err,
               ::strerror(errno));
    }
  }
}

void Ndd::parse_config(string cfg_file) {
  // Feature  Stage   Rule                               Category  Module Enable
  // LPNR     TR_R2Y  [Prefix][SensorId][Stage].ispinfo  Capture   ISPINFO  1
  NDD_LOGD("Config File path: %s", cfg_file.c_str());
  unique_lock<mutex> lock(configmtx);
  fstream infile(cfg_file);

  if (infile.is_open()) {
    string line;

    while (getline(infile, line)) {
      stringstream ss(line);
      string token;
      vector<string> parsed;
      while (getline(ss, token, ',')) {
        parsed.push_back(token);
      }

      if (parsed.size() == 7) {
        parsed.push_back("0");
      } else if (parsed.size() < 7) {
        NDD_LOGE("Config File Error: %s", line.c_str());
        return;
      }

      dump_rules[parsed[0] + ',' + parsed[1] + ',' + parsed[3] + ',' +
                 parsed[4]] = {parsed[0],      parsed[1], parsed[2],
                               parsed[3],      parsed[4], stoi(parsed[5]),
                               stoi(parsed[6]), stoi(parsed[7])};
    }

    for (auto& it : dump_rules) {
      if (it.second.enable) {
        NDD_DEBUG("(Rule, Format, Enable, DumpIn, Bss): (%s, %s, %d, %d, %d)",
                  it.first.c_str(), it.second.format.c_str(), it.second.enable,
                  it.second.dumpin, it.second.isBssFrame);
      }
    }
  } else {
    NDD_LOGE("File doesn't exist: %s", cfg_file.c_str());
    return;
  }

  return;
}

unique_ptr<vector<char>> Ndd::transfer(const void* buffer, int size) {
  unique_ptr<vector<char>> uptr = make_unique<vector<char>>();

  if (uptr != nullptr) {
    CAM_TRACE_FMT_BEGIN("NDD_transfer_alloc");
    uptr.get()->reserve(size);
    CAM_TRACE_FMT_END();

    CAM_TRACE_FMT_BEGIN("NDD_transfer_copy");
    const char* begin = reinterpret_cast<const char*>(buffer);
    const char* end = begin + size;
    uptr.get()->insert(uptr.get()->end(), begin, end);
    CAM_TRACE_FMT_END();

    heap_size += size;
    /*NDD_LOGD("transfer Complete size(%d), by far occupied heap size: %ld",
             size, (int64_t)heap_size.load());*/

  } else {
    NDD_LOGE("Simple Array Allocation Failed");
  }

  return uptr;
}

shared_ptr<mcam::IImageBuffer> Ndd::handleimgbuf(
    NddData& data,
    mcam::IImageBuffer* submission) {
  if (submission != nullptr) {
    shared_ptr<mcam::IImageBuffer> ret = submission->clone();

    uint32_t stride_bytes = 0;
    uint32_t pbpp = 0;
    uint32_t ibpp = 0;
    uint32_t buf_width = 0;
    uint32_t buf_height = 0;
    int format = 0;
    int color_arrange = 0;
    string bits;

    // query inforamtion from imagebuffer
    format = submission->getImgFormat();
    color_arrange = submission->getColorArrangement();
    stride_bytes = submission->getBufStridesInBytes(0);
    pbpp = submission->getPlaneBitsPerPixel(0);
    ibpp = submission->getImgBitsPerPixel();

    // calculation buffer size
    pbpp = pbpp ? pbpp : 8;
    ibpp = ibpp ? ibpp : 8;
    buf_width = stride_bytes * 8 / pbpp;
    buf_width = buf_width ? buf_width : 1;
    buf_height = submission->getBufScanlines(0);
    bits = string(IMAGE_FORMAT_TO_BITS(format));

    NDD_DEBUG("PW%d-PH%d-BW%d__%dx%d, BITS(%d->%s) Order(%d)", buf_width,
              buf_height, stride_bytes, submission->getImgSize().w,
              submission->getImgSize().h, format, bits.c_str(), color_arrange);

    // update data
    data.pixelWidth = buf_width;
    data.pixelHeight = buf_height;
    data.byteWidth = stride_bytes;
    data.width = submission->getImgSize().w;
    data.height = submission->getImgSize().h;
    if (bits.compare("imgfmt") != 0)
      data.bitResultion = std::stoi(IMAGE_FORMAT_TO_BITS(format));
    if (color_arrange >= 0) {
      data.bayerOrder = color_arrange;
      data.signedness = -1;  // don't show
    } else {
      data.bayerOrder = -1;  // don't show
      data.signedness = 0;   // hardcode
    }

    return ret;
  } else {
    NDD_LOGE("ImgBuf submission is NULL!");
  }

  return shared_ptr<mcam::IImageBuffer>(nullptr);
}

int64_t Ndd::compose_ndd_key(int32_t timestamp,
                             int32_t request_id,
                             int32_t frame_id) {
  int64_t ndd_key = 0;
  ndd_key = (static_cast<MINT64>(timestamp) << NDD_TIMESTAMP_SHIFT) |
            static_cast<MINT64>((request_id & 0xffff) << NDD_REQUEST_ID_SHIFT) |
            static_cast<MINT64>((frame_id & 0xffff) << NDD_FRAME_ID_SHIFT);

  return ndd_key;
}

void Ndd::mergeFiles() {
  NDD_LOGD("+");
  vector<string> folders = vector<string>();
  map<string, mergeInfo> merge_map;

  {
    NDD_LOGD("Prepare +");
    unique_lock<mutex> lock(conveyormtx);
    // folder path
    string dir = string(ROOT_FOLDER);
    getUKeyDir(dir, folders);

    // gen script by folder
    for (int i = 0; i < folders.size(); i++)
      genScript(folders[i], merge_map);

    // merge all script to file
    genScriptFile(merge_map);
    NDD_LOGD("Prepare -");
  }

  // execute cmd
  string convert_script = string(ROOT_FOLDER) + "camsys_converter.sh";
  string merge_script = string(ROOT_FOLDER) + "merge.sh";
  string rmlog_script = string(ROOT_FOLDER) + "rm_log.sh";
  string cmd = convert_script + " && " + merge_script + " && " + rmlog_script;

  CAM_TRACE_FMT_BEGIN("Shell");
  system(cmd.c_str());
  CAM_TRACE_FMT_END();

  NDD_LOGD("-");
  return;
}

void Ndd::getFiles(string dir, vector<string> &files) {
  // folder pointer
  DIR *dp;
  struct dirent *dirp;
  struct stat info;

  if ((dp = opendir(dir.c_str())) == NULL) {
      NDD_LOGE("open fail (%s),errno (%d), msg (%s)",
               dir.c_str(), errno, ::strerror(errno));
      return;
  }

  // read dir until pointer is null
  while ((dirp = readdir(dp)) != NULL) {
    string file_name = string(dirp->d_name);
    // NDD_LOGD("File : %s", file_name.c_str());
    files.push_back(dir + file_name);
  }

  // close folder
  if (closedir(dp))
    NDD_LOGE("<%s> close folder error!!!", dir.c_str());
  return;
}

void Ndd::getUKeyDir(string dir, vector<string> &files) {
  vector<string> temp = vector<string>();
  getFiles(dir, temp);

  // filiter folder by keyword "UKey"
  for (int i = 0; i < temp.size(); i++) {
    if (temp[i].find("UKey") != std::string::npos) {
      files.push_back(temp[i]);
      NDD_LOGD("Folder : %s", temp[i].c_str());
    }
  }

  return;
}

void Ndd::genScript(string dir, map<string, mergeInfo> &merge_map) {
  vector<string> files = vector<string>();
  getFiles(dir, files);

  regex str_expr("([0-9]{9})-([0-9]{4})-([0-9]{4})");
  for (int i = 0; i < files.size(); i++) {
    auto start = sregex_iterator(files[i].begin(), files[i].end(), str_expr);
    auto end = sregex_iterator();
    for (auto it = start; it != end; ++it) {
      // for example : 170936422-0458-0458,170936422,0458,0458,
      mergeInfo item;
      item.folder = dir;
      item.timestamp = it->str(1);
      item.request_id = it->str(2);
      item.frame_id = it->str(3);

      string unikey = item.timestamp + "-0000-" + item.frame_id;
      string tar = dir + "/" + unikey + ".tar";

      // generate shell script by 9-4-4
      char buf[512];
      int n = snprintf(buf, sizeof(buf), MERGE_FORMAT,
               item.timestamp.c_str(),
               item.frame_id.c_str(),
               unikey.c_str(),
               item.timestamp.c_str(),
               item.frame_id.c_str());
      if (n > 0)
        item.merge_cmd = "cd " + item.folder + " && " + buf;

      if ((access(tar.c_str(), F_OK)) != -1) {
        NDD_DEBUG("Skip merge file (%s)", tar.c_str());
      } else {
        merge_map[unikey] = item;
        // NDD_LOGD("merge file (%s)", tar.c_str());
      }
    }
  }
  return;
}

void Ndd::genScriptFile(const map<string, mergeInfo> &merge_map) {
  if (merge_map.size() == 0) {
    NDD_LOGD("No files to merge");
    return;
  }

  string scriptFile = string(ROOT_FOLDER) + "merge.sh";
  FILE *pFile;
  pFile = fopen(scriptFile.c_str(), "w");

  if (NULL == pFile) {
    NDD_LOGE("<%s> fopen file error!!!", scriptFile.c_str());
    return;
  } else {
    for (const auto &it : merge_map) {
      string buffer = it.second.merge_cmd + " && ";
      int n = fwrite(buffer.c_str(), sizeof(char), buffer.size(), pFile);
      if (n != buffer.size())
        NDD_LOGE("<%s> write error!!!", buffer.c_str());
    }

    string buffer = string("ls");
    int n = fwrite(buffer.c_str(), sizeof(char), buffer.size(), pFile);
    if (n != buffer.size())
        NDD_LOGE("<%s> write error!!!", buffer.c_str());
  }

  if (fclose(pFile))
    NDD_LOGE("<%s> fclose file error!!!", scriptFile.c_str());
  return;
}

class NddInitializerImp {
 public:
  NddInitializerImp();
  ~NddInitializerImp();
};

NddInitializerImp::NddInitializerImp() {
  // property_get_int32("vendor.debug.camera.scenarioRecorder.enable", 0);
  reinterpret_cast<Ndd*>(NSCam::TuningUtils::INdd::getInstance())->init();
}

NddInitializerImp::~NddInitializerImp() {
  reinterpret_cast<Ndd*>(NSCam::TuningUtils::INdd::getInstance())->uninit();
}

NddInitializer::NddInitializer() {
  ndd_initializer = std::make_unique<NddInitializerImp>();
}

NddInitializer::~NddInitializer() = default;

}  // namespace TuningUtils
}  // namespace NSCam
