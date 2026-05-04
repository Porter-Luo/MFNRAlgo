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

#ifndef UTILS_TUNINGUTILS_NDD_INC_NDD_H_
#define UTILS_TUNINGUTILS_NDD_INC_NDD_H_

#include <mtkcam-interfaces/utils/ndd/INdd.h>
#include <atomic>
#include <condition_variable>
#include <iostream>
#include <map>
#include <memory>
#include <mutex>
#include <queue>
#include <string>
#include <thread>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>
#include "ndd/inc/ndd_autogen.h"

using mcam::IImageBuffer;
using std::atomic;
using std::condition_variable;
using std::map;
using std::mutex;
using std::pair;
using std::queue;
using std::shared_ptr;
using std::string;
using std::thread;
using std::unique_ptr;
using std::unordered_map;
using std::unordered_set;
using std::vector;

#define BUFFER_LIST_SIZE 60

namespace NSCam {
namespace TuningUtils {

class Ndd : public INdd {
  struct configInfo {
    string feature;
    string stage;
    string format;
    string category;
    string module;
    int enable;
    int dumpin;
    int isBssFrame;

    configInfo() = default;
  };

  struct mergeInfo {
    string folder;
    string timestamp;
    string request_id;
    string frame_id;
    string merge_cmd;

    mergeInfo() = default;
  };

  struct dumpInfo {
    unique_ptr<vector<char>> buffer;
    mcam::IImageBuffer* imgbuf;
    eCategory category;
    eModule module;
    NddData data;
    string write_name;
    INddCloneListener* listener;
    string caller_file;
    int caller_linecount;

    dumpInfo(unique_ptr<vector<char>> _buffer,
             mcam::IImageBuffer* _imgbuf,
             eCategory _category,
             eModule _module,
             NddData& _data,
             string _write,
             INddCloneListener* _listener,
             string _caller,
             int _line)
        : buffer(move(_buffer)),
          imgbuf(_imgbuf),
          category(_category),
          module(_module),
          data(_data),
          write_name(_write),
          listener(_listener),
          caller_file(_caller),
          caller_linecount(_line) {}

    dumpInfo() = default;
  };

 public:
  static Ndd* getInstance();

  Ndd(Ndd const&) = delete;
  Ndd& operator=(Ndd const&) = delete;

  void stream_on(vector<int32_t> sensor_id, uint32_t uniqueKey);

  void stream_off(vector<int32_t> sensor_id);

  void extra_device_on();

  void extra_device_off();

  void frame_begin(int32_t sensor_idx, int32_t frm_no);

  void frame_end(int32_t sensor_idx, int32_t frm_no);

  void extra_frame_begin(int32_t sensor_idx, int32_t frm_no);

  void extra_frame_end(int32_t sensor_idx, int32_t frm_no);

  int query_file_path(eCategory category,
                      eModule module,
                      NddData& data,
                      char* output,
                      const char* file = __builtin_FILE(),
                      int line = __builtin_LINE());

  void submit_request(eCategory category,
                      eModule module,
                      NddData& data,
                      const void* buffer,
                      int size,
                      INddCloneListener* listener = 0,
                      const char* file = __builtin_FILE(),
                      int line = __builtin_LINE());

  void submit_request(eCategory category,
                      eModule module,
                      NddData& data,
                      mcam::IImageBuffer* buffer,
                      INddCloneListener* listener = 0,
                      const char* file = __builtin_FILE(),
                      int line = __builtin_LINE());

  int is_enable_ndd();

  int is_enable_dump(const NddData& data, eCategory category, eModule module);

  void notify_disable(NddData data, eCategory category, eModule module);

  int align_uniquekey(const IMetadata& src, IMetadata& dest);

  int update_uniquekey(IMetadata& dest,
                       int32_t timestamp,
                       int32_t request_id,
                       int32_t frame_id);

  int query_uniquekey(const IMetadata& src,
                      int32_t& timestamp,
                      int32_t& request_id,
                      int32_t& frame_id);
  int query_uniquekey(const int64_t nddKey,
                      int32_t& timestamp,
                      int32_t& request_id,
                      int32_t& frame_id);

  int query_ndd_info(const IMetadata& src, eCategory& category, NddData& data);

  bool force_buffer_format(NddFormat& output);

  void force_frame_order(int32_t sensor_id, vector<uint32_t> order);

  void push_buffer(eCategory category,
                   eModule module,
                   NddData& data,
                   void* buffer,
                   int size,
                   IMetadata& output,
                   const char* file = __builtin_FILE(),
                   int line = __builtin_LINE());

  void dump_buffer(const IMetadata& input);

  friend class NSCam::TuningUtils::NddInitializerImp;

 private:
  Ndd();
  void init();
  void uninit();
  void parse_config(string file_path);
  void make_ndd_dir(int32_t sensor_id, int32_t timestamp);
  void consume_request(int thd_idx);
  void consume_merge_file(int thd_idx);
  void dump_info_scenario_recorder(const dumpInfo& context);
  void disabled_info_scenario_recorder(const NddData& data, eModule module);
  void dump_info_odt_cfg(const NddData& data, eCategory category,
                         eModule module, const string& file_name,
                         mcam::IImageBuffer* buffer = NULL);
  bool is_filename_valid(eCategory category,
                         eModule module,
                         const NddData& data);
  bool is_ndd_data_valid(eCategory category,
                         eModule module,
                         const NddData& data);
  string get_filename(eCategory category,
                      eModule module,
                      NddData& data,
                      mcam::IImageBuffer* imgbuf);
  int dump_to_file(dumpInfo& context);
  unique_ptr<vector<char>> transfer(const void* buffer, int size);
  shared_ptr<mcam::IImageBuffer> handleimgbuf(NddData& data,
                                              mcam::IImageBuffer* submission);
  int64_t compose_ndd_key(int32_t timestamp,
                          int32_t request_id,
                          int32_t frame_id);
  int is_enable_dumpin(const NddData& data, eCategory category, eModule module);

  void mergeFiles();

  void getFiles(string dir, vector<string> &files);

  void getUKeyDir(string dir, vector<string> &files);

  void genScript(string dir, map<string, mergeInfo> &merge_map);

  void genScriptFile(const map<string, mergeInfo> &merge_map);

  NddAutoGenExcel2C* autogen_ins;
  atomic<bool> alive;
  atomic<bool> subdirectory;
  atomic<bool> direct_write;
  atomic<bool> debuging;
  atomic<bool> enable_merge;
  atomic<bool> gen_cfg;
  atomic<bool> keep_count;
  atomic<int64_t> heap_size;
  atomic<int64_t> limited_size;
  atomic<int32_t> thd_num;  // 0 means NDD is disabled
  atomic<int32_t> last_property_prv_dump_count;
  atomic<int32_t> action_enable;
  atomic<int32_t> alive_count;
  atomic<int32_t> check_count;
  atomic<int32_t> trigger_count;
  atomic<int32_t> check_upper_bound;
  string last_property_sensor_permission;  // atomic<string> is undefined
  string file_path;
  string root_path;
  mutex conveyormtx;
  mutex configmtx;
  mutex foldermtx;
  condition_variable rwcv_write;
  condition_variable rwcv_clone;
  condition_variable rwcv_merge;
  queue<dumpInfo> conveyor_write;
  queue<dumpInfo> conveyor_clone;
  vector<thread> consuming_threads;

  static constexpr int32_t NDD_TIMESTAMP_SHIFT = 32;
  static constexpr int32_t NDD_REQUEST_ID_SHIFT = 16;
  static constexpr int32_t NDD_FRAME_ID_SHIFT = 0;

  unordered_map<string, configInfo> dump_rules;
  unordered_set<int32_t> allowed_dump_sensor_id_set;
  unordered_map<int32_t, unordered_set<int32_t>> allowed_dump_prv_id_map;
  unordered_map<int32_t, int32_t> prv_dump_counter_map;

  atomic<bool> start_merge;
};
}  // namespace TuningUtils
}  // namespace NSCam

/*
class dumpInfoBase {
public:
virtual ~dumpInfoBase() = default;          // virtual destructor to avoid
memory leaks
//virtual std::string ToString() const = 0;   // and some function to be
overriden string caller_file; int caller_linecount;

dumpInfoBase(string _file, int _line)
: caller_file(_file)
, caller_linecount(_line)
{}

dumpInfoBase() = default;
};

template<class T>
class dumpInfo : public dumpInfoBase {
public:
//std::string ToString() const override { ... } // implementation of virtual
functions unique_ptr<vector<T>> buffer;
};

*/

#endif  // UTILS_TUNINGUTILS_NDD_INC_NDD_H_
