/*
 * Copyright (C) 2020 MediaTek Inc.
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *      http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

#ifndef HW_SENSOR_SAL_MGR_V2_0_MC_MEDIACTRLCONFIG_H_
#define HW_SENSOR_SAL_MGR_V2_0_MC_MEDIACTRLCONFIG_H_

#include <map>
#include <string>
#include <string_view>
#include <vector>

#include "CommonUtilMacros.h"
#include "linux/media.h"

using std::map;
using std::size_t;
using std::string;
using std::string_view;
using std::vector;

#define MAX_P1_MEDIADEVICETAG_NUM_MT6771 (10)

#define MEDIA_CONTROLLER_TAG 0xF0000
#define MEDIA_CONTROLLER_P1_TAG 0x10000

enum MediaDeviceTag {
  MEDIA_CONTROLLER_P1_Unused = 0x10000,
  MEDIA_CONTROLLER_P1_OUT1,
  MEDIA_CONTROLLER_P1_OUT_DYNAMIC_SWITCH_1,
  MEDIA_CONTROLLER_P1_OUT1_SENSOR,
  MEDIA_CONTROLLER_P1_OUT_SENSOR_DYNAMIC_SWITCH_1,
  MEDIA_CONTROLLER_P1_OUT2,
  MEDIA_CONTROLLER_P1_OUT2_SENSOR,
  MEDIA_CONTROLLER_P1_OUT3,
  MEDIA_CONTROLLER_END = 0xFFFFFFFF
};

enum class MediaEngine : uint8_t {
  RAW,
  CAMSV,
  MRAW,
};

// TODO(MTK): remove sec_* and thd_* after supporting dynamic topology
// NOTE: legacy use, static topology goes from here
typedef struct {
  MediaDeviceTag tag;
  string mdev_name;
  string hub_name;
  string rawi2_source_name;
  string tuning_source_name;
  string tuning_sink1_name;
  string tuning_sink2_name;
  string tuning_sink3_name;
  string extmeta_sink1_name;
  string extmeta_sink2_name;
  string extmeta_sink3_name;
  string imgo_sink_name;
  string yuvo1_sink_name;
  string yuvo2_sink_name;
  string yuvo3_sink_name;
  string yuvo4_sink_name;
  string yuvo5_sink_name;
  string drzs4no1_sink_name;
  string drzs4no2_sink_name;
  string drzs4no3_sink_name;
  string rzh1n2to1_sink_name;
  string rzh1n2to2_sink_name;
  string rzh1n2to3_sink_name;
  string drzb2no1_sink_name;
  string ipuo_sink_name;
  string svimgo1_sink_name;
  string svimgo2_sink_name;
  string svhub_name;
  string svhub_sink_name;
  string svhub_ext_sink_name;
  string mrawhub_name;
  string mraw_tuning_source_name;
  string mraw_tuning_sink1_name;
  string seninf_name;
  string sensor_name;
  string sec_hub_name;
  string sec_rawi2_source_name;
  string sec_tuning_source_name;
  string sec_tuning_sink1_name;
  string sec_tuning_sink2_name;
  string sec_tuning_sink3_name;
  string sec_extmeta_sink1_name;
  string sec_extmeta_sink2_name;
  string sec_extmeta_sink3_name;
  string sec_imgo_sink_name;
  string sec_yuvo1_sink_name;
  string sec_yuvo2_sink_name;
  string sec_yuvo3_sink_name;
  string sec_yuvo4_sink_name;
  string sec_yuvo5_sink_name;
  string sec_drzs4no1_sink_name;
  string sec_drzs4no2_sink_name;
  string sec_drzs4no3_sink_name;
  string sec_rzh1n2to1_sink_name;
  string sec_rzh1n2to2_sink_name;
  string sec_drzb2no1_sink_name;
  string sec_ipuo_sink_name;
  string sec_rzh1n2to3_sink_name;
  string sec_svimgo1_sink_name;
  string sec_svimgo2_sink_name;
  string sec_svhub_name;
  string sec_svhub_sink_name;
  string sec_svhub_ext_sink_name;
  string sec_mrawhub_name;
  string sec_mraw_tuning_source_name;
  string sec_mraw_tuning_sink1_name;
  string sec_seninf_name;
  string sec_sensor_name;
  string thd_hub_name;
  string thd_rawi2_source_name;
  string thd_tuning_source_name;
  string thd_tuning_sink1_name;
  string thd_tuning_sink2_name;
  string thd_tuning_sink3_name;
  string thd_extmeta_sink1_name;
  string thd_extmeta_sink2_name;
  string thd_extmeta_sink3_name;
  string thd_imgo_sink_name;
  string thd_yuvo1_sink_name;
  string thd_yuvo2_sink_name;
  string thd_yuvo3_sink_name;
  string thd_yuvo4_sink_name;
  string thd_yuvo5_sink_name;
  string thd_drzs4no1_sink_name;
  string thd_drzs4no2_sink_name;
  string thd_drzs4no3_sink_name;
  string thd_rzh1n2to1_sink_name;
  string thd_rzh1n2to2_sink_name;
  string thd_rzh1n2to3_sink_name;
  string thd_drzb2no1_sink_name;
  string thd_ipuo_sink_name;
  string thd_svimgo1_sink_name;
  string thd_svimgo2_sink_name;
  string thd_svhub_name;
  string thd_svhub_sink_name;
  string thd_svhub_ext_sink_name;
  string thd_mrawhub_name;
  string thd_mraw_tuning_source_name;
  string thd_mraw_tuning_sink1_name;
  string thd_seninf_name;
  string thd_sensor_name;
  string fourth_svhub_name;
  string fourth_svhub_sink_name;
  string fourth_svhub_ext_sink_name;
  string fourth_mrawhub_name;
  string fourth_mraw_tuning_source_name;
  string fourth_mraw_tuning_sink1_name;
  string fourth_seninf_name;
  string fourth_sensor_name;
  string fifth_svhub_name;
  string fifth_svhub_sink_name;
  string fifth_svhub_ext_sink_name;
  string fifth_seninf_name;
  string fifth_sensor_name;
  string sixth_svhub_name;
  string sixth_svhub_sink_name;
  string sixth_svhub_ext_sink_name;
  string sixth_seninf_name;
  string sixth_sensor_name;
  string seventh_svhub_name;
  string seventh_svhub_sink_name;
  string seventh_svhub_ext_sink_name;
  string seventh_seninf_name;
  string seventh_sensor_name;
  string eighth_svhub_name;
  string eighth_svhub_sink_name;
  string eighth_svhub_ext_sink_name;
  string ninth_svhub_name;
  string ninth_svhub_sink_name;
  string ninth_svhub_ext_sink_name;
  string tenth_svhub_name;
  string tenth_svhub_sink_name;
  string tenth_svhub_ext_sink_name;
  string eleventh_svhub_name;
  string eleventh_svhub_sink_name;
  string eleventh_svhub_ext_sink_name;
  string twelfth_svhub_name;
  string twelfth_svhub_sink_name;
  string twelfth_svhub_ext_sink_name;
  string thirteenth_svhub_name;
  string thirteenth_svhub_sink_name;
  string thirteenth_svhub_ext_sink_name;
  string fourteenth_svhub_name;
  string fourteenth_svhub_sink_name;
  string fourteenth_svhub_ext_sink_name;
  string fifteenth_svhub_name;
  string fifteenth_svhub_sink_name;
  string fifteenth_svhub_ext_sink_name;
  string sixteenth_svhub_name;
  string sixteenth_svhub_sink_name;
  string sixteenth_svhub_ext_sink_name;
  // TODO(MTK): add more sensors than hub amount
} MediaCtrl_P1Topology;

struct RawTopology {
  // engine: raw
  string_view engine;
  // stream: raw [2] input
  string_view rawi_source_2;
  // stream: raw output
  string_view main_stream;
  // stream: tuing input
  string_view tuning_source;
  // stream: tuing [0-2] output
  string_view tuning_sink_0;
  string_view tuning_sink_1;
  string_view tuning_sink_2;
  // stream: extmeta [0-2] output
  string_view extmeta_sink_0;
  string_view extmeta_sink_1;
  string_view extmeta_sink_2;
  // stream: yuv [1-5] output
  string_view yuvo_sink_1;
  string_view yuvo_sink_2;
  string_view yuvo_sink_3;
  string_view yuvo_sink_4;
  string_view yuvo_sink_5;
  // stream: drzs4n [1-3] output
  string_view drzs4no_sink_1;
  string_view drzs4no_sink_2;
  string_view drzs4no_sink_3;
  // stream: rzh1n2t [1-3] output
  string_view rzh1n2to_sink_1;
  string_view rzh1n2to_sink_2;
  string_view rzh1n2to_sink_3;
  // stream: svimgo [1-2] output
  string_view svimgo_sink_1;
  string_view svimgo_sink_2;

  string_view drzb2no1_sink_1;
  string_view ipuo_sink_1;
};

struct CamsvTopology {
  // engine: camsv
  string_view engine;
  // stream: camsv output
  string_view main_stream;
};

struct MrawTopology {
  // engine: mraw
  string_view engine;
  // stream: mraw tuing input
  string_view mraw_tuning_source;
  // stream: mraw tuing [0-2] output
  string_view mraw_tuning_sink_0;
};

// dynamic topology goes from here
struct CamsysTopology {
  // sensor
  string_view sensor;
  // sensor interface
  string_view seninf;
  // media engine
  MediaEngine engine;
  // channel id
  uint32_t channelId;
  union {
    RawTopology rawTopology;
    CamsvTopology camsvTopology;
    MrawTopology mrawTopology;
  };
};

typedef struct { string name; } MediaCtlElement;

typedef struct {
  string srcName;
  int srcPad;
  string sinkName;
  int sinkPad;
  bool enable;
  int flags;
} MediaCtlLinkParams;

typedef struct {
  vector<MediaCtlLinkParams> mLinkParams;
  vector<MediaCtlElement> mVideoNodes;
} MediaCtlConfig;

typedef struct {
  string entityName;
  string devName;
} EntityNameMap;

class MediaCtrlConfig {
 public:
  static string getMediaDeviceNameByTag(MediaDeviceTag mdevTag);
  static string getMediaDevicePathByName(const string& driverName);
  // shim API
  static void addVideoNodes(const string& name, MediaCtlConfig* config);
  static void addVideoNodes(const string_view& name, MediaCtlConfig* config);
  // shim API
  static void addLinkParams(const string& srcName,
                            const int srcPad,
                            const string& sinkName,
                            const int sinkPad,
                            const bool enable,
                            const int flags,
                            MediaCtlConfig* config);
  static void addLinkParams(const string_view& srcName,
                            const int srcPad,
                            const string_view& sinkName,
                            const int sinkPad,
                            const bool enable,
                            const int flags,
                            MediaCtlConfig* config);

  static void CreateMediaCtlGraph(MediaDeviceTag mdevTag,
                                  int enFlags,
                                  MediaCtlConfig* mediaCtlConfig);
  // TODO(MTK): deprecate this API after the new one works
  static void CreateMediaCtlGraph(int enFlags,
                                  MediaCtlConfig* mediaCtlConfig,
                                  const MediaCtrl_P1Topology* topology);

  static MediaCtlConfig CreateMediaCtlGraph(
                                  const CamsysTopology& topology,
                                  const int enFlags);

  static void dumpCamsysTopology(const CamsysTopology& topology);

 private:
  MediaCtrlConfig();
  ~MediaCtrlConfig();
};
#endif  // HW_SENSOR_SAL_MGR_V2_0_MC_MEDIACTRLCONFIG_H_
