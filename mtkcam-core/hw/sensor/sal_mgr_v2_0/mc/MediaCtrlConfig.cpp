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

#define LOG_TAG "MtkCam/MediaCtrlConfig"

#include "mc/MediaCtrlConfig.h"
#include "MtkMediaController.h"
#include "MtkMediaCtrlDef.h"

#include <dirent.h>
#include <sys/stat.h>
#include <sys/types.h>

#include <internal/mtkcam-core/hw/camsys/pipe_mgr/utils/Log.h>

#include <memory>
#include <string>
#include <utility>
#include <vector>

// TODO(MTK): define a meaningful MOD name
CAM_ULOG_DECLARE_MODULE_ID(MOD_PHASED_OUT)

// TODO(TMK): deprecated, do not use
string MediaCtrlConfig::getMediaDeviceNameByTag(MediaDeviceTag mdevTag) {
  LOGD("mdevTag 0x%08x", mdevTag);

  int i;
  int P1tagNum = MAX_P1_MEDIADEVICETAG_NUM_MT6771;

  MediaCtrl_P1Topology
      MediaCtrl_P1Topology_MT6771[MAX_P1_MEDIADEVICETAG_NUM_MT6771] = {
          {MEDIA_CONTROLLER_P1_OUT1, "mtk-cam", "mtk-cam raw-0",
           "mtk-cam raw-0 meta-input", "mtk-cam raw-0 partial-meta-0",
           "mtk-cam raw-0 partial-meta-1", "mtk-cam raw-0 partial-meta-2",
           "mtk-cam raw-0 main-stream", "mtk-cam raw-0 yuvo",
           "mtk-cam raw-0 rzh1n2to-1", "mtk-cam raw-0 rzh1n2to-2",
           "mtk-cam raw-0 drzs4no-1", "seninf-2", ""},
          {MEDIA_CONTROLLER_P1_OUT_DYNAMIC_SWITCH_1,
           "mtk-cam",
           "mtk-cam raw-0",
           "mtk-cam raw-0 meta-input",
           "mtk-cam raw-0 partial-meta-0",
           "mtk-cam raw-0 partial-meta-1",
           "mtk-cam raw-0 partial-meta-2",
           "mtk-cam raw-0 main-stream",
           "mtk-cam raw-0 yuvo",
           "mtk-cam raw-0 rzh1n2to-1",
           "mtk-cam raw-0 rzh1n2to-2",
           "mtk-cam raw-0 drzs4no-1",
           "seninf-2",
           "",
           "mtk-cam raw-1",
           "mtk-cam raw-1 meta-input",
           "mtk-cam raw-1 partial-meta-0",
           "mtk-cam raw-1 partial-meta-1",
           "mtk-cam raw-1 partial-meta-2",
           "mtk-cam raw-1 main-stream",
           "mtk-cam raw-1 yuvo",
           "mtk-cam raw-1 rzh1n2to-1",
           "mtk-cam raw-1 rzh1n2to-2",
           "mtk-cam raw-1 drzs4no-1",
           "seninf-0",
           ""},
          {MEDIA_CONTROLLER_P1_OUT1_SENSOR, "mtk-cam", "mtk-cam raw-0",
           "mtk-cam raw-0 meta-input", "mtk-cam raw-0 partial-meta-0",
           "mtk-cam raw-0 partial-meta-1", "mtk-cam raw-0 partial-meta-2",
           "mtk-cam raw-0 main-stream", "mtk-cam raw-0 yuvo",
           "mtk-cam raw-0 rzh1n2to-1", "mtk-cam raw-0 rzh1n2to-2",
           "mtk-cam raw-0 drzs4no-1", "seninf-2", "sensor0"},
          {MEDIA_CONTROLLER_P1_OUT_SENSOR_DYNAMIC_SWITCH_1,
           "mtk-cam",
           "mtk-cam raw-0",
           "mtk-cam raw-0 meta-input",
           "mtk-cam raw-0 partial-meta-0",
           "mtk-cam raw-0 partial-meta-1",
           "mtk-cam raw-0 partial-meta-2",
           "mtk-cam raw-0 main-stream",
           "mtk-cam raw-0 yuvo",
           "mtk-cam raw-0 rzh1n2to-1",
           "mtk-cam raw-0 rzh1n2to-2",
           "mtk-cam raw-0 drzs4no-1",
           "seninf-2",
           "sensor0",
           "",
           "",
           "",
           "",
           "",
           "",
           "",
           "",
           "",
           "",
           "seninf-0",
           "sensor1"},
          {MEDIA_CONTROLLER_P1_OUT2,
           "mtk-cam",
           "",
           "",
           "",
           "",
           "",
           "",
           "",
           "",
           "",
           "",
           "",
           "",
           "mtk-cam raw-1",
           "mtk-cam raw-1 meta-input",
           "mtk-cam raw-1 partial-meta-0",
           "mtk-cam raw-1 partial-meta-1",
           "mtk-cam raw-1 partial-meta-2",
           "mtk-cam raw-1 main-stream",
           "mtk-cam raw-1 yuvo",
           "mtk-cam raw-1 rzh1n2to-1",
           "mtk-cam raw-1 rzh1n2to-2",
           "mtk-cam raw-1 drzs4no-1",
           "seninf-0",
           ""},
          {MEDIA_CONTROLLER_P1_OUT2_SENSOR,
           "mtk-cam",
           "",
           "",
           "",
           "",
           "",
           "",
           "",
           "",
           "",
           "",
           "",
           "",
           "mtk-cam raw-1",
           "mtk-cam raw-1 meta-input",
           "mtk-cam raw-1 partial-meta-0",
           "mtk-cam raw-1 partial-meta-1",
           "mtk-cam raw-1 partial-meta-2",
           "mtk-cam raw-1 main-stream",
           "mtk-cam raw-1 yuvo",
           "mtk-cam raw-1 rzh1n2to-1",
           "mtk-cam raw-1 rzh1n2to-2",
           "mtk-cam raw-1 drzs4no-1",
           "seninf-0",
           "sensor1"},
          {MEDIA_CONTROLLER_P1_OUT3,
           "mtk-cam",
           "mtk-cam raw-0",
           "mtk-cam raw-0 meta-input",
           "mtk-cam raw-0 partial-meta-0",
           "mtk-cam raw-0 partial-meta-1",
           "mtk-cam raw-0 partial-meta-2",
           "mtk-cam raw-0 main-stream",
           "mtk-cam raw-0 yuvo",
           "mtk-cam raw-0 rzh1n2to-1",
           "mtk-cam raw-0 rzh1n2to-2",
           "mtk-cam raw-0 drzs4no-1",
           "seninf-2",
           "sensor0",
           "mtk-cam raw-1",
           "mtk-cam raw-1 meta-input",
           "mtk-cam raw-1 partial-meta-0",
           "mtk-cam raw-1 partial-meta-1",
           "mtk-cam raw-1 partial-meta-2",
           "mtk-cam raw-1 main-stream",
           "mtk-cam raw-1 yuvo",
           "mtk-cam raw-1 rzh1n2to-1",
           "mtk-cam raw-1 rzh1n2to-2",
           "mtk-cam raw-1 drzs4no-1",
           "seninf-0",
           "sensor1"},
      };

  MediaCtrl_P1Topology* P1Topology    = MediaCtrl_P1Topology_MT6771;
  MediaCtrl_P1Topology* SubP1Topology = NULL;

  int Mdevcase = mdevTag & MEDIA_CONTROLLER_TAG;
  string modelName;
  switch (Mdevcase) {
    case MEDIA_CONTROLLER_P1_TAG:
      for (i = 0; i < P1tagNum; i++) {
        if (mdevTag == P1Topology[i].tag) {
          SubP1Topology = &P1Topology[i];
          LOGD("mdevname %s, hubname %s", SubP1Topology->mdev_name.c_str(),
               SubP1Topology->hub_name.c_str());
        }
      }
      modelName = SubP1Topology->mdev_name;
      break;

    default:
      break;
  }
  return modelName;
}

string MediaCtrlConfig::getMediaDevicePathByName(const string& modelName) {
  DLOGD("model name(%s)", modelName.c_str());
  const char* MEDIADEVICES = "media";
  const char* DEVICE_PATH = "/dev/";

  string mediaDevicePath;

  vector<string> candidates;
  DIR* dir = nullptr;
  if ((dir = opendir(DEVICE_PATH)) != nullptr) {
    dirent* dirEnt = nullptr;
    while ((dirEnt = readdir(dir)) != nullptr) {
      const string candidatePath = dirEnt->d_name;
      if (candidatePath.find(MEDIADEVICES) != string::npos) {
        DLOGD("found candidate(%s)", candidatePath.c_str());
        string found_one = DEVICE_PATH;
        found_one += candidatePath;
        candidates.push_back(std::move(found_one));
      }
    }
    closedir(dir);
  } else {
    LOGW("Failed to open directory: %s", DEVICE_PATH);
  }

  for (const auto& candidate : candidates) {
    // make sure media devices will be closed when they go out of scope.
    auto Deleter = [](MtkMediaController* mc) {
      mc->close();
      delete mc;
    };
    std::unique_ptr<MtkMediaController, decltype(Deleter)> controller(
      new MtkMediaController(modelName.c_str(), candidate.c_str()),
      Deleter);

    int retVal = controller->init();

    // We may run into devices that this HAL won't use -> skip to next
    if (retVal == -EPERM)
      continue;

    struct media_device_info info;
    int ret = controller->getMediaDevInfo(info);
    if (ret < 0) {
      LOGE("Cannot get media device information.");
      return mediaDevicePath;
    }

    if (strlen(info.model) != modelName.size())
      continue;

    if (strncmp(info.model, modelName.c_str(),
                MIN(sizeof(info.model), modelName.size())) == 0) {
      LOGD("Found device that matches: %s %s", modelName.c_str(),
           candidate.c_str());
      mediaDevicePath += candidate;
      break;
    }
  }

  return mediaDevicePath;
}

void MediaCtrlConfig::addVideoNodes(
  const string& name, MediaCtlConfig* config) {
  const string_view name__(name);
  MediaCtrlConfig::addVideoNodes(name__, config);
}

void MediaCtrlConfig::addVideoNodes(
  const string_view& name, MediaCtlConfig* config) {
  if (!name.empty() && config) {
    MediaCtlElement mediaCtlElement;
    mediaCtlElement.name = name;
    config->mVideoNodes.push_back(mediaCtlElement);
    DLOGD("add videonode(%*s)", (int)name.length(), name.data());
  }
}

void MediaCtrlConfig::addLinkParams(const string& srcName,
                                    const int srcPad,
                                    const string& sinkName,
                                    const int sinkPad,
                                    const bool enable,
                                    const int flags,
                                    MediaCtlConfig* config) {
  const string_view srcName__(srcName), sinkName__(sinkName);
  addLinkParams(srcName__, srcPad, sinkName__, sinkPad, enable, flags, config);
}

void MediaCtrlConfig::addLinkParams(const string_view& srcName,
                                    const int srcPad,
                                    const string_view& sinkName,
                                    const int sinkPad,
                                    const bool enable,
                                    const int flags,
                                    MediaCtlConfig* config) {
  if (!srcName.empty() && !sinkName.empty() && config) {
    MediaCtlLinkParams mediaCtlLinkParams;
    mediaCtlLinkParams.srcName = srcName;
    mediaCtlLinkParams.srcPad = srcPad;
    mediaCtlLinkParams.sinkName = sinkName;
    mediaCtlLinkParams.sinkPad = sinkPad;
    mediaCtlLinkParams.enable = enable;
    mediaCtlLinkParams.flags = flags;
    config->mLinkParams.push_back(mediaCtlLinkParams);
        LOGV("srcName(%*s)|srcPad(%d) -> sinkPad(%d)|sinkName(%*s) enable(%d) "
        "flag(0x%08x)",
        (int)srcName.length(), srcName.data(), srcPad,
        sinkPad, (int)sinkName.length(), sinkName.data(),
        enable, flags);
  }
}

// TODO(MTK): We NEED TO devise a traversal algorithm to
// parse the whole camsys media device topology instead of a crafted one.
void MediaCtrlConfig::CreateMediaCtlGraph(int enFlags,
            MediaCtlConfig* mediaCtlConfig,
            const MediaCtrl_P1Topology* topology) {
  // 1st sensor-seninf-raw
  addVideoNodes(topology->sensor_name, mediaCtlConfig);
  addVideoNodes(topology->seninf_name, mediaCtlConfig);
  addVideoNodes(topology->hub_name, mediaCtlConfig);
  addLinkParams(topology->sensor_name, 0, topology->seninf_name, 0, 1,
                MEDIA_LNK_FL_ENABLED, mediaCtlConfig);
  addLinkParams(topology->seninf_name, 1, topology->hub_name, 0, 1,
                MEDIA_LNK_FL_ENABLED, mediaCtlConfig);

  // 2nd sensor-seninf-raw
  addVideoNodes(topology->sec_sensor_name, mediaCtlConfig);
  addVideoNodes(topology->sec_seninf_name, mediaCtlConfig);
  addVideoNodes(topology->sec_hub_name, mediaCtlConfig);
  addLinkParams(topology->sec_sensor_name, 0, topology->sec_seninf_name, 0, 1,
                MEDIA_LNK_FL_ENABLED, mediaCtlConfig);
  addLinkParams(topology->sec_seninf_name, 1, topology->sec_hub_name, 0, 1,
                MEDIA_LNK_FL_ENABLED, mediaCtlConfig);

  // 3rd sensor-seninf-raw
  addVideoNodes(topology->thd_sensor_name, mediaCtlConfig);
  addVideoNodes(topology->thd_seninf_name, mediaCtlConfig);
  addVideoNodes(topology->thd_hub_name, mediaCtlConfig);
  addLinkParams(topology->thd_sensor_name, 0, topology->thd_seninf_name, 0, 1,
                MEDIA_LNK_FL_ENABLED, mediaCtlConfig);
  addLinkParams(topology->thd_seninf_name, 1, topology->thd_hub_name, 0, 1,
                MEDIA_LNK_FL_ENABLED, mediaCtlConfig);

  if (enFlags & META_IN_EN) {
    addVideoNodes(topology->tuning_source_name, mediaCtlConfig);
    addLinkParams(topology->tuning_source_name, 0, topology->hub_name,
                  HUB_META_IN_PAD, 1, MEDIA_LNK_FL_ENABLED, mediaCtlConfig);
    addVideoNodes(topology->sec_tuning_source_name, mediaCtlConfig);
    addLinkParams(topology->sec_tuning_source_name, 0, topology->sec_hub_name,
                  HUB_META_IN_PAD, 1, MEDIA_LNK_FL_ENABLED, mediaCtlConfig);
    addVideoNodes(topology->thd_tuning_source_name, mediaCtlConfig);
    addLinkParams(topology->thd_tuning_source_name, 0, topology->thd_hub_name,
                  HUB_META_IN_PAD, 1, MEDIA_LNK_FL_ENABLED, mediaCtlConfig);
  }
  if (enFlags & META_OUT_0_EN) {
    addVideoNodes(topology->tuning_sink1_name, mediaCtlConfig);
    addLinkParams(topology->hub_name, HUB_META_OUT0_PAD,
                  topology->tuning_sink1_name, 0, 1, MEDIA_LNK_FL_ENABLED,
                  mediaCtlConfig);
    addVideoNodes(topology->sec_tuning_sink1_name, mediaCtlConfig);
    addLinkParams(topology->sec_hub_name, HUB_META_OUT0_PAD,
                  topology->sec_tuning_sink1_name, 0, 1, MEDIA_LNK_FL_ENABLED,
                  mediaCtlConfig);
    addVideoNodes(topology->thd_tuning_sink1_name, mediaCtlConfig);
    addLinkParams(topology->thd_hub_name, HUB_META_OUT0_PAD,
                  topology->thd_tuning_sink1_name, 0, 1, MEDIA_LNK_FL_ENABLED,
                  mediaCtlConfig);
  }
  if (enFlags & META_OUT_1_EN) {
    addVideoNodes(topology->tuning_sink2_name, mediaCtlConfig);
    addLinkParams(topology->hub_name, HUB_META_OUT1_PAD,
                  topology->tuning_sink2_name, 0, 1, MEDIA_LNK_FL_ENABLED,
                  mediaCtlConfig);
    addVideoNodes(topology->sec_tuning_sink2_name, mediaCtlConfig);
    addLinkParams(topology->sec_hub_name, HUB_META_OUT1_PAD,
                  topology->sec_tuning_sink2_name, 0, 1, MEDIA_LNK_FL_ENABLED,
                  mediaCtlConfig);
    addVideoNodes(topology->thd_tuning_sink2_name, mediaCtlConfig);
    addLinkParams(topology->thd_hub_name, HUB_META_OUT1_PAD,
                  topology->thd_tuning_sink2_name, 0, 1, MEDIA_LNK_FL_ENABLED,
                  mediaCtlConfig);
  }
  if (enFlags & META_OUT_2_EN) {
    addVideoNodes(topology->tuning_sink3_name, mediaCtlConfig);
    addLinkParams(topology->hub_name, HUB_META_OUT2_PAD,
                  topology->tuning_sink3_name, 0, 1, MEDIA_LNK_FL_ENABLED,
                  mediaCtlConfig);
    addVideoNodes(topology->sec_tuning_sink3_name, mediaCtlConfig);
    addLinkParams(topology->sec_hub_name, HUB_META_OUT2_PAD,
                  topology->sec_tuning_sink3_name, 0, 1, MEDIA_LNK_FL_ENABLED,
                  mediaCtlConfig);
    addVideoNodes(topology->thd_tuning_sink3_name, mediaCtlConfig);
    addLinkParams(topology->thd_hub_name, HUB_META_OUT2_PAD,
                  topology->thd_tuning_sink3_name, 0, 1, MEDIA_LNK_FL_ENABLED,
                  mediaCtlConfig);
  }
  if (enFlags & EXTMETA_0_EN) {
    addVideoNodes(topology->extmeta_sink1_name, mediaCtlConfig);
    addLinkParams(topology->hub_name, HUB_EXTMETA_OUT0_PAD,
                  topology->extmeta_sink1_name, 0, 1, MEDIA_LNK_FL_ENABLED,
                  mediaCtlConfig);
    addVideoNodes(topology->sec_extmeta_sink1_name, mediaCtlConfig);
    addLinkParams(topology->sec_hub_name, HUB_EXTMETA_OUT0_PAD,
                  topology->sec_extmeta_sink1_name, 0, 1, MEDIA_LNK_FL_ENABLED,
                  mediaCtlConfig);
    addVideoNodes(topology->thd_extmeta_sink1_name, mediaCtlConfig);
    addLinkParams(topology->thd_hub_name, HUB_EXTMETA_OUT0_PAD,
                  topology->thd_extmeta_sink1_name, 0, 1, MEDIA_LNK_FL_ENABLED,
                  mediaCtlConfig);
  }
  if (enFlags & EXTMETA_1_EN) {
    addVideoNodes(topology->extmeta_sink2_name, mediaCtlConfig);
    addLinkParams(topology->hub_name, HUB_EXTMETA_OUT1_PAD,
                  topology->extmeta_sink2_name, 0, 1, MEDIA_LNK_FL_ENABLED,
                  mediaCtlConfig);
    addVideoNodes(topology->sec_extmeta_sink2_name, mediaCtlConfig);
    addLinkParams(topology->sec_hub_name, HUB_EXTMETA_OUT1_PAD,
                  topology->sec_extmeta_sink2_name, 0, 1, MEDIA_LNK_FL_ENABLED,
                  mediaCtlConfig);
    addVideoNodes(topology->thd_extmeta_sink2_name, mediaCtlConfig);
    addLinkParams(topology->thd_hub_name, HUB_EXTMETA_OUT1_PAD,
                  topology->thd_extmeta_sink2_name, 0, 1, MEDIA_LNK_FL_ENABLED,
                  mediaCtlConfig);
  }
  if (enFlags & EXTMETA_2_EN) {
    addVideoNodes(topology->extmeta_sink3_name, mediaCtlConfig);
    addLinkParams(topology->hub_name, HUB_EXTMETA_OUT2_PAD,
                  topology->extmeta_sink3_name, 0, 1, MEDIA_LNK_FL_ENABLED,
                  mediaCtlConfig);
    addVideoNodes(topology->sec_extmeta_sink3_name, mediaCtlConfig);
    addLinkParams(topology->sec_hub_name, HUB_EXTMETA_OUT2_PAD,
                  topology->sec_extmeta_sink3_name, 0, 1, MEDIA_LNK_FL_ENABLED,
                  mediaCtlConfig);
    addVideoNodes(topology->thd_extmeta_sink3_name, mediaCtlConfig);
    addLinkParams(topology->thd_hub_name, HUB_EXTMETA_OUT2_PAD,
                  topology->thd_extmeta_sink3_name, 0, 1, MEDIA_LNK_FL_ENABLED,
                  mediaCtlConfig);
  }
  if (enFlags & YUVO1_EN) {
    addVideoNodes(topology->yuvo1_sink_name, mediaCtlConfig);
    addLinkParams(topology->hub_name, HUB_YUVO1_PAD, topology->yuvo1_sink_name,
                  0, 1, MEDIA_LNK_FL_ENABLED, mediaCtlConfig);
    addVideoNodes(topology->sec_yuvo1_sink_name, mediaCtlConfig);
    addLinkParams(topology->sec_hub_name, HUB_YUVO1_PAD,
                  topology->sec_yuvo1_sink_name, 0, 1, MEDIA_LNK_FL_ENABLED,
                  mediaCtlConfig);
    addVideoNodes(topology->thd_yuvo1_sink_name, mediaCtlConfig);
    addLinkParams(topology->thd_hub_name, HUB_YUVO1_PAD,
                  topology->thd_yuvo1_sink_name, 0, 1, MEDIA_LNK_FL_ENABLED,
                  mediaCtlConfig);
  }
  if (enFlags & YUVO2_EN) {
    addVideoNodes(topology->yuvo2_sink_name, mediaCtlConfig);
    addLinkParams(topology->hub_name, HUB_YUVO2_PAD, topology->yuvo2_sink_name,
                  0, 1, MEDIA_LNK_FL_ENABLED, mediaCtlConfig);
    addVideoNodes(topology->sec_yuvo2_sink_name, mediaCtlConfig);
    addLinkParams(topology->sec_hub_name, HUB_YUVO2_PAD,
                  topology->sec_yuvo2_sink_name, 0, 1, MEDIA_LNK_FL_ENABLED,
                  mediaCtlConfig);
    addVideoNodes(topology->thd_yuvo2_sink_name, mediaCtlConfig);
    addLinkParams(topology->thd_hub_name, HUB_YUVO2_PAD,
                  topology->thd_yuvo2_sink_name, 0, 1, MEDIA_LNK_FL_ENABLED,
                  mediaCtlConfig);
  }
  if (enFlags & YUVO3_EN) {
    addVideoNodes(topology->yuvo3_sink_name, mediaCtlConfig);
    addLinkParams(topology->hub_name, HUB_YUVO3_PAD, topology->yuvo3_sink_name,
                  0, 1, MEDIA_LNK_FL_ENABLED, mediaCtlConfig);
    addVideoNodes(topology->sec_yuvo3_sink_name, mediaCtlConfig);
    addLinkParams(topology->sec_hub_name, HUB_YUVO3_PAD,
                  topology->sec_yuvo3_sink_name, 0, 1, MEDIA_LNK_FL_ENABLED,
                  mediaCtlConfig);
    addVideoNodes(topology->thd_yuvo3_sink_name, mediaCtlConfig);
    addLinkParams(topology->thd_hub_name, HUB_YUVO3_PAD,
                  topology->thd_yuvo3_sink_name, 0, 1, MEDIA_LNK_FL_ENABLED,
                  mediaCtlConfig);
  }
  if (enFlags & YUVO4_EN) {
    addVideoNodes(topology->yuvo4_sink_name, mediaCtlConfig);
    addLinkParams(topology->hub_name, HUB_YUVO4_PAD, topology->yuvo4_sink_name,
                  0, 1, MEDIA_LNK_FL_ENABLED, mediaCtlConfig);
    addVideoNodes(topology->sec_yuvo4_sink_name, mediaCtlConfig);
    addLinkParams(topology->sec_hub_name, HUB_YUVO4_PAD,
                  topology->sec_yuvo4_sink_name, 0, 1, MEDIA_LNK_FL_ENABLED,
                  mediaCtlConfig);
    addVideoNodes(topology->thd_yuvo4_sink_name, mediaCtlConfig);
    addLinkParams(topology->thd_hub_name, HUB_YUVO4_PAD,
                  topology->thd_yuvo4_sink_name, 0, 1, MEDIA_LNK_FL_ENABLED,
                  mediaCtlConfig);
  }
  if (enFlags & YUVO5_EN) {
    addVideoNodes(topology->yuvo5_sink_name, mediaCtlConfig);
    addLinkParams(topology->hub_name, HUB_YUVO5_PAD, topology->yuvo5_sink_name,
                  0, 1, MEDIA_LNK_FL_ENABLED, mediaCtlConfig);
    addVideoNodes(topology->sec_yuvo5_sink_name, mediaCtlConfig);
    addLinkParams(topology->sec_hub_name, HUB_YUVO5_PAD,
                  topology->sec_yuvo5_sink_name, 0, 1, MEDIA_LNK_FL_ENABLED,
                  mediaCtlConfig);
    addVideoNodes(topology->thd_yuvo5_sink_name, mediaCtlConfig);
    addLinkParams(topology->thd_hub_name, HUB_YUVO5_PAD,
                  topology->thd_yuvo5_sink_name, 0, 1, MEDIA_LNK_FL_ENABLED,
                  mediaCtlConfig);
  }
  if (enFlags & DRZS4NO1_EN) {
    addVideoNodes(topology->drzs4no1_sink_name, mediaCtlConfig);
    addLinkParams(topology->hub_name, HUB_DRZS4NO1_PAD,
                  topology->drzs4no1_sink_name, 0, 1, MEDIA_LNK_FL_ENABLED,
                  mediaCtlConfig);
    addVideoNodes(topology->sec_drzs4no1_sink_name, mediaCtlConfig);
    addLinkParams(topology->sec_hub_name, HUB_DRZS4NO1_PAD,
                  topology->sec_drzs4no1_sink_name, 0, 1, MEDIA_LNK_FL_ENABLED,
                  mediaCtlConfig);
    addVideoNodes(topology->thd_drzs4no1_sink_name, mediaCtlConfig);
    addLinkParams(topology->thd_hub_name, HUB_DRZS4NO1_PAD,
                  topology->thd_drzs4no1_sink_name, 0, 1, MEDIA_LNK_FL_ENABLED,
                  mediaCtlConfig);
  }
  if (enFlags & DRZS4NO2_EN) {
    addVideoNodes(topology->drzs4no2_sink_name, mediaCtlConfig);
    addLinkParams(topology->hub_name, HUB_DRZS4NO2_PAD,
                  topology->drzs4no2_sink_name, 0, 1, MEDIA_LNK_FL_ENABLED,
                  mediaCtlConfig);
    addVideoNodes(topology->sec_drzs4no2_sink_name, mediaCtlConfig);
    addLinkParams(topology->sec_hub_name, HUB_DRZS4NO2_PAD,
                  topology->sec_drzs4no2_sink_name, 0, 1, MEDIA_LNK_FL_ENABLED,
                  mediaCtlConfig);
    addVideoNodes(topology->thd_drzs4no2_sink_name, mediaCtlConfig);
    addLinkParams(topology->thd_hub_name, HUB_DRZS4NO2_PAD,
                  topology->thd_drzs4no2_sink_name, 0, 1, MEDIA_LNK_FL_ENABLED,
                  mediaCtlConfig);
  }
  if (enFlags & DRZS4NO3_EN) {
    addVideoNodes(topology->drzs4no3_sink_name, mediaCtlConfig);
    addLinkParams(topology->hub_name, HUB_DRZS4NO3_PAD,
                  topology->drzs4no3_sink_name, 0, 1, MEDIA_LNK_FL_ENABLED,
                  mediaCtlConfig);
    addVideoNodes(topology->sec_drzs4no3_sink_name, mediaCtlConfig);
    addLinkParams(topology->sec_hub_name, HUB_DRZS4NO3_PAD,
                  topology->sec_drzs4no3_sink_name, 0, 1, MEDIA_LNK_FL_ENABLED,
                  mediaCtlConfig);
    addVideoNodes(topology->thd_drzs4no3_sink_name, mediaCtlConfig);
    addLinkParams(topology->thd_hub_name, HUB_DRZS4NO2_PAD,
                  topology->thd_drzs4no3_sink_name, 0, 1, MEDIA_LNK_FL_ENABLED,
                  mediaCtlConfig);
  }
  if (enFlags & RZH1N2TO1_EN) {
    addVideoNodes(topology->rzh1n2to1_sink_name, mediaCtlConfig);
    addLinkParams(topology->hub_name, HUB_RZH1N2TO1_PAD,
                  topology->rzh1n2to1_sink_name, 0, 1, MEDIA_LNK_FL_ENABLED,
                  mediaCtlConfig);
    addVideoNodes(topology->sec_rzh1n2to1_sink_name, mediaCtlConfig);
    addLinkParams(topology->sec_hub_name, HUB_RZH1N2TO1_PAD,
                  topology->sec_rzh1n2to1_sink_name, 0, 1, MEDIA_LNK_FL_ENABLED,
                  mediaCtlConfig);
    addVideoNodes(topology->thd_rzh1n2to1_sink_name, mediaCtlConfig);
    addLinkParams(topology->thd_hub_name, HUB_RZH1N2TO1_PAD,
                  topology->thd_rzh1n2to1_sink_name, 0, 1, MEDIA_LNK_FL_ENABLED,
                  mediaCtlConfig);
  }
  if (enFlags & RZH1N2TO2_EN) {
    addVideoNodes(topology->rzh1n2to2_sink_name, mediaCtlConfig);
    addLinkParams(topology->hub_name, HUB_RZH1N2TO2_PAD,
                  topology->rzh1n2to2_sink_name, 0, 1, MEDIA_LNK_FL_ENABLED,
                  mediaCtlConfig);
    addVideoNodes(topology->sec_rzh1n2to2_sink_name, mediaCtlConfig);
    addLinkParams(topology->sec_hub_name, HUB_RZH1N2TO2_PAD,
                  topology->sec_rzh1n2to2_sink_name, 0, 1, MEDIA_LNK_FL_ENABLED,
                  mediaCtlConfig);
    addVideoNodes(topology->thd_rzh1n2to2_sink_name, mediaCtlConfig);
    addLinkParams(topology->thd_hub_name, HUB_RZH1N2TO1_PAD,
                  topology->thd_rzh1n2to2_sink_name, 0, 1, MEDIA_LNK_FL_ENABLED,
                  mediaCtlConfig);
  }
  if (enFlags & RZH1N2TO3_EN) {
    addVideoNodes(topology->rzh1n2to3_sink_name, mediaCtlConfig);
    addLinkParams(topology->hub_name, HUB_RZH1N2TO3_PAD,
                  topology->rzh1n2to3_sink_name, 0, 1, MEDIA_LNK_FL_ENABLED,
                  mediaCtlConfig);
    addVideoNodes(topology->sec_rzh1n2to3_sink_name, mediaCtlConfig);
    addLinkParams(topology->sec_hub_name, HUB_RZH1N2TO3_PAD,
                  topology->sec_rzh1n2to3_sink_name, 0, 1, MEDIA_LNK_FL_ENABLED,
                  mediaCtlConfig);
    addVideoNodes(topology->thd_rzh1n2to3_sink_name, mediaCtlConfig);
    addLinkParams(topology->thd_hub_name, HUB_RZH1N2TO3_PAD,
                  topology->thd_rzh1n2to3_sink_name, 0, 1, MEDIA_LNK_FL_ENABLED,
                  mediaCtlConfig);
  }
  if (enFlags & DRZB2NO1_EN) {
    addVideoNodes(topology->drzb2no1_sink_name, mediaCtlConfig);
    addLinkParams(topology->hub_name, HUB_DRZB2NO1_PAD,
                  topology->drzb2no1_sink_name, 0, 1, MEDIA_LNK_FL_ENABLED,
                  mediaCtlConfig);
    addVideoNodes(topology->sec_drzb2no1_sink_name, mediaCtlConfig);
    addLinkParams(topology->sec_hub_name, HUB_DRZB2NO1_PAD,
                  topology->sec_drzb2no1_sink_name, 0, 1, MEDIA_LNK_FL_ENABLED,
                  mediaCtlConfig);
    addVideoNodes(topology->thd_drzb2no1_sink_name, mediaCtlConfig);
    addLinkParams(topology->thd_hub_name, HUB_DRZB2NO1_PAD,
                  topology->thd_drzb2no1_sink_name, 0, 1, MEDIA_LNK_FL_ENABLED,
                  mediaCtlConfig);
  }
  if (enFlags & IPUO_EN) {
    addVideoNodes(topology->ipuo_sink_name, mediaCtlConfig);
    addLinkParams(topology->hub_name, HUB_IPUO_PAD,
                  topology->ipuo_sink_name, 0, 1, MEDIA_LNK_FL_ENABLED,
                  mediaCtlConfig);
    addVideoNodes(topology->sec_ipuo_sink_name, mediaCtlConfig);
    addLinkParams(topology->sec_hub_name, HUB_IPUO_PAD,
                  topology->sec_ipuo_sink_name, 0, 1, MEDIA_LNK_FL_ENABLED,
                  mediaCtlConfig);
    addVideoNodes(topology->thd_ipuo_sink_name, mediaCtlConfig);
    addLinkParams(topology->thd_hub_name, HUB_IPUO_PAD,
                  topology->thd_ipuo_sink_name, 0, 1, MEDIA_LNK_FL_ENABLED,
                  mediaCtlConfig);
  }

  if (enFlags & RAWI2_EN) {
    addVideoNodes(topology->rawi2_source_name, mediaCtlConfig);
    addLinkParams(topology->rawi2_source_name, 0, topology->hub_name,
                  HUB_RAWI2_IN_PAD, 1, MEDIA_LNK_FL_ENABLED, mediaCtlConfig);
    addVideoNodes(topology->sec_rawi2_source_name, mediaCtlConfig);
    addLinkParams(topology->sec_rawi2_source_name, 0, topology->sec_hub_name,
                  HUB_RAWI2_IN_PAD, 1, MEDIA_LNK_FL_ENABLED, mediaCtlConfig);
    addVideoNodes(topology->thd_rawi2_source_name, mediaCtlConfig);
    addLinkParams(topology->thd_rawi2_source_name, 0, topology->thd_hub_name,
                  HUB_RAWI2_IN_PAD, 1, MEDIA_LNK_FL_ENABLED, mediaCtlConfig);
  }
  if (enFlags & SVIMGO1_EN) {
    addVideoNodes(topology->svimgo1_sink_name, mediaCtlConfig);
    addLinkParams(topology->hub_name, HUB_SVIMGO1_PAD,
                  topology->svimgo1_sink_name, 0, 1, MEDIA_LNK_FL_ENABLED,
                  mediaCtlConfig);
    addVideoNodes(topology->sec_svimgo1_sink_name, mediaCtlConfig);
    addLinkParams(topology->sec_hub_name, HUB_SVIMGO1_PAD,
                  topology->sec_svimgo1_sink_name, 0, 1, MEDIA_LNK_FL_ENABLED,
                  mediaCtlConfig);
    addVideoNodes(topology->thd_svimgo1_sink_name, mediaCtlConfig);
    addLinkParams(topology->thd_hub_name, HUB_SVIMGO1_PAD,
                  topology->thd_svimgo1_sink_name, 0, 1, MEDIA_LNK_FL_ENABLED,
                  mediaCtlConfig);
  }
  if (enFlags & SVIMGO2_EN) {
    addVideoNodes(topology->svimgo2_sink_name, mediaCtlConfig);
    addLinkParams(topology->hub_name, HUB_SVIMGO2_PAD,
                  topology->svimgo2_sink_name, 0, 1, MEDIA_LNK_FL_ENABLED,
                  mediaCtlConfig);
    addVideoNodes(topology->sec_svimgo2_sink_name, mediaCtlConfig);
    addLinkParams(topology->sec_hub_name, HUB_SVIMGO2_PAD,
                  topology->sec_svimgo2_sink_name, 0, 1, MEDIA_LNK_FL_ENABLED,
                  mediaCtlConfig);
    addVideoNodes(topology->thd_svimgo2_sink_name, mediaCtlConfig);
    addLinkParams(topology->thd_hub_name, HUB_SVIMGO2_PAD,
                  topology->thd_svimgo2_sink_name, 0, 1, MEDIA_LNK_FL_ENABLED,
                  mediaCtlConfig);
  }



  addVideoNodes(topology->imgo_sink_name, mediaCtlConfig);
  addLinkParams(topology->hub_name, HUB_IMGO_PAD, topology->imgo_sink_name, 0,
                1, MEDIA_LNK_FL_ENABLED, mediaCtlConfig);

  addVideoNodes(topology->sec_imgo_sink_name, mediaCtlConfig);
  addLinkParams(topology->sec_hub_name, HUB_IMGO_PAD,
                topology->sec_imgo_sink_name, 0, 1, MEDIA_LNK_FL_ENABLED,
                mediaCtlConfig);

  addVideoNodes(topology->thd_imgo_sink_name, mediaCtlConfig);
  addLinkParams(topology->thd_hub_name, HUB_IMGO_PAD,
                topology->thd_imgo_sink_name, 0, 1, MEDIA_LNK_FL_ENABLED,
                mediaCtlConfig);

  addVideoNodes(topology->fourth_sensor_name, mediaCtlConfig);
  addVideoNodes(topology->fourth_seninf_name, mediaCtlConfig);
  addVideoNodes(topology->fifth_sensor_name, mediaCtlConfig);
  addVideoNodes(topology->fifth_seninf_name, mediaCtlConfig);

  addVideoNodes(topology->sixth_sensor_name, mediaCtlConfig);
  addVideoNodes(topology->sixth_seninf_name, mediaCtlConfig);

  addVideoNodes(topology->seventh_sensor_name, mediaCtlConfig);
  addVideoNodes(topology->seventh_seninf_name, mediaCtlConfig);

  addVideoNodes(topology->svhub_name, mediaCtlConfig);
  addVideoNodes(topology->svhub_sink_name, mediaCtlConfig);
  addVideoNodes(topology->sec_svhub_name, mediaCtlConfig);
  addVideoNodes(topology->sec_svhub_sink_name, mediaCtlConfig);
  addVideoNodes(topology->thd_svhub_name, mediaCtlConfig);
  addVideoNodes(topology->thd_svhub_sink_name, mediaCtlConfig);
  addVideoNodes(topology->fourth_svhub_name, mediaCtlConfig);
  addVideoNodes(topology->fourth_svhub_sink_name, mediaCtlConfig);
  addVideoNodes(topology->fifth_svhub_name, mediaCtlConfig);
  addVideoNodes(topology->fifth_svhub_sink_name, mediaCtlConfig);
  addVideoNodes(topology->sixth_svhub_name, mediaCtlConfig);
  addVideoNodes(topology->sixth_svhub_sink_name, mediaCtlConfig);
  addVideoNodes(topology->seventh_svhub_name, mediaCtlConfig);
  addVideoNodes(topology->seventh_svhub_sink_name, mediaCtlConfig);
  addVideoNodes(topology->eighth_svhub_name, mediaCtlConfig);
  addVideoNodes(topology->eighth_svhub_sink_name, mediaCtlConfig);
  addVideoNodes(topology->ninth_svhub_name, mediaCtlConfig);
  addVideoNodes(topology->ninth_svhub_sink_name, mediaCtlConfig);
  addVideoNodes(topology->tenth_svhub_name, mediaCtlConfig);
  addVideoNodes(topology->tenth_svhub_sink_name, mediaCtlConfig);
  addVideoNodes(topology->eleventh_svhub_name, mediaCtlConfig);
  addVideoNodes(topology->eleventh_svhub_sink_name, mediaCtlConfig);
  addVideoNodes(topology->twelfth_svhub_name, mediaCtlConfig);
  addVideoNodes(topology->twelfth_svhub_sink_name, mediaCtlConfig);
  addVideoNodes(topology->thirteenth_svhub_name, mediaCtlConfig);
  addVideoNodes(topology->thirteenth_svhub_sink_name, mediaCtlConfig);
  addVideoNodes(topology->fourteenth_svhub_name, mediaCtlConfig);
  addVideoNodes(topology->fourteenth_svhub_sink_name, mediaCtlConfig);
  addVideoNodes(topology->fifteenth_svhub_name, mediaCtlConfig);
  addVideoNodes(topology->fifteenth_svhub_sink_name, mediaCtlConfig);
  addVideoNodes(topology->sixteenth_svhub_name, mediaCtlConfig);
  addVideoNodes(topology->sixteenth_svhub_sink_name, mediaCtlConfig);

  if (enFlags & SVEXT_EN) {
    addVideoNodes(topology->svhub_ext_sink_name, mediaCtlConfig);
    addVideoNodes(topology->sec_svhub_ext_sink_name, mediaCtlConfig);
    addVideoNodes(topology->thd_svhub_ext_sink_name, mediaCtlConfig);
    addVideoNodes(topology->fourth_svhub_ext_sink_name, mediaCtlConfig);
    addVideoNodes(topology->fifth_svhub_ext_sink_name, mediaCtlConfig);
    addVideoNodes(topology->sixth_svhub_ext_sink_name, mediaCtlConfig);
    addVideoNodes(topology->seventh_svhub_ext_sink_name, mediaCtlConfig);
    addVideoNodes(topology->eighth_svhub_ext_sink_name, mediaCtlConfig);
    addVideoNodes(topology->ninth_svhub_ext_sink_name, mediaCtlConfig);
    addVideoNodes(topology->ninth_svhub_sink_name, mediaCtlConfig);
    addVideoNodes(topology->tenth_svhub_ext_sink_name, mediaCtlConfig);
    addVideoNodes(topology->eleventh_svhub_ext_sink_name, mediaCtlConfig);
    addVideoNodes(topology->twelfth_svhub_ext_sink_name, mediaCtlConfig);
    addVideoNodes(topology->thirteenth_svhub_ext_sink_name, mediaCtlConfig);
    addVideoNodes(topology->fourteenth_svhub_ext_sink_name, mediaCtlConfig);
    addVideoNodes(topology->fifteenth_svhub_ext_sink_name, mediaCtlConfig);
    addVideoNodes(topology->sixteenth_svhub_ext_sink_name, mediaCtlConfig);
  }

  addVideoNodes(topology->mrawhub_name, mediaCtlConfig);
  addVideoNodes(topology->mraw_tuning_source_name, mediaCtlConfig);
  addVideoNodes(topology->mraw_tuning_sink1_name, mediaCtlConfig);
  addVideoNodes(topology->sec_mrawhub_name, mediaCtlConfig);
  addVideoNodes(topology->sec_mraw_tuning_source_name, mediaCtlConfig);
  addVideoNodes(topology->sec_mraw_tuning_sink1_name, mediaCtlConfig);
  addVideoNodes(topology->thd_mrawhub_name, mediaCtlConfig);
  addVideoNodes(topology->thd_mraw_tuning_source_name, mediaCtlConfig);
  addVideoNodes(topology->thd_mraw_tuning_sink1_name, mediaCtlConfig);
  addVideoNodes(topology->fourth_mrawhub_name, mediaCtlConfig);
  addVideoNodes(topology->fourth_mraw_tuning_source_name, mediaCtlConfig);
  addVideoNodes(topology->fourth_mraw_tuning_sink1_name, mediaCtlConfig);
}

MediaCtlConfig MediaCtrlConfig::CreateMediaCtlGraph(
    const CamsysTopology& topology,
    const int enFlags) {
  MediaCtlConfig mediaCtlConfig;

  // helper
  auto addNodeAndLink = [&](const auto& srcNodeName, const auto srcPad,
                            const auto& sinkNodeName, const auto sinkPad,
                            /* true for source and false for sink */
                            const bool sourceOrSinkNode) {
      addVideoNodes(
        sourceOrSinkNode ? srcNodeName : sinkNodeName, &mediaCtlConfig);
      addLinkParams(srcNodeName, srcPad,
                    sinkNodeName, sinkPad,
                    true, MEDIA_LNK_FL_ENABLED, &mediaCtlConfig);
    };

  // add sensor and enable link: sensor -> seninf
  addVideoNodes(topology.sensor, &mediaCtlConfig);
  addNodeAndLink(topology.sensor, 0,
                 topology.seninf, 0, false);

  // engine: raw
  if (topology.engine == MediaEngine::RAW) {
    const auto &topology__(topology.rawTopology);

    // add seninf, raw engine and enable link: seninf -> raw engine
    addNodeAndLink(topology.seninf, 1,
                   topology__.engine, 0, false);

    // stream: raw output
    addNodeAndLink(topology__.engine, HUB_IMGO_PAD,
                   topology__.main_stream, 0, false);

    // stream: tuing input
    if (enFlags & META_IN_EN)
      addNodeAndLink(topology__.tuning_source, 0,
                     topology__.engine, HUB_META_IN_PAD, true);

    // stream: raw [2] input
    if (enFlags & RAWI2_EN)
      addNodeAndLink(topology__.rawi_source_2, 0,
                     topology__.engine, HUB_RAWI2_IN_PAD, true);

    // stream: tuing [0-2] output
    if (enFlags & META_OUT_0_EN)
      addNodeAndLink(topology__.engine, HUB_META_OUT0_PAD,
                     topology__.tuning_sink_0, 0, false);

    if (enFlags & META_OUT_1_EN)
      addNodeAndLink(topology__.engine, HUB_META_OUT1_PAD,
                     topology__.tuning_sink_1, 0, false);

    if (enFlags & META_OUT_2_EN)
      addNodeAndLink(topology__.engine, HUB_META_OUT2_PAD,
                     topology__.tuning_sink_2, 0, false);
    // stream: ext meta [0-2] output
    if (enFlags & EXTMETA_0_EN)
      addNodeAndLink(topology__.engine, HUB_EXTMETA_OUT0_PAD,
                     topology__.extmeta_sink_0, 0, false);

    if (enFlags & EXTMETA_1_EN)
      addNodeAndLink(topology__.engine, HUB_EXTMETA_OUT1_PAD,
                     topology__.extmeta_sink_1, 0, false);

    if (enFlags & EXTMETA_2_EN)
      addNodeAndLink(topology__.engine, HUB_EXTMETA_OUT2_PAD,
                     topology__.extmeta_sink_2, 0, false);

    // stream: yuv [1-5] output
    if (enFlags & YUVO1_EN)
      addNodeAndLink(topology__.engine, HUB_YUVO1_PAD,
                     topology__.yuvo_sink_1, 0, false);

    if (enFlags & YUVO2_EN)
      addNodeAndLink(topology__.engine, HUB_YUVO2_PAD,
                     topology__.yuvo_sink_2, 0, false);

    if (enFlags & YUVO3_EN)
      addNodeAndLink(topology__.engine, HUB_YUVO3_PAD,
                     topology__.yuvo_sink_3, 0, false);

    if (enFlags & YUVO4_EN)
      addNodeAndLink(topology__.engine, HUB_YUVO4_PAD,
                     topology__.yuvo_sink_4, 0, false);

    if (enFlags & YUVO5_EN)
      addNodeAndLink(topology__.engine, HUB_YUVO5_PAD,
                     topology__.yuvo_sink_5, 0, false);

    // stream: drzs4n [1-3] output
    if (enFlags & DRZS4NO1_EN)
      addNodeAndLink(topology__.engine, HUB_DRZS4NO1_PAD,
                     topology__.drzs4no_sink_1, 0, false);

    if (enFlags & DRZS4NO2_EN)
      addNodeAndLink(topology__.engine, HUB_DRZS4NO2_PAD,
                     topology__.drzs4no_sink_2, 0, false);

    if (enFlags & DRZS4NO3_EN)
      addNodeAndLink(topology__.engine, HUB_DRZS4NO3_PAD,
                     topology__.drzs4no_sink_3, 0, false);

    // stream: rzh1n2t [1-3] output
    if (enFlags & RZH1N2TO1_EN)
      addNodeAndLink(topology__.engine, HUB_RZH1N2TO1_PAD,
                     topology__.rzh1n2to_sink_1, 0, false);

    if (enFlags & RZH1N2TO2_EN)
      addNodeAndLink(topology__.engine, HUB_RZH1N2TO2_PAD,
                     topology__.rzh1n2to_sink_2, 0, false);

    if (enFlags & RZH1N2TO3_EN)
      addNodeAndLink(topology__.engine, HUB_RZH1N2TO3_PAD,
                     topology__.rzh1n2to_sink_3, 0, false);

    // temp for add drzb2no1 and ipuo for ISP7S
    if (enFlags & DRZB2NO1_EN)
      addNodeAndLink(topology__.engine, HUB_DRZB2NO1_PAD,
                     topology__.drzb2no1_sink_1, 0, false);
    if (enFlags & IPUO_EN)
      addNodeAndLink(topology__.engine, HUB_IPUO_PAD,
                     topology__.ipuo_sink_1, 0, false);

    // stream: svimgo [1-2] output
    if (enFlags & SVIMGO1_EN)
      addNodeAndLink(topology__.engine, HUB_SVIMGO1_PAD,
                     topology__.svimgo_sink_1, 0, false);

    if (enFlags & SVIMGO2_EN)
      addNodeAndLink(topology__.engine, HUB_SVIMGO2_PAD,
                     topology__.svimgo_sink_2, 0, false);
  }

  // engine: camsv
  if (topology.engine == MediaEngine::CAMSV) {
    const auto& topology__(topology.camsvTopology);

    // add seninf, camsv engine and enable link: seninf -> camsv engine
    addNodeAndLink(topology.seninf, topology.channelId,
                   topology__.engine, 0, false);

    // stream: camsv output
    addNodeAndLink(topology__.engine, 1,
                   topology__.main_stream, 0, false);
  }

  // engine: mraw
  if (topology.engine == MediaEngine::MRAW) {
    const auto& topology__(topology.mrawTopology);

    // add seninf, mraw engine and enable link: seninf -> mraw engine
    addNodeAndLink(topology.seninf, topology.channelId,
                   topology__.engine, 0, false);

    // stream: mraw meta_in
    addNodeAndLink(topology__.mraw_tuning_source, 0,
                   topology__.engine, 1, false);
    // stream: mraw meta_out
    addNodeAndLink(topology__.engine, 2,
                   topology__.mraw_tuning_sink_0, 0, false);
  }

  return { std::move(mediaCtlConfig.mLinkParams),
           std::move(mediaCtlConfig.mVideoNodes) };
}

void MediaCtrlConfig::CreateMediaCtlGraph(MediaDeviceTag mdevTag,
                                          int enFlags,
                                          MediaCtlConfig* mediaCtlConfig) {
  LOGD("mdevTag 0x%08x", mdevTag);
  int i;
  int P1tagNum = MAX_P1_MEDIADEVICETAG_NUM_MT6771;

  MediaCtrl_P1Topology
      MediaCtrl_P1Topology_MT6771[MAX_P1_MEDIADEVICETAG_NUM_MT6771] = {
          {MEDIA_CONTROLLER_P1_OUT1, "mtk-cam", "mtk-cam raw-0",
           "mtk-cam raw-0 meta-input", "mtk-cam raw-0 partial-meta-0",
           "mtk-cam raw-0 partial-meta-1", "mtk-cam raw-0 partial-meta-2",
           "mtk-cam raw-0 main-stream", "mtk-cam raw-0 yuvo",
           "mtk-cam raw-0 rzh1n2to-1", "mtk-cam raw-0 rzh1n2to-2",
           "mtk-cam raw-0 drzs4no-1", "seninf-2", ""},
          {MEDIA_CONTROLLER_P1_OUT_DYNAMIC_SWITCH_1,
           "mtk-cam",
           "mtk-cam raw-0",
           "mtk-cam raw-0 meta-input",
           "mtk-cam raw-0 partial-meta-0",
           "mtk-cam raw-0 partial-meta-1",
           "mtk-cam raw-0 partial-meta-2",
           "mtk-cam raw-0 main-stream",
           "mtk-cam raw-0 yuvo",
           "mtk-cam raw-0 rzh1n2to-1",
           "mtk-cam raw-0 rzh1n2to-2",
           "mtk-cam raw-0 drzs4no-1",
           "seninf-2",
           "",
           "mtk-cam raw-1",
           "mtk-cam raw-1 meta-input",
           "mtk-cam raw-1 partial-meta-0",
           "mtk-cam raw-1 partial-meta-1",
           "mtk-cam raw-1 partial-meta-2",
           "mtk-cam raw-1 main-stream",
           "mtk-cam raw-1 yuvo",
           "mtk-cam raw-1 rzh1n2to-1",
           "mtk-cam raw-1 rzh1n2to-2",
           "mtk-cam raw-1 drzs4no-1",
           "seninf-0",
           ""},
          {MEDIA_CONTROLLER_P1_OUT1_SENSOR, "mtk-cam", "mtk-cam raw-0",
           "mtk-cam raw-0 meta-input", "mtk-cam raw-0 partial-meta-0",
           "mtk-cam raw-0 partial-meta-1", "mtk-cam raw-0 partial-meta-2",
           "mtk-cam raw-0 main-stream", "mtk-cam raw-0 yuvo",
           "mtk-cam raw-0 rzh1n2to-1", "mtk-cam raw-0 rzh1n2to-2",
           "mtk-cam raw-0 drzs4no-1", "seninf-2", "sensor0"},
          {MEDIA_CONTROLLER_P1_OUT_SENSOR_DYNAMIC_SWITCH_1,
           "mtk-cam",
           "mtk-cam raw-0",
           "mtk-cam raw-0 meta-input",
           "mtk-cam raw-0 partial-meta-0",
           "mtk-cam raw-0 partial-meta-1",
           "mtk-cam raw-0 partial-meta-2",
           "mtk-cam raw-0 main-stream",
           "mtk-cam raw-0 yuvo",
           "mtk-cam raw-0 rzh1n2to-1",
           "mtk-cam raw-0 rzh1n2to-2",
           "mtk-cam raw-0 drzs4no-1",
           "seninf-2",
           "sensor0",
           "",
           "",
           "",
           "",
           "",
           "",
           "",
           "",
           "",
           "",
           "seninf-0",
           "sensor1"},
          {MEDIA_CONTROLLER_P1_OUT2,
           "mtk-cam",
           "",
           "",
           "",
           "",
           "",
           "",
           "",
           "",
           "",
           "",
           "",
           "",
           "mtk-cam raw-1",
           "mtk-cam raw-1 meta-input",
           "mtk-cam raw-1 partial-meta-0",
           "mtk-cam raw-1 partial-meta-1",
           "mtk-cam raw-1 partial-meta-2",
           "mtk-cam raw-1 main-stream",
           "mtk-cam raw-1 yuvo",
           "mtk-cam raw-1 rzh1n2to-1",
           "mtk-cam raw-1 rzh1n2to-2",
           "mtk-cam raw-1 drzs4no-1",
           "seninf-0",
           ""},
          {MEDIA_CONTROLLER_P1_OUT2_SENSOR,
           "mtk-cam",
           "",
           "",
           "",
           "",
           "",
           "",
           "",
           "",
           "",
           "",
           "",
           "",
           "mtk-cam raw-1",
           "mtk-cam raw-1 meta-input",
           "mtk-cam raw-1 partial-meta-0",
           "mtk-cam raw-1 partial-meta-1",
           "mtk-cam raw-1 partial-meta-2",
           "mtk-cam raw-1 main-stream",
           "mtk-cam raw-1 yuvo",
           "mtk-cam raw-1 rzh1n2to-1",
           "mtk-cam raw-1 rzh1n2to-2",
           "mtk-cam raw-1 drzs4no-1",
           "seninf-0",
           "sensor1"},
          {MEDIA_CONTROLLER_P1_OUT3,
           "mtk-cam",
           "mtk-cam raw-0",
           "mtk-cam raw-0 meta-input",
           "mtk-cam raw-0 partial-meta-0",
           "mtk-cam raw-0 partial-meta-1",
           "mtk-cam raw-0 partial-meta-2",
           "mtk-cam raw-0 main-stream",
           "mtk-cam raw-0 yuvo",
           "mtk-cam raw-0 rzh1n2to-1",
           "mtk-cam raw-0 rzh1n2to-2",
           "mtk-cam raw-0 drzs4no-1",
           "seninf-2",
           "sensor0",
           "mtk-cam raw-1",
           "mtk-cam raw-1 meta-input",
           "mtk-cam raw-1 partial-meta-0",
           "mtk-cam raw-1 partial-meta-1",
           "mtk-cam raw-1 partial-meta-2",
           "mtk-cam raw-1 main-stream",
           "mtk-cam raw-1 yuvo",
           "mtk-cam raw-1 rzh1n2to-1",
           "mtk-cam raw-1 rzh1n2to-2",
           "mtk-cam raw-1 drzs4no-1",
           "seninf-0",
           "sensor1"},
      };

  MediaCtrl_P1Topology* P1Topology = MediaCtrl_P1Topology_MT6771;
  MediaCtrl_P1Topology* SubP1Topology;

  int Mdevcase = mdevTag & MEDIA_CONTROLLER_TAG;
  switch (Mdevcase) {
    case MEDIA_CONTROLLER_P1_TAG:
      for (i = 0; i < P1tagNum; i++) {
        if (mdevTag == P1Topology[i].tag) {
          SubP1Topology = &P1Topology[i];
        }
      }
      addVideoNodes(SubP1Topology->sensor_name, mediaCtlConfig);
      addVideoNodes(SubP1Topology->sec_sensor_name, mediaCtlConfig);
      addVideoNodes(SubP1Topology->seninf_name, mediaCtlConfig);
      addVideoNodes(SubP1Topology->sec_seninf_name, mediaCtlConfig);
      addVideoNodes(SubP1Topology->hub_name, mediaCtlConfig);
      addVideoNodes(SubP1Topology->sec_hub_name, mediaCtlConfig);
      addLinkParams(SubP1Topology->sensor_name, 0, SubP1Topology->seninf_name,
                    0, 1, MEDIA_LNK_FL_ENABLED, mediaCtlConfig);
      addLinkParams(SubP1Topology->sec_sensor_name, 0,
                    SubP1Topology->sec_seninf_name, 0, 1, MEDIA_LNK_FL_ENABLED,
                    mediaCtlConfig);
      addLinkParams(SubP1Topology->seninf_name, 1, SubP1Topology->hub_name, 0,
                    1, MEDIA_LNK_FL_ENABLED, mediaCtlConfig);
      addLinkParams(SubP1Topology->sec_seninf_name, 1,
                    SubP1Topology->sec_hub_name, 0, 1, MEDIA_LNK_FL_ENABLED,
                    mediaCtlConfig);
      if (enFlags & META_IN_EN) {
        addVideoNodes(SubP1Topology->tuning_source_name, mediaCtlConfig);
        addLinkParams(SubP1Topology->tuning_source_name, 0,
                      SubP1Topology->hub_name, HUB_META_IN_PAD, 1,
                      MEDIA_LNK_FL_ENABLED, mediaCtlConfig);
        addVideoNodes(SubP1Topology->sec_tuning_source_name, mediaCtlConfig);
        addLinkParams(SubP1Topology->sec_tuning_source_name, 0,
                      SubP1Topology->sec_hub_name, HUB_META_IN_PAD, 1,
                      MEDIA_LNK_FL_ENABLED, mediaCtlConfig);
      }
      if (enFlags & META_OUT_0_EN) {
        addVideoNodes(SubP1Topology->tuning_sink1_name, mediaCtlConfig);
        addLinkParams(SubP1Topology->hub_name, HUB_META_OUT0_PAD,
                      SubP1Topology->tuning_sink1_name, 0, 1,
                      MEDIA_LNK_FL_ENABLED, mediaCtlConfig);
        addVideoNodes(SubP1Topology->sec_tuning_sink1_name, mediaCtlConfig);
        addLinkParams(SubP1Topology->sec_hub_name, HUB_META_OUT0_PAD,
                      SubP1Topology->sec_tuning_sink1_name, 0, 1,
                      MEDIA_LNK_FL_ENABLED, mediaCtlConfig);
      }
      if (enFlags & META_OUT_1_EN) {
        addVideoNodes(SubP1Topology->tuning_sink2_name, mediaCtlConfig);
        addLinkParams(SubP1Topology->hub_name, HUB_META_OUT1_PAD,
                      SubP1Topology->tuning_sink2_name, 0, 1,
                      MEDIA_LNK_FL_ENABLED, mediaCtlConfig);
        addVideoNodes(SubP1Topology->sec_tuning_sink2_name, mediaCtlConfig);
        addLinkParams(SubP1Topology->sec_hub_name, HUB_META_OUT1_PAD,
                      SubP1Topology->sec_tuning_sink2_name, 0, 1,
                      MEDIA_LNK_FL_ENABLED, mediaCtlConfig);
      }
      if (enFlags & META_OUT_2_EN) {
        addVideoNodes(SubP1Topology->tuning_sink3_name, mediaCtlConfig);
        addLinkParams(SubP1Topology->hub_name, HUB_META_OUT2_PAD,
                      SubP1Topology->tuning_sink3_name, 0, 1,
                      MEDIA_LNK_FL_ENABLED, mediaCtlConfig);
        addVideoNodes(SubP1Topology->sec_tuning_sink3_name, mediaCtlConfig);
        addLinkParams(SubP1Topology->sec_hub_name, HUB_META_OUT2_PAD,
                      SubP1Topology->sec_tuning_sink3_name, 0, 1,
                      MEDIA_LNK_FL_ENABLED, mediaCtlConfig);
      }
      if (enFlags & YUVO1_EN) {
        addVideoNodes(SubP1Topology->yuvo1_sink_name, mediaCtlConfig);
        addLinkParams(SubP1Topology->hub_name, HUB_YUVO1_PAD,
                      SubP1Topology->yuvo1_sink_name, 0, 1,
                      MEDIA_LNK_FL_ENABLED, mediaCtlConfig);
        addVideoNodes(SubP1Topology->sec_yuvo1_sink_name, mediaCtlConfig);
        addLinkParams(SubP1Topology->sec_hub_name, HUB_YUVO1_PAD,
                      SubP1Topology->sec_yuvo1_sink_name, 0, 1,
                      MEDIA_LNK_FL_ENABLED, mediaCtlConfig);
      }
      if (enFlags & YUVO2_EN) {
        addVideoNodes(SubP1Topology->yuvo2_sink_name, mediaCtlConfig);
        addLinkParams(SubP1Topology->hub_name, HUB_YUVO2_PAD,
                      SubP1Topology->yuvo2_sink_name, 0, 1,
                      MEDIA_LNK_FL_ENABLED, mediaCtlConfig);
        addVideoNodes(SubP1Topology->sec_yuvo2_sink_name, mediaCtlConfig);
        addLinkParams(SubP1Topology->sec_hub_name, HUB_YUVO2_PAD,
                      SubP1Topology->sec_yuvo2_sink_name, 0, 1,
                      MEDIA_LNK_FL_ENABLED, mediaCtlConfig);
      }
      if (enFlags & YUVO3_EN) {
        addVideoNodes(SubP1Topology->yuvo3_sink_name, mediaCtlConfig);
        addLinkParams(SubP1Topology->hub_name, HUB_YUVO3_PAD,
                      SubP1Topology->yuvo3_sink_name, 0, 1,
                      MEDIA_LNK_FL_ENABLED, mediaCtlConfig);
        addVideoNodes(SubP1Topology->sec_yuvo3_sink_name, mediaCtlConfig);
        addLinkParams(SubP1Topology->sec_hub_name, HUB_YUVO3_PAD,
                      SubP1Topology->sec_yuvo3_sink_name, 0, 1,
                      MEDIA_LNK_FL_ENABLED, mediaCtlConfig);
      }
      if (enFlags & YUVO4_EN) {
        addVideoNodes(SubP1Topology->yuvo4_sink_name, mediaCtlConfig);
        addLinkParams(SubP1Topology->hub_name, HUB_YUVO4_PAD,
                      SubP1Topology->yuvo4_sink_name, 0, 1,
                      MEDIA_LNK_FL_ENABLED, mediaCtlConfig);
        addVideoNodes(SubP1Topology->sec_yuvo4_sink_name, mediaCtlConfig);
        addLinkParams(SubP1Topology->sec_hub_name, HUB_YUVO4_PAD,
                      SubP1Topology->sec_yuvo4_sink_name, 0, 1,
                      MEDIA_LNK_FL_ENABLED, mediaCtlConfig);
      }
      if (enFlags & YUVO5_EN) {
        addVideoNodes(SubP1Topology->yuvo5_sink_name, mediaCtlConfig);
        addLinkParams(SubP1Topology->hub_name, HUB_YUVO5_PAD,
                      SubP1Topology->yuvo5_sink_name, 0, 1,
                      MEDIA_LNK_FL_ENABLED, mediaCtlConfig);
        addVideoNodes(SubP1Topology->sec_yuvo5_sink_name, mediaCtlConfig);
        addLinkParams(SubP1Topology->sec_hub_name, HUB_YUVO5_PAD,
                      SubP1Topology->sec_yuvo5_sink_name, 0, 1,
                      MEDIA_LNK_FL_ENABLED, mediaCtlConfig);
      }
      if (enFlags & DRZS4NO1_EN) {
        addVideoNodes(SubP1Topology->drzs4no1_sink_name, mediaCtlConfig);
        addLinkParams(SubP1Topology->hub_name, HUB_DRZS4NO1_PAD,
                      SubP1Topology->drzs4no1_sink_name, 0, 1,
                      MEDIA_LNK_FL_ENABLED, mediaCtlConfig);
        addVideoNodes(SubP1Topology->sec_drzs4no1_sink_name, mediaCtlConfig);
        addLinkParams(SubP1Topology->sec_hub_name, HUB_DRZS4NO1_PAD,
                      SubP1Topology->sec_drzs4no1_sink_name, 0, 1,
                      MEDIA_LNK_FL_ENABLED, mediaCtlConfig);
      }
      if (enFlags & DRZS4NO2_EN) {
        addVideoNodes(SubP1Topology->drzs4no2_sink_name, mediaCtlConfig);
        addLinkParams(SubP1Topology->hub_name, HUB_DRZS4NO2_PAD,
                      SubP1Topology->drzs4no2_sink_name, 0, 1,
                      MEDIA_LNK_FL_ENABLED, mediaCtlConfig);
        addVideoNodes(SubP1Topology->sec_drzs4no2_sink_name, mediaCtlConfig);
        addLinkParams(SubP1Topology->sec_hub_name, HUB_DRZS4NO2_PAD,
                      SubP1Topology->sec_drzs4no2_sink_name, 0, 1,
                      MEDIA_LNK_FL_ENABLED, mediaCtlConfig);
      }
      if (enFlags & DRZS4NO3_EN) {
        addVideoNodes(SubP1Topology->drzs4no3_sink_name, mediaCtlConfig);
        addLinkParams(SubP1Topology->hub_name, HUB_DRZS4NO3_PAD,
                      SubP1Topology->drzs4no3_sink_name, 0, 1,
                      MEDIA_LNK_FL_ENABLED, mediaCtlConfig);
        addVideoNodes(SubP1Topology->sec_drzs4no3_sink_name, mediaCtlConfig);
        addLinkParams(SubP1Topology->sec_hub_name, HUB_DRZS4NO3_PAD,
                      SubP1Topology->sec_drzs4no3_sink_name, 0, 1,
                      MEDIA_LNK_FL_ENABLED, mediaCtlConfig);
      }
      if (enFlags & RZH1N2TO1_EN) {
        addVideoNodes(SubP1Topology->rzh1n2to1_sink_name, mediaCtlConfig);
        addLinkParams(SubP1Topology->hub_name, HUB_RZH1N2TO1_PAD,
                      SubP1Topology->rzh1n2to1_sink_name, 0, 1,
                      MEDIA_LNK_FL_ENABLED, mediaCtlConfig);
        addVideoNodes(SubP1Topology->sec_rzh1n2to1_sink_name, mediaCtlConfig);
        addLinkParams(SubP1Topology->sec_hub_name, HUB_RZH1N2TO1_PAD,
                      SubP1Topology->sec_rzh1n2to1_sink_name, 0, 1,
                      MEDIA_LNK_FL_ENABLED, mediaCtlConfig);
      }
      if (enFlags & RZH1N2TO2_EN) {
        addVideoNodes(SubP1Topology->rzh1n2to2_sink_name, mediaCtlConfig);
        addLinkParams(SubP1Topology->hub_name, HUB_RZH1N2TO2_PAD,
                      SubP1Topology->rzh1n2to2_sink_name, 0, 1,
                      MEDIA_LNK_FL_ENABLED, mediaCtlConfig);
        addVideoNodes(SubP1Topology->sec_rzh1n2to2_sink_name, mediaCtlConfig);
        addLinkParams(SubP1Topology->sec_hub_name, HUB_RZH1N2TO2_PAD,
                      SubP1Topology->sec_rzh1n2to2_sink_name, 0, 1,
                      MEDIA_LNK_FL_ENABLED, mediaCtlConfig);
      }
      if (enFlags & RZH1N2TO3_EN) {
        addVideoNodes(SubP1Topology->rzh1n2to3_sink_name, mediaCtlConfig);
        addLinkParams(SubP1Topology->hub_name, HUB_RZH1N2TO3_PAD,
                      SubP1Topology->rzh1n2to3_sink_name, 0, 1,
                      MEDIA_LNK_FL_ENABLED, mediaCtlConfig);
        addVideoNodes(SubP1Topology->sec_rzh1n2to3_sink_name, mediaCtlConfig);
        addLinkParams(SubP1Topology->sec_hub_name, HUB_RZH1N2TO3_PAD,
                      SubP1Topology->sec_rzh1n2to3_sink_name, 0, 1,
                      MEDIA_LNK_FL_ENABLED, mediaCtlConfig);
      }
      if (enFlags & DRZB2NO1_EN) {
        addVideoNodes(SubP1Topology->drzb2no1_sink_name, mediaCtlConfig);
        addLinkParams(SubP1Topology->hub_name, HUB_DRZB2NO1_PAD,
                      SubP1Topology->drzb2no1_sink_name, 0, 1,
                      MEDIA_LNK_FL_ENABLED,
                      mediaCtlConfig);
        addVideoNodes(SubP1Topology->sec_drzb2no1_sink_name, mediaCtlConfig);
        addLinkParams(SubP1Topology->sec_hub_name, HUB_DRZB2NO1_PAD,
                      SubP1Topology->sec_drzb2no1_sink_name, 0, 1,
                      MEDIA_LNK_FL_ENABLED,
                      mediaCtlConfig);
        addVideoNodes(SubP1Topology->thd_drzb2no1_sink_name, mediaCtlConfig);
        addLinkParams(SubP1Topology->thd_hub_name, HUB_DRZB2NO1_PAD,
                      SubP1Topology->thd_drzb2no1_sink_name, 0, 1,
                      MEDIA_LNK_FL_ENABLED,
                      mediaCtlConfig);
      }
      if (enFlags & IPUO_EN) {
        addVideoNodes(SubP1Topology->ipuo_sink_name, mediaCtlConfig);
        addLinkParams(SubP1Topology->hub_name, HUB_IPUO_PAD,
                      SubP1Topology->ipuo_sink_name, 0, 1,
                      MEDIA_LNK_FL_ENABLED,
                      mediaCtlConfig);
        addVideoNodes(SubP1Topology->sec_ipuo_sink_name, mediaCtlConfig);
        addLinkParams(SubP1Topology->sec_hub_name, HUB_IPUO_PAD,
                      SubP1Topology->sec_ipuo_sink_name, 0, 1,
                      MEDIA_LNK_FL_ENABLED,
                      mediaCtlConfig);
        addVideoNodes(SubP1Topology->thd_ipuo_sink_name, mediaCtlConfig);
        addLinkParams(SubP1Topology->thd_hub_name, HUB_IPUO_PAD,
                      SubP1Topology->thd_ipuo_sink_name, 0, 1,
                      MEDIA_LNK_FL_ENABLED,
                      mediaCtlConfig);
      }

      addVideoNodes(SubP1Topology->imgo_sink_name, mediaCtlConfig);
      addLinkParams(SubP1Topology->hub_name, HUB_IMGO_PAD,
                    SubP1Topology->imgo_sink_name, 0, 1, MEDIA_LNK_FL_ENABLED,
                    mediaCtlConfig);
      addVideoNodes(SubP1Topology->sec_imgo_sink_name, mediaCtlConfig);
      addLinkParams(SubP1Topology->sec_hub_name, HUB_IMGO_PAD,
                    SubP1Topology->sec_imgo_sink_name, 0, 1,
                    MEDIA_LNK_FL_ENABLED, mediaCtlConfig);
      break;

    default:
      break;
  }
}

void MediaCtrlConfig::dumpCamsysTopology(const CamsysTopology& topology) {
#define PRINT_VIEW(NAME, VIEW) \
    LOGD("%s(%*s)", NAME, (int)VIEW.length(), VIEW.data())

  PRINT_VIEW("sensor", topology.sensor);
  PRINT_VIEW("seninf", topology.seninf);

  if (topology.engine == MediaEngine::RAW) {
    const auto &topology__(topology.rawTopology);
    PRINT_VIEW("engine", topology__.engine);
    PRINT_VIEW("rawi_source_2", topology__.rawi_source_2);
    PRINT_VIEW("main_stream", topology__.main_stream);
    PRINT_VIEW("tuning_source", topology__.tuning_source);
    PRINT_VIEW("tuning_sink_0", topology__.tuning_sink_0);
    PRINT_VIEW("tuning_sink_1", topology__.tuning_sink_1);
    PRINT_VIEW("tuning_sink_2", topology__.tuning_sink_2);
    PRINT_VIEW("yuvo_sink_1", topology__.yuvo_sink_1);
    PRINT_VIEW("yuvo_sink_2", topology__.yuvo_sink_2);
    PRINT_VIEW("yuvo_sink_3", topology__.yuvo_sink_3);
    PRINT_VIEW("yuvo_sink_4", topology__.yuvo_sink_4);
    PRINT_VIEW("yuvo_sink_5", topology__.yuvo_sink_5);
    PRINT_VIEW("drzs4no_sink_1", topology__.drzs4no_sink_1);
    PRINT_VIEW("drzs4no_sink_2", topology__.drzs4no_sink_2);
    PRINT_VIEW("drzs4no_sink_3", topology__.drzs4no_sink_3);
    PRINT_VIEW("rzh1n2to_sink_1", topology__.rzh1n2to_sink_1);
    PRINT_VIEW("rzh1n2to_sink_2", topology__.rzh1n2to_sink_2);
    PRINT_VIEW("rzh1n2to_sink_3", topology__.rzh1n2to_sink_3);
  }

  if (topology.engine == MediaEngine::CAMSV) {
    const auto &topology__(topology.camsvTopology);
    PRINT_VIEW("engine", topology__.engine);
    PRINT_VIEW("main_stream", topology__.main_stream);
  }

  if (topology.engine == MediaEngine::MRAW) {
    const auto &topology__(topology.mrawTopology);
    PRINT_VIEW("engine", topology__.engine);
    PRINT_VIEW("mraw_tuning_source", topology__.mraw_tuning_source);
    PRINT_VIEW("mraw_tuning_sink_0", topology__.mraw_tuning_sink_0);
  }

#undef PRINT_VIEW
}
