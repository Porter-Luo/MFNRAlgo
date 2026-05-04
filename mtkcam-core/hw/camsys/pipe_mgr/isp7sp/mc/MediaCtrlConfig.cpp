/*
 * Copyright (C) 2022 MediaTek Inc.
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

#include <mc/MediaCtrlConfig.h>
#include <mc/MtkMediaController.h>
#include <mc/MtkMediaCtrlDef.h>

#include <dirent.h>
#include <sys/stat.h>
#include <sys/types.h>

#include <internal/mtkcam-core/hw/camsys/pipe_mgr/utils/Log.h>

#include <memory>
#include <string>
#include <utility>
#include <vector>

CAM_ULOG_DECLARE_MODULE_ID(MOD_PIPEMGR_MC_BASIC)

#define MIN(a, b) ((a) < (b) ? (a) : (b))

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
    if (UNLIKELY(closedir(dir) != 0))
      LOGE("closedir fail");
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

void MediaCtrlConfig::CreateMediaCtlEntities(int enFlags,
            MediaCtlConfig* mediaCtlConfig,
            const DeviceTopology& deviceTopology,
            const BasicName& basicName) {
  // sensor
  for (uint32_t sensorId : deviceTopology.sensorIds) {
    std::string sensorName = basicName.sensor + std::to_string(sensorId);
    addVideoNodes(sensorName, mediaCtlConfig);
    DLOGD("Get sensor %s", sensorName.c_str());
  }

  // seninf
  for (uint32_t seninfId : deviceTopology.seninfIds) {
    std::string seninfName =
      basicName.seninf + "-" + std::to_string(seninfId);
    addVideoNodes(seninfName, mediaCtlConfig);
    DLOGD("Get seninf %s", seninfName.c_str());
  }

  // engine, video node
  uint32_t numEngine;
  // raw engine
  numEngine = deviceTopology.rawEngines.size();
  for (uint32_t engineId = 0; engineId < numEngine; ++engineId) {
    /* engine */
    std::string engineName = basicName.mdev_name + " " + basicName.raw_prefix +
                             "-" + std::to_string(engineId);
    addVideoNodes(engineName, mediaCtlConfig);
    DLOGD("Get raw engine %s", engineName.c_str());

    /* video node */
    if (enFlags) {
      std::string videoNodeName;
      std::unordered_map<std::string, std::vector<uint32_t>>::const_iterator
        itor;

      // meta-input (single)
      videoNodeName = engineName + " " + basicName.tuning_source;
      if (deviceTopology.rawEngines[engineId].find(basicName.tuning_source) !=
          deviceTopology.rawEngines[engineId].end()) {
        addVideoNodes(videoNodeName, mediaCtlConfig);
        DLOGD("Get node %s", videoNodeName.c_str());
      }

      // rawi (multiple)
      videoNodeName = engineName + " " + basicName.rawi_suffix + "-";
      itor = deviceTopology.rawEngines[engineId].find(basicName.rawi_suffix);
      if (itor != deviceTopology.rawEngines[engineId].end()) {
        for (uint32_t nodeId : itor->second) {
          addVideoNodes(videoNodeName + std::to_string(nodeId), mediaCtlConfig);
          DLOGD("Get node %s",
            (videoNodeName + std::to_string(nodeId)).c_str());
        }
      }

      // main-stream (single)
      videoNodeName = engineName + " " + basicName.raw_sink;
      if (deviceTopology.rawEngines[engineId].find(basicName.raw_sink) !=
          deviceTopology.rawEngines[engineId].end()) {
        addVideoNodes(videoNodeName, mediaCtlConfig);
        DLOGD("Get node %s", videoNodeName.c_str());
      }

      // pure-raw (single)
      videoNodeName = engineName + " " + basicName.pure_raw_sink;
      if (deviceTopology.rawEngines[engineId].find(basicName.pure_raw_sink) !=
          deviceTopology.rawEngines[engineId].end()) {
        addVideoNodes(videoNodeName, mediaCtlConfig);
        DLOGD("Get node %s", videoNodeName.c_str());
      }

      // ipuo_sink (single)
      videoNodeName = engineName + " " + basicName.ipuo_sink;
      if (deviceTopology.rawEngines[engineId].find(basicName.ipuo_sink) !=
          deviceTopology.rawEngines[engineId].end()) {
        addVideoNodes(videoNodeName, mediaCtlConfig);
        DLOGD("Get node %s", videoNodeName.c_str());
      }

      // yuvo (multiple)
      videoNodeName = engineName + " " + basicName.yuvo_sink + "-";
      itor = deviceTopology.rawEngines[engineId].find(basicName.yuvo_sink);
      if (itor != deviceTopology.rawEngines[engineId].end()) {
        for (uint32_t nodeId : itor->second) {
          addVideoNodes(videoNodeName + std::to_string(nodeId), mediaCtlConfig);
          DLOGD("Get node %s",
            (videoNodeName + std::to_string(nodeId)).c_str());
        }
      }

      // drzs4no (multiple)
      videoNodeName = engineName + " " + basicName.drzs4no_sink + "-";
      itor = deviceTopology.rawEngines[engineId].find(basicName.drzs4no_sink);
      if (itor != deviceTopology.rawEngines[engineId].end()) {
        for (uint32_t nodeId : itor->second) {
          addVideoNodes(videoNodeName + std::to_string(nodeId), mediaCtlConfig);
          DLOGD("Get node %s",
            (videoNodeName + std::to_string(nodeId)).c_str());
        }
      }

      // drzb2no_sink (multiple)
      videoNodeName = engineName + " " + basicName.drzb2no_sink + "-";
      itor = deviceTopology.rawEngines[engineId].find(basicName.drzb2no_sink);
      if (itor != deviceTopology.rawEngines[engineId].end()) {
        for (uint32_t nodeId : itor->second) {
          addVideoNodes(videoNodeName + std::to_string(nodeId), mediaCtlConfig);
          DLOGD("Get node %s",
            (videoNodeName + std::to_string(nodeId)).c_str());
        }
      }

      // rzh1n2to (multiple)
      videoNodeName = engineName + " " + basicName.rzh1n2to_sink + "-";
      itor = deviceTopology.rawEngines[engineId].find(basicName.rzh1n2to_sink);
      if (itor != deviceTopology.rawEngines[engineId].end()) {
        for (uint32_t nodeId : itor->second) {
          addVideoNodes(videoNodeName + std::to_string(nodeId), mediaCtlConfig);
          DLOGD("Get node %s",
            (videoNodeName + std::to_string(nodeId)).c_str());
        }
      }

      // sv-imgo (multiple)
      videoNodeName = engineName + " " + basicName.sv_imgo_sink + "-";
      itor = deviceTopology.rawEngines[engineId].find(basicName.sv_imgo_sink);
      if (itor != deviceTopology.rawEngines[engineId].end()) {
        for (uint32_t nodeId : itor->second) {
          addVideoNodes(videoNodeName + std::to_string(nodeId), mediaCtlConfig);
          DLOGD("Get node %s",
            (videoNodeName + std::to_string(nodeId)).c_str());
        }
      }

      // partial-meta (multiple)
      videoNodeName = engineName + " " + basicName.mraw_tuning_sink + "-";
      itor =
        deviceTopology.rawEngines[engineId].find(basicName.mraw_tuning_sink);
      if (itor != deviceTopology.rawEngines[engineId].end()) {
        for (uint32_t nodeId : itor->second) {
          addVideoNodes(videoNodeName + std::to_string(nodeId), mediaCtlConfig);
          DLOGD("Get node %s",
            (videoNodeName + std::to_string(nodeId)).c_str());
        }
      }

      // ext-meta (multiple)
      videoNodeName = engineName + " " + basicName.ext_sink + "-";
      itor = deviceTopology.rawEngines[engineId].find(basicName.ext_sink);
      if (itor != deviceTopology.rawEngines[engineId].end()) {
        for (uint32_t nodeId : itor->second) {
          addVideoNodes(videoNodeName + std::to_string(nodeId), mediaCtlConfig);
          DLOGD("Get node %s",
           (videoNodeName + std::to_string(nodeId)).c_str());
        }
      }
    }
  }

  // camsv engine
  numEngine = deviceTopology.camsvEngines.size();
  for (uint32_t engineId = 0; engineId < numEngine; ++engineId) {
    std::string videoNodeName;
    /* engine */
    std::string engineName = basicName.mdev_name + " " +
                             basicName.camsv_prefix +
                             "-" + std::to_string(engineId);
    addVideoNodes(engineName, mediaCtlConfig);
    DLOGD("Get engine %s", engineName.c_str());

    /* video node */
    // main-stream (single)
    videoNodeName = engineName + " " + basicName.camsv_sink;
    if (deviceTopology.camsvEngines[engineId].find(basicName.camsv_sink) !=
        deviceTopology.camsvEngines[engineId].end()) {
      addVideoNodes(videoNodeName, mediaCtlConfig);
      DLOGD("Get node %s", videoNodeName.c_str());
    }

    // ext-stream (single)
    videoNodeName = engineName + " " + basicName.ext_camsv_sink;
    if (deviceTopology.camsvEngines[engineId].find(basicName.ext_camsv_sink) !=
        deviceTopology.camsvEngines[engineId].end()) {
      addVideoNodes(videoNodeName, mediaCtlConfig);
      DLOGD("Get node %s", videoNodeName.c_str());
    }
  }

  // mraw engine
  numEngine = deviceTopology.mrawEngines.size();
  for (uint32_t engineId = 0; engineId < numEngine; ++engineId) {
    /* engine */
    std::string engineName = basicName.mdev_name + " " + basicName.mraw_prefix +
                             "-" + std::to_string(engineId);
    addVideoNodes(engineName, mediaCtlConfig);
    DLOGD("Get engine %s", engineName.c_str());

    /* video node */
    std::string videoNodeName;
    std::unordered_map<std::string, std::vector<uint32_t>>::const_iterator itor;

    // meta-input (single)
    videoNodeName = engineName + " " + basicName.mraw_tuning_source;
    if (deviceTopology.mrawEngines[engineId].find(basicName.mraw_tuning_source)
        != deviceTopology.mrawEngines[engineId].end()) {
      addVideoNodes(videoNodeName, mediaCtlConfig);
      DLOGD("Get node %s", videoNodeName.c_str());
    }

    // partial-meta (multiple)
    videoNodeName = engineName + " " + basicName.mraw_tuning_sink + "-";
    itor =
      deviceTopology.mrawEngines[engineId].find(basicName.mraw_tuning_sink);
    if (itor != deviceTopology.mrawEngines[engineId].end()) {
      for (uint32_t nodeId : itor->second) {
        addVideoNodes(videoNodeName + std::to_string(nodeId), mediaCtlConfig);
        DLOGD("Get node %s", (videoNodeName + std::to_string(nodeId)).c_str());
      }
    }
  }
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
  }

  // engine: camsv
  if (topology.engine == MediaEngine::CAMSV) {
    const auto& topology__(topology.camsvTopology);

    // add seninf, camsv engine and enable link: seninf -> camsv engine
    addNodeAndLink(topology.seninf, topology.channelId,
                   topology__.engine, 0, false);
  }

  // engine: mraw
  if (topology.engine == MediaEngine::MRAW) {
    const auto& topology__(topology.mrawTopology);

    // add seninf, mraw engine and enable link: seninf -> mraw engine
    addNodeAndLink(topology.seninf, topology.channelId,
                   topology__.engine, 0, false);
  }

  return { std::move(mediaCtlConfig.mLinkParams),
           std::move(mediaCtlConfig.mVideoNodes) };
}
