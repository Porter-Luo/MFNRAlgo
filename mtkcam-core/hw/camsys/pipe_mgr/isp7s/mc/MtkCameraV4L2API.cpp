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

#define LOG_TAG "MtkCam/MtkCameraV4L2API"

#include <mc/MtkCameraV4L2API.h>

#include <internal/mtkcam-core/hw/camsys/pipe_mgr/utils/Log.h>
#include <mtkcam-interfaces/utils/std/Trace.h>

#include <iostream>
#include <map>
#include <memory>
#include <string>
#include <utility>
#include <vector>
#include <algorithm>
#include <unordered_map>
#include <regex>
#include <sstream>

CAM_ULOG_DECLARE_MODULE_ID(MOD_PIPEMGR_MC_BASIC)

#define CLEAR(x) memset(&(x), 0, sizeof(x))

inline std::string FormatToString(int32_t format) {
  return std::string(reinterpret_cast<char*>(&format), 4);
}

#define QUERY_DRIVERSLINKFLAG 1
MtkCameraV4L2API::MtkCameraV4L2API()
  : mMdevCount(0),
    misAutoConfigPipeline(false),
    mEnFlags(0) {
}

int MtkCameraV4L2API::openMediaDevice(int& index, const string& modelname) {
  const string mediaDevicePath =
    MediaCtrlConfig::getMediaDevicePathByName(modelname);
  auto mediaController = std::make_shared<MtkMediaController>(
      modelname.c_str(), mediaDevicePath.c_str());

  int status = mediaController->init();
  if (status < 0) {
    LOGE("open media device %s fail", modelname.c_str());
    return status;
  }

  index = ++mMdevCount;
  mMediaControllers.insert(std::make_pair(index, std::move(mediaController)));

  LOGD("media device name %s, idx %d", modelname.c_str(), index);
  return 0;
}

int MtkCameraV4L2API::openMediaDevice(int& index,
                                      const string& modelname,
                                      int enFlags) {
  int status = openMediaDevice(index, modelname);
  if (status < 0)
    LOGE("open media device %s fail", modelname.c_str());

  mEnFlags = enFlags;
  return status;
}

int MtkCameraV4L2API::getMediaDeviceInfo(int index,
                                         struct media_device_info& info) {
  auto mediaController = getController(index);
  if (!mediaController)
    return -ENODEV;

  int status = mediaController->getMediaDevInfo(info);
  if (status < 0)
    LOGE("(mdev %d) get media device info fail", index);

  return status;
}

int MtkCameraV4L2API::getMediaTopology(int index,
                                       struct media_v2_topology& topology) {
  auto mediaController = getController(index);
  if (!mediaController)
    return -ENODEV;

  int status = mediaController->getMediaTopology(topology);
  if (status < 0)
    LOGE("(mdev %d) get media device topology fail", index);

  return status;
}

int MtkCameraV4L2API::enumEntities(int index,
                                   struct media_entity_desc& entityDesc) {
  auto mediaController = getController(index);
  if (!mediaController)
    return -ENODEV;

  int status = mediaController->enumEntity(entityDesc);
  if (status < 0)
    LOGE("(mdev %d) enumEntity fail", index);

  return status;
}

int MtkCameraV4L2API::enumLinks(int index,
                                struct media_links_enum& linksEnum) {
  auto mediaController = getController(index);
  if (!mediaController)
    return -ENODEV;

  int status = mediaController->enumLinks(linksEnum);
  if (status < 0)
    LOGE("(mdev %d) enumLinks fail", index);

  return status;
}

int MtkCameraV4L2API::setupLink(int index,
                                const string_view& src_name,
                                const string_view& sink_name,
                                const CamsysTopology& topology) {
  auto mediaCtlConfig = std::move(MediaCtrlConfig::CreateMediaCtlGraph(
    topology, mEnFlags));
  if (mediaCtlConfig.mLinkParams.empty()) {
    LOGE("create meida control configuration failed");
    return -ENODEV;
  }

  return setupLink(index, src_name, sink_name, std::move(mediaCtlConfig));
}

int  MtkCameraV4L2API::setupLink(int index,
                                 const string_view& src_name,
                                 const string_view& sink_name,
                                 MediaCtlConfig&& mediaCtlConfig) {
  int status = 0;

  auto mediaController = getController(index);
  if (!mediaController) {
    LOGE("cannot get controller by media device index(%d)", index);
    return -ENODEV;
  }

  for (auto&& linkParams :  mediaCtlConfig.mLinkParams) {
    // compare src and sink name
    if (linkParams.srcName.compare(src_name) != 0 ||
        linkParams.sinkName.compare(sink_name) != 0)
      continue;

    // get source and sink entities
    std::shared_ptr<MediaEntity> srcEntity, sinkEntity;
    status = mediaController->getMediaEntity(srcEntity, src_name);
    if (status < 0) {
      LOGE("getting MediaEntity \"%*s\" failed",
        (int)src_name.length(), src_name.data());
      return status;
    }

    status = mediaController->getMediaEntity(sinkEntity, sink_name);
    if (status < 0) {
      LOGE("getting MediaEntity \"%*s\" failed",
        (int)sink_name.length(), sink_name.data());
      return status;
    }

    // get source and sink pad descriptions
    struct media_link_desc linkDesc;
    CLEAR(linkDesc);
    srcEntity->getPadDesc(linkDesc.source, linkParams.srcPad);
    sinkEntity->getPadDesc(linkDesc.sink, linkParams.sinkPad);

    if (QUERY_DRIVERSLINKFLAG) {
      struct media_link_desc linkDesctemp;
      CLEAR(linkDesctemp);
      mediaController->getLinkDescbyPads(
        linkDesctemp, linkDesc.source, linkDesc.sink);
      if ((linkDesctemp.source.entity == linkDesc.source.entity) &&
          (linkDesctemp.source.index == linkDesc.source.index) &&
          (linkDesctemp.sink.entity == linkDesc.sink.entity) &&
          (linkDesctemp.sink.index == linkDesc.sink.index)) {
        // override MediaCtrlConfig flag setting
        //
        LOGD("src(%*s)/ID:%d -> sink(%*s)/ID:%d link found:flags(0x%x -> 0x%x)",
             (int)src_name.length(), src_name.data(), linkDesc.source.entity,
             (int)sink_name.length(), sink_name.data(), linkDesc.sink.entity,
             linkParams.flags, linkDesctemp.flags | linkParams.flags);
        linkParams.flags |= linkDesctemp.flags;
      }
    }

    if (linkParams.flags & MEDIA_LNK_FL_DYNAMIC) {
      linkDesc.flags |= MEDIA_LNK_FL_DYNAMIC;
    }

    if (linkParams.enable) {
      linkDesc.flags |= MEDIA_LNK_FL_ENABLED;
    } else {
      linkDesc.flags &= ~MEDIA_LNK_FL_ENABLED;
    }

    // setup link
    status = mediaController->setupLink(linkDesc);
    if (status == 0) {
      DLOGD("src(%*s) -> sink(%*s) setup link pass: flags(0x%08x)",
            (int)src_name.length(), src_name.data(),
            (int)sink_name.length(), sink_name.data(),
            linkDesc.flags);
    } else {
      LOGE("src(%*s) -> sink(%*s) setup link failed: flags(0x%08x)",
           (int)src_name.length(), src_name.data(),
           (int)sink_name.length(), sink_name.data(),
           linkDesc.flags);
      return status;
    }

    break;
  }

  return status;
}

// TODO(MTK): add argument for open sensor or not
int MtkCameraV4L2API::getMediaEntities(
    int index,
    std::unordered_map<std::string, std::shared_ptr<MediaEntity>> & mediaEntity,
    DeviceTopology& deviceTopology,
    const BasicName& basicName) {
  int status = 0;

  auto mediaController = getController(index);
  if (!mediaController)
    return -ENODEV;

  // A. Enum All Entities
  struct media_entity_desc entitydesc;
  std::vector<std::string> entityNames;
  entitydesc = {};
  entitydesc.id = 0;

  for (int i = 0;; i++) {
    status = mediaController->enumEntity(entitydesc);
    if (status < 0) {
      LOGV(" %d media entities found", i);
      if (status == -EINVAL) status = 0;
      break;
    }
    entityNames.push_back(entitydesc.name);
  }
  if (status < 0) {
    LOGE("failed at enumEntity: %s(%d)", strerror(-status), -status);
    return status;
  }

  vector<string>::iterator it;

  // sensor
  it = entityNames.begin();
  while (it != entityNames.end()) {
    const std::string entityName{*it};
    if (entityName.compare(0, 6, "sensor") == 0) {
      uint32_t sensorId = std::stoi(entityName.substr(6));
      it = entityNames.erase(it);
      deviceTopology.sensorIds.push_back(sensorId);
      DLOGD("Get sensorID: %d", sensorId);
    } else {
      ++it;
    }
  }
  std::sort(deviceTopology.sensorIds.begin(), deviceTopology.sensorIds.end());

  // sensor interface
  it = entityNames.begin();
  while (it != entityNames.end()) {
    const std::string entityName{*it};
    if (entityName.compare(0, 6, "seninf") == 0) {
      uint32_t seninfId = std::stoi(entityName.substr(7));
      it = entityNames.erase(it);
      deviceTopology.seninfIds.push_back(seninfId);
      DLOGD("Get sensor interface ID: %d", seninfId);
    } else {
      ++it;
    }
  }
  std::sort(deviceTopology.seninfIds.begin(), deviceTopology.seninfIds.end());

  // engine
  it = entityNames.begin();
  while (it != entityNames.end()) {
    const std::string entityName{*it};
    std::smatch matchResult;

    const std::regex kEnginePattern(
      "^" + basicName.mdev_name + " (" + basicName.raw_prefix + ")-([0-9]+)$" +
      "|" +
      "^" + basicName.mdev_name + " (" + basicName.camsv_prefix + ")-([0-9]+)$"+
      "|" +
      "^" + basicName.mdev_name + " (" + basicName.mraw_prefix + ")-([0-9]+)$");

    if (std::regex_search(entityName, matchResult, kEnginePattern)) {
      auto engineId = !matchResult.str(2).empty()
                          ? matchResult.str(2)
                          : !matchResult.str(4).empty() ? matchResult.str(4)
                                                        : matchResult.str(6);
      auto engineName = matchResult.str(0);
      auto enginePrefix = !matchResult.str(1).empty()
                              ? matchResult.str(1)
                              : !matchResult.str(3).empty()
                                    ? matchResult.str(3)
                                    : matchResult.str(5);
      it = entityNames.erase(it);
      if (enginePrefix == "raw")
        deviceTopology.rawEngines.push_back(
          std::unordered_map<std::string, std::vector<uint32_t>>());
      else if (enginePrefix == "camsv")
        deviceTopology.camsvEngines.push_back(
          std::unordered_map<std::string, std::vector<uint32_t>>());
      else
        deviceTopology.mrawEngines.push_back(
          std::unordered_map<std::string, std::vector<uint32_t>>());

      DLOGD("[%s] found engine media entity(%s) enginePrefix(%s)",
            engineId.c_str(), engineName.c_str(), enginePrefix.c_str());
    } else {
      ++it;
    }
  }

  DLOGD("numRaw(%d), numCamsv(%d), numMRaw(%d)",
        static_cast<int>(deviceTopology.rawEngines.size()),
        static_cast<int>(deviceTopology.camsvEngines.size()),
        static_cast<int>(deviceTopology.mrawEngines.size()));

  // video node
  it = entityNames.begin();
  while (it != entityNames.end()) {
    const std::string entityName{*it};
    std::smatch matchResult;

    const std::regex kStreamPattern(
      "^" + basicName.mdev_name + " (" + basicName.raw_prefix +
      ")-([0-9]+)(\\ )([a-z0-9-]+)-([0-9]+)$" + "|" +
      "^" + basicName.mdev_name + " (" + basicName.raw_prefix +
      ")-([0-9]+)(\\ )([a-z-]+)$" + "|" +
      "^" + basicName.mdev_name + " (" + basicName.camsv_prefix +
      ")-([0-9]+)(\\ )([a-z-]+)$" + "|" +
      "^" + basicName.mdev_name + " (" + basicName.mraw_prefix +
      ")-([0-9]+)(\\ )([a-z0-9-]+)-([0-9]+)$" + "|" +
      "^" + basicName.mdev_name + " (" + basicName.mraw_prefix +
      ")-([0-9]+)(\\ )([a-z-]+)$");

    if (std::regex_search(entityName, matchResult, kStreamPattern)) {
      uint32_t engineId = !matchResult.str(2).empty()
                            ? std::stoi(matchResult.str(2))
                            : !matchResult.str(7).empty()
                              ? std::stoi(matchResult.str(7))
                              : !matchResult.str(11).empty()
                                  ? std::stoi(matchResult.str(11))
                                  : !matchResult.str(15).empty()
                                    ? std::stoi(matchResult.str(15))
                                    : std::stoi(matchResult.str(20));
      auto engineName =
          !matchResult.str(1).empty()
              ? matchResult.str(1)
              : !matchResult.str(6).empty()
                    ? matchResult.str(6)
                    : !matchResult.str(10).empty()
                          ? matchResult.str(10)
                          : !matchResult.str(14).empty()
                                ? matchResult.str(14)
                                : matchResult.str(19);
      auto streamPrefix = !matchResult.str(4).empty()
                              ? matchResult.str(4)
                              : !matchResult.str(9).empty()
                                    ? matchResult.str(9)
                                    : !matchResult.str(13).empty()
                                          ? matchResult.str(13)
                                          : !matchResult.str(17).empty()
                                                ? matchResult.str(17)
                                                : matchResult.str(22);
      auto streamName =
          !matchResult.str(4).empty()
              ? (streamPrefix + matchResult.str(5))
              : !matchResult.str(9).empty()
                    ? matchResult.str(9)
                    : !matchResult.str(13).empty()
                          ? matchResult.str(13)
                          : !matchResult.str(17).empty()
                                ? (streamPrefix + matchResult.str(18))
                                : matchResult.str(22);

      int32_t nodeId =
          !matchResult.str(4).empty()
              ? std::stoi(matchResult.str(5))
              : !matchResult.str(17).empty()
              ? std::stoi(matchResult.str(18))
              : -1;

      it = entityNames.erase(it);
      if (engineName == "raw")
        deviceTopology.rawEngines[engineId][streamPrefix].push_back(nodeId);
      else if (engineName == "camsv")
        deviceTopology.camsvEngines[engineId][streamPrefix].push_back(nodeId);
      else
        deviceTopology.mrawEngines[engineId][streamPrefix].push_back(nodeId);

      DLOGD("[%d] found stream media entity(%s) engine(%s) "
            "streamPrefix(%s) nodeId(%d)",
           engineId, streamName.c_str(), engineName.c_str(),
           streamPrefix.c_str(), nodeId);
    } else {
      ++it;
    }
  }

  // currently only rawi-2 is enabled
  // TODO(Nick):
  //   1. define the number of avalible rawi somewhere
  for (int rawId = 0; rawId < deviceTopology.rawEngines.size(); rawId++)
    deviceTopology.rawEngines[rawId][basicName.rawi_suffix] = {2};

  if (!enablePDE) {
    LOGW("remove drzs4no-1 due to PDE is not enable");
    // keep only drzs4no-3 for all raw engine
    for (int rawId = 0; rawId < deviceTopology.rawEngines.size(); rawId++)
      deviceTopology.rawEngines[rawId][basicName.drzs4no_sink] = {3};
  }

  // B. Enum All Entities Pad/links
  status = mediaController->enumAllLinks();
  if (status < 0) return status;

  // C. Create mediaCtlConfig
  MediaCtlConfig mediaCtlConfig;
  MediaCtrlConfig::CreateMediaCtlEntities(mEnFlags, &mediaCtlConfig,
                                          deviceTopology, basicName);

  // D. Open all video node
  vector<std::shared_ptr<V4L2Device>> mConfiguredNodes;
  std::shared_ptr<MediaEntity> entity = NULL;
  std::shared_ptr<V4L2Device> videoNode = NULL;
  for (unsigned int i = 0; i < mediaCtlConfig.mVideoNodes.size(); i++) {
    MediaCtlElement* element = &mediaCtlConfig.mVideoNodes[i];
    // TODO(MTK): open sensor by argument
    status = openVideoNode(mediaController, element->name.c_str(), entity,
                           videoNode);
    if (status < 0) {
      LOGE("Cannot open video node: %s", strerror(-status));
      continue;
    }
    mediaEntity[std::string(entity->getName())] = entity;
    mConfiguredNodes.push_back(videoNode);
  }
  mMdevAutoConfiguredNodes.insert(std::make_pair(mMdevCount, mConfiguredNodes));
  misAutoConfigPipeline = true;
  return status;
}

int MtkCameraV4L2API::disableLink(int index,
                                  const string_view& src_name,
                                  const string_view& sink_name,
                                  const CamsysTopology& topology) {
  auto mediaCtlConfig = std::move(MediaCtrlConfig::CreateMediaCtlGraph(
    topology, mEnFlags));
  if (mediaCtlConfig.mLinkParams.empty()) {
    LOGE("create meida control configuration failed");
    return -ENODEV;
  }
  return disableLink(index, src_name, sink_name, std::move(mediaCtlConfig));
}

int  MtkCameraV4L2API::disableLink(int index,
                                 const string_view& src_name,
                                 const string_view& sink_name,
                                 MediaCtlConfig&& mediaCtlConfig) {
  int status = 0;

  auto mediaController = getController(index);
  if (!mediaController) {
    LOGE("cannot get controller by media device index(%d)", index);
    return -ENODEV;
  }

  for (auto&& linkParams :  mediaCtlConfig.mLinkParams) {
    // compare src and sink name
    if (linkParams.srcName.compare(src_name) != 0 ||
        linkParams.sinkName.compare(sink_name) != 0)
      continue;

    // get source and sink entities
    std::shared_ptr<MediaEntity> srcEntity, sinkEntity;
    status = mediaController->getMediaEntity(srcEntity, src_name);
    if (status < 0) {
      LOGE("getting MediaEntity \"%*s\" failed",
        (int)src_name.length(), src_name.data());
      return status;
    }

    status = mediaController->getMediaEntity(sinkEntity, sink_name);
    if (status < 0) {
      LOGE("getting MediaEntity \"%*s\" failed",
        (int)sink_name.length(), sink_name.data());
      return status;
    }

    // get source and sink pad descriptions
    struct media_link_desc linkDesc;
    CLEAR(linkDesc);
    srcEntity->getPadDesc(linkDesc.source, linkParams.srcPad);
    sinkEntity->getPadDesc(linkDesc.sink, linkParams.sinkPad);

    if (QUERY_DRIVERSLINKFLAG) {
      struct media_link_desc linkDesctemp;
      CLEAR(linkDesctemp);
      mediaController->getLinkDescbyPads(
        linkDesctemp, linkDesc.source, linkDesc.sink);
      if ((linkDesctemp.source.entity == linkDesc.source.entity) &&
          (linkDesctemp.source.index == linkDesc.source.index) &&
          (linkDesctemp.sink.entity == linkDesc.sink.entity) &&
          (linkDesctemp.sink.index == linkDesc.sink.index)) {
        // override MediaCtrlConfig flag setting
        //
        DLOGD("src(%*s) -> sink(%*s) link found: flags(0x%08x -> 0x%08x)",
              (int)src_name.length(), src_name.data(),
              (int)sink_name.length(), sink_name.data(),
              linkParams.flags, linkDesctemp.flags | linkParams.flags);
        linkParams.flags |= linkDesctemp.flags;
      }
    }

    if (linkParams.flags & MEDIA_LNK_FL_DYNAMIC) {
      linkDesc.flags |= MEDIA_LNK_FL_DYNAMIC;
    }

    // setup link
    status = mediaController->disableLink(linkDesc);
    if (status == 0) {
      LOGD("src(%*s) -> sink(%*s) disable link pass: flags(0x%08x)",
           (int)src_name.length(), src_name.data(),
           (int)sink_name.length(), sink_name.data(),
           linkDesc.flags);
    } else {
      LOGE("src(%*s) -> sink(%*s) disable link failed: flags(0x%08x)",
           (int)src_name.length(), src_name.data(),
           (int)sink_name.length(), sink_name.data(),
           linkDesc.flags);
      return status;
    }

    break;
  }

  return status;
}

int MtkCameraV4L2API::enableLink(const int index,
                                 const char* src_name,
                                 const char* sink_name) {
  const string_view src_name__(src_name), sink_name__(sink_name);
  return enableLink(index, src_name__, sink_name__);
}

int MtkCameraV4L2API::enableLink(const int index,
                                 const string_view& src_name,
                                 const string_view& sink_name) {
  int status = 0;

  auto mediaController = getController(index);
  if (!mediaController)
    return -ENODEV;

  struct media_link_desc linkDesc;
  CLEAR(linkDesc);
  status = mediaController->getLinkDescbyEntityName(linkDesc,
                                                    src_name, sink_name);
  status = mediaController->enableLink(linkDesc);
  return status;
}

int MtkCameraV4L2API::enableAllLinks(const int index) {
  auto mediaController = getController(index);
  if (!mediaController)
    return -ENODEV;
  return mediaController->enableAllLinks();
}

int MtkCameraV4L2API::resetAllLinks(const int index) {
  LOGD("[%d]", index);

  auto mediaController = getController(index);
  if (!mediaController)
    return -ENODEV;

  int status = mediaController->resetAllLinks();
  if (status < 0) {
    LOGE("resetAllLinks failed");
    return status;
  }

  return status;
}

int MtkCameraV4L2API::closeMediaDevice(const int index) {
  auto mediaController = getController(index);
  if (!mediaController)
    return -ENODEV;

  int status = mediaController->close();
  if (status < 0) {
    LOGE("close failed");
    return status;
  }

  return status;
}

int MtkCameraV4L2API::openVideoNode(
    std::shared_ptr<MtkMediaController> mediaController,
    const char* entityName,
    std::shared_ptr<MediaEntity>& entity,
    std::shared_ptr<V4L2Device>& videoNode) {
  int status = 0;

  if (mediaController != NULL && entityName != NULL) {
    status = mediaController->getMediaEntity(entity, entityName);
    if (status < 0) {
      LOGE("Getting MediaEntity \"%s\" failed", entityName);
      return status;
    }

    status = entity->getDevice((std::shared_ptr<V4L2Device>&)videoNode);
    if (status < 0) {
      LOGE("Error opening device \"%s\"", entityName);
      return status;
    }

    EntityNameMap entityNameMap;
    entityNameMap.entityName = entityName;
    entityNameMap.devName = videoNode->Name();
    mEntityNamemapDevName.push_back(entityNameMap);
  }
  return status;
}

int MtkCameraV4L2API::allocateRequest(int index, int& requestFd) {
  auto mediaController = getController(index);
  if (!mediaController)
    return -ENODEV;

  int status = mediaController->allocateRequest(requestFd);
  if (status < 0 || requestFd < 0) {
    LOGE("allocateRequest failed");
    return status;
  }

  return status;
}

int MtkCameraV4L2API::queueRequest(int index, int requestFd) {
  auto mediaController = getController(index);
  if (!mediaController)
    return -ENODEV;

  int status = mediaController->queueRequest(requestFd);
  if (status < 0) {
    LOGE("queueRequest failed");
    return status;
  }

  return status;
}

int MtkCameraV4L2API::reInitRequest(int index, int requestFd, int timeout) {
  CAM_TRACE_NAME("PipeMgr.v4l2.reInitRequest");

  int status = 0;
  int poll_status;
  struct pollfd pfd = {0, 0, 0};

  auto mediaController = getController(index);
  if (!mediaController)
    return -ENODEV;

  poll_status = mediaController->Poll(requestFd, timeout, &pfd);
  DLOGD("RequestFD %d poll_status(%d)", requestFd, poll_status);
  switch (poll_status) {
    case 0: {
      LOGE("requestFd(%d) poll timeout", requestFd);
      status = -1;
      return status;
    } break;
    case -1: {
      LOGE("requestFd(%d) poll failed (%s)", requestFd, strerror(errno));
      status = -1;
      return status;
    } break;
    default: {
      if (pfd.revents & POLLPRI) {
        LOGV("requestFd(%d) polb.revent = POLLPRI", requestFd);
      } else {
        LOGE("requestFd(%d) poll failed (%s)", requestFd, strerror(errno));
        status = -1;
        return status;
      }
    } break;
  }

  status = mediaController->reInitRequest(requestFd);
  if (status < 0) {
    LOGE("reInitRequest failed");
    return status;
  }

  return 0;
}

std::shared_ptr<MtkMediaController> MtkCameraV4L2API::getController(
  const int index) {
  auto found = mMediaControllers.find(index);
  return found != mMediaControllers.end() ? found->second : nullptr;
}
