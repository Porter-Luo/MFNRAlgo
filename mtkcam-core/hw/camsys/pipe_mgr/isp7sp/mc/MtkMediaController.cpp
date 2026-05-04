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

#define LOG_TAG "MtkCam/MediaController"

#include <mc/MtkMediaController.h>

#include <fcntl.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <sys/stat.h>
#include <unistd.h>

#include <internal/mtkcam-core/hw/camsys/pipe_mgr/utils/Log.h>
#include <mtkcam-core/utils/Compiler.h>
#include <mtkcam-interfaces/utils/std/Trace.h>

#include <map>
#include <memory>
#include <string>
#include <utility>
#include <vector>
#include <algorithm>

CAM_ULOG_DECLARE_MODULE_ID(MOD_PIPEMGR_MC_BASIC)

#define v4l2_link_desc_request_fd(x) x.reserved[0]
#define CLEAR(x) memset(&(x), 0, sizeof(x))

using ::NSCam::utils::sys::FileDescriptor;

MtkMediaController::MtkMediaController(const char* modelname, const char* path)
    : mModelName(!modelname ? "" : modelname),
      mPath(!path ? "" : path),
      mFd(-1) {

  mDeviceTopology.topology_version = 0;
  mDeviceTopology.num_entities     = 0;
  mDeviceTopology.reserved1        = 0;
  mDeviceTopology.ptr_entities     = 0;
  mDeviceTopology.num_interfaces   = 0;
  mDeviceTopology.reserved2        = 0;
  mDeviceTopology.ptr_interfaces   = 0;
  mDeviceTopology.num_pads         = 0;
  mDeviceTopology.reserved3        = 0;
  mDeviceTopology.ptr_pads         = 0;
  mDeviceTopology.num_links        = 0;
  mDeviceTopology.reserved4        = 0;
  mDeviceTopology.ptr_links        = 0;

  CLEAR(mDeviceInfo);
}

MtkMediaController::~MtkMediaController() {
}

int MtkMediaController::xioctl(int request, void* arg) const {
  int ret;

  do {
    ret = ::ioctl(mFd.get(), request, arg);
  } while (-1 == ret && EINTR == errno);

  if (ret < 0)
    ret = -errno;

  return ret;
}

int MtkMediaController::open() {
  CAM_TRACE_CALL();

  int ret = 0;
  struct stat st;

  if (mFd.valid()) {
    LOGW("Trying to open a device already open");
    return 0;
  }

  if (stat(mPath.c_str(), &st) == -1) {
    LOGE("Error stat media device %s: %s", mPath.c_str(), strerror(errno));
    return -errno;
  }

  if (!S_ISCHR(st.st_mode)) {
    LOGE("%s is not a device", mPath.c_str());
    return -ENODEV;
  }

  int fd = ::open(mPath.c_str(), O_RDWR);
  if (fd < 0) {
    if (fd == -EPERM) {
      // Return permission denied, to allow skipping this device.
      // Our HAL may not want to really use this device at all.
      LOGW("permission denied: %s", mPath.c_str());
      ret = -EPERM;
    } else {
      LOGE("Error opening media device %s: %d (%s)", mPath.c_str(), fd,
           strerror(errno));
      ret = -errno;
    }
  } else {
    mFd.reset(fd);
    LOGV("model name(%s) mdev path(%s) fd(%d)",
      mModelName.c_str(), mPath.c_str(), mFd.get());
  }

  return ret;
}

int MtkMediaController::getDeviceInfo() {
  CAM_TRACE_CALL();

  CLEAR(mDeviceInfo);
  int ret = xioctl(MEDIA_IOC_DEVICE_INFO, &mDeviceInfo);
  if (ret < 0) {
    LOGE("Failed to get media device information: %s", strerror(-ret));
    return ret;
  }

  DLOGD("Media device driver: %s, model: %s", mDeviceInfo.driver,
       mDeviceInfo.model);
  return 0;
}

int MtkMediaController::getTopology() {
  CAM_TRACE_CALL();

  CLEAR(mDeviceTopology);
  int ret = xioctl(MEDIA_IOC_G_TOPOLOGY, &mDeviceTopology);
  if (ret < 0) {
    LOGE("Failed to get media device information: %s", strerror(-ret));
    return ret;
  }

  DLOGD("Media device topology_version: %llu",
    mDeviceTopology.topology_version);
  DLOGD("Media device num_entities: %u", mDeviceTopology.num_entities);
  return 0;
}

int MtkMediaController::init() {
  CAM_TRACE_CALL();

  int status = 0;

  status = open();
  if (status < 0) {
    LOGE("Error opening media device");
    return status;
  }

  status = getDeviceInfo();
  if (status < 0) {
    LOGE("Error getting media info");
    return status;
  }

  status = getTopology();
  if (status < 0) {
    LOGE("Error getting media info");
    return status;
  }

  return 0;
}

int MtkMediaController::getMediaDevInfo(struct media_device_info& info) {
  CAM_TRACE_CALL();

  if (!mFd.valid()) {
    LOGE("Media controller isn't initialized");
    return -EBADF;
  }

  info = mDeviceInfo;
  DLOGD("Media device driver: %s, model: %s", mDeviceInfo.driver,
       mDeviceInfo.model);
  return 0;
}

int MtkMediaController::getMediaTopology(
    struct media_v2_topology& topology) {
  CAM_TRACE_CALL();

  if (!mFd.valid()) {
    LOGE("Media controller isn't initialized");
    return -EBADF;
  }

  topology = mDeviceTopology;
  LOGD("Media device topology_version: %llu", mDeviceTopology.topology_version);
  LOGD("Media device num_entities: %u", mDeviceTopology.num_entities);

  return 0;
}

int MtkMediaController::getDevName(string& devname) {
  CAM_TRACE_CALL();

  if (!mFd.valid()) {
    LOGE("Media controller isn't initialized");
    return -EBADF;
  }

  devname = mModelName;
  LOGD("Media device: %s", devname.c_str());
  return 0;
}

int MtkMediaController::findMediaEntityById(
    int index,
    struct media_entity_desc& mediaEntityDesc) {
  CAM_TRACE_CALL();

  CLEAR(mediaEntityDesc);
  mediaEntityDesc.id = index;

  return xioctl(MEDIA_IOC_ENUM_ENTITIES, &mediaEntityDesc);
}

int MtkMediaController::enumEntity(
    struct media_entity_desc& mediaEntityDesc) {
  CAM_TRACE_CALL();

  int status = 0;
  struct media_entity_desc entity;

  status =
      findMediaEntityById(mediaEntityDesc.id | MEDIA_ENT_ID_FLAG_NEXT, entity);
  if (status < 0) {
    LOGV("id(%d) media entities not found", mediaEntityDesc.id);
    return status;
  }

  auto found = mEntityDesciptors.find(entity.name);
  if (found != mEntityDesciptors.end())
    mEntityDesciptors.erase(found);

  mEntityDesciptors.insert(std::make_pair(entity.name, entity));
  DLOGD("entity name: %s, id: %d, pads: %d, links: %d", entity.name, entity.id,
       entity.pads, entity.links);

  ::memcpy(&mediaEntityDesc, &entity, sizeof(struct media_entity_desc));

  return 0;
}

int MtkMediaController::enumLink(struct media_links_enum& linksEnum) {
  CAM_TRACE_CALL();

  int ret = xioctl(MEDIA_IOC_ENUM_LINKS, &linksEnum);
  if (ret < 0)
    LOGE("Enumerating entity links failed: %s", strerror(-ret));
  return ret;
}

int MtkMediaController::enumLinks(struct media_links_enum& linksEnum) {
  CAM_TRACE_CALL();

  int status = enumLink(linksEnum);
  if (status < 0) {
    LOGE("[%s] enumLink fail", mModelName.c_str());
    return status;
  }

  struct media_entity_desc entityDesc;
  struct media_pad_desc* pads = nullptr;
  struct media_link_desc* links = nullptr;
  std::shared_ptr<MediaEntity> entity;

  for (const auto& entityDesciptors : mEntityDesciptors) {
    if (linksEnum.entity == entityDesciptors.second.id) {
      entityDesc = entityDesciptors.second;
      break;
    }
  }
  pads = linksEnum.pads;
  links = linksEnum.links;

  entity = std::make_shared<MediaEntity>(entityDesc, links, pads);
  mEntities.insert(std::make_pair(entityDesc.name, entity));

  if (entityDesc.links > 0) {
    for (int j = 0; j < entityDesc.links; j++) {
      string key_id;

      key_id = std::to_string(linksEnum.links[j].source.entity) + ":" +
               std::to_string(linksEnum.links[j].source.index) + "-" +
               std::to_string(linksEnum.links[j].sink.entity) + ":" +
               std::to_string(linksEnum.links[j].sink.index);
      mSinkEntitiesLinkDesc.insert(std::make_pair(key_id, links[j]));

      LOGV("key_id:%s, link source id(%d) index(%d), sink id(%d) index(%d)",
           key_id.c_str(),
           linksEnum.links[j].source.entity, linksEnum.links[j].source.index,
           linksEnum.links[j].sink.entity, linksEnum.links[j].sink.index);
    }
  }
  return 0;
}

int MtkMediaController::setupLink(struct media_link_desc& linkDesc) {
  CAM_TRACE_CALL();

  NSCam::Utils::ULog::ULogTimeBombHandle generalTb = nullptr;
  if (enableTimeBomb)
    generalTb = CAM_ULOG_TIMEBOMB_VERBOSE_CREATE(
        NSCam::Utils::ULog::MOD_PIPEMGR_MC_BASIC,
        "PIPEMGR", 50, 3000, 80000,
        "ioctl MEDIA_IOC_SETUP_LINK timeout: "
        "sourceEntityId(%d)|pad(%d) -> pad(%d)|sinkEntityId(%d) "
        "pid:%d tid:%d",
         linkDesc.source.entity, linkDesc.source.index,
         linkDesc.sink.index, linkDesc.sink.entity,
         static_cast<int32_t>(getpid()), static_cast<int32_t>(gettid()));

  DLOGD("sourceEntityId(%d)|pad(%d) -> pad(%d)|sinkEntityId(%d) " \
       "flag(0x%08x) fd(0x%08x)",
       linkDesc.source.entity, linkDesc.source.index,
       linkDesc.sink.index, linkDesc.sink.entity,
       linkDesc.flags,
       v4l2_link_desc_request_fd(linkDesc));

  int ret = xioctl(MEDIA_IOC_SETUP_LINK, &linkDesc);
  if (ret < 0) {
    if (linkDesc.flags & MEDIA_LNK_FL_IMMUTABLE) {
      LOGW("Link is immutable");
      return 0;
    }

    LOGE("Link setup failed: %s(%d)", strerror(-ret), -ret);
    return ret;
  }

  // update mSinkEntitiesLinkDesc
  for (auto& desc : mSinkEntitiesLinkDesc) {
    if ((linkDesc.source.entity == desc.second.source.entity) &&
        (linkDesc.sink.entity == desc.second.sink.entity)) {
      LOGV(
          "[link source id(%d) index(%d), sink "
          "id(%d) index(%d), flags(0x%08x)->flags(0x%08x)]",
          desc.second.source.entity, desc.second.source.index,
          desc.second.sink.entity, desc.second.sink.index, desc.second.flags,
          linkDesc.flags);
      desc.second.flags = linkDesc.flags;
      break;
    }
  }

  return 0;
}

int MtkMediaController::allocateRequest(int& requestFd) {
  CAM_TRACE_CALL();

  int ret = xioctl(MEDIA_IOC_REQUEST_ALLOC, &requestFd);
  if (UNLIKELY(ret < 0)) {
    ret = -errno;
    LOGE("allocateRequest failed: %d(%s)", -ret, strerror(-ret));
  } else {
    LOGD("requestFd(%d)", requestFd);
  }

  return ret;
}

int MtkMediaController::queueRequest(int requestFd) {
  CAM_TRACE_CALL();

  int ret = ::ioctl(requestFd, MEDIA_REQUEST_IOC_QUEUE, NULL);
  if (UNLIKELY(ret < 0)) {
    ret = -errno;
    LOGE("queueRequest failed: %d(%s)", -ret, strerror(-ret));
    switch (errno) {
      case ENOENT:
        LOGE("A request must contain at least one buffer!");
        break;
      case EINVAL:
        LOGE("Might be insufficient buffer size!");
        break;
    }
  }

  return ret;
}

int MtkMediaController::reInitRequest(int requestFd) {
  CAM_TRACE_CALL();

  int ret = ::ioctl(requestFd, MEDIA_REQUEST_IOC_REINIT, NULL);
  if (ret < 0) {
    ret = -errno;
    LOGW("the request(%d) is queued but not yet completed: %d:%s",
      requestFd, -ret, strerror(-ret));
    return ret;
  }

  return 0;
}

int MtkMediaController::Poll(int requestFd, int timeout, struct pollfd* pfd) {
  CAM_TRACE_CALL();

  int ret(0);

  pfd->fd = requestFd;
  pfd->events = POLLPRI | POLLERR;

  ret = ::poll(pfd, 1, timeout);

  if (ret < 0) {
    LOGE("[%s] fail", mModelName.c_str());
    return ret;
  }

  if (pfd->revents & POLLERR) {
    LOGE("[%s] receive POLLERR event", mModelName.c_str());
    return -1;
  }

  return ret;
}

int MtkMediaController::close() {
  CAM_TRACE_CALL();

  LOGV("model name(%s) mdev path(%s) fd(%d)",
    mModelName.c_str(), mPath.c_str(), mFd.get());

  if (FileDescriptor::close(mFd.get(), mFd.myTag()) < 0) {
    LOGE("Close media device failed: %s", strerror(errno));
    return -errno;
  }

  mFd.release();
  return 0;
}

int MtkMediaController::enumAllLinks() {
  CAM_TRACE_CALL();

  int status = 0;
  struct media_entity_desc entityDesc;
  struct media_links_enum linksEnum;
  std::shared_ptr<MediaEntity> entity;
  CLEAR(entityDesc);
  CLEAR(linksEnum);

  for (const auto& entityDesciptors : mEntityDesciptors) {
    string entityname = entityDesciptors.first;
    entityDesc = entityDesciptors.second;
    struct media_pad_desc* pads = nullptr;
    struct media_link_desc* links = nullptr;

    if (entityDesc.links > 0) {
      links = new struct media_link_desc[entityDesc.links];
      memset(links, 0, sizeof(media_link_desc) * entityDesc.links);
    }

    if (entityDesc.pads > 0) {
      pads = new struct media_pad_desc[entityDesc.pads];
      memset(pads, 0, sizeof(media_pad_desc) * entityDesc.pads);
    }

    DLOGD("Creating entity - name: %s, id: %d, links: %d, pads: %d",
         entityDesc.name, entityDesc.id, entityDesc.links, entityDesc.pads);

    linksEnum.entity = entityDesc.id;
    linksEnum.pads = pads;
    linksEnum.links = links;
    status = enumLink(linksEnum);
    if (status < 0) {
      if (entityDesc.links > 0) {
        delete[] links;
      }

      if (entityDesc.pads > 0) {
        delete[] pads;
      }

      return status;
    }

    entity = std::make_shared<MediaEntity>(entityDesc, links, pads);
    mEntities.insert(std::make_pair(entityDesc.name, entity));

    if (entityDesc.pads > 0) {
      delete[] pads;
    }
    if (entityDesc.links > 0) {
      for (int j = 0; j < entityDesc.links; j++) {
        string key_id;
        key_id = std::to_string(linksEnum.links[j].source.entity) + ":" +
                 std::to_string(linksEnum.links[j].source.index) + "-" +
                 std::to_string(linksEnum.links[j].sink.entity) + ":" +
                 std::to_string(linksEnum.links[j].sink.index);

        mSinkEntitiesLinkDesc.insert(std::make_pair(key_id, links[j]));
        LOGV("link source id(%d) index(%d), sink id(%d) index(%d) cnt:%d",
             linksEnum.links[j].source.entity, linksEnum.links[j].source.index,
             linksEnum.links[j].sink.entity, linksEnum.links[j].sink.index, j);
      }
      delete[] links;
    }
  }
  if (mSinkEntitiesLinkDesc.size() > 0) {
    for (const auto& p : mSinkEntitiesLinkDesc) {
      LOGV(
          "[mSinkEntitiesLinkDesc] map <[link source id(%d) index(%d), sink "
          "id(%d) index(%d), flags(0x%08x)]>",
          p.second.source.entity, p.second.source.index, p.second.sink.entity,
          p.second.sink.index, p.second.flags);
    }
  }
  return 0;
}

int MtkMediaController::getMediaEntity(std::shared_ptr<MediaEntity>& entity,
                                           const std::string_view name) {
  CAM_TRACE_CALL();

  string entityName(name.data(), name.length());
  // check whether the MediaEntity object has already been created
  auto found = mEntities.find(entityName);
  if (found == mEntities.end()) {
    LOGE("It has no %s media entity", entityName.c_str());
    return -ENODEV;
  }

  entity = found->second;
  return 0;
}

int MtkMediaController::getMediaEntityID(
  int& entityID, const std::string_view& name) {
  CAM_TRACE_CALL();

  int status = 0;
  string entityName(name.data(), name.length());

  // check whether the MediaEntity object has already been created
  auto found = mEntityDesciptors.find(entityName);
  if (found == mEntityDesciptors.end()) {
    LOGE("It has no %s media entity", entityName.c_str());
    return -ENODEV;
  }

  entityID = found->second.id;
  LOGD("%s:%d", entityName.c_str(), entityID);
  return status;
}

int MtkMediaController::getLinkDescbyEntityName(
    struct media_link_desc& linkdesc,
    std::string_view src_name,
    std::string_view sink_name) {
  CAM_TRACE_CALL();

  int src_id = -1;
  int sink_id = -1;

  getMediaEntityID(src_id, src_name);
  getMediaEntityID(sink_id, sink_name);

  auto found = find_if(
    mSinkEntitiesLinkDesc.begin(),
    mSinkEntitiesLinkDesc.end(),
    [src_id, sink_id](const auto& t) {
      return t.second.source.entity == src_id &&
        t.second.sink.entity == sink_id;
    });
  if (found == mSinkEntitiesLinkDesc.end()) {
    LOGE("It has no %*s-%*s media entity link",
      (int)src_name.length(), src_name.data(),
      (int)sink_name.length(), sink_name.data());
    return -ENODEV;
  }

  linkdesc = found->second;

  LOGD(
      "[%s] query name = %*s,%*s ; desc_link_desc (ID = %d->%d) / "
      "Flags=0x%8x)",
      mModelName.c_str(),
      (int)src_name.length(), src_name.data(),
      static_cast<int>(sink_name.length()), sink_name.data(),
      linkdesc.source.entity, linkdesc.sink.entity, linkdesc.flags);
  return 0;
}

int MtkMediaController::getLinkDescbyPads(
  struct media_link_desc& linkdesc,
  const struct media_pad_desc& srcPadDesc,
  const struct media_pad_desc& sinkPadDesc) {
  CAM_TRACE_CALL();

  std::map<string, struct media_link_desc>::iterator itEntities;

  for (itEntities = mSinkEntitiesLinkDesc.begin();
       itEntities != mSinkEntitiesLinkDesc.end(); itEntities++) {
    linkdesc = itEntities->second;

    if ((linkdesc.source.entity == srcPadDesc.entity) &&
        (linkdesc.source.index == srcPadDesc.index) &&
        (linkdesc.sink.entity == sinkPadDesc.entity) &&
        (linkdesc.sink.index == sinkPadDesc.index))
      break;
  }

  if (itEntities == mSinkEntitiesLinkDesc.end()) {
    return -ENODEV;
  }

  DLOGD("[%s] desc_link_desc (ID = %d->%d) / Flags=0x%08x)",
        mModelName.c_str(), linkdesc.source.entity,
        linkdesc.sink.entity, linkdesc.flags);

  return 0;
}

/* Resets (disables) all links between entities */
int MtkMediaController::resetAllLinks() {
  CAM_TRACE_CALL();

  LOGV("[%s]", mModelName.c_str());

  for (const auto& Entity : mEntities) {
    std::shared_ptr<MediaEntity> entity;
    struct media_entity_desc entityDesc;
    std::vector<media_link_desc> links;
    CLEAR(entityDesc);

    // Disable all links, except the immutable ones
    entity = Entity.second;
    entity->getEntityDesc(entityDesc);
    entity->getLinkDesc(links);

    LOGV("entity id %d ", entityDesc.id);
    for (int j = 0; j < entityDesc.links; j++) {
      LOGV("ori link source id %d/%d, sink id %d/%d flags 0x%8x",
           links[j].source.entity, links[j].source.index,
           links[j].sink.entity, links[j].sink.index, links[j].flags);
      if (links[j].flags & MEDIA_LNK_FL_IMMUTABLE)
        continue;

      links[j].flags &= ~MEDIA_LNK_FL_ENABLED;
      setupLink(links[j]);
    }
  }
  return 0;
}

int MtkMediaController::disableLink(media_link_desc& link) {
  CAM_TRACE_CALL();

  int status = 0;

  if (link.flags & MEDIA_LNK_FL_DYNAMIC) {
    link.flags &= ~MEDIA_LNK_FL_ENABLED;
    status = setupLink(link);
  } else {
    LOGW("Driver is not supported dynamic disable link , flags 0x%8x ",
         link.flags);
    status = -ENOSYS;
  }

  return status;
}

int MtkMediaController::enableLink(media_link_desc& link) {
  CAM_TRACE_CALL();

  int status = 0;

  if (link.flags & MEDIA_LNK_FL_DYNAMIC) {
    link.flags |= MEDIA_LNK_FL_ENABLED;
    status = setupLink(link);
  } else {
    LOGW("Driver is not supported dynamic disable link , flags 0x%8x ",
         link.flags);
    status = -ENOSYS;
  }

  return status;
}

int MtkMediaController::storeAllLinks() {
  CAM_TRACE_CALL();

  LOGV("[%s]", mModelName.c_str());
  mInitialSinkEntitiesLinkDesc = mSinkEntitiesLinkDesc;
  return 0;
}

int MtkMediaController::enableAllLinks() {
  CAM_TRACE_CALL();

  LOGV("[%s]", mModelName.c_str());
  int status = 0;

  for (const auto& Entity : mEntities) {
    std::shared_ptr<MediaEntity> entity;
    struct media_entity_desc entityDesc;
    struct media_link_desc linkdesc;
    struct media_link_desc linkdescinit;
    std::vector<media_link_desc> links;
    string key_id;
    CLEAR(entityDesc);

    // enable all links, except the immutable ones and already enable ones
    entity = Entity.second;
    entity->getEntityDesc(entityDesc);
    entity->getLinkDesc(links);

    for (int j = 0; j < entityDesc.links; j++) {
      key_id = std::to_string(links[j].source.entity) + ":" +
               std::to_string(links[j].source.index) + "-" +
               std::to_string(links[j].sink.entity) + ":" +
               std::to_string(links[j].sink.index);
      std::map<string, struct media_link_desc>::iterator itEntities =
          mSinkEntitiesLinkDesc.find(key_id);
      std::map<string, struct media_link_desc>::iterator itEntitiesinit =
          mInitialSinkEntitiesLinkDesc.find(key_id);
      if ((itEntities != mSinkEntitiesLinkDesc.end()) &&
          (itEntitiesinit != mInitialSinkEntitiesLinkDesc.end())) {
        linkdesc = itEntities->second;
        linkdescinit = itEntitiesinit->second;
        if (links[j].source.entity == linkdesc.source.entity) {
          LOGD(
              "Found Link:  %d->%d, QueryLink/InitLink/CurrentLink "
              "0x%8x/0x%8x/0x%8x",
              links[j].source.entity, links[j].sink.entity,
              links[j].flags, linkdescinit.flags, linkdesc.flags);
          if (linkdescinit.flags != linkdesc.flags) {
            enableLink(linkdesc);
          }
        } else {
          LOGD("Not found1 %d->%d link in mSinkEntitiesLinkDesc",
               links[j].source.entity, links[j].sink.entity);
        }
      } else {
        LOGD("Not found2 %d->%d link in mSinkEntitiesLinkDesc",
             links[j].source.entity, links[j].sink.entity);
      }
    }
  }

  return status;
}
