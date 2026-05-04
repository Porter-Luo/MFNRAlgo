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

#define LOG_TAG "imgstream-DeviceEnumerator"

#include "hw/imgstream/src/utils/v4l2/mc/DeviceEnumerator.h"

#include <algorithm>
#include <memory>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

#include "ImgS-LinuxTypes.h"
#include "ImgS-Logs.h"
#include "ImgS-MyLogs.h"
#include "ImgS-Properties.h"
#include "ImgS-Trace.h"
#include "MediaDevice.h"
#include "SystemCall.h"

/******************************************************************************
 *
 ******************************************************************************/
#define FDSAN_OWNER_TAG(tag) reinterpret_cast<uint64_t>(tag)

static const int8_t kDumpStateDetail =
    imgs_property_get_int32(
        "persist.vendor.camera.imgstream.DeviceEnumerator.dumpstatedetail",
        'I');

namespace NSCam {
namespace NSImgStream {
namespace mc {


/******************************************************************************
 *
 ******************************************************************************/
namespace {
class FileDescriptor {
 public:
  int       get() const { return mFd; }
  explicit  FileDescriptor(const char* path, int flags = O_RDWR) {
              mFd = System::Open(path, flags, FDSAN_OWNER_TAG(this));
              MY_LOGD("+ mFd=%d %s", mFd, path);
            }
            ~FileDescriptor() {
              if (mFd != -1) {
                MY_LOGD("- mFd=%d", mFd);
                System::Close(mFd, FDSAN_OWNER_TAG(this));
                mFd = -1;
              }
            }
 private:
  int mFd = -1;
};
}   // namespace

/******************************************************************************
 *
 ******************************************************************************/
#if 0
bool getMediaDeviceInfo(
    const std::string& mediaDevicePath,
    MediaDeviceInfo& info) {
  IMGS_TRACE_CALL(I_INIT);

  FileDescriptor mdevFd(mediaDevicePath.c_str());
  if (mdevFd.get() < 0) {
    MY_LOGE("Failed to open %s: %d", mediaDevicePath.c_str(), mdevFd.get());
    return false;
  }

  memset(&info, 0, sizeof(info));
  int ret = System::Ioctl(mdevFd.get(), MEDIA_IOC_DEVICE_INFO, &info);
  if (ret < 0) {
    MY_LOGE("Failed on MEDIA_IOC_DEVICE_INFO: %s", strerror(-ret));
    return false;
  }

  return true;
}
#endif

/******************************************************************************
 *
 ******************************************************************************/
#if 0
struct MediaTopologyV2 {
  struct media_v2_topology                topology;
  std::vector<struct media_v2_entity>     entities;
  std::vector<struct media_v2_interface>  interfaces;
  std::vector<struct media_v2_pad>        pads;
  std::vector<struct media_v2_link>       links;
};
bool getMediaDeviceTopology(
    int mdevFd,
    MediaTopologyV2& mediaTopology) {
  IMGS_TRACE_CALL(I_INIT);

  auto& entities    = mediaTopology.entities;
  auto& interfaces  = mediaTopology.interfaces;
  auto& pads        = mediaTopology.pads;
  auto& links       = mediaTopology.links;
  auto& topology    = mediaTopology.topology;
  memset(&topology, 0, sizeof(topology));
  MY_LOGV("MEDIA_IOC_G_TOPOLOGY");
  int ret;
  bool isTopologyVersionMatch = false;
  do {
    /*
     * On the first call, the structure defined at struct media_v2_topology
     * should be zeroed. At return, if no errors happen, this ioctl will return
     * the topology_version and the total number of entities, interfaces, pads
     * and links.
     */
    ret = System::Ioctl(mdevFd, MEDIA_IOC_G_TOPOLOGY, &topology);
    if (ret < 0) {
      MY_LOGE("Failed to get device topology: %d", ret);
      return false;
    }
    uint64_t first_version = topology.topology_version;

    /*
     * Before the second call, the userspace should allocate arrays to store the
     * graph elements that are desired, putting the pointers to them at the
     * ptr_entities, ptr_interfaces, ptr_links and/or ptr_pads, keeping the
     * other values untouched.
     */
    entities.resize(topology.num_entities);
    topology.ptr_entities = reinterpret_cast<uint64_t>(entities.data());
    interfaces.resize(topology.num_interfaces);
    topology.ptr_interfaces = reinterpret_cast<uint64_t>(interfaces.data());
    pads.resize(topology.num_pads);
    topology.ptr_pads = reinterpret_cast<uint64_t>(pads.data());
    links.resize(topology.num_links);
    topology.ptr_links = reinterpret_cast<uint64_t>(links.data());
    ret = System::Ioctl(mdevFd, MEDIA_IOC_G_TOPOLOGY, &topology);
    if (ret < 0) {
      MY_LOGE("Failed to get device topology: %d", ret);
      return false;
    }
    uint64_t second_version = topology.topology_version;
    isTopologyVersionMatch = (first_version == second_version);
  } while (!isTopologyVersionMatch);

  return true;
}
#endif

/******************************************************************************
 *
 ******************************************************************************/
void enumerateMediaDevices(
    std::function<bool(const struct media_device_info&,
                  const std::string&)> report) {
  IMGS_TRACE_CALL(I_INIT);

  const char* MEDIADEVICES = "media";
  const char* DEVICE_PATH = "/dev";

  std::unique_ptr<DIR, std::function<void(DIR*)>> dir(
      System::OpenDir(DEVICE_PATH), [](DIR* dir) { System::CloseDir(dir); });
  if (!dir) {
    MY_LOGE("Failed to open media device directory");
    return;
  }

  struct dirent* entry = nullptr;
  while ((entry = System::ReadDir(dir.get())) != nullptr) {
    // Filter out media device names with length > 8
    if (strncmp(entry->d_name, MEDIADEVICES, 5) != 0 ||
        strlen(entry->d_name) > 8)
      continue;

    std::string candidatePath = std::string(DEVICE_PATH) + '/' + entry->d_name;

    struct stat status;
    if (System::Stat(candidatePath.c_str(), &status) < 0) {
      MY_LOGE("Failed to find path: %s", candidatePath.c_str());
      continue;
    }

    FileDescriptor mdevFd(candidatePath.c_str());
    if (mdevFd.get() < 0) {
      MY_LOGE("Failed to open %s: %d", candidatePath.c_str(), mdevFd.get());
      continue;
    }

    struct media_device_info mdevInfo;
    memset(&mdevInfo, 0, sizeof(mdevInfo));
    int ret = System::Ioctl(mdevFd.get(), MEDIA_IOC_DEVICE_INFO, &mdevInfo);
    if (ret < 0) {
      MY_LOGE("Failed on MEDIA_IOC_DEVICE_INFO: %s", strerror(-ret));
      continue;
    }

    bool isStop = report(mdevInfo, candidatePath);
    MY_LOGI("[%s] \'%s\': %s",
        (isStop ? "STOP TO ENUMERATE" : "STILL ENUMERATING"),
        candidatePath.c_str(), ::toString(mdevInfo).c_str());
    if (isStop)
      break;
  }
}

/******************************************************************************
 *
 ******************************************************************************/
ssize_t enumerateMediaEntity(
    int mdevFd,
    std::function<void(const struct media_entity_desc&)> report) {
  IMGS_TRACE_CALL(I_INIT);

  size_t entityNum = 0;
  struct media_entity_desc entity;
  entity.id = 0;
  do {
    entity.id = entity.id | MEDIA_ENT_ID_FLAG_NEXT;
    int res = System::Ioctl(mdevFd, MEDIA_IOC_ENUM_ENTITIES, &entity, 0);
    if (res < 0) {
      MY_LOGD("MEDIA_IOC_ENUM_ENTITIES ends: no entity id %#x", entity.id);
      break;
    }
    report(entity);
    entityNum++;
  } while (1);
  MY_LOGD("%zu entities found", entityNum);
  return entityNum;
}

/******************************************************************************
 *
 ******************************************************************************/
bool enumAllMediaLinks(
    int mdevFd,
    const std::vector<struct media_entity_desc>& entityDescriptors,
    std::function<void(const struct media_entity_desc&,
                  const std::vector<struct media_link_desc>&,
                  const std::vector<struct media_pad_desc>&)> report) {
  IMGS_TRACE_CALL(I_INIT);
  struct media_pad_desc zeroPadDesc;
  memset(&zeroPadDesc, 0, sizeof(zeroPadDesc));
  struct media_link_desc zeroLinkDesc;
  memset(&zeroLinkDesc, 0, sizeof(zeroLinkDesc));
  for (const auto& entityDesc : entityDescriptors) {
    std::vector<struct media_pad_desc> pads(entityDesc.pads, zeroPadDesc);
    std::vector<struct media_link_desc> links(entityDesc.links, zeroLinkDesc);
    struct media_links_enum linksEnum{
      .entity = entityDesc.id,
      .pads  = (pads.empty() ? nullptr : pads.data()),
      .links = (links.empty() ? nullptr : links.data()),
    };
    int res = System::Ioctl(mdevFd, MEDIA_IOC_ENUM_LINKS, &linksEnum);
    if (res < 0) {
      MY_LOGE("Failed on MEDIA_IOC_ENUM_LINKS: %s", strerror(-res));
      return false;
    }
    report(entityDesc, links, pads);
  }
  return true;
}

/******************************************************************************
 *
 ******************************************************************************/
auto enumMediaTopology(
    const std::string& mediaDevicePath) -> std::shared_ptr<MediaTopology> {
  IMGS_TRACE_CALL(I_INIT);

  FileDescriptor mdevFd(mediaDevicePath.c_str());
  if (mdevFd.get() < 0) {
    MY_LOGE("Failed to open %s: %d", mediaDevicePath.c_str(), mdevFd.get());
    return nullptr;
  }

  auto topology = std::make_shared<MediaTopology>(mediaDevicePath);
  MY_LOGF_IF(!topology, "Failed on std::make_shared<MediaTopology>");

  size_t linkNum = 0;
  size_t entityNum = enumerateMediaEntity(
      mdevFd.get(),
      [&](const struct media_entity_desc& entity) {
        linkNum += entity.links;
        topology->insertEntityDesc(entity);
      });

  bool ret = enumAllMediaLinks(
      mdevFd.get(),
      topology->getEntityDesc(),
      [&](const struct media_entity_desc& entityDesc,
          const std::vector<struct media_link_desc>& links,
          const std::vector<struct media_pad_desc>& pads) {
        auto entity = std::make_shared<MediaEntity>(
            entityDesc, links.data(), pads.data());
        MY_LOGF_IF(!entity, "Failed on std::make_shared<MediaEntity>");
        topology->insertEntity(entity);
        topology->insertLinkDesc(links);
      });
  MY_LOGF_IF(!ret, "enumAllMediaLinks");

  MY_LOGI("media_entity_desc[%zu] media_link_desc[%zu]", entityNum, linkNum);
  return topology;
}

/******************************************************************************
 *
 ******************************************************************************/
void
DeviceEnumerator::
dumpState(NSCam::IPrinter* printer) const {
  auto defaultConfigs = [this]() {
    std::lock_guard<std::mutex> _l(mDefaultLock);
    return mDefaultMediaConfigs;
  }();

  auto mdevInfos = [this]() {
    std::lock_guard<std::mutex> _l(mLock);
    return mMediaDeviceInfoList;
  }();
  auto mdevTopologies = [this]() {
    std::lock_guard<std::mutex> _l(mLock);
    return mMediaTopologyList;
  }();

  printer->printFormatLine(
      "<<DeviceEnumerator>> default=%s media_device_info[%zu] topology[%zu]",
      toString(defaultConfigs).c_str(),
      mdevInfos.size(), mdevTopologies.size());
  for (auto const& x : mdevInfos) {
    printer->printFormatLine(" \'%s\': media_device_info=%s",
        x.first.c_str(), ::toString(*x.second).c_str());
  }
  for (auto const& x : mdevTopologies) {
    x.second->dumpState(printer, kDumpStateDetail);
  }
}

/******************************************************************************
 *
 ******************************************************************************/
auto
DeviceEnumerator::
findMediaEntityDevnodePath(const char* entityName) const
    -> std::string {
  {
    std::lock_guard<std::mutex> _l(mLock);
    // [FIXME] size=1
    // => not good and could fail if we cache all media devices' topologies.
    MY_LOGF_IF(mMediaTopologyList.size() != 1,
              "mMediaTopologyList.size=%zu != 1", mMediaTopologyList.size());
    for (const auto&[n, t] : mMediaTopologyList) {
      auto entity = t->findEntity(entityName);
      if (entity)
        return entity->determineDevnodePath();
    }
  }
  return "";
}

/******************************************************************************
 *
 ******************************************************************************/
auto
DeviceEnumerator::
search(const std::string& name)
    -> std::shared_ptr<IMediaDevice> {
  IMGS_TRACE_FMT_NAME(I_INIT, "DeviceEnumerator::search %s", name.c_str());
  std::shared_ptr<IMediaDevice> mdev;
  bool ret = determineMediaDeviceInfoAndTopologyByModelName(name,
      [&mdev, this](auto info, auto topology) {
        mdev = std::make_shared<MediaDevice>(info.first, info.second, topology);
      });
  MY_LOGF_IF(!mdev, "Bad MediaDevice. ret=%d", ret);
  return mdev;
}

/******************************************************************************
 *
 ******************************************************************************/
bool
DeviceEnumerator::
determineMediaDeviceInfoAndTopologyByModelName(
    const std::string& name,
    cb_determineMediaDeviceInfoAndTopologyByModelName cb) {
  IMGS_TRACE_CALL(I_INIT);
  MY_LOGI("Searching: %s", name.c_str());

  // (1) ---- Determine /dev/mediaX ----
  // Firstly, search the device name from cache.
  auto mdev = findMediaDeviceInfoByModelNameFromCache(name);
  if (mdev.first.empty() || mdev.second == nullptr) {
    // Try to enumerate if it's not in the cache.
    enumerateMediaDevices(
        // /dev/mediaX -> struct media_device_info
        [&, this](const auto& info, const auto& path) {
          auto pInfo = std::make_shared<MediaDeviceInfo>(info);
          {
            std::lock_guard<std::mutex> _l(mLock);
            mMediaDeviceInfoList.emplace_back(path, pInfo);
          }
          if (name == info.model) {
            mdev.first = path;
            mdev.second = pInfo;
            return true;  // hit; stop enumerating.
          }
          return false;   // continue to enumerate.
        });

    if (mdev.first.empty() || mdev.second == nullptr) {
      MY_LOGE("Enumerate nothing for model name%s", name.c_str());
      return false;
    }
  }

  // (2) ---- Determine topology ----
  auto topology = findMediaTopologyFromCache(mdev.first);
  if (topology == nullptr) {
    topology = enumMediaTopology(mdev.first);
    {
      std::lock_guard<std::mutex> _l(mLock);
      mMediaTopologyList.emplace_back(mdev.first, topology);
    }
  }

  if (cb) {
    cb(mdev, topology);
  }
  return true;
}

/******************************************************************************
 *
 ******************************************************************************/
auto
DeviceEnumerator::
findMediaDeviceInfoByModelNameFromCache(const std::string& name) const
    -> MediaDeviceInfoPair {
  {
    std::lock_guard<std::mutex> _l(mLock);
    auto it = std::find_if(
        mMediaDeviceInfoList.begin(),
        mMediaDeviceInfoList.end(),
        [&](const auto& item){
          return (name == item.second->model);
        });
    if (it != mMediaDeviceInfoList.end())
      return *it;
  }
  MY_LOGD("Not found for %s", name.c_str());
  return {};
}

/******************************************************************************
 *
 ******************************************************************************/
auto
DeviceEnumerator::
findMediaTopologyFromCache(const std::string& devnodePath) const
    -> std::shared_ptr<MediaTopology> {
  IMGS_TRACE_FMT_NAME(I_INIT, "DeviceEnumerator::findMediaTopologyFromCache %s",
      devnodePath.c_str());
  {
    std::lock_guard<std::mutex> _l(mLock);
    auto it = std::find_if(
        mMediaTopologyList.begin(),
        mMediaTopologyList.end(),
        [&](const auto& item){
          return (devnodePath == item.first);
        });
    if (it != mMediaTopologyList.end())
      return it->second;
  }
  MY_LOGD("Not found for %s", devnodePath.c_str());
  return nullptr;
}

/******************************************************************************
 *
 ******************************************************************************/
auto
DeviceEnumerator::
getDefaultSubDevEntityName() const -> std::string {
  std::lock_guard<std::mutex> _l(mDefaultLock);
  return mDefaultMediaConfigs.subdevice_entity_name;
}

/******************************************************************************
 *
 ******************************************************************************/
auto
DeviceEnumerator::
determineDefaultSubDevnodePath() -> std::string {
  std::lock_guard<std::mutex> _l(mDefaultLock);
  const auto& configs = mDefaultMediaConfigs;

  bool ret = determineMediaDeviceInfoAndTopologyByModelName(
                configs.mediadevice_model_name,
                nullptr);

  auto path = findMediaEntityDevnodePath(configs.subdevice_entity_name.c_str());
  MY_LOGF_IF(path.empty(), "No subdev path for %s. ret=%d",
            toString(configs).c_str(), ret);
  return path;
}

/******************************************************************************
 *
 ******************************************************************************/
auto
DeviceEnumerator::
makeDefaultMediaDevice() -> std::shared_ptr<IMediaDevice> {
  std::lock_guard<std::mutex> _l(mDefaultLock);
  const auto& name = mDefaultMediaConfigs.mediadevice_model_name;
  MY_LOGF_IF(name.empty(), "No default model name: %s",
            toString(mDefaultMediaConfigs).c_str());
  return search(name);
}

/******************************************************************************
 *
 ******************************************************************************/
void
DeviceEnumerator::
registerDefaultMediaConfigs(const DefaultMediaConfigs* configs) {
  std::lock_guard<std::mutex> _l(mDefaultLock);
  mDefaultMediaConfigs = *configs;
}

/******************************************************************************
 *
 ******************************************************************************/
DeviceEnumerator&
DeviceEnumerator::instance() {
  static DeviceEnumerator instance;
  return instance;
}


}  // namespace mc


/******************************************************************************
 *
 ******************************************************************************/
IDeviceEnumerator&
IDeviceEnumerator::instance() {
  return mc::DeviceEnumerator::instance();
}


/******************************************************************************
 *
 ******************************************************************************/
void registerDefaultMediaConfigs(const DefaultMediaConfigs* configs) {
  mc::DeviceEnumerator::instance().registerDefaultMediaConfigs(configs);
}


/******************************************************************************
 *
 ******************************************************************************/
#if 0
void testDeviceEnumerator() {
  const std::string mdevDriverName{"camera-dip"};
  const std::string mdevModelName{"MTK-ISP-DIP-V4L2"};
  const std::string defaultSubdevEntityName{"MTK-ISP-DIP-V4L2"};
  MY_LOGI("+ start");
  auto& de = mc::DeviceEnumerator::instance();
  auto mdev = de.search(mdevModelName);
  auto logPrinter = LogPrinterI("[testDeviceEnumerator]");
  de.dumpState(&logPrinter);

  std::string defaultSubdevPath =
      de.findMediaEntityDevnodePath(defaultSubdevEntityName.c_str());
  MY_LOGI("subdev entity name=%s at path=%s",
          defaultSubdevEntityName.c_str(), defaultSubdevPath.c_str());
  MY_LOGI("- end mdev=%p", mdev.get());
}
#endif

};  // namespace NSImgStream
};  // namespace NSCam
