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

#ifndef HW_CAMSYS_PIPE_MGR_ISP7_MC_MTKMEDIACONTROLLER_H_
#define HW_CAMSYS_PIPE_MGR_ISP7_MC_MTKMEDIACONTROLLER_H_

#include <mc/CommonUtilMacros.h>
#include <mc/MediaEntity.h>
#include <linux/media.h>

#include <mtkcam-interfaces/utils/sys/FileDescriptor.h>

#include <map>
#include <memory>
#include <string>
#include <string_view>
#include <vector>

using std::map;
using std::string;
using std::vector;

/**
 * \class MediaController
 *
 * This class is used for discovering and configuring the internal topology
 * of a media device. Devices are modelled as an oriented graph of building
 * blocks called media entities. The media entities are connected to each other
 * through pads.
 *
 * Each media entity corresponds to a V4L2 subdevice. This class is also used
 * for configuring the V4L2 subdevices.
 */
class MtkMediaController {
 public:
  explicit MtkMediaController(const char* devname, const char* path);
  ~MtkMediaController();

  int   init();
  int   getMediaDevInfo(struct media_device_info& info);
  int   getMediaTopology(struct media_v2_topology& topology);
  int   getDevName(string& devname);
  int   enumEntity(struct media_entity_desc& mediaEntityDesc);
  int   enumLinks(struct media_links_enum& linksEnum);
  int   setupLink(struct media_link_desc& linkDesc);
  int   allocateRequest(int& requestFd);
  int   queueRequest(int requestFd);
  int   reInitRequest(int requestFd);
  int   Poll(int requestFd, int timeout, struct pollfd* pfd);
  int   enumAllLinks();
  int   resetAllLinks();

  int   getMediaEntity(std::shared_ptr<MediaEntity>& entity,
                       const std::string_view name);
  int   getMediaEntityID(int& entityID, const std::string_view& name);
  int   getLinkDescbyEntityName(struct media_link_desc& linkdesc,
                                std::string_view src_name,
                                std::string_view sink_name);
  int   getLinkDescbyPads(struct media_link_desc& linkdesc,
                          const struct media_pad_desc& srcPadDesc,
                          const struct media_pad_desc& sinkPadDesc);
  int   getfd() { return mFd.get(); }
  int   close();
  int   disableLink(media_link_desc& link);
  int   enableLink(media_link_desc& link);
  int   enableAllLinks();
  int   storeAllLinks();

 private:
  int   xioctl(int request, void* arg) const;
  int   open();
  int   getDeviceInfo();
  int   getTopology();
  int   findMediaEntityById(int index,
                            struct media_entity_desc& mediaEntityDesc);

  int   enumLink(struct media_links_enum& linksEnum);

 private:
  const string mModelName;
  const string mPath; /*!< path to device in file system, ex: /dev/media0 */
  /*!< file descriptor obtained when device is open */
  ::NSCam::utils::sys::FileDescriptor mFd;
  struct media_device_info mDeviceInfo; /*!< media controller device info */
  struct media_v2_topology mDeviceTopology;
  /*!< media entity descriptors, Key: entity name */
  map<string, struct media_entity_desc> mEntityDesciptors;
  /*!< MediaEntities, Key: entity name */
  map<string, std::shared_ptr<MediaEntity>> mEntities;
  /*!< media_link_desc, Key: sink entity ID */
  map<string, struct media_link_desc> mSinkEntitiesLinkDesc;
  /*!< media_link_desc, Key: sink entity ID */
  map<string, struct media_link_desc> mInitialSinkEntitiesLinkDesc;
};  // class MediaController

#endif  // HW_CAMSYS_PIPE_MGR_ISP7_MC_MTKMEDIACONTROLLER_H_
