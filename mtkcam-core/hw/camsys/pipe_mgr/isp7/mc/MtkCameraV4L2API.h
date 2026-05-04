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

#ifndef HW_CAMSYS_PIPE_MGR_ISP7_MC_MTKCAMERAV4L2API_H_
#define HW_CAMSYS_PIPE_MGR_ISP7_MC_MTKCAMERAV4L2API_H_

#include <mc/CommonUtilMacros.h>
#include <mc/MediaCtrlConfig.h>
#include <mc/MediaEntity.h>
#include <mc/MtkMediaController.h>
#include <mc/v4l2_device/v4l2_device.h>
#include <linux/media.h>
#include <linux/v4l2-subdev.h>
#include <linux/videodev2.h>

#include <map>
#include <memory>
#include <string>
#include <string_view>
#include <vector>

using std::map;
using std::string;
using std::vector;

class MtkCameraV4L2API {
 public:
  MtkCameraV4L2API();
  ~MtkCameraV4L2API() = default;

  int   openMediaDevice(int& index, const string& drivername);
  int   openMediaDevice(int& index, const string& modelname, int enFlags);
  int   getMediaDeviceInfo(int index, struct media_device_info& info);
  int   getMediaTopology(int index, struct media_v2_topology& topology);
  int   enumEntities(int index, struct media_entity_desc& entitydesc);
  int   enumLinks(int index, struct media_links_enum& linksEnum);
  int   setupLink(int index, struct media_link_desc& linkDesc);
  // shim API
  int   setupLink(int index,
                  const char* src_name,
                  const char* sink_name,
                  const MediaCtrl_P1Topology* topology);
  int   setupLink(int index,
                  const string_view& src_name,
                  const string_view& sink_name,
                  const CamsysTopology& topology, int32_t requestFd = -1);

  int   setupLinks(int index, bool store_only);
  int   setupAllLinks(int index);
  int   openAndgetMediaEntities(
            vector<std::shared_ptr<MediaEntity>>& mediaEntity,
            int enFlags = 0xffffffff);
  /*
   * @return index of MediaDevice
   */
  int   openAndgetMediaEntities(
            MediaDeviceTag mdevtag,
            vector<std::shared_ptr<MediaEntity>>& mediaEntity,
            int enFlags = 0xffffffff);
  /*
   * @return index of MediaDevice
   */
  int   openAndsetupAllLinks(
            MediaDeviceTag mdevtag,
            vector<std::shared_ptr<MediaEntity>>& mediaEntity,
            int enFlags = 0xffffffff);

  int   openMediaDevice(int& index,
                        MediaDeviceTag mdevtag,
                        int enFlags = 0xffffffff);

  int   resetAllLinks(const int index);
  int   closeMediaDevice(const int index);
  int   allocateRequest(int index, int& requestFd);
  int   queueRequest(int index, int requestFd);
  int   reInitRequest(int index, int requestFd, int timeout = 500);

  int   openVideoDevice(int& fd, const char* entityName, int mdev_index);
  int   pollVideoDevice(int fd, int timeout, int mdev_index);
  int   MapMemory(int fd,
                  unsigned int index,
                  int prot,
                  int flags,
                  std::vector<void*>* mapped,
                  int mdev_index);
  // shim API
  int   disableLink(
    int index,
    const char* src_name,
    const char* sink_name,
    int request_fd = -1);
  int   disableLink(
    int index,
    const string_view& src_name,
    const string_view& sink_name,
    int request_fd = -1);
  int   disableLink(
    int index,
    const string_view& src_name,
    const string_view& sink_name,
    const CamsysTopology& topology,
    int request_fd = -1);
  int   disableLink(
    int index,
    const string_view& src_name,
    const string_view& sink_name,
    MediaCtlConfig&& mediaCtlConfig,
    int request_fd = -1);
  // shim API
  int   enableLink(
    const int index,
    const char* src_name,
    const char* sink_name,
    int request_fd = -1);
  int   enableLink(
    const int index,
    const string_view& src_name,
    const string_view& sink_name,
    int request_fd = -1);
  int   enableAllLinks(const int index);
  int   getMediaEntities(int index,
                         vector<std::shared_ptr<MediaEntity>>& mediaEntity,
                         DeviceTopology& deviceTopology,
                         const BasicName& basicName,
                         const MediaCtrl_P1Topology* topology);
  int   getMediaEntities(int index,
                         vector<std::shared_ptr<MediaEntity>>& mediaEntity);
  int   setupAllLinks(int index,
                      vector<std::shared_ptr<MediaEntity>>& mediaEntity);
  int   openVideoNode(std::shared_ptr<MtkMediaController> mediaController,
                      const char* entityName,
                      std::shared_ptr<MediaEntity>& entity,
                      std::shared_ptr<V4L2Device>& videoNode);

 private:
  std::shared_ptr<MtkMediaController> getController(const int index);

 private:
  map<const int, std::shared_ptr<MtkMediaController>> mMediaControllers;
  map<int, MediaCtlConfig*> mMediaCtlConfigs;
  map<int, MediaDeviceTag> mMediaDeviceTag;

  map<int, vector<std::shared_ptr<V4L2Device>>> mMdevAutoConfiguredNodes;
  map<int, vector<std::shared_ptr<V4L2Device>>> mMdevUserConfiguredNodes;

  vector<EntityNameMap> mEntityNamemapDevName;

  int mMdevCount;
  bool misAutoConfigPipeline;
  int mEnFlags;

  int   setupLink(int index,
                  const string_view& src_name,
                  const string_view& sink_name,
                  MediaCtlConfig&& mediaCtlConfig,
                  int32_t requestFd = -1);
};  // class MtkCameraV4L2API

#endif  // HW_CAMSYS_PIPE_MGR_ISP7_MC_MTKCAMERAV4L2API_H_
