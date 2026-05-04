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

#ifndef HW_IMGSTREAM_SRC_UTILS_V4L2_MC_DEVICEENUMERATOR_H_
#define HW_IMGSTREAM_SRC_UTILS_V4L2_MC_DEVICEENUMERATOR_H_

#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include "mtkcam-interfaces/utils/debug/IPrinter.h"

#include "IDeviceEnumerator.h"
#include "MediaConfigs.h"
#include "MediaDevice.h"

namespace NSCam {
namespace NSImgStream {
namespace mc {

/**
 * At the stage of enumerating media devices.
 *
 * (1) A default pipeline configuration.
 *     For example:
 *      subdev name: MTK-ISP-DIP-V4L2
 *      model name:  MTK-ISP-DIP-V4L2
 *      driver name: imgisp7s
 *
 * (2) Determine the default media device path.
 *      /dev/mediaX
 *
 * (3) Determine the default media topology
 *      1. all entities
 *      2. all links
 *
 * (4) Determine the default subdev path by its entity name.
 *      /dev/v4l-subdevX
 */
class DeviceEnumerator : public IDeviceEnumerator {
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  IDeviceEnumerator Interfaces.
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  virtual void  dumpState(NSCam::IPrinter* printer) const;
  virtual auto  search(const std::string& name)
                    -> std::shared_ptr<IMediaDevice>;

 public:
  virtual auto  getDefaultSubDevEntityName() const -> std::string;
  virtual auto  determineDefaultSubDevnodePath() -> std::string;
  virtual auto  makeDefaultMediaDevice() -> std::shared_ptr<IMediaDevice>;

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  Operations.
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  static        DeviceEnumerator& instance();
  void          registerDefaultMediaConfigs(const DefaultMediaConfigs* configs);
  auto          findMediaEntityDevnodePath(const char* entityName) const
                    -> std::string;

 private:
  /**
   * pairs of /dev/mediaX and MediaDeviceInfo
   */
  using MediaDeviceInfoPair =
            std::pair<std::string, std::shared_ptr<MediaDeviceInfo>>;

  /**
   * pairs of /dev/mediaX and MediaTopology
   */
  using MediaTopologyPair =
            std::pair<std::string, std::shared_ptr<MediaTopology>>;

 private:
  using cb_determineMediaDeviceInfoAndTopologyByModelName =
            std::function<void(const MediaDeviceInfoPair&,
                          const std::shared_ptr<MediaTopology>&)>;
          bool  determineMediaDeviceInfoAndTopologyByModelName(
                    const std::string& name,
                    cb_determineMediaDeviceInfoAndTopologyByModelName cb);

          auto  findMediaDeviceInfoByModelNameFromCache(
                    const std::string& name) const
                    -> MediaDeviceInfoPair;
          auto  findMediaTopologyFromCache(
                    const std::string& devnodePath) const
                    -> std::shared_ptr<MediaTopology>;

 private:
  mutable std::mutex                            mDefaultLock;
  DefaultMediaConfigs                           mDefaultMediaConfigs;

  mutable std::mutex                            mLock;
  std::vector<MediaDeviceInfoPair>              mMediaDeviceInfoList;
  std::vector<MediaTopologyPair>                mMediaTopologyList;
};


};  // namespace mc
};  // namespace NSImgStream
};  // namespace NSCam

#endif  // HW_IMGSTREAM_SRC_UTILS_V4L2_MC_DEVICEENUMERATOR_H_
