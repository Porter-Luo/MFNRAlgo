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

#ifndef HW_IMGSTREAM_SRC_UTILS_V4L2_MC_MEDIATOPOLOGY_H_
#define HW_IMGSTREAM_SRC_UTILS_V4L2_MC_MEDIATOPOLOGY_H_

#include <linux/media.h>

#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include "mtkcam-interfaces/utils/debug/IPrinter.h"

namespace NSCam {
namespace NSImgStream {
namespace mc {


using MediaDeviceInfo = media_device_info;


class MediaEntity {
 public:
          ~MediaEntity();
          MediaEntity(
              const struct media_entity_desc& entity,
              const struct media_link_desc* links,
              const struct media_pad_desc* pads);

 public:
  void    dumpState(NSCam::IPrinter* printer) const;
  auto    getName() const -> const char* { return mEntity.name; }
  auto    determineDevnodePath() const -> std::string;

 private:
  const struct media_entity_desc      mEntity;
  std::vector<struct media_link_desc> mLinks;
  std::vector<struct media_pad_desc>  mPads;
};


class MediaLink {
 public:
  static std::string key(uint32_t sourcePadIndex, uint32_t sinkPadIndex) {
              return (std::to_string(sourcePadIndex) + '-'
                    + std::to_string(sinkPadIndex));
            }

 public:
  explicit  MediaLink(const struct media_link_desc* link) :
                mLinkDesc(link),
                mFlags(link->flags) {}
  bool      isEqual(uint32_t sourcePadIndex, uint32_t sinkPadIndex) const;
  bool      isMutable() const { return !(mFlags & MEDIA_LNK_FL_IMMUTABLE); }
  int       enable(bool enable);
  auto      copyLinkDesc() const -> struct media_link_desc;

 private:
  const struct media_link_desc* mLinkDesc = nullptr;
  int                           mFlags = 0;
};


class MediaTopology {
 public:
  /*!< MediaEntitiesT, Key: entity name */
  using MediaEntitiesT = std::map<std::string, std::shared_ptr<MediaEntity>>;
  using EntityDescriptorsT = std::vector<struct media_entity_desc>;
  using LinkDescriptorsT = std::vector<struct media_link_desc>;

 public:
  explicit MediaTopology(const std::string& name) : mName(name) {}

  /**
   * @param detail Control how detailed to dump.
   *        'I': information, 'V': verbose.
   */
  void    dumpState(NSCam::IPrinter* printer, int8_t detail = 'I') const;

  void    insertEntityDesc(const struct media_entity_desc& desc) {
            mEntityDescriptors.push_back(desc);
          }
  auto    getEntityDesc() const -> const EntityDescriptorsT& {
            return mEntityDescriptors;
          }

  void    insertLinkDesc(const std::vector<struct media_link_desc>& descs) {
            mLinkDescriptors.insert(mLinkDescriptors.end(),
                                    descs.begin(), descs.end());
          }
  auto    getLinkDesc() const -> const LinkDescriptorsT& {
            return mLinkDescriptors;
          }

  void    insertEntity(const std::shared_ptr<MediaEntity>& entity) {
            if (entity)
              mEntities.insert(std::make_pair(entity->getName(), entity));
          }
  auto    findEntity(const char* name) const -> std::shared_ptr<MediaEntity> {
            auto it = mEntities.find(name);
            return (it == mEntities.end()) ? nullptr : it->second;
          }

 private:
  const std::string   mName;
  MediaEntitiesT      mEntities;
  EntityDescriptorsT  mEntityDescriptors;
  LinkDescriptorsT    mLinkDescriptors;
};


};  // namespace mc
};  // namespace NSImgStream
};  // namespace NSCam

#endif  // HW_IMGSTREAM_SRC_UTILS_V4L2_MC_MEDIATOPOLOGY_H_
