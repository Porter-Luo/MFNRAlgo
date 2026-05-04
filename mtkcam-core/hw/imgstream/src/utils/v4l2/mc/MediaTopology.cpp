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

#include "hw/imgstream/src/utils/v4l2/mc/MediaTopology.h"

#include <algorithm>
#include <memory>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

#include "ImgS-LinuxTypes.h"
#include "ImgS-Logs.h"
#include "ImgS-MyLogs.h"
#include "ImgS-Trace.h"
#include "SystemCall.h"

/******************************************************************************
 *
 ******************************************************************************/
namespace NSCam {
namespace NSImgStream {
namespace mc {


/******************************************************************************
 *
 ******************************************************************************/
MediaEntity::~MediaEntity() {
}

MediaEntity::MediaEntity(
    const struct media_entity_desc& entity,
    const struct media_link_desc* links,
    const struct media_pad_desc* pads) :
    mEntity(entity) {
  mLinks.reserve(entity.links);
  if (links != nullptr) {
    mLinks.insert(mLinks.end(), links, links + entity.links);
  }
  mPads.reserve(entity.pads);
  if (pads != nullptr) {
    mPads.insert(mPads.end(), pads, pads + entity.pads);
  }
}

void MediaEntity::dumpState(NSCam::IPrinter* printer) const {
  std::ostringstream oss;
  oss << "entity=" << ::toString(mEntity);
  oss << " links[" << mLinks.size() << "]={";
  for (const auto& x : mLinks) {
    oss << ' ' << ::toString(x);
  }
  oss << '}';
  oss << " pads[" << mPads.size() << "]={";
  for (const auto& x : mPads) {
    oss << ' ' << ::toString(x);
  }
  oss << '}';
  printer->printFormatLine("%s", oss.str().c_str());
}

auto MediaEntity::determineDevnodePath() const -> std::string {
  int major = mEntity.v4l.major;
  int minor = mEntity.v4l.minor;
  char sysname[1024];
  int ret = 0;
  std::ostringstream oss;
  oss << "/sys/dev/char/" << major << ":" << minor;
  ret = System::ReadLink(oss.str().c_str(), sysname, sizeof(sysname));
  if ((ret < 0) || (ret >= 1024)) {
    MY_LOGE("Unable to find device node: %s", oss.str().c_str());
    return {};
  }
  sysname[ret] = 0;
  char* lastSlash = strrchr(sysname, '/');
  if (lastSlash == nullptr) {
    MY_LOGE("Invalid sysfs device path: %s", sysname);
    return {};
  }
  auto devname = std::string("/dev/") + (lastSlash + 1);
  return devname;
}


/******************************************************************************
 *
 ******************************************************************************/
bool
MediaLink::
isEqual(uint32_t sourcePadIndex, uint32_t sinkPadIndex) const {
  return (mLinkDesc->source.index == sourcePadIndex)
      && (mLinkDesc->sink.index == sinkPadIndex);
}

int
MediaLink::
enable(bool enable) {
  if (!isMutable()) {
    MY_LOGW("Immutable media link can't be changed");
    return -EPERM;
  }

  if (enable) {
    mFlags |= MEDIA_LNK_FL_ENABLED;
  } else {
    mFlags &= ~MEDIA_LNK_FL_ENABLED;
  }

  return 0;
}

auto
MediaLink::
copyLinkDesc() const -> struct media_link_desc {
  struct media_link_desc desc = *mLinkDesc;
  desc.flags = mFlags;
  return desc;
}


/******************************************************************************
 *
 ******************************************************************************/
void MediaTopology::dumpState(NSCam::IPrinter* printer, int8_t detail) const {
  printer->printFormatLine(
      "<<MediaTopology>> \'%s\'"
      " MediaEntity[%zu] media_entity_desc[%zu] media_link_desc[%zu]",
      mName.c_str(),
      mEntities.size(),
      mEntityDescriptors.size(),
      mLinkDescriptors.size());

  if (detail == 'V') {
    printer->printFormatLine(
        "MediaEntity[%zu]",
        mEntities.size());
    for (const auto&[name, entity] : mEntities) {
      entity->dumpState(printer);
    }

    printer->printFormatLine(
        "media_entity_desc[%zu]",
        mEntityDescriptors.size());
    for (const auto& x : mEntityDescriptors) {
      printer->printFormatLine("%s", ::toString(x).c_str());
    }

    printer->printFormatLine(
        "media_link_desc[%zu]",
        mLinkDescriptors.size());
    for (const auto& x : mLinkDescriptors) {
      printer->printFormatLine("%s", ::toString(x).c_str());
    }
  }
}


};  // namespace mc
};  // namespace NSImgStream
};  // namespace NSCam
