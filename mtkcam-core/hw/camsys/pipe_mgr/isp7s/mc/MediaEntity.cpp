/*
 * Copyright (C) 2014-2017 Intel Corporation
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

#define LOG_TAG "MtkCam/MediaEntity"

#include <mc/MediaEntity.h>
#include <mc/v4l2_device/common.h>

#include <fcntl.h>
#include <string.h>
#include <unistd.h>

#include <sstream>

std::string linkmsg(const struct media_link_desc* link) {
  std::ostringstream ss;

  ss << "src " << link->source.entity << ":" << link->source.index
      << " --> sink " << link->sink.entity << ":" << link->sink.index;

  ss << " (";
  ss << (link->flags & MEDIA_LNK_FL_ENABLED ? "enabled" : "disabled");
  ss << (link->flags & MEDIA_LNK_FL_IMMUTABLE ? " immutable" : "");
  ss << (link->flags & MEDIA_LNK_FL_DYNAMIC ? " dynamic" : "");
  ss << ")";

  return ss.str();
}

MediaEntity::MediaEntity(struct media_entity_desc& entity,
                         struct media_link_desc* links,
                         struct media_pad_desc* pads)
    : mInfo(entity), mDevice(nullptr) {
  VLOGV("%s, id: %d", entity.name, entity.id);
  mLinks.reserve(entity.links);
  mPads.reserve(entity.pads);

  if (links != nullptr) {
    mLinks.insert(mLinks.end(), links, links + entity.links);

    for (int i = 0; i < entity.links; i++)
      VLOGV("link %d: %s", i, linkmsg(links + i).c_str());
  }

  if (pads != nullptr) {
    mPads.insert(mPads.end(), pads, pads + entity.pads);

    // for (int i = 0; i < entity.pads; i++) {
    //   VLOGV("pad %d (%s)", pads[i].index,
    //       (pads[i].flags & MEDIA_PAD_FL_SINK) ? "SINK" : "SOURCE");
    // }
  }
}

MediaEntity::~MediaEntity() {
}

int MediaEntity::getDevice(std::shared_ptr<V4L2Device>& device) {
  int status = 0;

  if (mDevice == nullptr || !mDevice->IsOpened())
    status = openDevice(mDevice);

  device = status < 0 ? nullptr : mDevice;
  return status;
}

std::string MediaEntity::getDevName() const {
  int major = mInfo.v4l.major;
  int minor = mInfo.v4l.minor;
  char sysname[1024];
  int ret = 0;

  std::ostringstream ss;
  ss << "/sys/dev/char/" << major << ":" << minor;

  ret = readlink(ss.str().c_str(), sysname, sizeof(sysname));
  if ((ret < 0) || (ret >= 1024)) {
    VLOGE("Unable to find device node: %s", ss.str().c_str());
    return {};
  }
  sysname[ret] = 0;
  char* lastSlash = strrchr(sysname, '/');
  if (lastSlash == nullptr) {
    VLOGE("Invalid sysfs device path: %s", sysname);
    return {};
  }

  auto devname = std::string("/dev/") + (lastSlash + 1);
  return devname;
}

int MediaEntity::openDevice(std::shared_ptr<V4L2Device>& device) {
  auto devname = getDevName();
  if (devname.empty()) {
    VLOGE("Unable to get devname for major:minor %d:%d",
         mInfo.v4l.major, mInfo.v4l.minor);
    return -ENODEV;
  }

  VLOGV("major:minor %d:%d dev: %s",
       mInfo.v4l.major, mInfo.v4l.minor, devname.c_str());

  if (mInfo.type == MEDIA_ENT_T_DEVNODE_V4L) {
    device = std::static_pointer_cast<V4L2Device>(
        std::make_shared<V4L2VideoNode>(devname));
  } else {
    device = std::static_pointer_cast<V4L2Device>(
        std::make_shared<V4L2Subdevice>(devname));
  }
  if (!device)
    return -ENOMEM;

  int status = device->Open(O_RDWR);
  if (status < 0) {
    VLOGE("Failed to open device %s", device->Name().c_str());
    device.reset();
  }

  return status;
}

void MediaEntity::updateLinks(const struct media_link_desc* links) {
  mLinks.clear();
  for (int i = 0; i < mInfo.links; i++) {
    VLOGD("link %d: %s", i, linkmsg(links + i).c_str());

    mLinks.push_back(links[i]);
  }
}

V4L2DeviceType MediaEntity::getType() {
  switch (mInfo.type) {
    case MEDIA_ENT_T_DEVNODE_V4L:
      return DEVICE_VIDEO;
      break;
    case MEDIA_ENT_T_V4L2_SUBDEV:
      return SUBDEV_GENERIC;
      break;
    case MEDIA_ENT_T_V4L2_SUBDEV_SENSOR:
      return SUBDEV_SENSOR;
      break;
    case MEDIA_ENT_T_V4L2_SUBDEV_FLASH:
      return SUBDEV_FLASH;
      break;
    case MEDIA_ENT_T_V4L2_SUBDEV_LENS:
      return SUBDEV_LENS;
      break;
    default:
      VLOGE("Unknown media entity type: %d", mInfo.type);
      return UNKNOWN_TYPE;
  }
}
