// Copyright (c) 2020 MediaTek Inc.
#include <linux/media.h>
#include <linux/types.h>
#include <linux/v4l2-mediabus.h>
#include <linux/v4l2-subdev.h>
#include <linux/videodev2.h>

#include <errno.h>
#include <fcntl.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <unistd.h>
#include <vector>
#include <utility>

#include "kernel-headers/imgsensor-user_vnd.h"
#include "kernel-headers/kd_imgsensor_define_v4l2_vnd.h"
#include "include/sensor-entity.h"

sensor_entity_info::sensor_entity_info()
    : idx(0)
    , entity_id(0)
    , num_of_pads(0)
    , num_of_links(0)
    , pads(nullptr)
    , links(nullptr)
    , devpath("")
    , entname("") {
    ::memset(&drv_info, 0, sizeof(mtk_sensor_info));
}

sensor_entity_info::sensor_entity_info(sensor_entity_info &&other)
    : idx(other.idx)
    , entity_id(other.entity_id)
    , num_of_pads(other.num_of_pads)
    , num_of_links(other.num_of_links)
    , pads(other.pads)
    , links(other.links) {
    if (::snprintf(devpath, sizeof(devpath), "%s", other.devpath) < 0)
      devpath[0] = '\0';
    if (::snprintf(entname, sizeof(entname), "%s", other.entname) < 0)
      entname[0] = '\0';
    ::memcpy(&drv_info, &other.drv_info, sizeof(mtk_sensor_info));
    other.pads = nullptr;
    other.links = nullptr;
}

sensor_entity_info::~sensor_entity_info() {
  if (pads) {
    delete [] pads;
    pads = nullptr;
  }
  if (links) {
    delete [] links;
    links = nullptr;
  }
}

static std::vector<struct sensor_entity_info> sensor_list;

static int search_media(struct media_device_info* dev_info) {
  int i, ret, fd;
  char devpath[MEDIA_DEVPATH_MAXSIZE];

  fd = -1;

  /* find target media device */
  for (i = 0; i < MEDIA_DEVPATH_MAXCNT; i++) {
    if (snprintf(devpath, sizeof(devpath), "/dev/media%d", i) < 0)
      continue;
    fd = open(devpath, O_RDWR);
    if (fd < 0)
      continue;
    memset(dev_info, 0, sizeof(*dev_info));
    ret = ioctl(fd, MEDIA_IOC_DEVICE_INFO, dev_info);
    if (ret < 0) {
      close(fd);
      fd = -1;
      continue;
    }
    if (!strcmp(dev_info->driver, MEDIA_DRVNAME)) {
      break;
    }
    close(fd);
    fd = -1;
  }

  return fd;
}

static int get_devpath_by_sysfs(int major,
                                int minor,
                                char* devpath,
                                int devpath_maxsize) {
  int ret;
  char sysname[32];
  char target[256];
  char* p = NULL;

  ret = snprintf(sysname, sizeof(sysname), "/sys/dev/char/%u:%u", major, minor);
  if (ret < 0)
    return -1;
  ret = readlink(sysname, target, sizeof(target) - 1);
  if (ret >= 0 && ret < 256) {
    target[(unsigned int)ret] = '\0';
    p = strrchr(target, '/');
  }

  if (p != NULL) {
    if (snprintf(devpath, devpath_maxsize, "/dev/%s", p + 1) < 0)
      return -1;
  }

  return 0;
}

static int get_drv_info(struct sensor_entity_info* info) {
  int fd, ret;

  fd = open(info->devpath, O_RDWR);
  if (fd < 0)
    return -ENODEV;

  ret = ioctl(fd, VIDIOC_MTK_G_SENSOR_INFO, &info->drv_info);
  if (ret) {
    close(fd);
    return ret;
  }

  close(fd);

  return 0;
}

static int add_sensor_info(int fd, struct media_entity_desc* desc) {
  int ret;
  struct sensor_entity_info info;
  struct media_links_enum links_enum;

  ret = get_devpath_by_sysfs(desc->v4l.major, desc->v4l.minor, info.devpath,
                             sizeof(info.devpath));
  if (ret) {
    return ret;
  }

  ret = get_drv_info(&info);
  if (ret) {
    return ret;
  }

  ret = sscanf(desc->name, SENSOR_ENTITY_NAME_PREFIX "%d", &info.idx);
  if (ret != 1)
    return -EFAULT;

  info.entity_id = desc->id;
  info.num_of_pads = desc->pads;
  info.num_of_links = desc->links;
  info.pads = new struct media_pad_desc[desc->pads];
  info.links = new struct media_link_desc[desc->links];

  if (!info.pads || !info.links) {
    if (info.pads) {
      delete [] info.pads;
      info.pads = nullptr;
    }
    if (info.links) {
      delete [] info.links;
      info.links = nullptr;
    }
    return -ENOMEM;
  }

  links_enum.entity = info.entity_id;
  links_enum.pads = info.pads;
  links_enum.links = info.links;
  if (sizeof(desc->name) <= sizeof(info.entname))
    memcpy(info.entname, desc->name, sizeof(desc->name));

  ret = ioctl(fd, MEDIA_IOC_ENUM_LINKS, &links_enum);
  if (ret) {
    if (info.pads) {
      delete [] info.pads;
      info.pads = nullptr;
    }
    if (info.links) {
      delete [] info.links;
      info.links = nullptr;
    }
    return ret;
  }

  sensor_list.emplace_back(std::move(info));

  return 0;
}

static int init_sensor_list(void) {
  int ret, fd, id;
  struct media_entity_desc desc;
  struct media_device_info dev_info;

  fd = search_media(&dev_info);
  if (fd < 0) {
    return -1;
  }

  for (id = 0;; id = desc.id) {
    memset(&desc, 0, sizeof(desc));
    desc.id = id | MEDIA_ENT_ID_FLAG_NEXT;
    ret = ioctl(fd, MEDIA_IOC_ENUM_ENTITIES, &desc);
    if (ret < 0)
      break;
    if (desc.type == MEDIA_ENT_T_V4L2_SUBDEV_SENSOR) {
      ret = add_sensor_info(fd, &desc);
      if (ret) {
        close(fd);
        return ret;
      }
    }
  }

  close(fd);

  return 0;
}

const std::vector<struct sensor_entity_info>* sensor_entity_get_list() {
  if (sensor_list.empty())
    init_sensor_list();

  return &sensor_list;
}

const struct sensor_entity_info* sensor_entity_get_info_by_idx(int idx) {
  unsigned int i;

  if (sensor_list.empty())
    init_sensor_list();

  for (i = 0; i < sensor_list.size(); i++) {
    if (sensor_list[i].idx == idx) {
      return &sensor_list[i];
    }
  }

  return NULL;
}
