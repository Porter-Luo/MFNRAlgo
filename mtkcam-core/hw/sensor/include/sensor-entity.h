// Copyright (c) 2020 MediaTek Inc.
#ifndef HW_SENSOR_INCLUDE_SENSOR_ENTITY_H_
#define HW_SENSOR_INCLUDE_SENSOR_ENTITY_H_

#include <linux/media.h>
#include <vector>

#include "kernel-headers/imgsensor-user_vnd.h"

#define MEDIA_DRVNAME "mtk-cam"
#define MEDIA_DEVPATH_MAXSIZE 32
#define MEDIA_DEVPATH_MAXCNT 10

#define SENSOR_DEVPATH_MAXSIZE 64
#define SENSOR_DRVNAME_MAXSIZE 64
#define SENSOR_ENTNAME_MAXSIZE 64
#define SENSOR_ENTITY_NAME_PREFIX "sensor"

struct sensor_entity_info {
  int idx;
  __u32 entity_id;
  __u16 num_of_pads;
  __u16 num_of_links;
  struct media_pad_desc* pads;
  struct media_link_desc* links;
  char devpath[SENSOR_DEVPATH_MAXSIZE];
  char entname[SENSOR_ENTNAME_MAXSIZE];
  struct mtk_sensor_info drv_info;

  sensor_entity_info();
  sensor_entity_info(sensor_entity_info &&other);
  ~sensor_entity_info();
};

const std::vector<struct sensor_entity_info>* sensor_entity_get_list();
const struct sensor_entity_info* sensor_entity_get_info_by_idx(int idx);

#endif  // HW_SENSOR_INCLUDE_SENSOR_ENTITY_H_
