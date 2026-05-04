/* Copyright Statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein is
 * confidential and proprietary to MediaTek Inc. and/or its licensors. Without
 * the prior written permission of MediaTek inc. and/or its licensors, any
 * reproduction, modification, use or disclosure of MediaTek Software, and
 * information contained herein, in whole or in part, shall be strictly
 * prohibited.
 *
 * MediaTek Inc. (C) 2010. All rights reserved.
 *
 * BY OPENING THIS FILE, RECEIVER HEREBY UNEQUIVOCALLY ACKNOWLEDGES AND AGREES
 * THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK SOFTWARE")
 * RECEIVED FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO RECEIVER
 * ON AN "AS-IS" BASIS ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL
 * WARRANTIES, EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE IMPLIED
 * WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE OR
 * NONINFRINGEMENT. NEITHER DOES MEDIATEK PROVIDE ANY WARRANTY WHATSOEVER WITH
 * RESPECT TO THE SOFTWARE OF ANY THIRD PARTY WHICH MAY BE USED BY,
 * INCORPORATED IN, OR SUPPLIED WITH THE MEDIATEK SOFTWARE, AND RECEIVER AGREES
 * TO LOOK ONLY TO SUCH THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO.
 * RECEIVER EXPRESSLY ACKNOWLEDGES THAT IT IS RECEIVER'S SOLE RESPONSIBILITY TO
 * OBTAIN FROM ANY THIRD PARTY ALL PROPER LICENSES CONTAINED IN MEDIATEK
 * SOFTWARE. MEDIATEK SHALL ALSO NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE
 * RELEASES MADE TO RECEIVER'S SPECIFICATION OR TO CONFORM TO A PARTICULAR
 * STANDARD OR OPEN FORUM. RECEIVER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S
 * ENTIRE AND CUMULATIVE LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE
 * RELEASED HEREUNDER WILL BE, AT MEDIATEK'S OPTION, TO REVISE OR REPLACE THE
 * MEDIATEK SOFTWARE AT ISSUE, OR REFUND ANY SOFTWARE LICENSE FEES OR SERVICE
 * CHARGE PAID BY RECEIVER TO MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 * The following software/firmware and/or related documentation ("MediaTek
 * Software") have been modified by MediaTek Inc. All revisions are subject to
 * any receiver's applicable license agreements with MediaTek Inc.
 */

#ifndef HW_IMGSTREAM_INC_DRV_COMMON_IMGS_LINUXTYPES_H_
#define HW_IMGSTREAM_INC_DRV_COMMON_IMGS_LINUXTYPES_H_

#include <linux/media.h>
#include <linux/videodev2.h>

#include <sys/timerfd.h>
#include <time.h>

#include <cstdint>
#include <iomanip>
#include <ios>
#include <sstream>
#include <string>


//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
// Linux System API
// defined in <sys/XXX.h>
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

static inline std::string toString(const struct timespec& o) {
  std::ostringstream oss;
  oss << o.tv_sec << '.' << o.tv_nsec;
  return oss.str();
}

static inline std::string toString(const struct itimerspec& o) {
  std::ostringstream oss;
  oss << '{';
  oss << " .it_interval=" << ::toString(o.it_interval);
  oss << " .it_value=" << ::toString(o.it_value);
  oss << " }";
  return oss.str();
}


//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
// Media Controller API
// defined in <linux/media.h>
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

static inline std::string toString(const struct media_device_info& o) {
  std::ostringstream oss;
  oss << "{";
  oss << " .driver=" << o.driver;
  oss << " .model=" << o.model;
  if (o.serial[0])
    oss << " .serial=" << o.serial;
  if (o.bus_info[0])
    oss << " .bus_info=" << o.bus_info;

  oss << std::hex << std::showbase;
  oss << " .media_version=" << o.media_version;
  if (o.hw_revision)
    oss << " .hw_revision=" << o.hw_revision;
  oss << " .driver_version=" << o.driver_version;

  oss << " }";
  return oss.str();
}

static inline std::string toString(const struct media_entity_desc& o) {
  std::ostringstream oss;
  oss << "{";
  oss << " .id=" << o.id;
  oss << " .name=" << o.name;

  oss << std::hex << std::showbase;
  oss << " .type=" << o.type;
  if (o.flags)
    oss << " .flags=" << o.flags;

  oss << std::dec;
  oss << " .pads=" << o.pads;
  oss << " .links=" << o.links;
  oss << " .dev.major=" << o.dev.major;
  oss << " .dev.minor=" << o.dev.minor;
  oss << " }";
  return oss.str();
}

static inline std::string toString(const struct media_pad_desc& o) {
  std::ostringstream oss;
  oss << "{";
  oss << " .entity=" << o.entity;
  oss << " .index=" << o.index;
  if (o.flags)
    oss << std::hex << std::showbase << " .flags=" << o.flags;
  oss << " }";
  return oss.str();
}

static inline std::string toString(const struct media_link_desc& o) {
  std::ostringstream oss;
  oss << "{";
  oss << " .source=" << toString(o.source);
  oss << " .sink=" << toString(o.sink);
  if (o.flags)
    oss << std::hex << std::showbase << " .flags=" << o.flags;
  oss << " }";
  return oss.str();
}

static inline std::string toString(const struct media_v2_entity& o) {
  std::ostringstream oss;
  oss << "{";
  oss << " .id=" << o.id;
  oss << " .name=" << o.name;

  oss << std::hex << std::showbase;
  oss << " .function=" << o.function;
  if (o.flags)
    oss << " .flags=" << o.flags;

  oss << " }";
  return oss.str();
}

static inline std::string toString(const struct media_v2_intf_devnode& o) {
  std::ostringstream oss;
  oss << "{";
  oss << " .major=" << o.major;
  oss << " .minor=" << o.minor;
  oss << " }";
  return oss.str();
}

static inline std::string toString(const struct media_v2_interface& o) {
  std::ostringstream oss;
  oss << "{";
  oss << " .id=" << o.id;

  oss << std::hex << std::showbase;
  oss << " .intf_type=" << o.intf_type;
  if (o.flags)
    oss << " .flags=" << o.flags;
  oss << " .devnode=" << toString(o.devnode);
  oss << " }";
  return oss.str();
}

static inline std::string toString(const struct media_v2_pad& o) {
  std::ostringstream oss;
  oss << "{";
  oss << " .id=" << o.id;
  oss << " .entity_id=" << o.entity_id;
  oss << std::hex << std::showbase;
  oss << " .flags=" << o.flags;
  oss << std::dec;
  oss << " .index=" << o.index;
  oss << " }";
  return oss.str();
}

static inline std::string toString(const struct media_v2_link& o) {
  std::ostringstream oss;
  oss << "{";
  oss << " .id=" << o.id;
  oss << " .source_id=" << o.source_id;
  oss << " .sink_id=" << o.sink_id;
  oss << std::hex << std::showbase;
  oss << " .flags=" << o.flags;
  oss << " }";
  return oss.str();
}

static inline std::string toString(const struct media_v2_topology& o) {
  std::ostringstream oss;
  oss << "{";
  oss << " .topology_version=" << o.topology_version;
  oss << " .num_entities=" << o.num_entities;
  oss << " .ptr_entities=" << reinterpret_cast<void*>(o.ptr_entities);
  oss << " .num_interfaces=" << o.num_interfaces;
  oss << " .ptr_interfaces=" << reinterpret_cast<void*>(o.ptr_interfaces);
  oss << " .num_pads=" << o.num_pads;
  oss << " .ptr_pads=" << reinterpret_cast<void*>(o.ptr_pads);
  oss << " .num_links=" << o.num_links;
  oss << " .ptr_links=" << reinterpret_cast<void*>(o.ptr_links);
  oss << " }";
  return oss.str();
}


//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
// V4L2 API
// defined in <linux/videodev2.h>
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

static inline std::string toString(const struct v4l2_rect& o) {
  std::ostringstream oss;
  oss << '{';
  oss << " .l=" << o.left;
  oss << " .t=" << o.top;
  oss << " .w=" << o.width;
  oss << " .h=" << o.height;
  oss << " }";
  return oss.str();
}

static inline std::string toString(const struct v4l2_fract& o) {
  std::ostringstream oss;
  oss << '{';
  if (o.numerator != 0 || o.denominator != 0) {
    oss << " .numerator=" << o.numerator;
    oss << " .denominator=" << o.denominator;
  } else {
    oss << " 0/0";
  }
  oss << " }";
  return oss.str();
}


#endif  // HW_IMGSTREAM_INC_DRV_COMMON_IMGS_LINUXTYPES_H_
