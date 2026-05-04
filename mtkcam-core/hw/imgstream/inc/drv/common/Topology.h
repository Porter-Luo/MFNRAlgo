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

#ifndef HW_IMGSTREAM_INC_DRV_COMMON_TOPOLOGY_H_
#define HW_IMGSTREAM_INC_DRV_COMMON_TOPOLOGY_H_

#include <iomanip>
#include <ios>
#include <sstream>
#include <string>
#include <vector>

/******************************************************************************
 *
 ******************************************************************************/
typedef struct PortDesc {
  const char* port_name;
  int port_index;
  const char* device_name;
  bool input_type;
  bool single_device;
  bool ctrl_meta;
} PortDesc;

static inline std::string toString(const PortDesc& o) {
  std::ostringstream oss;
  oss << '{';

#if 0
  if (auto s = o.port_name) {
    oss << " " << s;
  }
  oss << '(' << std::hex << o.port_index << ')';

  if (auto s = o.device_name) {
    oss << " " << s;
  }
#else
  if (auto s = o.port_name) {
    oss << " .port_name=" << s;
  }
  oss << '(' << std::hex << o.port_index << ')';

  if (auto s = o.device_name) {
    oss << " .device_name=" << s;
  }
#endif

  if (o.single_device) {
    oss << " .single_device";
  }
  if (o.ctrl_meta) {
    oss << " .ctrl_meta";
  }
  oss << " }";
  return oss.str();
}

/******************************************************************************
 *
 ******************************************************************************/
typedef struct LinkDesc {
  const char* source_name;
  int source_index;
  const char* sink_name;
  int sink_index;
} LinkDesc;

static inline std::string toString(const LinkDesc& o) {
  std::ostringstream oss;
  if (auto s = o.source_name) {
    oss << s;
  }
  oss << '(' << std::hex << o.source_index << ')';
  oss << '-';
  if (auto s = o.sink_name) {
    oss << s;
  }
  oss << '(' << std::hex << o.sink_index << ')';
  return oss.str();
}

/******************************************************************************
 *
 ******************************************************************************/
typedef struct SceneDesc {
  const char* scene_name;
  const char* device_name;
  int port_count;
  const PortDesc* scene_ports;
  int link_count;
  const LinkDesc* scene_links;
} SceneDesc;

static inline std::string toString(const SceneDesc& o) {
  std::ostringstream oss;
  oss << '{';
  if (auto s = o.scene_name) {
    oss << " .scene_name=" << s;
  }
  if (auto s = o.device_name) {
    oss << " .device_name=" << s;
  }
  if (o.port_count && o.scene_ports) {
    oss << " .scene_ports[" << o.port_count << "]={";
    for (int i = 0; i < o.port_count; i++) {
      auto const& port = o.scene_ports[i];
      oss << ' ' << toString(port);
    }
    oss << " }";
  }
  if (o.link_count && o.scene_links) {
    oss << " .scene_links[" << o.link_count << "]={";
    for (int i = 0; i < o.link_count; i++) {
      auto const& link = o.scene_links[i];
      oss << ' ' << toString(link);
    }
    oss << " }";
  }
  oss << " }";
  return oss.str();
}

/******************************************************************************
 *
 ******************************************************************************/
typedef struct PipeDesc {
  int scene_count;
  const SceneDesc* pipe_scenes;
} PipeDesc;

static inline std::string toString(const PipeDesc& o) {
  std::ostringstream oss;
  oss << '{';
  if (o.scene_count && o.pipe_scenes) {
    oss << " .pipe_scenes[" << o.scene_count << "]={";
    for (int i = 0; i < o.scene_count; i++) {
      auto const& scene = o.pipe_scenes[i];
      oss << ' ' << toString(scene);
    }
    oss << " }";
  }
  oss << " }";
  return oss.str();
}

namespace NSCam {
namespace NSImgStream {

/******************************************************************************
 *
 ******************************************************************************/
void registerPlatformTopology(
    const std::vector<PortDesc>* ports,
    const std::vector<LinkDesc>* links);
#define REGISTER_PLATFORM_TOPOLOGY(ports, links)                              \
  static bool registry_platform_topology = []() {                             \
    NSCam::NSImgStream::registerPlatformTopology(&ports, &links);             \
    return true;                                                              \
  }();

/******************************************************************************
 *
 ******************************************************************************/
void registerPipeDesc(const char* name, const PipeDesc* pipeDesc);
#define REGISTER_PIPEDESC(name, pipeDesc)                                     \
  static bool registry_pipedesc_##name = []() {                               \
    NSCam::NSImgStream::registerPipeDesc(#name, pipeDesc);                    \
    return true;                                                              \
  }();

};  // namespace NSImgStream
};  // namespace NSCam

#endif  // HW_IMGSTREAM_INC_DRV_COMMON_TOPOLOGY_H_
