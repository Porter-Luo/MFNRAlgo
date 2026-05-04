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
 * MediaTek Inc. (C) 2022. All rights reserved.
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
#include <unordered_map>
#include <string>

#include "mtkcam-interfaces/feature/utils/P1PortSelector_custom.h"
#include "mtkcam-interfaces/hw/camsys/P1_dma.h"
#include "mtkcam-interfaces/utils/debug/Properties.h"
#if (SUPPORT_PORT_FLAG == 1)
#define P1_PORT_RULE_FLAG (1)
#else
#define P1_PORT_RULE_FLAG (0)
#endif

#define F0_SIZE_BOUNDARY MSize(3840, 2160)

using NSCam::camsys::p1dma::YUV_R1;
using NSCam::camsys::p1dma::YUV_R2;
using NSCam::camsys::p1dma::YUV_R3;
using NSCam::camsys::p1dma::YUV_R4;

namespace NSCam {
namespace Feature {
namespace P2Util {

uint16_t P1PortSelector_custom::queryStreamingP1DMAPort(MSize F0Size) {
  // currently only change on mt6985 mt6886 if custom selcet port rule
  static MINT32 flag = Utils::Properties::property_get_int32(
        "vendor.debug.p1.portrule.flag", 0);
  uint16_t defaultYuvDma = YUV_R1;
  if (P1_PORT_RULE_FLAG && flag && F0Size.w < F0_SIZE_BOUNDARY.w) {
    defaultYuvDma = YUV_R3;
  }
  return defaultYuvDma;
}

uint16_t P1PortSelector_custom::getCaptureYuvDefault() {
  // to return capture yuv port depending on platform
  uint16_t defaultCapYuvDma = YUV_R3;
  if (SUPPORT_PORT_FLAG == 1) {
    defaultCapYuvDma = YUV_R4;
  } else {
    defaultCapYuvDma = YUV_R3;
  }
  return defaultCapYuvDma;
}

std::unordered_map<uint32_t,
    std::unordered_map<P1PortSelector_custom::P1_PORT_USER, uint16_t>>
    P1PortSelector_custom::sensorUserPortTable {};

void P1PortSelector_custom::setSensorUserPortIntoTable(const uint32_t& sensorId,
    const P1_PORT_USER& user, const uint16_t& port) {
  sensorUserPortTable[sensorId][user] = port;
}

bool P1PortSelector_custom::getPortBySensorUserFromTable(
  const uint32_t& sensorId, const P1_PORT_USER& user, uint16_t& port) {
  if (sensorUserPortTable.find(sensorId) == sensorUserPortTable.end()) {
    return false;
  }
  if (sensorUserPortTable[sensorId].find(user) ==
      sensorUserPortTable[sensorId].end()) {
    return false;
  }
  port = sensorUserPortTable[sensorId][user];
  return true;
}

std::string P1PortSelector_custom::portToString(uint16_t port) {
  std::string str {"unknown"};
  switch (port) {
    case YUV_R1:
      str = "YUV_R1";
      break;
    case YUV_R2:
      str = "YUV_R2";
      break;
    case YUV_R3:
      str = "YUV_R3";
      break;
    case YUV_R4:
      str = "YUV_R4";
      break;
    default:
      str = "unknown";
      break;
  }
  return str;
}

}  // namespace P2Util
}  // namespace Feature
}  // namespace NSCam
