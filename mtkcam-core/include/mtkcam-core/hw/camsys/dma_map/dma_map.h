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
 * MediaTek Inc. (C) 2020. All rights reserved.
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
#ifndef INCLUDE_MTKCAM_CORE_HW_CAMSYS_DMA_MAP_DMA_MAP_H_
#define INCLUDE_MTKCAM_CORE_HW_CAMSYS_DMA_MAP_DMA_MAP_H_

#include <stdint.h>
#include <unordered_map>

#include "mtkcam-interfaces/hw/camsys/pipe_mgr/PipeMgrDefs.h"
#include "mtkcam-interfaces/hw/camsys/P1_dma.h"
#include "mtkcam-core/hw/camsys/dma_map/private_dma.h"

namespace NSCam {
namespace camsys {
namespace p1dma {

inline NSCam::camsys::pipemgr::isp7::NodeId mapStreamPort(uint16_t stream) {
  extern const std::unordered_map<
    uint16_t, NSCam::camsys::pipemgr::isp7::NodeId>
    StreamPortMap;
  auto itr = StreamPortMap.find(stream);
  if (itr == StreamPortMap.end()) {
    return NSCam::camsys::pipemgr::isp7::NODE_ID_UNKNOWN;
  }
  return itr->second;
}

inline NSCam::camsys::pipemgr::isp7::NodeId mapPrivateDma(uint16_t stream) {
  extern const std::unordered_map<
    uint16_t, NSCam::camsys::pipemgr::isp7::NodeId>
    PrivateDmaMap;
  auto itr = PrivateDmaMap.find(stream);
  if (itr == PrivateDmaMap.end()) {
    return NSCam::camsys::pipemgr::isp7::NODE_ID_UNKNOWN;
  }
  return itr->second;
}

inline const char* getNodeIdName(uint16_t stream) {
  extern const std::unordered_map<uint16_t, const char*> NodeIdName;
  auto itr = NodeIdName.find(stream);
  if (itr == NodeIdName.end()) {
    return "UNKNOWN";
  }
  return itr->second;
}

extern bool isPureRawDeviceSupported();

}  // namespace p1dma
}  // namespace camsys
}  // namespace NSCam

#endif  // INCLUDE_MTKCAM_CORE_HW_CAMSYS_DMA_MAP_DMA_MAP_H_
