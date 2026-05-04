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
 * MediaTek Inc. (C) 2016. All rights reserved.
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

#include <p2g/wrapper/ImgStreamCtrlMetaUtil.h>
#include <p2g/wrapper/Wrapper.h>

#include <utility>
#include <memory>

#include "../DebugControl.h"
#define PIPE_CLASS_TAG "ImgStream_CtrlMetaUtil"
#define PIPE_TRACE TRACE_IMGSTEAM_CTRLMETA
#include "fpipe/PipeLog.h"
CAM_ULOG_DECLARE_MODULE_ID(MOD_P2G_P2GMGR);

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace P2G {

ImgStreamCtrlMetaUtil::~ImgStreamCtrlMetaUtil() {
  clear();
}

bool ImgStreamCtrlMetaUtil::config(const CtrlMeta_Config& cfg) {
  int usage = (mcam::eBUFFER_USAGE_SW_READ_OFTEN |
                mcam::eBUFFER_USAGE_SW_WRITE_OFTEN);
  auto allocBuf = [&]() -> std::shared_ptr<IImageBuffer> {
    mcam::IImageBufferAllocator::ImgParam imgParam =
      mcam::IImageBufferAllocator::ImgParam::getBlobParam(
        sizeof(imgsys_control_meta), usage);
    imgParam.dmaAddrEarlyMap = (mcam::eImgsysEarlyMap);
    return mcam::IImageBufferAllocator::alloc(
              LOG_TAG, "ctrlBuf", imgParam);
  };

  auto setCtrl = [&](const MappingKey& key) {
    std::shared_ptr<IImageBuffer> buf = allocBuf();
    if (!buf) {
      MY_LOGF("failed to alloc ctrl buffer");
    } else {
      buf->lockBuf("imgstream_ctrlmeta", usage);
      imgsys_control_meta* ctrl =
          reinterpret_cast<imgsys_control_meta*>(buf->getBufVA(0));
      memset(&ctrl->top, 0, sizeof(ctrl->top));
      auto& skip = ctrl->top.common.skip;
      skip.isCtrlCache = std::get<0>(key) ? 1 : 0;
      skip.isByScenario = std::get<1>(key) ? 1 : 0;
      skip.sensorIndex = std::get<2>(key);
      ctrl->top.common.mcnr.enqueSequentially = cfg.mSeqEnque;
      ctrl->top.wpe.eis_cost_enable = std::get<3>(key) ? 1 : 0;
    }
    mMap.insert(std::make_pair(key, buf));
  };

  // set ctrl metadata for p2 driver
  clear();
  for (const auto& sensorId : cfg.mSensorIds) {
    uint8_t sid = static_cast<uint8_t>(sensorId.u32());
    setCtrl(std::tuple(true, true, sid, true));
    setCtrl(std::tuple(true, false, sid, true));
    setCtrl(std::tuple(false, false, sid, true));
    setCtrl(std::tuple(true, true, sid, false));
    setCtrl(std::tuple(true, false, sid, false));
    setCtrl(std::tuple(false, false, sid, false));
  }
  return true;
}

void ImgStreamCtrlMetaUtil::clear() {
  for (auto& item : mMap) {
    if (item.second) {
      item.second->unlockBuf("imgstream_ctrlmeta");
    }
  }
  mMap.clear();
}

std::shared_ptr<IImageBuffer> ImgStreamCtrlMetaUtil::getCtrl(
    const Key_IsCtrlCache& isCtrlCache,
    const Key_IsBS& isBS,
    const Key_SensorIndex& sensorId,
    const Key_IsEisCost& isEisCost) {
  auto key = std::make_tuple(
    isCtrlCache, isCtrlCache && isBS, sensorId, isEisCost);
  if (mMap.count(key) <= 0) {
    MY_LOGF("key{%d,%d,%u,%d} is not valid",
      isCtrlCache, isBS, sensorId, isEisCost);
    return nullptr;
  }
  return mMap.at(key);
}

}  // namespace P2G
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam
