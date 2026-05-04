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
 * MediaTek Inc. (C) 2021. All rights reserved.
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

#ifndef PIPELINE_HWNODE_PREPROCNODE_ADAPTER_P1OFFLINE_P1OFFLINE_H_
#define PIPELINE_HWNODE_PREPROCNODE_ADAPTER_P1OFFLINE_P1OFFLINE_H_

#include <cstdint>
#include <cstddef>
#include <array>
#include <memory>
#include <unordered_map>
#include <mutex>
#include <condition_variable>

#include "mtkcam-core/pipeline/utils/PreProc/IPreProc.h"
#include "mtkcam-interfaces/utils/metadata/IMetadata.h"
#include "mtkcam-interfaces/utils/debug/Properties.h"
#include "mtkcam-core/hw/camsys/dma_map/dma_map.h"
#include "P1Stream.h"
#include "mtkcam-core/include/mtkcam-core/hw/camsys/cam_ctrl/ICamCtrl.h"

namespace NSCam {
namespace camsys {
namespace camctrl {
class ICamController;
class CamCtrlJob;
class ICamCtrlJobber;
}  // namespace camctrl
}  // namespace camsys
namespace v3 {
namespace pipeline {
namespace PreProc {

class P1Offline : public IPreProc,
                  public camsys::camctrl::ICamCtrlNotify {
 private:
  struct StreamData {
    bool isConfig = false;
    StreamId_T streamId;
    camsys::pipemgr::isp7::NodeId nodeId;
    MSize imgSize;
    MINT imgFormat;
    std::size_t stride;
    std::size_t bufCount;
  };
  struct RequestMeta {
    IMetadata postProcRes;
    IMetadata appRes;
    IMetadata halRes;
    IMetadata* pHalControl = nullptr;
  };

 public:
  std::int32_t init(const InitParam&) override;
  std::int32_t start() override;
  std::int32_t enque(std::uint32_t, const Request&) override;
  std::int32_t deque(std::uint32_t, Result&) { return 0; }
  std::int32_t stop() override;
  std::int32_t uninit() override;
  static std::uint16_t stream2P1DMA(StreamId_T streamId,
      IMAGE_STREAM imageStream, MINT imgFormat);
  // ICamCtrl
  void requestSubmission() { return; }
  void enqueSubmission(
    std::shared_ptr<camsys::camctrl::CamCtrlJob>&) { return; }
  void setupSubmission(
    std::shared_ptr<camsys::camctrl::CamCtrlJob>&) { return; }
  void replySubmission(
    const std::shared_ptr<camsys::camctrl::CamCtrlJob>&) { return; }
  void dropSubmission(
    std::shared_ptr<camsys::camctrl::ICamCtrlJobber>&) override;
  void dequeSubmission(
    std::shared_ptr<camsys::camctrl::ICamCtrlJobber>&) override;

 private:
  void setupJob(SensorId sensorId,
      const std::unordered_map<StreamId_T, MRect>& cropMap,
      const MSize& inputSize,
      IMAGE_STREAM imageStream, mcam::IImageBuffer* pImageBuffer,
      camsys::camctrl::CamCtrlJob& job);
  void setupImageStreamInfo(const IImageStreamInfo* streamInfo,
      IMAGE_STREAM imageStream, StreamData& streamData);

 private:
  std::shared_ptr<camsys::camctrl::ICamController> mpCamController;

  std::unordered_map<SensorId, std::array<StreamData,
    IMAGE_STREAM_NUM>> mImageStreamDataMap;
  std::unordered_map<std::uint32_t, RequestMeta> mReqMetaMap;
  mutable std::mutex mReqMetaQMtx;
  std::condition_variable mReqMetaMapCv;
  bool mEnableDump = Utils::Properties::property_get_int32(
      "vendor.debug.camera.preprocnode.p1offline.dump", 0) != 0;
  bool mIsApuDc = false;
  mutable std::mutex mStoppingMtx;
  bool mStopping = false;
  std::condition_variable mStoppingCv;
  IPreProcNotify* mpPreProcNotify = nullptr;
};

}  // namespace PreProc
}  // namespace pipeline
}  // namespace v3
}  // namespace NSCam

#endif  // PIPELINE_HWNODE_PREPROCNODE_ADAPTER_P1OFFLINE_P1OFFLINE_H_
