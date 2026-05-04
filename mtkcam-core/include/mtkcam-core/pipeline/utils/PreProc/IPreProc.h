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

#ifndef INCLUDE_MTKCAM_CORE_PIPELINE_UTILS_PREPROC_IPREPROC_H_
#define INCLUDE_MTKCAM_CORE_PIPELINE_UTILS_PREPROC_IPREPROC_H_

#include <array>
#include <memory>
#include <unordered_map>
#include <utility>
#include <vector>

#include "mtkcam-interfaces/pipeline/hwnode/PreProcStream.h"
#include "mtkcam-interfaces/pipeline/stream/StreamId.h"
#include "mtkcam-interfaces/utils/metadata/IMetadata.h"

namespace mcam {
class IImageBuffer;
}  // namespace mcam
namespace NSCam {
namespace v3 {
class IMetaStreamInfo;
class IImageStreamInfo;
namespace pipeline {
namespace PreProc {
class IPreProcNotify;

class IPreProc {
 public:
  enum pre_proc_type {
    P1_OFFLINE,
    EXTEND_RAW,
    NONE,
  };

  enum Status {
    OK = 0,
    FAIL,
  };

  struct InitParam {
    IMetadata appConfig;
    IMetadata halConfig;
    std::unordered_map<SensorId, std::array<std::shared_ptr<IImageStreamInfo>,
    IMAGE_STREAM_NUM>>& imageStreamInfoMap;
    const std::vector<int32_t>& sensorIdList;
    const std::unordered_map<int32_t, int32_t>& sensorModeMap;
    bool mNeedHistoryStt = false;
    IPreProcNotify* pPreProcNotify = nullptr;
  };

  struct Request {
    IMetadata* appControl = nullptr;
    IMetadata* halControl = nullptr;
    std::array<mcam::IImageBuffer*, IMAGE_STREAM_NUM> imageBufferArr{};
    const std::unordered_map<StreamId_T, MRect>& cropMap;
    int32_t sensorId = -1;
  };

  struct Result {
    Status status = FAIL;
    IMetadata* pAppRes = nullptr;
    IMetadata* pHalRes = nullptr;
  };

  static std::unique_ptr<IPreProc> createInstance(pre_proc_type type);
  virtual ~IPreProc() = default;
  virtual int32_t init(const InitParam&) = 0;
  virtual int32_t start() = 0;
  virtual int32_t enque(uint32_t frameNo, const Request&) = 0;
  virtual int32_t deque(uint32_t frameNo, Result&) = 0;
  virtual int32_t stop() = 0;
  virtual int32_t uninit() = 0;
};

/******************************************************************************
 *
 ******************************************************************************/
class IPreProcNotify {
 public:
  virtual ~IPreProcNotify() = default;

 public:
  virtual void dropTask(std::uint32_t frameNo) = 0;
  virtual void dequeTask(std::uint32_t frameNo, IPreProc::Result& result) = 0;
};

}  // namespace PreProc
}  // namespace pipeline
}  // namespace v3
}  // namespace NSCam
#endif  // INCLUDE_MTKCAM_CORE_PIPELINE_UTILS_PREPROC_IPREPROC_H_
