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
#ifndef INCLUDE_MTKCAM_CORE_PIPELINE_UTILS_STREAMINFO_METASTREAMINFO_H_
#define INCLUDE_MTKCAM_CORE_PIPELINE_UTILS_STREAMINFO_METASTREAMINFO_H_
//
#include "BaseStreamInfoImp.h"
#include <mtkcam-interfaces/pipeline/stream/IStreamInfo.h>
#include <mtkcam-interfaces/pipeline/stream/IStreamInfoBuilder.h>
//
#include <string>
#include <utility>
#include <memory>

/******************************************************************************
 *
 ******************************************************************************/
namespace NSCam {
namespace v3 {
namespace Utils {

class MetaStreamInfoBuilder;

/**
 * metadata stream info.
 */
class MetaStreamInfo : public IMetaStreamInfo {
  friend MetaStreamInfoBuilder;

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Implementations.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 protected:  ////
  struct Data : public CommonStreamInfoImplData {};
  Data mData;

 public:  ////    Instantiation.
  MetaStreamInfo() = default;
  MetaStreamInfo(char const* streamName,
                 StreamId_T streamId,
                 uint32_t streamType,
                 size_t maxBufNum,
                 size_t minInitBufNum = 0,
                 int sensorId = -1);

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  IStreamInfo Interface.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:  ////    Attributes.
  virtual auto getStreamName() const -> char const*;

  virtual auto getStreamId() const -> StreamId_T;

  virtual auto getStreamType() const -> uint32_t;

  virtual auto getMaxBufNum() const -> size_t;

  virtual auto setMaxBufNum(size_t count) -> void;

  virtual auto getMinInitBufNum() const -> size_t;

  auto toString() const -> std::string override;

  auto getPhysicalCameraId() const -> int override;
};

/**
 * meta stream info builder.
 */
class MetaStreamInfoBuilder : public virtual NSCam::v3::IMetaStreamInfoBuilder {
 protected:  ////    Data Members.
  MetaStreamInfo::Data mData;

 public:
  auto build() const -> std::shared_ptr<IMetaStreamInfo> override;

 public:
  auto setStreamName(std::string&& name) -> void override {
    mData.mStreamName = std::move(name);
  }

  auto setStreamId(StreamId_T streamId) -> void override {
    mData.mStreamId = streamId;
  }

  auto setStreamType(uint32_t streamType) -> void override {
    mData.mStreamType = streamType;
  }

  auto setMaxBufNum(size_t maxBufNum) -> void override {
    mData.mMaxBufNum = maxBufNum;
  }

  auto setMinInitBufNum(size_t minInitBufNum) -> void override {
    mData.mMinInitBufNum = minInitBufNum;
  }

  auto setPhysicalCameraId(int id) -> void override {
    mData.mPhysicalCameraId = id;
  }
};

/******************************************************************************
 *
 ******************************************************************************/
};      // namespace Utils
};      // namespace v3
};      // namespace NSCam
#endif  // INCLUDE_MTKCAM_CORE_PIPELINE_UTILS_STREAMINFO_METASTREAMINFO_H_
