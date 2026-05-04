/* Copyright Statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein
 * is confidential and proprietary to MediaTek Inc. and/or its licensors.
 * Without the prior written permission of MediaTek inc. and/or its licensors,
 * any reproduction, modification, use or disclosure of MediaTek Software,
 * and information contained herein, in whole or in part, shall be strictly
 * prohibited.
 */
/* MediaTek Inc. (C) 2020. All rights reserved.
 *
 * BY OPENING THIS FILE, RECEIVER HEREBY UNEQUIVOCALLY ACKNOWLEDGES AND AGREES
 * THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK SOFTWARE")
 * RECEIVED FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO RECEIVER ON
 * AN "AS-IS" BASIS ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL WARRANTIES,
 * EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE IMPLIED WARRANTIES OF
 * MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE OR NONINFRINGEMENT.
 * NEITHER DOES MEDIATEK PROVIDE ANY WARRANTY WHATSOEVER WITH RESPECT TO THE
 * SOFTWARE OF ANY THIRD PARTY WHICH MAY BE USED BY, INCORPORATED IN, OR
 * SUPPLIED WITH THE MEDIATEK SOFTWARE, AND RECEIVER AGREES TO LOOK ONLY TO SUCH
 * THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO. RECEIVER EXPRESSLY
 * ACKNOWLEDGES THAT IT IS RECEIVER'S SOLE RESPONSIBILITY TO OBTAIN FROM ANY
 * THIRD PARTY ALL PROPER LICENSES CONTAINED IN MEDIATEK SOFTWARE. MEDIATEK
 * SHALL ALSO NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE RELEASES MADE TO
 * RECEIVER'S SPECIFICATION OR TO CONFORM TO A PARTICULAR STANDARD OR OPEN
 * FORUM. RECEIVER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND
 * CUMULATIVE LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER
 * WILL BE, AT MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT
 * ISSUE, OR REFUND ANY SOFTWARE LICENSE FEES OR SERVICE CHARGE PAID BY RECEIVER
 * TO MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 * The following software/firmware and/or related documentation ("MediaTek
 * Software") have been modified by MediaTek Inc. All revisions are subject to
 * any receiver's applicable license agreements with MediaTek Inc.
 */

#ifndef PIPELINE_HWNODE_HWSTREAMINFOBUILDERIMPL_H_
#define PIPELINE_HWNODE_HWSTREAMINFOBUILDERIMPL_H_
//
#include <mtkcam-interfaces/pipeline/hwnode/HwStreamInfoBuilder.h>
//
#include <memory>
#include <string>
#include <tuple>
#include <utility>
//
#include "mtkcam-core/pipeline/utils/streaminfo/ImageStreamInfo.h"
#include "mtkcam-core/pipeline/utils/streaminfo/MetaStreamInfo.h"
#include "mtkcam-interfaces/pipeline/pipeline/Types.h"

/******************************************************************************
 *
 ******************************************************************************/
namespace NSCam {
namespace v3 {
namespace pipeline {
namespace HwStreamInfoBuilder {

/**
 * pass1 meta stream info builder.
 */
class P1NodeMetaStreamInfoBuilder
    : public P1Node::IMetaStreamInfoBuilderT,
      public NSCam::v3::Utils::MetaStreamInfoBuilder {
 public:  ////    Definitions.
  using MakeParams = P1Node::MakeParams;

 protected:
  size_t mSensorId = 0;
  SecureInfo mSecureInfo;

 public:
  explicit P1NodeMetaStreamInfoBuilder(MakeParams const& arg)
      : mSensorId(arg.sensorId), mSecureInfo(arg.secureInfo) {}

 public:  ////    IMetaStreamInfoBuilderT
  auto setP1HalMetaControl_Default() -> void override;
  auto setP1HalMetaDynamic_Default() -> void override;
  auto setP1AppMetaDynamic_Default() -> void override;
  auto setP1EarlyHalMetaDynamic_Default() -> void override;
};

/**
 * pass1 image stream info builder.
 */
class P1NodeImageStreamInfoBuilder
    : public P1Node::IImageStreamInfoBuilderT,
      public NSCam::v3::Utils::ImageStreamInfoBuilder {
 public:  ////    Definitions.
  using MakeParams = P1Node::MakeParams;

 protected:
  uint32_t mSensorId = 0;
  SecureInfo mSecureInfo;

  void* mPluginQueryParam = nullptr;

 public:
  explicit P1NodeImageStreamInfoBuilder(MakeParams const& arg);

 public:
  static auto queryMinBufNum(char const* name) -> int32_t;
  static auto queryBaseBufNum(char const* name) -> int32_t;

 public:  ////    IImageStreamInfoBuilderT
  auto setPluginQueryParam(void* param) -> void override;

  auto setP1Imgo_Default(
      MUINT64 configTimestamp,
      StreamId_T id,
      std::tuple<MSize, int, BufPlanes>const& defaultSetting,
      size_t bufferSize,
      size_t batchNum,
      std::string* stringPrefix = nullptr) -> void override;

  auto setP1Yuvo_Default(
      MUINT64 configTimestamp,
      StreamId_T id,
      std::tuple<MSize, int, BufPlanes>const& defaultSetting,
      size_t bufferSize,
      size_t batchNum) -> void override;

  auto setP1Stt_Default(
      StreamId_T id,
      std::tuple<MSize, int, BufPlanes>const& setting) -> void override;

  auto setP1Rsso_Default(
      StreamId_T id,
      std::tuple<MSize, int, BufPlanes>const& setting,
      size_t bufferSize,
      size_t batchNum) -> void override;

  auto setP1FDYuv_Default(
      StreamId_T id,
      std::tuple<MSize, int, BufPlanes>const& setting,
      size_t bufferSize) -> void override;

  auto setP1DepthY8_Default(
      StreamId_T id,
      std::tuple<MSize, int, BufPlanes,
      std::string>const& setting) -> void override;

  auto setP1AiTrackingYuv_Default(
      StreamId_T id,
      std::tuple<MSize, int, BufPlanes,
      std::string>const& setting) -> void override;

  auto setP1VainrRaw_Default(
      StreamId_T id,
      std::tuple<MSize, int, BufPlanes>const& setting,
      size_t bufferSize) -> void override;

  auto setPreISPYuv_Default(
      StreamId_T id,
      std::tuple<MSize, int, BufPlanes>const& setting) -> void override;

  auto setConsumerMaxBufNum_Default(std::string const& name,
                           size_t consumerMaxBufNum,
                           bool isCustomZoneStream = false) -> size_t override;

 protected:
  auto toBufPlanes(IImageStreamInfo::BufPlanes_t* bufPlanes,
                   size_t stride,
                   int imgFormat,
                   MSize const& imgSize) -> bool;
};

/******************************************************************************
 *
 ******************************************************************************/
};      // namespace HwStreamInfoBuilder
};      // namespace pipeline
};      // namespace v3
};      // namespace NSCam
#endif  // PIPELINE_HWNODE_HWSTREAMINFOBUILDERIMPL_H_
