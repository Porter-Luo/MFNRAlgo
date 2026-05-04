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
#ifndef PIPELINE_HWNODE_P1_INCLUDE_P1NODESBUILDERIMP_H_
#define PIPELINE_HWNODE_P1_INCLUDE_P1NODESBUILDERIMP_H_

#include <memory>
#include <vector>
#include <set>
#include <unordered_map>

#include "mtkcam-interfaces/def/SensorMap.h"
#include "mtkcam-interfaces/pipeline/hwnode/IP1NodesBuilder.h"
#include "mtkcam-interfaces/pipeline/hwnode/P1Node.h"

namespace NSCam {
namespace camsys {
namespace camcoordinator {
struct P1ConfigureParams;
}  // namespace camcoordinator
}  // namespace camsys
namespace v3 {
namespace pipeline {
namespace NSP1Node {
class P1NodesBuilderImp : public NSCam::v3::pipeline::IP1NodesBuilder {
 public:
  P1NodesBuilderImp() : NSCam::v3::pipeline::IP1NodesBuilder() {}
  virtual ~P1NodesBuilderImp() = default;

/******************************************************************************
 * IP1NodesBuilder interfaces
 ******************************************************************************/
 public:
  /*
   * set p1node init parameters and common configure parameters.
   */
  auto setP1Node(
                  uint32_t const sensorId,
                  std::shared_ptr<P1Node> const& ptr)
                  -> void override;
  /*
   * set p1node init parameters and common configure parameters.
   */
  auto setSetting(
                uint32_t const sensorId,
                std::shared_ptr<PhysicalCamSetting> const& pPhysicalCamSetting,
                std::shared_ptr<StreamInfos> const& pStreamInfos)
                  -> void override;
  /*
   * set p1node init parameters and common configure parameters.
   */
  auto setGroupSetting(
                  std::shared_ptr<GroupSetting> const& pGroupSetting)
                  -> void override;

  /*
   * set sensor control handler.
   */
  auto setSensorControlHandler(
                  std::weak_ptr<sensorcontrol::ISensorControlHandler>
                      const& ptr)
                  -> void override;

  /*
   * set NodeCallbackToPipeline
   */
  auto setNodeCallBack(
                  std::weak_ptr<INodeCallbackToPipeline>
                      const& ptr)
                  -> void override;

  /*
   * get sensor list in builder.
   * (This function should be called after build funcion done.)
   */
  auto getSensorList(
                  std::vector<uint32_t>& sensorList) const
                  -> bool override;
  /*
   * get P1Node instance list.
   */
  auto build()
                  -> SensorMap<std::shared_ptr<Result>> override;

 private:
  static
  auto getBufNumFromMwStreamInfo(
                  std::shared_ptr<IImageStreamInfo> streamInfo)
                  -> uint32_t;

 private:
  auto isDataReady() -> bool;
  auto updateMetadata() -> void;
  auto setInitParams() -> bool;
  auto setMetaStreams() -> bool;
  auto setImgStreams() -> bool;
  auto setConfigureParams() -> bool;
  auto getAgentKey(
      const bool bDumpRaw) -> uint64_t;
  // help function to covert p1 configParams to cam coordinator format.
  auto convertToP1ConfigParams(
      const uint32_t sensorId,
      const P1Node::ConfigParams& configParams,
      const bool bDumpRaw,
      const bool bHasVhdrMultiRawStream,
      const camsys::camcoordinator::SensorFeature& sensorFeature)
      -> std::shared_ptr<camsys::camcoordinator::P1ConfigureParams>;
  auto setSeamlessParams(
      const uint32_t sensorId,
      const uint32_t scenarioId,
      const std::shared_ptr<camsys::camcoordinator::P1ConfigureParams>
          pP1ConfigureParams,
      const std::shared_ptr<PhysicalCamSetting> pPhyCamSetting,
      const bool bSeamless,
      const bool bDumpRaw,
      const bool bHasVhdrMultiRawStream,
      const camsys::camcoordinator::SensorFeature& sensorFeature)
      -> std::shared_ptr<camsys::camcoordinator::P1ConfigureParams>;

 private:  // utils
  auto add_meta_stream(
                  std::set<StreamId_T> &set,
                  std::shared_ptr<IMetaStreamInfo> &dst,
                  std::shared_ptr<IMetaStreamInfo> const& src)
                  -> void;
  auto add_meta_stream(
                  std::set<StreamId_T> &set,
                  std::vector<std::shared_ptr<IMetaStreamInfo>> &dst,
                  std::shared_ptr<IMetaStreamInfo> const& src)
                  -> void;
  auto add_image_stream(
                  std::set<StreamId_T> &set,
                  std::shared_ptr<IImageStreamInfo> &dst,
                  std::shared_ptr<IImageStreamInfo> const& src)
                  -> void;
  auto add_image_stream(
                  std::set<StreamId_T> &set,
                  std::vector<std::shared_ptr<IImageStreamInfo>> &dst,
                  std::shared_ptr<IImageStreamInfo> const& src)
                  -> void;
  auto add_image_stream(
                  std::set<StreamId_T> &set,
                  std::unordered_map<uint16_t,
                     std::shared_ptr<IImageStreamInfo>>  &dst,
                  std::shared_ptr<IImageStreamInfo> const& src)
                  -> void;

 private:
  std::weak_ptr<sensorcontrol::ISensorControlHandler> mwpSensorControlHandler;
  std::weak_ptr<INodeCallbackToPipeline> mwpNodeCallback;
  //
  std::shared_ptr<GroupSetting> mpGroupSetting;
  SensorMap<std::shared_ptr<PhysicalCamSetting>> mvPhysicalCamSetting;
  SensorMap<std::shared_ptr<StreamInfos>> mvStreamInfos;
  SensorMap<std::shared_ptr<Result>> mvP1ResultParams;
  SensorMap<std::shared_ptr<P1Node>> mvP1NodeList;
};

class BypassConfigDebugUtil {
 private:
  enum EnableStreams : uint32_t {
    IMGO = 0,  // 1
    YUVOR1,    // 2
    YUVOR2,    // 4
    ME,        // 8
    YUVOR3,    // 16
    FD,        // 32
    YUVOR4,    // 64
  };

 public:
  BypassConfigDebugUtil() = default;
  virtual ~BypassConfigDebugUtil() = default;

 public:
  auto removeUnavailableStreams(
      std::shared_ptr<camsys::camcoordinator::P1ConfigureParams> const& ptr)
      -> void;
};
};  // namespace NSP1Node
};  // namespace pipeline
};  // namespace v3
};  // namespace NSCam

#endif  // PIPELINE_HWNODE_P1_INCLUDE_P1NODESBUILDERIMP_H_
