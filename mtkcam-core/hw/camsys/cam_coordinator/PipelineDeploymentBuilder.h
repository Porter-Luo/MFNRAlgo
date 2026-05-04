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

#ifndef HW_CAMSYS_CAM_COORDINATOR_PIPELINEDEPLOYMENTBUILDER_H_
#define HW_CAMSYS_CAM_COORDINATOR_PIPELINEDEPLOYMENTBUILDER_H_
//
#include <memory>
#include <unordered_map>
#include <utility>
#include <string>
#include <vector>
//
#include "mtkcam-core/hw/camsys/cam_coordinator/types.h"
//
#include "mtkcam-interfaces/hw/camsys/cam_coordinator/types.h"
#include "mtkcam-interfaces/hw/camsys/pipe_mgr/ChannelId.h"

using NSCam::camsys::pipemgr::isp7::DynamicMetaParams;
using NSCam::camsys::pipemgr::isp7::mtk_cam_dynamic_metadata_params;

/******************************************************************************
 *
 ******************************************************************************/
namespace NSCam {
namespace camsys {
namespace camcoordinator {
class PipelineDeploymentBuilder {
 public:
  struct StaticInfo {
    uint32_t sensorType = (uint32_t)-1;  // SENSOR_TYPE_RAW,...
    uint32_t busFormat = (uint32_t)-1;  // MEDIA_BUS_FMT_SBGGR8_1X8,...
    uint32_t sensorFormatOrder = (uint32_t)-1;  // SENSOR_FORMAT_ORDER_RAW_B,...
  };

 public:
  PipelineDeploymentBuilder(
          const int32_t logLevel,
          int32_t const& sensorId,
          ChannelId_T const& channelId,
          uint32_t const& m2mId,
          int32_t const& sensorDrvId,
          std::shared_ptr<pipemgr::isp7::IPipelineDeployment>
            pPreviousPipelineDeployment);
  ~PipelineDeploymentBuilder();

 public:
  struct BuildParam {
    std::shared_ptr<SensorInfo> sensorInfo;
    // For P1b case, because MW no sensorInfo,
    // Coordinator will use sourceId to create it.
    std::shared_ptr<SensorInfo> sourceSensorInfo;
    std::shared_ptr<NodeInfoVec_T> nodes;
    bool bIsKeep = false;
    bool bNeedConfigureSensor = false;
    RawInputType rawInputType = RawInputType::SENSOR;
    std::shared_ptr<const V2Wrap> pV2w;
    uint32_t bufferSize = 0;
    DynamicMetaWrap dynamicMetaParams;

    std::string toStr() const {
      std::ostringstream oss;
      oss << "v2:[";
      if (pV2w) {
        oss << pV2w->toStr();
      } else {
        oss << "NULL";
      }
      oss << "] ";

      oss << "SensorInfo:[(";
      if (!sensorInfo) {
        oss << "Null";
      } else {
        oss << sensorInfo->toStr();
      }
      oss << ")";

      oss << " SourceSensorInfo:(";
      if (!sourceSensorInfo) {
        oss << "Null";
      } else {
        oss << sourceSensorInfo->toStr();
      }
      oss << ")";

      oss << " bIsKeep(" << bIsKeep << ")"
          << " bufferSize(" << bufferSize << ")"
          << " bNeedConfigureSensor(" << bNeedConfigureSensor << ")] ";

      oss << "\n";

      oss << "NodeInfos"
          << "(drvNodeId,size,format,bufferDepth,vcFeature,sizeImage,rawFormat,"
          << "sensorFormatOrder,cacSize,bufNum,"
          << "pdeInfo(pdoMax,pdiMax,offset)):[";
      if (nodes) {
        if (nodes->size() == 0) {
          oss << "NULL";
        } else {
          for (const auto& pNodeInfo : *nodes) {
            if (pNodeInfo) {
              oss << pNodeInfo->toStr() << "|";
            }
          }
        }
      } else {
        oss << "NULL";
      }
      oss << "]";
      return oss.str();
    }
  };

  auto build(
          BuildParam const& buildParam,
          std::shared_ptr<pipemgr::isp7::IPipelineDeployment>
            pPipelineDeployment)
          -> int32_t;
  auto getBuildMsg()
          -> std::string;

 private:
  auto buildSensorInfo(
          const int32_t sensorDrvId,
          std::shared_ptr<SensorInfo> const& sensorSetting,
          const bool bNeedConfigureSensor,
          const pipemgr::isp7::AisOrientation aisMode,
          const uint32_t sensorRawFmt,
          pipemgr::isp7::SensorInfo& sensorInfo)
          -> int32_t;
  auto buildStreamInfo(
          std::shared_ptr<NodeInfoVec_T> const& in,
          std::vector<pipemgr::isp7::StreamInfo>& out)
          -> int32_t;
  auto buildV2(
          const std::shared_ptr<const V2Wrap> pV2w)
          -> pipemgr::isp7::RawResourceV2;
  auto getBusFormat(
          uint32_t& busFormat)
          -> int32_t;
  auto convertToDrvImageFormat(
          uint32_t const& mwImgFormat)
          -> uint32_t;
  auto buildSensorStaticInfo(
          int32_t const& sensorId)
          -> int32_t;
  // In lagecy flow, rrzo may be output by YUVO or RRZO.
  auto getExactRrzoStreamType(
          NSCam::EImageFormat const& fmt)
          -> pipemgr::isp7::NodeId;
  auto getEngine(
          std::shared_ptr<NodeInfoVec_T> const& nodes)
          -> pipemgr::isp7::EngineType;
  auto convertToCamsysParams(
          DynamicMetaWrap const &wrap)
          -> DynamicMetaParams;

 private:
  int32_t mSensorMWId;
  int32_t mSensorDrvId;
  uint32_t mM2mId = M2MID_NONE;
  ChannelId_T mChannelId;
  std::unique_ptr<StaticInfo> mpStaticInfo;
  std::shared_ptr<pipemgr::isp7::IPipelineDeployment>
      mpPreviousPipelineDeployment;
  std::ostringstream mBuildMsg;

 private:
  int32_t mLogLevel = 0;
};
}  // namespace camcoordinator
}  // namespace camsys
}  // namespace NSCam
/******************************************************************************
 *
 ******************************************************************************/

#endif  // HW_CAMSYS_CAM_COORDINATOR_PIPELINEDEPLOYMENTBUILDER_H_
