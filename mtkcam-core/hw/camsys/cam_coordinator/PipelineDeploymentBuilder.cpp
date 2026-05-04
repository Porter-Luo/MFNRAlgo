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

#define LOG_TAG "MtkCam/PipelineDeploymentBuilder"
//
#include "hw/camsys/cam_coordinator/PipelineDeploymentBuilder.h"

#include <memory>
#include <utility>
#include <vector>
//
#include "mtkcam-interfaces/utils/std/Log.h"
#include "mtkcam-interfaces/utils/std/ULog.h"
#include "mtkcam-interfaces/def/ImageFormat.h"
#include "mtkcam-interfaces/utils/debug/Properties.h"
//
#include "mtkcam-interfaces/hw/sensor/IHalSensor.h"
#include "mtkcam-interfaces/hw/camsys/pipe_mgr/PipeMgrDefs.h"
//
#include "mtkcam-core/hw/camsys/cam_coordinator/SensorInfoHelper.h"
#include "mtkcam-core/hw/camsys/dma_map/dma_map.h"
#include "mtkcam-core/hw/camsys/pipe_mgr/isp7/ImageFormatExt.h"
#include "mtkcam-core/hw/camsys/pipe_mgr/isp7/IPipeMgr.h"
//
#include "hw/camsys/cam_coordinator/P1DrvInfoHelper.h"

#include "hw/camsys/cam_coordinator/CamCoordinatorImp.h"

#include "mtkcam-core/hw/camsys/cam_coordinator/StringProvider.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_P1_SYNCHELPER);

/******************************************************************************
 *
 ******************************************************************************/
#define MY_LOGV(fmt, arg...)  \
      CAM_ULOGMV("(%4d) [%s] " fmt, __LINE__, __FUNCTION__, ##arg)
#define MY_LOGD(fmt, arg...)  \
      CAM_ULOGMD("(%4d) [%s] " fmt, __LINE__, __FUNCTION__, ##arg)
#define MY_LOGI(fmt, arg...)  \
      CAM_ULOGMI("(%4d) [%s] " fmt, __LINE__, __FUNCTION__, ##arg)
#define MY_LOGW(fmt, arg...)  \
      CAM_ULOGMW("(%4d) [%s] " fmt, __LINE__, __FUNCTION__, ##arg)
#define MY_LOGE(fmt, arg...)  \
      CAM_ULOGME("(%4d) [%s] " fmt, __LINE__, __FUNCTION__, ##arg)
//
#define MY_LOGV_IF(cond, ...)  \
     do { if ( (cond) ) { MY_LOGV(__VA_ARGS__); } }while(0)
#define MY_LOGD_IF(cond, ...)  \
     do { if ( (cond) ) { MY_LOGD(__VA_ARGS__); } }while(0)
#define MY_LOGI_IF(cond, ...)  \
     do { if ( (cond) ) { MY_LOGI(__VA_ARGS__); } }while(0)
#define MY_LOGW_IF(cond, ...)  \
     do { if ( (cond) ) { MY_LOGW(__VA_ARGS__); } }while(0)
#define MY_LOGE_IF(cond, ...)  \
     do { if ( (cond) ) { MY_LOGE(__VA_ARGS__); } }while(0)

using NSCam::camsys::pipemgr::isp7::PipelineSchema;
using NSCam::camsys::pipemgr::isp7::RawResourceV2;

namespace NSCam {
namespace camsys {
namespace camcoordinator {
/******************************************************************************
 *
 ******************************************************************************/
PipelineDeploymentBuilder::
PipelineDeploymentBuilder(
  const int32_t logLevel,
  int32_t const& sensorId,
  ChannelId_T const& channelId,
  uint32_t const& m2mId,
  int32_t const& sensorDrvId,
  std::shared_ptr<pipemgr::isp7::IPipelineDeployment>
    pPreviousPipelineDeployment
) {
  mLogLevel = logLevel;
  // build sensor static info for current sensor.
  mSensorMWId = sensorId;
  mChannelId = channelId;
  mM2mId = m2mId;
  mSensorDrvId = sensorDrvId;
  mpPreviousPipelineDeployment = pPreviousPipelineDeployment;
  buildSensorStaticInfo(mSensorMWId);
}
/******************************************************************************
 *
 ******************************************************************************/
PipelineDeploymentBuilder::
~PipelineDeploymentBuilder() {
}
/******************************************************************************
 *
 ******************************************************************************/
auto
PipelineDeploymentBuilder::
build(
  BuildParam const& buildParam,
  std::shared_ptr<pipemgr::isp7::IPipelineDeployment> pPipelineDeployment)
-> int32_t {
  if (mpStaticInfo == nullptr) {
    CAM_ULOGM_ASSERT(false, "mpStaticInfo is nullptr");
    return -1;
  }

  // need set up v2 at first
  if (buildParam.pV2w) {  // v2w may not exist, ex: trybuild
    auto rrv2 = buildV2(buildParam.pV2w);
    pPipelineDeployment->setRawResourceV2(rrv2);
  } else if (mpPreviousPipelineDeployment) {
    auto rrv2 = mpPreviousPipelineDeployment->getRawResourceV2();
    pPipelineDeployment->setRawResourceV2(rrv2);
    APPEND_LOGD(mBuildMsg, "[use previous rrv2]");
  }

  // build sensor info
  if (buildParam.sensorInfo || buildParam.sourceSensorInfo) {
    // AisOrientation
    auto aisMode = pipemgr::isp7::AisOrientation::AIS_OFF;
    if (buildParam.nodes) {
      for (const auto& node : *(buildParam.nodes)) {
        if (node) {
          const auto& drvNodeId = node->drvNodeId;
          if (drvNodeId == pipemgr::isp7::NODE_ID_SVIMGO_1) {
            aisMode = pipemgr::isp7::AisOrientation::AIS_ORIENT_AVG_BIN_TYPE_2;
          }
        }
      }
    }

    pipemgr::isp7::SensorInfo sensorInfo;
    if (buildParam.sensorInfo != nullptr) {
      APPEND_LOGD(mBuildMsg, "[build from sensorInfo]");
      uint32_t u4RawFmtType = 0;
      SensorInfoHelper helper;
      helper.getSensorModeRawFmtType(mSensorMWId,
          buildParam.sensorInfo->scenario, u4RawFmtType);
      if (buildSensorInfo(mSensorDrvId, buildParam.sensorInfo,
                          buildParam.bNeedConfigureSensor, aisMode,
                          u4RawFmtType, sensorInfo/*out*/)
          != 0) {
        MY_LOGE("build sensor info fail");
        return -1;
      }
      pPipelineDeployment->setSensor(sensorInfo);
    } else {
      APPEND_LOGD(mBuildMsg, "[build from sourceSensorInfo]");
      if (buildSensorInfo(mSensorDrvId, buildParam.sourceSensorInfo,
                          buildParam.bNeedConfigureSensor, aisMode,
                          0 /*rawFmt*/, sensorInfo/*out*/)
          != 0) {
        MY_LOGE("build sensor info fail");
        return -1;
      }
      pPipelineDeployment->setSourceSensor(sensorInfo);
    }
  }

  //
  // if this pipeline doesn't need to change, keep it
  // so that pipemgr will keep previous setting
  if (buildParam.bIsKeep) {
    APPEND_LOGD(mBuildMsg, "[set keep]");
    pPipelineDeployment->keep();
  } else {
    APPEND_LOGD(mBuildMsg, "[no keep]");
  }

  //
  std::vector<pipemgr::isp7::StreamInfo> streamInfoList;
  if (buildParam.nodes != nullptr) {
    if (buildStreamInfo(buildParam.nodes, streamInfoList) == -1) {
      MY_LOGE("build stream info fail");
      return -1;
    }
    pPipelineDeployment->setStream(streamInfoList);

    auto rawEngineType = getEngine(buildParam.nodes);
    pPipelineDeployment->setEngine(rawEngineType);
  }

  pPipelineDeployment->setChannelId(mChannelId);

  int32_t schema = 0;
  if (buildParam.rawInputType == RawInputType::SENSOR) {
    APPEND_LOGD(mBuildMsg, "[RawInputType:IMAGER]");
    schema |= PipelineSchema::IMAGER;
  } else {
    APPEND_LOGD(mBuildMsg, "[RawInputType:EXTERNAL_ISP]");
    schema |= PipelineSchema::EXTERNAL_ISP;
  }

  if (buildParam.sensorInfo &&
      buildParam.sensorInfo->sensorType == SensorType::RAW) {
    APPEND_LOGD(mBuildMsg, "[SensorType:AP_MIPI_DATA_RAW]");
    schema |= PipelineSchema::AP_MIPI_DATA_RAW;
  } else {
    APPEND_LOGD(mBuildMsg, "[SensorType:AP_MIPI_DATA_YUV]");
    schema |= PipelineSchema::AP_MIPI_DATA_YUV;
  }

  pPipelineDeployment->setPipelineSchema(schema);
  pPipelineDeployment->setKernelWorkingBufferSize(buildParam.bufferSize);
  pPipelineDeployment->setDynamicMetaParams(
      convertToCamsysParams(buildParam.dynamicMetaParams));
  return 0;
}
/******************************************************************************
 *
 ******************************************************************************/
auto
PipelineDeploymentBuilder::
buildSensorInfo(
  const int32_t sensorDrvId,
  std::shared_ptr<SensorInfo> const& sensorSetting,
  const bool bNeedConfigureSensor,
  const pipemgr::isp7::AisOrientation aisMode,
  const uint32_t sensorRawFmt,
  pipemgr::isp7::SensorInfo& sensorInfo
) -> int32_t {
  int32_t errorCode = 0;
  uint32_t busFormat;
  SensorInfoHelper helper;
  if (getBusFormat(busFormat) == -1) {
    errorCode = -1;
    return errorCode;
  }
  sensorInfo.id = sensorDrvId;
  sensorInfo.size = sensorSetting->size;
  sensorInfo.sensorMode = pipemgr::isp7::NORMAL;
  sensorInfo.batchNum = sensorSetting->batchNum;
  sensorInfo.hsf_en = sensorSetting->hsf_en;
  sensorInfo.isEnableHWDebug = sensorSetting->isEnableHWDebug;

  switch (sensorSetting->mstreamMode) {
    case camcoordinator::MSTREAM_ORIENT_NE_SE:
        sensorInfo.mstreamMode = pipemgr::isp7::MSTREAM_ORIENT_NE_SE;
        break;
    case camcoordinator::MSTREAM_ORIENT_SE_NE:
        sensorInfo.mstreamMode = pipemgr::isp7::MSTREAM_ORIENT_SE_NE;
        break;
    default:
        sensorInfo.mstreamMode = pipemgr::isp7::MSTREAM_OFF;
        break;
  }
  sensorInfo.bypass = (!bNeedConfigureSensor);

  const auto& sensorScenario = sensorSetting->scenario;
  auto& metaSizeArray = sensorInfo.metaSize;
  if (!helper.getSensorMetaSizes(mSensorMWId, sensorScenario, metaSizeArray)) {
    MY_LOGE("getSensorMetaSizes failed");
  }

  if (isLOGDEnable) {
    std::ostringstream metaSizeMsg;
    for (int i = 0 ; i < pipemgr::isp7::CHANNEL_ID_MAX ; i++) {
      metaSizeMsg << "(" << i << ","
                  << metaSizeArray[i].w << "x" << metaSizeArray[i].h << ") ";
    }
    MY_LOGD("sensorMwId(%d) sensorDrvId(%d) mode(%d) (channel,metaSize): %s",
        mSensorMWId, sensorDrvId, sensorScenario, metaSizeMsg.str().c_str());
  }

  // AisOrientation
  sensorInfo.aisMode = aisMode;
  // sensorInfo.busFormat = busFormat;
  sensorInfo.sensorScenario = sensorSetting->scenario;
  sensorInfo.fps = sensorSetting->fps;
  sensorInfo.seamlessScenarios = sensorSetting->seamlessScenarios;
  sensorInfo.sensorRawFmt = sensorRawFmt;

  return errorCode;
}
/******************************************************************************
 *
 ******************************************************************************/
auto
PipelineDeploymentBuilder::
buildStreamInfo(
  std::shared_ptr<NodeInfoVec_T> const& in,
  std::vector<pipemgr::isp7::StreamInfo>& out
) -> int32_t {
  int32_t errorCode = 0;

  if (!in) {
    MY_LOGW("no input !");
    return 0;
  }

  // image stream port
  for (auto const& pNodeInfo : *in) {
    pipemgr::isp7::StreamInfo streamInfo;

    if (!pNodeInfo) {
      MY_LOGW("pNodeInfo null !");
      continue;
    }

    auto drvNodeId = pNodeInfo->drvNodeId;
    {
      // isp 6
      if (drvNodeId == pipemgr::isp7::NodeId::NODE_ID_RESIZE_STREAM) {
        auto fmt = pNodeInfo->format;
        drvNodeId = getExactRrzoStreamType((NSCam::EImageFormat)fmt);
        if (drvNodeId == pipemgr::isp7::NodeId::NODE_ID_UNKNOWN) {
          MY_LOGE("not support format");
          continue;
        }
      }
    }

    streamInfo.nodeId = drvNodeId;

    // format ++, if raw format, convert to bayer format for driver
    const auto &format = pNodeInfo->format;
    streamInfo.imageFormat = convertToDrvImageFormat(pNodeInfo->format);

    // format --
    streamInfo.size = pNodeInfo->size;
    streamInfo.stride = pNodeInfo->stride;
    streamInfo.sizeImage = pNodeInfo->sizeImage;
    streamInfo.rawFormat = P1DrvInfoHelper::convertRawFormatToPipeFormat(
                                                pNodeInfo->rawFormat);
    streamInfo.pool.bufNum = pNodeInfo->bufNum;
    out.push_back(std::move(streamInfo));
  }

  return errorCode;
}
/******************************************************************************
 *
 ******************************************************************************/
auto
PipelineDeploymentBuilder::
getBusFormat(
  uint32_t& busFormat
) -> int32_t {
  int32_t errorCode = 0;
  if (mpStaticInfo != nullptr) {
    busFormat = mpStaticInfo->busFormat;
  } else {
    MY_LOGE("should not happened, static info not exist");
    errorCode = -1;
  }
  return errorCode;
}
/******************************************************************************
 *
 ******************************************************************************/
auto
PipelineDeploymentBuilder::
buildV2(
  const std::shared_ptr<const V2Wrap> pV2w
) -> RawResourceV2 {
  RawResourceV2 rrv2 {
    { pipemgr::isp7::MWFormat::MTK_CAM_SCEN_NORMAL, {}, {} },
    0, 0, 0, 0, 0, 0, 0, 0,
  };

  if (pV2w->pFeatureParams) {
    auto &scenId = rrv2.scen.id;
    auto &scenInfo = rrv2.scen.scen;

    switch (pV2w->pFeatureParams->featureId) {
      case CamsysConfigParams::NORMAL:
        scenId = pipemgr::isp7::MWFormat::MTK_CAM_SCEN_NORMAL; break;
      case CamsysConfigParams::MSTREAM:
        scenId = pipemgr::isp7::MWFormat::MTK_CAM_SCEN_MSTREAM; break;
      case CamsysConfigParams::SMVR:
        scenId = pipemgr::isp7::MWFormat::MTK_CAM_SCEN_SMVR; break;
      case CamsysConfigParams::NORMAL_ODT:
        scenId = pipemgr::isp7::MWFormat::MTK_CAM_SCEN_ODT_NORMAL; break;
      case CamsysConfigParams::MSTREAM_ODT:
        scenId = pipemgr::isp7::MWFormat::MTK_CAM_SCEN_ODT_MSTREAM; break;
      case CamsysConfigParams::M2M_NORMAL:
        scenId = pipemgr::isp7::MWFormat::MTK_CAM_SCEN_M2M_NORMAL; break;
      case CamsysConfigParams::TIMESHARE:
        scenId = pipemgr::isp7::MWFormat::MTK_CAM_SCEN_TIMESHARE; break;
      case CamsysConfigParams::CAMSV_RGBW:
        scenId = pipemgr::isp7::MWFormat::MTK_CAM_SCEN_CAMSV_RGBW; break;
      case CamsysConfigParams::EXT_ISP:
        scenId = pipemgr::isp7::MWFormat::MTK_CAM_SCEN_EXT_ISP; break;
      default:
        CAM_ULOGM_ASSERT(false, "UNKNOWN featureId");
    }

    if (pV2w->pFeatureParams->featureId == CamsysConfigParams::NORMAL ||
        pV2w->pFeatureParams->featureId == CamsysConfigParams::NORMAL_ODT) {
      const auto &normal = std::get<CamsysConfigParams::Normal>(
          pV2w->pFeatureParams->feature);
      switch (normal.exp_order) {
        case CamsysConfigParams::Normal::LE_SE:
          scenInfo.normal.exp_order =
            pipemgr::isp7::MWFormat::MTK_CAM_EXP_LE_SE;
          break;
        case CamsysConfigParams::Normal::SE_LE:
          scenInfo.normal.exp_order =
            pipemgr::isp7::MWFormat::MTK_CAM_EXP_SE_LE;
          break;
        case CamsysConfigParams::Normal::LE_ME_SE:
          scenInfo.normal.exp_order =
            pipemgr::isp7::MWFormat::MTK_CAM_EXP_LE_ME_SE;
          break;
        case CamsysConfigParams::Normal::SE_ME_LE:
          scenInfo.normal.exp_order =
            pipemgr::isp7::MWFormat::MTK_CAM_EXP_SE_ME_LE;
          break;
        case CamsysConfigParams::Normal::None:
          break;
        default:
          break;
      }
      switch (normal.frame_order) {
        case CamsysConfigParams::Normal::BAYER_W:
          scenInfo.normal.frame_order =
            pipemgr::isp7::MWFormat::MTK_CAM_FRAME_BAYER_W;
          break;
        case CamsysConfigParams::Normal::W_BAYER:
          scenInfo.normal.frame_order =
            pipemgr::isp7::MWFormat::MTK_CAM_FRAME_W_BAYER;
          break;
        default:
          break;
      }
      scenInfo.normal.max_exp_num = normal.max_exp_num;
      scenInfo.normal.exp_num = normal.exp_num;
      scenInfo.normal.w_chn_supported = normal.w_ch_support;
      scenInfo.normal.w_chn_enabled = normal.w_ch_enable;
      scenInfo.normal.mem_saving = normal.mem_saving;
      switch (normal.stagger_type) {
        case CamsysConfigParams::Normal::Stagger_None:
          scenInfo.normal.stagger_type =
            pipemgr::isp7::MWFormat::MTK_CAM_STAGGER_NONE;
          break;
        case CamsysConfigParams::Normal::Stagger_Normal:
          scenInfo.normal.stagger_type =
            pipemgr::isp7::MWFormat::MTK_CAM_STAGGER_NORMAL;
          break;
        case CamsysConfigParams::Normal::Stagger_DcgSensorMerge:
          scenInfo.normal.stagger_type =
            pipemgr::isp7::MWFormat::MTK_CAM_STAGGER_DCG_SENSOR_MERGE;
          break;
        case CamsysConfigParams::Normal::Stagger_DcgApMerge:
          scenInfo.normal.stagger_type =
            pipemgr::isp7::MWFormat::MTK_CAM_STAGGER_DCG_AP_MERGE;
          break;
        case CamsysConfigParams::Normal::Stagger_Lbmf:
          scenInfo.normal.stagger_type =
            pipemgr::isp7::MWFormat::MTK_CAM_STAGGER_LBMF;
          break;
        default:
          break;
      }
    } else if (
           pV2w->pFeatureParams->featureId == CamsysConfigParams::MSTREAM ||
           pV2w->pFeatureParams->featureId == CamsysConfigParams::MSTREAM_ODT) {
      const auto &mstream = std::get<CamsysConfigParams::Mstream>(
          pV2w->pFeatureParams->feature);
      switch (mstream.exp_order) {
        case CamsysConfigParams::Mstream::NE_SE:
          scenInfo.mstream.type =
            pipemgr::isp7::MWFormat::MTK_CAM_MSTREAM_NE_SE;
          break;
        case CamsysConfigParams::Mstream::SE_NE:
          scenInfo.mstream.type =
            pipemgr::isp7::MWFormat::MTK_CAM_MSTREAM_SE_NE;
          break;
        default:
          scenInfo.mstream.type =
            pipemgr::isp7::MWFormat::MTK_CAM_MSTREAM_1_EXPOSURE;
          break;
      }
      // scenInfo.mstream.max_exp_num = mstream.exp_num;
      scenInfo.mstream.mem_saving = mstream.mem_saving;
    } else if (pV2w->pFeatureParams->featureId == CamsysConfigParams::SMVR) {
      const auto &smvr = std::get<CamsysConfigParams::Smvr>(
          pV2w->pFeatureParams->feature);
      scenInfo.smvr.subsample_num = smvr.subsample;
      scenInfo.smvr.output_first_frame_only =
        ((smvr.scenario == CamsysConfigParams::Smvr::PREVIEW) ? true : false);
    } else if (pV2w->pFeatureParams->featureId == CamsysConfigParams::EXT_ISP) {
      const auto &expIsp = std::get<CamsysConfigParams::ExtIsp>(
          pV2w->pFeatureParams->feature);
      if (expIsp.scenario == CamsysConfigParams::ExtIsp::EXTISP_CUS_1) {
        scenInfo.extisp.type = pipemgr::isp7::MWFormat::MTK_CAM_EXTISP_CUS_1;
      } else if (expIsp.scenario == CamsysConfigParams::ExtIsp::EXTISP_CUS_2) {
        scenInfo.extisp.type = pipemgr::isp7::MWFormat::MTK_CAM_EXTISP_CUS_2;
      } else if (expIsp.scenario == CamsysConfigParams::ExtIsp::EXTISP_CUS_3) {
        scenInfo.extisp.type = pipemgr::isp7::MWFormat::MTK_CAM_EXTISP_CUS_3;
      } else {
        CAM_ULOGM_ASSERT(false, "UNKNOWN enum for preIsp !");
      }
    }
  }  // end of if(pV2w->pFeatureParams)

  if (pV2w->pInternalParams) {
    rrv2.bin = P1DrvInfoHelper::convertBinToPipeBin(
        pV2w->pInternalParams->bin);
    rrv2.hw_mode = pV2w->pInternalParams->hw_mode;
    rrv2.slb_size = pV2w->pInternalParams->slb_size;
    rrv2.raws = pV2w->pInternalParams->raws;
    rrv2.raws_must = pV2w->pInternalParams->raws_must;
  }

  return rrv2;
}
/******************************************************************************
 *
 ******************************************************************************/
auto
PipelineDeploymentBuilder::
convertToDrvImageFormat(
  uint32_t const& mwImgFormat
) -> uint32_t {
  CAM_ULOGM_ASSERT(mpStaticInfo != nullptr, "mpStaticInfo is nullptr !");

  // driver enum reserve 2 bits to represent bayer order.
  auto drvBayerFormat = (mwImgFormat << 2) + mpStaticInfo->sensorFormatOrder;

  return (P1DrvInfoHelper::isRawBayerImageFormat(drvBayerFormat) ?
             drvBayerFormat : mwImgFormat);
}
/******************************************************************************
 *
 ******************************************************************************/
auto
PipelineDeploymentBuilder::
buildSensorStaticInfo(
  int32_t const& sensorMwId
) -> int32_t {
  SensorStaticInfo sensorStaticInfo;
  auto halSensorList = IHalSensorList::get();
  auto sensorDevIdx = halSensorList->querySensorDevIdx(sensorMwId);
  halSensorList->querySensorStaticInfo(sensorDevIdx, &sensorStaticInfo);
  auto p = std::make_unique<PipelineDeploymentBuilder::StaticInfo>();
  p->sensorType = sensorStaticInfo.sensorType;
  p->busFormat = sensorStaticInfo.sensorMBusCode;
  p->sensorFormatOrder = sensorStaticInfo.sensorFormatOrder;
  APPEND_LOGD(mBuildMsg,
    "[sensorType:", p->sensorType, " bayerOrder:", p->sensorFormatOrder, "]");

  mpStaticInfo = std::move(p);
  return 0;
}
/******************************************************************************
 *
 ******************************************************************************/
auto
PipelineDeploymentBuilder::
getExactRrzoStreamType(
  NSCam::EImageFormat const& fmt
) -> pipemgr::isp7::NodeId {
  auto ret = pipemgr::isp7::NodeId::NODE_ID_UNKNOWN;
  if (isHalRawFormat(fmt)) {
    ret = pipemgr::isp7::NodeId::NODE_ID_RESIZE_STREAM;
  } else if (isHalYuvb10Format(fmt)) {
    ret = pipemgr::isp7::NodeId::NODE_ID_YUVO;
  }
  return ret;
}
/******************************************************************************
 *
 ******************************************************************************/
auto
PipelineDeploymentBuilder::
getEngine(
  std::shared_ptr<NodeInfoVec_T> const& nodes
) -> pipemgr::isp7::EngineType {
  if (!nodes) {
    MY_LOGD("No nodes, return engine : RAW");
    return pipemgr::isp7::RAW;
  }

  for (const auto& node : *nodes) {
    const auto& drvNodeId = node->drvNodeId;
    if (drvNodeId == pipemgr::isp7::NODE_ID_SV_MAIN_STREAM ||
        drvNodeId == pipemgr::isp7::NODE_ID_SV_EXT_STREAM)
      return pipemgr::isp7::CAMSV;
    else if (drvNodeId == pipemgr::isp7::NODE_ID_MRAW_META_STATS_0 ||
             drvNodeId == pipemgr::isp7::NODE_ID_MRAW_META_STATS_CFG)
      return pipemgr::isp7::MRAW;
  }
  return pipemgr::isp7::RAW;
}

/******************************************************************************
 *
 ******************************************************************************/
auto
PipelineDeploymentBuilder::
convertToCamsysParams(
    DynamicMetaWrap const &wrap
) -> DynamicMetaParams {
  mtk_cam_dynamic_metadata_params res;

  // res.cfg_dataformat = wrap.cfg_dataformat;
  res.sensor_width = wrap.sensor_width;
  res.sensor_height = wrap.sensor_height;
  res.bin = static_cast<uint8_t>(
      P1DrvInfoHelper::convertBinToPipeBin(wrap.bin));
  // res.raw_num = wrap.raw_num;
  res.isCAC = wrap.cac_support;
  // res.aao_blk_num = wrap.aao_blk_num;
  // res.afo_blk_num = wrap.afo_blk_num;
  res.isRGBW = wrap.bRGBW;
  res.isPD = wrap.bIsPDE;

  return res;
}
/******************************************************************************
 *
 ******************************************************************************/
auto
PipelineDeploymentBuilder::
getBuildMsg()
-> std::string {
  return mBuildMsg.str();
}
}  // namespace camcoordinator
}  // namespace camsys
}  // namespace NSCam
