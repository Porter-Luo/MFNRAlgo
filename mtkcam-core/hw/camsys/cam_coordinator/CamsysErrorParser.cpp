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

#define LOG_TAG "MtkCam/CamsysErrorParser"
#include "hw/camsys/cam_coordinator/CamsysErrorParser.h"
//
#include <memory>
#include <unordered_map>
#include <utility>
//
#include "mtkcam-interfaces/utils/std/Log.h"
#include "mtkcam-interfaces/utils/std/ULog.h"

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

using NSCam::camsys::pipemgr::isp7::NO_SENSOR;
using NSCam::camsys::pipemgr::isp7::RESULT_ID_SENSOR_FORMAT_CHANGE;
using NSCam::camsys::pipemgr::isp7::RESULT_ID_RESOURCE_CHANGE;
using NSCam::camsys::pipemgr::isp7::RESULT_ID_NODE_FORMAT_CHANGE;
using NSCam::camsys::pipemgr::isp7::
      RESULT_ID_RESOURCE_CALCULATION_NO_FULFILL_STATE;

namespace NSCam {
namespace camsys {
namespace camcoordinator {
/******************************************************************************
 *
 ******************************************************************************/
auto
CamsysErrorParser::
hasErrorCode(
    int32_t camsysErrorCode,
    int32_t camsysErrorEnum)
-> bool {
  if (camsysErrorCode & (1 << camsysErrorEnum)) {
    return true;
  }
  return false;
}
/******************************************************************************
 *
 ******************************************************************************/
auto
CamsysErrorParser::
parse(
    int32_t camsysErrorCode,
    std::shared_ptr<pipemgr::isp7::IPipelineDeployment> const& original,
    std::shared_ptr<pipemgr::isp7::IPipelineDeployment> const& suggest,
    std::shared_ptr<OutResult_P1Configure> &out)
-> TryBuildState {
  CAM_ULOGM_ASSERT(original != nullptr && suggest != nullptr,
                   "original or suggest is null, please check flow");

  if (hasErrorCode(camsysErrorCode, RESULT_ID_SENSOR_FORMAT_CHANGE)) {
    if (original->getSensorInfo().id == NO_SENSOR) {
      MY_LOGD("bypass sensorId(NO_SENSOR)");
    } else {
      parseSensorInfo(original, suggest, out);
      return TryBuildState::TRYBUILD_SUGGESTION_SENSORINFO;
    }
  }

  if (hasErrorCode(camsysErrorCode,
                   RESULT_ID_RESOURCE_CALCULATION_NO_FULFILL_STATE)) {
    parseSensorInfo(original, suggest, out);
    return TryBuildState::TRYBUILD_SUGGESTION_RESOURCE;
  }

  if (hasErrorCode(camsysErrorCode, RESULT_ID_NODE_FORMAT_CHANGE)) {
    parseStreamInfo(original, suggest, out);
    return TryBuildState::TRYBUILD_SUGGESTION_STREAM;
  }

  return TryBuildState::TRYBUILD_OK;
}
/******************************************************************************
 *
 ******************************************************************************/
auto
CamsysErrorParser::
parseSensorInfo(
    std::shared_ptr<pipemgr::isp7::IPipelineDeployment> const& original,
    std::shared_ptr<pipemgr::isp7::IPipelineDeployment> const& suggest,
    std::shared_ptr<OutResult_P1Configure> &out)
-> int32_t {
  auto oriSensorInfo = original->getSensorInfo();
  auto sugSensorInfo = suggest->getSensorInfo();

  //
  auto &errMsg = out->errMsg;
  if (oriSensorInfo.size != sugSensorInfo.size) {
    errMsg << "{invalid sensor size: "
           << oriSensorInfo.size.w << "x"
           << oriSensorInfo.size.h
           << ", should be: "
           << sugSensorInfo.size.w << "x"
           << sugSensorInfo.size.h << "}";
  }
  if (oriSensorInfo.fps != sugSensorInfo.fps) {
    errMsg << "{invalid fps: "
           << oriSensorInfo.fps
           << ", should be: "
           << sugSensorInfo.fps << "}";
  }
  if (oriSensorInfo.batchNum != sugSensorInfo.batchNum) {
    errMsg << "{invalid batchNum: "
           << oriSensorInfo.batchNum
           << ", should be: "
           << sugSensorInfo.batchNum << "}";
  }

  //
  auto pSensorInfo = std::make_shared<camcoordinator::SensorInfo>();
  pSensorInfo->scenario = sugSensorInfo.sensorMode;
  pSensorInfo->size = sugSensorInfo.size;
  pSensorInfo->fps = sugSensorInfo.fps;
  pSensorInfo->batchNum = sugSensorInfo.batchNum;
  out->sensorSetting = pSensorInfo;

  return 0;
}
/******************************************************************************
 *
 ******************************************************************************/
auto
CamsysErrorParser::
parseStreamInfo(
    std::shared_ptr<pipemgr::isp7::IPipelineDeployment> const& original,
    std::shared_ptr<pipemgr::isp7::IPipelineDeployment> const& suggest,
    std::shared_ptr<OutResult_P1Configure> &out)
-> int32_t {
  auto oriStreamInfos = original->getStreamInfo();
  auto sugStreamInfos = suggest->getStreamInfo();

  //
  for (auto const& oriStream : oriStreamInfos) {
    // find the data in vData for this sensorId.
    auto it = find_if(sugStreamInfos.begin(), sugStreamInfos.end(),
                  [&oriStream](const pipemgr::isp7::StreamInfo &sugStream) {
                    return oriStream.nodeId == sugStream.nodeId;
                  });

    // ext-meta will not exist
    if (it == sugStreamInfos.end()) {
      MY_LOGW("NodeId(%d/%s) not found in PipeMgr report",
          oriStream.nodeId, StringProvider::toString(oriStream.nodeId).c_str());
      continue;
    }

    const auto& sugStream = *it;
    auto &errMsg = out->errMsg;
    if (oriStream.size != sugStream.size) {
      errMsg << "{Node: "<< StringProvider::toString(oriStream.nodeId)
             << " has invalid size: "
             << oriStream.size.w << "x"
             << oriStream.size.h
             << ", should be: "
             << sugStream.size.w << "x"
             << sugStream.size.h << "}";
    }
    if (oriStream.stride != sugStream.stride) {
      errMsg << "{Node: "<< StringProvider::toString(oriStream.nodeId)
             << " has invalid stride: "
             << oriStream.stride
             << ", should be: "
             << sugStream.stride << "}";
    }
  }


  std::unordered_map<pipemgr::isp7::NodeId, std::shared_ptr<OutResult_Stream>>
      vStreamInfoList;
  for (auto const& stream : sugStreamInfos) {
    // build suggest params
    auto pStreamInfo = std::make_shared<camcoordinator::OutResult_Stream>();
    pStreamInfo->size = stream.size;
    pStreamInfo->stride = stream.stride;
    pStreamInfo->sizeImage = stream.sizeImage;
    // get original streaminfo for debug.
    MSize ori_size;
    uint32_t ori_stride = 0;
    uint32_t ori_sizeImage = 0;
    getStreamInfo(original, stream.nodeId, ori_size, ori_stride,
                  ori_sizeImage);
    // meta stream's any size is query from PipeMgr, and pass these value
    // to drv. It should not be any error about meta stream.
    // So, it can only check image stream.
    vStreamInfoList.emplace(stream.nodeId, std::move(pStreamInfo));

    auto dmp = suggest->getDynamicMetaParams();
    MY_LOGD_IF(mLogLevel >= 1,
        "dynamic meta size (cfg, meta0, meta1) : %d %d %d",
         dmp.min_meta_cfg_size, dmp.min_meta0_size, dmp.min_meta1_size);
    out->metaSizeResult.min_meta_cfg_size = dmp.min_meta_cfg_size;
    out->metaSizeResult.min_meta0_size = dmp.min_meta0_size;
    out->metaSizeResult.min_meta1_size = dmp.min_meta1_size;
    out->metaSizeResult.caci_size = dmp.caci_size;
    out->metaSizeResult.cac_w = dmp.cac_w;
    out->metaSizeResult.cac_h = dmp.cac_h;
  }
  out->vStreamInfoList = vStreamInfoList;
  return 0;
}
/******************************************************************************
 *
 ******************************************************************************/
auto
CamsysErrorParser::
getStreamInfo(
    std::shared_ptr<pipemgr::isp7::IPipelineDeployment> const& pPipeline,
    const pipemgr::isp7::NodeId drvNodeId,
    MSize& size,
    uint32_t& stride,
    uint32_t& sizeImage)
-> bool {
  bool find = false;
  if (pPipeline.get()) {
    auto streamInfo = pPipeline->getStreamInfo();
    for (auto const& stream : streamInfo) {
      if (stream.nodeId == drvNodeId) {
        size = stream.size;
        stride = stream.stride;
        sizeImage = stream.sizeImage;
        find = true;
        break;
      }
    }
  }
  return find;
}
}  // namespace camcoordinator
}  // namespace camsys
}  // namespace namespace NSCam
