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

#define LOG_TAG "MtkCam/PrivateNodeHelper"
//
#include "hw/camsys/cam_coordinator/PrivateNodeHelper.h"

#include <map>
#include <memory>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>
//
#include "hal/camera_af_assist/af_assist_pdp/inc/af_assist_pdp.h"
//
#include "mtkcam-interfaces/aaahal/aaa_hal_ctrl/IHal3AAssist.h"
#include "mtkcam-interfaces/hw/sensor/IHalSensor.h"
#include "mtkcam-interfaces/hw/camsys/pipe_mgr/PipeMgrDefs.h"
#include "mtkcam-interfaces/utils/debug/Properties.h"
#include "mtkcam-interfaces/utils/odt/IOnDeviceTuning.h"
#include "mtkcam-interfaces/utils/std/Log.h"
#include "mtkcam-interfaces/utils/std/ULog.h"

#include "mtkcam-core/feature/aiseg/aiseg_hal.h"
#include "mtkcam-core/hw/camsys/cam_coordinator/SensorInfoHelper.h"
#include "mtkcam-core/hw/camsys/cam_coordinator/StringProvider.h"
#include "mtkcam-core/hw/camsys/dma_map/dma_map.h"
#include "mtkcam-core/hw/camsys/dma_map/private_dma.h"
#include "mtkcam-core/hw/camsys/pipe_mgr/isp7/ImageFormatExt.h"
#include "mtkcam-core/hw/camsys/pipe_mgr/isp7/IPipeMgr.h"
#include "mtkcam-core/hw/camsys/resource_decision/IResourceDecision.h"
#include "hw/camsys/cam_deliver/CamDeliver.h"

#include "PipelineDeploymentBuilder.h"
#include "P1DrvInfoHelper.h"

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

//
#define MY_LONGSTR_LOGD(str)                                                   \
  do {                                                                         \
    if (isLOGDEnable) {                                                        \
      uint32_t start = 0;                                                      \
      uint32_t len = str.length();                                             \
      uint32_t maxCharNum = 1023;                                              \
                                                                               \
      while (start < len) {                                                    \
        MY_LOGD("%s", str.substr(start, maxCharNum).c_str());                  \
        start += maxCharNum;                                                   \
      }                                                                        \
    }                                                                          \
  } while (0)

using NSCam::camsys::p1dma::mapPrivateDma;
using NSCam::camsys::pipemgr::isp7::CHANNEL_ID_IMG0;
using NSCam::camsys::pipemgr::isp7::eImgFmt_BAYER8_BGGR;
using NSCam::camsys::pipemgr::isp7::mtk_cam_dynamic_metadata_params;
using NSCam::camsys::pipemgr::isp7::NO_SENSOR;
using NSCam::camsys::pipemgr::isp7::PipelineSchema;

namespace NSCam {
namespace camsys {
namespace camcoordinator {
/******************************************************************************
 *
 ******************************************************************************/
PrivateNodeHelper::
PrivateNodeHelper(const int32_t logLevel) {
  mLogLevel = logLevel;
  mpCamsysMgr = CamsysManager::getInstance();
  if (!mpCamsysMgr.get()) {
    MY_LOGE("CamsysManager get failed !");
  }

  mAiseg_fo_enable = NSCam::Utils::Properties::property_get_int32(
    "vendor.debug.aiseg.enable", MTKCAM_AISEG_SUPPORT);

  // For NDD/ODT
  mbPerframeRawDumpEnable = NSCam::Utils::Properties::property_get_int32(
    "vendor.debug.privateraw.enable", 0);

  // For CamCtrl
  mbPerframeCamCtrlDumpEnable = NSCam::Utils::Properties::property_get_int32(
    "vendor.debug.camera.camctrl.enable_internal_buf_dump", 0);

  mEnableQueryCamsvPd = NSCamAfAsst::EnablePDAF(
                        NSCam::Utils::Properties::property_get_bool(
                        "vendor.debug.camera.camsvpd", true));
  MY_LOGD("query camsv pd(%d)", mEnableQueryCamsvPd);
}
/******************************************************************************
 *
 ******************************************************************************/
PrivateNodeHelper::
~PrivateNodeHelper() {
  std::lock_guard<std::mutex> _lk(mLock);
  waitSetupDone();
}
/******************************************************************************
 *
 ******************************************************************************/
auto
PrivateNodeHelper::
addPrivateNodeLocked(
    const SensorId_T sensorId,
    const Mode_T mode,
    const ChannelId_T channelId,
    const PrivateDma mwNodeId,
    const std::shared_ptr<NodeInfo> pNodeInfo)
-> int32_t {
  std::lock_guard<std::mutex> _lk(mDmaInfoMapLock);
  if (!pNodeInfo || pNodeInfo->size.w == 0 || pNodeInfo->size.h == 0) {
    MY_LOGE("Wrong setting ! skip node(sensorId, mode, channelId, mwNodeId) :"
            "(%d, %d, %d, %s)", sensorId, mode, channelId,
            StringProvider::toString(mwNodeId).c_str());
    return -1;
  }
  MY_LOGD("add (sensorId, mode, channelId, mwNodeId) : (%d, %d, %d, %d/%s, %s)",
          sensorId, mode, channelId, mwNodeId,
          StringProvider::toString(mwNodeId).c_str(),
          pNodeInfo->toStr().c_str());
  mGlobalPrivateDmaMap[sensorId][mode][channelId][mwNodeId] = pNodeInfo;
  return 0;
}
/******************************************************************************
 *
 ******************************************************************************/
auto
PrivateNodeHelper::
addPrivateNodeByQueryDrv(
    const uint32_t sensorId,
    const ChannelId_T channelId,
    const PrivateDma mwNodeId,
    const uint32_t scenario,
    const uint32_t pipelineSchema)
-> int32_t {
  int32_t res = 0;

  auto drvNode = mapToDrvNodeId(mwNodeId);
  CAM_ULOGM_ASSERT(drvNode != pipemgr::isp7::NODE_ID_UNKNOWN,
                   "mwNodeId(%d) doesn't exist in mapping table", mwNodeId);

  uint32_t dataformat = 0;
  uint32_t bufferSize = 0;
  if (scenario == UNDEF && pipelineSchema == UNDEF) {
    res = P1DrvInfoHelper::queryMetaFormat(drvNode, dataformat, bufferSize);
  } else {
    res = P1DrvInfoHelper::queryMetaFormat(sensorId, scenario, pipelineSchema,
            dataformat, bufferSize);  // Ext meta
  }

  if (res != true) {
    MY_LOGE("createPrivateNodeInfo failed, sensorId:%d, "
            "channelId:%d, mwNodeId:%d", sensorId, channelId, mwNodeId);
    return false;
  }

  auto pNodeInfo = std::make_shared<NodeInfo>(
    NodeInfo{
      .size = MSize(bufferSize, 1),
      .stride = bufferSize,
      .format = dataformat,
      .bufferDepth = getbufferDepth(sensorId, mwNodeId),
      .drvNodeId = drvNode,
  });

  addPrivateNodeLocked(sensorId, scenario, channelId, mwNodeId, pNodeInfo);
  return res;
}
/******************************************************************************
 *
 ******************************************************************************/
auto
PrivateNodeHelper::
getbufferDepth(
    const uint32_t sensorId,
    const PrivateDma mwNodeId)
-> uint32_t {
  // query only once or by request? (performance)
  auto pP1DrvInfoHelper = std::make_shared<P1DrvInfoHelper>();
  uint32_t bufferDepth = 0;
  if (!pP1DrvInfoHelper->queryBufferDepth(bufferDepth)) {
    MY_LOGE("Cant get pipeCapability");
  }

  if (!mHal3aInfoMap.count(sensorId)) {
    setupHal3aInfo(sensorId);
  }

  std::lock_guard<std::mutex> _lk(mHal3aInfoMapLock);
  std::ostringstream oss;
  uint32_t hal3aBufferDepth = 0;
  const auto& hal3aStaticInfo = mHal3aInfoMap.at(sensorId).comm_static_info;
  switch (mwNodeId) {
    case camcoordinator::PrivateDma::Meta0:
      hal3aBufferDepth = hal3aStaticInfo.meta_0_buf_depth;
      APPEND_LOGD(oss, "meta_0_buf_depth(", hal3aBufferDepth, ")");
      break;
    case camcoordinator::PrivateDma::ExtMeta0:
      hal3aBufferDepth = hal3aStaticInfo.meta_0_buf_depth;
      APPEND_LOGD(oss, "ext_meta_0_buf_depth(", hal3aBufferDepth, ")");
      break;
    case camcoordinator::PrivateDma::Meta1:
      hal3aBufferDepth = hal3aStaticInfo.meta_1_buf_depth;
      APPEND_LOGD(oss, "meta_1_buf_depth(", hal3aBufferDepth, ")");
      break;
    case camcoordinator::PrivateDma::AiAwb:
      if (mAiseg_fo_enable) {
        auto pAiseghal = AisegHal::createInstance(sensorId);
        if (pAiseghal) {
          aiseg_config_info_t aiseg_config_info;
          pAiseghal->getConfig(aiseg_config_info);

          if (aiseg_config_info.aiseg_enable) {
            hal3aBufferDepth = aiseg_config_info.ai3ao_depth;
            APPEND_LOGD(oss, "ai3a_buf_depth(", hal3aBufferDepth, ")");
          }
        }
      } else {
        hal3aBufferDepth = hal3aStaticInfo.ai3a_buf_depth;
        APPEND_LOGD(oss, "ai3a_buf_depth(", hal3aBufferDepth, ")");
      }
      break;
    case camcoordinator::PrivateDma::CamSV:
      hal3aBufferDepth = hal3aStaticInfo.camsv_buf_depth;
      APPEND_LOGD(oss, "camsv_buf_depth(", hal3aBufferDepth, ")");
      break;
    case camcoordinator::PrivateDma::MRaw0:
      hal3aBufferDepth = hal3aStaticInfo.mraw_buf_depth;
      APPEND_LOGD(oss, "mraw_buf_depth(", hal3aBufferDepth, ")");
      break;
    case camcoordinator::PrivateDma::MRawCFG:
      APPEND_LOGD(oss, "no need mraw_cfg_buf_depth");
      break;
    case camcoordinator::PrivateDma::IMGO:
      hal3aBufferDepth = hal3aStaticInfo.mraw_buf_depth;
      APPEND_LOGD(oss, "mraw_buf_depth(", hal3aBufferDepth, ")");
      break;
    default:
      APPEND_LOGD(oss, "unAssigned PrivateDma(", mwNodeId, ")");
      break;
  }
  bufferDepth += hal3aBufferDepth;
  MY_LOGD("sensorId(%d) mwNodeId(%d/%s) %s totalBufferDepth(%d)" ,
      sensorId, mwNodeId, StringProvider::toString(mwNodeId).c_str(),
      oss.str().c_str() , bufferDepth);
  return bufferDepth;
}
/******************************************************************************
 *
 ******************************************************************************/
auto
PrivateNodeHelper::
mapToDrvNodeId(
    const PrivateDma queryNodeId)
-> pipemgr::isp7::NodeId {
  auto drvNodeId = mapPrivateDma(queryNodeId);
  if (drvNodeId == pipemgr::isp7::NODE_ID_UNKNOWN) {
    MY_LOGE("mwNodeId(%d) not found", queryNodeId);
  }

  return drvNodeId;
}
/******************************************************************************
 *
 ******************************************************************************/
auto
PrivateNodeHelper::
preSetup(
    const SensorMap<ModeMap<std::shared_ptr<const P1ConfigureParams>>>
      &container,
    const bool bNeedSuperSet,
    const uint32_t rawNum)
-> void {
  mbNeedSetupSuperSet = bNeedSuperSet;

  if (mEnableQueryCamsvPd) {
    SensorInfoHelper sensorInfoHelper;
    std::vector<struct NSCamAfAsst::sensor_mode_info> modeInfos;

    for (const auto& [sensorId, modeMap] : container) {
      auto pdType = sensorInfoHelper.getSensorPDType(sensorId);
      bool bIsPdSensor = (pdType == 2 || pdType == 5 || pdType == 7);

      if (!bIsPdSensor) {
        continue;
      }
      //
      uint32_t sensorDevId = 0;
      SensorStaticInfo sensorStaticInfo;
      if (sensorInfoHelper.querySensorStaticInfo(sensorId, sensorStaticInfo)) {
        sensorDevId = sensorStaticInfo.sensorDevID;
      }

      struct NSCamAfAsst::sensor_mode_info modeInfo;
      modeInfo.sensor_dev_id = sensorDevId;
      modeInfo.sensor_id = sensorId;
      modeInfo.sensor_mode_num = modeMap.size();
      //
      int idx = 0;
      for (const auto& [mode, pP1param] : modeMap) {
        modeInfo.sensor_mode[idx] = mode;
        idx++;
      }
      modeInfos.push_back(modeInfo);
    }
    NSCamAfAsst::updateCamSensorModeInfo(mbNeedSetupSuperSet, modeInfos,
                                         rawNum);
    mLastAfAsstData = modeInfos;
    MY_LOGD("isRawSwitch(%d) rawNum(%d)", mbNeedSetupSuperSet, rawNum);
  }
}
/******************************************************************************
 *
 ******************************************************************************/
auto
PrivateNodeHelper::
setup(
    const SensorMap<ModeMap<std::shared_ptr<const P1ConfigureParams>>>
      &container,
    const SensorMap<std::shared_ptr<CamsysConfigParams>> featureParamMap,
    const std::pair<ExposureBufferType, uint32_t>
        &exposureBufferNumPair,
    const SensorMap<ModeMap<ChannelMap<
        std::shared_ptr<OutResult_P1Configure>>>>& tryBuildResultMap)
-> void {
  // dump exposureBufferNumPair
  if (exposureBufferNumPair.first != ExposureBufferType::NOT_SETTING) {
    const auto& [type, bufferNum] =  exposureBufferNumPair;
    MY_LOGD("user's specified buffer num: "
        "[exposureBufferType(%d) bufferNum(%d)]", type, bufferNum);
  }

  for (auto const& [sensorId, modeMap] : container) {
    for (auto const& [mode, p1param] : modeMap) {
      const auto& privateNodeEnableList = p1param->privateNodeEnableList;
      if (mEnableQueryCamsvPd &&
          privateNodeEnableList & (1 << camcoordinator::CamSV)) {
        mCamSvComputeThreads.push_back(std::async(
            std::launch::async,
            [this](uint32_t const sensorId,
                   const std::shared_ptr<const P1ConfigureParams>& p1param) {
              updatePdInfo(sensorId, p1param);
            },
            sensorId, p1param));
      }

      // public node CamSV dma
      bool bIsRawEngine =
        !(p1param->vStreamInfoList.count(camsys::p1dma::CAMSV));

      if (!bIsRawEngine) {
        continue;
      }

      setupNodeInfos(sensorId, p1param, (featureParamMap.count(sensorId) ?
          featureParamMap.at(sensorId) : nullptr), exposureBufferNumPair,
          tryBuildResultMap);
    }
  }
}
/******************************************************************************
 *
 ******************************************************************************/
auto
PrivateNodeHelper::
setupNodeInfos(
    const uint32_t sensorId,
    const std::shared_ptr<const P1ConfigureParams> &p1ConfigParams,
    const std::shared_ptr<CamsysConfigParams> pFeatureParams,
    const std::pair<ExposureBufferType, uint32_t>&
        exposureBufferNumPair,
    const SensorMap<ModeMap<ChannelMap<
        std::shared_ptr<OutResult_P1Configure>>>>& tryBuildResultMap)
-> void {
  CAM_ULOGM_ASSERT(p1ConfigParams != nullptr,
      "[S:%d] p1param is nullptr", sensorId);

  std::lock_guard<std::mutex> _lk(mLock);
  const auto &privateNodeEnableList = p1ConfigParams->privateNodeEnableList;
  MY_LOGD("[S:%d] privateNodeEnableList(0x%x)",
          sensorId, privateNodeEnableList);

  // FIXME: dirty code
  auto scenario = p1ConfigParams->sensorSetting ?
    p1ConfigParams->sensorSetting->scenario
      : SCENARIO_NONE;

  // updateCfgMeta0Meta1Dma
  {
    bool bRGBWSensor = false;
    if (pFeatureParams &&
        (pFeatureParams->featureId == CamsysConfigParams::NORMAL ||
         pFeatureParams->featureId == CamsysConfigParams::NORMAL_ODT)) {
      const auto &normal = std::get<CamsysConfigParams::Normal>(
          pFeatureParams->feature);
      if (normal.w_ch_enable == 1) {
        bRGBWSensor = true;
      }
    }

    updateCfgMeta0Meta1Dma(sensorId, scenario, CHANNEL_ID_IMG0,
        tryBuildResultMap);
  }

  // addPrivateNodeByQueryDrv of ExtMeta0
  if (privateNodeEnableList & (1 << PrivateDma::ExtMeta0)) {
    if (p1ConfigParams && p1ConfigParams->sensorSetting) {
      uint32_t pipelineSchema = 0;
      if (p1ConfigParams->rawInputType == RawInputType::SENSOR) {
        pipelineSchema |= PipelineSchema::IMAGER;
      } else {
        pipelineSchema |= PipelineSchema::EXTERNAL_ISP;
      }

      if (p1ConfigParams->sensorSetting &&
          p1ConfigParams->sensorSetting->sensorType == SensorType::RAW) {
        pipelineSchema |= PipelineSchema::AP_MIPI_DATA_RAW;
      } else {
        pipelineSchema |= PipelineSchema::AP_MIPI_DATA_YUV;
      }

      addPrivateNodeByQueryDrv(sensorId, CHANNEL_ID_IMG0, PrivateDma::ExtMeta0,
          scenario, pipelineSchema);
    } else {
      MY_LOGW("Need query ExtMeta but no schema !");
    }
  }

  //
  if (privateNodeEnableList & (1 << PrivateDma::IMGO)) {
    updateRawDma(sensorId, scenario, p1ConfigParams, exposureBufferNumPair);
  }
  //
  if (privateNodeEnableList & (1 << PrivateDma::RAWI)) {
    updateRawiDma(sensorId, scenario, p1ConfigParams);
  }

  // addPrivateNodeLocked of AiAwb
  if (privateNodeEnableList & (1 << PrivateDma::AiAwb)) {
    PrivateDma mwNodeId = PrivateDma::AiAwb;
    MSize dmaImgSize;
    uint32_t stride = 0;
    NSCam::EImageFormat format = eImgFmt_UNKNOWN;

    if (mAiseg_fo_enable) {
      auto pAiseghal = AisegHal::createInstance(sensorId);
      if (pAiseghal) {
        aiseg_config_info_t aiseg_config_info;
        pAiseghal->getConfig(aiseg_config_info);

        if (aiseg_config_info.aiseg_enable) {
          dmaImgSize.w = aiseg_config_info.ai3ao_width;
          dmaImgSize.h = aiseg_config_info.ai3ao_height;
          stride = aiseg_config_info.ai3ao_stride_size;
          format = aiseg_config_info.ai3ao_format;
        }
      }
    } else {
      mtk::hal3a::mtk_hal3a_static_info hal3a_info;
      if (p1ConfigParams->sensorSetting) {
        hal3a_info.policy.is_hsf = p1ConfigParams->sensorSetting->hsf_en;
      }
      if (mtk::hal3a::IHal3AAssist::get3AStaticInfo(sensorId,
                                                    hal3a_info) == 0) {
        if (hal3a_info.ai3a_static_info.ai3a_enable) {
          dmaImgSize.w = hal3a_info.ai3a_static_info.aiseg_width;
          dmaImgSize.h = hal3a_info.ai3a_static_info.aiseg_height;
          stride = hal3a_info.ai3a_static_info.aiseg_stride_size;
          format = hal3a_info.ai3a_static_info.ai3ao_format;
        }
      }
    }

    auto pNodeInfo = std::make_shared<NodeInfo>(
      NodeInfo{
        .size = dmaImgSize,
        .stride = stride,
        .format = format,
        .drvNodeId = mapToDrvNodeId(mwNodeId),
        .bufferDepth = getbufferDepth(sensorId, mwNodeId),
    });

    addPrivateNodeLocked(sensorId, scenario,
                         CHANNEL_ID_IMG0, mwNodeId, pNodeInfo);

    MY_LOGD("[S:%d] add aiawb info: size(%dx%d) stride(%" PRIu32 ")"
            " format(%" PRIu32 ")",
            sensorId, dmaImgSize.w, dmaImgSize.h, stride, format);
  }
}
/******************************************************************************
 *
 ******************************************************************************/
auto
PrivateNodeHelper::
updateCfgMeta0Meta1Dma(
    const uint32_t sensorId,
    const Mode_T mode,
    const ChannelId_T channelId,
    const SensorMap<ModeMap<ChannelMap<
        std::shared_ptr<OutResult_P1Configure>>>>& tryBuildResultMap)
-> void {
  CAM_ULOGM_ASSERT(
      (tryBuildResultMap.count(sensorId) &&
      tryBuildResultMap.at(sensorId).count(mode) &&
      tryBuildResultMap.at(sensorId).at(mode).count(channelId) &&
      tryBuildResultMap.at(sensorId).at(mode).at(channelId)),
      "[S:%d M:%d C:%d] can't found in trybuild result !",
      sensorId, mode, channelId);

  const auto &resultMetaSize =
      tryBuildResultMap.at(sensorId).at(mode).at(channelId)->metaSizeResult;

  //
  SensorInfoHelper sensorInfoHelper;
  auto pdType = sensorInfoHelper.getSensorPDType(sensorId);
  auto bIsPDE = (pdType == 1);

  // get stride & sizeImage
  // FIXME(MTK) : put it to P1DrvInfoHelper
  const auto pPipeMgr = pipemgr::isp7::IPipeMgr::getInstance();
  const auto pPipeCapability = pPipeMgr->getCapabilityConsultant();
  pipemgr::isp7::PDESize pdeSize;
  pPipeCapability->queryPDESize(pdeSize);

  std::lock_guard<std::mutex> _lk(mMetaCfgMapLock);
  if (mMetaCfgMap.count(sensorId) && mMetaCfgMap.at(sensorId).count(mode)) {
    auto& metaCfgMap = mMetaCfgMap.at(sensorId).at(mode);
    for (auto& [updateNodeId, pUpdateNodeInfo] : metaCfgMap) {
      uint32_t size = 0;
      if (updateNodeId == PrivateDma::CFG) {
        size = resultMetaSize.min_meta_cfg_size;
        pUpdateNodeInfo->caci_size = resultMetaSize.caci_size;
        pUpdateNodeInfo->cac_w = resultMetaSize.cac_w;
        pUpdateNodeInfo->cac_h = resultMetaSize.cac_h;
        if (bIsPDE) {
          pUpdateNodeInfo->pdeInfo.pdi_max_size = pdeSize.pdi_max_size;
        }
      } else if (updateNodeId == PrivateDma::Meta0) {
        size = resultMetaSize.min_meta0_size;
        if (bIsPDE) {
          pUpdateNodeInfo->pdeInfo.pdo_max_size = pdeSize.pdo_max_size;
        }
      } else if (updateNodeId == PrivateDma::Meta1) {
        size = resultMetaSize.min_meta1_size;
      }

      MY_LOGD("[S:%d M:%d MW_N:%d/%s] get dynamic meta size(%d) "
          "pdi_max_size(%d) pdo_max_size(%d) caci_size(%d)",
          sensorId, mode, updateNodeId,
          StringProvider::toString(updateNodeId).c_str(), size,
          pdeSize.pdi_max_size, pdeSize.pdo_max_size, resultMetaSize.caci_size);

      pUpdateNodeInfo->size.w = size;
      pUpdateNodeInfo->size.h = 1;
      pUpdateNodeInfo->stride = size;
      pUpdateNodeInfo->sizeImage = size;
      {
        std::lock_guard<std::mutex> lk(mDmaInfoMapLock);
        mGlobalPrivateDmaMap[sensorId][mode][channelId][updateNodeId] =
            pUpdateNodeInfo;
      }
    }
  }
}
/******************************************************************************
 *
 ******************************************************************************/
auto PrivateNodeHelper::updateRawDma(
    const uint32_t sensorId,
    const Mode_T mode,
    const std::shared_ptr<const P1ConfigureParams> &p1ConfigParams,
    const std::pair<ExposureBufferType, uint32_t>&
        exposureBufferNumPair)
-> void {
  int32_t forcePrivateRawFormat = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.privateraw.format", 0);

  PrivateDma mwNodeId = PrivateDma::IMGO;
  auto drvNodeId = mapToDrvNodeId(mwNodeId);
  auto channelId = pipemgr::isp7::CHANNEL_ID_IMG0;
  auto pNodeInfo = std::make_shared<NodeInfo>();
  //
  SensorStaticInfo sensorStaticInfo;
  SensorInfoHelper sensorInfoHelper;
  if (sensorInfoHelper.querySensorStaticInfo(sensorId, sensorStaticInfo)) {
    pNodeInfo->sensorFormatOrder = sensorStaticInfo.sensorFormatOrder;
  } else {
    CAM_ULOGM_ASSERT(false, "query sensorFormatOrder failed !");
  }

  if (p1ConfigParams->vStreamInfoList.count(camsys::p1dma::FULL_RAW) > 0) {
    auto info = p1ConfigParams->vStreamInfoList.at(camsys::p1dma::FULL_RAW);
    pNodeInfo->size = info->size;
    pNodeInfo->stride = info->stride;
    pNodeInfo->format = info->format;
    pNodeInfo->drvNodeId = drvNodeId;
    if (exposureBufferNumPair.first == ExposureBuffer_ONLY_SE) {
      pNodeInfo->bufferDepth = exposureBufferNumPair.second;
      pNodeInfo->exposureBufferType = ExposureBuffer_ONLY_SE;
      MY_LOGD("User defide IMGO bufferDepth(%d) on exposureBufferType(%d)",
          pNodeInfo->bufferDepth, pNodeInfo->exposureBufferType);
    } else {
      pNodeInfo->bufferDepth = getbufferDepth(sensorId, mwNodeId);
    }
  } else {
    SensorMap<std::shared_ptr<const P1ConfigureParams>> p1ConfigParamsMap;
    auto temp = std::make_shared<P1ConfigureParams>();
    temp->sensorSetting = p1ConfigParams->sensorSetting;
    p1ConfigParamsMap[sensorId] = temp;
    //
    pNodeInfo->size = p1ConfigParams->sensorSetting->size;
    pNodeInfo->stride = 0;
    pNodeInfo->format =
        forcePrivateRawFormat ? forcePrivateRawFormat : eImgFmt_BAYER10;
    pNodeInfo->drvNodeId = drvNodeId;
    if (exposureBufferNumPair.first == ExposureBuffer_ONLY_SE) {
      pNodeInfo->bufferDepth = exposureBufferNumPair.second;
      pNodeInfo->exposureBufferType = ExposureBuffer_ONLY_SE;
      MY_LOGD("User defide IMGO bufferDepth(%d) on exposureBufferType(%d)",
          pNodeInfo->bufferDepth, pNodeInfo->exposureBufferType);
    } else {
      pNodeInfo->bufferDepth = getbufferDepth(sensorId, mwNodeId);
    }
    //
    SensorMap<ChannelNodeInfosMap_T> privateNodeInfos;
    privateNodeInfos[sensorId][channelId] = std::make_shared<NodeInfoVec_T>();
    privateNodeInfos[sensorId][channelId]->push_back(pNodeInfo);
    //
    TryBuildResult tryBuildResult;
    auto ret = mpCamsysMgr->tryBuild(p1ConfigParamsMap, privateNodeInfos,
                                     tryBuildResult);

    // parse trybuild result
    if (tryBuildResult.resultMap.count(sensorId) > 0 &&
        tryBuildResult.resultMap[sensorId].count(channelId) > 0) {
      auto&& configureResult = tryBuildResult.resultMap[sensorId][channelId];
      if (configureResult.get() &&
          configureResult->vStreamInfoList.count(drvNodeId) > 0) {
         auto&& drvNodeInfo = configureResult->vStreamInfoList.at(drvNodeId);
         pNodeInfo->stride = drvNodeInfo->stride;
         pNodeInfo->sizeImage = drvNodeInfo->sizeImage;
      }
    }
  }

  addPrivateNodeLocked(sensorId, mode, pipemgr::isp7::CHANNEL_ID_IMG0,
                       mwNodeId, pNodeInfo);
  MY_LOGD("[S:%d M:%d] add Private Raw node, forceFormat:%d, info: %s",
          sensorId, mode, forcePrivateRawFormat, pNodeInfo->toStr().c_str());
}
/******************************************************************************
 *
 ******************************************************************************/
auto PrivateNodeHelper::updateRawiDma(
    const uint32_t sensorId,
    const Mode_T mode,
    const std::shared_ptr<const P1ConfigureParams> &p1ConfigParams)
-> void {
  // odt
  std::map<int, TuningUtils::mtk_tuning_cfg_subitem> rawiInfoMap;
  auto odt = NSCam::TuningUtils::IOdtUtils::getInstance(sensorId);

  if (!odt->get_rawi_info(rawiInfoMap)) {
    MY_LOGW("[S:%d M:%d] get_rawi_info failed!", sensorId, mode);
    return;
  }

  auto channelId = pipemgr::isp7::CHANNEL_ID_IMG0;
  PrivateDma mwNodeId = PrivateDma::RAWI;
  auto drvNodeId = mapToDrvNodeId(mwNodeId);
  auto pNodeInfo = std::make_shared<NodeInfo>(
    NodeInfo{
      .drvNodeId = drvNodeId,
      .bufferDepth = getbufferDepth(sensorId, mwNodeId) });

  if (rawiInfoMap.count(mode)) {
    const auto& rawiInfo = rawiInfoMap.at(mode);
    pNodeInfo->size = MSize(rawiInfo.imageWidth, rawiInfo.imageHeight);
    pNodeInfo->stride = rawiInfo.imageStride;
    pNodeInfo->format = rawiInfo.imageFormat;
    MY_LOGD("[S:%d M:%d] get_rawi_info size:%dx%d stride:%d format:%d",
            sensorId, mode, rawiInfo.imageWidth, rawiInfo.imageHeight,
            rawiInfo.imageStride, rawiInfo.imageFormat);
  } else {
    // May NDD dump in video mode, but APP launch at photo mode first when ODT.
    // In this case, OdtUtil has no such photo SensorMode, so force to generate
    // raw info.
    if (p1ConfigParams->vStreamInfoList.count(camsys::p1dma::FULL_RAW) > 0) {
      // If MW has IMGO node.
      auto info = p1ConfigParams->vStreamInfoList.at(camsys::p1dma::FULL_RAW);
      pNodeInfo->size = info->size;
      pNodeInfo->stride = info->stride;
      pNodeInfo->format = info->format;
      MY_LOGD("[S:%d M:%d] gen rawi_info by MW setting.", sensorId, mode);
    } else {
      // If MW has no IMGO node, force generate it.
      SensorMap<std::shared_ptr<const P1ConfigureParams>> p1ConfigParamsMap;
      auto temp = std::make_shared<P1ConfigureParams>();
      temp->sensorSetting = p1ConfigParams->sensorSetting;
      p1ConfigParamsMap[sensorId] = temp;
      //
      pNodeInfo->size = p1ConfigParams->sensorSetting->size;
      pNodeInfo->stride = 0;
      //
      SensorMap<ChannelNodeInfosMap_T> privateNodeInfos;
      privateNodeInfos[sensorId][channelId] = std::make_shared<NodeInfoVec_T>();
      privateNodeInfos[sensorId][channelId]->push_back(pNodeInfo);
      //
      TryBuildResult tryBuildResult;
      auto ret = mpCamsysMgr->tryBuild(p1ConfigParamsMap, privateNodeInfos,
                                       tryBuildResult);

      // parse trybuild result
      if (tryBuildResult.resultMap.count(sensorId) > 0 &&
          tryBuildResult.resultMap[sensorId].count(channelId) > 0) {
        auto&& configureResult = tryBuildResult.resultMap[sensorId][channelId];
        if (configureResult.get() &&
            configureResult->vStreamInfoList.count(drvNodeId) > 0) {
           auto&& drvNodeInfo = configureResult->vStreamInfoList.at(drvNodeId);
           pNodeInfo->stride = drvNodeInfo->stride;
           pNodeInfo->sizeImage = drvNodeInfo->sizeImage;
        }
      }

      MY_LOGD("[S:%d M:%d] no rawi info in odt map and MW setting"
              ", gen rawi_info by sensor setting", sensorId, mode);
    }
  }

  addPrivateNodeLocked(sensorId, mode, channelId, mwNodeId, pNodeInfo);
  MY_LOGD("[S:%d M:%d] add RawI node, info: %s",
          sensorId, mode, pNodeInfo->toStr().c_str());
}

/******************************************************************************
 *
 ******************************************************************************/
auto
PrivateNodeHelper::
updatePdInfo(
    const uint32_t sensorId,
    const std::shared_ptr<const P1ConfigureParams> &p1ConfigParams)
-> bool {
  if (!p1ConfigParams->sensorSetting) {
    return true;
  }

  SensorInfoHelper sensorInfoHelper;
  auto pdType = sensorInfoHelper.getSensorPDType(sensorId);
  uint32_t sensorDevId = 0;
  SensorStaticInfo sensorStaticInfo;
  if (sensorInfoHelper.querySensorStaticInfo(sensorId, sensorStaticInfo)) {
    sensorDevId = sensorStaticInfo.sensorDevID;
  }

  bool bIsPDE = (pdType == 1);
  bool bIsPdSensor = (bIsPDE || pdType == 2 || pdType == 5 || pdType == 7);

  MY_LOGI("sensorId(%" PRIu32 ") SensorDevId(%" PRIu32 ") PDType(%" PRIu32 ") "
          "support PD(%d)"
          , sensorId, sensorDevId, pdType, bIsPdSensor);

  if (!bIsPdSensor) {
    return true;
  }

  if (bIsPDE) {
    return true;  // move the logic to updateCfgMeta0Meta1Dma()
  }

  // CamSv Pd defined value.
  // It can ref. to include/mtkcam-interfaces/hw/sensor/IHalSensor.h
  // PDAF_Support
  const auto scenario = p1ConfigParams->sensorSetting->scenario;
  SensorVCInfo2 sensorVCInfo2;
  if (!sensorInfoHelper.getSensorPDVCInfo2(
        sensorId, scenario, sensorVCInfo2)) {
    MY_LOGE("get format and PD Size Failed");
    return false;
  }

  for (const auto& info : sensorVCInfo2.vcInfo2s) {
    MUINT16 imageFormat = info.VC_OUTPUT_FORMAT;
    MUINT16 vcFeature = info.VC_FEATURE;
    MUINT16 vcDataType = info.VC_DataType;
    MUINT16 vcDtRemap = info.DT_REMAP_TO_TYPE;

    if (vcFeature < VC_PDAF_MIN_NUM || VC_PDAF_MAX_NUM <= vcFeature) {
      MY_LOGD("skip vcFeature(%" PRIu16 ")", vcFeature);
      continue;
    }

    uint32_t convertedFormat;
    if (!P1DrvInfoHelper::convertSensorRawFormatToDriver(
      imageFormat, convertedFormat)) {
      CAM_ULOGM_ASSERT(false, "unexpected image format");
    }

    ChannelId_T channelId = (ChannelId_T)info.pad;
    MSize pdSize = {
      info.VC_SIZEH_PIXEL,
      info.VC_SIZEV,
    };

    MY_LOGD("[S:%d M:%d C:%d] pdSize.w(%" PRIu16 "), pdSize.h(%" PRIu16 ")"
            ", vcFeature(%" PRIu16 "), imageFormat(%" PRIu16 ")"
            ", convertedFormat(%" PRIu32 ")",
            sensorId, scenario, channelId, pdSize.w, pdSize.h, vcFeature,
            imageFormat, convertedFormat);

    struct NSCamAfAsst::mtk_pdp_info pdpInfo {
      .camera_num = 0,
      .sensor_id = sensorId,
      .sensor_dev_id = sensorDevId,
      .sensor_mode = scenario,
      .vc_feature = vcFeature,
      .vc_datatype = (vcDtRemap > 0) ? static_cast<uint32_t>(0x2B) : vcDataType,
      .vc_size_h = static_cast<uint32_t>(pdSize.w),
      .vc_size_v = static_cast<uint32_t>(pdSize.h)
    };
    struct NSCamAfAsst::mtk_pdp_result pdpResult;

    if (NSCamAfAsst::is_PDP_support(pdpInfo, &pdpResult,
          nullptr/*o_pdp_tuning*/) == true) {
      MY_LOGD("[S:%d M:%d C:%d] use MRAW", sensorId, scenario, channelId);

      // MRaw0
      {
        PrivateDma mwNodeId = PrivateDma::MRaw0;
        auto pNodeInfo = std::make_shared<NodeInfo>(
          NodeInfo {
            .size = MSize(pdpResult.width, pdpResult.height),
            .stride = pdpResult.stride,
            .format = convertedFormat,
            .sizeImage = pdpResult.sizeImage,
            .drvNodeId = mapToDrvNodeId(mwNodeId),
            .vcFeature = vcFeature,
            .bufferDepth = getbufferDepth(sensorId, mwNodeId),
        });
        addPrivateNodeLocked(sensorId, scenario,
                             channelId, mwNodeId, pNodeInfo);
      }

      // MRawCFG
      {
        PrivateDma mwNodeId = PrivateDma::MRawCFG;
        uint32_t dataformat = 0;
        uint32_t bufferSize = 0;
        auto drvNode = mapToDrvNodeId(mwNodeId);

        CAM_ULOGM_ASSERT(drvNode != pipemgr::isp7::NODE_ID_UNKNOWN,
                         "mwNodeId(%d) doesn't exist in mapping table",
                         mwNodeId);

        if (!P1DrvInfoHelper::queryMetaFormat(drvNode, dataformat,
                                              bufferSize)) {
          MY_LOGE("createPrivateNodeInfo failed, sensorId:%d, "
                  "channelId:%d, mwNodeId:%d/%s", sensorId, channelId, mwNodeId,
                  StringProvider::toString(mwNodeId).c_str());
          return false;
        }

        auto pNodeInfo = std::make_shared<NodeInfo>(
          NodeInfo {
            .size = MSize(bufferSize, 1),
            .stride = bufferSize,
            .format = dataformat,
            .bufferDepth = getbufferDepth(sensorId, mwNodeId),
            .drvNodeId = drvNode,
            .vcFeature = vcFeature,
        });
        addPrivateNodeLocked(sensorId, scenario,
                             channelId, mwNodeId, pNodeInfo);
      }
    } else {
      // cam sv part, need tryBuild to get stride and sizeImage
      MY_LOGD("[S:%d M:%d C:%d] use CAMSV", sensorId, scenario, channelId);
      PrivateDma mwNodeId = PrivateDma::CamSV;
      auto drvNode = mapToDrvNodeId(mwNodeId);

      CAM_ULOGM_ASSERT(drvNode != pipemgr::isp7::NODE_ID_UNKNOWN,
                    "mwNodeId(%d/%s) doesn't exist in mapping table", mwNodeId,
                    StringProvider::toString(mwNodeId).c_str());

      uint32_t convertedImageFormat = convertedFormat;
      if (NSCamAfAsst::EnablePDRawUnpack(sensorDevId)) {
        if (!P1DrvInfoHelper::convertRawFormatToUnpackFormat(
          convertedFormat, convertedImageFormat)) {
          MY_LOGI("not support image unpack format");
        }
      }

      auto pNodeInfo = std::make_shared<NodeInfo>(
        NodeInfo {
          .size = pdSize,
          .format = convertedImageFormat,
          .drvNodeId = drvNode,
          .vcFeature = vcFeature,
          .bufferDepth = getbufferDepth(sensorId, mwNodeId)
      });

      // create map for assign sensorSetting
      SensorMap<std::shared_ptr<const P1ConfigureParams>> p1ConfigParamsMap;
      auto temp = std::make_shared<P1ConfigureParams>();
      temp->sensorSetting = p1ConfigParams->sensorSetting;
      p1ConfigParamsMap[sensorId] = temp;

      SensorMap<ChannelNodeInfosMap_T> privateNodeInfos;
      privateNodeInfos[sensorId][channelId] =
          std::make_shared<NodeInfoVec_T>(NodeInfoVec_T{pNodeInfo});

      TryBuildResult tryBuildResult;
      auto camsysState = mpCamsysMgr->tryBuild(
          p1ConfigParamsMap, privateNodeInfos, tryBuildResult);
      auto tbState = camsysState[sensorId][channelId];

      CAM_ULOGM_ASSERT(tbState == TRYBUILD_OK ||
                       tbState == TRYBUILD_SUGGESTION_STREAM,
                       "query camsv stride fail");

      // get stride & sizeImage
      if (tryBuildResult.resultMap.count(sensorId) > 0 &&
          tryBuildResult.resultMap[sensorId].count(channelId) > 0) {
        auto&& configureResult =
            tryBuildResult.resultMap[sensorId][channelId];
        if (configureResult.get() &&
            configureResult->vStreamInfoList.count(drvNode) > 0) {
          auto&& info = configureResult->vStreamInfoList.at(drvNode);

          // update camsv pd info to private node helper.
          pNodeInfo->stride = info->stride;
          pNodeInfo->sizeImage = info->sizeImage;

          addPrivateNodeLocked(sensorId, scenario,
                               channelId, mwNodeId, pNodeInfo);
        } else {
          MY_LOGE("Get drvNode(%d) stride failed !", drvNode);
        }
      } else {
        MY_LOGE("Get channelId(%d) stride failed !", channelId);
      }
    }
  }

  return true;
}
/******************************************************************************
 *
 ******************************************************************************/
auto
PrivateNodeHelper::
waitSetupDone()
-> bool {
  for (auto& item : mCamSvComputeThreads) {
    item.get();
  }
  mCamSvComputeThreads.clear();

  return true;
}
/******************************************************************************
 * always keep max buffer size if:
 * 1. multiple sensor use the same camsv or MRAW
 * 2. the same sensor multiple sensor mode use the same camsv & MRAW
 ******************************************************************************/
auto
PrivateNodeHelper::
setupPrivateDmaSuperSetInfo(
    const SensorMap<ModeMap<ChannelMap<NodeInfoMap_T>>>& globalPrivateDmaMap)
-> SensorMap<ModeMap<ChannelMap<NodeInfoMap_T>>> {
  std::ostringstream oss_ori;
  std::ostringstream oss_no;

  ChannelMap<NodeInfoMap_T> superSetChannelMap;
  for (const auto& [sensorId, globalModeMap] : globalPrivateDmaMap) {
    for (const auto& [mode, globalChannelMap] : globalModeMap) {
      for (const auto& [channelId, globalNodeInfoMap] : globalChannelMap) {
        for (const auto& [mwNodeId, nodeInfo] : globalNodeInfoMap) {
          if (nodeInfo != nullptr &&
              (!superSetChannelMap.count(channelId) ||
              !superSetChannelMap.at(channelId).count(mwNodeId))) {
            superSetChannelMap[channelId][mwNodeId] =
                std::make_shared<NodeInfo>(NodeInfo{
                  .size = MSize(0, 0),
                  .stride = nodeInfo->stride,
                  .format = eImgFmt_BAYER8_BGGR,
                  .bufferDepth = nodeInfo->bufferDepth,
                  .drvNodeId = nodeInfo->drvNodeId,
                  .vcFeature = nodeInfo->vcFeature,
                  .sizeImage = nodeInfo->sizeImage,
                  .rawFormat = nodeInfo->rawFormat,
                });
          }
        }
      }
    }
  }

  SensorMap<ModeMap<ChannelMap<NodeInfoMap_T>>> out;
  for (const auto& [sensorId, globalModeMap] : globalPrivateDmaMap) {
    for (const auto& [mode, globalChannelMap] : globalModeMap) {
      out[sensorId][mode] = globalChannelMap;
      for (const auto& [channelId, nodeInfoMap] : superSetChannelMap) {
        for (const auto& [mwNodeId, nodeInfo] : nodeInfoMap) {
          if (!globalChannelMap.count(channelId)) {
            out[sensorId][mode].emplace(channelId, nodeInfoMap);
            APPEND_LOGD(oss_no, " noC(", sensorId, ",", mode, ",");
            APPEND_LOGD(oss_no, channelId, ",", mwNodeId, "/",
                StringProvider::toString(mwNodeId).c_str(), ")");
          } else if (!globalChannelMap.at(channelId).count(mwNodeId)) {
            out[sensorId][mode][channelId].emplace(mwNodeId, nodeInfo);
            APPEND_LOGD(oss_no, " noN(", sensorId, ",", mode, ",");
            APPEND_LOGD(oss_no, channelId, ",", mwNodeId, "/",
                StringProvider::toString(mwNodeId).c_str(), ")");
          } else {  // has this node
            APPEND_LOGD(oss_ori, " ori(", sensorId, ",", mode, ",");
            APPEND_LOGD(oss_ori, channelId, ",", mwNodeId, "/",
                StringProvider::toString(mwNodeId).c_str(), ")");
          }
        }
      }
    }
  }
  MY_LOGD_IF(mLogLevel >= 1, "ori: (S, M, C, N):%s", oss_ori.str().c_str());
  MY_LOGD("superset add: (S, M, C, N):%s", oss_no.str().c_str());
  return out;
}
/******************************************************************************
 * for CamCtrl
 ******************************************************************************/
auto
PrivateNodeHelper::
getAllPrivateNodeInfo(
    const uint32_t sensorId,
    const PrivateDma mwNodeId)
-> ModeMap<ChannelMap<std::shared_ptr<NodeInfo>>> {
  waitSetupDone();
  std::lock_guard<std::mutex> _lk(mDmaInfoMapLock);

  ModeMap<ChannelMap<std::shared_ptr<NodeInfo>>> res;

  if (mGlobalPrivateDmaMap.count(sensorId) == 0) {
    MY_LOGE("[S:%d N:%d/%s] get failed !", sensorId, mwNodeId,
        StringProvider::toString(mwNodeId).c_str());
    return res;
  }

  auto modeMap = mGlobalPrivateDmaMap.at(sensorId);

  std::ostringstream oss;
  APPEND_LOGD(oss, "get mwNode(", mwNodeId, "/",
              StringProvider::toString(mwNodeId) + ")");
  APPEND_LOGD(oss, " from ", "(S, M, C, Info) :");
  for (const auto& [mode, channelMap] : modeMap) {
    for (const auto& [channelId, nodeInfoMap] : channelMap) {
      if (nodeInfoMap.count(mwNodeId) > 0) {
        APPEND_LOGD(oss, " (", sensorId, ", ", mode, ", ", channelId);
        APPEND_LOGD(oss, ", ", nodeInfoMap.at(mwNodeId)->toStr(), ")");
        res[mode][channelId] = nodeInfoMap.at(mwNodeId);
      }
    }
  }

  MY_LONGSTR_LOGD(oss.str());
  return res;
}
/******************************************************************************
 * for configuration after flushing
 ******************************************************************************/
auto
PrivateNodeHelper::
reconfigureAfAsst(
    const uint32_t rawNum)
-> bool {
  std::lock_guard<std::mutex> _lk(mLock);

  if (mEnableQueryCamsvPd) {
    NSCamAfAsst::updateCamSensorModeInfo(mbNeedSetupSuperSet, mLastAfAsstData,
                                         rawNum);
    MY_LOGD("reconfigureAfAsst isRawSwitch(%d) rawNum(%d)",
        mbNeedSetupSuperSet, rawNum);
  }

  return true;
}
/******************************************************************************
 * for apply
 ******************************************************************************/
auto
PrivateNodeHelper::
getAllChannelIdNodeInfoMap(
    const uint32_t caller,
    const uint32_t frameNo,
    SensorMap<std::shared_ptr<const P1ConfigureParams>> const&
        p1ConfigParamsMap)
-> SensorMap<ChannelNodeInfosMap_T> {
  waitSetupDone();
  std::lock_guard<std::mutex> _lk(mDmaInfoMapLock);

  // for raw switch
  auto privateDmaMap = mbNeedSetupSuperSet ?
      setupPrivateDmaSuperSetInfo(mGlobalPrivateDmaMap) : mGlobalPrivateDmaMap;

  SensorMap<ChannelNodeInfosMap_T> privateNodeSuperSet;
  for (const auto& [sensorId, modeMap] : privateDmaMap) {
    std::string str;
    str += "[S:" + ((caller == -1) ? "None" : std::to_string(caller));
    str += " F:" + ((frameNo == -1) ? "None" : std::to_string(frameNo));
    str += "] (sensorId, mode, channelId, mwNodeId, drvNodeId, size): ";
    for (const auto& [mode, channelMap] : modeMap) {
      if (p1ConfigParamsMap.count(sensorId)) {
        const auto pP1param = p1ConfigParamsMap.at(sensorId);
        if (pP1param->sensorSetting != nullptr) {
          if (pP1param->sensorSetting->scenario != mode) {
            continue;
          }
        }
      }

      for (const auto& [channelId, nodeInfoMap] : channelMap) {
        privateNodeSuperSet[sensorId][channelId] =
            std::make_shared<NodeInfoVec_T>();

        for (const auto& [mwNodeId, pNodeInfo] : nodeInfoMap) {
          auto pNode = std::make_shared<NodeInfo>(
            NodeInfo {
              .size = pNodeInfo->size,
              .stride = pNodeInfo->stride,
              .format = pNodeInfo->format,
              .bufferDepth = pNodeInfo->bufferDepth,
              .drvNodeId = pNodeInfo->drvNodeId,
              .vcFeature = pNodeInfo->vcFeature,
              .sizeImage = pNodeInfo->sizeImage,
              .rawFormat = pNodeInfo->rawFormat,
          });
          privateNodeSuperSet[sensorId][channelId]->push_back(pNode);

          str += "("
              + std::to_string(sensorId) + ", "
              + std::to_string(mode) + ", "
              + std::to_string(channelId) + ", "
              + std::to_string(mwNodeId) + "/"
              + StringProvider::toString(mwNodeId) + ", "
              + std::to_string(pNodeInfo->drvNodeId) + "/"
              + StringProvider::toString(pNodeInfo->drvNodeId) + ", "
              + std::to_string(pNodeInfo->size.w) + "x"
              + std::to_string(pNodeInfo->size.h) + ") ";
        }
      }
    }

    // Add another channels about seamless
    if (privateDmaMap.count(sensorId)) {
      const auto &channelNodeInfosMap = privateDmaMap.at(sensorId);

      for (const auto& [mode, channelMap] : channelNodeInfosMap) {
        for (const auto& [channelId, nodeInfoMap] : channelMap) {
          if (privateNodeSuperSet.count(sensorId) &&
              privateNodeSuperSet.at(sensorId).count(channelId) == 0) {
            privateNodeSuperSet[sensorId][channelId] =
                std::make_shared<NodeInfoVec_T>();
            for (const auto& [mwNodeId, pNodeInfo] : nodeInfoMap) {
              auto pNode = std::make_shared<NodeInfo>(
                NodeInfo {
                  .size = MSize(0, 0),
                  .stride = pNodeInfo->stride,
                  .format = eImgFmt_BAYER8_BGGR,
                  .bufferDepth = pNodeInfo->bufferDepth,
                  .drvNodeId = pNodeInfo->drvNodeId,
                  .vcFeature = pNodeInfo->vcFeature,
                  .sizeImage = pNodeInfo->sizeImage,
                  .rawFormat = pNodeInfo->rawFormat,
              });
              privateNodeSuperSet[sensorId][channelId]->push_back(pNode);
              str += "AddThisNode("
                  + std::to_string(sensorId) + ", "
                  + std::to_string(mode) + ", "
                  + std::to_string(channelId) + ", "
                  + std::to_string(mwNodeId) + ", "
                  + std::to_string(pNode->drvNodeId) + ", "
                  + std::to_string(pNode->size.w) + "x"
                  + std::to_string(pNode->size.h) + ") ";
            }
          }
        }
      }
    }

    // add extra private RAW if public RAW exist
    // TODO(MTK): add log and more comment
    if (p1ConfigParamsMap.count(sensorId)) {
      const auto pP1param = p1ConfigParamsMap.at(sensorId);
      const auto &pPublicNodes = pP1param->vStreamInfoList;
      if (pPublicNodes.count(p1dma::FULL_RAW) > 0) {
        // check private Raw exist or not
        auto pvNodes = privateNodeSuperSet[sensorId][CHANNEL_ID_IMG0];
        auto privateRaw = std::find_if(pvNodes->begin(), pvNodes->end(),
          [](std::shared_ptr<NodeInfo> pNode) {
            return (pNode->drvNodeId == mapToDrvNodeId(camcoordinator::IMGO));
        });

        if (privateRaw == pvNodes->end()) {
          auto pPublicRawStream = pPublicNodes.at(p1dma::FULL_RAW);

          pvNodes->emplace_back(std::make_shared<NodeInfo>());
          auto &node = pvNodes->back();
          //
          node->size      = pPublicRawStream->size;
          node->format    = pPublicRawStream->format;
          node->stride    = pPublicRawStream->stride;
          node->rawFormat = pPublicRawStream->rawType;
          node->drvNodeId = mapToDrvNodeId(camcoordinator::IMGO);
        }
      }
    }

    MY_LONGSTR_LOGD(str);
  }
  return privateNodeSuperSet;
}
/******************************************************************************
 *
 ******************************************************************************/
auto
PrivateNodeHelper::
setupMetaCfgMap(
  const uint32_t sensorId,
  const Mode_T mode,
  const std::shared_ptr<const P1ConfigureParams>& pP1Param)
-> void {
  std::lock_guard<std::mutex> _lk(mMetaCfgMapLock);
  const auto& privateNodeEnableList = pP1Param->privateNodeEnableList;
  // set need updateCfg Dma
  if (privateNodeEnableList & (1 << PrivateDma::CFG))
    mMetaCfgMap[sensorId][mode].emplace(PrivateDma::CFG, nullptr);
  if (privateNodeEnableList & (1 << PrivateDma::Meta0))
    mMetaCfgMap[sensorId][mode].emplace(PrivateDma::Meta0, nullptr);
  if (privateNodeEnableList & (1 << PrivateDma::Meta1))
    mMetaCfgMap[sensorId][mode].emplace(PrivateDma::Meta1, nullptr);
}
/******************************************************************************
 *
 ******************************************************************************/
auto
PrivateNodeHelper::
getPrivateNodeHelperTryBuildInput(
  const uint32_t sensorId,
  const Mode_T mode,
  const ChannelId_T channelId,
  const std::shared_ptr<const P1ConfigureParams>& pP1Param,
  const std::shared_ptr<CamsysConfigParams> pFeatureParams,
  const Bin bin,
  const DynamicMetaInfo& dynamicMetaInfo)
-> std::shared_ptr<PrivateNodeHelperTryBuildInput> {
  bool bIsRGBWSensor = false;
  if (pFeatureParams &&
      (pFeatureParams->featureId == CamsysConfigParams::NORMAL ||
        pFeatureParams->featureId == CamsysConfigParams::NORMAL_ODT)) {
    const auto &normal = std::get<CamsysConfigParams::Normal>(
        pFeatureParams->feature);
    if (normal.w_ch_enable == 1) {
      bIsRGBWSensor = true;
    }
  }

  auto mapToSensorFormat = [&, this](const PrivateDma mwNodeId)
      -> uint32_t {
    uint32_t sensorFormat = 0;
    if (mwNodeId == PrivateDma::CFG) {
      sensorFormat = bIsRGBWSensor ?
          pipemgr::isp7::eImgFmt_HW_META_CFG_RGBW :
          pipemgr::isp7::eImgFmt_HW_META_CFG;
    } else if (mwNodeId == PrivateDma::Meta0) {
      sensorFormat = bIsRGBWSensor ?
          pipemgr::isp7::eImgFmt_HW_STT_0_RGBW :
          pipemgr::isp7::eImgFmt_HW_STT_0;
    } else if (mwNodeId == PrivateDma::Meta1) {
      sensorFormat = bIsRGBWSensor ?
          pipemgr::isp7::eImgFmt_HW_STT_1_RGBW :
          pipemgr::isp7::eImgFmt_HW_STT_1;
    }
    CAM_ULOGM_ASSERT(sensorFormat != 0,
        "this privateDmaNode(%d) is not in list", mwNodeId);
    return sensorFormat;
  };

  //
  ChannelNodeInfosMap_T privateNodeInfos;
  privateNodeInfos[channelId] = std::make_shared<NodeInfoVec_T>();
  {
    setupMetaCfgMap(sensorId, mode, pP1Param);
    std::lock_guard<std::mutex> _lk(mMetaCfgMapLock);
    if (mMetaCfgMap.count(sensorId) && mMetaCfgMap.at(sensorId).count(mode)) {
      auto& metaCfgMap = mMetaCfgMap.at(sensorId).at(mode);
      for (auto& [updateNodeId, pUpdateNodeInfo] : metaCfgMap) {
        pUpdateNodeInfo = std::make_shared<NodeInfo>(
          NodeInfo{
            .format = mapToSensorFormat(updateNodeId),
            .drvNodeId = mapToDrvNodeId(updateNodeId),
            .bufferDepth = getbufferDepth(sensorId, updateNodeId)
        });
        privateNodeInfos[channelId]->push_back(pUpdateNodeInfo);
      }
    }
  }

  std::shared_ptr<PrivateNodeHelperTryBuildInput> pOut;
  {
    const auto _sensorId =
        (sensorId != NO_SENSOR) ? sensorId : pP1Param->sourceSensorId;
    const auto _mode =
        (sensorId != NO_SENSOR) ? mode : pP1Param->sourceSensorMode;

    CAM_ULOGM_ASSERT(dynamicMetaInfo.cacSupportMap.count(_sensorId),
        "[S:%d] not exist in dynamicMetaInfo.cacSupportMap", _sensorId);
    CAM_ULOGM_ASSERT(dynamicMetaInfo.aaoBlkNumMap.count(_sensorId),
        "[S:%d] not exist in dynamicMetaInfo.aaoBlkNumMap", _sensorId);
    CAM_ULOGM_ASSERT(dynamicMetaInfo.aaoBlkNumMap.at(_sensorId).count(_mode),
        "[S:%d M:%d] not exist in dynamicMetaInfo.aaoBlkNumMap",
        _sensorId, _mode);
    CAM_ULOGM_ASSERT(dynamicMetaInfo.afoBlkNumMap.count(_sensorId),
        "[S:%d] not exist in dynamicMetaInfo.afoBlkNumMap", _sensorId);
    CAM_ULOGM_ASSERT(dynamicMetaInfo.afoBlkNumMap.at(_sensorId).count(_mode),
        "[S:%d M:%d] not exist in dynamicMetaInfo.afoBlkNumMap",
        _sensorId, _mode);

    //
    SensorInfoHelper sensorInfoHelper;
    uint32_t size_w = 0;
    uint32_t size_h = 0;
    if (pP1Param->sensorSetting) {
      size_w = pP1Param->sensorSetting->size.w;
      size_h = pP1Param->sensorSetting->size.h;
    } else {
      MSize size;
      sensorInfoHelper.getSensorSize(pP1Param->sourceSensorId,
          pP1Param->sourceSensorMode, size);
      size_w = size.w;
      size_h = size.h;
    }

    //
    auto pdType = sensorInfoHelper.getSensorPDType(sensorId);
    auto bIsPDE = (pdType == 1);

    pOut = std::make_shared<PrivateNodeHelperTryBuildInput>(
      PrivateNodeHelperTryBuildInput {
      .privateNodeInfos = privateNodeInfos,
      .dynamicMetaWrap = DynamicMetaWrap {
          .cfg_dataformat = mapToSensorFormat(PrivateDma::CFG),
          .sensor_width = static_cast<uint32_t>(size_w),
          .sensor_height = static_cast<uint32_t>(size_h),
          .bin = bin,
          .cac_support = dynamicMetaInfo.cacSupportMap.at(_sensorId),
          .aao_blk_num = static_cast<uint32_t>(
              dynamicMetaInfo.aaoBlkNumMap.at(_sensorId).at(_mode)),
          .afo_blk_num = static_cast<uint32_t>(
              dynamicMetaInfo.afoBlkNumMap.at(_sensorId).at(_mode)),
          .bRGBW = bIsRGBWSensor,
          .bIsPDE = bIsPDE }
    });
  }

  return pOut;
}
/******************************************************************************
 *
 ******************************************************************************/
auto
PrivateNodeHelper::
setupHal3aInfo(
    const uint32_t sensorId)
-> void {
  std::lock_guard<std::mutex> _lk(mHal3aInfoMapLock);
  if (sensorId != NO_SENSOR) {
    mtk::hal3a::mtk_hal3a_static_info hal3a_info;
    if (mtk::hal3a::IHal3AAssist::get3AStaticInfo(
                                  sensorId, hal3a_info) == 0 ) {
      mHal3aInfoMap.emplace(sensorId, hal3a_info);
    } else {
      MY_LOGE("[S:%d] Cant get 3A buffer depth info", sensorId);
    }
  }
}

}  // namespace camcoordinator
}  // namespace camsys
}  // namespace NSCam
