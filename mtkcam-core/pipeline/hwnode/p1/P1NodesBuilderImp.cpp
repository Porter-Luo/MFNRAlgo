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
 * TO LO0 ONLY TO SUCH THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO.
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

#define LOG_TAG "MtkCam/P1NodesBuilder"

#include <algorithm>
#include <string>
#include <memory>
#include <vector>
#include <set>
#include <unordered_map>
#include <utility>

#include "mtkcam-android/utils/metastore/IMetadataProvider.h"
#include "mtkcam-interfaces/utils/std/ULog.h"
#include "mtkcam-interfaces/utils/metadata/client/mtk_metadata_tag.h"
#include "mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h"
#include "mtkcam-interfaces/utils/odt/IOnDeviceTuning.h"
#include "mtkcam-interfaces/aaahal/aaa_hal_ctrl/IHal3AAssist.h"
#include "mtkcam-interfaces/utils/debug/Properties.h"
#include "mtkcam-interfaces/hw/camsys/cam_coordinator/types.h"
#include "mtkcam-interfaces/hw/utility/ICamsysSensorInfoHelper.h"
#include "mtkcam-interfaces/hw/camsys/pipe_mgr/PipeMgrDefs.h"
#include "mtkcam-interfaces/isphal/IHalISPAdapter.h"
#include "mtkcam-interfaces/pipeline/hwnode/NodeId.h"
#include "mtkcam-interfaces/pipeline/hwnode/StreamId.h"
#include "mtkcam-interfaces/pipeline/utils/stream/Factory.h"
#include "mtkcam-core/hw/camsys/cam_coordinator/ICamCoordinatorAgent.h"
#include "./include/P1NodesBuilderImp.h"

#define MY_LOGV(fmt, arg...)        CAM_ULOGMV("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGD(fmt, arg...)        CAM_ULOGMD("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGI(fmt, arg...)        CAM_ULOGMI("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGW(fmt, arg...)        CAM_ULOGMW("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGE(fmt, arg...)        CAM_ULOGME("[%s] " fmt, __FUNCTION__, ##arg)

CAM_ULOG_DECLARE_MODULE_ID(MOD_P1NODE_BASIC);

using mtk::hal3a::IHal3AAssist;
using mtk::hal3a::mtk_3a_stt_info;
using NSCam::camsys::p1dma::YUV_R1;
using NSCam::camsys::p1dma::FULL_RAW;
using NSCam::camsys::camcoordinator::Bin;
using NSCam::camsys::camcoordinator::ExposureBufferType;
using NSCam::camsys::camcoordinator::CamsysConfigParams;
using NSCam::camsys::camcoordinator::DmaSizeInfoInputParams;
using NSCam::camsys::camcoordinator::DmaSizeInfoOutputParams;
using NSCam::camsys::camcoordinator::DmaSizeInfoMap;
using NSCam::camsys::camcoordinator::DynamicMetaInfo;
using NSCam::camsys::camcoordinator::FeatureHint;
using NSCam::camsys::camcoordinator::HardwareMode;
using NSCam::camsys::camcoordinator::ICamCoordinator;
using NSCam::camsys::camcoordinator::PrivateDma;
using NSCam::camsys::camcoordinator::SensorData;
using NSCam::camsys::camcoordinator::SensorFeature;
using NSCam::camsys::camcoordinator::SensorInfo;
using NSCam::camsys::camcoordinator::StreamInfo;
using NSCam::camsys::camcoordinator::SyncHelperParams;
using NSCam::camsys::camcoordinator::SyncMode::SYNCMODE_ASYNC;
using NSCam::camsys::camcoordinator::SyncMode::SYNCMODE_NORMAL;
using NSCam::camsys::camcoordinator::SyncMode::SYNCMODE_OFF;
using NSCam::camsys::p1dma::YUV_R1;
using NSCam::camsys::p1dma::YUV_R2;
using NSCam::camsys::p1dma::YUV_R3;
using NSCam::camsys::p1dma::YUV_R4;
using NSCam::camsys::p1dma::YUV_R5;
using NSCam::camsys::p1dma::DEPTH;
using NSCam::utility::ICamsysSensorInfoHelper;

namespace NSCam {
namespace v3 {
namespace pipeline {
/******************************************************************************
 *
 ******************************************************************************/
auto IP1NodesBuilder::createInstance()
  -> std::shared_ptr<IP1NodesBuilder> {
  return std::make_shared<NSP1Node::P1NodesBuilderImp>();
}

namespace NSP1Node {
/******************************************************************************
 *
 ******************************************************************************/
auto P1NodesBuilderImp::getBufNumFromMwStreamInfo(
  std::shared_ptr<IImageStreamInfo> streamInfo)
  -> uint32_t {
  uint32_t bufNum = streamInfo->getMaxBufNum();

  // Customer pool's buffer num may larger than HAL's suggestion.
  // It cause driver to attach/deattach frequently.
  // Workaround: enlarge customer stream buf num to 16 if less than 16.
  if (bufNum < 16 &&
      StreamIdUtils::isCustomStreamId(streamInfo->getStreamId())) {
    bufNum = 16;
  }

  MY_LOGD("streamId:%lx bufNum:%d isCustom:%d", streamInfo->getStreamId(),
      bufNum, StreamIdUtils::isCustomStreamId(streamInfo->getStreamId()));

  return bufNum;
}
/******************************************************************************
 *
 ******************************************************************************/
auto P1NodesBuilderImp::setP1Node(
  uint32_t const sensorId,
  std::shared_ptr<P1Node> const& ptr)
  -> void {
  mvP1NodeList.emplace(sensorId, ptr);
  MY_LOGD("sensorId(%" PRIu32 ")", sensorId);
}
/******************************************************************************
 *
 ******************************************************************************/
auto P1NodesBuilderImp::setSetting(
  uint32_t const sensorId,
  std::shared_ptr<PhysicalCamSetting> const& pPhysicalCamSetting,
  std::shared_ptr<StreamInfos> const& pStreamInfos)
  -> void {
  {
    auto ret = mvPhysicalCamSetting.emplace(sensorId, pPhysicalCamSetting);
    if (!ret.second) {
      MY_LOGE("sensorId(%" PRIu32 ") add sensor setting fail.", sensorId);
    }
  }
  {
    auto ret = mvStreamInfos.emplace(sensorId, pStreamInfos);
    if (!ret.second) {
      MY_LOGE("sensorId(%" PRIu32 ") add sensor stream info fail.", sensorId);
    }
  }
  MY_LOGD("SensorId(%" PRIu32 ")", sensorId);
}
/******************************************************************************
 *
 ******************************************************************************/
auto P1NodesBuilderImp::setGroupSetting(
  std::shared_ptr<GroupSetting> const& pGroupSetting)
  -> void {
  mpGroupSetting = pGroupSetting;
  MY_LOGD("mpGroupSetting(%p)", mpGroupSetting.get());
}
/******************************************************************************
 *
 ******************************************************************************/
auto P1NodesBuilderImp::setSensorControlHandler(
  std::weak_ptr<sensorcontrol::ISensorControlHandler> const& ptr)
  -> void {
  mwpSensorControlHandler = ptr;
}
/******************************************************************************
 *
 ******************************************************************************/
auto P1NodesBuilderImp::setNodeCallBack(
  std::weak_ptr<INodeCallbackToPipeline> const& ptr)
  -> void {
  mwpNodeCallback = ptr;
}
/******************************************************************************
 *
 ******************************************************************************/
auto P1NodesBuilderImp::getSensorList(
  std::vector<uint32_t>& sensorList) const
  -> bool {
  if (mvP1ResultParams.size() == 0) {
    MY_LOGE("mvP1ResultParams is empty.");
    return false;
  }
  for (auto const& item : mvP1ResultParams) {
    sensorList.push_back(item.first);
  }
  return true;
}
/******************************************************************************
 *
 ******************************************************************************/
auto P1NodesBuilderImp::build()
  -> SensorMap<std::shared_ptr<Result>> {
  // check data ready or not.
  if (!isDataReady()) {
    return SensorMap<std::shared_ptr<Result>>();
  }
  // update configure metadata
  updateMetadata();
  // create P1 result params
  for (auto const& item : mpGroupSetting->phyCameraInfos) {
    mvP1ResultParams.emplace(item.first, std::make_shared<Result>());
    if (!mpGroupSetting->isReconfig) {
      mvP1ResultParams[item.first]->pP1Node = P1Node::createInstance();
    }
  }
  setInitParams();
  setMetaStreams();
  setImgStreams();
  setConfigureParams();
  return mvP1ResultParams;
}
/******************************************************************************
 *
 ******************************************************************************/
auto P1NodesBuilderImp::isDataReady()
  -> bool {
  if (!mpGroupSetting.get()) {
    MY_LOGE("mpGroupSetting is nullptr");
    return false;
  }
  if (mvPhysicalCamSetting.size() != mvStreamInfos.size()) {
    MY_LOGE("mvPhysicalCamSetting(%zu) != mvStreamInfos(%zu)",
          mvPhysicalCamSetting.size(),
          mvStreamInfos.size());
    return false;
  }
  return true;
}
/******************************************************************************
 *
 ******************************************************************************/
auto P1NodesBuilderImp::updateMetadata()
  -> void {
  if (!mpGroupSetting->multicamSetting.get()) {
    return;
  }
}
/******************************************************************************
 *
 ******************************************************************************/
auto P1NodesBuilderImp::setInitParams()
  -> bool {
  for (auto const& item : mvP1ResultParams) {
    NodeId_T nodeId = NodeIdUtils::getP1NodeId(item.first);
    item.second->initParams.openId = item.first;
    item.second->initParams.nodeId = nodeId;
    item.second->initParams.nodeName = "P1Node";
    item.second->initParams.cameraInfoMap = mpGroupSetting->phyCameraInfos;
    item.second->initParams.pNodeCallback = mwpNodeCallback;
  }
  return true;
}
/******************************************************************************
 *
 ******************************************************************************/
auto P1NodesBuilderImp::setMetaStreams()
  -> bool {
  for (auto const& item : mvP1ResultParams) {
    auto iter = mvStreamInfos.find(item.first);
    if (iter == mvStreamInfos.end()) {
      continue;
    }
    for (const auto& s : iter->second->pvAppMeta_Control) {
      add_meta_stream(
                     item.second->iMetaStreams,
                     item.second->configParams.pvInAppMeta,
                     s);
    }
    add_meta_stream(
                    item.second->iMetaStreams,
                    item.second->configParams.pInHalMeta,
                    iter->second->pHalMeta_Control);
    add_meta_stream(
                    item.second->oMetaStreams,
                    item.second->configParams.pOutAppMeta,
                    iter->second->pAppMeta_DynamicP1);
    add_meta_stream(
                    item.second->oMetaStreams,
                    item.second->configParams.pOutHalMeta,
                    iter->second->pHalMeta_DynamicP1);
    add_meta_stream(
                    item.second->oMetaStreams,
                    item.second->configParams.pOutEarlyHalMeta,
                    iter->second->pEarlyHalMeta_DynamicP1);
  }
  return true;
}
/******************************************************************************
 *
 ******************************************************************************/
auto P1NodesBuilderImp::setImgStreams()
  -> bool {
  for (auto const& item : mvP1ResultParams) {
    auto iter = mvStreamInfos.find(item.first);
    if (iter == mvStreamInfos.end()) {
      continue;
    }
    // raw setting
    for (auto const& pImgo : iter->second->pHalImage_P1_FullRaw) {
      add_image_stream(
                      item.second->oImageStreams,
                      item.second->configParams.pvOutImage_full_raw,
                      pImgo);
    }
    // seamless imgo
    for (auto const& pImgo : iter->second->pHalImage_P1_FullRawSeamless) {
        add_image_stream(
                      item.second->oImageStreams,
                      item.second->configParams.pvOutImage_full_seamless_HAL,
                      pImgo);
    }
    // camsv qbin imgo
    for (auto const& pImgo : iter->second->pHalImage_P1_SvQBinRaw) {
        add_image_stream(
                      item.second->oImageStreams,
                      item.second->configParams.pvOutImage_camsv_qbin_raw,
                      pImgo);
    }
    if (!(mpGroupSetting->needRaw16Node)) {
      // P1Node is in charge of outputing App RAW if Raw16Node is not
      // configured.
      for (auto& s : iter->second->outImage_RAW16s) {
        MY_LOGI("P1Node << App Image Raw %s", s->toString().c_str());
        add_image_stream(
                        item.second->oImageStreams,
                        item.second->configParams.pvOutImage_full_raw,
                        s);
        add_image_stream(
                        item.second->oImageStreams,
                        item.second->configParams.pvOutImage_full_rawi,
                        s);
      }

      auto itPhysical = iter->second->outImage_FullRaw;
      // P1Node is in charge of outputing App RAW if Raw16Node is not
      // configured.
      for (auto s : itPhysical) {
        MY_LOGI("P1Node << App Image Raw(Physical) %s",
                s->toString().c_str());
        add_image_stream(
                        item.second->oImageStreams,
                        item.second->configParams.pvOutImage_full_raw,
                        s);
        if (item.second->configParams.pvOutImage_full_rawi.size() == 0) {
          MY_LOGI("Still no rawi stream, use physical imgo setting");
          add_image_stream(
                          item.second->oImageStreams,
                          item.second->configParams.pvOutImage_full_rawi,
                          s);
        }
      }
    }

    // if rawi still empty, use hal imgo format
    if (item.second->configParams.pvOutImage_full_rawi.size() == 0) {
      for (auto const& pImgo : iter->second->pHalImage_P1_FullRaw) {
        MY_LOGI("still no rawi stream, add rawi stream from hal stream");
        add_image_stream(
                        item.second->oImageStreams,
                        item.second->configParams.pvOutImage_full_rawi,
                        pImgo);
      }
    }

    // VAINR setting
    add_image_stream(
                    item.second->oImageStreams,
                    item.second->configParams.pOutImage_drzb2n,
                    iter->second->pHalImage_DRZB2N);

    // STT setting
    add_image_stream(
                    item.second->oImageStreams,
                    item.second->configParams.pOutImage_lcso,
                    iter->second->pHalImage_P1_STT);
    // ME setting
    add_image_stream(
                    item.second->oImageStreams,
                    item.second->configParams.pOutImage_me,
                    iter->second->pHalImage_P1_ME);
    // YUV setting
    add_image_stream(
                    item.second->oImageStreams,
                    item.second->configParams.pOutImage_yuv_map,
                    iter->second->pHalImage_P1_MainYuv);
    for (auto sub : iter->second->HalImage_P1_Yuv) {
      add_image_stream(
                      item.second->oImageStreams,
                      item.second->configParams.pOutImage_yuv_map,
                      sub.second);
    }
    add_image_stream(
                    item.second->oImageStreams,
                    item.second->configParams.pOutImage_yuv_map,
                    iter->second->pHalImage_P1_FD);
    add_image_stream(
                    item.second->oImageStreams,
                    item.second->configParams.pOutImage_yuv_map,
                    iter->second->pHalImage_P1_DEPTH);
    add_image_stream(
                    item.second->oImageStreams,
                    item.second->configParams.pOutImage_yuv_map,
                    iter->second->pHalImage_P1_FE);
    add_image_stream(
                    item.second->oImageStreams,
                    item.second->configParams.pOutImage_yuv_map,
                    iter->second->pHalImage_P1_AiTracking);
    add_image_stream(
                    item.second->oImageStreams,
                    item.second->configParams.pvOutImage_camsv,
                    iter->second->pHalImage_P1_CamsvYuv);
    // reprocessing
    add_image_stream(
                    item.second->iImageStreams,
                    item.second->configParams.pInImage_yuv,
                    iter->second->inImage_Yuv);
    add_image_stream(
                    item.second->iImageStreams,
                    item.second->configParams.pInImage_opaque,
                    iter->second->inImage_Priv);
    add_image_stream(
                    item.second->iImageStreams,
                    item.second->configParams.pOutImage_opaque,
                    iter->second->outImage_Priv);
  }
  return true;
}
/******************************************************************************
 *
 ******************************************************************************/
auto P1NodesBuilderImp::setConfigureParams()
  -> bool {
  auto rawDefType2String = [](uint32_t value) -> std::string {
    switch (value) {
      case P1Node::RAW_DEF_TYPE_PROCESSED_RAW: return std::string("proc");
      case P1Node::RAW_DEF_TYPE_PURE_RAW:      return std::string("pure");
      case P1Node::RAW_DEF_TYPE_AUTO:          return std::string("auto");
      default: break;
    }
    return std::string("unknown(") + std::to_string(value) + ")";
  };

  // For NDD/ODT
  bool bPerframeRawDumpEnable = NSCam::Utils::Properties::property_get_int32(
    "vendor.debug.privateraw.enable", 0);
  auto ins = TuningUtils::INdd::getInstance();
  bool bNddDumpRaw = (ins && ins->is_enable_ndd() && bPerframeRawDumpEnable);

  // For CamCtrl
  bool bCamCtrlNeedDump = NSCam::Utils::Properties::property_get_int32(
    "vendor.debug.camera.camctrl.enable_internal_buf_dump", 0);

  MY_LOGD("bNddDumpRaw(%d) bCamCtrlNeedDump(%d)",
      bNddDumpRaw, bCamCtrlNeedDump);

  for (auto const& item : mvP1ResultParams) {
    std::ostringstream oss;
    auto iter = mvStreamInfos.find(item.first);
    if (iter == mvStreamInfos.end()) {
      continue;
    }
    auto sensorsetting_iter = mvPhysicalCamSetting.find(item.first);
    if (sensorsetting_iter == mvPhysicalCamSetting.end()) {
      continue;
    }
    auto &cfgParam = item.second->configParams;
    auto const& meStream = cfgParam.pOutImage_me;
    auto const& sensorSetting = sensorsetting_iter->second;
    auto const& streamInfos = iter->second;
    int32_t mePath = sensorSetting->specifiedMEPath;
    if (mePath == MTK_ISP_P1_ME_PATH_UNKNOWN &&
        meStream != nullptr &&
        meStream->getBundleId() != eSTREAMID_NO_STREAM) {
      switch (StreamIdUtils::getP1DMAPort(meStream->getBundleId())) {
        case YUV_R1:
          MY_LOGD("ME/FD/AI_TRACKING set R1 path");
          mePath = MTK_ISP_P1_ME_PATH_R1;
          break;
        case YUV_R3:
          MY_LOGD("ME/FD/AI_TRACKING set R3 path");
          mePath = MTK_ISP_P1_ME_PATH_R3;
          break;
        case DEPTH:
          MY_LOGD("ME/FD/AI_TRACKING set depth path");
          mePath = MTK_ISP_P1_ME_PATH_DEPTH;
          break;
        default:
          MY_LOGW("unsupport ME bundle id");
          break;
      }
    }
    if (mePath == MTK_ISP_P1_ME_PATH_UNKNOWN) {
      MY_LOGD("force me path from R3");
      mePath = MTK_ISP_P1_ME_PATH_R3;
    }
    MY_LOGD("final ME path : %d", mePath);
    oss << "SensorId: " << item.first;
    // LCSO
    cfgParam.enableLCS = streamInfos->pHalImage_P1_STT != nullptr;
    oss << ", enableLCS: " << cfgParam.enableLCS;
    // RSS
    cfgParam.enableRSS = streamInfos->pHalImage_P1_ME != nullptr;
    oss << ", enableRSS: " << cfgParam.enableRSS;
    // FSC
    cfgParam.enableFSC = sensorSetting->enableFSC;
    oss << ", enableFSC: " << cfgParam.enableFSC;
    // set metadata
    cfgParam.cfgAppMeta = mpGroupSetting->appMeta;
    if (sensorSetting->enableCaptureFlow)
      cfgParam.cfgAppMeta += sensorSetting->appMeta;

    cfgParam.cfgHalMeta = sensorSetting->halMeta;
    {
      IMetadata::IEntry entry(MTK_ISP_P1_ME_PATH_SELECT);
      entry.push_back(mePath, Type2Type<MINT32>());
      cfgParam.cfgHalMeta.update(entry.tag(), entry);
    }
    // 4-cell
    cfgParam.pResourceConcurrency =
            sensorSetting->pP1NodeResourceConcurrency;
    cfgParam.enableCaptureFlow = sensorSetting->enableCaptureFlow;
    // sensor params
    cfgParam.sensorParams = sensorSetting->sensorParams;
    // EIS info
    cfgParam.packedEisInfo = sensorSetting->packedEisInfo;
    // Gyro
    cfgParam.bEnableGyroMV = sensorSetting->enableGyroMV;
    cfgParam.bNeedMultiGyroMV = sensorSetting->enableMultiGyroMV;
    cfgParam.gyroMVCalSize = sensorSetting->gyroMVCalSize;
    if (cfgParam.bEnableGyroMV && cfgParam.gyroMVCalSize.size() == 0) {
      MSize maxYuvSize = MSize(0, 0);
      for (auto& str : cfgParam.pOutImage_yuv_map) {
        if (maxYuvSize.size() < str.second->getImgSize().size()) {
          maxYuvSize = str.second->getImgSize();
        }
      }
      if (maxYuvSize.size() != 0) {
        MY_LOGD("set gyroMVCalSize to max yuv size(%dx%d)",
                 maxYuvSize.w, maxYuvSize.h);
        cfgParam.gyroMVCalSize = maxYuvSize;
      }
    }
    // Batch number
    cfgParam.batchNum = sensorSetting->batchNum;
    oss << ", batchNum= " << static_cast<int>(cfgParam.batchNum);
    // group number
    cfgParam.groupNum = sensorSetting->groupNum;
    oss << ", groupNum= " << static_cast<int>(cfgParam.groupNum);
    // 4K
    if (mpGroupSetting->isVideo4K) {
      cfgParam.receiveMode = P1Node::REV_MODE::REV_MODE_CONSERVATIVE;
    }
    cfgParam.initRequest = sensorSetting->initRequestCount;
    oss << ", initRequest= " << static_cast<int>(cfgParam.initRequest);
    // lagging config
    cfgParam.laggingLaunch = sensorSetting->laggingLaunch;
    oss << ", laggingLaunch= " << cfgParam.laggingLaunch;
    MY_LOGI("%s", oss.str().c_str());
    if (mpGroupSetting->multicamSetting.get()) {
      // multicam scenario
      cfgParam.enableFrameSync =
                  mpGroupSetting->multicamSetting->enableFrameSync;
      cfgParam.tgNum = 2;
    }
    // lagging start while the pass1 index >= mSupportPass1Number
    cfgParam.laggingLaunch = sensorSetting->laggingLaunch;
    if (cfgParam.laggingLaunch) {
        // for lagging case, it cannot support init request.
        cfgParam.initRequest = 0;
        MY_LOGD("cfgParam.laggingLaunch is true, set initRequest = 0");
    }
    cfgParam.skipSensorConfig = !sensorSetting->skipSensorConfig;
    // aospOpaque
    cfgParam.bAospOpaque = sensorSetting->aospOpaque;
    // seamless switch
    cfgParam.isSeamlessSwitchNeeded = sensorSetting->seamlessSceneIncluded;
    // switch sensor
    if (mpGroupSetting->isSwitchSensor) {
      MY_LOGD("sensor switch setting");
      cfgParam.enableCaptureFlow = true;
    }
    // secure flow
    cfgParam.secType = sensorSetting->secType;
    cfgParam.enableSecurity = (cfgParam.secType != SecType::mem_normal);
    MY_LOGD("enableSecurity(%d) secType(%d)",
            cfgParam.enableSecurity, cfgParam.secType);
    // timestamp source
    cfgParam.timeStampSrc = sensorSetting->timeStampSrc;
    // stagger
    cfgParam.staggerNum = sensorSetting->staggerNum;
    cfgParam.maxExpNum = sensorSetting->maxExpNum;
    cfgParam.imgoChunk = sensorSetting->imgoChunk;
    // ois
    cfgParam.oisMode = sensorSetting->oisMode;
    cfgParam.lockOis = sensorSetting->lockOis;
    // Ai seg for Ai Color
    cfgParam.aisegParams = sensorSetting->aisegParams;

    // decide privateNodeEnableList
    {
      IMetadata::IEntry aovModeEntry = mpGroupSetting->appMeta.entryFor(
        MTK_AOVSERVICE_FEATURE_AOV_MODE);
      if (!aovModeEntry.isEmpty()) {
        if (aovModeEntry.itemAt(0, Type2Type<MINT32>()) ==
            MTK_AOVSERVICE_FEATURE_AOV_ON) {
          uint32_t privateNodeEnableList = 0;  // disable all first
          privateNodeEnableList |= (1U << PrivateDma::CFG);
          privateNodeEnableList |= (1U << PrivateDma::Meta0);
          MY_LOGD("AOV privateNodeEnableList(0x%x)", privateNodeEnableList);
          cfgParam.privateNodeEnableList = privateNodeEnableList;
        }
      }
      IMetadata::IEntry externalIspModeEntry = mpGroupSetting->appMeta.entryFor(
        MTK_EXTERNAL_ISP_MODE);
      if (!externalIspModeEntry.isEmpty()) {
        if (externalIspModeEntry.itemAt(0, Type2Type<MINT32>()) ==
            MTK_EXTERNAL_ISP_ON && sensorSetting->isYuvSensor) {
          uint32_t privateNodeEnableList = 0;  // disable all first
          privateNodeEnableList |= (1U << PrivateDma::ExtMeta0);
          MY_LOGD("ExtISP privateNodeEnableList(0x%x)", privateNodeEnableList);
          cfgParam.privateNodeEnableList = privateNodeEnableList;
        }
      }
      //
      NSCam::IMetadataProvider* metaProvider =
              NSCam::NSMetadataProviderManager::valueFor(item.first);
      auto staticMeta = metaProvider->getMtkStaticCharacteristics();
      auto eFocalDistance =
        staticMeta.entryFor(MTK_LENS_INFO_HYPERFOCAL_DISTANCE);
      if (eFocalDistance.isEmpty()) {
        CAM_ULOGM_ASSERT(false, "empty AF setting.");
      } else {
        MFLOAT value = eFocalDistance.itemAt(0, Type2Type<MFLOAT>() );
        if ( value == .0f ) {   // fixed focus
          cfgParam.privateNodeEnableList &= ~(1U << PrivateDma::Meta1);
        }
      }
      //
      if (cfgParam.enableSecurity) {
        cfgParam.privateNodeEnableList &= ~(1U << PrivateDma::AiAwb);
        cfgParam.privateNodeEnableList &= ~(1U << PrivateDma::CamSV);
        MY_LOGD("secureCam privateNodeEnableList(0x%x)",
                cfgParam.privateNodeEnableList);
      }
      //
      auto odt =
          NSCam::TuningUtils::IOdtUtils::getInstance(sensorsetting_iter->first);
      if (!odt || !odt->is_enable_rawi()) {
        cfgParam.privateNodeEnableList &= ~(1U << PrivateDma::RAWI);
        MY_LOGD("Not ODT, disable RAWI. privateNodeEnableList(0x%x)",
                cfgParam.privateNodeEnableList);
      }
    }

    cfgParam.bEnableYuvSensor = sensorSetting->isYuvSensor;

    // exposure base
    cfgParam.exposureBase = sensorSetting->exposureBase;
  }

  auto key = getAgentKey((bNddDumpRaw || bCamCtrlNeedDump));

  for (auto const& item : mvP1ResultParams) {
    auto &cfgParam = item.second->configParams;
    cfgParam.agentKey = key;
  }

  return true;
}
/******************************************************************************
 *
 ******************************************************************************/
auto P1NodesBuilderImp::getAgentKey(
  const bool bDumpRaw)
-> uint64_t {
  camsys::camcoordinator::AgentParams agentParams;
  auto pSyncHelperParams = std::make_shared<SyncHelperParams>();
  DynamicMetaInfo &dynamicMetaInfo = agentParams.dynamicMetaInfo;

  if (!pSyncHelperParams) {
    MY_LOGE("create pSyncHelperParams failed !");
    return false;
  }
  //
  if (mpGroupSetting->isReconfig) {
    MY_LOGD("reconfigure flow, skip setup AgentParams");
    return 0;
  }
  //
  auto sp = mwpSensorControlHandler.lock();
  bool enableSync = false;
  if (mpGroupSetting->multicamSetting.get()) {
    enableSync =
        (mpGroupSetting->multicamSetting->enableFrameSync) ? true : false;
  }

  pSyncHelperParams->timestamp = 0;
  pSyncHelperParams->enableSync = enableSync;
  pSyncHelperParams->enableCropOverride = (sp) ? true : false;
  pSyncHelperParams->phyCameraInfos = mpGroupSetting->phyCameraInfos;

  agentParams.pSyncHelperParams = pSyncHelperParams;
  //
  SensorMap<camsys::camcoordinator::ModeMap<
    std::shared_ptr<const camsys::camcoordinator::P1ConfigureParams>>>
      p1ParamsContainer;

  // when MTK_HALCORE_NON_FULL_PROCESSED_RAW_HINT exist, it means it will send
  // raw to other agent to process by raw_c again. It this case, use
  // bNeedReserveRaw to hint reserve raw_c.
  bool bNeedReserveRaw = false;
  {
    auto&& sessionParam = mpGroupSetting->appMeta;
    auto&& e = sessionParam.entryFor(MTK_HALCORE_NON_FULL_PROCESSED_RAW_HINT);
    if (!e.isEmpty()) {
      bNeedReserveRaw = true;
      MY_LOGD("set bNeedReserveRaw true");
    }
  }

  // PIP
  auto openId = mpGroupSetting->openId;

  auto syncModeToString = [](auto const& syncMode) {
    std::string msg;
    switch (syncMode) {
      case SYNCMODE_ASYNC:
        msg = "ASYNC";
        break;
      case SYNCMODE_NORMAL:
        msg = "NORMAL";
        break;
      case SYNCMODE_OFF:
        msg = "OFF";
        break;
      default:
        msg = "UNDEFINED_MODE";
    }
    return msg;
  };

  bool bHasVhdrMultiRawStream = false;
  // decide bHasVhdrMultiRawStream
  {
    auto entry = mpGroupSetting->appMeta.entryFor(
                        MTK_HALCORE_P1_DUMMY_POOL);
    if (!entry.isEmpty()) {
      const auto& flag = entry.itemAt(0, Type2Type<MINT32>());
      if (flag == MTK_HALCORE_P1_DUMMY_POOL_NORMAL) {
        bHasVhdrMultiRawStream = true;
      } else if (flag == MTK_HALCORE_P1_DUMMY_POOL_LEAST) {
        bHasVhdrMultiRawStream = true;
        // if need to dumpRaw, we have to enable IMGO and its buffer,
        // so we no need to use user's specified buffer num
        if (!bDumpRaw) {
          agentParams.exposureBufferNumPair =
              std::make_pair(ExposureBufferType::ExposureBuffer_ONLY_SE, 1);
        }
      }
    }
  }

  MY_LOGD("bDumpRaw(%d) bHasVhdrMultiRawStream(%d)",
      bDumpRaw, bHasVhdrMultiRawStream);

  std::set<uint32_t> laggingSensorIds;
  SensorMap<uint32_t> defaultModeMap;
  SensorMap<std::shared_ptr<CamsysConfigParams>> featureParamMap;
  SensorMap<SensorData> sensorDataMap;
  bool isMultiCam = mvP1ResultParams.size() > 1;

  for (auto const& [sensorId, p1Result] : mvP1ResultParams) {
    auto phyCamSetting_it = mvPhysicalCamSetting.find(sensorId);
    if (phyCamSetting_it == mvPhysicalCamSetting.end() ||
        !phyCamSetting_it->second) {
      CAM_ULOGM_ASSERT(false, "null PhysicalCamSetting.");
    }
    MY_LOGD("[S:%d] convertToP1ConfigParams", sensorId);
    const auto& defaultMode = p1Result->configParams.sensorParams.mode;
    const auto& sensorFeature = phyCamSetting_it->second->sensorData.
        modeDataMap.at(defaultMode).featureHint.sensorFeature;
    auto pP1ConfigureParams = convertToP1ConfigParams(sensorId,
        p1Result->configParams, bDumpRaw, bHasVhdrMultiRawStream,
        sensorFeature);
    if (pP1ConfigureParams.get()) {
      if (pP1ConfigureParams->sensorSetting) {
        pP1ConfigureParams->sensorSetting->seamlessScenarios =
          phyCamSetting_it->second->seamlessScenes;
      }

      {
        CamsysConfigParams* pCamsysConfigParams;
        auto&& halMeta = phyCamSetting_it->second->halMeta;
        auto&& e = halMeta.entryFor(MTK_P1NODE_CAM_SCEN);
        auto&& mem = e.itemAt(0, Type2Type<IMetadata::Memory>());

        CAM_ULOGM_ASSERT(sizeof(CamsysConfigParams) == (int)mem.size(),
          "wired CamsysConfigParams size(%zu), please check flow !",
          mem.size());

        // TODO(MTK): can we change to array() ?
        pCamsysConfigParams
          = reinterpret_cast<CamsysConfigParams*>(mem.editArray());

        featureParamMap.emplace(sensorId,
            std::make_shared<CamsysConfigParams>(*pCamsysConfigParams));
      }

      {
        auto phyCamSetting_it = mvPhysicalCamSetting.find(sensorId);
        if (phyCamSetting_it == mvPhysicalCamSetting.end() ||
            !phyCamSetting_it->second) {
          CAM_ULOGM_ASSERT(false, "null PhysicalCamSetting.");
        }

        sensorDataMap.emplace(sensorId, phyCamSetting_it->second->sensorData);
      }

      auto alignEntry = phyCamSetting_it->second->halMeta.entryFor(
                          MTK_MULTICAM_FRAMESYNC_BEHAVIOR_SOF_ALIGN);
      auto alignMode = SYNCMODE_NORMAL;  // sat default value
      if (!alignEntry.isEmpty()) {
        switch (alignEntry.itemAt(0, Type2Type<MINT32>())) {
          case MTK_MULTICAM_FRAMESYNC_BEHAVIOR_ASYNC:
            alignMode = SYNCMODE_ASYNC;
            break;
          case MTK_MULTICAM_FRAMESYNC_BEHAVIOR_NORMAL:
            alignMode = SYNCMODE_NORMAL;
            break;
          case MTK_MULTICAM_FRAMESYNC_BEHAVIOR_OFF:
            alignMode = SYNCMODE_OFF;
            break;
          default:
            CAM_ULOGM_ASSERT(false,
              "sensorId(%d) invalid value(%d) in alignEntry !",
              sensorId, alignEntry.itemAt(0, Type2Type<MINT32>()));
        }
      }
      agentParams.timeStampAlignSyncModeMap.emplace(sensorId, alignMode);

      auto unAlignEntry = phyCamSetting_it->second->halMeta.entryFor(
                            MTK_MULTICAM_FRAMESYNC_BEHAVIOR_SOF_UNALIGN);
      auto unAlignMode = SYNCMODE_ASYNC;  // sat default value
      if (!unAlignEntry.isEmpty()) {
        switch (unAlignEntry.itemAt(0, Type2Type<MINT32>())) {
          case MTK_MULTICAM_FRAMESYNC_BEHAVIOR_ASYNC:
            unAlignMode = SYNCMODE_ASYNC;
            break;
          case MTK_MULTICAM_FRAMESYNC_BEHAVIOR_NORMAL:
            unAlignMode = SYNCMODE_NORMAL;
            break;
          case MTK_MULTICAM_FRAMESYNC_BEHAVIOR_OFF:
            unAlignMode = SYNCMODE_OFF;
            break;
          default:
            CAM_ULOGM_ASSERT(false,
              "sensorId(%d) invalid value(%d) in unAlignEntry !",
              sensorId, unAlignEntry.itemAt(0, Type2Type<MINT32>()));
        }
      }
      agentParams.timeStampUnalignSyncModeMap.emplace(sensorId, unAlignMode);

      auto lowFpsEntry = phyCamSetting_it->second->halMeta.entryFor(
                          MTK_MULTICAM_FRAMESYNC_BEHAVIOR_LOW_FPS);
      auto lowFpsMode = SYNCMODE_OFF;  // sat default value
      if (!lowFpsEntry.isEmpty()) {
        switch (lowFpsEntry.itemAt(0, Type2Type<MINT32>())) {
          case MTK_MULTICAM_FRAMESYNC_BEHAVIOR_ASYNC:
            lowFpsMode = SYNCMODE_ASYNC;
            break;
          case MTK_MULTICAM_FRAMESYNC_BEHAVIOR_NORMAL:
            lowFpsMode = SYNCMODE_NORMAL;
            break;
          case MTK_MULTICAM_FRAMESYNC_BEHAVIOR_OFF:
            lowFpsMode = SYNCMODE_OFF;
            break;
          default:
            CAM_ULOGM_ASSERT(false,
              "sensorId(%d) invalid value(%d) in lowFpsEntry !",
              sensorId, lowFpsEntry.itemAt(0, Type2Type<MINT32>()));
        }
      }
      agentParams.lowFpsSyncModeMap.emplace(sensorId, lowFpsMode);
      MY_LOGD("sensorId(%d) alignMode(%s) unAlignMode(%s), lowFpsMode(%s)",
          sensorId, syncModeToString(alignMode).c_str(),
          syncModeToString(unAlignMode).c_str(),
          syncModeToString(lowFpsMode).c_str());

      //
      auto pIsphal =
          mtk::ispcf::IHalISPAdapter::createInstance(sensorId, CAMSYS_USER_ID);
      mtk_isp_buf_info isphal_info;
      pIsphal->queryISPBufferInfo(&isphal_info);
      dynamicMetaInfo.cacSupportMap[sensorId] = isphal_info.support_cac;
      MY_LOGD("S:%d cac:%d", sensorId, isphal_info.support_cac);

      //
      std::shared_ptr<IHal3AAssist> hal3a =
          IHal3AAssist::createInstance(sensorId);

      uint32_t defaultScenario = SCENARIO_NONE;
      if (pP1ConfigureParams->sensorSetting) {
        defaultScenario = pP1ConfigureParams->sensorSetting->scenario;
        mtk_3a_stt_info stt_info;
        hal3a->get3ASttInfo(defaultScenario, &stt_info);
        dynamicMetaInfo.aaoBlkNumMap[sensorId][defaultScenario] =
            stt_info.aao_blk_num;
        dynamicMetaInfo.afoBlkNumMap[sensorId][defaultScenario] =
            stt_info.afo_blk_num;
        MY_LOGD("S:%d M:%d aa:%d af:%d", sensorId, defaultScenario,
            stt_info.aao_blk_num, stt_info.afo_blk_num);
      }
      p1ParamsContainer[sensorId][defaultScenario] = pP1ConfigureParams;
      defaultModeMap.emplace(sensorId, defaultScenario);

      // seamless scenario
      for (auto const& scenario : phyCamSetting_it->second->seamlessScenes) {
        if (scenario == defaultScenario) {
          continue;  // already in container
        }
        MY_LOGD("[Seamless]: sensorId(%d) setSeamlessParams for mode:%d"
                , sensorId, scenario);
        const auto& sensorFeature = phyCamSetting_it->second->sensorData.
            modeDataMap.at(scenario).featureHint.sensorFeature;
        p1ParamsContainer[sensorId][scenario] =
            setSeamlessParams(sensorId, scenario, pP1ConfigureParams,
                              phyCamSetting_it->second, true,
                              bDumpRaw, bHasVhdrMultiRawStream, sensorFeature);
        mtk_3a_stt_info stt_info;
        hal3a->get3ASttInfo(defaultScenario, &stt_info);
        dynamicMetaInfo.aaoBlkNumMap[sensorId][scenario] = stt_info.aao_blk_num;
        dynamicMetaInfo.afoBlkNumMap[sensorId][scenario] = stt_info.afo_blk_num;
        MY_LOGD("[Seamless]: S:%d M:%d aa:%d af:%d", sensorId, scenario,
            stt_info.aao_blk_num, stt_info.afo_blk_num);
      }

      // standby mode scenes
      for (auto const& scenario : phyCamSetting_it->second->standbyModeScenes) {
        MY_LOGD("[Seamless]: sensorId(%d) setP1Params for mode:%d"
                , sensorId, scenario);
        const auto& sensorFeature = phyCamSetting_it->second->sensorData.
            modeDataMap.at(scenario).featureHint.sensorFeature;
        p1ParamsContainer[sensorId][scenario] =
            setSeamlessParams(sensorId, scenario, pP1ConfigureParams,
                              phyCamSetting_it->second, false,
                              bDumpRaw, bHasVhdrMultiRawStream, sensorFeature);
        mtk_3a_stt_info stt_info;
        hal3a->get3ASttInfo(defaultScenario, &stt_info);
        dynamicMetaInfo.aaoBlkNumMap[sensorId][scenario] = stt_info.aao_blk_num;
        dynamicMetaInfo.afoBlkNumMap[sensorId][scenario] = stt_info.afo_blk_num;
        MY_LOGD("[Seamless]: S:%d M:%d aa:%d af:%d", sensorId, scenario,
            stt_info.aao_blk_num, stt_info.afo_blk_num);
      }

      if (p1Result->configParams.laggingLaunch) {
        laggingSensorIds.emplace(sensorId);
      }

      for (const auto& [sensorId, modeMap] : p1ParamsContainer) {
        for (const auto& [mode, p1param] : modeMap) {
          for (const auto& [nodeId, stream] : p1param->vStreamInfoList) {
            CAM_ULOGM_ASSERT(stream->stride > 0,
                "SensorId(%d) Mode(%d) NodeId(%lu) invalid stride(%d)",
                sensorId, mode, nodeId, stream->stride);
          }
        }
      }

    } else {
      CAM_ULOGM_ASSERT(false, "covert configure params fail.");
      return false;
    }
  }

  agentParams.p1ParamsContainer = p1ParamsContainer;
  agentParams.laggingSensorIds = laggingSensorIds;
  agentParams.defaultModeMap = defaultModeMap;
  agentParams.featureParamMap = featureParamMap;
  agentParams.sensorDataMap = sensorDataMap;
  agentParams.bNeedReserveRaw = bNeedReserveRaw;
  agentParams.pipId = openId;
  agentParams.bRequireNewClient = !mpGroupSetting->isPipelineReconfig;
  // assign masterId only for turnkey VsDoF
  if (mpGroupSetting->multicamSetting.get() &&
      mpGroupSetting->multicamSetting->bIsTKVsDoF) {
    agentParams.masterId = mpGroupSetting->masterSensorId;
  }

  return camsys::camcoordinator::ICamCoordinator::
                 getInstance()->registerForAgentKey(agentParams);
}
/******************************************************************************
 *
 ******************************************************************************/
auto P1NodesBuilderImp::convertToP1ConfigParams(
  const uint32_t sensorId,
  const P1Node::ConfigParams& convertIn,
  const bool bDumpRaw,
  const bool bHasVhdrMultiRawStream,
  const camsys::camcoordinator::SensorFeature& sensorFeature)
  -> std::shared_ptr<camsys::camcoordinator::P1ConfigureParams> {
  auto convertOut =
    std::make_shared<camsys::camcoordinator::P1ConfigureParams>();
  //  sensor info
  auto sensorInfo = std::make_shared<camsys::camcoordinator::SensorInfo>();
  sensorInfo->scenario = convertIn.sensorParams.mode;
  sensorInfo->size = convertIn.sensorParams.size;
  sensorInfo->fps = convertIn.sensorParams.fps;
  sensorInfo->batchNum = convertIn.batchNum;
  sensorInfo->exposureNum = convertIn.maxExpNum;
  sensorInfo->hsf_en = convertIn.enableSecurity;
  //
  if (convertIn.bEnableYuvSensor) {
    sensorInfo->sensorType = camsys::camcoordinator::SensorType::YUV;
  } else {
    sensorInfo->sensorType = camsys::camcoordinator::SensorType::RAW;
  }
  MINT32 hdrHalMode = 0;
  if (IMetadata::getEntry<MINT32>(&convertIn.cfgHalMeta,
                                  MTK_HDR_FEATURE_HDR_HAL_MODE, hdrHalMode)) {
    if (hdrHalMode & MTK_HDR_FEATURE_HDR_HAL_MODE_MSTREAM_CAPTURE_PREVIEW) {
      MINT32 expLvl0 = MTK_3A_FEATURE_AE_EXPOSURE_LEVEL_NONE;
      if ((IMetadata::getEntry<MINT32>(&convertIn.cfgHalMeta,
               MTK_3A_FEATURE_AE_EXPOSURE_LEVEL, expLvl0)) &&
          (expLvl0 == MTK_3A_FEATURE_AE_EXPOSURE_LEVEL_NORMAL)) {
        sensorInfo->mstreamMode = camsys::camcoordinator::MSTREAM_ORIENT_NE_SE;
      } else {
        sensorInfo->mstreamMode = camsys::camcoordinator::MSTREAM_ORIENT_SE_NE;
      }
    }
  }

  {
    auto entry =
      convertIn.cfgAppMeta.entryFor(MTK_SENSOR_FEATURE_CRC_RESULT_MODE);
    if (!entry.isEmpty() &&
        entry.itemAt(0, Type2Type<MINT32>())
            == MTK_SENSOR_FEATURE_CRC_RESULT_ON) {
      sensorInfo->isEnableHWDebug = true;
    } else {
      sensorInfo->isEnableHWDebug = false;
    }
  }

  convertOut->sensorSetting = sensorInfo;
  #define TO_PORT_ID(_ps_) \
    StreamIdUtils::getP1DMAPort(_ps_->getStreamId())

  //  full raw dma
  if (convertIn.pvOutImage_full_raw.size() > 0) {
    std::ostringstream oss;
    uint32_t i = 0;
    for (const auto& info : convertIn.pvOutImage_full_raw) {
      if (info != nullptr) {
        auto size = info->getImgSize();
        oss << "StreamInfo[" << i << "] : (" << size.w << "x" << size.h <<") ";
        i++;
      }
    }
    MY_LOGD("%s", oss.str().c_str());
    std::shared_ptr<IImageStreamInfo> previewInfo;

    // P1 need config private raw node in HDR multi-raw case. It must use
    // format which relative HDR.
    // TODO(MTK): remove it
    for (const auto& info : convertIn.pvOutImage_full_raw) {
      if (info == nullptr) continue;

      auto usage = info->getStreamUseCase();
      if (usage == MTK_SCALER_AVAILABLE_STREAM_USE_CASES_CORE_COMMON_SE ||
          usage == MTK_SCALER_AVAILABLE_STREAM_USE_CASES_CORE_COMMON_ME ||
          usage == MTK_SCALER_AVAILABLE_STREAM_USE_CASES_CORE_COMMON_NE) {
        MY_LOGD("Use customer's multi-exp streamInfo, streamId:%lx",
                info->getStreamId());
        previewInfo = info;
        break;
      }
    }

    if (previewInfo == nullptr) {
      for (const auto& info : convertIn.pvOutImage_full_raw) {
        if (info != nullptr &&
            (info->getStreamUseCase() ==
             MTK_SCALER_AVAILABLE_STREAM_USE_CASES_PREVIEW)) {
          previewInfo = info;
          auto size = info->getImgSize();
          MY_LOGD("Use customer's preview size(%dx%d)", size.w, size.h);
          break;
        }
      }
    }

    if (previewInfo == nullptr) {
      for (const auto& info : convertIn.pvOutImage_full_raw) {
        if (info != nullptr && info->getImgSize() == sensorInfo->size) {
          previewInfo = info;
          auto size = info->getImgSize();
          MY_LOGD("Use sensorInfo preview size(%dx%d)", size.w, size.h);
          break;
        }
      }
    }

    if (previewInfo == nullptr) {
      // default set index 0 imgo info
      previewInfo = convertIn.pvOutImage_full_raw[0];
      auto size = convertIn.pvOutImage_full_raw[0]->getImgSize();
      MY_LOGD("Use default preview size(%dx%d)", size.w, size.h);
    }

    auto pStreamInfo = std::make_shared<camsys::camcoordinator::StreamInfo>();
    pStreamInfo->size = previewInfo->getImgSize();
    pStreamInfo->format = previewInfo->getImgFormat();
    pStreamInfo->stride = (uint32_t)previewInfo->getBufPlanes().planes[0]
        .rowStrideInBytes;
    pStreamInfo->rawType = ImageDescRawType::eIMAGE_DESC_RAW_TYPE_PURE;
    pStreamInfo->bufNum = getBufNumFromMwStreamInfo(previewInfo);
    if (convertIn.imgoChunk > 0) {
        MY_LOGD("imgoChunk is %d", convertIn.imgoChunk);
    }
    convertOut->vStreamInfoList.emplace(
        TO_PORT_ID(previewInfo), pStreamInfo);
  }
  //  camsv qbin
  if (convertIn.pvOutImage_camsv_qbin_raw.size() > 0) {
    //  set index 0 imgo info
    auto pStreamInfo = std::make_shared<camsys::camcoordinator::StreamInfo>();
    auto pUserStreamInfo = convertIn.pvOutImage_camsv_qbin_raw[0];
    pStreamInfo->size = pUserStreamInfo->getImgSize();
    pStreamInfo->format = pUserStreamInfo->getImgFormat();
    pStreamInfo->stride =
        (uint32_t)pUserStreamInfo->getBufPlanes().planes[0].rowStrideInBytes;
    pStreamInfo->rawType = ImageDescRawType::eIMAGE_DESC_RAW_TYPE_PURE;
    pStreamInfo->bufNum = getBufNumFromMwStreamInfo(pUserStreamInfo);
    convertOut->vStreamInfoList.emplace(camsys::p1dma::CAMSV_QBIN, pStreamInfo);
  }
  //  rawi
  if (convertIn.pvOutImage_full_rawi.size() > 0) {
    convertOut->rawiFormat =
      convertIn.pvOutImage_full_rawi[0]->getImgFormat();
    MY_LOGD("pvOutImage_full_rawi format(%d)", convertOut->rawiFormat);
  } else {
    MY_LOGW("No rawi stream, use default format BAYER_10");
    convertOut->rawiFormat = eImgFmt_BAYER10;
  }
  //  resize yuv dma
  for (auto &str : convertIn.pOutImage_yuv_map) {
    //  set all yuvo
    auto pStreamInfo = std::make_shared<camsys::camcoordinator::StreamInfo>();
    pStreamInfo->size = str.second->getImgSize();
    pStreamInfo->format = str.second->getImgFormat();
    pStreamInfo->stride =
        (uint32_t)str.second->getBufPlanes().planes[0].rowStrideInBytes;
    pStreamInfo->rawType = ImageDescRawType::eIMAGE_DESC_RAW_TYPE_PROCESSED;
    pStreamInfo->bufNum = getBufNumFromMwStreamInfo(str.second);
    convertOut->vStreamInfoList.emplace(TO_PORT_ID(str.second), pStreamInfo);
  }
  //  DRZB2N dma
  if (convertIn.pOutImage_drzb2n.get()) {
    auto pStreamInfo = std::make_shared<camsys::camcoordinator::StreamInfo>();
    auto pUserStreamInfo = convertIn.pOutImage_drzb2n;
    pStreamInfo->size = pUserStreamInfo->getImgSize();
    pStreamInfo->format = pUserStreamInfo->getImgFormat();
    pStreamInfo->stride =
        (uint32_t)pUserStreamInfo->getBufPlanes().planes[0].rowStrideInBytes;
    pStreamInfo->rawType = ImageDescRawType::eIMAGE_DESC_RAW_TYPE_PROCESSED;
    pStreamInfo->bufNum = getBufNumFromMwStreamInfo(pUserStreamInfo);
    convertOut->vStreamInfoList.emplace(
        TO_PORT_ID(pUserStreamInfo), pStreamInfo);
  }
  //  ME dma
  if (convertIn.pOutImage_me.get()) {
    auto pStreamInfo = std::make_shared<camsys::camcoordinator::StreamInfo>();
    auto pUserStreamInfo = convertIn.pOutImage_me;
    pStreamInfo->size = pUserStreamInfo->getImgSize();
    pStreamInfo->format = pUserStreamInfo->getImgFormat();
    pStreamInfo->stride =
        (uint32_t)pUserStreamInfo->getBufPlanes().planes[0].rowStrideInBytes;
    pStreamInfo->rawType = ImageDescRawType::eIMAGE_DESC_RAW_TYPE_PROCESSED;
    pStreamInfo->bufNum = getBufNumFromMwStreamInfo(pUserStreamInfo);
    convertOut->vStreamInfoList.emplace(
        TO_PORT_ID(convertIn.pOutImage_me), pStreamInfo);
  }
  // camsv dma
  if (convertIn.pvOutImage_camsv.size() > 0) {
    auto pStreamInfo = std::make_shared<camsys::camcoordinator::StreamInfo>();
    auto pUserStreamInfo = convertIn.pvOutImage_camsv[0];
    pStreamInfo->size = pUserStreamInfo->getImgSize();
    pStreamInfo->format = pUserStreamInfo->getImgFormat();
    pStreamInfo->stride =
        (uint32_t)pUserStreamInfo->getBufPlanes().planes[0].rowStrideInBytes;
    pStreamInfo->rawType = ImageDescRawType::eIMAGE_DESC_RAW_TYPE_PROCESSED;
    pStreamInfo->bufNum = getBufNumFromMwStreamInfo(pUserStreamInfo);
    convertOut->vStreamInfoList.emplace(
        TO_PORT_ID(pUserStreamInfo), pStreamInfo);
  }

  const auto isVhdrMode = (static_cast<uint64_t>(sensorFeature & (
                          SensorFeature::HDR_MSTREAM_2EXP |
                          SensorFeature::HDR_STAGGER_2EXP |
                          SensorFeature::HDR_DCG_2EXP |
                          SensorFeature::HDR_LBMF_2EXP)) != 0LU);

  auto privateNodeEnableList = convertIn.privateNodeEnableList;
  if (bDumpRaw || (bHasVhdrMultiRawStream && isVhdrMode)) {
    privateNodeEnableList |= (1U << PrivateDma::IMGO);
    MY_LOGD("[S:%d M:%d] Enable private raw: bDumpRaw(%d) "
        "bHasVhdrMultiRawStream(%d) isVhdrMode(%d) "
        "sensorFeature(0x%x) privateNodeEnableList(0x%x)",
        sensorId, sensorInfo->scenario, bDumpRaw, bHasVhdrMultiRawStream,
        isVhdrMode, sensorFeature, privateNodeEnableList);
  } else {
    privateNodeEnableList &= ~(1U << PrivateDma::IMGO);
    MY_LOGD("[S:%d M:%d] No need private raw", sensorId, sensorInfo->scenario);
  }
  convertOut->privateNodeEnableList = privateNodeEnableList;

  IMetadata::IEntry externalIspModeEntry = mpGroupSetting->appMeta.entryFor(
    MTK_EXTERNAL_ISP_MODE);
  if (!externalIspModeEntry.isEmpty()) {
    if (externalIspModeEntry.itemAt(0, Type2Type<MINT32>()) ==
        MTK_EXTERNAL_ISP_ON) {
      convertOut->rawInputType =
        camsys::camcoordinator::RawInputType::EXTERNAL_ISP;
    }
  }

  #if 1  // [remove] debug-only
  BypassConfigDebugUtil byPassUtil;
  byPassUtil.removeUnavailableStreams(convertOut);
  #endif

  return convertOut;
}
/******************************************************************************
 *
 ******************************************************************************/
auto P1NodesBuilderImp::setSeamlessParams(
  const uint32_t sensorId,
  const uint32_t scenarioId,
  const std::shared_ptr<camsys::camcoordinator::P1ConfigureParams>
      pP1ConfigureParams,
  const std::shared_ptr<PhysicalCamSetting> pPhyCamSetting,
  const bool bSeamless,
  const bool bDumpRaw,
  const bool bHasVhdrMultiRawStream,
  const camsys::camcoordinator::SensorFeature& sensorFeature)
  -> std::shared_ptr<camsys::camcoordinator::P1ConfigureParams> {
  auto pSeamlessP1Param =
      std::make_shared<camsys::camcoordinator::P1ConfigureParams>();
  *pSeamlessP1Param = *(pP1ConfigureParams);

  CAM_ULOGM_ASSERT(pSeamlessP1Param.get(),
      "[S:%d M:%d] null pSeamlessP1Param", sensorId, scenarioId);

  auto pSensorSetting =
      std::make_shared<SensorInfo>(*(pSeamlessP1Param->sensorSetting));
  std::shared_ptr<ICamsysSensorInfoHelper> pCamsysSensorInfoHelper =
      ICamsysSensorInfoHelper::getInstance();
  MSize seamlessSensorSize = MSize(0, 0);
  int32_t seamlessFps = 0;
  pCamsysSensorInfoHelper->
      getSensorSize(sensorId, scenarioId, seamlessSensorSize);
  pCamsysSensorInfoHelper->getSensorFps(sensorId, scenarioId, seamlessFps);
  pSensorSetting->scenario = scenarioId;
  pSensorSetting->fps = static_cast<uint32_t>(seamlessFps);
  pSensorSetting->size = seamlessSensorSize;

  if (bSeamless) {
    pSensorSetting->seamlessScenarios = pPhyCamSetting->seamlessScenes;
  }
  pSeamlessP1Param->sensorSetting = pSensorSetting;

  const auto isVhdrMode = (static_cast<uint64_t>(sensorFeature & (
                          SensorFeature::HDR_MSTREAM_2EXP |
                          SensorFeature::HDR_STAGGER_2EXP |
                          SensorFeature::HDR_DCG_2EXP |
                          SensorFeature::HDR_LBMF_2EXP)) != 0LU);

  auto& privateNodeEnableList = pSeamlessP1Param->privateNodeEnableList;
  if (bDumpRaw || (bHasVhdrMultiRawStream && isVhdrMode)) {
    privateNodeEnableList |= (1U << PrivateDma::IMGO);
    MY_LOGD("[S:%d M:%d] Enable private raw: bDumpRaw(%d) "
        "bHasVhdrMultiRawStream(%d) isVhdrMode(%d) "
        "sensorFeature(0x%x) privateNodeEnableList(0x%x)",
        sensorId, scenarioId, bDumpRaw, bHasVhdrMultiRawStream,
        isVhdrMode, sensorFeature, privateNodeEnableList);
  } else {
    privateNodeEnableList &= ~(1U << PrivateDma::IMGO);
    MY_LOGD("[S:%d M:%d] No need private raw", sensorId, scenarioId);
  }

  auto& vStreamInfoList = pSeamlessP1Param->vStreamInfoList;
  const auto& vRawInfo = pPhyCamSetting->vRawInfo;
  CAM_ULOGM_ASSERT(vRawInfo.count(scenarioId),
      "[S:%d M:%d] rawInfo not found",  sensorId, scenarioId);
  if (vStreamInfoList.count(camsys::p1dma::FULL_RAW)) {
    MY_LOGD("[S:%d M:%d] replace original imgo", sensorId, scenarioId);
    auto pImgoStreamInfo = std::make_shared<StreamInfo>();
    pImgoStreamInfo->size = vRawInfo.at(scenarioId).size;
    pImgoStreamInfo->format = vRawInfo.at(scenarioId).format;
    pImgoStreamInfo->stride = vRawInfo.at(scenarioId).stride;
    vStreamInfoList.at(camsys::p1dma::FULL_RAW) = pImgoStreamInfo;
  } else {
    MY_LOGD("[S:%d M:%d] original imgo not found, skip",
        sensorId, scenarioId);
  }
  return pSeamlessP1Param;
}
/******************************************************************************
 *
 ******************************************************************************/
auto P1NodesBuilderImp::add_meta_stream(
  std::set<StreamId_T> &set,
  std::shared_ptr<IMetaStreamInfo> &dst,
  std::shared_ptr<IMetaStreamInfo> const& src)
  -> void {
  if (src.get()) {
    dst = src;
    set.emplace(src->getStreamId());
  }
}
/******************************************************************************
 *
 ******************************************************************************/
auto P1NodesBuilderImp::add_meta_stream(
  std::set<StreamId_T> &set,
  std::vector<std::shared_ptr<IMetaStreamInfo>> &dst,
  std::shared_ptr<IMetaStreamInfo> const& src)
  -> void {
  if (src.get()) {
    dst.push_back(src);
    set.emplace(src->getStreamId());
  }
}
/******************************************************************************
 *
 ******************************************************************************/
auto P1NodesBuilderImp::add_image_stream(
  std::set<StreamId_T> &set,
  std::shared_ptr<IImageStreamInfo> &dst,
  std::shared_ptr<IImageStreamInfo> const& src)
  -> void {
  if (src.get()) {
    dst = src;
    set.emplace(src->getStreamId());
  }
}

/******************************************************************************
 *
 ******************************************************************************/
auto P1NodesBuilderImp::add_image_stream(
  std::set<StreamId_T> &set,
  std::vector<std::shared_ptr<IImageStreamInfo>> &dst,
  std::shared_ptr<IImageStreamInfo> const& src)
  -> void {
  if (src.get()) {
    dst.push_back(src);
    set.emplace(src->getStreamId());
  }
}

/******************************************************************************
 *
 ******************************************************************************/
auto P1NodesBuilderImp::add_image_stream(
  std::set<StreamId_T> &set,
  std::unordered_map<uint16_t,
                     std::shared_ptr<IImageStreamInfo>>  &dst,
  std::shared_ptr<IImageStreamInfo> const& src)
  -> void {
  if (src.get()) {
    dst.emplace((StreamIdUtils::getP1DMAPort(src->getStreamId())),
                 src);
    set.emplace(src->getStreamId());
  }
}

/******************************************************************************
 *
 ******************************************************************************/
auto BypassConfigDebugUtil::removeUnavailableStreams(
    std::shared_ptr<camsys::camcoordinator::P1ConfigureParams> const& ptr)
    -> void {
  // read property
  uint32_t streamsCtrl =
      static_cast<uint32_t>(NSCam::Utils::Properties::property_get_int32(
          "vendor.debug.camera.p1.available_streams", 0));
  uint32_t prvNodeCtrl =
      static_cast<uint32_t>(NSCam::Utils::Properties::property_get_int32(
          "vendor.debug.camera.p1.available_prvnode", 0));
  MY_LOGD("get streams(0x%X) and prvNode(0x%X)", streamsCtrl, prvNodeCtrl);

  // if 0XFFFFFFFF return
  if ((streamsCtrl == 0) && (prvNodeCtrl == 0)) {
    return;
  }
  if (ptr == nullptr) {
    MY_LOGD("pointer to P1ConfigureParams is nullptr");
    return;
  }

  // Lambda function
  auto convertToP1Dma = [](uint32_t& ctrl) {
    std::vector<uint16_t> vOut;
    if (ctrl & ((1U) << IMGO))
      vOut.push_back(NSCam::camsys::p1dma::FULL_RAW);
    if (ctrl & ((1U) << YUVOR1))
      vOut.push_back(NSCam::camsys::p1dma::YUV_R1);
    if (ctrl & ((1U) << YUVOR2))
      vOut.push_back(NSCam::camsys::p1dma::YUV_R2);
    if (ctrl & ((1U) << ME))
      vOut.push_back(NSCam::camsys::p1dma::ME);
    if (ctrl & ((1U) << YUVOR3))
      vOut.push_back(NSCam::camsys::p1dma::YUV_R3);
    if (ctrl & ((1U) << FD))
      vOut.push_back(NSCam::camsys::p1dma::FD);
    if (ctrl & ((1U) << YUVOR4))
      vOut.push_back(NSCam::camsys::p1dma::YUV_R4);
    return vOut;
  };
  auto eraseNotEnable = [](auto const& enableList, auto& inMap) {
    auto tmp = inMap;
    inMap.clear();
    for (auto const& [key, value] : tmp) {
      if (std::find(enableList.begin(), enableList.end(), key) !=
          enableList.end()) {
        inMap.emplace(key, value);
      }
    }
  };
  auto dump = [](auto const& unorderedMap) {
    for (auto const& [key, value] : unorderedMap)
      MY_LOGD("NodeId: (%lu)", key);
  };

  if (streamsCtrl != 0) {
    MY_LOGD("Before erase: vStreamInfoList");
    dump(ptr->vStreamInfoList);

    // remove from vStreamInfoList
    auto vEnableStreams = convertToP1Dma(streamsCtrl);
    eraseNotEnable(vEnableStreams, ptr->vStreamInfoList);

    MY_LOGD("After erase: vStreamInfoList");
    dump(ptr->vStreamInfoList);
  }

  // directlt replace privateNodeEnableList
  if (prvNodeCtrl != 0) {
    MY_LOGD("privateNodeEnableList from 0x%X to 0x%X",
            ptr->privateNodeEnableList, prvNodeCtrl);
    ptr->privateNodeEnableList = prvNodeCtrl;
  }
}
};  // namespace NSP1Node
};  // namespace pipeline
};  // namespace v3
};  // namespace NSCam
