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

#include "pipeline/hwnode/PreProcNode/adapter/P1Offline/P1Offline.h"

#include <optional>
#include <cinttypes>
#include <memory>
#include <utility>
#include <vector>
#include <unordered_map>
#include <mutex>
#include <sstream>

#define LOG_TAG "MtkCam/PreProcNode/P1Offline"
#include "pipeline/hwnode/PreProcNode/Log.h"
#include "mtkcam-core/pipeline/hwnode/MyUtils.h"
#include "mtkcam-core/hw/camsys/dma_map/dma_map.h"
#include "mtkcam-core/hw/camsys/cam_ctrl/ICamCtrl.h"
#include "mtkcam-core/hw/camsys/cam_controller/ICamController.h"
#include "mtkcam-interfaces/aaahal/aaa_hal_ctrl/IHal3AAssist.h"
#include "mtkcam-interfaces/pipeline/hwnode/StreamId.h"
#include "mtkcam-interfaces/utils/imgbuf/IImageBuffer.h"
#include "mtkcam-interfaces/pipeline/stream/IStreamInfo.h"
#include "mtkcam-interfaces/utils/metadata/client/mtk_metadata_tag.h"
#include "mtkcam-interfaces/utils/ndd/INdd.h"
#include "tuning_mapping/cam_idx_struct_ext.h"

namespace NSCam {
namespace v3 {
namespace pipeline {
namespace PreProc {

static constexpr auto folderName = "/data/vendor/p1offline/";

static inline constexpr std::optional<TuningUtils::eModule> getNddModule(
    camsys::pipemgr::isp7::NodeId nodeId) {
  switch (nodeId) {
    case camsys::pipemgr::isp7::NODE_ID_RAWI_2:
      return TuningUtils::eModule::kRAWI_R2;
    case camsys::pipemgr::isp7::NODE_ID_YUVO_1:
      return TuningUtils::eModule::kYUVO_R1;
    case camsys::pipemgr::isp7::NODE_ID_YUVO_2:
      return TuningUtils::eModule::kYUVO_R2;
    case camsys::pipemgr::isp7::NODE_ID_YUVO_3:
      return TuningUtils::eModule::kYUVO_R3;
    case camsys::pipemgr::isp7::NODE_ID_YUVO_4:
      return TuningUtils::eModule::kYUVO_R4;
    case camsys::pipemgr::isp7::NODE_ID_DRZS4NO_3:
      return TuningUtils::eModule::kDRZS4NO_R3;
    default:
      return std::nullopt;
  }
}

static inline void dumpImageBuffer(std::uint32_t frameNo,
    camsys::pipemgr::isp7::NodeId nodeId, mcam::IImageBuffer& buffer) {
  std::ostringstream oss(folderName, std::ios_base::ate);
  oss << "f" << frameNo << "_" << "node" << nodeId << "_"
    << buffer.getImgSize().w << "x"
    << buffer.getImgSize().h << "_stride" << buffer.getBufStridesInBytes(0)
    << "." << Utils::Format::queryImageFormatName(buffer.getImgFormat());
  buffer.saveToFile(oss.str().c_str());
}

std::int32_t P1Offline::init(const InitParam& initParam) {
  for (auto& [sensorId, infoArr] : initParam.imageStreamInfoMap) {
    auto& dataArr = mImageStreamDataMap.try_emplace(sensorId).first->second;
    for (auto imageStream : imageStreams) {
      setupImageStreamInfo(
          infoArr[imageStream].get(),
          imageStream,
          dataArr[imageStream]);
    }
  }
  auto& imageStreamInfoArrPair = *std::max_element(
      initParam.imageStreamInfoMap.begin(), initParam.imageStreamInfoMap.end(),
      [](const auto& pA, const auto& pB) {
        return pA.second[IMAGE_STREAM_IN]->getImgSize().w
          < pB.second[IMAGE_STREAM_IN]->getImgSize().w;
      });
  mpCamController = camsys::camctrl::ICamController::createInstance();
  if (mpCamController == nullptr) {
    MY_LOGE("mpCamController == nullptr");
    return -1;
  }
  {
    using camsys::camcoordinator::P1ConfigureParams;
    using camsys::camcoordinator::StreamInfo;
    auto pConfigParams = std::make_shared<P1ConfigureParams>();
    auto sensorId = imageStreamInfoArrPair.first;
    pConfigParams->sourceSensorId = sensorId;
    MY_LOGD("sourceSensorId:%zu", static_cast<std::size_t>(sensorId));
    auto& sensorModeMap = initParam.sensorModeMap;
    if (auto it = sensorModeMap.find(sensorId); it != sensorModeMap.end()) {
      pConfigParams->sourceSensorMode = it->second;
    } else {
      MY_LOGE("sensor id not found in map");
    }
    pConfigParams->privateNodeEnableList =
      (1U << camsys::camcoordinator::PrivateDma::CFG);
    auto& streamInfoMap = pConfigParams->vStreamInfoList;
    auto& dataArr = mImageStreamDataMap.at(sensorId);
    for (auto imageStream : imageStreams) {
      auto& data = dataArr[imageStream];
      if (!data.isConfig) {
        continue;
      }
      auto pStreamInfo = std::make_shared<StreamInfo>();
      pStreamInfo->size = data.imgSize;
      pStreamInfo->format = data.imgFormat;
      pStreamInfo->stride = data.stride;
      streamInfoMap.emplace(
        stream2P1DMA(data.streamId, imageStream, data.imgFormat),
        std::move(pStreamInfo));
    }
    camsys::camcoordinator::AgentParams agentParams;
    {
      using camsys::camcoordinator::DynamicMetaInfo;
      using mtk::hal3a::IHal3AAssist;
      using mtk::hal3a::mtk_3a_stt_info;
      DynamicMetaInfo &dynamicMetaInfo = agentParams.dynamicMetaInfo;
      auto sourceSensorId = pConfigParams->sourceSensorId;
      auto sourceSensorMode = pConfigParams->sourceSensorMode;
      auto pIsphal = mtk::ispcf::IHalISPAdapter::createInstance(
          sourceSensorId, DEFAULT_USER_ID);
      mtk_isp_buf_info isphal_info;
      pIsphal->queryISPBufferInfo(&isphal_info);
      dynamicMetaInfo.cacSupportMap[sourceSensorId] = isphal_info.support_cac;
      MY_LOGD("S:%d cac:%d", sourceSensorId, isphal_info.support_cac);

      std::shared_ptr<IHal3AAssist> hal3a =
          IHal3AAssist::createInstance(sourceSensorId);
      mtk_3a_stt_info stt_info;
      hal3a->get3ASttInfo(sourceSensorMode, &stt_info);
      dynamicMetaInfo.aaoBlkNumMap[sourceSensorId][sourceSensorMode] =
          stt_info.aao_blk_num;
      dynamicMetaInfo.afoBlkNumMap[sourceSensorId][sourceSensorMode] =
          stt_info.afo_blk_num;
    }

    {
      using NSCam::camsys::camcoordinator::CamsysConfigParams;
      auto& featureParamMap = agentParams.featureParamMap;
      CamsysConfigParams::Normal normal = {};
      CamsysConfigParams camsysCfg = {
        .featureId = CamsysConfigParams::M2M_NORMAL,
        .feature = normal
      };
      featureParamMap.emplace(camsys::pipemgr::isp7::NO_SENSOR,
          std::make_shared<CamsysConfigParams>(camsysCfg));
    }

    agentParams.p1ParamsContainer[
      camsys::pipemgr::isp7::NO_SENSOR][SCENARIO_NONE]
        = std::move(pConfigParams);
    agentParams.defaultModeMap.emplace(
        camsys::pipemgr::isp7::NO_SENSOR, SCENARIO_NONE);
    agentParams.bRequireNewClient = false;
    MY_LOGD("registerForAgentKey +");
    auto agentKey = camsys::camctrl::ICamController::registerForAgentKey(
        agentParams);
    MY_LOGD("registerForAgentKey -");
    MY_LOGD("mpCamController->setupAgent +");
    mpCamController->setupAgent(agentKey);
    MY_LOGD("mpCamController->setupAgent -");
  }
  using camsys::camctrl::CamCtrlParam;
  using camsys::camctrl::CamCtrlInit;
  using camsys::camctrl::CamCtrlCfg;
  {
    CamCtrlParam param;
    param.mOpenId = camsys::pipemgr::isp7::NO_SENSOR;
    param.mMode = static_cast<std::uint32_t>(
        camsys::camctrl::CAM_CTRL_MODE_OFFLINE);
    param.mSensorIdList = initParam.sensorIdList;
    MY_LOGD("mpCamController->open +");
    mpCamController->open(param);
    MY_LOGD("mpCamController->open -");
  }
  {
    CamCtrlInit init;
    init.mCfgAppMeta = initParam.appConfig;
    init.mCfgHalMeta = initParam.halConfig;
    init.mSensorMode = SCENARIO_NONE;
    MY_LOGD("mpCamController->init +");
    mpCamController->init(init);
    MY_LOGD("mpCamController->init -");
  }
  MY_LOGD("mpCamController->config +");
  CamCtrlCfg camCtrlCfg;
  camCtrlCfg.mpP1OfflineNotify = this;
  mpCamController->config(camCtrlCfg);
  MY_LOGD("mpCamController->config -");
  if (MINT32 apuDcHint = 0; IMetadata::getEntry<MINT32>(&initParam.appConfig,
        MTK_POSTPROCDEV_VSE_APU_DIRECT_COUPLE_HINT,
        apuDcHint) && apuDcHint != 0) {
    mIsApuDc = true;
    MY_LOGD("MTK_POSTPROCDEV_VSE_APU_DIRECT_COUPLE_HINT is 1");
  }
  mpPreProcNotify = initParam.pPreProcNotify;
  return 0;
}

std::int32_t P1Offline::start() {
  using camsys::camctrl::CamCtrlStart;
  MY_LOGD("mpCamController->start +");
  mpCamController->start(CamCtrlStart{});
  MY_LOGD("mpCamController->start -");
  return 0;
}

std::int32_t P1Offline::enque(std::uint32_t frameNo, const Request& request) {
  auto spJobber = camsys::camctrl::ICamCtrlJobber::createJobber();
  auto spJob = std::make_shared<camsys::camctrl::CamCtrlJob>(frameNo);
  spJob->mFrameSet = std::vector<MINT32>{static_cast<MINT32>(frameNo)};
  auto sensorId = request.sensorId;
  spJob->mSensorId = request.sensorId;
  auto pInputBuffer = request.imageBufferArr[IMAGE_STREAM_IN];
  if (pInputBuffer == nullptr) {
    MY_LOGE("No input buffer");
    return -1;
  }
  if (int64_t token; IMetadata::getEntry<MINT64>(
        request.appControl,
        MTK_POSTPROCDEV_VSE_APU_DIRECT_COUPLE_TOKEN_ID, token)) {
    spJob->mOptApuTokenId = token;
    MY_LOGD("APU direct couple");
  }
  if (mEnableDump) {
    dumpImageBuffer(frameNo,
        mImageStreamDataMap.at(sensorId)[IMAGE_STREAM_IN].nodeId,
        *pInputBuffer);
  }
  const auto& inputSize = pInputBuffer->getImgSize();
  for (auto imageStream : imageStreams) {
    setupJob(sensorId, request.cropMap, inputSize, imageStream,
        request.imageBufferArr[imageStream], *spJob);
  }
  auto& reqMeta = [this, frameNo]() -> auto& {
    std::lock_guard lock(mReqMetaQMtx);
    return mReqMetaMap.try_emplace(frameNo).first->second;
  }();
  reqMeta.pHalControl = request.halControl;
  if (!tryGetMetadata(request.halControl, MTK_POSTPROC_APP_RESULT,
        reqMeta.postProcRes)) {
    MY_LOGE("No MTK_POSTPROC_APP_RESULT");
  }
  spJob->mTuneCtrlMetaSetEx = mtk_halisp_metaset(&reqMeta.postProcRes,
      request.halControl);
  spJob->mTuneCtrlMetaSet = mtk_halisp_metaset(request.appControl,
      request.halControl);
  spJob->mTuneResultMetaSet = mtk_halisp_metaset(&reqMeta.appRes,
      &reqMeta.halRes);
  if (reqMeta.pHalControl == nullptr) {
    MY_LOGE("No hal control meta");
  }
  // ndd
  if (auto pNdd = TuningUtils::INdd::getInstance(); pNdd != nullptr
      && pNdd->is_enable_ndd() && reqMeta.pHalControl != nullptr) {
    MY_LOGD("Enable ndd");
    TuningUtils::NddData nddData;
    TuningUtils::eCategory nddCategory;
    pNdd->query_ndd_info(*reqMeta.pHalControl, nddCategory, nddData);
    nddData.stage = NSIspTuning::EStage_P1_3rd;
    nddData.sensorId = static_cast<TuningUtils::eSensorId>(request.sensorId);
    char str[128];
    if (pNdd->query_file_path(nddCategory, TuningUtils::eModule::kREG_P1,
      nddData, str)) {
        MY_LOGW("query_file_path failed");
    }
    spJob->mRegFilePath = str;
  }
  spJobber->assign(spJob);
  spJob.reset();
  // preEnQ
  if (!mpCamController->preEnQ(spJobber)) {
    MY_LOGE("preEnQ fail");
    {
      std::lock_guard lock(mReqMetaQMtx);
      mReqMetaMap.erase(frameNo);
    }
    mReqMetaMapCv.notify_one();
    return -1;
  }
  return 0;
}

void P1Offline::dropSubmission(
  std::shared_ptr<camsys::camctrl::ICamCtrlJobber>& spJobber) {
  std::uint32_t frameNo = spJobber->id();
  {
    std::lock_guard lock(mReqMetaQMtx);
    mReqMetaMap.erase(frameNo);
  }
  mReqMetaMapCv.notify_one();
  if (mpPreProcNotify != nullptr) {
    mpPreProcNotify->dropTask(frameNo);
  }
  return;
}

void P1Offline::dequeSubmission(
  std::shared_ptr<camsys::camctrl::ICamCtrlJobber>& spJobber) {
  if (spJobber == nullptr) {
    MY_LOGF("spJobber == nullptr");
    return;
  }
  Result result;
  std::uint32_t frameNo = spJobber->id();
  result.status = FAIL;
  auto spJob = spJobber->acquireJobLock("P1Offline");
  if (spJob == nullptr) {
    MY_LOGF("acquireJobLock fail, spJob == nullptr");
    return;
  }
  auto pReqMeta = [this, frameNo]() {
    std::lock_guard lock(mReqMetaQMtx);
    auto it = mReqMetaMap.find(frameNo);
    return it != mReqMetaMap.end() ? &it->second : nullptr;
  }();
  if (pReqMeta == nullptr) {
    MY_LOGF("frameNo %" PRIu32 " not found in mReqMetaMap", frameNo);
    return;
  }
  auto& reqMeta = *pReqMeta;
  if (reqMeta.pHalControl == nullptr) {
    MY_LOGE("No hal control meta");
  }
  // ndd
  if (auto pNdd = TuningUtils::INdd::getInstance(); pNdd != nullptr
      && pNdd->is_enable_ndd() && reqMeta.pHalControl != nullptr) {
    MY_LOGD("Enable ndd");
    TuningUtils::NddData nddData;
    TuningUtils::eCategory nddCategory;
    pNdd->query_ndd_info(*reqMeta.pHalControl, nddCategory, nddData);
    nddData.stage = NSIspTuning::EStage_P1_3rd;
    nddData.sensorId = static_cast<TuningUtils::eSensorId>(spJob->mSensorId);
    for (const auto& info : spJob->mInfoSet) {
      auto optNddModule = getNddModule(info.id);
      if (!optNddModule.has_value()) {
        MY_LOGE("invalid node id:%zu", static_cast<std::size_t>(info.id));
        continue;
      }
      auto pBuf = info.img_buf;
      if (pBuf == nullptr) {
        MY_LOGE("node id:%zu buffer is null",
            static_cast<std::size_t>(info.id));
        continue;
      }
      NDD_DUMP(nddCategory, *optNddModule, nddData, pBuf);
    }
  }
  if (mEnableDump) {
    for (const auto& info : spJob->mInfoSet) {
      if (info.id ==
          mImageStreamDataMap.at(spJob->mSensorId)[IMAGE_STREAM_IN].nodeId) {
        continue;
      }
      auto pBuf = info.img_buf;
      if (pBuf == nullptr) {
        MY_LOGE("node id:%zu buffer is null",
            static_cast<std::size_t>(info.id));
        continue;
      }
      dumpImageBuffer(frameNo, info.id, *pBuf);
    }
  }
  spJobber->releaseJobUnlock(spJob);
  result.pAppRes = &reqMeta.appRes;
  result.pHalRes = &reqMeta.halRes;
  result.status = OK;
  if (mpPreProcNotify != nullptr) {
    mpPreProcNotify->dequeTask(frameNo, result);
  }
  {
    std::lock_guard lock(mReqMetaQMtx);
    mReqMetaMap.erase(frameNo);
  }
  mReqMetaMapCv.notify_one();
  return;
}

std::int32_t P1Offline::stop() {
  if (mIsApuDc) {
    MY_LOGD("wait drain +");
    {
      std::unique_lock l(mReqMetaQMtx);
      mReqMetaMapCv.wait(l, [this]() { return mReqMetaMap.empty(); });
    }
    MY_LOGD("wait drain -");
  }
  using camsys::camctrl::CamCtrlStop;
  mpCamController->stop(CamCtrlStop{});
  return 0;
}

std::int32_t P1Offline::uninit() {
  mpCamController->uninit();
  mpCamController->close();
  return 0;
}

void P1Offline::setupJob(SensorId sensorId,
    const std::unordered_map<StreamId_T, MRect>& cropMap,
    const MSize& inputSize,
    IMAGE_STREAM imageStream, mcam::IImageBuffer* pImageBuffer,
    camsys::camctrl::CamCtrlJob& job) {
  if (pImageBuffer == nullptr) {
    return;
  }
  auto& streamData = mImageStreamDataMap.at(sensorId)[imageStream];
  camsys::pipemgr::isp7::DataInfo info;
  info.id = streamData.nodeId;
  info.img_buf = pImageBuffer;
  info.dst_size = pImageBuffer->getImgSize();
  if (auto it = cropMap.find(streamData.streamId); it != cropMap.end()) {
    info.crop_region = it->second;
  } else {
    info.crop_region = MRect(MPoint(0, 0), inputSize);
  }
  job.mInfoSet.push_back(std::move(info));
}

void P1Offline::setupImageStreamInfo(const IImageStreamInfo* streamInfo,
    IMAGE_STREAM imageStream, StreamData& streamData) {
  if (streamInfo == nullptr) {
    return;
  }
  streamData.isConfig = true;
  auto streamId = streamInfo->getStreamId();
  auto imgFormat = streamInfo->getImgFormat();
  streamData.streamId = streamId;
  streamData.nodeId = camsys::p1dma::mapStreamPort(
    stream2P1DMA(streamId, imageStream, imgFormat));
  streamData.imgSize = streamInfo->getImgSize();
  streamData.imgFormat = imgFormat;
  streamData.stride = streamInfo->getBufPlanes().planes[0].rowStrideInBytes;
  streamData.bufCount = streamInfo->getBufCount();
}

// static
std::uint16_t P1Offline::stream2P1DMA(StreamId_T streamId,
    IMAGE_STREAM imageStream, [[maybe_unused]] MINT imgFormat) {
  return imageStream == IMAGE_STREAM_IN ? camsys::p1dma::RAWI
    : StreamIdUtils::getP1DMAPort(streamId);
}

}  // namespace PreProc
}  // namespace pipeline
}  // namespace v3
}  // namespace NSCam
