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
 * MediaTek Inc. (C) 2018. All rights reserved.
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

#define LOG_TAG "DepthMapPipe/ImgParamTemplateProvider"

#include "5.5/flowOption/imgparams/ImgParamTemplateProvider.h"

#include <memory>
#include <utility>

#include "./camera_custom_stereo.h"

#include "mtkcam-interfaces/def/common.h"
#include "mtkcam-interfaces/feature/stereo/hal/stereo_setting_provider.h"
#include "mtkcam-interfaces/utils/TuningUtils/FileDumpNamingRule.h"
#include "mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h"

#include "5.5/utils/Log.h"
#include "5.5/DepthMapPipeUtils.h"
#include "5.5/bufferSizeMgr/NodeBufferSizeMgr.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_SFPIPE_DEPTH);

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace NSDepthMap {

using mtk::ispcf::IHalISPAdapter;
using NSImgStream::ExtraParamStruct;
using NSImgStream::FEInfo;
using NSImgStream::FMInfo;
using NSImgStream::ImgParams;
using NSImgStream::PortInfo;
using NSImgStream::PQPortInfo;
using NSImgStream::SRZInfo;
using NSImgStream::WPEInfo;

SensorContext::SensorContext(const uint32_t& sensorID) : mSensorID(sensorID) {
  VSDOF_LOGI("+, this(%p)", this);
  this->init();
  VSDOF_LOGI("-");
}

SensorContext::~SensorContext() {
  VSDOF_LOGI("+");
  this->uninit();
  VSDOF_LOGI("-");
}

void SensorContext::init() {
  TRACE_FUNC_ENTER();
  mISPHal = IHalISPAdapter::createInstance(mSensorID, VSDOF_USER_ID);
  TRACE_FUNC_EXIT();
}

void SensorContext::uninit() {
  TRACE_FUNC_ENTER();
  mISPHal = NULL;
  TRACE_FUNC_EXIT();
}

ImgParamTemplateProvider::ISPParam::ISPParam(ImgParamTemplateProvider& provider,
                                             ISPParamHintPtr& hintPtr)
    : mHintPtr(hintPtr), mParent(provider) {
  TRACE_FUNC_ENTER();
  this->init();
  TRACE_FUNC_EXIT();
}

ImgParamTemplateProvider::ISPParam::ISPParamHint::ISPParamHint(
    const RequestPtr& pRequest,
    Filler& rImgFiller,
    const NodeID_T& nodeID,
    const uint32_t& frameID,
    const uint32_t& sensorID,
    const uint32_t& stageID)
    : mRequest(pRequest),
      mImgFiller(rImgFiller),
      mNodeID(nodeID),
      mFrameID(frameID),
      mSensorID(sensorID),
      mStageID(stageID) {
  TRACE_FUNC_ENTER();
  TRACE_FUNC_EXIT();
}

void ImgParamTemplateProvider::ISPParam::init() {
  TRACE_FUNC_ENTER();
  // get tuning buf
  auto pHandler = mHintPtr->mRequest->getBufferHandler();
  mcam::IImageBuffer* pTunBuf = nullptr;
  pHandler->requestBuffer(mHintPtr->mNodeID, BID_TUNING_IN, pTunBuf);
  // get in/out APP/HAL meta
  BufferID_T halMetaBID =
      mHintPtr->mSensorID ? BID_META_IN_HAL_MAIN2 : BID_META_IN_HAL_MAIN1;
  IMetadata* inApp = nullptr;
  IMetadata* inHal = nullptr;
  IMetadata* outApp = nullptr;
  IMetadata* outHal = nullptr;
  pHandler->requestMetadata(mHintPtr->mNodeID, BID_META_IN_APP, inApp);
  pHandler->requestMetadata(mHintPtr->mNodeID, halMetaBID, inHal);
  pHandler->requestMetadata(mHintPtr->mNodeID, BID_META_OUT_APP, outApp);
  pHandler->requestMetadata(mHintPtr->mNodeID, BID_META_OUT_HAL, outHal);

  // 1. MetaSet
  mInMetaSet.appMeta = inApp;
  mInMetaSet.halMeta = inHal;
  mOutMetaSet.appMeta = outApp;
  mOutMetaSet.halMeta = outHal;
  // 2. Control
  mControl.stage = mHintPtr->mStageID;
  mControl.action = mParent.m_pipe_usage.isStereoPreview()
                        ? NSIspTuning::EAction_Preview
                        : NSIspTuning::EAction_Video;
  mControl.update_mode = mtk::isphal::kIspUpdateModeAuto;
  // 2.2 P2 meta tuning buffer
  mOutTun.p2_meta_buffer = this->toIspHalBuffer(pTunBuf, true);
  // 2.3 PQInfo
  this->setPQInfo();
  // 3. Statistics (NULL)
  {}
  // use sensorID to get the fetching ISPHal instance
  auto ISPHalPtr = mParent.mISPHalMap[mHintPtr->mSensorID]->mISPHal;
  // query tuning data (fill in tuning buffer)
  ISPHalPtr->getImgSysMetaTuning(mInMetaSet, mInMetaSet, mControl, mInStt,
                                 mOutTun, &mOutMetaSet);
  // Input: METAI
  mHintPtr->mImgFiller.setInput(mHintPtr->mFrameID, NSImgStream::IMG_PORT_METAI,
                                pTunBuf);
  TRACE_FUNC_EXIT();
}

void ImgParamTemplateProvider::ISPParam::setPQInfo() {
  TRACE_FUNC_ENTER();
  // fetching the frameParam by frameID
  auto& targetImgParam = mHintPtr->mImgFiller.mTargetImgParam;
  auto& frameParam = targetImgParam.mvFrameParams.at(mHintPtr->mFrameID);
  // input image descripor
  auto SetInImgDes = [&](NSImgStream::IMG_PORT port) {
    for (PortInfo& portInfo : frameParam.mvIn) {
      if (portInfo.mPortIdx == port && portInfo.mBuffer != nullptr) {
        mOutTun.in_image =
            std::make_pair(toIspHalImageBuffer(portInfo.mBuffer.get()), 0);
        break;
      }
    }
  };
  // output image descripor
  auto SetOutImgDes = [&](NSImgStream::IMG_PORT port) {
    for (PortInfo& portInfo : frameParam.mvOut) {
      if (portInfo.mPortIdx == port) {
        if (portInfo.mBuffer != nullptr) {
          mOutTun.out_image.emplace_back(
            std::make_pair(
              this->toIspHalImageBuffer(portInfo.mBuffer.get()), 0));
        }
        break;
      }
    }
  };
  // fill PQInfo when PQ-DIP
  auto SetPQInfo = [&](NSImgStream::IMG_PORT port, const uint32_t sID) {
    for (PortInfo& portInfo : frameParam.mvOut) {
      if (portInfo.mPortIdx == port && portInfo.mBuffer != nullptr) {
        mtk::isphal::PQInfo info = {
            .CropSize = this->toIspHalSize(portInfo.mSrcCrop),
            .OutSize = this->toIspHalSize(portInfo.mBuffer->getImgSize()),
            .serial_id = sID,
            .ctrl = mtk::isphal::kIspPQControlModeAuto};
        mOutTun.pq_info.emplace_back(info);
        break;
      }
    }
  };
  //
  SetInImgDes(NSImgStream::IMG_PORT_PIMGI);     // PQ-DIP
  SetInImgDes(NSImgStream::IMG_PORT_TIMGI);     // TRAW
  SetInImgDes(NSImgStream::IMG_PORT_WPE_WPEI);  // WPE-TRAW
  SetInImgDes(NSImgStream::IMG_PORT_WPE_TNR_WPEI);
  SetInImgDes(NSImgStream::IMG_PORT_RFEOI);     // DIP
  SetInImgDes(NSImgStream::IMG_PORT_LFEOI);     // DIP
  //
  SetOutImgDes(NSImgStream::IMG_PORT_WDMAO);
  SetOutImgDes(NSImgStream::IMG_PORT_TYUV2O);
  SetOutImgDes(NSImgStream::IMG_PORT_TYUV5O);
  SetOutImgDes(NSImgStream::IMG_PORT_WPE_WPEO);
  SetOutImgDes(NSImgStream::IMG_PORT_WPE_TNR_WPEO);
  SetOutImgDes(NSImgStream::IMG_PORT_FMO);
  // WDMAO and WROTO
  SetPQInfo(NSImgStream::IMG_PORT_WROTO, WROTO_SID);
  SetPQInfo(NSImgStream::IMG_PORT_WDMAO, WDMAO_SID);
  TRACE_FUNC_EXIT();
}

size_t ImgParamTemplateProvider::ISPParam::getBitDepth(EImageFormat fmt) {
  return std::atoi(IMAGE_FORMAT_TO_BITS(fmt));
}

mtk::isphal::size ImgParamTemplateProvider::ISPParam::toIspHalSize(
    const MSize size) {
  mtk::isphal::size s = {.width = static_cast<uint32_t>(size.w),
                         .height = static_cast<uint32_t>(size.h)};
  return s;
}

mtk::isphal::size ImgParamTemplateProvider::ISPParam::toIspHalSize(
    const NSImgStream::CropInfo cropInfo) {
  mtk::isphal::size s = {.width = static_cast<uint32_t>(cropInfo.CropW),
                         .height = static_cast<uint32_t>(cropInfo.CropH)};
  return s;
}

mtk::isphal::Buffer ImgParamTemplateProvider::ISPParam::toIspHalBuffer(
    mcam::IImageBuffer* pImgBuf, const bool needVA) {
  // NOTE: currently NONEED for VA with P1 hal buffer
  // ONLY p2_meta_buffer (tuning buffer) needs VA
  intptr_t va = needVA ? pImgBuf->getBufVA(0) : 0;
  return pImgBuf ? mtk::isphal::Buffer(va, pImgBuf->getPlaneFD(0),
                                       pImgBuf->getBufOffsetInBytes(0),
                                       pImgBuf->getBufSizeInBytes(0),
                                       static_cast<NSCam::EImageFormat>(
                                         pImgBuf->getImgFormat()))
                 : mtk::isphal::Buffer();
}

mtk::isphal::ImageBuffer
ImgParamTemplateProvider::ISPParam::toIspHalImageBuffer(
    mcam::IImageBuffer* pImgBuf) {
  EImageFormat fmt = static_cast<EImageFormat>(pImgBuf->getImgFormat());
  bool isRaw = isHalRawFormat(fmt);
  mtk::isphal::Buffer buf = this->toIspHalBuffer(pImgBuf, false);
  MSize size = pImgBuf->getImgSize();
  return mtk::isphal::ImageBuffer(
                     size.w, size.h, getBitDepth(fmt),
                     isRaw ? mtk::isphal::kImageDomainBayer
                           : mtk::isphal::kImageDomainYUV,
                     buf,
                     static_cast<mcam::Dataspace>(pImgBuf->getColorSpace()));
}

void ImgParamTemplateProvider::ISPParam::uninit() {
  TRACE_FUNC_ENTER();
  mHintPtr = NULL;
  TRACE_FUNC_EXIT();
}

ImgParamTemplateProvider::ISPParam::~ISPParam() {
  TRACE_FUNC_ENTER();
  this->uninit();
  TRACE_FUNC_EXIT();
}

ImgParamTemplateProvider::ImgParamTemplateProvider(
        const DepthMapPipeUsage& usage,
        const std::shared_ptr<NodeBufferSizeMgr>& manager)
    : m_pipe_usage(usage),
      m_buffer_size_mgr(manager) {
  VSDOF_LOGI("+, this(%p)", this);
  // Record the frame index of the L/R-Side which is defined by ALGO.
  // L-Side could be main1 or main2 which can be identified by the sensors'
  // locations. Frame 0,3,5 is main1, 1,2,6 is main2.
  if (STEREO_SENSOR_REAR_MAIN_TOP ==
      StereoSettingProvider::getSensorRelativePosition()) {
    frameIdx_LSide[0] = 3;  // frame index of Left Side(Main1)
    frameIdx_LSide[1] = 5;
    frameIdx_RSide[0] = 2;  // frame index of Right Side(Main2)
    frameIdx_RSide[1] = 4;
  } else {
    // Main1: R, Main2: L
    frameIdx_LSide[0] = 2;
    frameIdx_LSide[1] = 4;
    frameIdx_RSide[0] = 3;
    frameIdx_RSide[1] = 5;
  }

  init();

  VSDOF_LOGI("-");
}

void ImgParamTemplateProvider::init() {
  VSDOF_LOGI("+");

  buildSensorContextMap(m_pipe_usage.getAllSensorIDs());

  // use masterID to query tuning buffer size
  const uint32_t masterID = m_pipe_usage.getMainSensorID();
  auto it = mISPHalMap.find(masterID);
  if (it == mISPHalMap.end()) {
    VSDOF_LOGE("Cannot find ISPHal instance with sensorID:%u", masterID);
    return;
  }
  // set up tuning size
  size_t tunBufSize = it->second->mISPHalInfo.imgsys_streaming_meta_size;
  VSDOF_LOGI("imgsys_streaming_meta_size:%zu", tunBufSize);
  m_buffer_size_mgr->setTuningBufPoolSize(tunBufSize);

  // prepare template params
  if (!prepareFEFM() || !prepareWPE() || !prepareME()) {
    VSDOF_LOGE("prepare template params failed!");
  }
  VSDOF_LOGI("-");
}

void ImgParamTemplateProvider::uninit() {
  VSDOF_LOGI("+");
  mFETuningInfoMap.clear();
  mFMTuningBufferMap_LtoR.clear();
  mFMTuningBufferMap_RtoL.clear();
  mISPHalMap.clear();
  m_buffer_size_mgr = nullptr;
  VSDOF_LOGI("-");
}

bool ImgParamTemplateProvider::buildSensorContextMap(
    const std::vector<uint32_t>& sensorIDs) {
  TRACE_FUNC_ENTER();
  bool ret = true;
  // query ISP buffer info for each sensorID
  for (const uint32_t& id : sensorIDs) {
    if (id != -1 && mISPHalMap[id] == NULL) {
      mISPHalMap[id] = std::make_shared<SensorContext>(id);
      if (!mISPHalMap[id]->mISPHal->queryISPBufferInfo(
              &mISPHalMap[id]->mISPHalInfo)) {
        VSDOF_LOGE("Query ISPBufInfo failed, sensorID:%d", id);
        ret = false;
        break;
      }
      VSDOF_LOGI("id:%d, imgsys meta size:%lu", id,
                  mISPHalMap[id]->mISPHalInfo.imgsys_streaming_meta_size);
    }
  }
  TRACE_FUNC_EXIT();
  return ret;
}

bool ImgParamTemplateProvider::queryTuningInfo(
    const NodeID_T& nodeID,
    const RequestPtr& pRequest,
    const uint32_t& frameID,
    Filler& rImgFiller,
    const uint32_t& sensorID,
    const uint32_t stageID) {
  if (nodeID == -1 || frameID == -1 || sensorID == -1 || stageID == -1) {
    VSDOF_LOGE("wrong input parameter, "
               "nodeID=%d, frameID=%u, sensorID=%u, stageID:%u",
                nodeID, frameID, sensorID, stageID);
    return false;
  }
  TRACE_FUNC_ENTER();
  uint32_t reqID = pRequest->getRequestNo();
  VSDOF_DEBUG("reqID(%u) nodeID(%d) frameID(%u) "
              "sensorID(%u) stageID(%u)",
              reqID, nodeID, frameID, sensorID, stageID);
  // create new ISPParam by each HW run
  {
    auto hintPtr = std::make_shared<ISPParam::ISPParamHint>(
        pRequest, rImgFiller, nodeID, frameID, sensorID, stageID);
    // the detail of how to query tuning info is implemented
    // in ISPParam::init function
    auto ISPParamPtr = std::make_shared<ISPParam>(*this, hintPtr);
  }
  // ISPParamPtr lifecycle ends here
  TRACE_FUNC_EXIT();
  return true;
}

ImgParamTemplateProvider::~ImgParamTemplateProvider() {
  VSDOF_LOGI("+");
  uninit();
  VSDOF_LOGI("-");
}

bool ImgParamTemplateProvider::prepareFEFM() {
  TRACE_FUNC_ENTER();
  bool ret = true;

  // prepare FM tuning info
  for (unsigned int iStage = 1; iStage <= 2; ++iStage) {
    NSImgStream::FMInfo fmInfo_LR = {0};
    setupFMTuningInfo(fmInfo_LR, iStage, true);
    mFMTuningBufferMap_LtoR.emplace(std::make_pair(iStage, fmInfo_LR));

    NSImgStream::FMInfo fmInfo_RL = {0};
    setupFMTuningInfo(fmInfo_RL, iStage, false);
    mFMTuningBufferMap_RtoL.emplace(std::make_pair(iStage, fmInfo_RL));
  }
  // prepare FE tuning info
  for (unsigned int iStage = 1; iStage <= 2; ++iStage) {
    SensorMap sMap;
    NSImgStream::FEInfo feInfo_Main1 = {0};
    NSImgStream::FEInfo feInfo_Main2 = {0};
    setupFETuningInfo(feInfo_Main1, iStage, m_pipe_usage.getMainSensorID());
    setupFETuningInfo(feInfo_Main2, iStage, m_pipe_usage.getSubSensorID());
    //
    sMap.emplace(m_pipe_usage.getMainSensorID(), feInfo_Main1);
    sMap.emplace(m_pipe_usage.getSubSensorID(), feInfo_Main2);
    //
    mFETuningInfoMap.emplace(iStage, sMap);
  }

  ret = prepareFEFM_Normal(mFEFM_Normal);
  if (!ret) {
    VSDOF_LOGE("prepareFEFM failed!!!");
  }
  TRACE_FUNC_EXIT();
  return ret;
}

bool ImgParamTemplateProvider::prepareWPE() {
  TRACE_FUNC_ENTER();
  bool bRet = prepareWPE_Normal(mWPE_Normal);
  if (!bRet) {
    VSDOF_LOGE("prepareWPE failed!!!");
  }
  TRACE_FUNC_EXIT();
  return bRet;
}

bool ImgParamTemplateProvider::prepareME() {
  TRACE_FUNC_ENTER();
  bool ret = prepareME_Normal(mME_Normal);
  if (!ret) {
    VSDOF_LOGE("prepareME failed!!!");
  }
  TRACE_FUNC_EXIT();
  return ret;
}

bool ImgParamTemplateProvider::prepareFEFM_Normal(ImgParams& rParam) {
  TRACE_FUNC_ENTER();
  bool ret = true;
  uint32_t frameID = 0;
  // package's expected frame rate
  // force level-up to avoid performance issue
  rParam.mFps = 0;

  ret = prepareFEFM_Stage1_Main1(frameID++, rParam) &&
        prepareFEFM_Stage1_Main2(frameID++, rParam) &&
        prepareFEFM_Stage2_Main1(frameID++, rParam) &&
        prepareFEFM_Stage2_Main2(frameID++, rParam) &&
        prepareFEFM_FM(frameID++, rParam) &&
        prepareFEFM_FM(frameID++, rParam) &&
        prepareFEFM_FM(frameID++, rParam) &&
        prepareFEFM_FM(frameID++, rParam);
  TRACE_FUNC_EXIT();
  return ret;
}

bool ImgParamTemplateProvider::prepareWPE_Normal(ImgParams& rParam) {
  TRACE_FUNC_ENTER();
  uint32_t frameID = 0;
  bool ret = true;
  // package's expected frame rate
  rParam.mFps = m_pipe_usage.getReqFPS();

  ret = prepareWPE_Stage1_Main2(frameID++, rParam) &&
        prepareWPE_Stage1_Main1(frameID++, rParam);
  TRACE_FUNC_EXIT();
  return ret;
}

bool ImgParamTemplateProvider::prepareME_Normal(ImgParams& rParam) {
  TRACE_FUNC_ENTER();
  uint32_t frameID = 0;
  bool ret = true;
  // package's expected frame rate
  rParam.mFps = m_pipe_usage.getReqFPS();

  ret = prepareME_Stage1(frameID++, rParam) &&
        prepareME_Stage2(frameID++, rParam);
  TRACE_FUNC_EXIT();
  return ret;
}

bool ImgParamTemplateProvider::prepareFEFM_Stage1_Main1(uint32_t frameID,
                                                         ImgParams& rParam) {
  TRACE_FUNC_ENTER();
  uint32_t sensorID = m_pipe_usage.getMainSensorID();
  Generator gen =
      Generator(frameID, sensorID, NSImgStream::IMG_SCENARIO_FE);
  // WPEI: Main1 FE
  gen.addInput(NSImgStream::IMG_PORT_WPE_WPEI);
  // VECI: Main1 WarpMap
  gen.addInput(NSImgStream::IMG_PORT_WPE_VECI);
  // METAI: Tuning
  gen.addInput(NSImgStream::IMG_PORT_METAI);
  // TYUV2O: FE1C_Input
  gen.addOutput(NSImgStream::IMG_PORT_TYUV2O);
  // TYUV5O: FE1BO
  gen.addOutput(NSImgStream::IMG_PORT_TYUV5O);
  //
  gen.addExtraParam(NSImgStream::IMG_EXTRA_PARAM_ID_FE_INFO);
  gen.addExtraParam(NSImgStream::IMG_EXTRA_PARAM_ID_WPE_INFO);
  TRACE_FUNC_EXIT();
  return gen.generate(rParam);
}

bool ImgParamTemplateProvider::prepareFEFM_Stage1_Main2(uint32_t frameID,
                                                         ImgParams& rParam) {
  TRACE_FUNC_ENTER();
  uint32_t sensorID = m_pipe_usage.getSubSensorID();
  Generator gen =
      Generator(frameID, sensorID, NSImgStream::IMG_SCENARIO_FE);
  // WPEI: Main2 FE
  gen.addInput(NSImgStream::IMG_PORT_WPE_WPEI);
  // VECI: Main2 WarpMap
  gen.addInput(NSImgStream::IMG_PORT_WPE_VECI);
  // METAI: Tuning
  gen.addInput(NSImgStream::IMG_PORT_METAI);
  // TYUV2O: FE2C_Input
  gen.addOutput(NSImgStream::IMG_PORT_TYUV2O);
  // TYUV5O: FE2BO
  gen.addOutput(NSImgStream::IMG_PORT_TYUV5O);
  //
  gen.addExtraParam(NSImgStream::IMG_EXTRA_PARAM_ID_FE_INFO);
  gen.addExtraParam(NSImgStream::IMG_EXTRA_PARAM_ID_WPE_INFO);
  TRACE_FUNC_EXIT();
  return gen.generate(rParam);
}

bool ImgParamTemplateProvider::prepareFEFM_Stage2_Main1(uint32_t frameID,
                                                         ImgParams& rParam) {
  TRACE_FUNC_ENTER();
  uint32_t sensorID = m_pipe_usage.getMainSensorID();
  Generator gen =
      Generator(frameID, sensorID, NSImgStream::IMG_SCENARIO_FE);
  // TIMGI: FE1C_Input
  gen.addInput(NSImgStream::IMG_PORT_TIMGI);
  // METAI: Tuning
  gen.addInput(NSImgStream::IMG_PORT_METAI);
  // TYUV5O: FE1CO
  gen.addOutput(NSImgStream::IMG_PORT_TYUV5O);
  //
  gen.addExtraParam(NSImgStream::IMG_EXTRA_PARAM_ID_FE_INFO);
  TRACE_FUNC_EXIT();
  return gen.generate(rParam);
}

bool ImgParamTemplateProvider::prepareFEFM_Stage2_Main2(uint32_t frameID,
                                                         ImgParams& rParam) {
  TRACE_FUNC_ENTER();
  uint32_t sensorID = m_pipe_usage.getSubSensorID();
  Generator gen =
      Generator(frameID, sensorID, NSImgStream::IMG_SCENARIO_FE);
  // TIMGI: FE2C_Input
  gen.addInput(NSImgStream::IMG_PORT_TIMGI);
  // METAI: Tuning
  gen.addInput(NSImgStream::IMG_PORT_METAI);
  // TYUV5O: FE2CO
  gen.addOutput(NSImgStream::IMG_PORT_TYUV5O);
  //
  gen.addExtraParam(NSImgStream::IMG_EXTRA_PARAM_ID_FE_INFO);
  TRACE_FUNC_EXIT();
  return gen.generate(rParam);
}

bool ImgParamTemplateProvider::prepareFEFM_FM(uint32_t frameID,
                                               ImgParams& rParam) {
  TRACE_FUNC_ENTER();
  uint32_t sensorID = m_pipe_usage.getMainSensorID();
  Generator gen =
      Generator(frameID, sensorID, NSImgStream::IMG_SCENARIO_FM);
  gen.addInput(NSImgStream::IMG_PORT_RFEOI);
  gen.addInput(NSImgStream::IMG_PORT_LFEOI);
  gen.addInput(NSImgStream::IMG_PORT_METAI);
  gen.addOutput(NSImgStream::IMG_PORT_FMO);
  gen.addExtraParam(NSImgStream::IMG_EXTRA_PARAM_ID_FM_INFO);
  TRACE_FUNC_EXIT();
  return gen.generate(rParam);
}

bool ImgParamTemplateProvider::prepareWPE_Stage1_Main2(uint32_t frameID,
                                                        ImgParams& rParam) {
  TRACE_FUNC_ENTER();
  uint32_t sensorID = m_pipe_usage.getSubSensorID();
  Generator gen =
      Generator(frameID, sensorID, NSImgStream::IMG_SCENARIO_NORMAL);
  // WPEI: Main2 Depth
  gen.addInput(NSImgStream::IMG_PORT_WPE_WPEI);
  // VECI: Main2 WarpMap
  gen.addInput(NSImgStream::IMG_PORT_WPE_VECI);
  // METAI: Tuning
  gen.addInput(NSImgStream::IMG_PORT_METAI);
  // WPEO: SV_Y
  gen.addOutput(NSImgStream::IMG_PORT_WPE_WPEO);
  // MSKO: MASK_S
  gen.addOutput(NSImgStream::IMG_PORT_WPE_MSKO);
  //
  gen.addExtraParam(NSImgStream::IMG_EXTRA_PARAM_ID_WPE_INFO);
  TRACE_FUNC_EXIT();
  return gen.generate(rParam);
}

bool ImgParamTemplateProvider::prepareWPE_Stage1_Main1(uint32_t frameID,
                                                        ImgParams& rParam) {
  TRACE_FUNC_ENTER();
  uint32_t sensorID = m_pipe_usage.getMainSensorID();
  Generator gen =
      Generator(frameID, sensorID, NSImgStream::IMG_SCENARIO_NORMAL);
  // WPEI: Main2 Depth
  gen.addInput(NSImgStream::IMG_PORT_WPE_WPEI);
  // VECI: Main2 WarpMap
  gen.addInput(NSImgStream::IMG_PORT_WPE_VECI);
  // METAI: Tuning
  gen.addInput(NSImgStream::IMG_PORT_METAI);
  // WPEO: SV_Y
  gen.addOutput(NSImgStream::IMG_PORT_WPE_WPEO);
  //
  gen.addExtraParam(NSImgStream::IMG_EXTRA_PARAM_ID_WPE_INFO);
  TRACE_FUNC_EXIT();
  return gen.generate(rParam);
}

bool ImgParamTemplateProvider::prepareME_Stage1(uint32_t frameID,
                                                ImgParams& param) {
  TRACE_FUNC_ENTER();
  const uint32_t sensorID = m_pipe_usage.getMainSensorID();
  Generator gen(frameID, sensorID, NSImgStream::IMG_SCENARIO_NORMAL);
  // WPEI: Pre-MV_Y
  gen.addInput(NSImgStream::IMG_PORT_WPE_WPEI);
  // VECI: MeMap
  gen.addInput(NSImgStream::IMG_PORT_WPE_VECI);
  // METAI: Tuning
  gen.addInput(NSImgStream::IMG_PORT_METAI);
  // WPEO: Warped Pre-MV_Y
  gen.addOutput(NSImgStream::IMG_PORT_WPE_WPEO);
  //
  gen.addExtraParam(NSImgStream::IMG_EXTRA_PARAM_ID_WPE_INFO);
  gen.addExtraParam(NSImgStream::IMG_EXTRA_PARAM_ID_MVFRAME_INFO);
  TRACE_FUNC_EXIT();
  return gen.generate(param);
}

bool ImgParamTemplateProvider::prepareME_Stage2(uint32_t frameID,
                                                ImgParams& param) {
  TRACE_FUNC_ENTER();
  const uint32_t sensorID = m_pipe_usage.getMainSensorID();
  Generator gen(frameID, sensorID, NSImgStream::IMG_SCENARIO_NORMAL);
  // WPEI: Pre-DLDepth
  gen.addInput(NSImgStream::IMG_PORT_WPE_WPEI);
  // VECI: MeMap
  gen.addInput(NSImgStream::IMG_PORT_WPE_VECI);
  // METAI: Tuning
  gen.addInput(NSImgStream::IMG_PORT_METAI);
  // WPEO: Warped Pre-DLDepth
  gen.addOutput(NSImgStream::IMG_PORT_WPE_WPEO);
  //
  gen.addExtraParam(NSImgStream::IMG_EXTRA_PARAM_ID_WPE_INFO);
  gen.addExtraParam(NSImgStream::IMG_EXTRA_PARAM_ID_MVFRAME_INFO);
  TRACE_FUNC_EXIT();
  return gen.generate(param);
}

bool ImgParamTemplateProvider::buildImgParam(NodeID_T nodeID,
                                              const RequestPtr& rReq,
                                              NSImgStream::ImgParams& rParm) {
  TRACE_FUNC_ENTER();
  bool ret = true;

  // Build ImgParam by Node
  switch (nodeID) {
    case eDPETHMAP_PIPE_NODEID_FEFM:
      ret = buildFEFM(nodeID, rReq, rParm);
      break;
    case eDPETHMAP_PIPE_NODEID_WPE:
      ret = buildWPE(nodeID, rReq, rParm);
      break;
    case eDPETHMAP_PIPE_NODEID_ME:
      ret = buildME(nodeID, rReq, rParm);
      break;
    default:
      ret = false;
      VSDOF_LOGE("Not support ImgParamBuilder for nodeID=%d", nodeID);
      break;
  }

  TRACE_FUNC_EXIT();
  return ret;
}

bool ImgParamTemplateProvider::buildFEFM(NodeID_T nodeID,
                                          const RequestPtr& rReq,
                                          ImgParams& rParam) {
  TRACE_FUNC_ENTER();
  bool ret = true;
  ret = buildFEFM_Normal(nodeID, rReq, rParam);
  TRACE_FUNC_EXIT();
  return ret;
}

bool ImgParamTemplateProvider::buildWPE(NodeID_T nodeID,
                                         const RequestPtr& rReq,
                                         ImgParams& rParam) {
  TRACE_FUNC_ENTER();
  bool ret = buildWPE_Normal(nodeID, rReq, rParam);
  TRACE_FUNC_EXIT();
  return ret;
}

bool ImgParamTemplateProvider::buildME(NodeID_T user,
                                       const RequestPtr& data,
                                       ImgParams& param) {
  TRACE_FUNC_ENTER();
  bool ret = buildME_Normal(user, data, param);
  TRACE_FUNC_EXIT();
  return ret;
}

bool ImgParamTemplateProvider::buildFEFM_Normal(
    NodeID_T nodeID,
    const RequestPtr& rReq,
    NSImgStream::ImgParams& rParam) {
  TRACE_FUNC_ENTER();
  // copy template
  rParam = mFEFM_Normal;
  rParam.mRequestNo = rReq->getRequestNo();
  rParam.mFrameNo = rReq->getFrameNo();
  uint32_t frameID = 0;
  Filler filler(nodeID, rParam, rReq);
  bool ret = true;
  ret &= buildFEFM_Stage1_Main1(nodeID, rReq, frameID++, filler) &&
         buildFEFM_Stage1_Main2(nodeID, rReq, frameID++, filler) &&
         buildFEFM_Stage2_Main1(nodeID, rReq, frameID++, filler) &&
         buildFEFM_Stage2_Main2(nodeID, rReq, frameID++, filler) &&
         buildFEFM_FMs(nodeID, rReq, frameID++, filler);
  if (!ret) {
    VSDOF_LOGE("buildFEFM_Normal Failed");
    return ret;
  }
  TRACE_FUNC_EXIT();
  return filler.validate();
}

bool ImgParamTemplateProvider::buildWPE_Normal(
    NodeID_T nodeID,
    const RequestPtr& rReq,
    NSImgStream::ImgParams& rParam) {
  TRACE_FUNC_ENTER();
  // copy template
  rParam = mWPE_Normal;
  rParam.mRequestNo = rReq->getRequestNo();
  rParam.mFrameNo = rReq->getFrameNo();
  uint32_t frameID = 0;
  Filler filler(nodeID, rParam, rReq);
  bool ret = true;
  //
  ret &= buildWPE_Stage1_Main2(nodeID, rReq, frameID++, filler) &&
         buildWPE_Stage1_Main1(nodeID, rReq, frameID++, filler);
  TRACE_FUNC_EXIT();
  return filler.validate();
}

bool ImgParamTemplateProvider::buildME_Normal(NodeID_T user,
                                              const RequestPtr& data,
                                              ImgParams& param) {
  TRACE_FUNC_ENTER();
  // copy template
  param = mME_Normal;
  param.mRequestNo = data->getRequestNo();
  param.mFrameNo = data->getFrameNo();
  uint32_t frameID = 0;
  Filler filler(user, param, data);
  bool ret = buildME_Stage1(user, data, frameID++, filler) &&
             buildME_Stage2(user, data, frameID++, filler);
  TRACE_FUNC_EXIT();
  return filler.validate();
}

bool ImgParamTemplateProvider::buildFEFM_Stage1_Main1(
    NodeID_T nodeID,
    const RequestPtr& rReq,
    uint32_t frameID,
    Filler& filler) {
  TRACE_FUNC_ENTER();
  const int iStage = 1;
  const uint32_t sensorID = rReq->getMasterID();
  const int32_t algoStage = NSIspTuning::EStage_TR_FE1_M;
  const auto& rP1Size = m_buffer_size_mgr->getP1();
  const auto& rFEFMSize = m_buffer_size_mgr->getFEFM();
  //
  const auto handler = rReq->getBufferHandler();
  mcam::IImageBuffer* pMain1FE = nullptr;
  mcam::IImageBuffer* pMain1WarpMap = nullptr;
  mcam::IImageBuffer* pFE1C_In = nullptr;
  mcam::IImageBuffer* pFE1BO = nullptr;
  // Input: Main1 FE
  MRect tgCrop;
  handler->requestBuffer(nodeID, BID_ROOT_IN_FE1, pMain1FE, tgCrop);
  filler.setInput(frameID, NSImgStream::IMG_PORT_WPE_WPEI, pMain1FE);
  // Input: Main1 WarpMap
  handler->requestBuffer(nodeID, BID_FEFM_WARPMAP_MAIN1, pMain1WarpMap);
  const MSize sizeMain1FE = rP1Size.mMAIN1_FE_SIZE;
  // Main1FE needs resize and crop
  // From 960*540 resize to 960*544
  // 960*544 crops 960*544 before TRAW
  const auto areaFE1BIn = rFEFMSize.mFEB_INPUT_SIZE_MAIN1;
  const auto areaFE1BIn_nonSlant = rFEFMSize.mFEB_INPUT_SIZE_MAIN1_NONSLANT;
  const MPoint startPoint = MPoint(areaFE1BIn_nonSlant.startPt.x,
                                   areaFE1BIn_nonSlant.startPt.y);
  const MSize cropSize = MSize(
                areaFE1BIn_nonSlant.size.w - areaFE1BIn_nonSlant.padding.w,
                areaFE1BIn_nonSlant.size.h - areaFE1BIn_nonSlant.padding.h);
  AlgoSWUtil::GetGridInfo info(pMain1WarpMap,
                               sizeMain1FE,
                               areaFE1BIn_nonSlant.size,
                               MRect(startPoint, cropSize),
                               areaFE1BIn.contentSize(),
                               StereoSettingProvider::getModuleRotation());
  if (!m_pipe_usage.needOdt()) {
    if (!AlgoSWUtil::getGrid(info)) {
      VSDOF_LOGE("failed to getGrid!");
      return false;
    }
  }
  filler.setInput(frameID, NSImgStream::IMG_PORT_WPE_VECI, pMain1WarpMap);
  // No crop value anymore, In(960x544), Out(480x272)
  MRect cropRect = MRect(0, 0);
  // Output: FE1C_IN
  handler->requestBuffer(nodeID, BID_FEFM_FE1C_INPUT, pFE1C_In);
  filler.setOutput(frameID, NSImgStream::IMG_PORT_TYUV2O, pFE1C_In, cropRect);
  // Output: FE1BO
  handler->requestBuffer(nodeID, BID_FEFM_OUT_FE1BO, pFE1BO);
  filler.setOutput(frameID, NSImgStream::IMG_PORT_TYUV5O, pFE1BO, cropRect);
  filler.setFEInfo(frameID, mFETuningInfoMap.at(iStage).at(sensorID));
  filler.setWPEInfo(frameID, areaFE1BIn.contentSize(),
                    NSImgStream::EWPE_HW_EIS,
                    NSImgStream::IMG_EXTRA_PARAM_ID_WPE_INFO);
  // Set register dump
  filler.setRegDump(frameID, rReq, algoStage, sensorID, true);
  // set tuning ino to filler
  if (!this->queryTuningInfo(nodeID, rReq, frameID, filler, sensorID,
                             algoStage)) {
    VSDOF_LOGE("[TR_FE1_M] query tuning info failed!");
    return false;
  }

  TRACE_FUNC_EXIT();
  return true;
}

bool ImgParamTemplateProvider::buildFEFM_Stage1_Main2(
    NodeID_T nodeID,
    const RequestPtr& rReq,
    uint32_t frameID,
    Filler& filler) {
  TRACE_FUNC_ENTER();
  const int iStage = 1;
  const uint32_t sensorID = rReq->getSlaveID();
  const int32_t algoStage = NSIspTuning::EStage_TR_FE1_S;
  const auto& rP1Size = m_buffer_size_mgr->getP1();
  const auto& rFEFMSize = m_buffer_size_mgr->getFEFM();
  //
  const auto handler = rReq->getBufferHandler();
  mcam::IImageBuffer* pMain2FE = nullptr;
  mcam::IImageBuffer* pMain2WarpMap = nullptr;
  mcam::IImageBuffer* pFE2C_In = nullptr;
  mcam::IImageBuffer* pFE2BO = nullptr;
  // Input: Main2 FE
  MRect tgCrop;
  handler->requestBuffer(nodeID, BID_ROOT_IN_FE2, pMain2FE, tgCrop);
  filler.setInput(frameID, NSImgStream::IMG_PORT_WPE_WPEI, pMain2FE);
  // Input: Main2 WarpMap
  handler->requestBuffer(nodeID, BID_FEFM_WARPMAP_MAIN2, pMain2WarpMap);
  const auto sizeMain2FE = rP1Size.mMAIN2_FE_SIZE;
  // Main2FE needs reszie and crop
  // From 960*540 resize to 1152*656
  // Crop start point is (96, 56) and crop size is 960*544
  const auto areaFE2BIn = rFEFMSize.mFEB_INPUT_SIZE_MAIN2;
  const auto areaFE2BIn_nonSlant = rFEFMSize.mFEB_INPUT_SIZE_MAIN2_NONSLANT;
  const MPoint startPoint = MPoint(areaFE2BIn_nonSlant.startPt.x,
                                   areaFE2BIn_nonSlant.startPt.y);
  const MSize cropSize = MSize(
                  areaFE2BIn_nonSlant.size.w - areaFE2BIn_nonSlant.padding.w,
                  areaFE2BIn_nonSlant.size.h - areaFE2BIn_nonSlant.padding.h);
  AlgoSWUtil::GetGridInfo info(pMain2WarpMap,
                                sizeMain2FE,
                                areaFE2BIn_nonSlant.size,
                                MRect(startPoint, cropSize),
                                areaFE2BIn.contentSize(),
                                StereoSettingProvider::getModuleRotation());
  if (!m_pipe_usage.needOdt()) {
    if (!AlgoSWUtil::getGrid(info)) {
      VSDOF_LOGE("failed to getGrid!");
      return false;
    }
  }
  filler.setInput(frameID, NSImgStream::IMG_PORT_WPE_VECI, pMain2WarpMap);
  // No crop value anymore, In(960x544), Out(480x272)
  MRect cropRect = MRect(0, 0);
  // Output: FE2C_IN
  handler->requestBuffer(nodeID, BID_FEFM_FE2C_INPUT, pFE2C_In);
  filler.setOutput(frameID, NSImgStream::IMG_PORT_TYUV2O, pFE2C_In, cropRect);
  // Output: FE2BO
  handler->requestBuffer(nodeID, BID_FEFM_OUT_FE2BO, pFE2BO);
  filler.setOutput(frameID, NSImgStream::IMG_PORT_TYUV5O, pFE2BO, cropRect);
  filler.setFEInfo(frameID, mFETuningInfoMap.at(iStage).at(sensorID));
  filler.setWPEInfo(frameID, areaFE2BIn.contentSize(),
                    NSImgStream::EWPE_HW_TNR,
                    NSImgStream::IMG_EXTRA_PARAM_ID_WPE_INFO);
  // Set register dump
  filler.setRegDump(frameID, rReq, algoStage, sensorID, false);
  // set tuning ino to filler
  if (!this->queryTuningInfo(nodeID, rReq, frameID, filler, sensorID,
                             algoStage)) {
    VSDOF_LOGE("[TR_FE1_S] query tuning info failed!");
    return false;
  }

  TRACE_FUNC_EXIT();
  return true;
}

bool ImgParamTemplateProvider::buildFEFM_Stage2_Main1(
    NodeID_T nodeID,
    const RequestPtr& rReq,
    uint32_t frameID,
    Filler& filler) {
  TRACE_FUNC_ENTER();
  const int iStage = 2;
  const uint32_t sensorID = rReq->getMasterID();
  const int32_t algoStage = NSIspTuning::EStage_TR_FE2_M;
  //
  const auto handler = rReq->getBufferHandler();
  mcam::IImageBuffer* pFE1C_In = nullptr;
  mcam::IImageBuffer* pFE1CO = nullptr;
  // Input: FE1C_In
  // when ODT flow, create another buffer to break hw chain
  if (m_pipe_usage.needOdt()) {
    handler->requestBuffer(nodeID, BID_FEFM_FE1C_INPUT_ODT, pFE1C_In);
  } else {
    handler->getEnqueBuffer(nodeID, BID_FEFM_FE1C_INPUT, pFE1C_In);
  }
  MRect cropRect = MRect(pFE1C_In->getImgSize().w, pFE1C_In->getImgSize().h);
  filler.setInput(frameID, NSImgStream::IMG_PORT_TIMGI, pFE1C_In);
  // Output: FE1CO
  handler->requestBuffer(nodeID, BID_FEFM_OUT_FE1CO, pFE1CO);
  filler.setOutput(frameID, NSImgStream::IMG_PORT_TYUV5O, pFE1CO, cropRect);
  filler.setFEInfo(frameID, mFETuningInfoMap.at(iStage).at(sensorID));
  // Set register dump
  filler.setRegDump(frameID, rReq, algoStage, sensorID, true);
  // set tuning ino to filler
  if (!this->queryTuningInfo(nodeID, rReq, frameID, filler, sensorID,
                             algoStage)) {
    VSDOF_LOGE("[TR_FE2_M] query tuning info failed!");
    return false;
  }

  TRACE_FUNC_EXIT();
  return true;
}

bool ImgParamTemplateProvider::buildFEFM_Stage2_Main2(
    NodeID_T nodeID,
    const RequestPtr& rReq,
    uint32_t frameID,
    Filler& filler) {
  TRACE_FUNC_ENTER();
  const int iStage = 2;
  const uint32_t sensorID = rReq->getSlaveID();
  const int32_t algoStage = NSIspTuning::EStage_TR_FE2_S;
  //
  const auto handler = rReq->getBufferHandler();
  mcam::IImageBuffer* pFE2C_In = nullptr;
  mcam::IImageBuffer* pFE2CO = nullptr;
  // Input: FE2C_In
  // when ODT flow, create another buffer to break hw chain
  if (m_pipe_usage.needOdt()) {
    handler->requestBuffer(nodeID, BID_FEFM_FE2C_INPUT_ODT, pFE2C_In);
  } else {
    handler->getEnqueBuffer(nodeID, BID_FEFM_FE2C_INPUT, pFE2C_In);
  }
  MRect cropRect = MRect(pFE2C_In->getImgSize().w, pFE2C_In->getImgSize().h);
  filler.setInput(frameID, NSImgStream::IMG_PORT_TIMGI, pFE2C_In);
  // Output: FE2CO
  handler->requestBuffer(nodeID, BID_FEFM_OUT_FE2CO, pFE2CO);
  filler.setOutput(frameID, NSImgStream::IMG_PORT_TYUV5O, pFE2CO, cropRect);
  filler.setFEInfo(frameID, mFETuningInfoMap.at(iStage).at(sensorID));
  // Set register dump
  filler.setRegDump(frameID, rReq, algoStage, sensorID, true);
  // set tuning ino to filler
  if (!this->queryTuningInfo(nodeID, rReq, frameID, filler, sensorID,
                             algoStage)) {
    VSDOF_LOGE("[TR_FE2_S] query tuning info failed!");
    return false;
  }

  TRACE_FUNC_EXIT();
  return true;
}

bool ImgParamTemplateProvider::buildFEFM_FMs(NodeID_T nodeID,
                                              const RequestPtr& rReq,
                                              uint32_t __frameID,
                                              Filler& filler) {
  TRACE_FUNC_ENTER();
  const auto handler = rReq->getBufferHandler();
  mcam::IImageBuffer* pFMO = nullptr;
  mcam::IImageBuffer* pFEO[6] = { NULL };
  // when ODT flow, create another buffer to break hw chain
  if (m_pipe_usage.needOdt()) {
    handler->requestBuffer(nodeID, BID_FEFM_OUT_FE2BO_ODT, pFEO[2]);
    handler->requestBuffer(nodeID, BID_FEFM_OUT_FE1BO_ODT, pFEO[3]);
    handler->requestBuffer(nodeID, BID_FEFM_OUT_FE2CO_ODT, pFEO[4]);
    handler->requestBuffer(nodeID, BID_FEFM_OUT_FE1CO_ODT, pFEO[5]);
  } else {
    handler->getEnqueBuffer(nodeID, BID_FEFM_OUT_FE2BO, pFEO[2]);
    handler->getEnqueBuffer(nodeID, BID_FEFM_OUT_FE1BO, pFEO[3]);
    handler->getEnqueBuffer(nodeID, BID_FEFM_OUT_FE2CO, pFEO[4]);
    handler->getEnqueBuffer(nodeID, BID_FEFM_OUT_FE1CO, pFEO[5]);
  }

  //--> frame frameID: FM - L to R
  uint32_t frameID = __frameID;
  int iStage = 1;
  const uint32_t sensorID = rReq->getMasterID();
  int32_t algoStage = NSIspTuning::EStage_P2_FM1_LR;
  handler->requestBuffer(nodeID, BID_FEFM_OUT_FMBO_LR, pFMO);
  // Input:
  filler.setInput(frameID, NSImgStream::IMG_PORT_RFEOI,
                  pFEO[frameIdx_LSide[0]]);
  filler.setInput(frameID, NSImgStream::IMG_PORT_LFEOI,
                  pFEO[frameIdx_RSide[0]]);
  MRect cropRect = MRect(pFEO[frameIdx_LSide[0]]->getImgSize().w,
                         pFEO[frameIdx_LSide[0]]->getImgSize().h);
  // Output: FMBO_LR
  filler.setFMInfo(frameID, mFMTuningBufferMap_LtoR.at(iStage));
  filler.setOutput(frameID, NSImgStream::IMG_PORT_FMO, pFMO, cropRect);
  // Set register dump
  filler.setRegDump(frameID, rReq, algoStage, sensorID, true);
  // set tuning info to filler
  if (!this->queryTuningInfo(nodeID, rReq, frameID, filler, sensorID,
                             algoStage)) {
    VSDOF_LOGE("[P2_FM1_LR] query tuning info failed!");
    return false;
  }

  //--> frame frameID+1: FM - R to L
  frameID++;
  algoStage = NSIspTuning::EStage_P2_FM1_RL;
  handler->requestBuffer(nodeID, BID_FEFM_OUT_FMBO_RL, pFMO);
  // Input:
  filler.setInput(frameID, NSImgStream::IMG_PORT_RFEOI,
                  pFEO[frameIdx_RSide[0]]);
  filler.setInput(frameID, NSImgStream::IMG_PORT_LFEOI,
                  pFEO[frameIdx_LSide[0]]);
  cropRect = MRect(pFEO[frameIdx_RSide[0]]->getImgSize().w,
                   pFEO[frameIdx_RSide[0]]->getImgSize().h);
  // Output: FMBO_RL
  filler.setFMInfo(frameID, mFMTuningBufferMap_RtoL.at(iStage));
  filler.setOutput(frameID, NSImgStream::IMG_PORT_FMO, pFMO, cropRect);
  // Set register dump
  filler.setRegDump(frameID, rReq, algoStage, sensorID, true);
  // set tuning info to filler
  if (!this->queryTuningInfo(nodeID, rReq, frameID, filler, sensorID,
                             algoStage)) {
    VSDOF_LOGE("[P2_FM1_RL] query tuning info failed!");
    return false;
  }

  //--> frame frameID+2: FM - L to R
  frameID++;
  iStage = 2;
  algoStage = NSIspTuning::EStage_P2_FM2_LR;
  handler->requestBuffer(nodeID, BID_FEFM_OUT_FMCO_LR, pFMO);
  // Input:
  filler.setInput(frameID, NSImgStream::IMG_PORT_RFEOI,
                  pFEO[frameIdx_LSide[1]]);
  filler.setInput(frameID, NSImgStream::IMG_PORT_LFEOI,
                  pFEO[frameIdx_RSide[1]]);
  cropRect = MRect(pFEO[frameIdx_LSide[1]]->getImgSize().w,
                   pFEO[frameIdx_LSide[1]]->getImgSize().h);
  // Output: FMBO_LR
  filler.setFMInfo(frameID, mFMTuningBufferMap_LtoR.at(iStage));
  filler.setOutput(frameID, NSImgStream::IMG_PORT_FMO, pFMO, cropRect);
  // Set register dump
  filler.setRegDump(frameID, rReq, algoStage, sensorID, true);
  // set tuning info to filler
  if (!this->queryTuningInfo(nodeID, rReq, frameID, filler, sensorID,
                             algoStage)) {
    VSDOF_LOGE("[P2_FM2_LR] query tuning info failed!");
    return false;
  }

  //--> frame frameID+3: FM - R to L
  frameID++;
  iStage = 2;
  algoStage = NSIspTuning::EStage_P2_FM2_RL;
  handler->requestBuffer(nodeID, BID_FEFM_OUT_FMCO_RL, pFMO);
  // Input:
  filler.setInput(frameID, NSImgStream::IMG_PORT_RFEOI,
                  pFEO[frameIdx_RSide[1]]);
  filler.setInput(frameID, NSImgStream::IMG_PORT_LFEOI,
                  pFEO[frameIdx_LSide[1]]);
  cropRect = MRect(pFEO[frameIdx_RSide[1]]->getImgSize().w,
                   pFEO[frameIdx_RSide[1]]->getImgSize().h);
  // Output: FMBO_LR
  filler.setFMInfo(frameID, mFMTuningBufferMap_RtoL.at(iStage));
  filler.setOutput(frameID, NSImgStream::IMG_PORT_FMO, pFMO, cropRect);
  // Set register dump
  filler.setRegDump(frameID, rReq, algoStage, sensorID, true);
  // set tuning info to filler
  if (!this->queryTuningInfo(nodeID, rReq, frameID, filler, sensorID,
                             algoStage)) {
    VSDOF_LOGE("[P2_FM2_RL] query tuning info failed!");
    return false;
  }

  TRACE_FUNC_EXIT();
  return true;
}

bool ImgParamTemplateProvider::buildWPE_Stage1_Main2(
    NodeID_T nodeID,
    const RequestPtr& rReq,
    uint32_t frameID,
    Filler& filler) {
  TRACE_FUNC_ENTER();
  const uint32_t sensorID = rReq->getSlaveID();
  const int32_t algoStage = NSIspTuning::EStage_WPE_DPEI_S;
  //
  const auto handler = rReq->getBufferHandler();
  mcam::IImageBuffer* pMain2Depth = nullptr;
  mcam::IImageBuffer* pMain2WarpMap = nullptr;
  mcam::IImageBuffer* pSV_Y = nullptr;
  mcam::IImageBuffer* pMASK_S = nullptr;
  // Input: Main2 Depth
  MRect tgCrop;
  handler->requestBuffer(nodeID, BID_ROOT_IN_DEPTH2, pMain2Depth, tgCrop);
  MRect cropRect =
      MRect(pMain2Depth->getImgSize().w, pMain2Depth->getImgSize().h);
  filler.setInput(frameID, NSImgStream::IMG_PORT_WPE_WPEI, pMain2Depth);
  // Input: Main2 WarpMap
  handler->getEnqueBuffer(nodeID, BID_N3D_OUT_WARPMAP_MAIN2, pMain2WarpMap);
  filler.setInput(frameID, NSImgStream::IMG_PORT_WPE_VECI, pMain2WarpMap);
  // Output: SV_Y
  handler->requestBuffer(nodeID, BID_WPE_OUT_SV_Y, pSV_Y);
  filler.setOutput(frameID, NSImgStream::IMG_PORT_WPE_WPEO, pSV_Y, cropRect);
  // Output: MASK_S
  handler->requestBuffer(nodeID, BID_WPE_OUT_MASK_S, pMASK_S);
  filler.setOutput(frameID, NSImgStream::IMG_PORT_WPE_MSKO, pMASK_S, cropRect);
  filler.setWPEInfo(frameID, pSV_Y->getImgSize(),
                    NSImgStream::EWPE_HW_EIS,
                    NSImgStream::IMG_EXTRA_PARAM_ID_WPE_INFO);
  // Set register dump
  filler.setRegDump(frameID, rReq, algoStage, sensorID, false);
  // set tuning ino to filler
  if (!this->queryTuningInfo(nodeID, rReq, frameID, filler, sensorID,
                             algoStage)) {
    VSDOF_LOGE("[WPE_DPEI_S] query tuning info failed!");
    return false;
  }

  TRACE_FUNC_EXIT();
  return true;
}

bool ImgParamTemplateProvider::buildWPE_Stage1_Main1(
    NodeID_T nodeID,
    const RequestPtr& rReq,
    uint32_t frameID,
    Filler& filler) {
  TRACE_FUNC_ENTER();
  const uint32_t sensorID = rReq->getMasterID();
  const int32_t algoStage = NSIspTuning::EStage_WPE_DPEI_M;
  //
  const auto handler = rReq->getBufferHandler();
  mcam::IImageBuffer* pMain1Depth = nullptr;
  mcam::IImageBuffer* pMain1WarpMap = nullptr;
  mcam::IImageBuffer* pMV_Y = nullptr;
  // Input: Main1 Depth
  MRect tgCrop;
  handler->requestBuffer(nodeID, BID_ROOT_IN_DEPTH1, pMain1Depth, tgCrop);
  MRect cropRect =
      MRect(pMain1Depth->getImgSize().w, pMain1Depth->getImgSize().h);
  filler.setInput(frameID, NSImgStream::IMG_PORT_WPE_WPEI, pMain1Depth);
  // Input: Main1 WarpMap
  handler->requestBuffer(nodeID, BID_N3D_OUT_WARPMAP_MAIN1_STATIC,
                         pMain1WarpMap);
  filler.setInput(frameID, NSImgStream::IMG_PORT_WPE_VECI, pMain1WarpMap);
  // Output: MV_Y
  handler->requestBuffer(nodeID, BID_WPE_OUT_MV_Y, pMV_Y);
  filler.setOutput(frameID, NSImgStream::IMG_PORT_WPE_WPEO, pMV_Y, cropRect);
  filler.setWPEInfo(frameID, pMV_Y->getImgSize(),
                    NSImgStream::EWPE_HW_EIS,
                    NSImgStream::IMG_EXTRA_PARAM_ID_WPE_INFO);
  // Set register dump
  filler.setRegDump(frameID, rReq, algoStage, sensorID, true);
  // set tuning ino to filler
  if (!this->queryTuningInfo(nodeID, rReq, frameID, filler, sensorID,
                             algoStage)) {
    VSDOF_LOGE("[WPE_DPEI_M] query tuning info failed!");
    return false;
  }

  TRACE_FUNC_EXIT();
  return true;
}

bool ImgParamTemplateProvider::buildME_Stage1(NodeID_T user,
                                              const RequestPtr& data,
                                              uint32_t frameID,
                                              Filler& filler) {
  TRACE_FUNC_ENTER();
  const uint32_t sensorID = data->getMasterID();
  const int32_t algoStage = NSIspTuning::EStage_WPE_ME_DPEI_M_PRE;
  //
  const auto handler = data->getBufferHandler();
  mcam::IImageBuffer* pPreMV_Y = nullptr;
  mcam::IImageBuffer* pRotMeMap = nullptr;
  mcam::IImageBuffer* pWarpPreMV_Y = nullptr;
  // Input: Pre-MV_Y
  uint32_t loopInReqNo = 0;
  if (m_pipe_usage.needOdt() ||
      !handler->isLoopBufferReady(BID_WPE_OUT_MV_Y)) {
    handler->requestBuffer(user, BID_WPE_OUT_MV_Y_PRE, pPreMV_Y);
  } else {
    handler->acquireLoopBuffer(user, BID_WPE_OUT_MV_Y, loopInReqNo,
                               pPreMV_Y, false);
  }
  const MRect cropRect(pPreMV_Y->getImgSize().w, pPreMV_Y->getImgSize().h);
  filler.setInput(frameID, NSImgStream::IMG_PORT_WPE_WPEI, pPreMV_Y);
  // Input: Rot MeMap
  handler->getEnqueBuffer(user, BID_ME_ROT_WARPMAP_MV_Y, pRotMeMap);
  filler.setInput(frameID, NSImgStream::IMG_PORT_WPE_VECI, pRotMeMap);
  // Output: Warped Pre-MV_Y
  handler->requestBuffer(user, BID_ME_OUT_MV_Y_PRE, pWarpPreMV_Y);
  filler.setOutput(frameID, NSImgStream::IMG_PORT_WPE_WPEO,
                   pWarpPreMV_Y, cropRect);
  filler.setWPEInfo(frameID, pWarpPreMV_Y->getImgSize(),
                    NSImgStream::EWPE_HW_LITE,
                    NSImgStream::IMG_EXTRA_PARAM_ID_WPE_INFO,
                    true);
  filler.setMVFrameInfo(frameID, m_pipe_usage.getMEL0Size(),
                        NSImgStream::IMG_EXTRA_PARAM_ID_MVFRAME_INFO);
  // Set register dump
  filler.setRegDump(frameID, data, algoStage, sensorID, true);
  // set tuning ino to filler
  if (!this->queryTuningInfo(user, data, frameID, filler, sensorID,
                             algoStage)) {
    VSDOF_LOGE("[WPE_DPEI_M] query tuning info failed!");
    return false;
  }
  TRACE_FUNC_EXIT();
  return true;
}

bool ImgParamTemplateProvider::buildME_Stage2(NodeID_T user,
                                              const RequestPtr& data,
                                              uint32_t frameID,
                                              Filler& filler) {
  TRACE_FUNC_ENTER();
  const uint32_t sensorID = data->getMasterID();
  const int32_t algoStage = NSIspTuning::EStage_WPE_ME_AI_DEPTH_PRE;
  //
  const auto handler = data->getBufferHandler();
  mcam::IImageBuffer* pPreDepth = nullptr;
  mcam::IImageBuffer* pRotMeMap = nullptr;
  mcam::IImageBuffer* pWarpPreDepth = nullptr;
  // Input: Pre-Depth
  uint32_t loopInReqNo = 0;
  if (m_pipe_usage.needOdt() ||
      !handler->isLoopBufferReady(BID_DLDEPTH_INTERNAL_DEPTHMAP)) {
    handler->requestBuffer(user, BID_DLDEPTH_INTERNAL_DEPTHMAP_PRE, pPreDepth);
  } else {
    handler->acquireLoopBuffer(user, BID_DLDEPTH_INTERNAL_DEPTHMAP,
                               loopInReqNo, pPreDepth);
  }
  const MRect cropRect(pPreDepth->getImgSize().w, pPreDepth->getImgSize().h);
  filler.setInput(frameID, NSImgStream::IMG_PORT_WPE_WPEI, pPreDepth);
  // Input: Rot MeMap
  handler->getEnqueBuffer(user, BID_ME_ROT_WARPMAP_DLDEPTH_DEPTHMAP, pRotMeMap);
  filler.setInput(frameID, NSImgStream::IMG_PORT_WPE_VECI, pRotMeMap);
  // Output: Warped Pre-Depth
  handler->requestBuffer(user, BID_ME_OUT_DLDEPTH_DEPTHMAP_PRE, pWarpPreDepth);
  filler.setOutput(frameID, NSImgStream::IMG_PORT_WPE_WPEO,
                   pWarpPreDepth, cropRect);
  filler.setWPEInfo(frameID, pWarpPreDepth->getImgSize(),
                    NSImgStream::EWPE_HW_LITE,
                    NSImgStream::IMG_EXTRA_PARAM_ID_WPE_INFO,
                    true);
  filler.setMVFrameInfo(frameID, m_pipe_usage.getMEL0Size(),
                        NSImgStream::IMG_EXTRA_PARAM_ID_MVFRAME_INFO);
  // Set register dump
  filler.setRegDump(frameID, data, algoStage, sensorID, true);
  // set tuning ino to filler
  if (!this->queryTuningInfo(user, data, frameID, filler, sensorID,
                             algoStage)) {
    VSDOF_LOGE("[WPE_DPEI_M] query tuning info failed!");
    return false;
  }
  TRACE_FUNC_EXIT();
  return true;
}

void ImgParamTemplateProvider::setupFETuningInfo(NSImgStream::FEInfo& feInfo,
                                                 const uint32_t iStageNum,
                                                 const uint32_t iSensorNum) {
  TRACE_FUNC_ENTER();
  auto map2StereoHALSensor = [&]() {
    StereoHAL::ENUM_STEREO_SENSOR sensor = StereoHAL::eSTEREO_SENSOR_UNKNOWN;
    if (iSensorNum == m_pipe_usage.getMainSensorID()) {
      sensor = StereoHAL::eSTEREO_SENSOR_MAIN1;
    } else if (iSensorNum == m_pipe_usage.getSubSensorID()) {
      sensor = StereoHAL::eSTEREO_SENSOR_MAIN2;
    }
    return sensor;
  };

  const auto iBlockSize = StereoSettingProvider::fefmBlockSize(iStageNum);
  StereoHAL::StereoTuningProvider::getFETuningInfo(
      feInfo, iBlockSize, map2StereoHALSensor());
  VSDOF_LOGI(
      "iStage=%u, iBlockSize=%u, iSensor=%u\n"
      "FEInfo.mFEDSCR_SBIT=%u\n"
      "FEInfo.mFETH_C=%u\n"
      "FEInfo.mFETH_G=%u\n"
      "FEInfo.mFEFLT_EN=%u\n"
      "FEInfo.mFEPARAM;=%u\n"
      "FEInfo.mFEMODE=%u\n"
      "FEInfo.mFEYIDX=%u\n"
      "FEInfo.mFEXIDX=%u\n"
      "FEInfo.mFESTART_X=%u\n"
      "FEInfo.mFESTART_Y=%u\n"
      "FEInfo.mFEIN_HT=%u\n"
      "FEInfo.mFEIN_WD=%u ",
      iStageNum, iBlockSize, iSensorNum,
      feInfo.mFEDSCR_SBIT, feInfo.mFETH_C,
      feInfo.mFETH_G, feInfo.mFEFLT_EN, feInfo.mFEPARAM, feInfo.mFEMODE,
      feInfo.mFEYIDX, feInfo.mFEXIDX, feInfo.mFESTART_X, feInfo.mFESTART_Y,
      feInfo.mFEIN_HT, feInfo.mFEIN_WD);
  TRACE_FUNC_EXIT();
}

void ImgParamTemplateProvider::setupFMTuningInfo(NSImgStream::FMInfo& fmInfo,
                                                 const uint32_t iStageNum,
                                                 const bool isLtoR) {
  TRACE_FUNC_ENTER();
  const auto rFEFMSize = m_buffer_size_mgr->getFEFM();
  const auto areaFE1BIn = rFEFMSize.mFEB_INPUT_SIZE_MAIN1;
  // FE buffer size (stage 1 and stage 2 always use content size)
  const auto szFEBufSize = areaFE1BIn.contentSize() / iStageNum;
  // direction
  const auto eDir = (isLtoR) ? StereoHAL::E_FM_L_TO_R : StereoHAL::E_FM_R_TO_L;
  // query tuning parameter
  StereoHAL::StereoTuningProvider::getFMTuningInfo(eDir, fmInfo);
  const auto iBlockSize = StereoSettingProvider::fefmBlockSize(iStageNum);
  if (!iBlockSize) {
    VSDOF_LOGE("iBlockSize equals zero");
    return;
  }

  // set width/height
  fmInfo.mFMWIDTH = szFEBufSize.w / iBlockSize;
  fmInfo.mFMHEIGHT = szFEBufSize.h / iBlockSize;

  VSDOF_LOGI(
    "iStage=%u, iBlockSize=%u, isLtoR=%d\n"
    "FMInfo.mFMHEIGHT=%u\n"
    "FMInfo.mFMWIDTH=%u\n"
    "FMInfo.mFMSR_TYPE=%u\n"
    "FMInfo.mFMOFFSET_X=%u\n"
    "FMInfo.mFMOFFSET_Y;=%u\n"
    "FMInfo.mFMRES_TH=%u\n"
    "FMInfo.mFMSAD_TH=%u\n"
    "FMInfo.mFMMIN_RATIO=%u\n",
    iStageNum, iBlockSize, isLtoR,
    fmInfo.mFMHEIGHT, fmInfo.mFMWIDTH,
    fmInfo.mFMSR_TYPE, fmInfo.mFMOFFSET_X, fmInfo.mFMOFFSET_Y,
    fmInfo.mFMRES_TH, fmInfo.mFMSAD_TH, fmInfo.mFMMIN_RATIO);
  TRACE_FUNC_EXIT();
}

}  // namespace NSDepthMap
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam
