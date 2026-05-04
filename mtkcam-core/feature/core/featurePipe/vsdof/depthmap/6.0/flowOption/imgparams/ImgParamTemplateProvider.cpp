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

#include "VectWMTrans_def.h"
#define LOG_TAG "DepthMapPipe/ImgParamTemplateProvider"

#include "6.0/flowOption/imgparams/ImgParamTemplateProvider.h"

#include <memory>
#include <utility>

#include "imgsys/mtk_img_metabuf.h"
#include "./camera_custom_stereo.h"
#include "./hardware/dpe_drv.h"

#include "mtkcam-interfaces/def/common.h"
#include "mtkcam-interfaces/feature/stereo/hal/stereo_setting_provider.h"
#include "mtkcam-interfaces/utils/TuningUtils/FileDumpNamingRule.h"
#include "mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h"

#include "6.0/utils/Log.h"
#include "6.0/DepthMapPipeUtils.h"
#include "6.0/bufferSizeMgr/NodeBufferSizeMgr.h"
#include "6.0/imageSizeMgr/NodeImageSizeMgr.h"
#include "6.0/sensorData/SensorDataMgr.h"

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

#define CONFIG_CTRLMETA(_CtrlMetaBuf, MetaCtrl, enable)                     \
  imgsys_control_meta* ctrl =                                               \
      reinterpret_cast<imgsys_control_meta*>(_CtrlMetaBuf->getBufVA(0));    \
  ::memset(&ctrl->top, 0, sizeof(ctrl->top));                               \
  ctrl->top.MetaCtrl = enable;                                              \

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
  auto useDPE = [&](const NodeID_T& nodeID) {
    bool bRet = false;
    if (nodeID == eDPETHMAP_PIPE_NODEID_DVS ||
        nodeID == eDPETHMAP_PIPE_NODEID_DVP ||
        nodeID == eDPETHMAP_PIPE_NODEID_GF) {
      bRet = true;
    }
    return bRet;
  };
  // 2.3 PQInfo
  if (!useDPE(mHintPtr->mNodeID)) {
    this->setPQInfo();
  }
  // 3. Statistics (NULL)
  {}
  // [tmp.] Fill SWGF reg in DVGF
  if (mHintPtr->mNodeID == eDPETHMAP_PIPE_NODEID_GF &&
      !mParent.m_pipe_usage.needOdt()) {
    auto reg = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
                              pTunBuf->getBufVA(0));
    auto& dvgf = reg->prot.dvgf_e1;
    uint32_t* pDst = reinterpret_cast<uint32_t*>(&(dvgf.DVGF_DVGF_CORE_00));
    uint32_t* pSrc = &mHintPtr->mRequest->m_hwgf_reg[0];
    ::memcpy(pDst, pSrc,
             mHintPtr->mRequest->m_hwgf_reg.size() * sizeof(uint32_t));
  }
  // use sensorID to get the fetching ISPHal instance
  auto ISPHalPtr = mParent.mISPHalMap[mHintPtr->mSensorID]->mISPHal;
  // query tuning data (fill in tuning buffer)
  ISPHalPtr->getImgSysMetaTuning(mInMetaSet, mInMetaSet, mControl, mInStt,
                                 mOutTun, &mOutMetaSet);
  if (!useDPE(mHintPtr->mNodeID)) {
    // Input: METAI
    mHintPtr->mImgFiller.setInput(mHintPtr->mFrameID,
                                  NSImgStream::IMG_PORT_METAI, pTunBuf);
  }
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
            std::make_pair(
              this->toIspHalImageBuffer(portInfo.mBuffer.get()), 0);
        break;
      }
    }
  };
  // fill WPEInfo
  auto SetWPEInfo = [&](NSImgStream::IMG_PORT port) {
    for (PortInfo& portInfo : frameParam.mvIn) {
      if (portInfo.mPortIdx == port) {
        mtk::isphal::WPEInfo info = {
            .buf_id = mtk::isphal::kWPE_LITE,
            .is_motion = false};
        mOutTun.wpe_info.emplace_back(info);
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
  SetOutImgDes(NSImgStream::IMG_PORT_TYUV3O);
  SetOutImgDes(NSImgStream::IMG_PORT_TYUV5O);
  SetOutImgDes(NSImgStream::IMG_PORT_WPE_WPEO);
  SetOutImgDes(NSImgStream::IMG_PORT_WPE_TNR_WPEO);
  SetOutImgDes(NSImgStream::IMG_PORT_FMO);
  // WDMAO and WROTO
  SetPQInfo(NSImgStream::IMG_PORT_WROTO, WROTO_SID);
  SetPQInfo(NSImgStream::IMG_PORT_WDMAO, WDMAO_SID);
  //
  SetWPEInfo(NSImgStream::IMG_PORT_WPE_VECI);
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
        const std::shared_ptr<NodeBufferSizeMgr>& bufferSizeMgr,
        const std::shared_ptr<NodeImageSizeMgr>& imgSizeMgr,
        const std::shared_ptr<SensorDataMgr>& dataMgr)
    : m_pipe_usage(usage),
      m_buffer_size_mgr(bufferSizeMgr),
      m_img_size_mgr(imgSizeMgr),
      m_sensor_data_mgr(dataMgr) {
  CAM_ULOGM_TAGLIFE("ImgParamTemplateProvider::ctor");
  // Record the frame index of the L/R-Side which is defined by ALGO.
  // L-Side could be main1 or main2 which can be identified by the sensors'
  // locations. Frame 0,3,5 is main1, 1,2,6 is main2.

  const auto activeGroups = usage.getActiveGroups();
  for (const auto& group : activeGroups) {
    std::vector<unsigned> frameIdxLSide(2);
    std::vector<unsigned> frameIdxRSide(2);
    if (STEREO_SENSOR_REAR_MAIN_TOP ==
        StereoSettingProvider::getSensorRelativePosition(group)) {
      frameIdxLSide[0] = 3;  // frame index of Left Side(Main1)
      frameIdxLSide[1] = 5;
      frameIdxRSide[0] = 2;  // frame index of Right Side(Main2)
      frameIdxRSide[1] = 4;
    } else {
      // Main1: R, Main2: L
      frameIdxLSide[0] = 2;
      frameIdxLSide[1] = 4;
      frameIdxRSide[0] = 3;
      frameIdxRSide[1] = 5;
    }
    mFrameIdxMap.emplace(group, std::make_tuple(frameIdxLSide, frameIdxRSide));
  }

  init();

  VSDOF_LOGI("ctor, this(%p)", this);
}

void ImgParamTemplateProvider::init() {
  CAM_ULOGM_TAGLIFE("ImgParamTemplateProvider::init");
  VSDOF_LOGI("+");

  buildSensorContextMap(m_pipe_usage.getAllSensorIDs());

  // use masterID to query tuning buffer size
  const uint32_t masterID = m_pipe_usage.getFakeMasterSensorID();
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
  if (!prepareFEFM() || !prepareWPE() || !prepareME() || !prepareSlant()) {
    VSDOF_LOGE("prepare template params failed!");
  }
  VSDOF_LOGI("-");
}

void ImgParamTemplateProvider::uninit() {
  CAM_ULOGM_TAGLIFE("ImgParamTemplateProvider::uninit");
  VSDOF_LOGI("+");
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
      mISPHalMap[id] = std::make_unique<SensorContext>(id);
      if (!mISPHalMap[id]->mISPHal->queryISPBufferInfo(
              &mISPHalMap[id]->mISPHalInfo)) {
        VSDOF_LOGE("Query ISPBufInfo failed, sensorID:%d", id);
        ret = false;
        break;
      }
      VSDOF_LOGI("id:%d, imgsys streaming meta size:%lu", id,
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

bool ImgParamTemplateProvider::prepareSlant() {
  TRACE_FUNC_ENTER();
  bool ret = prepareSlant_Normal(mSlant_Normal);
  if (!ret) {
    VSDOF_LOGE("prepareSlant failed!!!");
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

  if (m_pipe_usage.needF0DS2()) {
    ret &= prepareFEFM_DS2_Main1(frameID++, rParam) &&
           prepareFEFM_DS2_Main2(frameID++, rParam);
  }
  ret &= prepareFEFM_Stage1_Main1(frameID++, rParam) &&
         prepareFEFM_Stage1_Main2(frameID++, rParam) &&
         prepareFEFM_Stage2_Main1(frameID++, rParam) &&
         prepareFEFM_Stage2_Main2(frameID++, rParam) &&
         prepareFEFM_Stage3_Main1(frameID++, rParam) &&
         prepareFEFM_Stage3_Main2(frameID++, rParam) &&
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

bool ImgParamTemplateProvider::prepareSlant_Normal(ImgParams& rParam) {
  TRACE_FUNC_ENTER();
  uint32_t frameID = 0;
  bool ret;
  // package's expected frame rate
  rParam.mFps = m_pipe_usage.getReqFPS();

  ret = prepareSlant_Stage1(frameID++, rParam) &&
        prepareSlant_Stage2(frameID++, rParam);
  TRACE_FUNC_EXIT();
  return ret;
}

bool ImgParamTemplateProvider::prepareFEFM_DS2_Main1(uint32_t frameID,
                                                     ImgParams& rParam) {
  TRACE_FUNC_ENTER();
  Generator gen(frameID, NSImgStream::IMG_SCENARIO_NORMAL);
  // TIMGI: Main1 F0
  gen.addInput(NSImgStream::IMG_PORT_TIMGI);
  // METAI: Tuning
  gen.addInput(NSImgStream::IMG_PORT_METAI);
  // TYUV3O: downscaled FE
  gen.addOutput(NSImgStream::IMG_PORT_TYUV3O);
  //
  TRACE_FUNC_EXIT();
  return gen.generate(rParam);
}

bool ImgParamTemplateProvider::prepareFEFM_DS2_Main2(uint32_t frameID,
                                                     ImgParams& rParam) {
  TRACE_FUNC_ENTER();
  Generator gen(frameID, NSImgStream::IMG_SCENARIO_NORMAL);
  // TIMGI: Main1 F0
  gen.addInput(NSImgStream::IMG_PORT_TIMGI);
  // METAI: Tuning
  gen.addInput(NSImgStream::IMG_PORT_METAI);
  // TYUV3O: downscaled FE
  gen.addOutput(NSImgStream::IMG_PORT_TYUV3O);
  //
  TRACE_FUNC_EXIT();
  return gen.generate(rParam);
}

bool ImgParamTemplateProvider::prepareFEFM_Stage1_Main1(uint32_t frameID,
                                                         ImgParams& rParam) {
  TRACE_FUNC_ENTER();
  Generator gen(frameID, NSImgStream::IMG_SCENARIO_NORMAL);
  // WPEI: Main1 FE
  gen.addInput(NSImgStream::IMG_PORT_WPE_WPEI);
  // VECI: Main1 WarpMap
  gen.addInput(NSImgStream::IMG_PORT_WPE_VECI);
  // METAI: Tuning
  gen.addInput(NSImgStream::IMG_PORT_METAI);
  // WPEO: FE1BInput
  gen.addOutput(NSImgStream::IMG_PORT_WPE_WPEO);
  //
  gen.addExtraParam(NSImgStream::IMG_EXTRA_PARAM_ID_WPE_INFO);
  TRACE_FUNC_EXIT();
  return gen.generate(rParam);
}

bool ImgParamTemplateProvider::prepareFEFM_Stage1_Main2(uint32_t frameID,
                                                         ImgParams& rParam) {
  TRACE_FUNC_ENTER();
  Generator gen(frameID, NSImgStream::IMG_SCENARIO_NORMAL);
  // WPEI: Main2 FE
  gen.addInput(NSImgStream::IMG_PORT_WPE_WPEI);
  // VECI: Main2 WarpMap
  gen.addInput(NSImgStream::IMG_PORT_WPE_VECI);
  // METAI: Tuning
  gen.addInput(NSImgStream::IMG_PORT_METAI);
  // WPEO: FE2BInput
  gen.addOutput(NSImgStream::IMG_PORT_WPE_WPEO);
  //
  gen.addExtraParam(NSImgStream::IMG_EXTRA_PARAM_ID_WPE_INFO);
  TRACE_FUNC_EXIT();
  return gen.generate(rParam);
}

bool ImgParamTemplateProvider::prepareFEFM_Stage2_Main1(uint32_t frameID,
                                                         ImgParams& rParam) {
  TRACE_FUNC_ENTER();
  Generator gen(frameID, NSImgStream::IMG_SCENARIO_FE);
  // TIMGI: FE1BInput
  gen.addInput(NSImgStream::IMG_PORT_TIMGI);
  // METAI: Tuning
  gen.addInput(NSImgStream::IMG_PORT_METAI);
  // TYUV2O: FE1C_Input
  gen.addOutput(NSImgStream::IMG_PORT_TYUV2O);
  // TYUV5O: FE1BO
  gen.addOutput(NSImgStream::IMG_PORT_TYUV5O);
  //
  TRACE_FUNC_EXIT();
  return gen.generate(rParam);
}

bool ImgParamTemplateProvider::prepareFEFM_Stage2_Main2(uint32_t frameID,
                                                         ImgParams& rParam) {
  TRACE_FUNC_ENTER();
  Generator gen(frameID, NSImgStream::IMG_SCENARIO_FE);
  // TIMGI: FE2BInput
  gen.addInput(NSImgStream::IMG_PORT_TIMGI);
  // METAI: Tuning
  gen.addInput(NSImgStream::IMG_PORT_METAI);
  // TYUV2O: FE2C_Input
  gen.addOutput(NSImgStream::IMG_PORT_TYUV2O);
  // TYUV5O: FE2BO
  gen.addOutput(NSImgStream::IMG_PORT_TYUV5O);
  //
  TRACE_FUNC_EXIT();
  return gen.generate(rParam);
}

bool ImgParamTemplateProvider::prepareFEFM_Stage3_Main1(uint32_t frameID,
                                                         ImgParams& rParam) {
  TRACE_FUNC_ENTER();
  Generator gen(frameID, NSImgStream::IMG_SCENARIO_FE);
  // TIMGI: FE1C_Input
  gen.addInput(NSImgStream::IMG_PORT_TIMGI);
  // METAI: Tuning
  gen.addInput(NSImgStream::IMG_PORT_METAI);
  // TYUV5O: FE1CO
  gen.addOutput(NSImgStream::IMG_PORT_TYUV5O);
  //
  TRACE_FUNC_EXIT();
  return gen.generate(rParam);
}

bool ImgParamTemplateProvider::prepareFEFM_Stage3_Main2(uint32_t frameID,
                                                         ImgParams& rParam) {
  TRACE_FUNC_ENTER();
  Generator gen(frameID, NSImgStream::IMG_SCENARIO_FE);
  // TIMGI: FE2C_Input
  gen.addInput(NSImgStream::IMG_PORT_TIMGI);
  // METAI: Tuning
  gen.addInput(NSImgStream::IMG_PORT_METAI);
  // TYUV5O: FE2CO
  gen.addOutput(NSImgStream::IMG_PORT_TYUV5O);
  //
  TRACE_FUNC_EXIT();
  return gen.generate(rParam);
}

bool ImgParamTemplateProvider::prepareFEFM_FM(uint32_t frameID,
                                               ImgParams& rParam) {
  TRACE_FUNC_ENTER();
  Generator gen(frameID, NSImgStream::IMG_SCENARIO_FM);
  gen.addInput(NSImgStream::IMG_PORT_RFEOI);
  gen.addInput(NSImgStream::IMG_PORT_LFEOI);
  gen.addInput(NSImgStream::IMG_PORT_METAI);
  gen.addOutput(NSImgStream::IMG_PORT_FMO);
  TRACE_FUNC_EXIT();
  return gen.generate(rParam);
}

bool ImgParamTemplateProvider::prepareWPE_Stage1_Main2(uint32_t frameID,
                                                        ImgParams& rParam) {
  TRACE_FUNC_ENTER();
  Generator gen(frameID, NSImgStream::IMG_SCENARIO_NORMAL);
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
  Generator gen(frameID, NSImgStream::IMG_SCENARIO_NORMAL);
  // WPEI: Main2 Depth
  gen.addInput(NSImgStream::IMG_PORT_WPE_WPEI);
  // VECI: Main2 WarpMap
  gen.addInput(NSImgStream::IMG_PORT_WPE_VECI);
  // METAI: Tuning
  gen.addInput(NSImgStream::IMG_PORT_METAI);
  // WPEO: MV_Y
  gen.addOutput(NSImgStream::IMG_PORT_WPE_WPEO);
  // MSKO: MASK_M
  gen.addOutput(NSImgStream::IMG_PORT_WPE_MSKO);
  //
  gen.addExtraParam(NSImgStream::IMG_EXTRA_PARAM_ID_WPE_INFO);
  TRACE_FUNC_EXIT();
  return gen.generate(rParam);
}

bool ImgParamTemplateProvider::prepareME_Stage1(uint32_t frameID,
                                                ImgParams& param) {
  TRACE_FUNC_ENTER();
  Generator gen(frameID, NSImgStream::IMG_SCENARIO_NORMAL);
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
  Generator gen(frameID, NSImgStream::IMG_SCENARIO_NORMAL);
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

bool ImgParamTemplateProvider::prepareSlant_Stage1(uint32_t frameID,
                                                   ImgParams& param) {
  TRACE_FUNC_ENTER();
  Generator gen(frameID, NSImgStream::IMG_SCENARIO_NORMAL);
  // WPEI: NOC/DLDepth
  gen.addInput(NSImgStream::IMG_PORT_WPE_WPEI);
  // VECI: NOC/DLDepth WarpMap
  gen.addInput(NSImgStream::IMG_PORT_WPE_VECI);
  // METAI: Tuning
  gen.addInput(NSImgStream::IMG_PORT_METAI);
  // WPEO: Rotated/OIS-restoration NOC/DLDepth
  gen.addOutput(NSImgStream::IMG_PORT_WPE_WPEO);
  //
  gen.addExtraParam(NSImgStream::IMG_EXTRA_PARAM_ID_WPE_INFO);
  TRACE_FUNC_EXIT();
  return gen.generate(param);
}

bool ImgParamTemplateProvider::prepareSlant_Stage2(uint32_t frameID,
                                                   ImgParams& param) {
  TRACE_FUNC_ENTER();
  Generator gen(frameID, NSImgStream::IMG_SCENARIO_NORMAL);
  // WPEI: CFM/DLCFM
  gen.addInput(NSImgStream::IMG_PORT_WPE_WPEI);
  // VECI: CFM/DLCFM WarpMap
  gen.addInput(NSImgStream::IMG_PORT_WPE_VECI);
  // METAI: Tuning
  gen.addInput(NSImgStream::IMG_PORT_METAI);
  // WPEO: Rotated/OIS-restoration CFM/DLCFM
  gen.addOutput(NSImgStream::IMG_PORT_WPE_WPEO);
  //
  gen.addExtraParam(NSImgStream::IMG_EXTRA_PARAM_ID_WPE_INFO);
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
    case eDPETHMAP_PIPE_NODEID_SLANT:
      ret = buildSlant(nodeID, rReq, rParm);
      break;
    default:
      ret = false;
      VSDOF_LOGE("Not support ImgParamBuilder for nodeID=%d", nodeID);
      break;
  }

  TRACE_FUNC_EXIT();
  return ret;
}

bool ImgParamTemplateProvider::buildDPEParam(NodeID_T nodeID,
                                             const RequestPtr& rReq,
                                             DPEParamV4L2& rParm) {
  TRACE_FUNC_ENTER();
  bool ret;
  // Build ImgParam by Node
  switch (nodeID) {
    case eDPETHMAP_PIPE_NODEID_DVS:
      ret = buildDVS(nodeID, rReq, rParm);
      break;
    case eDPETHMAP_PIPE_NODEID_DVP:
      ret = buildDVP(nodeID, rReq, rParm);
      break;
    case eDPETHMAP_PIPE_NODEID_GF:
      ret = buildDVGF(nodeID, rReq, rParm);
      break;
    default:
      ret = false;
      VSDOF_LOGE("Not support DPEParamBuilder for nodeID=%d", nodeID);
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

bool ImgParamTemplateProvider::buildSlant(NodeID_T nodeID,
                                          const RequestPtr& rReq,
                                          ImgParams& param) {
  TRACE_FUNC_ENTER();
  bool ret = buildSlant_Normal(nodeID, rReq, param);
  TRACE_FUNC_EXIT();
  return ret;
}

bool ImgParamTemplateProvider::buildDVS(NodeID_T user,
                                        const RequestPtr& data,
                                        DPEParamV4L2& param) {
  TRACE_FUNC_ENTER();
  const auto reqNo = data->getRequestNo();
  const auto handler = data->getBufferHandler();
  const bool bIsP4On = data->isDpeP4();
  const uint32_t sensorID = data->getMasterID();
  const int32_t stage = NSIspTuning::EStage_DVS;
  // set DPE engine mode to DVS only
  param.mDpeConfig.Dpe_engineSelect = MODE_DVS_ONLY;
  // set not 16bit mode for vsdof
  param.mDpeConfig.Dpe_is16BitMode = 0;
  // In/Out buffer
  mcam::IImageBuffer *pMV_Y = nullptr, *pSV_Y = nullptr;
  mcam::IImageBuffer *pNOC = nullptr, *pCFM = nullptr;
  mcam::IImageBuffer *pHIST = nullptr;
  // DPE P4 Input/Output
  mcam::IImageBuffer *pPreMV_Y = nullptr, *pPreSV_Y = nullptr;
  mcam::IImageBuffer *pDV_L = nullptr, *pDV_R = nullptr;
  // when ODT flow, create another buffer to break buffer dependency
  __getInputBuffer(user, data, BID_WPE_OUT_MV_Y, pMV_Y);
  __getInputBuffer(user, data, BID_WPE_OUT_SV_Y, pSV_Y);
  if (bIsP4On) {
    __getInputBuffer(user, data, BID_DVS_OUT_DV_L_STATIC, pDV_L);
    __getInputBuffer(user, data, BID_DVS_OUT_DV_R_STATIC, pDV_R);
  }

  if (bIsP4On) {
    auto AcquireLoopBuffer = [&](const BufferID_T& id,
                                 mcam::IImageBuffer*& preBufferPtr) {
      bool bRet = true;
      const auto bufferName = onDumpBIDToName(id);
      uint32_t loopInReqNo = 0;

      if (!handler->isLoopBufferReady(id)) {
        VSDOF_LOGD("REQ#%u %s Not Ready!", reqNo, bufferName);
        bRet = false;
      } else {
        if (!handler->acquireLoopBuffer(user, id, loopInReqNo,
                                          preBufferPtr, false)) {
          VSDOF_LOGE("REQ#%u acquire %s failed", reqNo, bufferName);
          bRet = false;
        } else {
          VSDOF_LOGD("REQ#%u use REQ#%u's %s, delay is %u frames!",
                          reqNo, loopInReqNo, bufferName,
                          reqNo - loopInReqNo);
        }
      }
      return bRet;
    };

    AcquireLoopBuffer(BID_WPE_OUT_MV_Y, pPreMV_Y);
    AcquireLoopBuffer(BID_WPE_OUT_SV_Y, pPreSV_Y);
  }

  handler->requestBuffer(user, BID_OCC_OUT_NOC_M, pNOC);
  handler->requestBuffer(user, BID_OCC_OUT_CFM_M, pCFM);
  handler->requestBuffer(user, BID_DVS_OUT_HIST, pHIST);
  if (pMV_Y == nullptr | pSV_Y == nullptr |
      pNOC == nullptr | pCFM == nullptr |
      pHIST == nullptr) {
    VSDOF_LOGE("Cannot get buffers!!! "
               "MV_Y(%p), SV_Y(%p), NOC(%p), CFM(%p) HIST(%p)",
               static_cast<void*>(pMV_Y),
               static_cast<void*>(pSV_Y),
               static_cast<void*>(pNOC),
               static_cast<void*>(pCFM),
               static_cast<void*>(pHIST));
    return false;
  }

  // DPE register dump
  {
    setDpeRegDump(user, data, param, stage, data->getMasterID());
  }
  // check main eye location
  if (STEREO_SENSOR_REAR_MAIN_TOP ==
      StereoSettingProvider::getSensorRelativePosition()) {
    // Main1/2 is L/R
    param.ConfigBuffer.Dpe_InBuf_SrcImg_Y_L = pMV_Y;
    param.ConfigBuffer.Dpe_InBuf_SrcImg_Y_R = pSV_Y;
    param.ConfigBuffer.Dpe_InBuf_SrcImg_Y_L_Pre = pPreMV_Y;
    param.ConfigBuffer.Dpe_InBuf_SrcImg_Y_R_Pre = pPreSV_Y;
  } else {
    // Main1/2 is R/L
    param.ConfigBuffer.Dpe_InBuf_SrcImg_Y_L = pSV_Y;
    param.ConfigBuffer.Dpe_InBuf_SrcImg_Y_R = pMV_Y;
    param.ConfigBuffer.Dpe_InBuf_SrcImg_Y_L_Pre = pPreSV_Y;
    param.ConfigBuffer.Dpe_InBuf_SrcImg_Y_R_Pre = pPreMV_Y;
  }
  param.ConfigBuffer.Dpe_OutBuf_OCC_Ext = pCFM;
  param.ConfigBuffer.Dpe_OutBuf_OCC = pNOC;
  param.ConfigBuffer.Dpe_OutBuf_OCC_Hist = pHIST;
  if (bIsP4On) {
    param.ConfigBuffer.Dpe_InBuf_P4_L_DV = pDV_L;
    param.ConfigBuffer.Dpe_InBuf_P4_R_DV = pDV_R;
  }
  // set tuning ino to DPEParam
  NSImgStream::ImgParams dummyImgParam = NSImgStream::ImgParams();
  Filler dummyFiller(user, dummyImgParam, data);
  const uint32_t dummyFrameID = 0;
  if (!this->queryTuningInfo(user, data, dummyFrameID, dummyFiller,
                              sensorID, stage)) {
    VSDOF_LOGE("[DVS] query tuning info failed!");
    return false;
  }
  fillDPESettings(user, data, param);
  TRACE_FUNC_EXIT();
  return true;
}

bool ImgParamTemplateProvider::buildDVP(NodeID_T user,
                                        const RequestPtr& data,
                                        DPEParamV4L2& param) {
  TRACE_FUNC_ENTER();
  const auto handler = data->getBufferHandler();
  const uint32_t sensorID = data->getMasterID();
  const int32_t stage = NSIspTuning::EStage_DVP;
  // set DPE engine mode
  param.mDpeConfig.Dpe_engineSelect = MODE_DVP_ONLY;
  // set not 16bit mode for vsdof
  param.mDpeConfig.Dpe_is16BitMode = 0;
  // In/Out buffer
  mcam::IImageBuffer *pNOC_M = nullptr, *pMain1Depth = nullptr;

  BufferID_T nocBID = (m_pipe_usage.isSlantCamera() || m_pipe_usage.isOISOn())
                        ? BID_OCC_OUT_NOC_M_NONSLANT
                        : BID_OCC_OUT_NOC_M;
  mcam::IImageBuffer *pCRM = nullptr, *pRD = nullptr;
  mcam::IImageBuffer *pHF = nullptr, *pWMF = nullptr;

  MRect tgCrop;
  handler->requestBuffer(user, BID_ROOT_IN_DEPTH1, pMain1Depth, tgCrop);
  // when ODT flow, create another buffer to break buffer dependency
  bool ret = false;
  __getInputBuffer(user, data, nocBID, pNOC_M);

  handler->requestBuffer(user, BID_ASF_OUT_CRM, pCRM);
  handler->requestBuffer(user, BID_WMF_OUT_RD, pRD);
  handler->requestBuffer(user, BID_ASF_OUT_HF, pHF);
  handler->requestBuffer(user, BID_WMF_OUT_DMW, pWMF);
  if (pMain1Depth == nullptr | pNOC_M == nullptr |
      pCRM == nullptr | pRD == nullptr |
      pHF == nullptr | pWMF == nullptr) {
    VSDOF_LOGE("Cannot get buffers!!! "
               "Depth1(%p), NOC(%p), CRM(%p), RD(%p), HF(%p), WMF(%p)",
               static_cast<void*>(pMain1Depth),
               static_cast<void*>(pNOC_M),
               static_cast<void*>(pCRM),
               static_cast<void*>(pRD),
               static_cast<void*>(pHF),
               static_cast<void*>(pWMF));
    return false;
  }

  // DPE register dump
  {
    setDpeRegDump(user, data, param, stage, data->getMasterID());
  }

  param.ConfigBuffer.Dpe_InBuf_SrcImg_C = pMain1Depth;
  param.ConfigBuffer.Dpe_InBuf_SrcImg_Y = pMain1Depth;
  param.ConfigBuffer.Dpe_InBuf_OCC = pNOC_M;
  param.ConfigBuffer.Dpe_OutBuf_CRM = pCRM;
  param.ConfigBuffer.Dpe_OutBuf_WMF_RD = pRD;
  param.ConfigBuffer.Dpe_OutBuf_ASF_HF = pHF;
  if (m_pipe_usage.isWMFOn()) {
    param.ConfigBuffer.Dpe_OutBuf_WMF_FILT = pWMF;
  }
  NSImgStream::ImgParams dummyImgParam = NSImgStream::ImgParams();
  Filler dummyFiller(user, dummyImgParam, data);
  const uint32_t dummyFrameID = 0;
  if (!this->queryTuningInfo(user, data, dummyFrameID, dummyFiller,
                              sensorID, stage)) {
    VSDOF_LOGE("[DVP] query tuning info failed!");
    return false;
  }
  fillDPESettings(user, data, param);
  TRACE_FUNC_EXIT();
  return true;
}

bool ImgParamTemplateProvider::buildDVGF(NodeID_T user,
                                         const RequestPtr& data,
                                         DPEParamV4L2& param) {
  TRACE_FUNC_ENTER();
  const uint32_t reqNo = data->getRequestNo();
  const auto handler = data->getBufferHandler();
  const uint32_t sensorID = data->getMasterID();
  const int32_t stage = NSIspTuning::EStage_DVGF;
  // set DPE engine mode
  param.mDpeConfig.Dpe_engineSelect = MODE_DVGF_ONLY;

  // set not 16bit mode for vsdof
  param.mDpeConfig.Dpe_is16BitMode = 0;
  // In/Out buffer
  auto QueryDVGFInputCFMBID = [&]() {
    BufferID_T bid = BID_INVALID;
    bool isSlant = m_pipe_usage.isSlantCamera() || m_pipe_usage.isOISOn();
    if (m_pipe_usage.isStereoRecord()) {
      if (isSlant) {
        bid = BID_DLDEPTH_OUT_CFM_M_NONSLANT;
      } else {
        bid = BID_DLDEPTH_OUT_CFM_M;
      }
    } else {
      if (isSlant) {
        bid = BID_OCC_OUT_CFM_M_NONSLANT;
      } else {
        bid = BID_OCC_OUT_CFM_M;
      }
    }
    return bid;
  };
  // query cfm buffer
  const BufferID_T inCfmBID = QueryDVGFInputCFMBID();
  if (inCfmBID == BID_INVALID) {
    VSDOF_LOGE("failed to acquire CFM BID");
    return false;
  }
  const BufferID_T inDepthBID = m_pipe_usage.needOdt() ?
                                BID_GF_PREPROC_OUT_IMG_ODT :
                                BID_GF_PREPROC_OUT_IMG;

  // input buffer
  mcam::IImageBuffer* pImgDepth = nullptr;
  mcam::IImageBuffer* pImgCFM = nullptr;
  mcam::IImageBuffer* pRectIN_M = nullptr;
  mcam::IImageBuffer* pPreRectIN_M = nullptr;
  mcam::IImageBuffer* pIIR = nullptr;
  MRect tgCrop;
  bool ret = handler->requestBuffer(user, BID_ROOT_IN_DEPTH1,
                                pRectIN_M, tgCrop) &&
             handler->requestBuffer(user, BID_ROOT_IN_DEPTH1_PRE,
                                pPreRectIN_M, tgCrop);
  ret &= __getInputBuffer(user, data, inDepthBID, pImgDepth) &&
         __getInputBuffer(user, data, inCfmBID, pImgCFM) &&
         __getInputBuffer(user, data, BID_GF_INTERNAL_IIR_STATIC, pIIR);
  if (!ret) {
    VSDOF_LOGE("Failed to get GF Input Buffer "
               "[DmwMap:%p CFM:%p Guide:%p pre-Guide:%p IIR:%p]",
               static_cast<void*>(pImgDepth),
               static_cast<void*>(pImgCFM),
               static_cast<void*>(pRectIN_M),
               static_cast<void*>(pPreRectIN_M),
               static_cast<void*>(pIIR));
    return false;
  }
  // output
  mcam::IImageBuffer* pOut = nullptr;
  handler->requestBuffer(user, BID_GF_DVGF_OUT_IMG, pOut);
  // DPE register dump
  {
    setDpeRegDump(user, data, param, stage, data->getMasterID());
  }
  // in
  param.ConfigBuffer.Dpe_InBuf_SrcImg_C = pRectIN_M;
  param.ConfigBuffer.Dpe_InBuf_SrcImg_Y = pRectIN_M;
  param.ConfigBuffer.Dpe_InBuf_SrcImg_C_Pre = pPreRectIN_M;
  param.ConfigBuffer.Dpe_InBuf_SrcImg_Y_Pre = pPreRectIN_M;
  param.ConfigBuffer.Dpe_OutBuf_OCC_Ext = pImgCFM;
  param.ConfigBuffer.Dpe_OutBuf_WMF_FILT = pImgDepth;
  // out
  param.ConfigBuffer.Dpe_OutBuf_WT_Fnl = pOut;
  param.ConfigBuffer.Dpe_OutBuf_RW_IIR = pIIR;

  NSImgStream::ImgParams dummyImgParam = NSImgStream::ImgParams();
  Filler dummyFiller(user, dummyImgParam, data);
  const uint32_t dummyFrameID = 0;
  if (!this->queryTuningInfo(user, data, dummyFrameID, dummyFiller,
                               sensorID, stage)) {
    VSDOF_LOGE("[DVGF] query tuning info failed!");
    return false;
  }
  fillDPESettings(user, data, param);
  TRACE_FUNC_EXIT();
  return true;
}

bool ImgParamTemplateProvider::buildN3DParam(
    const NodeID_T user,
    const RequestPtr& data,
    StereoHAL::N3D_HAL_IN_PARAM_WARPING& param) {
  bool ret = true;
  // master
  if (data->isMasterOIS()) {
    param.oisInfoMain1.isOISOn = true;
  }
  // slave
  if (data->isSlaveOIS()) {
    param.oisInfoMain2.isOISOn = true;
    //
    const uint32_t sensorID = data->getSlaveID();
    const auto handler = data->getBufferHandler();
    //
    mcam::IImageBuffer* pInWmap = nullptr;
    //==========================================================================
    // Below are Algo inputs
    //==========================================================================
    const auto& P1_SIZE = m_buffer_size_mgr->getP1();
    const auto& WPE_SIZE = m_buffer_size_mgr->getWPE();
    const bool IS_SLANT = data->isSlant();
    const float PV_CROP_RATIO =  data->getPvCropRatio();

    handler->requestBuffer(user, BID_N3D_IN_WARPMAP_MAIN2, pInWmap);

    MSize srcImgSize = P1_SIZE.mMAIN2_DEPTH_SIZE;
    MSize rzImgSize = MSize(0, 0);
    MRect cropRegion = MRect(MPoint(0, 0), MSize(0, 0));
    MSize rotSize = WPE_SIZE.mWARP_IMG_SIZE.size;
    MINT32 rotAngle = data->getModuleRot();
    MINT32 isForward = 0;
    MSize dpeContentSize = MSize(0, 0);
    AlgoSWUtil::GetGridInfo N3DAlgoInfo(pInWmap,
                                        srcImgSize,
                                        rzImgSize,
                                        cropRegion,
                                        rotSize,
                                        rotAngle,
                                        isForward,
                                        dpeContentSize);
    //==========================================================================
    // Above are Algo inputs
    //==========================================================================
    prepareGrid(N3DAlgoInfo, handler, user, false,
                PV_CROP_RATIO, sensorID, P1_SIZE.mMAIN2_DEPTH_P1_CROP,
                DIRECTION_BACKWARD);
    // sync cache
    pInWmap->syncCache(mcam::eCACHECTRL_FLUSH);
    param.oisInfoMain2.oisGrid = pInWmap;
  }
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
  if (m_pipe_usage.needF0DS2()) {
    ret &= buildFEFM_DS2_Main1(nodeID, rReq, frameID++, filler) &&
           buildFEFM_DS2_Main2(nodeID, rReq, frameID++, filler);
  }
  ret &= buildFEFM_Stage1_Main1(nodeID, rReq, frameID++, filler) &&
         buildFEFM_Stage1_Main2(nodeID, rReq, frameID++, filler) &&
         buildFEFM_Stage2_Main1(nodeID, rReq, frameID++, filler) &&
         buildFEFM_Stage2_Main2(nodeID, rReq, frameID++, filler) &&
         buildFEFM_Stage3_Main1(nodeID, rReq, frameID++, filler) &&
         buildFEFM_Stage3_Main2(nodeID, rReq, frameID++, filler) &&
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

bool ImgParamTemplateProvider::buildSlant_Normal(NodeID_T user,
                                                 const RequestPtr& data,
                                                 ImgParams& param) {
  TRACE_FUNC_ENTER();
  // copy template
  param = mSlant_Normal;
  param.mRequestNo = data->getRequestNo();
  param.mFrameNo = data->getFrameNo();
  uint32_t frameID = 0;
  Filler filler(user, param, data);
  bool ret = buildSlant_Stage1(user, data, frameID++, filler) &&
             buildSlant_Stage2(user, data, frameID++, filler);
  TRACE_FUNC_EXIT();
  return filler.validate();
}

bool ImgParamTemplateProvider::buildFEFM_DS2_Main1(
    NodeID_T nodeID,
    const RequestPtr& rReq,
    uint32_t frameID,
    Filler& filler) {
  TRACE_FUNC_ENTER();
  const uint32_t sensorID = rReq->getMasterID();
  const int32_t algoStage = NSIspTuning::EStage_TR_M;
  const auto& rFEFMSize = m_buffer_size_mgr->getFEFM();
  //
  const auto handler = rReq->getBufferHandler();
  mcam::IImageBuffer* pF0_In = nullptr;
  mcam::IImageBuffer* pFE1_DS2 = nullptr;
  //
  const float PV_CROP_RATIO =  rReq->getPvCropRatio();
  MRect junkCrop;
  // Input: pF0_In
  handler->requestBuffer(nodeID, BID_ROOT_IN_FE1, pF0_In, junkCrop);
  filler.setInput(frameID, NSImgStream::IMG_PORT_TIMGI, pF0_In);
  // Output: FE1_DS2
  handler->requestBuffer(nodeID, BID_FEFM_FE_DS2_MAIN1, pFE1_DS2);
  {
    pFE1_DS2->setExtParam(rFEFMSize.mMAX_TRAW_DS_SIZE.size);
  }
  // Two-Stage Cropping
  MRect p2Crop;
  MSize p2OutSize;
  __getRTImgSize(rReq->m_master_p1_out_size, rReq->m_master_p1_crop,
                 rReq->m_slave_p1_out_size, rReq->m_slave_p1_crop,
                 pFE1_DS2->getImgSize(), true,
                 STEREO_DMA_PORT::RZ_TRAW, PV_CROP_RATIO,
                 p2Crop, p2OutSize);
  {
    pFE1_DS2->setExtParam(p2OutSize);
    VSDOF_LOGI(".F0_In=%dx%d .FE1_DS2=%dx%d",
                pF0_In->getImgSize().w, pF0_In->getImgSize().h,
                pFE1_DS2->getImgSize().w, pFE1_DS2->getImgSize().h);
  }
  filler.setOutput(frameID, NSImgStream::IMG_PORT_TYUV3O, pFE1_DS2, p2Crop);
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

bool ImgParamTemplateProvider::buildFEFM_DS2_Main2(
    NodeID_T nodeID,
    const RequestPtr& rReq,
    uint32_t frameID,
    Filler& filler) {
  TRACE_FUNC_ENTER();
  const uint32_t sensorID = rReq->getSlaveID();
  const int32_t algoStage = NSIspTuning::EStage_TR_S;
  const auto& rFEFMSize = m_buffer_size_mgr->getFEFM();
  //
  const auto handler = rReq->getBufferHandler();
  mcam::IImageBuffer* pF0_In = nullptr;
  mcam::IImageBuffer* pFE1_DS2 = nullptr;
  //
  const float PV_CROP_RATIO =  rReq->getPvCropRatio();
  MRect junkCrop;
  // Input: pF0_In
  handler->requestBuffer(nodeID, BID_ROOT_IN_FE2, pF0_In, junkCrop);
  filler.setInput(frameID, NSImgStream::IMG_PORT_TIMGI, pF0_In);
  // Output: FE1_DS2
  handler->requestBuffer(nodeID, BID_FEFM_FE_DS2_MAIN2, pFE1_DS2);
  {
    pFE1_DS2->setExtParam(rFEFMSize.mMAX_TRAW_DS_SIZE.size);
  }
  // Two-Stage Cropping
  MRect p2Crop;
  MSize p2OutSize;
  __getRTImgSize(rReq->m_master_p1_out_size, rReq->m_master_p1_crop,
                 rReq->m_slave_p1_out_size, rReq->m_slave_p1_crop,
                 pFE1_DS2->getImgSize(), false,
                 STEREO_DMA_PORT::RZ_TRAW, PV_CROP_RATIO,
                 p2Crop, p2OutSize);
  {
    pFE1_DS2->setExtParam(p2OutSize);
    VSDOF_LOGI(".F0_In=%dx%d .FE1_DS2=%dx%d",
                pF0_In->getImgSize().w, pF0_In->getImgSize().h,
                pFE1_DS2->getImgSize().w, pFE1_DS2->getImgSize().h);
  }
  filler.setOutput(frameID, NSImgStream::IMG_PORT_TYUV3O, pFE1_DS2, p2Crop);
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

bool ImgParamTemplateProvider::buildFEFM_Stage1_Main1(
    NodeID_T nodeID,
    const RequestPtr& rReq,
    uint32_t frameID,
    Filler& filler) {
  TRACE_FUNC_ENTER();
  const uint32_t sensorID = rReq->getMasterID();
  const int32_t algoStage = NSIspTuning::EStage_WPE_FE1_M;
  const auto handler = rReq->getBufferHandler();
  //
  mcam::IImageBuffer* pMain1FE = nullptr;
  mcam::IImageBuffer* pMain1WarpMap = nullptr;
  mcam::IImageBuffer* pFE1B_In = nullptr;
  mcam::IImageBuffer* pCtrlMeta = nullptr;
  //==========================================================================
  // Below are Algo inputs
  //==========================================================================
  const bool IS_SLANT = rReq->isSlant();
  const float PV_CROP_RATIO =  rReq->getPvCropRatio();

  handler->requestBuffer(nodeID, BID_FEFM_WARPMAP_MAIN1, pMain1WarpMap);
  {
    const MSize _GRID = __getRTImgSize(E_FEB_WARP_MAP_M,
                                       IS_SLANT, PV_CROP_RATIO);
    pMain1WarpMap->setExtParam(_GRID);
  }
  //
  MRect p1Crop;
  if (m_pipe_usage.needF0DS2()) {
    const BufferID_T inFEBID = m_pipe_usage.needOdt() ?
                                BID_FEFM_FE_DS2_MAIN1_ODT :
                                BID_FEFM_FE_DS2_MAIN1;
    __getInputBuffer(nodeID, rReq, inFEBID, pMain1FE);
  } else {
    handler->requestBuffer(nodeID, BID_ROOT_IN_FE1, pMain1FE, p1Crop);
  }
  // Two-Stage Cropping
  MRect p2Crop;
  MSize junkSize;
  __getRTImgSize(rReq->m_master_p1_out_size, rReq->m_master_p1_crop,
                 rReq->m_slave_p1_out_size, rReq->m_slave_p1_crop,
                 pMain1FE->getImgSize(), true,
                 STEREO_DMA_PORT::YUV_R1, PV_CROP_RATIO,
                 p2Crop, junkSize);
  //
  const auto _ROT = __getRTImgSize(E_FEB_M, IS_SLANT, PV_CROP_RATIO);
  const auto _NON_SLANT = __getRTImgSize(E_FEB_M, false, PV_CROP_RATIO);
  MSize srcImgSize = pMain1FE->getImgSize();
  MSize rzImgSize = _NON_SLANT.size;
  MRect cropRegion = MRect(MPoint(_NON_SLANT.startPt.x, _NON_SLANT.startPt.y),
                           MSize(_NON_SLANT.size.w - _NON_SLANT.padding.w,
                                 _NON_SLANT.size.h - _NON_SLANT.padding.h));
  MSize rotSize = _ROT.contentSize();
  MINT32 rotAngle = rReq->getModuleRot();
  MINT32 isForward = 0;
  MSize dpeContentSize = MSize(0, 0);
  AlgoSWUtil::GetGridInfo FEFMAlgoInfo(pMain1WarpMap,
                                       srcImgSize,
                                       rzImgSize,
                                       cropRegion,
                                       rotSize,
                                       rotAngle,
                                       isForward,
                                       dpeContentSize);
  //==========================================================================
  // Above are Algo inputs
  //==========================================================================
  // Input: Main1 FE
  filler.setInput(frameID, NSImgStream::IMG_PORT_WPE_WPEI, pMain1FE);
  // Input: Main1 WarpMap
  prepareGrid(FEFMAlgoInfo, handler, nodeID, true,
              PV_CROP_RATIO, sensorID, p2Crop,
              DIRECTION_BACKWARD);
  // sync cache
  pMain1WarpMap->syncCache(mcam::eCACHECTRL_FLUSH);
  filler.setInput(frameID, NSImgStream::IMG_PORT_WPE_VECI, pMain1WarpMap);
  // Output: FE1B_IN
  handler->requestBuffer(nodeID, BID_FEFM_FE1B_INPUT, pFE1B_In);
  // Set FE1B_IN ROI
  {
    pFE1B_In->setExtParam(rotSize);
  }
  filler.setOutput(frameID, NSImgStream::IMG_PORT_WPE_WPEO, pFE1B_In, MRect());
  filler.setWPEInfo(frameID, rotSize,
                    NSImgStream::EWPE_HW_LITE,
                    NSImgStream::IMG_EXTRA_PARAM_ID_WPE_INFO);
  // Set register dump
  filler.setRegDump(frameID, rReq, algoStage, sensorID, true);
  // set tuning ino to filler
  if (!this->queryTuningInfo(nodeID, rReq, frameID, filler, sensorID,
                             algoStage)) {
    VSDOF_LOGE("[WPE_FE1_M] query tuning info failed!");
    return false;
  }
  // Set control meta for driver
  if (m_pipe_usage.isTileMode(rotAngle)) {
    handler->requestBuffer(nodeID, BID_CTRLMETA_IN, pCtrlMeta);
    CONFIG_CTRLMETA(pCtrlMeta, wpe.eis_cost_enable, true);
    filler.setCtrlMeta(frameID, pCtrlMeta);
  }

  VSDOF_LOGI(".FE1B_WMap=%dx%d .FE1B_IN=%dx%d",
              pMain1WarpMap->getImgSize().w, pMain1WarpMap->getImgSize().h,
              pFE1B_In->getImgSize().w, pFE1B_In->getImgSize().h);

  TRACE_FUNC_EXIT();
  return true;
}

bool ImgParamTemplateProvider::buildFEFM_Stage1_Main2(
    NodeID_T nodeID,
    const RequestPtr& rReq,
    uint32_t frameID,
    Filler& filler) {
  TRACE_FUNC_ENTER();
  const uint32_t sensorID = rReq->getSlaveID();
  const int32_t algoStage = NSIspTuning::EStage_WPE_FE1_S;
  const auto handler = rReq->getBufferHandler();
  //
  mcam::IImageBuffer* pMain2FE = nullptr;
  mcam::IImageBuffer* pMain2WarpMap = nullptr;
  mcam::IImageBuffer* pFE2B_In = nullptr;
  mcam::IImageBuffer* pCtrlMeta = nullptr;
  //==========================================================================
  // Below are Algo inputs
  //==========================================================================
  const bool IS_SLANT = rReq->isSlant();
  const float PV_CROP_RATIO =  rReq->getPvCropRatio();

  handler->requestBuffer(nodeID, BID_FEFM_WARPMAP_MAIN2, pMain2WarpMap);
  {
    const MSize _GRID = __getRTImgSize(E_FEB_WARP_MAP_S,
                                       IS_SLANT, PV_CROP_RATIO);
    pMain2WarpMap->setExtParam(_GRID);
  }
  //
  MRect p1Crop;
  if (m_pipe_usage.needF0DS2()) {
    const BufferID_T inFEBID = m_pipe_usage.needOdt() ?
                                BID_FEFM_FE_DS2_MAIN2_ODT :
                                BID_FEFM_FE_DS2_MAIN2;
    __getInputBuffer(nodeID, rReq, inFEBID, pMain2FE);
  } else {
    handler->requestBuffer(nodeID, BID_ROOT_IN_FE2, pMain2FE, p1Crop);
  }
  // Two-Stage Cropping
  MRect p2Crop;
  MSize junkSize;
  __getRTImgSize(rReq->m_master_p1_out_size, rReq->m_master_p1_crop,
                 rReq->m_slave_p1_out_size, rReq->m_slave_p1_crop,
                 pMain2FE->getImgSize(), false,
                 STEREO_DMA_PORT::YUV_R1, PV_CROP_RATIO,
                 p2Crop, junkSize);
  //
  const auto _ROT = __getRTImgSize(E_FEB_S, IS_SLANT, PV_CROP_RATIO);
  const auto _NON_SLANT = __getRTImgSize(E_FEB_S, false, PV_CROP_RATIO);
  MSize srcImgSize = pMain2FE->getImgSize();
  MSize rzImgSize = _NON_SLANT.size;
  MRect cropRegion = MRect(MPoint(_NON_SLANT.startPt.x, _NON_SLANT.startPt.y),
                           MSize(_NON_SLANT.size.w - _NON_SLANT.padding.w,
                                   _NON_SLANT.size.h - _NON_SLANT.padding.h));
  MSize rotSize = _ROT.contentSize();
  MINT32 rotAngle = rReq->getModuleRot();
  MINT32 isForward = 0;
  MSize dpeContentSize = MSize(0, 0);
  AlgoSWUtil::GetGridInfo FEFMAlgoInfo(pMain2WarpMap,
                                       srcImgSize,
                                       rzImgSize,
                                       cropRegion,
                                       rotSize,
                                       rotAngle,
                                       isForward,
                                       dpeContentSize);
  //==========================================================================
  // Above are Algo inputs
  //==========================================================================
  // Input: Main2 FE
  filler.setInput(frameID, NSImgStream::IMG_PORT_WPE_WPEI, pMain2FE);
  // Input: Main2 WarpMap
  prepareGrid(FEFMAlgoInfo, handler, nodeID, false,
              PV_CROP_RATIO, sensorID, p2Crop,
              DIRECTION_BACKWARD);
  // sync cache
  pMain2WarpMap->syncCache(mcam::eCACHECTRL_FLUSH);
  filler.setInput(frameID, NSImgStream::IMG_PORT_WPE_VECI, pMain2WarpMap);
  // Output: FE2B_IN
  handler->requestBuffer(nodeID, BID_FEFM_FE2B_INPUT, pFE2B_In);
  // Set FE2B_IN ROI
  {
    pFE2B_In->setExtParam(rotSize);
  }
  filler.setOutput(frameID, NSImgStream::IMG_PORT_WPE_WPEO, pFE2B_In, MRect());
  filler.setWPEInfo(frameID, rotSize,
                    NSImgStream::EWPE_HW_LITE,
                    NSImgStream::IMG_EXTRA_PARAM_ID_WPE_INFO);
  // Set register dump
  filler.setRegDump(frameID, rReq, algoStage, sensorID, false);
  // set tuning ino to filler
  if (!this->queryTuningInfo(nodeID, rReq, frameID, filler, sensorID,
                             algoStage)) {
    VSDOF_LOGE("[WPE_FE1_S] query tuning info failed!");
    return false;
  }
  // Set control meta for driver
  if (m_pipe_usage.isTileMode(rotAngle)) {
    handler->requestBuffer(nodeID, BID_CTRLMETA_IN, pCtrlMeta);
    CONFIG_CTRLMETA(pCtrlMeta, wpe.eis_cost_enable, true);
    filler.setCtrlMeta(frameID, pCtrlMeta);
  }

  VSDOF_LOGI(".FE2B_WMap=%dx%d .FE2B_IN=%dx%d",
              pMain2WarpMap->getImgSize().w, pMain2WarpMap->getImgSize().h,
              pFE2B_In->getImgSize().w, pFE2B_In->getImgSize().h);

  TRACE_FUNC_EXIT();
  return true;
}

bool ImgParamTemplateProvider::buildFEFM_Stage2_Main1(
    NodeID_T nodeID,
    const RequestPtr& rReq,
    uint32_t frameID,
    Filler& filler) {
  TRACE_FUNC_ENTER();
  const uint32_t sensorID = rReq->getMasterID();
  const int32_t algoStage = NSIspTuning::EStage_TR_FE1_M;
  const auto handler = rReq->getBufferHandler();
  //
  mcam::IImageBuffer* pFE1B_In = nullptr;
  mcam::IImageBuffer* pFE1C_In = nullptr;
  mcam::IImageBuffer* pFE1BO = nullptr;
  //
  const bool IS_SLANT = rReq->isSlant();
  const float PV_CROP_RATIO =  rReq->getPvCropRatio();
  // Input: FE1B_In
  // when ODT flow, create another buffer to break hw chain
  const BufferID_T inFE1BBID = m_pipe_usage.needOdt() ?
                                BID_FEFM_FE1B_INPUT_ODT :
                                BID_FEFM_FE1B_INPUT;
  __getInputBuffer(nodeID, rReq, inFE1BBID, pFE1B_In);
  filler.setInput(frameID, NSImgStream::IMG_PORT_TIMGI, pFE1B_In);
  // Output: FE1C_IN
  handler->requestBuffer(nodeID, BID_FEFM_FE1C_INPUT, pFE1C_In);
  // Set FE1C_IN ROI
  {
    const MSize RT_FEC_SIZE = __getRTImgSize(E_FEC_M, IS_SLANT, PV_CROP_RATIO);
    pFE1C_In->setExtParam(RT_FEC_SIZE);
  }
  filler.setOutput(frameID, NSImgStream::IMG_PORT_TYUV2O, pFE1C_In, MRect());
  // Output: FE1BO
  handler->requestBuffer(nodeID, BID_FEFM_OUT_FE1BO, pFE1BO);
  // Set FE1BO ROI
  MSize RT_FEB_SIZE;
  {
    MSize RT_FEBO_SIZE;
    RT_FEB_SIZE = __getRTImgSize(E_FEB_M, IS_SLANT, PV_CROP_RATIO);
    queryFEOBufferSize(RT_FEB_SIZE, 1, RT_FEBO_SIZE);
    pFE1BO->setExtParam(RT_FEBO_SIZE);
  }
  filler.setOutput(frameID, NSImgStream::IMG_PORT_TYUV5O, pFE1BO,
                   MRect(pFE1B_In->getImgSize().w,
                         pFE1B_In->getImgSize().h));
  // Set register dump
  filler.setRegDump(frameID, rReq, algoStage, sensorID, true);
  // set tuning ino to filler
  if (!this->queryTuningInfo(nodeID, rReq, frameID, filler, sensorID,
                             algoStage)) {
    VSDOF_LOGE("[TR_FE1_M] query tuning info failed!");
    return false;
  }

  VSDOF_LOGI(".FE1C_IN=%dx%d .FE1BO={.in=%dx%d .out=%dx%d}",
              pFE1C_In->getImgSize().w, pFE1C_In->getImgSize().h,
              RT_FEB_SIZE.w, RT_FEB_SIZE.h,
              pFE1BO->getImgSize().w, pFE1BO->getImgSize().h);

  TRACE_FUNC_EXIT();
  return true;
}

bool ImgParamTemplateProvider::buildFEFM_Stage2_Main2(
    NodeID_T nodeID,
    const RequestPtr& rReq,
    uint32_t frameID,
    Filler& filler) {
  TRACE_FUNC_ENTER();
  const uint32_t sensorID = rReq->getSlaveID();
  const int32_t algoStage = NSIspTuning::EStage_TR_FE1_S;
  const auto handler = rReq->getBufferHandler();
  //
  mcam::IImageBuffer* pFE2B_In = nullptr;
  mcam::IImageBuffer* pFE2C_In = nullptr;
  mcam::IImageBuffer* pFE2BO = nullptr;
  //
  const bool IS_SLANT = rReq->isSlant();
  const float PV_CROP_RATIO =  rReq->getPvCropRatio();
  // Input: FE2B_In
  // when ODT flow, create another buffer to break hw chain
  const BufferID_T inFE2BBID = m_pipe_usage.needOdt() ?
                                BID_FEFM_FE2B_INPUT_ODT :
                                BID_FEFM_FE2B_INPUT;
  __getInputBuffer(nodeID, rReq, inFE2BBID, pFE2B_In);
  filler.setInput(frameID, NSImgStream::IMG_PORT_TIMGI, pFE2B_In);
  // Output: FE2C_IN
  handler->requestBuffer(nodeID, BID_FEFM_FE2C_INPUT, pFE2C_In);
  // Set FE2C_IN ROI
  {
    const MSize RT_FEC_SIZE = __getRTImgSize(E_FEC_M, IS_SLANT, PV_CROP_RATIO);
    pFE2C_In->setExtParam(RT_FEC_SIZE);
  }
  filler.setOutput(frameID, NSImgStream::IMG_PORT_TYUV2O, pFE2C_In, MRect());
  // Output: FE2BO
  handler->requestBuffer(nodeID, BID_FEFM_OUT_FE2BO, pFE2BO);
  // Set FE2BO ROI
  MSize RT_FEB_SIZE;
  {
    MSize RT_FEBO_SIZE;
    RT_FEB_SIZE = __getRTImgSize(E_FEB_M, IS_SLANT, PV_CROP_RATIO);
    queryFEOBufferSize(RT_FEB_SIZE, 1, RT_FEBO_SIZE);
    pFE2BO->setExtParam(RT_FEBO_SIZE);
  }
  filler.setOutput(frameID, NSImgStream::IMG_PORT_TYUV5O, pFE2BO,
                   MRect(pFE2B_In->getImgSize().w,
                         pFE2B_In->getImgSize().h));
  // Set register dump
  filler.setRegDump(frameID, rReq, algoStage, sensorID, false);
  // set tuning ino to filler
  if (!this->queryTuningInfo(nodeID, rReq, frameID, filler, sensorID,
                             algoStage)) {
    VSDOF_LOGE("[TR_FE1_S] query tuning info failed!");
    return false;
  }

  VSDOF_LOGI(".FE2C_IN=%dx%d .FE2BO={.in=%dx%d .out=%dx%d}",
              pFE2C_In->getImgSize().w, pFE2C_In->getImgSize().h,
              RT_FEB_SIZE.w, RT_FEB_SIZE.h,
              pFE2BO->getImgSize().w, pFE2BO->getImgSize().h);

  TRACE_FUNC_EXIT();
  return true;
}

bool ImgParamTemplateProvider::buildFEFM_Stage3_Main1(
    NodeID_T nodeID,
    const RequestPtr& rReq,
    uint32_t frameID,
    Filler& filler) {
  TRACE_FUNC_ENTER();
  const uint32_t sensorID = rReq->getMasterID();
  const int32_t algoStage = NSIspTuning::EStage_TR_FE2_M;
  //
  const auto handler = rReq->getBufferHandler();
  mcam::IImageBuffer* pFE1C_In = nullptr;
  mcam::IImageBuffer* pFE1CO = nullptr;
  // Input: FE1C_In
  // when ODT flow, create another buffer to break hw chain
  const BufferID_T inFE1CBID = m_pipe_usage.needOdt() ?
                                BID_FEFM_FE1C_INPUT_ODT :
                                BID_FEFM_FE1C_INPUT;
  __getInputBuffer(nodeID, rReq, inFE1CBID, pFE1C_In);
  // Run-Time FE1C_In Size
  const MSize RT_FEC_SIZE = pFE1C_In->getImgSize();
  MRect cropRect = MRect(RT_FEC_SIZE.w, RT_FEC_SIZE.h);
  filler.setInput(frameID, NSImgStream::IMG_PORT_TIMGI, pFE1C_In);
  // Output: FE1CO
  handler->requestBuffer(nodeID, BID_FEFM_OUT_FE1CO, pFE1CO);
  // Set FE1CO ROI
  {
    MSize RT_FEO_SIZE;
    queryFEOBufferSize(RT_FEC_SIZE, 2, RT_FEO_SIZE);
    pFE1CO->setExtParam(RT_FEO_SIZE);
  }
  filler.setOutput(frameID, NSImgStream::IMG_PORT_TYUV5O, pFE1CO, cropRect);
  // Set register dump
  filler.setRegDump(frameID, rReq, algoStage, sensorID, true);
  // set tuning ino to filler
  if (!this->queryTuningInfo(nodeID, rReq, frameID, filler, sensorID,
                             algoStage)) {
    VSDOF_LOGE("[TR_FE2_M] query tuning info failed!");
    return false;
  }

  VSDOF_LOGI(".FE1CO={.in=%dx%d .out=%dx%d}",
              RT_FEC_SIZE.w, RT_FEC_SIZE.h,
              pFE1CO->getImgSize().w, pFE1CO->getImgSize().h);

  TRACE_FUNC_EXIT();
  return true;
}

bool ImgParamTemplateProvider::buildFEFM_Stage3_Main2(
    NodeID_T nodeID,
    const RequestPtr& rReq,
    uint32_t frameID,
    Filler& filler) {
  TRACE_FUNC_ENTER();
  const uint32_t sensorID = rReq->getSlaveID();
  const int32_t algoStage = NSIspTuning::EStage_TR_FE2_S;
  //
  const auto handler = rReq->getBufferHandler();
  mcam::IImageBuffer* pFE2C_In = nullptr;
  mcam::IImageBuffer* pFE2CO = nullptr;
  // Input: FE2C_In
  // when ODT flow, create another buffer to break hw chain
  const BufferID_T inFE2CBID = m_pipe_usage.needOdt() ?
                                BID_FEFM_FE2C_INPUT_ODT :
                                BID_FEFM_FE2C_INPUT;
  __getInputBuffer(nodeID, rReq, inFE2CBID, pFE2C_In);
  // Run-Time FE2C_In Size
  const MSize RT_FEC_SIZE = pFE2C_In->getImgSize();
  MRect cropRect = MRect(RT_FEC_SIZE.w, RT_FEC_SIZE.h);
  filler.setInput(frameID, NSImgStream::IMG_PORT_TIMGI, pFE2C_In);
  // Output: FE2CO
  handler->requestBuffer(nodeID, BID_FEFM_OUT_FE2CO, pFE2CO);
  // Set FE2CO ROI
  {
    MSize RT_FEO_SIZE;
    queryFEOBufferSize(RT_FEC_SIZE, 2, RT_FEO_SIZE);
    pFE2CO->setExtParam(RT_FEO_SIZE);
  }
  filler.setOutput(frameID, NSImgStream::IMG_PORT_TYUV5O, pFE2CO, cropRect);
  // Set register dump
  filler.setRegDump(frameID, rReq, algoStage, sensorID, true);
  // set tuning ino to filler
  if (!this->queryTuningInfo(nodeID, rReq, frameID, filler, sensorID,
                             algoStage)) {
    VSDOF_LOGE("[TR_FE2_S] query tuning info failed!");
    return false;
  }

  VSDOF_LOGI(".FE2CO={.in=%dx%d .out=%dx%d}",
              RT_FEC_SIZE.w, RT_FEC_SIZE.h,
              pFE2CO->getImgSize().w, pFE2CO->getImgSize().h);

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
  const BufferID_T inFE2BOBID = m_pipe_usage.needOdt() ?
                                BID_FEFM_OUT_FE2BO_ODT :
                                BID_FEFM_OUT_FE2BO;
  const BufferID_T inFE1BOBID = m_pipe_usage.needOdt() ?
                                BID_FEFM_OUT_FE1BO_ODT :
                                BID_FEFM_OUT_FE1BO;
  const BufferID_T inFE2COBID = m_pipe_usage.needOdt() ?
                                BID_FEFM_OUT_FE2CO_ODT :
                                BID_FEFM_OUT_FE2CO;
  const BufferID_T inFE1COBID = m_pipe_usage.needOdt() ?
                                BID_FEFM_OUT_FE1CO_ODT :
                                BID_FEFM_OUT_FE1CO;
  __getInputBuffer(nodeID, rReq, inFE2BOBID, pFEO[2]);
  __getInputBuffer(nodeID, rReq, inFE1BOBID, pFEO[3]);
  __getInputBuffer(nodeID, rReq, inFE2COBID, pFEO[4]);
  __getInputBuffer(nodeID, rReq, inFE1COBID, pFEO[5]);

  // Eye relative position
  unsigned frameIdx_LSide[2] = {0};
  unsigned frameIdx_RSide[2] = {0};
  const float BASE_RATIO = StereoSettingProvider::getBasePreviewCropRatio(
                            rReq->getPvCropRatio());
  auto search = mFrameIdxMap.find(BASE_RATIO);
  if (search != mFrameIdxMap.end()) {
    frameIdx_LSide[0] = std::get<0>(search->second)[0];
    frameIdx_LSide[1] = std::get<0>(search->second)[1];
    frameIdx_RSide[0] = std::get<1>(search->second)[0];
    frameIdx_RSide[1] = std::get<1>(search->second)[1];
  } else {
    VSDOF_LOGE("Cannot get eyes relative position, key %f", BASE_RATIO);
  }

  // Run-Time FMO Size
  MSize RT_FMO_SIZE;
  {
    const MSize RT_FEO_SIZE = pFEO[2]->getImgSize();
    queryFMOBufferSize(RT_FEO_SIZE, RT_FMO_SIZE);
    VSDOF_LOGI("FMO={.inImgSize=%dx%d .outImgSize=%dx%d}",
                RT_FEO_SIZE.w, RT_FEO_SIZE.h,
                RT_FMO_SIZE.w, RT_FMO_SIZE.h);
  }

  //--> frame frameID: FM - L to R
  uint32_t frameID = __frameID;
  int iStage = 1;
  const uint32_t sensorID = rReq->getMasterID();
  int32_t algoStage = NSIspTuning::EStage_P2_FM1_LR;
  handler->requestBuffer(nodeID, BID_FEFM_OUT_FMBO_LR, pFMO);
  pFMO->setExtParam(RT_FMO_SIZE);
  // Input:
  filler.setInput(frameID, NSImgStream::IMG_PORT_RFEOI,
                  pFEO[frameIdx_LSide[0]]);
  filler.setInput(frameID, NSImgStream::IMG_PORT_LFEOI,
                  pFEO[frameIdx_RSide[0]]);
  MRect cropRect = MRect(pFEO[frameIdx_LSide[0]]->getImgSize().w,
                         pFEO[frameIdx_LSide[0]]->getImgSize().h);
  // Output: FMBO_LR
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
  pFMO->setExtParam(RT_FMO_SIZE);
  // Input:
  filler.setInput(frameID, NSImgStream::IMG_PORT_RFEOI,
                  pFEO[frameIdx_RSide[0]]);
  filler.setInput(frameID, NSImgStream::IMG_PORT_LFEOI,
                  pFEO[frameIdx_LSide[0]]);
  cropRect = MRect(pFEO[frameIdx_RSide[0]]->getImgSize().w,
                   pFEO[frameIdx_RSide[0]]->getImgSize().h);
  // Output: FMBO_RL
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
  pFMO->setExtParam(RT_FMO_SIZE);
  // Input:
  filler.setInput(frameID, NSImgStream::IMG_PORT_RFEOI,
                  pFEO[frameIdx_LSide[1]]);
  filler.setInput(frameID, NSImgStream::IMG_PORT_LFEOI,
                  pFEO[frameIdx_RSide[1]]);
  cropRect = MRect(pFEO[frameIdx_LSide[1]]->getImgSize().w,
                   pFEO[frameIdx_LSide[1]]->getImgSize().h);
  // Output: FMBO_LR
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
  pFMO->setExtParam(RT_FMO_SIZE);
  // Input:
  filler.setInput(frameID, NSImgStream::IMG_PORT_RFEOI,
                  pFEO[frameIdx_RSide[1]]);
  filler.setInput(frameID, NSImgStream::IMG_PORT_LFEOI,
                  pFEO[frameIdx_LSide[1]]);
  cropRect = MRect(pFEO[frameIdx_RSide[1]]->getImgSize().w,
                   pFEO[frameIdx_RSide[1]]->getImgSize().h);
  // Output: FMBO_LR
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
  MINT32 rotAngle = rReq->getModuleRot();
  //
  const auto handler = rReq->getBufferHandler();
  mcam::IImageBuffer* pMain2Depth = nullptr;
  mcam::IImageBuffer* pMain2WarpMap = nullptr;
  mcam::IImageBuffer* pSV_Y = nullptr;
  mcam::IImageBuffer* pMASK_S = nullptr;
  mcam::IImageBuffer* pCtrlMeta = nullptr;
  // Input: Main2 Depth
  MRect tgCrop;
  handler->requestBuffer(nodeID, BID_ROOT_IN_DEPTH2, pMain2Depth, tgCrop);
  MRect cropRect =
      MRect(pMain2Depth->getImgSize().w, pMain2Depth->getImgSize().h);
  filler.setInput(frameID, NSImgStream::IMG_PORT_WPE_WPEI, pMain2Depth);
  // Input: Main2 WarpMap
  handler->getEnqueBuffer(nodeID, BID_N3D_OUT_WARPMAP_MAIN2, pMain2WarpMap);
  filler.setInput(frameID, NSImgStream::IMG_PORT_WPE_VECI, pMain2WarpMap);
  // sync cache
  pMain2WarpMap->syncCache(mcam::eCACHECTRL_FLUSH);
  // Output: SV_Y
  handler->requestBuffer(nodeID, BID_WPE_OUT_SV_Y, pSV_Y);
  filler.setOutput(frameID, NSImgStream::IMG_PORT_WPE_WPEO, pSV_Y, cropRect);
  // Output: MASK_S
  handler->requestBuffer(nodeID, BID_WPE_OUT_MASK_S, pMASK_S);
  filler.setOutput(frameID, NSImgStream::IMG_PORT_WPE_MSKO, pMASK_S, cropRect);
  filler.setWPEInfo(frameID, pSV_Y->getImgSize(),
                    NSImgStream::EWPE_HW_LITE,
                    NSImgStream::IMG_EXTRA_PARAM_ID_WPE_INFO);
  // Set control meta for driver
  if (m_pipe_usage.isTileMode(rotAngle)) {
    handler->requestBuffer(nodeID, BID_CTRLMETA_IN, pCtrlMeta);
    CONFIG_CTRLMETA(pCtrlMeta, wpe.eis_cost_enable, true);
    filler.setCtrlMeta(frameID, pCtrlMeta);
  }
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
  const auto& rP1Size = m_buffer_size_mgr->getP1();
  const auto& rWPESize = m_buffer_size_mgr->getWPE();
  mcam::IImageBuffer* pMain1Depth = nullptr;
  mcam::IImageBuffer* pMain1WarpMap = nullptr;
  mcam::IImageBuffer* pMV_Y = nullptr;
  mcam::IImageBuffer* pMASK_M = nullptr;
  mcam::IImageBuffer* pCtrlMeta = nullptr;
  //
  const float PV_CROP_RATIO =  rReq->getPvCropRatio();
  //==========================================================================
  // Below are Algo inputs
  //==========================================================================
  handler->requestBuffer(nodeID, BID_WPE_IN_WARPMAP_MAIN1, pMain1WarpMap);
  MSize srcImgSize = rP1Size.mMAIN1_DEPTH_SIZE;
  MSize rzImgSize = MSize(0, 0);
  MRect cropRegion = MRect(MPoint(0, 0), MSize(0, 0));
  MSize rotSize = rWPESize.mWARP_IMG_SIZE.size;
  MINT32 rotAngle = rReq->getModuleRot();
  MINT32 isForward = 0;
  MSize dpeContentSize = MSize(0, 0);
  AlgoSWUtil::GetGridInfo WPEAlgoInfo(pMain1WarpMap,
                                      srcImgSize,
                                      rzImgSize,
                                      cropRegion,
                                      rotSize,
                                      rotAngle,
                                      isForward,
                                      dpeContentSize);
  //==========================================================================
  // Above are Algo inputs
  //==========================================================================
  // Input: Main1 Depth
  MRect tgCrop;
  handler->requestBuffer(nodeID, BID_ROOT_IN_DEPTH1, pMain1Depth, tgCrop);
  MRect cropRect =
      MRect(pMain1Depth->getImgSize().w, pMain1Depth->getImgSize().h);
  filler.setInput(frameID, NSImgStream::IMG_PORT_WPE_WPEI, pMain1Depth);
  // Input: Main1 WarpMap
  prepareGrid(WPEAlgoInfo, handler, nodeID, true,
              PV_CROP_RATIO, sensorID, rP1Size.mMAIN1_DEPTH_P1_CROP,
              DIRECTION_BACKWARD);
  // sync cache
  pMain1WarpMap->syncCache(mcam::eCACHECTRL_FLUSH);
  filler.setInput(frameID, NSImgStream::IMG_PORT_WPE_VECI, pMain1WarpMap);
  // Output: MV_Y
  handler->requestBuffer(nodeID, BID_WPE_OUT_MV_Y, pMV_Y);
  filler.setOutput(frameID, NSImgStream::IMG_PORT_WPE_WPEO, pMV_Y, cropRect);
  // Output: MASK_M
  handler->requestBuffer(nodeID, BID_WPE_OUT_MASK_M, pMASK_M);
  filler.setOutput(frameID, NSImgStream::IMG_PORT_WPE_MSKO, pMASK_M, cropRect);
  filler.setWPEInfo(frameID, pMV_Y->getImgSize(),
                    NSImgStream::EWPE_HW_LITE,
                    NSImgStream::IMG_EXTRA_PARAM_ID_WPE_INFO);
  // Set control meta for driver
  handler->requestBuffer(nodeID, BID_CTRLMETA_IN, pCtrlMeta);
  if (m_pipe_usage.isTileMode(rotAngle)) {
    handler->requestBuffer(nodeID, BID_CTRLMETA_IN, pCtrlMeta);
    CONFIG_CTRLMETA(pCtrlMeta, wpe.eis_cost_enable, true);
    filler.setCtrlMeta(frameID, pCtrlMeta);
  }
  filler.setCtrlMeta(frameID, pCtrlMeta);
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

bool ImgParamTemplateProvider::buildSlant_Stage1(NodeID_T nodeID,
                                                 const RequestPtr& rReq,
                                                 uint32_t frameID,
                                                 Filler& filler) {
  TRACE_FUNC_ENTER();
  const uint32_t sensorID = rReq->getMasterID();
  const int32_t algoStage = !m_pipe_usage.isAIDepthOn()
                            ? NSIspTuning::EStage_WPE_DVS_DEPTH_ROT
                            : NSIspTuning::EStage_WPE_AI_DEPTH_ROT;
  mcam::IImageBuffer* pCtrlMeta = nullptr;
  //==========================================================================
  // Below are inputs
  //==========================================================================
  const auto& rP1Size = m_buffer_size_mgr->getP1();
  MSize srcImgSize;
  MSize rzImgSize = MSize(0, 0);
  MRect cropRegion = MRect(0, 0);
  MSize rotSize = rP1Size.mMAIN1_DEPTH_SIZE;
  MINT32 rotAngle = 360 - rReq->getModuleRot();
  MINT32 isForward = 1;
  MSize dpeContentSize;
  if (!m_pipe_usage.isAIDepthOn()) {
    const auto& rDVSSize = m_buffer_size_mgr->getDVS();
    const auto areaNOC = rDVSSize.mNOC_SIZE;
    srcImgSize = areaNOC;
    dpeContentSize = areaNOC.contentSize();
  } else {
    const auto& rDLDepthSize = m_buffer_size_mgr->getDLDepth();
    const auto areaDLDepth = rDLDepthSize.mDLDEPTH_SIZE;
    srcImgSize = areaDLDepth;
    dpeContentSize = areaDLDepth.contentSize();
  }
  //==========================================================================
  // Above are inputs
  //==========================================================================
  const auto handler = rReq->getBufferHandler();
  const float PV_CROP_RATIO =  rReq->getPvCropRatio();
  if (!m_pipe_usage.isAIDepthOn()) {
    mcam::IImageBuffer* pNOC = nullptr;
    mcam::IImageBuffer* pWarpNOC = nullptr;
    mcam::IImageBuffer* pNOCWarpMap = nullptr;
    // Input: NOC
    __getInputBuffer(nodeID, rReq, BID_OCC_OUT_NOC_M, pNOC);
    MRect cropRect = MRect(pNOC->getImgSize().w, pNOC->getImgSize().h);
    filler.setInput(frameID, NSImgStream::IMG_PORT_WPE_WPEI, pNOC);
    // Input: NOC WarpMap
    handler->requestBuffer(nodeID, BID_SLANT_IN_NOC_WARPMAP, pNOCWarpMap);
    AlgoSWUtil::GetGridInfo SlantAlgoInfo(pNOCWarpMap,
                                          srcImgSize,
                                          rzImgSize,
                                          cropRegion,
                                          rotSize,
                                          rotAngle,
                                          isForward,
                                          dpeContentSize);
    prepareGrid(SlantAlgoInfo, handler, nodeID, true,
                PV_CROP_RATIO, sensorID, rP1Size.mMAIN1_DEPTH_P1_CROP,
                DIRECTION_FORWARD);
    // sync cache
    pNOCWarpMap->syncCache(mcam::eCACHECTRL_FLUSH);
    filler.setInput(frameID, NSImgStream::IMG_PORT_WPE_VECI, pNOCWarpMap);
    // Output: Warped NOC
    handler->requestBuffer(nodeID, BID_OCC_OUT_NOC_M_NONSLANT, pWarpNOC);
    filler.setOutput(frameID, NSImgStream::IMG_PORT_WPE_WPEO, pWarpNOC,
                     cropRect);
    filler.setWPEInfo(frameID, pWarpNOC->getImgSize(),
                      NSImgStream::EWPE_HW_LITE,
                      NSImgStream::IMG_EXTRA_PARAM_ID_WPE_INFO);
  } else {
    mcam::IImageBuffer* pDLDepth = nullptr;
    mcam::IImageBuffer* pWarpDLDepth = nullptr;
    mcam::IImageBuffer* pDLWarpMap = nullptr;

    // Input: DLDepth
    __getInputBuffer(nodeID, rReq, BID_DLDEPTH_INTERNAL_DEPTHMAP, pDLDepth);
    MRect cropRect = MRect(pDLDepth->getImgSize().w, pDLDepth->getImgSize().h);
    filler.setInput(frameID, NSImgStream::IMG_PORT_WPE_WPEI, pDLDepth);
    // Input: DLDepth WarpMap
    handler->requestBuffer(nodeID, BID_SLANT_IN_DLDEPTH_WARPMAP, pDLWarpMap);
    AlgoSWUtil::GetGridInfo SlantAlgoInfo(pDLWarpMap,
                                          srcImgSize,
                                          rzImgSize,
                                          cropRegion,
                                          rotSize,
                                          rotAngle,
                                          isForward,
                                          dpeContentSize);
    prepareGrid(SlantAlgoInfo, handler, nodeID, true,
                PV_CROP_RATIO, sensorID, rP1Size.mMAIN1_DEPTH_P1_CROP,
                DIRECTION_FORWARD);
    // sync cache
    pDLWarpMap->syncCache(mcam::eCACHECTRL_FLUSH);
    filler.setInput(frameID, NSImgStream::IMG_PORT_WPE_VECI, pDLWarpMap);
    // Output: Warped DLDepth
    handler->requestBuffer(nodeID, BID_DLDEPTH_INTERNAL_DEPTHMAP_NONSLANT,
                           pWarpDLDepth);
    filler.setOutput(frameID, NSImgStream::IMG_PORT_WPE_WPEO, pWarpDLDepth,
                     cropRect);
    filler.setWPEInfo(frameID, pWarpDLDepth->getImgSize(),
                      NSImgStream::EWPE_HW_LITE,
                      NSImgStream::IMG_EXTRA_PARAM_ID_WPE_INFO);
  }
  // Set control meta for driver
  handler->requestBuffer(nodeID, BID_CTRLMETA_IN, pCtrlMeta);
  if (m_pipe_usage.isTileMode(rotAngle)) {
    handler->requestBuffer(nodeID, BID_CTRLMETA_IN, pCtrlMeta);
    CONFIG_CTRLMETA(pCtrlMeta, wpe.eis_cost_enable, true);
    filler.setCtrlMeta(frameID, pCtrlMeta);
  }
  filler.setCtrlMeta(frameID, pCtrlMeta);
  // Set register dump
  filler.setRegDump(frameID, rReq, algoStage, sensorID, true);
  // set tuning ino to filler
  if (!this->queryTuningInfo(nodeID, rReq, frameID, filler, sensorID,
                             algoStage)) {
    VSDOF_LOGE("[WPE_DVS_DEPTH_ROT/WPE_AI_DEPTH_ROT] "
               "query tuning info failed!");
    return false;
  }

  TRACE_FUNC_EXIT();

  return true;
}

bool ImgParamTemplateProvider::buildSlant_Stage2(NodeID_T nodeID,
                                                 const RequestPtr& rReq,
                                                 uint32_t frameID,
                                                 Filler& filler) {
  TRACE_FUNC_ENTER();
  const uint32_t sensorID = rReq->getMasterID();
  const int32_t algoStage = !m_pipe_usage.isAIDepthOn()
                            ? NSIspTuning::EStage_WPE_DVS_CFM_ROT
                            : NSIspTuning::EStage_WPE_AI_DEPTH_CFM_ROT;
  mcam::IImageBuffer* pCtrlMeta = nullptr;
  //==========================================================================
  // Below are inputs
  //==========================================================================
  const auto& rP1Size = m_buffer_size_mgr->getP1();
  MSize srcImgSize;
  MSize rzImgSize = MSize(0, 0);
  MRect cropRegion = MRect(0, 0);
  MSize rotSize = rP1Size.mMAIN1_DEPTH_SIZE;
  MINT32 rotAngle = 360 - rReq->getModuleRot();
  MINT32 isForward = 1;
  MSize dpeContentSize;
  if (!m_pipe_usage.isAIDepthOn()) {
    const auto& rDVSSize = m_buffer_size_mgr->getDVS();
    const auto areaCFM = rDVSSize.mCFM_SIZE;
    srcImgSize = areaCFM;
    dpeContentSize = areaCFM.contentSize();
  } else {
    const auto& rDLDepthSize = m_buffer_size_mgr->getDLDepth();
    const auto areaDLDepth = rDLDepthSize.mDLDEPTH_SIZE;
    srcImgSize = areaDLDepth;
    dpeContentSize = areaDLDepth.contentSize();
  }
  //==========================================================================
  // Above are inputs
  //==========================================================================
  const auto handler = rReq->getBufferHandler();
  const float PV_CROP_RATIO =  rReq->getPvCropRatio();
  if (!m_pipe_usage.isAIDepthOn()) {
    mcam::IImageBuffer* pCFM = nullptr;
    mcam::IImageBuffer* pWarpCFM = nullptr;
    mcam::IImageBuffer* pCFMWarpMap = nullptr;

    // Input: CFM
    __getInputBuffer(nodeID, rReq, BID_OCC_OUT_CFM_M, pCFM);
    MRect cropRect = MRect(pCFM->getImgSize().w, pCFM->getImgSize().h);
    filler.setInput(frameID, NSImgStream::IMG_PORT_WPE_WPEI, pCFM);
    // Input: CFM WarpMap
    handler->requestBuffer(nodeID, BID_SLANT_IN_CFM_WARPMAP, pCFMWarpMap);
    AlgoSWUtil::GetGridInfo SlantAlgoInfo(pCFMWarpMap,
                                          srcImgSize,
                                          rzImgSize,
                                          cropRegion,
                                          rotSize,
                                          rotAngle,
                                          isForward,
                                          dpeContentSize);
    prepareGrid(SlantAlgoInfo, handler, nodeID, true,
                PV_CROP_RATIO, sensorID, rP1Size.mMAIN1_DEPTH_P1_CROP,
                DIRECTION_FORWARD);
    // sync cache
    pCFMWarpMap->syncCache(mcam::eCACHECTRL_FLUSH);
    filler.setInput(frameID, NSImgStream::IMG_PORT_WPE_VECI, pCFMWarpMap);
    // Output: Warped CFM
    handler->requestBuffer(nodeID, BID_OCC_OUT_CFM_M_NONSLANT, pWarpCFM);
    filler.setOutput(frameID, NSImgStream::IMG_PORT_WPE_WPEO, pWarpCFM,
                     cropRect);
    filler.setWPEInfo(frameID, pWarpCFM->getImgSize(),
                      NSImgStream::EWPE_HW_LITE,
                      NSImgStream::IMG_EXTRA_PARAM_ID_WPE_INFO);
  } else {
    mcam::IImageBuffer* pDLCFM = nullptr;
    mcam::IImageBuffer* pDLCFMWarpMap = nullptr;
    mcam::IImageBuffer* pWarpDLCFM = nullptr;

    // Input: DLCFM
    __getInputBuffer(nodeID, rReq, BID_DLDEPTH_OUT_CFM_M, pDLCFM);
    MRect cropRect = MRect(pDLCFM->getImgSize().w, pDLCFM->getImgSize().h);
    filler.setInput(frameID, NSImgStream::IMG_PORT_WPE_WPEI, pDLCFM);
    // Input: DLCFM WarpMap
    handler->requestBuffer(nodeID, BID_SLANT_IN_DLCFM_WARPMAP, pDLCFMWarpMap);
    AlgoSWUtil::GetGridInfo SlantAlgoInfo(pDLCFMWarpMap,
                                          srcImgSize,
                                          rzImgSize,
                                          cropRegion,
                                          rotSize,
                                          rotAngle,
                                          isForward,
                                          dpeContentSize);
    prepareGrid(SlantAlgoInfo, handler, nodeID, true,
                PV_CROP_RATIO, sensorID, rP1Size.mMAIN1_DEPTH_P1_CROP,
                DIRECTION_FORWARD);
    // sync cache
    pDLCFMWarpMap->syncCache(mcam::eCACHECTRL_FLUSH);
    filler.setInput(frameID, NSImgStream::IMG_PORT_WPE_VECI, pDLCFMWarpMap);
    // Output: Warped DLCFM
    handler->requestBuffer(nodeID, BID_DLDEPTH_OUT_CFM_M_NONSLANT, pWarpDLCFM);
    filler.setOutput(frameID, NSImgStream::IMG_PORT_WPE_WPEO, pWarpDLCFM,
                     cropRect);
    filler.setWPEInfo(frameID, pWarpDLCFM->getImgSize(),
                      NSImgStream::EWPE_HW_LITE,
                      NSImgStream::IMG_EXTRA_PARAM_ID_WPE_INFO);
  }
  // Set control meta for driver
  if (m_pipe_usage.isTileMode(rotAngle)) {
    handler->requestBuffer(nodeID, BID_CTRLMETA_IN, pCtrlMeta);
    CONFIG_CTRLMETA(pCtrlMeta, wpe.eis_cost_enable, true);
    filler.setCtrlMeta(frameID, pCtrlMeta);
  }
  // Set register dump
  filler.setRegDump(frameID, rReq, algoStage, sensorID, true);
  // set tuning ino to filler
  if (!this->queryTuningInfo(nodeID, rReq, frameID, filler, sensorID,
                             algoStage)) {
    VSDOF_LOGE("[WPE_DVS_CFM_ROT/WPE_AI_DEPTH_CFM_ROT] "
               "query tuning info failed!");
    return false;
  }
  TRACE_FUNC_EXIT();
  return true;
}

void ImgParamTemplateProvider::prepareGrid(
    const AlgoSWUtil::GetGridInfo& info,  // compatible
    const std::shared_ptr<BaseBufferHandler>& handler,
    const NodeID_T srcNodeID,
    const bool isMain,
    const float groupKey,
    const uint32_t sensorID,
    const MRect p1Crop,
    const eDirection direction) {
  TRACE_FUNC_ENTER();
  if (!m_pipe_usage.needOdt()) {
    if (m_pipe_usage.isOISOn(sensorID)) {
      mcam::IImageBuffer* pOIS = nullptr;
      handler->getEnqueBuffer(srcNodeID, isMain ? BID_ROOT_IN_OIS_MAIN1
                                                : BID_ROOT_IN_OIS_MAIN2, pOIS);

      OISGridQueryParam_T query(pOIS, info.m_dstWMap,
                                sensorID, isMain, direction, p1Crop,
                                info.m_srcImgSize,
                                info.m_rzImgSize,
                                info.m_rotSize,
                                info.m_rotAngle,
                                info.m_cropRegion);
      m_sensor_data_mgr->getOISGridLocked(groupKey, query);
    } else if (!AlgoSWUtil::getGrid(info)) {
      VSDOF_LOGE("AlgoSWUtil::getGrid Failed");
    }
  }
  TRACE_FUNC_EXIT();
}

bool ImgParamTemplateProvider::fillDPESettings(NodeID_T nodeID,
                                               const RequestPtr& rReq,
                                               DPEParamV4L2& rParm) {
  TRACE_FUNC_ENTER();
  bool ret;

  switch (nodeID) {
    case eDPETHMAP_PIPE_NODEID_DVS:
      ret = fillDVSSettings(nodeID, rReq, rParm);
      break;
    case eDPETHMAP_PIPE_NODEID_DVP:
      ret = fillDVPSettings(nodeID, rReq, rParm);
      break;
    case eDPETHMAP_PIPE_NODEID_GF:
      ret = fillDVGFSettings(nodeID, rReq, rParm);
      break;
    default:
      ret = false;
      VSDOF_LOGE("Not support filling DPE settings for nodeID=%d", nodeID);
      break;
  }
  TRACE_FUNC_EXIT();
  return ret;
}

bool ImgParamTemplateProvider::fillDVSSettings(NodeID_T nodeID,
                                               const RequestPtr& rReq,
                                               DPEParamV4L2& rParm) {
  TRACE_FUNC_ENTER();
  const auto reqNo = rReq->getRequestNo();
  const auto handler = rReq->getBufferHandler();
  mcam::IImageBuffer* pTunBuf = nullptr;
  bool ret = handler->getEnqueBuffer(nodeID, BID_TUNING_IN, pTunBuf);
  if (!ret) {
    VSDOF_LOGE("REQ#%u failed in getting tuning buffer for nodeID=%d",
                reqNo , nodeID);
    return false;
  }
  rParm.ConfigBuffer.Dpe_Config_Meta = pTunBuf;

  auto reg = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
                              pTunBuf->getBufVA(0));
  auto& dvs = reg->prot.dvs_e1;
  rParm.mDpeConfig.Dpe_DVSSettings.frm_width =
                            dvs.DVS_DVS_SRC_01.bits.DVS_c_frm_width;
  rParm.mDpeConfig.Dpe_DVSSettings.frm_height =
                            dvs.DVS_DVS_SRC_01.bits.DVS_c_frm_height;
  rParm.mDpeConfig.Dpe_DVSSettings.eng_width =
                            dvs.DVS_DVS_SRC_02.bits.DVS_c_eng_width;
  rParm.mDpeConfig.Dpe_DVSSettings.eng_height =
                            dvs.DVS_DVS_SRC_02.bits.DVS_c_eng_height;
  rParm.mDpeConfig.Dpe_DVSSettings.eng_start_y =
                            dvs.DVS_DVS_SRC_03.bits.DVS_c_eng_start_y;
  rParm.mDpeConfig.Dpe_DVSSettings.l_eng_start_x =
                            dvs.DVS_DVS_SRC_03.bits.DVS_c_l_eng_start_x;
  rParm.mDpeConfig.Dpe_DVSSettings.r_eng_start_x =
                            dvs.DVS_DVS_SRC_03.bits.DVS_c_r_eng_start_x;
  rParm.mDpeConfig.Dpe_DVSSettings.occ_width =
                            dvs.DVS_DVS_SRC_04.bits.DVS_c_occ_width;
  rParm.mDpeConfig.Dpe_DVSSettings.occ_start_x =
                            dvs.DVS_DVS_SRC_04.bits.DVS_c_occ_start_x;

  rParm.mDpeConfig.Dpe_DVSSettings.out_adj_width =
                            dvs.DVS_DVS_SRC_28.bits.DVS_c_out_adj_width;
  rParm.mDpeConfig.Dpe_DVSSettings.out_adj_height =
                            dvs.DVS_DVS_SRC_28.bits.DVS_c_out_adj_height;

  rParm.mDpeConfig.Dpe_DVSSettings.dram_out_pitch =
                            dvs.DVS_DVS_DRAM_PITCH.bits.DVS_c_dram_out_pitch;
  rParm.mDpeConfig.Dpe_DVSSettings.dram_pxl_pitch =
                            dvs.DVS_DVS_DRAM_PITCH.bits.DVS_c_dram_pxl_pitch;
  VSDOF_DEBUG("frm_width:%u ,frm_height:%u, eng_width:%u, eng_height:%u"
              " ,eng_start_y:%u, l_eng_start_x:%u, r_eng_start_x:%u"
              " ,occ_width:%u, occ_start_x:%u"
              " ,out_adj_width:%u, out_adj_height:%u,"
              " ,dram_out_pitch:%u, dram_pxl_pitch:%u,",
              rParm.mDpeConfig.Dpe_DVSSettings.frm_width,
              rParm.mDpeConfig.Dpe_DVSSettings.frm_height,
              rParm.mDpeConfig.Dpe_DVSSettings.eng_width,
              rParm.mDpeConfig.Dpe_DVSSettings.eng_height,
              rParm.mDpeConfig.Dpe_DVSSettings.eng_start_y,
              rParm.mDpeConfig.Dpe_DVSSettings.l_eng_start_x,
              rParm.mDpeConfig.Dpe_DVSSettings.r_eng_start_x,
              rParm.mDpeConfig.Dpe_DVSSettings.occ_width,
              rParm.mDpeConfig.Dpe_DVSSettings.occ_start_x,
              rParm.mDpeConfig.Dpe_DVSSettings.out_adj_width,
              rParm.mDpeConfig.Dpe_DVSSettings.out_adj_height,
              rParm.mDpeConfig.Dpe_DVSSettings.dram_out_pitch,
              rParm.mDpeConfig.Dpe_DVSSettings.dram_pxl_pitch);
  TRACE_FUNC_EXIT();
  return ret;
}

bool ImgParamTemplateProvider::fillDVPSettings(NodeID_T nodeID,
                                               const RequestPtr& rReq,
                                               DPEParamV4L2& rParm) {
  TRACE_FUNC_ENTER();
  const auto reqNo = rReq->getRequestNo();
  const auto handler = rReq->getBufferHandler();
  mcam::IImageBuffer* pTunBuf = nullptr;
  bool ret = handler->getEnqueBuffer(nodeID, BID_TUNING_IN, pTunBuf);
  if (!ret) {
    VSDOF_LOGE("REQ#%u failed in getting tuning buffer for nodeID=%d",
                reqNo , nodeID);
    return false;
  }
  rParm.ConfigBuffer.Dpe_Config_Meta = pTunBuf;

  auto reg = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
                              pTunBuf->getBufVA(0));
  auto& dvp = reg->prot.dvp_e1;
  rParm.mDpeConfig.Dpe_DVPSettings.eng_width =
                                    dvp.DVP_DVP_SRC_00.bits.DVP_c_eng_width;
  rParm.mDpeConfig.Dpe_DVPSettings.eng_height =
                                    dvp.DVP_DVP_SRC_00.bits.DVP_c_eng_height;
  rParm.mDpeConfig.Dpe_DVPSettings.frm_width =
                                    dvp.DVP_DVP_SRC_01.bits.DVP_c_frm_width;
  rParm.mDpeConfig.Dpe_DVPSettings.frm_height =
                                    dvp.DVP_DVP_SRC_01.bits.DVP_c_frm_height;
  rParm.mDpeConfig.Dpe_DVPSettings.eng_start_x =
                                    dvp.DVP_DVP_SRC_02.bits.DVP_c_eng_start_x;
  rParm.mDpeConfig.Dpe_DVPSettings.eng_start_y =
                                    dvp.DVP_DVP_SRC_02.bits.DVP_c_eng_start_y;
  VSDOF_DEBUG("frm_width:%u ,frm_height:%u, eng_width:%u, eng_height:%u"
              " eng_start_x:%u, eng_start_y:%u",
              rParm.mDpeConfig.Dpe_DVPSettings.frm_width,
              rParm.mDpeConfig.Dpe_DVPSettings.frm_height,
              rParm.mDpeConfig.Dpe_DVPSettings.eng_width,
              rParm.mDpeConfig.Dpe_DVPSettings.eng_height,
              rParm.mDpeConfig.Dpe_DVPSettings.eng_start_x,
              rParm.mDpeConfig.Dpe_DVPSettings.eng_start_y);
  TRACE_FUNC_EXIT();
  return ret;
}

bool ImgParamTemplateProvider::fillDVGFSettings(NodeID_T nodeID,
                                                const RequestPtr& rReq,
                                                DPEParamV4L2& rParm) {
  TRACE_FUNC_ENTER();
  const auto reqNo = rReq->getRequestNo();
  const auto handler = rReq->getBufferHandler();
  mcam::IImageBuffer* pTunBuf = nullptr;

  bool ret = handler->getEnqueBuffer(nodeID, BID_TUNING_IN, pTunBuf);
  if (!ret) {
    VSDOF_LOGE("REQ#%u failed in getting tuning buffer for nodeID=%d",
                reqNo , nodeID);
    return false;
  }
  rParm.ConfigBuffer.Dpe_Config_Meta = pTunBuf;
  auto reg = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
                              pTunBuf->getBufVA(0));
  auto& dvgf = reg->prot.dvgf_e1;
  rParm.mDpeConfig.Dpe_DVGFSettings.eng_width =
                                dvgf.DVGF_DVGF_SRC_00.bits.DVGF_c_eng_width;
  rParm.mDpeConfig.Dpe_DVGFSettings.eng_height =
                                dvgf.DVGF_DVGF_SRC_00.bits.DVGF_c_eng_height;
  rParm.mDpeConfig.Dpe_DVGFSettings.frm_width =
                                dvgf.DVGF_DVGF_SRC_01.bits.DVGF_c_frm_width;
  rParm.mDpeConfig.Dpe_DVGFSettings.frm_height =
                                dvgf.DVGF_DVGF_SRC_01.bits.DVGF_c_frm_height;
  rParm.mDpeConfig.Dpe_DVGFSettings.eng_start_x =
                                dvgf.DVGF_DVGF_SRC_02.bits.DVGF_c_eng_start_x;
  rParm.mDpeConfig.Dpe_DVGFSettings.eng_start_y =
                                dvgf.DVGF_DVGF_SRC_02.bits.DVGF_c_eng_start_y;
  VSDOF_DEBUG("frm_width:%u ,frm_height:%u, eng_width:%u, eng_height:%u"
              " eng_start_x:%u, eng_start_y:%u",
              rParm.mDpeConfig.Dpe_DVGFSettings.frm_width,
              rParm.mDpeConfig.Dpe_DVGFSettings.frm_height,
              rParm.mDpeConfig.Dpe_DVGFSettings.eng_width,
              rParm.mDpeConfig.Dpe_DVGFSettings.eng_height,
              rParm.mDpeConfig.Dpe_DVGFSettings.eng_start_x,
              rParm.mDpeConfig.Dpe_DVGFSettings.eng_start_y);
  TRACE_FUNC_EXIT();
  return ret;
}

StereoHAL::StereoArea ImgParamTemplateProvider::__getRTImgSize(
    const ENUM_BUFFER_NAME name,
    const bool slanted,
    const float pvCropRatio) {
  return m_img_size_mgr->getRunTimeImageSize(name, slanted, pvCropRatio);
}

void ImgParamTemplateProvider::__getRTImgSize(const MSize inSize_M,
                                              const NSCam::MRect inP1Crop_M,
                                              const MSize inSize_S,
                                              const NSCam::MRect inP1Crop_S,
                                              const MSize outSize,
                                              const bool IS_MAIN,
                                              const STEREO_DMA_PORT port,
                                              const float pvCropRatio,
                                              NSCam::MRect& outP2Crop,
                                              NSCam::MSize& outP2Size) {
  ImageSizeQueryParam_T param(IS_MAIN ? inSize_M : inSize_S, outSize,
                              IS_MAIN, eImgFmt_NV12,
                              port, pvCropRatio,
                              m_pipe_usage.getStereoScenario(),
                              inP1Crop_M, inSize_M,
                              inP1Crop_S, inSize_S);
  m_img_size_mgr->getRunTimeImageSize(param, outP2Crop, outP2Size);
}

bool ImgParamTemplateProvider::__getInputBuffer(NodeID_T nodeID,
                                                const RequestPtr& data,
                                                const BufferID_T& bufferID,
                                                mcam::IImageBuffer*& pBuf) {
  const auto handler = data->getBufferHandler();
  bool ret;
  if (m_pipe_usage.needOdt()) {
    ret = handler->requestBuffer(nodeID, bufferID, pBuf);
  } else {
    ret = handler->getEnqueBuffer(nodeID, bufferID, pBuf);
  }
  return ret;
}

}  // namespace NSDepthMap
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam
