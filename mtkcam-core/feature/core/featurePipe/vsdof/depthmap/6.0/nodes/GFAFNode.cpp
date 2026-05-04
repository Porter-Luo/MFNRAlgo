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

#define LOG_TAG "DepthMapPipe/D_GFAF"

#include "6.0/nodes/GFAFNode.h"

#include <memory>

#include "6.0/utils/Log.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_SFPIPE_DEPTH);

static const MINT64 tolerance = 30000000;  // 30ms

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace NSDepthMap {

GFAFNode::GFAFNode(const char* name,
                   const NodeID_T& nodeID,
                   const PipeNodeConfigs& config)
    : CamNodeULogHandler(Utils::ULog::MOD_SFPIPE_DEPTH),
      DepthMapPipeNode(name, nodeID, config) {
  CAM_ULOGM_TAGLIFE("GFAFNode::ctor");
  this->addWaitQueue(&m_request_y8_queue);
  VSDOF_LOGI("ctor, this(%p)", this);
}

GFAFNode::~GFAFNode() {
  CAM_ULOGM_TAGLIFE("GFAFNode::dtor");
  VSDOF_LOGI("dtor, this(%p)", this);
}

MBOOL GFAFNode::onData(DataID id, const RequestPtr& data) {
  CAM_ULOGM_TAGLIFE("GFAFNode::onData");
  TRACE_FUNC_ENTER();
  MBOOL ret = MTRUE;
  const uint32_t reqNo = data->getRequestNo();
  VSDOF_DEBUG("reqNo(%u) dataID(%s)", data->getRequestNo(), ID2Name(id));
  switch (id) {
    case DVS_TO_GFAF_NOC_CFM:
      m_request_y8_queue.enque(data);
      break;
    default:
      ret = false;
      break;
  }
  TRACE_FUNC_EXIT();
  return ret;
}

MBOOL GFAFNode::onInit() {
  VSDOF_LOGI("+");
  VSDOF_LOGI("-");
  return MTRUE;
}

MBOOL GFAFNode::onUninit() {
  VSDOF_LOGI("+");
  VSDOF_LOGI("-");
  return MTRUE;
}

MBOOL GFAFNode::onThreadStart() {
  CAM_ULOGM_TAGLIFE("GFAFNode::onThreadStart");
  VSDOF_LOGI("+");
  // apply idle prefer on GFAF
  setThreadSetting();

  MBOOL ret = MTRUE;
  // GFHal
  {
    CAM_ULOGM_TAGLIFE("GFAFNode::init GFHal");
    StereoHAL::GF_HAL_INIT_DATA in;
    if (!prepareStaticInfo(in)) {
      VSDOF_LOGE("prepare static data for init GFAF_HAL failed");
      cleanUp();
      ret = MFALSE;
    } else {
      m_gf_hal = StereoHAL::GF_HAL::createInstance(StereoHAL::E_GF_STAGE_1);
      if (!m_gf_hal) {
        VSDOF_LOGE("Create GFAF_HAL Failed");
        cleanUp();
        ret = MFALSE;
      } else {
        m_gf_hal->init(in);
      }
    }
  }
  VSDOF_LOGI("-");
  return ret;
}

MBOOL GFAFNode::onThreadStop() {
  VSDOF_LOGI("+");
  cleanUp();
  VSDOF_LOGI("-");
  return MTRUE;
}

MBOOL GFAFNode::onThreadLoop() {
  RequestPtr y8Data;
  if (!waitAllQueue()) {
    return MFALSE;
  }
  if (!m_request_y8_queue.deque(y8Data)) {
    VSDOF_LOGE("Y8 request deque failed");
    return MFALSE;
  }

  TRACE_FUNC_ENTER();
  y8Data->m_timer.startGFAF();
  markNodeEnter(y8Data);
  this->incExtThreadDependency();
  processGFAF(y8Data);
  y8Data->m_timer.stopGFAF();
  markNodeExit(y8Data);
  this->decExtThreadDependency();
  TRACE_FUNC_EXIT();
  return MTRUE;
}

MVOID GFAFNode::onFlush() {
  VSDOF_LOGI("+ extDep=%d", this->getExtThreadDependency());
  RequestPtr data;
  while (m_request_y8_queue.deque(data)) {
    data->onProcessDone(this);
  }
  DepthMapPipeNode::onFlush();
  VSDOF_LOGI("-");
}

bool GFAFNode::processGFAF(const RequestPtr& data) {
  CAM_ULOGM_TAGLIFE("GFAFNode::processGFAF");
  TRACE_FUNC_ENTER();
  const uint32_t reqNo = data->getRequestNo();
  const uint32_t frameNo = data->getFrameNo();
  const auto srcNodeID = this->getNodeId();

  StereoHAL::GF1_IN_DATA in;
  // input meta data
  prepareMetaInfo(data, in);
  // input buffer
  bool ret = true;
  const auto handler = data->getBufferHandler();
  mcam::IImageBuffer *pImgMVY = nullptr, *pImgCFM = nullptr, *pImgNOC = nullptr;
  mcam::IImageBuffer *pHIST = nullptr, *pGrid = nullptr;
  ret &= getInputBuffer(data, BID_WPE_OUT_MV_Y, pImgMVY) &&
         getInputBuffer(data, BID_OCC_OUT_NOC_M, pImgNOC) &&
         getInputBuffer(data, BID_OCC_OUT_CFM_M, pImgCFM) &&
         getInputBuffer(data, BID_DVS_OUT_HIST, pHIST) &&
         getInputBuffer(data, BID_WPE_IN_WARPMAP_MAIN1, pGrid);

  if (ret) {
    // NOC
    in.nocMap = pImgNOC;
    // Confidence
    in.confidenceMap = pImgCFM;
    // MV_Y
    in.guidedImage = pImgMVY;
    // Histogram
    in.histogramMap = pHIST;
    // OIS
    in.oisCancelMap = pGrid;
  } else {
    VSDOF_LOGE("Failed to get GFAF Input Buffer "
               "[NOC:%p CFM:%p Guide:%p Histogram:%p OIS:%p]",
               static_cast<void*>(in.nocMap),
               static_cast<void*>(in.confidenceMap),
               static_cast<void*>(in.guidedImage),
               static_cast<void*>(in.histogramMap),
               static_cast<void*>(in.oisCancelMap));
    return false;
  }

  StereoHAL::GF1_OUT_DATA out;
  {
    mcam::IImageBuffer* pDVGF = nullptr;
    handler->requestBuffer(srcNodeID, BID_GFAF_OUT_IMG, pDVGF);
    out.dvgf = pDVGF;
  }
  debugEnqueParams(in, out);
  int32_t executeTime = 0;
  VSDOF_LOGD("ReqNo(%u) enque start", reqNo);
  if (!this->isBypassMode() && !data->isPowerSaving()) {
    CAM_ULOGM_TAGLIFE("GFAFNode::GF1Run");
    data->m_timer.startGFAFALGO();
    if (!m_gf_hal->GF1Run(in, out)) {
      VSDOF_LOGE("reqID=%u, GFAFRun Failed", reqNo);
      ret = false;
    }
    data->m_timer.stopGFAFALGO();
    executeTime = data->m_timer.getElapsedGFAFALGO();
  }

  // copy hwgf reg to request
  const size_t hwgfRegSize = out.hwgfRegVec.size();
  data->m_hwgf_reg.resize(hwgfRegSize);
  for (size_t i = 0; i < hwgfRegSize; ++i) {
    data->m_hwgf_reg[i] = out.hwgfRegVec[i];
  }
  handleResultData(data);
  VSDOF_LOGD("ReqNo(%u) callback done in %d ms", reqNo, executeTime);
  TRACE_FUNC_EXIT();
  return ret;
}

bool GFAFNode::prepareStaticInfo(StereoHAL::GF_HAL_INIT_DATA& in) {
  TRACE_FUNC_ENTER();
  in.stage = StereoHAL::E_GF_STAGE_1;
  in.eScenario = m_pipe_usage.getStereoScenario();
  in.outputDepthmap = m_pipe_usage.isSwOptimizedMode() ||
                      m_pipe_usage.isHwOptimizedMode();

  const uint32_t master = m_pipe_usage.getFakeMasterSensorID();
  auto cameraInfoMap = m_pipe_usage.getCameraInfos();
  auto item = cameraInfoMap.find(master);
  if (item == cameraInfoMap.end()) {
    VSDOF_LOGE("Cannot get CameraInfo for sensorID %u", master);
    return false;
  }
  // get static information
  in.aperture = item->second.aperture;
  in.focalLenght = item->second.focalLength;
  in.sensorPhysicalWidth = item->second.sensorPhysicalSize[0];
  in.sensorPhysicalHeight = item->second.sensorPhysicalSize[1];

  std::ostringstream oss;
  oss << "InitInput["
      << "stage:" << in.stage
      << " eScenario:" << in.eScenario
      << " outputDepthmap:" << in.outputDepthmap
      << " aperture:" << in.aperture
      << " focalLenght:" << in.focalLenght
      << " sensorPhysical.w:" << in.sensorPhysicalWidth
      << " sensorPhysical.h:" << in.sensorPhysicalHeight << "]";
  VSDOF_LOGI("%s", oss.str().c_str());
  TRACE_FUNC_EXIT();
  return true;
}

bool GFAFNode::prepareMetaInfo(const RequestPtr& data,
                               StereoHAL::GF1_IN_DATA& in) {
  CAM_ULOGM_TAGLIFE("GFAFNode::prepareMetaInfo");
  TRACE_FUNC_ENTER();
  const auto reqNo = data->getRequestNo();
  const auto frameNo = data->getFrameNo();
  const auto handler = data->getBufferHandler();
  const auto srcNodeID = this->getNodeId();

  IMetadata *pAppIn = nullptr, *pHalIn1 = nullptr,
            *pHalOut = nullptr, *pAppOut = nullptr;
  handler->requestMetadata(srcNodeID, BID_META_IN_APP, pAppIn);
  handler->requestMetadata(srcNodeID, BID_META_IN_HAL_MAIN1, pHalIn1);
  handler->requestMetadata(srcNodeID, BID_META_OUT_HAL, pHalOut);
  handler->requestMetadata(srcNodeID, BID_META_OUT_APP, pAppOut);
  bool ret = true;
  // config request number
  in.requestNumber = reqNo;
  // config frame number
  in.frameNumber = frameNo;
  // NOTE: each meta data required by ALG must be configured, or ASSERT it.
  // config DOF level
  if (!tryGetMetadata<MINT32>(pAppIn, MTK_STEREO_FEATURE_DOF_LEVEL,
                              in.dofLevel)) {
    VSDOF_LOGW("MTK_STEREO_FEATURE_DOF_LEVEL meta not found");
  }
  // config crop ratio
  in.previewCropRatio = 1/(data->m_zoom_ratio);
  // config touch info
  auto entry = pAppIn->entryFor(MTK_STEREO_FEATURE_TOUCH_POSITION);
  if (!entry.isEmpty()) {
    in.touchPosX = entry.itemAt(0, Type2Type<MINT32>());
    in.touchPosY = entry.itemAt(1, Type2Type<MINT32>());
  } else {
    VSDOF_LOGW("MTK_STEREO_FEATURE_TOUCH_POSITION meta not found");
  }
  // config focalLensFactor
  if (!tryGetMetadata<MFLOAT>(pAppOut, MTK_STEREO_FEATURE_RESULT_DISTANCE,
                              in.focalLensFactor)) {
    VSDOF_LOGW("MTK_STEREO_FEATURE_RESULT_DISTANCE not found");
  }
  // only trigger featurehal dump when legacy dump flow or ndd dump flow
  if (data->needDump() || data->needNddDump()) {
    extract(&m_dump_hint, pHalIn1);
    in.dumpHint = &m_dump_hint;
    in.pHalMeta = pHalIn1;
    in.ndd_timestamp = m_dump_hint.UniqueKey;
  }
  TRACE_FUNC_EXIT();
  return ret;
}

void GFAFNode::handleResultData(const RequestPtr& data) {
  CAM_ULOGM_TAGLIFE("GFAFNode::handleResultData");
  TRACE_FUNC_ENTER();
  configureToNext(data);
  data->onProcessDone(this);
  TRACE_FUNC_EXIT();
}

void GFAFNode::configureToNext(const RequestPtr& data) {
  TRACE_FUNC_ENTER();
  // NDD dump before handleData to avoid timing issue
  handleNddDump(TO_DUMP_NDD_GFAF, data);

  const auto handler = data->getBufferHandler();
  const auto srcNodeID = this->getNodeId();
  const auto dstNodeID = eDPETHMAP_PIPE_NODEID_GF;
  handler->configOutBuffer(srcNodeID, BID_GFAF_OUT_IMG, dstNodeID);
  handleDataAndDump(GFAF_TO_GF, data);
  TRACE_FUNC_EXIT();
}

void GFAFNode::debugEnqueParams(const StereoHAL::GF1_IN_DATA& in,
                                const StereoHAL::GF1_OUT_DATA& out) {
  TRACE_FUNC_ENTER();
  std::ostringstream oss;
  {
    oss << "In["
        << "requstNumber:" << in.requestNumber
        << " frameNumber:" << in.frameNumber
        << " dofLevel:" << in.dofLevel
        << " previewCropRatio:" << in.previewCropRatio
        << " touchPos:" << in.touchPosX << " " << in.touchPosY
        << " focalLensFactor:" << in.focalLensFactor
        << " dumpHint:" << in.dumpHint
        << " ndd_timestamp:" << in.ndd_timestamp
        << " NOC:" << in.nocMap
        << " CFM:" << in.confidenceMap
        << " Guide:" << in.guidedImage
        << " Histogram:" << in.histogramMap
        << " OISCancelMap:" << in.oisCancelMap
        << "] ";
  }
  {
    oss << "Out[DVGF:" << out.dvgf << "]";
  }
  VSDOF_DEBUG("%s", oss.str().c_str());
  TRACE_FUNC_EXIT();
}

MVOID GFAFNode::cleanUp() {
  VSDOF_LOGI("+");
  m_request_y8_queue.clear();
  {
    CAM_ULOGM_TAGLIFE("GFAFNode::delete GFHal");
    m_gf_hal = nullptr;
  }
  VSDOF_LOGI("-");
}

}  // namespace NSDepthMap
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam
