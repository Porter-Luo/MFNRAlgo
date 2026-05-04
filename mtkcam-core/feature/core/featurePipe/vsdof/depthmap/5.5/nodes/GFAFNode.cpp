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

#include "5.5/nodes/GFAFNode.h"

#include <memory>

#include "5.5/utils/Log.h"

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
  VSDOF_LOGI("+, this(%p)", this);
  this->addWaitQueue(&m_request_y8_queue);
  VSDOF_LOGI("-");
}

GFAFNode::~GFAFNode() {
  VSDOF_LOGI("+");
  VSDOF_LOGI("-");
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
  MBOOL ret = MTRUE;
  // GFHal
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
  // Gyro
  m_sensor_provider = Utils::SensorProvider::createInstance(LOG_TAG);
  if (m_sensor_provider &&
      m_sensor_provider->enableSensor(m_gyro_info.m_type,
                                      m_gyro_info.m_interval)) {
    VSDOF_LOGI("GyroSensor Enabled: ptr(%p) enable(%d)",
                static_cast<void*>(m_sensor_provider.get()),
                m_sensor_provider->isEnabled(m_gyro_info.m_type));
  } else {
    VSDOF_LOGE("Create SensorProvider Failed");
    cleanUp();
    ret = MFALSE;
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
  // input gyro data
  if (!prepareGyroInfo(m_gyro_info.m_type, m_gyro_info.m_data)) {
    VSDOF_LOGW("Get GyroData Fail, reqID=%u", reqNo);
  }
  // Receive OT data from Tracking node
  TrackingToDepth otData;
  if (!prepareOTInfo(data, otData)) {
    VSDOF_LOGW("get OT data fail, reqID=%u", reqNo);
  }

  StereoHAL::GF1_IN_DATA in;
  // input meta data
  prepareMetaInfo(data, in);
  // input object tracking info
  in.otData = otData;
  // input buffer
  bool ret = true;
  const auto handler = data->getBufferHandler();
  mcam::IImageBuffer *pImgMVY = nullptr, *pImgCFM = nullptr, *pImgNOC = nullptr;
  ret = handler->getEnqueBuffer(srcNodeID, BID_WPE_OUT_MV_Y, pImgMVY) &&
        handler->getEnqueBuffer(srcNodeID, BID_OCC_OUT_NOC_M, pImgNOC) &&
        handler->getEnqueBuffer(srcNodeID, BID_OCC_OUT_CFM_M, pImgCFM);
  if (ret) {
    // NOC
    in.nocMap = pImgNOC;
    // Confidence
    in.confidenceMap = pImgCFM;
    // MV_Y
    in.guidedImage = pImgMVY;
  } else {
    VSDOF_LOGE("Failed to get GFAF Input Buffer "
               "[NOC:%p CFM:%p Guide:%p]",
               static_cast<void*>(in.nocMap),
               static_cast<void*>(in.confidenceMap),
               static_cast<void*>(in.guidedImage));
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

  if (out.otTrigger) {
    DepthToTracking trackInfo = {
      .reqNo = frameNo,
      .trigger = out.otTrigger,
      // ROI format must be (top, left, bottom, right)
      .triggerRegion = NSCam::MRect(out.otROI.p,
                                    NSCam::MSize(out.otROI.p.x + out.otROI.s.w,
                                                 out.otROI.p.y + out.otROI.s.h))
    };
    mpDataExMgr->pushData(trackInfo);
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
  in.outputDepthmap = m_pipe_usage.isSwOptimizedMode();

  const uint32_t openId = m_pipe_usage.getMainSensorID();
  auto cameraInfoMap = m_pipe_usage.getCameraInfos();
  auto item = cameraInfoMap.find(openId);
  if (item == cameraInfoMap.end()) {
    VSDOF_LOGE("Cannot get CameraInfo for logical device %u", openId);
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
  MFLOAT zoomRatio = 1;
  if (!tryGetMetadata<MFLOAT>(pAppIn, MTK_CONTROL_HAL_ZOOM_RATIO, zoomRatio)) {
    VSDOF_LOGW("MTK_CONTROL_HAL_ZOOM_RATIO meta not found");
  } else {
    in.previewCropRatio = 1 / zoomRatio;
  }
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

bool GFAFNode::prepareGyroInfo(const Utils::eSensorType& type,
                               Utils::SensorData& data) {
  CAM_ULOGM_TAGLIFE("GFAFNode::prepareGyroInfo");
  TRACE_FUNC_ENTER();
  bool ret = true;
  if (m_sensor_provider->isEnabled(type) &&
      m_sensor_provider->getLatestSensorData(type, data)) {
    VSDOF_DEBUG("SensorData: "
                "acc[0]=%.3f acc[1]=%.3f acc[2]=%.3f "
                "gyro[0]=%.3f gyro[1]=%.3f gyro[2]=%.3f "
                "magnetic[0]=%.3f magnetic[1]=%.3f magnetic[2]=%.3f "
                "data[0]=%.3f data[1]=%.3f data[2]=%.3f data[3]=%.3f "
                "light=%.3f als=%.3f rgbw[0]=%.3f rgbw[1]=%.3f "
                "rgbw[2]=%.3f rgbw[3]=%.3f rgbw[4]=%.3f rgbw[5]=%.3f "
                "tiemstamp=%lld",
                data.acceleration[0],
                data.acceleration[1],
                data.acceleration[2],
                data.gyro[0], data.gyro[1], data.gyro[2],
                data.magnetic[0], data.magnetic[1], data.magnetic[2],
                data.data[0], data.data[1], data.data[2], data.data[3],
                data.light, data.als, data.rgbw[0], data.rgbw[1],
                data.rgbw[2], data.rgbw[3], data.rgbw[4], data.rgbw[5],
                data.timestamp);
  } else {
    ret = false;
  }
  TRACE_FUNC_EXIT();
  return ret;
}

bool GFAFNode::prepareOTInfo(const RequestPtr& data, TrackingToDepth& otData) {
  CAM_ULOGM_TAGLIFE("GFAFNode::prepareOTInfo");
  const uint32_t reqNo = data->getRequestNo();
  bool ret = true;
  if (mpDataExMgr != nullptr) {
    if (!mpDataExMgr->tryPopFront(otData)) {
      VSDOF_LOGD("reqID=%u fail to pop from tracking", reqNo);
      ret = false;
    } else {
      // convert confidence range from 0~1 to 0~100
      otData.fTrustValue = otData.fTrustValue * 100;

      std::ostringstream oss;
      oss << "Frame:"    << otData.i4FrameNum << " "
          << "TimeStamp:" << otData.u8image_timestamp << " "
          << "ROI:"      << otData.i4TrackingBox[0] << ", "
                         << otData.i4TrackingBox[1] << ", "
                         << otData.i4TrackingBox[2] << ", "
                         << otData.i4TrackingBox[3] << " "
          << "S_ROI:"    << otData.i4TrackingSmoothBox[0] << ", "
                         << otData.i4TrackingSmoothBox[1] << ", "
                         << otData.i4TrackingSmoothBox[2] << ", "
                         << otData.i4TrackingSmoothBox[3] << " "
          << "CFM:"      << otData.fTrustValue;
      VSDOF_DEBUG("%s", oss.str().c_str());
    }
  }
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
  const auto handler = data->getBufferHandler();
  const auto srcNodeID = this->getNodeId();
  const auto dstNodeID = eDPETHMAP_PIPE_NODEID_GF;
  handler->configOutBuffer(srcNodeID, BID_GFAF_OUT_IMG, dstNodeID);
  handleDataAndDump(GFAF_TO_GF, data);
  handleNddDump(TO_DUMP_NDD_GFAF, data);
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
  m_gf_hal = nullptr;
  m_sensor_provider = nullptr;
  VSDOF_LOGI("-");
}

}  // namespace NSDepthMap
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam
