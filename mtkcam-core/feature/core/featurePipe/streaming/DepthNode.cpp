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

#include "featurePipe/streaming/DepthNode.h"

#include <bitset>
#include <map>
#include <memory>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include "mtkcam-interfaces/feature/eis/eis_hal.h"
#include "mtkcam-interfaces/feature/stereo/hal/stereo_size_provider.h"
#include "mtkcam-interfaces/feature/stereo/pipe/IDepthMapPipe.h"
#include "mtkcam-interfaces/utils/debug/Properties.h"

#define PIPE_CLASS_TAG "DepthNode"
#define PIPE_TRACE TRACE_SFP_DEPTH_NODE
#define BUFFER_POOL_SIZE 3
#include "featurePipe/core/include/PipeLog.h"

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {

CAM_ULOG_DECLARE_MODULE_ID(MOD_STREAMING_DEPTH);

#define DEBUG(cond, ...)       \
  do {                         \
    if ((cond)) {              \
      CAM_ULOGMD(__VA_ARGS__); \
    }                          \
  } while (0)

// adb command wrapper
inline int32_t GETPROP(const char* key, int32_t value = 0) {
  return NSCam::Utils::Properties::property_get_int32(key, value);
};
inline int32_t SETPROP(const char* key, const char* value) {
  return NSCam::Utils::Properties::property_set(key, value);
};

DepthNode::DepthNode(const char* name)
    : CamNodeULogHandler(Utils::ULog::MOD_STREAMING_DEPTH),
      StreamingFeatureNode(name),
      m_log_enabled(GETPROP("vendor.debug.vsdof.tkflow.depthnode")),
      m_pv_crop_ratio_cfg(StereoSettingProvider::getBasePreviewCropRatio()) {
  MY_LOGI("+ ptr(%p)", this);
  MY_LOGI("-");
}

DepthNode::~DepthNode() {
  MY_LOGI("+");
  MY_LOGI("-");
}

MBOOL DepthNode::onData(DataID id, const RequestPtr& data) {
  CAM_ULOGM_TAGLIFE("DepthNode::onData");
  DEBUG(m_log_enabled > 0, "Frame %u: %s arrived",
        data->mRequestNo, ID2Name(id));
  bool ret = false;
  switch (id) {
    case ID_ROOT_TO_DEPTH:
      m_request_queue.enque(data, data->mRequestNo);
      ret = true;
      break;
    default:
      ret = false;
      break;
  }
  return ret;
}

IODemand DepthNode::queryIODemand(const IOReqInfo& reqInfo,
                                  const IODemandHint& hint) {
  (void)reqInfo;
  (void)hint;
  return IODemand(true);
}

MBOOL DepthNode::queryHasHWAbility() const {
  return MTRUE;
}

MBOOL DepthNode::onInit() {
  CAM_ULOGM_TAGLIFE("DepthNode::onInit");
  MY_LOGI("+");
  StreamingFeatureNode::onInit();
  this->addDataQueue(&m_request_queue);
  bool ret = true;
  if (!initFeaturePipe()) {
    uninitFeaturePipe();
    ret = false;
  }
  MY_LOGI("-");
  return ret;
}

bool DepthNode::initFeaturePipe() {
  CAM_ULOGM_TAGLIFE("DepthNode::initFeaturePipe");
  MY_LOGI("+");
  bool ret = true;
  const bool useILBokeh = mPipeUsage.supportMCNRILBokeh();
  const bool useBokeh   = mPipeUsage.supportBokeh();
  const bool useILEIS   = mPipeUsage.supportInlineEIS();
  const bool useEIS     = mPipeUsage.supportWarpNode();
  // prepare pipe config param
  preparePipeCfgParam();
  passDataExMgrToFeaturePipe(m_data_exchange_mgr);
  // create depth map pipe
  m_feature_pipe = NSDepthMap::IDepthMapPipe::createInstance(m_hint);
  if (m_feature_pipe) {
    m_feature_pipe->init();
  } else {
    MY_LOGE("Cannot create DepthMapPipe");
    return false;
  }
  // print pipe config param
  std::ostringstream oss;
  auto toUsageHintStr = [&]() {
    oss << "RunningMode(";
    if (mPipeUsage.supportBokeh()) {
      oss << "ALL TK Flow";
    } else if (supportRefineBlurmap()) {
      oss << "TK Depth + CustomZone Bokeh";
    } else {
      oss << "TK Depth + TP Bokeh";
    }
    oss << ") "
        << "ILEIS("   << useILEIS   << ") "
        << "EIS("     << useEIS     << ") "
        << "Bokeh("   << useBokeh   << ") "
        << "ILBokeh(" << useILBokeh << ") "
        << "Group("   << m_pv_crop_ratio_cfg << ") "
        << m_hint.toStr();
  };
  toUsageHintStr();
  MY_LOGI("- %s", oss.str().c_str());
  return ret;
}

void DepthNode::uninitFeaturePipe() {
  MY_LOGI("+");
  if (m_feature_pipe != nullptr) {
    if (m_depth_pack_map.size()) {
      CAM_ULOGME("DepthNodePack should be release before uninit, size:%zu",
                 m_depth_pack_map.size());
      m_depth_pack_map.clear();
    }
    m_feature_pipe->uninit();
    m_feature_pipe->destroyInstance();
    m_feature_pipe = nullptr;
  }
  MY_LOGI("-");
}

void DepthNode::preparePipeCfgParam() {
  MY_LOGI("+");
  prepareCommonCfgParam();
  prepareCustomCfgParam();
  MY_LOGI("-");
}

void DepthNode::prepareCommonCfgParam() {
  MY_LOGI("+");
  // enable show depth
  auto showDepth = GETPROP("vendor.debug.tkflow.bokeh.showdepth");
  if (showDepth >= NSDepthMap::IDepthMapPipe::DEBUG_IMG_INVALID) {
    MY_LOGW("set invalid Debug Ink value. Cancel the Debug Motion");
    m_hint.m_debug_ink = NSDepthMap::IDepthMapPipe::DEBUG_IMG_NONE;
  } else {
    m_hint.m_debug_ink = (NSDepthMap::IDepthMapPipe::eDebugImg)showDepth;
  }
  // stereo scenario: preview or record
  if (mPipeUsage.getVideoSize().w > 0 && mPipeUsage.getVideoSize().h > 0) {
    m_hint.m_scenario = StereoHAL::eSTEREO_SCENARIO_RECORD;
  } else {
    m_hint.m_scenario = StereoHAL::eSTEREO_SCENARIO_PREVIEW;
  }
  // sensor id map
  // Key: preview crop ratio, Value: sensor id list
  std::vector<float> groupKeys = StereoSettingProvider::getStereoGroupKeys();
  for (size_t i = 0; i < groupKeys.size(); ++i) {
    std::vector<uint32_t> sensorIds = {0, 0};
    int32_t master = -1, slave = -1;
    StereoSettingProvider::getStereoSensorIndex(master, slave, groupKeys[i]);
    sensorIds[0] = master;
    sensorIds[1] = slave;
    m_hint.m_sensor_id_map.emplace(groupKeys[i], sensorIds);
  }
  // decide active groups
  m_hint.m_active_groups.emplace_back(m_pv_crop_ratio_cfg);
  // camera info
  m_hint.m_camera_info_map = mPipeUsage.getCameraInfos();
  // request FPS
  m_hint.m_req_fps = mPipeUsage.getReqFPS();
  // ois info
  {
    auto search = m_hint.m_sensor_id_map.find(m_pv_crop_ratio_cfg);
    if (search != m_hint.m_sensor_id_map.end()) {
      int32_t master = -1, slave = -1;
      StereoSettingProvider::getStereoSensorIndex(master, slave,
                                                  m_pv_crop_ratio_cfg);

      auto FillOisInfo = [&](const int32_t key) {
        NSDepthMap::IDepthMapPipe::OISInfo oisInfo;
        const auto config     = StereoSettingProvider::getOISConfig(key);
        oisInfo.sensorID      = config.sensorID;
        oisInfo.oisEnabled    = config.oisEnabled;
        oisInfo.oisType       = config.oisType;
        oisInfo.oisVectorSize = config.oisVectorSize;
        m_hint.m_ois_info_map.emplace(key, oisInfo);
      };
      FillOisInfo(master);
      FillOisInfo(slave);
    }
  }
  //
  m_hint.m_use_dvgf = GETPROP("vendor.debug.DepthPipe.forcedvgf.enable", 1);
  m_hint.m_is_4k2k = mPipeUsage.has4K2K();
  m_hint.m_f0_size = IStereoSizeProvider::getInstance()->getP1YuvSize();

  MY_LOGI("-");
}

void DepthNode::prepareCustomCfgParam() {
  MY_LOGI("+");
  // feature mode
  if (mPipeUsage.supportBokeh()) {
    m_hint.m_feature_mode = NSDepthMap::IDepthMapPipe::FEATURE_VSDOF;
  } else {
    // refine level is controled by stereo setting header
    const int refineLevel = StereoSettingProvider::getDepthmapRefineLevel();
    switch (refineLevel) {
      case E_DEPTHMAP_REFINE_NONE:
        m_hint.m_feature_mode =
          NSDepthMap::IDepthMapPipe::FEATURE_MTK_UNPROCESS_DEPTH;
        break;
      case E_DEPTHMAP_REFINE_SW_OPTIMIZED:
        m_hint.m_feature_mode =
          NSDepthMap::IDepthMapPipe::FEATURE_MTK_SW_OPTIMIZED_DEPTH;
        break;
      case E_DEPTHMAP_REFINE_HW_OPTIMIZED:
        m_hint.m_feature_mode =
          NSDepthMap::IDepthMapPipe::FEATURE_MTK_HW_OPTIMIZED_DEPTH;
        break;
      case E_DEPTHMAP_REFINE_HOLE_FILLED:
        m_hint.m_feature_mode =
          NSDepthMap::IDepthMapPipe::FEATURE_MTK_HW_HOLEFILLED_DEPTH;
          break;
      case E_DEPTHMAP_REFINE_AI_DEPTH:
        m_hint.m_feature_mode =
          NSDepthMap::IDepthMapPipe::FEATURE_MTK_AI_DEPTH;
        break;
      case E_DEPTHMAP_REFINE_BLURMAP:
        m_hint.m_feature_mode =
          NSDepthMap::IDepthMapPipe::FEATURE_MTK_REFINE_BLURMAP;
        break;
      default:
        MY_LOGE("undefined depth refine level: (%d)", refineLevel);
        break;
    }
  }
  // flow type
  if (StereoSettingProvider::isDepthDelayEnabled()) {
    m_hint.m_flow_type = NSDepthMap::IDepthMapPipe::FLOW_QUEUED_DEPTH;
  } else {
    m_hint.m_flow_type = NSDepthMap::IDepthMapPipe::FLOW_STANDARD;
  }
  // slant camera module
  m_hint.m_is_slant = StereoSettingProvider::isSlantCameraModule();
  // depth FPS control
  size_t depthFreq = StereoSettingProvider::getDepthFreq(m_hint.m_scenario);
  // Disable depth frequency when inline-bokeh
  if (!mPipeUsage.supportMCNRILBokeh() && depthFreq) {
    m_hint.m_fps_control.m_mode =
      NSDepthMap::IDepthMapPipe::FPSControl::CONTROL_FIXED;
    m_hint.m_fps_control.m_frame_gap = depthFreq;
  }
  MY_LOGI("-");
}

MBOOL DepthNode::onUninit() {
  CAM_ULOGM_TAGLIFE("DepthNode::onUninit");
  MY_LOGI("+");
  uninitFeaturePipe();
  IBufferPool::destroy(m_depth_map_pool);
  IBufferPool::destroy(m_debug_img_pool);
  MY_LOGI("-");
  return true;
}

void DepthNode::onFlush() {
  CAM_ULOGM_TAGLIFE("DepthNode::onFlush");
  MY_LOGI("+");
  m_feature_pipe->flush();
  MY_LOGI("-");
}

MBOOL DepthNode::onNodeStart() {
  CAM_ULOGM_TAGLIFE("DepthNode::onNodeStart");
  MY_LOGI("+");
  prepareBufferPool();
  MY_LOGI("-");
  return true;
}

MBOOL DepthNode::onNodeStop() {
  CAM_ULOGM_TAGLIFE("DepthNode::onNodeStop");
  MY_LOGI("+");
  MY_LOGI("-");
  return true;
}

void DepthNode::processEnque(uint32_t index) {
  CTM_NODE_SERIAL_POST(_processEnque, index);
}

void DepthNode::_processEnque(uint32_t index) {
  RequestPtr& request = m_request_queue[index];
  P2_CAM_TRACE_REQ(TRACE_DEFAULT, request);
  if (request == nullptr) {
    MY_LOGE("Missing request!");
  } else {
    request->mTimer.startDepth();
  }
  markNodeEnter(request);
  processDepth(request);
}

bool DepthNode::processDepth(const RequestPtr& sfpRequest) {
  CAM_ULOGM_TAGLIFE("DepthNode::processDepth");
  DepthEnqueData enqueData;
  const uint32_t requestNo = sfpRequest->mRequestNo;
  const uint32_t frameNo = sfpRequest->mMWFrameNo;
  const uint32_t masterID = sfpRequest->mMasterID.u32();
  const uint32_t slaveID = sfpRequest->mSlaveID.u32();
  enqueData.m_sfp_request = sfpRequest;
  enqueData.m_target_bit_set.reset();

  DepthParamPtr pDepthParam = std::make_shared<NSDepthMap::FeaturePipeParam>(
          requestNo, frameNo, masterID, slaveID,
          validateInputBuffers(enqueData),
          StereoSettingProvider::getModuleRotation(), onPipeCB, this);

  prepareInputBuffers(enqueData, pDepthParam);
  prepareOutputBuffers(enqueData, pDepthParam);
  {
    // record one request enque to depthpipe
    std::lock_guard<std::mutex> __l(m_pack_lock);
    MY_S_LOGDC(sfpRequest->mLog,
               "R:%u F:%u Master:%u Slave:%u",
               requestNo, frameNo, masterID, slaveID);
    DepthPackage pack = {
        .m_streaming_data = std::make_shared<DepthEnqueData>(enqueData),
        .m_depth_param = pDepthParam
    };
    m_depth_pack_map.emplace(std::make_pair(requestNo, pack));
  }  // end lock
  // start depth enque timer
  enqueData.m_sfp_request->mTimer.startEnqueDepth();
  m_feature_pipe->enque(pDepthParam);

  return true;
}

bool DepthNode::validateInputBuffers(const DepthEnqueData& enqueData) const {
  CAM_ULOGM_TAGLIFE("DepthNode::validateInputBuffers");
  auto validate = [&](const SFPIO::In& in) -> bool {
    bool ret = false;
    if (in.isValid() && !in.mCBHolder->isFetchError()) {
      ret = true;
    } else {
      ret = false;
// For printing
#ifdef __func__
#undef __func__
#endif
#define __func__ "validateInputBuffers"
      MY_LOGE("CHECK CBHolder(%p)", in.mCBHolder.get());
#undef __func__
    }
    return ret;
  };

  const RequestPtr& request = enqueData.m_sfp_request;
  const auto frameNo = request->mMWFrameNo;
  const auto requestNo = request->mRequestNo;

  const auto& vSensorIn = request->mSFPIO.mSensorIn;

  bool isValid = false, force = false;
  bool bDepth1 = false, bDepth2 = false, bFE1 = false, bFE2 = false;
  // check master
  if (request->mMasterID.isValid()) {
    const auto& masterIn = vSensorIn.at(request->mMasterID);
    bDepth1 = validate(masterIn.mDepth);
    bFE1    = validate(masterIn.mFE);
  }
  // check slave
  if (request->mSlaveID.isValid()) {
    const auto& slaveIn = vSensorIn.at(request->mSlaveID);
    bDepth2 = validate(slaveIn.mDepth);
    bFE2    = validate(slaveIn.mFE);
  }
  // check adb cmd
  if (m_log_enabled &&
      GETPROP("vendor.debug.vsdof.tkflow.depthnode.invalidpack") == 1) {
    isValid = false;
    force = true;
    SETPROP("vendor.debug.vsdof.tkflow.depthnode.invalidpack", "0");
  }
  isValid = !force & bDepth1 & bDepth2 & bFE1 & bFE2;

  MY_LOGD_IF(!isValid, "R:%u F:%u Depth1:%d Depth2:%d FE1:%d FE2:%d Force:%d",
              requestNo, frameNo, bDepth1, bDepth2, bFE1, bFE2, force);

  return isValid;
}

void DepthNode::prepareInputBuffers(DepthEnqueData& enqueData,
                                    const DepthParamPtr& param) {
  CAM_ULOGM_TAGLIFE("DepthNode::prepareInputBuffers");
  // parse streaming feature pipe IO
  const uint32_t reqNo = enqueData.m_sfp_request->mRequestNo;
  std::map<uint32_t, const SFPIO::SensorIn> sfpInMap;
  RequestPtr request = enqueData.m_sfp_request;
  if (!request->mMasterID.isValid() || !request->mSlaveID.isValid()) {
    return;
  }
  auto parseSFPIO = [&]() {
    const auto vSensorIn = request->mSFPIO.mSensorIn;
    const auto master = vSensorIn.at(request->mMasterID);
    sfpInMap.emplace(request->mMasterID.u32(), master);
    const auto slave = vSensorIn.at(request->mSlaveID);
    sfpInMap.emplace(request->mSlaveID.u32(), slave);
  };
  parseSFPIO();

  for (auto i = sfpInMap.begin(); i != sfpInMap.end(); i++) {
    auto sensorID = i->first;
    const auto sensorIn = i->second;
    if (!setInputData(sensorID, param, sensorIn)) {
      MY_LOGE("setInputData Failed! reqID(%u) main(%u)", reqNo, sensorID);
      break;
    }
  }
  return;
}

void DepthNode::prepareOutputBuffers(DepthEnqueData& enqueData,
                                     const DepthParamPtr& param) {
  CAM_ULOGM_TAGLIFE("DepthNode::prepareOutputBuffers");
  RequestPtr request = enqueData.m_sfp_request;
  const uint32_t requestNo = request->mRequestNo;
  IOReq ioReq = request->popIOReq(this);
  // DepthEnqueData
  PPUtil::PPIO out, phyOut, appDepthOut;
  // set depth/DMBG output
  if (mPipeUsage.supportBokeh()) {
    enqueData.m_depth_out.mDMBGImg = m_depth_map_pool->requestIIBuffer();
  } else {
    const bool bAppDepthOut = toPPIO(ioReq.popAppDepth(), appDepthOut);
    if (bAppDepthOut && supportRefineBlurmap()) {
      enqueData.m_depth_out.mDMBGImg = makeIIBuffer(appDepthOut.mBuffer);
    } else if (bAppDepthOut) {
      enqueData.m_depth_out.mDepthMapImg = makeIIBuffer(appDepthOut.mBuffer);
    } else {
      enqueData.m_depth_out.mDepthMapImg = m_depth_map_pool->requestIIBuffer();
    }
  }
  // set debug output
  if (m_hint.m_debug_ink > NSDepthMap::IDepthMapPipe::DEBUG_IMG_BLUR_MAP) {
    enqueData.m_depth_out.mDebugImg = m_debug_img_pool->requestIIBuffer();
  }

  if (request->hasGeneralOutput() || appDepthOut.isValid()) {
    if (!setOutputData(param, enqueData)) {
      MY_LOGE("setOutputData Failed! reqID(%u)", requestNo);
    }
  }
  return;
}

bool DepthNode::setOutputData(const DepthParamPtr& param,
                              DepthEnqueData& enqueData) {
  bool ret = true;

  if (mPipeUsage.supportBokeh() || supportRefineBlurmap()) {
    NSDepthMap::FeaturePipeParam::BufferTemplate bufferT(
          enqueData.m_depth_out.mDMBGImg->getBufPtr(), MRect());
    param->pushImageBuffer(NSDepthMap::PBID_OUT_DMBG, bufferT);
  } else {
    NSDepthMap::FeaturePipeParam::BufferTemplate bufferT(
          enqueData.m_depth_out.mDepthMapImg->getBufPtr(), MRect());
    param->pushImageBuffer(NSDepthMap::PBID_OUT_DEPTHMAP, bufferT);
  }
  /****************************************************************************/
  /* Metadata Output: Create metadata to prevent conflicting from G_P2A       */
  /*                  overwriting, the meta is append on BokehNode/TPINode    */
  /****************************************************************************/
  /*******************/
  /* Output Hal Meta */
  /*******************/
  std::shared_ptr<IMetadata> pCopyHalOutMeta = std::make_shared<IMetadata>();
  param->pushMetadata(NSDepthMap::PBID_OUT_HAL_META, pCopyHalOutMeta.get());
  enqueData.m_depth_out.mpCopyHalOut = pCopyHalOutMeta;
  /*******************/
  /* Output App Meta */
  /*******************/
  std::shared_ptr<IMetadata> pCopyAppOutMeta = std::make_shared<IMetadata>();
  param->pushMetadata(NSDepthMap::PBID_OUT_APP_META, pCopyAppOutMeta.get());
  enqueData.m_depth_out.mpCopyAppOut = pCopyAppOutMeta;
  /*************/
  /* Debug Ink */
  /*************/
  // TODO(MTK): Debug Output
  if (m_hint.m_debug_ink == NSDepthMap::IDepthMapPipe::DEBUG_IMG_NONE ||
      m_hint.m_debug_ink >= NSDepthMap::IDepthMapPipe::DEBUG_IMG_INVALID)
    enqueData.m_depth_out.mDebugImg = nullptr;
  if (m_hint.m_debug_ink == NSDepthMap::IDepthMapPipe::DEBUG_IMG_BLUR_MAP) {
    enqueData.m_depth_out.mDebugImg = enqueData.m_depth_out.mDMBGImg;
  } else if (m_hint.m_debug_ink >
             NSDepthMap::IDepthMapPipe::DEBUG_IMG_BLUR_MAP) {
    NSDepthMap::FeaturePipeParam::BufferTemplate bufferT(
          enqueData.m_depth_out.mDebugImg->getBufPtr(), MRect());
    param->pushImageBuffer(NSDepthMap::PBID_OUT_DEBUG, bufferT);
  }

  return ret;
}

bool DepthNode::supportRefineBlurmap() const {
  return m_hint.m_feature_mode ==
           NSDepthMap::IDepthMapPipe::FEATURE_MTK_REFINE_BLURMAP;
}

void DepthNode::setDataExchangeMgr(
    std::shared_ptr<TrackingDepthDataExMgr> mgr) {
  m_data_exchange_mgr = mgr;
}

void DepthNode::passDataExMgrToFeaturePipe(
    std::shared_ptr<TrackingDepthDataExMgr> mgr) {
  m_hint.m_data_exchange_mgr = mgr;
}

bool DepthNode::setInputData(const uint32_t& sensorID,
                             const DepthParamPtr& param,
                             const SFPIO::SensorIn& sensorIn) {
  bool ret = true;

  auto setInputBuffer = [&](const NSDepthMap::PublicBufID& id,
                            const SFPIO::In& in) {
    if (in.isValid() && !in.mCBHolder->isFetchError()) {
      if (in.mCBHolder->mImageBufferPtrs.size()) {
        NSDepthMap::FeaturePipeParam::BufferTemplate bufferT(
            in.mCBHolder->mImageBufferPtrs[0], in.mTGClip.toMRect());
        param->pushImageBuffer(id, bufferT);
      }
    } else {
// For printing
#ifdef __func__
#undef __func__
#endif
#define __func__ "setInputBuffer"
      MY_LOGE("CHECK CBHolder(%p) isValid(%d) isFetchError(%d) BufEnum(%d)",
               in.mCBHolder.get(), in.isValid(),
               in.mCBHolder->isFetchError(), id);
#undef __func__
    }
  };

  auto setInputMeta = [&](const NSDepthMap::PublicBufID& id,
                          IMetadata* data) {
    if (data) {
      param->pushMetadata(id, data);
    }
  };

  if (sensorID == m_hint.m_sensor_id_map.at(m_pv_crop_ratio_cfg)[0]) {  // main1
    // Img
    setInputBuffer(NSDepthMap::PBID_IN_FE1, sensorIn.mFE);
    setInputBuffer(NSDepthMap::PBID_IN_DEPTH1, sensorIn.mDepth);
    if (!sensorIn.mPreDepth.isValid() ||
         sensorIn.mPreDepth.mCBHolder->isFetchError()) {
      MY_LOGW("reqID(%u) missing master pre-Depth buffer! "
              "Fill in current depth buffer", param->m_req_no);
      setInputBuffer(NSDepthMap::PBID_IN_DEPTH1_PRE, sensorIn.mDepth);
    } else {
      setInputBuffer(NSDepthMap::PBID_IN_DEPTH1_PRE, sensorIn.mPreDepth);
    }
    // Meta
    setInputMeta(NSDepthMap::PBID_IN_APP_META, sensorIn.mAppIn);
    // acquire P1App & P1Hal meta with cbMetaHolder
    auto cbP1AppMetaHolder = sensorIn.mP1App;
    if (!cbP1AppMetaHolder->isFetchError()) {
      setInputMeta(NSDepthMap::PBID_IN_P1_RETURN_META,
          cbP1AppMetaHolder->mMetadataPtr);
    } else {
      MY_LOGE("mCBP1AppMetaHolder NULL in Depth Node");
    }
    auto cbHalMetaHolder = sensorIn.mHalIn;
    if (!cbHalMetaHolder->isFetchError()) {
      setInputMeta(NSDepthMap::PBID_IN_HAL_META_MAIN1,
          cbHalMetaHolder->mMetadataPtr);
    } else {
      MY_LOGE("cbHalMetaHolder NULL in Depth Node");
    }
  } else {  // main2
    // Img
    setInputBuffer(NSDepthMap::PBID_IN_FE2, sensorIn.mFE);
    setInputBuffer(NSDepthMap::PBID_IN_DEPTH2, sensorIn.mDepth);
    // Meta
    setInputMeta(NSDepthMap::PBID_IN_HAL_META_MAIN2,
                 sensorIn.mHalIn->mMetadataPtr);
  }

  return ret;
}

void DepthNode::handleResultData(const RequestPtr& request,
                                 const DepthEnqueData& data) {
  CAM_ULOGM_FUNCLIFE();

  markNodeExit(request);
  if (mPipeUsage.supportMCNRILBokeh()) {
    P2G::LazySync& sync = request->mDepthBlurmapDoneSync;
    sync->notify();
  } else if (mPipeUsage.supportInlineEIS()) {
    handleData(ID_DEPTH_TO_DEPTHPOST, DepthImgData(data.m_depth_out, request));
  } else if (mPipeUsage.supportBokeh()) {
    handleData(ID_DEPTH_TO_BOKEH, DepthImgData(data.m_depth_out, request));
  } else {
    handleData(ID_DEPTH_TO_VENDOR, DepthImgData(data.m_depth_out, request));
  }

  freeDataQueue(request->mRequestNo);
}

void DepthNode::onPipeCB(const NSDepthMap::FeaturePipeParam::eResultMsg msg,
                         const NSDepthMap::FeaturePipeParam& param) {
  CAM_ULOGM_FUNCLIFE();
  std::shared_ptr<DepthEnqueData> pEnqueData;
  DepthPackage depthNodePack;
  DepthNode* pDepthNode = reinterpret_cast<DepthNode*>(param.m_parent);
  {
    std::lock_guard<std::mutex> __l(pDepthNode->m_pack_lock);
    auto search = pDepthNode->m_depth_pack_map.find(param.m_req_no);
    if (search == pDepthNode->m_depth_pack_map.end()) {
      MY_LOGW("reqID=%u is missing, might released!!", param.m_req_no);
      return;
    }
    depthNodePack = search->second;
    pEnqueData = depthNodePack.m_streaming_data;

    // if complete/not_ready -> enque to next item
    if (msg == NSDepthMap::FeaturePipeParam::RESULT_DEPTH_READY ||
        msg == NSDepthMap::FeaturePipeParam::RESULT_DEPTH_NOT_READY ||
        msg == NSDepthMap::FeaturePipeParam::RESULT_SKIP_DEPTH ||
        msg == NSDepthMap::FeaturePipeParam::RESULT_SMOOTH_DEPTH ||
        msg == NSDepthMap::FeaturePipeParam::RESULT_FLUSH) {
      pEnqueData->m_depth_out.mDepthSucess = true;
      // send data to next nodes
      pDepthNode->handleResultData(pEnqueData->m_sfp_request, *pEnqueData);
      pEnqueData->m_sfp_request->mTimer.stopEnqueDepth();
      // tell one request call back
      // pDepthNode->decExtThreadDependency();
      // set depth out flag to true
      pEnqueData->m_target_bit_set.set(eTARGET_DEPTH_READY);
    } else if (msg == NSDepthMap::FeaturePipeParam::RESULT_BUF_RELEASED_DEPTH) {
      // tell HelperNode buffers can be released
      pDepthNode->handleData(
          ID_DEPTH_TO_HELPER,
          HelperData(HelpReq(FeaturePipeParam::MSG_DEPTHUSAGE_DONE_DEPTH),
                     pEnqueData->m_sfp_request));
      // set buffer release flag to true
      pEnqueData->m_target_bit_set.set(eTARGET_BUFFER_RELEASE_DEPTH);
    } else if (msg == NSDepthMap::FeaturePipeParam::RESULT_BUF_RELEASED_FE) {
      // tell HelperNode buffers can be released
      pDepthNode->handleData(
          ID_DEPTH_TO_HELPER,
          HelperData(HelpReq(FeaturePipeParam::MSG_DEPTHUSAGE_DONE_FE),
                     pEnqueData->m_sfp_request));
      // set buffer release flag to true
      pEnqueData->m_target_bit_set.set(eTARGET_BUFFER_RELEASE_FE);
    } else if (msg == NSDepthMap::FeaturePipeParam::RESULT_EARLY_NOTIFY_P2A) {
      // notify MCNR start
      pDepthNode->handleData(
          ID_DEPTH_TO_P2G_A,
          ImgBufferData(pEnqueData->m_depth_out.mDMBGImg,
                        pEnqueData->m_sfp_request));
    }
    // remove the package when depth out flag and buffer release flag are set
    if (pEnqueData->m_target_bit_set.all()) {
      pDepthNode->m_depth_pack_map.erase(param.m_req_no);
      pEnqueData->m_sfp_request->mTimer.stopDepth();
    }
    MY_S_LOGDC(pEnqueData->m_sfp_request->mLog,
               "R:%u F:%u, state:%s, BitSet:%lx, MapSize:%zu",
               param.m_req_no, param.m_frame_no,
               NSDepthMap::FeaturePipeParam::toResultMsgStr(msg).c_str(),
               pEnqueData->m_target_bit_set.to_ulong(),
               pDepthNode->m_depth_pack_map.size());
  }  // end lock
}

void DepthNode::prepareBufferPool() {
  StereoHAL::ENUM_STEREO_SCENARIO bufScenario = m_hint.m_scenario;
  auto pSizePvder = IStereoSizeProvider::getInstance();
  // create DMBG/Depth BuferPool
  {
    MSize depthSize = MSize();
    Timer timer;
    char* bufferName = "";
    if (mPipeUsage.supportBokeh() || supportRefineBlurmap()) {
      depthSize = pSizePvder->getBufferSize(E_DMBG, bufScenario);
      bufferName = "fpipe.mDMBG";
    } else {
      bufferName = "fpipe.mDepthMap";
      if (m_hint.m_feature_mode ==
             NSDepthMap::IDepthMapPipe::FEATURE_MTK_AI_DEPTH) {
        depthSize = pSizePvder->getBufferSize(E_VAIDEPTH_DEPTHMAP, bufScenario);
      } else {
        depthSize = pSizePvder->getBufferSize(E_DEPTH_MAP, bufScenario);
      }
    }
    m_depth_map_pool = ImageBufferPool::create(
        BUFFER_CLIENT_NAME, bufferName, depthSize.w, depthSize.h,
        eImgFmt_Y8, ImageBufferPool::USAGE_HW_AND_SW);
    timer.start();
    m_depth_map_pool->allocate(BUFFER_POOL_SIZE);
    timer.stop();
    MY_LOGI("%s %s %d buf in %d ms", bufferName, STR_ALLOCATE,
             BUFFER_POOL_SIZE, timer.getElapsed());
  }

  // create DebugInk BuferPool
  {
    MSize debugSize = MSize();
    Timer timer;
    char* bufferName = "fpipe.depthDebug";
    auto debugInk = m_hint.m_debug_ink;
    if (debugInk > NSDepthMap::IDepthMapPipe::DEBUG_IMG_BLUR_MAP) {
      if (debugInk == NSDepthMap::IDepthMapPipe::DEBUG_IMG_DISPARITY) {
        if (bufScenario == StereoHAL::eSTEREO_SCENARIO_PREVIEW)
          debugSize = pSizePvder->getBufferSize(E_DMW, bufScenario);
        else
          debugSize =
              pSizePvder->getBufferSize(E_VAIDEPTH_DEPTHMAP, bufScenario);
      } else if (debugInk == NSDepthMap::IDepthMapPipe::DEBUG_IMG_CONFIDENCE) {
        debugSize = pSizePvder->getBufferSize(E_CFM_M, bufScenario);
      } else if (debugInk == NSDepthMap::IDepthMapPipe::DEBUG_IMG_NOC) {
        debugSize = pSizePvder->getBufferSize(E_NOC, bufScenario);
      }

      m_debug_img_pool = ImageBufferPool::create(
          BUFFER_CLIENT_NAME, bufferName, debugSize.w, debugSize.h, eImgFmt_Y8,
          ImageBufferPool::USAGE_HW_AND_SW);
      timer.start();
      m_debug_img_pool->allocate(BUFFER_POOL_SIZE);
      timer.stop();
      MY_LOGI("%s %s %d buf in %d ms", bufferName, STR_ALLOCATE,
              BUFFER_POOL_SIZE, timer.getElapsed());
    }
  }
}

}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam
