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

#define LOG_TAG "DepthMapPipe/Request"

#include "5.5/DepthMapRequest.h"

#include <list>
#include <memory>
#include <algorithm>

#include "mtkcam-core/feature/vsdof/providers/fefm_setting_provider/stereo_fefm_setting_provider.h"
#include "mtkcam-interfaces/def/common.h"
#include "mtkcam-interfaces/utils/metadata/IMetadata.h"
#include "mtkcam-interfaces/utils/metadata/client/mtk_metadata_tag.h"
#include "mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h"
#include "mtkcam-interfaces/feature/stereo/hal/stereo_aaa_info_provider.h"
#include "mtkcam-interfaces/feature/stereo/hal/stereo_setting_provider.h"

#include "5.5/utils/Log.h"
#include "5.5/DepthMapPipeNode.h"
#include "5.5/DepthMapPipeUtils.h"
#include "5.5/DepthMapPipeType.h"
#include "5.5/DepthMapPipeUsage.h"
#include "5.5/bufferPoolMgr/BaseBufferHandler.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_SFPIPE_DEPTH);

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace NSDepthMap {

uint64_t DepthMapRequest::s_serial_num = 0;

uint32_t reqNoGetter(const RequestPtr& pRequest) {
  return pRequest->getRequestNo();
}

uint32_t reqOrderGetter(const RequestPtr& pRequest) {
  return pRequest->getRequestOrder();
}

DepthMapRequest::DepthMapRequest(
        const std::shared_ptr<FeaturePipeParam>& extParam,
        const DepthMapPipeUsage& pipeUsage,
        const std::shared_ptr<BaseBufferHandler>& handler,
        const std::shared_ptr<BufferConfig>& bufferConfig,
        const std::shared_ptr<LoopBufferMgr>& loopMgr,
        const bool& isPowerSaving)
    : m_ext_param(extParam),
      m_req_no(extParam->m_req_no),
      m_frame_no(extParam->m_frame_no),
      m_master_id(extParam->m_master_id),
      m_slave_id(extParam->m_slave_id),
      m_pipe_usage(pipeUsage),
      m_buffer_handler(handler),
      m_n3d_stage(N3D_STAGE_GPU_WARPING),
      m_power_saving_flag(isPowerSaving) {
  // start overall timer when constructed
  m_timer.startOverall();
  s_serial_num++;

  // copy external meta data to internal meta first
  copyExtMetaData();

  // calculate path in light way
  calculatePath();

  // config request, bufferConfig, loopBufferMgr to the handler
  m_buffer_handler->configRequest(this);
  m_buffer_handler->configBaseBuffer(bufferConfig);
  m_buffer_handler->configLoopBufferMgr(loopMgr);
}

DepthMapRequest::~DepthMapRequest() {
  m_buffer_handler = nullptr;

  // stop overall timer when destructed
  m_timer.stopOverall();
  m_timer.markDepthDone();
  m_timer.showTotalSummary(m_req_no, isFEFMTrigger());
}

bool DepthMapRequest::calculatePath() {
  TRACE_FUNC_ENTER();
  bool ret = true;
  PathAttribute path(__decideFlowControl(),
                     __decideQueueDepth(),
                     __decideSkipDepth(),
                     __decideTriggerFEFM() || m_pipe_usage.isForceFEFMPath(),
                     __decideSmoothDepth(),
                     __decideMEAIDepth(),
                     __decideDpeP4(),
                     __decideRequestCBRule());
  m_path_hint = path;

  __registerExtBufferUser();

  // output string hint
  std::ostringstream oss;
  oss << "R:" << m_req_no << " F:" << m_frame_no
      << " Master(" << m_master_id << ")"
      << " Slave(" << m_slave_id << ")";

  oss << " Path["
      << " NeedFEFM(" << isFEFMTrigger() << ")"
      << " QueuedDepth(" << isQueuedDepth() << ")"
      << " SkipDepth(" << isSkipDepth() << ")"
      << " SmoothDepth(" << isSmoothDepth() << ")"
      << " PS(" << isPowerSaving() << ")"
      << " FullPack(" << isFullPack() << ")"
      << " MEAIDepth(" << isMEAIDepth() << ")"
      << " DPEP4(" << isDpeP4() << ")"
      << " Slant(" << isSlant() << ")"
      << " RotAngle(" << getModuleRot() << ")"
      << " FG(" << isFGFlow() << ")"
      << " BG(" << isBGFlow() << ")"
      << " ExtBufRel(" << isExtBufRelFlow() << ")"
      << "]";

  VSDOF_LOGD("%s", oss.str().c_str());

  TRACE_FUNC_EXIT();
  return ret;
}

bool DepthMapRequest::unRegisterExtBufferUser(DepthMapPipeNode* const user) {
  TRACE_FUNC_ENTER();
  bool ret = true;
  const auto nodeID = user->getNodeId();
  std::ostringstream oss;
  oss << "[User:" << onNodeIDToName(nodeID)
      << ", ReqNo:" << m_req_no;
  {
    const std::lock_guard<std::mutex> __l(m_ext_buf_lock);
    auto& bufMap = m_ext_buffer_registry;
    for (auto it = bufMap.cbegin(); it != bufMap.cend();) {
      if (it->first.first == nodeID) {
        it = bufMap.erase(it);
      } else {
        ++it;
      }
    }
    const auto extDepthUseCount = std::count_if(bufMap.begin(), bufMap.end(),
                                  [](const MapEntry& entry) {
                                    return entry.second == EXT_BUF_TYPE_DEPTH;
                                  });
    const auto extFEUseCount = std::count_if(bufMap.begin(), bufMap.end(),
                                  [](const MapEntry& entry) {
                                    return entry.second == EXT_BUF_TYPE_FE;
                                  });
    oss << ", extDepthUseCount:" << extDepthUseCount
        << ", extFEUseCount:" << extFEUseCount;
    oss << ", Depth:";
    if (!m_ext_buf_depth_released && !extDepthUseCount) {
      oss << " RELEASE_BUFFER_DEPTH, CB_TO_PIPE";
      user->handleData(DEPTHPIPE_BUF_RELEASED_DEPTH, getPtr());
      m_ext_buf_depth_released = true;
    } else {
      oss << " REGISTRY_NONE";
    }
    oss << ", FE:";
    if (!m_ext_buf_fe_released && !extFEUseCount) {
      oss << " RELEASE_BUFFER_FE, CB_TO_PIPE";
      user->handleData(DEPTHPIPE_BUF_RELEASED_FE, getPtr());
      m_ext_buf_fe_released = true;
    } else {
      oss << " REGISTRY_NONE";
    }
  }
  oss << "]";
  VSDOF_DEBUG("%s", oss.str().c_str());
  TRACE_FUNC_EXIT();
  return ret;
}

bool DepthMapRequest::launchExtCallback(
        const FeaturePipeParam::eResultMsg& msg) const {
  TRACE_FUNC_ENTER();
  bool ret = true;
  if (m_ext_param->m_pipe_cb != nullptr) {
    m_ext_param->m_pipe_cb(msg, *m_ext_param);
    VSDOF_LOGD("DEQ REQ#%u MSG:%s", m_req_no,
                FeaturePipeParam::toResultMsgStr(msg).c_str());
  }
  TRACE_FUNC_EXIT();
  return ret;
}

bool DepthMapRequest::getExtBuffer(const BufferID_T& id,
                                   mcam::IImageBuffer*& buffer,
                                   MRect& crop) const {
  TRACE_FUNC_ENTER();
  FeaturePipeParam::BufferTemplate data;
  bool ret = m_ext_param->getExtBufferTemplate(id, data);
  buffer = data.getBufferPtr();
  crop = data.getTgCrop();
  TRACE_FUNC_EXIT();
  return ret;
}

bool DepthMapRequest::getExtMeta(const BufferID_T& id,
                                 IMetadata*& meta) const {
  TRACE_FUNC_ENTER();
  bool ret = m_ext_param->getExtMetadata(id, meta);
  TRACE_FUNC_EXIT();
  return ret;
}

bool DepthMapRequest::isExtBuffer(const BufferID_T& id) const {
  TRACE_FUNC_ENTER();
  bool ret = m_ext_param->isExtBuffer(id);
  TRACE_FUNC_EXIT();
  return ret;
}

void DepthMapRequest::setDumpProperty(const uint32_t& start,
                                      const uint32_t& count,
                                      const bool& needNdd,
                                      const bool& allowDump) {
  m_need_dump = allowDump &&
                ( (m_req_no >= start && m_req_no < start + count) ||
                  isFEFMTrigger() );
  m_need_ndd_dump = needNdd && allowDump;
}

bool DepthMapRequest::needDump() const {
  return m_need_dump;
}

bool DepthMapRequest::needNddDump() const {
  return m_need_ndd_dump;
}

bool DepthMapRequest::dump(
          const DataID_T& dataID,
          const char* dataName,
          const NodeID_T& nodeID,
          const char* nodeName,
          TuningUtils::FILE_DUMP_NAMING_HINT* const dumpHint,
          const uint32_t& depthdelay) {
  return m_buffer_handler->dumpBuffer(m_req_no, dataID, dataName,
                                      nodeID, nodeName,
                                      dumpHint, depthdelay);
}

bool DepthMapRequest::dumpNdd(
          const DataID_T& dataID,
          const char* dataName,
          const NodeID_T& nodeID,
          const char* nodeName) {
  return m_buffer_handler->dumpNddBuffer(m_req_no, dataID, dataName,
                                         nodeID, nodeName,
                                         m_master_id, m_slave_id);
}

bool DepthMapRequest::__registerExtBufferUser() {
  TRACE_FUNC_ENTER();
  auto& registry = m_ext_buffer_registry;
  // default
  registry.emplace(std::make_pair(eDPETHMAP_PIPE_NODEID_ROOT, BID_INVALID),
                   EXT_BUF_TYPE_INVALID);
  // FE_M/S
  if (isFEFMTrigger()) {
    registry.emplace(std::make_pair(eDPETHMAP_PIPE_NODEID_FEFM,
                                    BID_ROOT_IN_FE1),
                   EXT_BUF_TYPE_FE);
    registry.emplace(std::make_pair(eDPETHMAP_PIPE_NODEID_FEFM,
                                    BID_ROOT_IN_FE2),
                   EXT_BUF_TYPE_FE);
  }
  // RectIn_M/S
  if (!isSkipDepth()) {
    // WPE
    registry.emplace(std::make_pair(eDPETHMAP_PIPE_NODEID_WPE,
                                    BID_ROOT_IN_DEPTH1),
                   EXT_BUF_TYPE_DEPTH);
    registry.emplace(std::make_pair(eDPETHMAP_PIPE_NODEID_WPE,
                                    BID_ROOT_IN_DEPTH2),
                   EXT_BUF_TYPE_DEPTH);
    // DVP
    if (m_pipe_usage.isHwHoleFilledMode()) {
      registry.emplace(std::make_pair(eDPETHMAP_PIPE_NODEID_DVP,
                                      BID_ROOT_IN_DEPTH1),
                       EXT_BUF_TYPE_DEPTH);
    }
    // GF
    if (m_pipe_usage.isGFOn()) {
      registry.emplace(std::make_pair(eDPETHMAP_PIPE_NODEID_GF,
                                      BID_ROOT_IN_DEPTH1),
                       EXT_BUF_TYPE_DEPTH);
      registry.emplace(std::make_pair(eDPETHMAP_PIPE_NODEID_GF,
                                      BID_ROOT_IN_DEPTH1_PRE),
                       EXT_BUF_TYPE_DEPTH);
    }
  }
  TRACE_FUNC_EXIT();
  return true;
}

bool DepthMapRequest::copyExtMetaData() {
  TRACE_FUNC_ENTER();
  bool ret = true;
  const auto pHandler = this->getBufferHandler();
  // copy MetaSet
  IMetadata* pInApp = nullptr;
  IMetadata* pInHal1 = nullptr;
  IMetadata* pInHal2 = nullptr;
  IMetadata* pOutApp = nullptr;
  IMetadata* pOutHal = nullptr;
  IMetadata* pP1InRet = nullptr;
  if (!this->getExtMeta(BID_META_IN_APP, pInApp) ||
      !this->getExtMeta(BID_META_IN_HAL_MAIN1, pInHal1) ||
      !this->getExtMeta(BID_META_IN_HAL_MAIN2, pInHal2) ||
      !this->getExtMeta(BID_META_OUT_APP, pOutApp) ||
      !this->getExtMeta(BID_META_OUT_HAL, pOutHal) ||
      !this->getExtMeta(BID_META_IN_P1_RETURN, pP1InRet)) {
    VSDOF_LOGE("Copy metadata Failed [AppIn:%p, HalIn1:%p, HalIn2:%p, "
               "AppOut:%p, HalOut:%p, P1RetIn:%p]",
               static_cast<void*>(pInApp),
               static_cast<void*>(pInHal1),
               static_cast<void*>(pInHal2),
               static_cast<void*>(pOutApp),
               static_cast<void*>(pOutHal),
               static_cast<void*>(pP1InRet));
    ret = false;
  } else {
    m_internal_meta.m_in_app = std::make_shared<IMetadata>(*pInApp);
    m_internal_meta.m_in_hal1 = std::make_shared<IMetadata>(*pInHal1);
    m_internal_meta.m_in_hal2 = std::make_shared<IMetadata>(*pInHal2);
    m_internal_meta.m_in_p1_ret = std::make_shared<IMetadata>(*pP1InRet);
    m_internal_meta.m_out_app = std::make_shared<IMetadata>(*pOutApp);
    m_internal_meta.m_out_hal = std::make_shared<IMetadata>(*pOutHal);
  }
  TRACE_FUNC_EXIT();
  return ret;
}

bool DepthMapRequest::onProcessDone(DepthMapPipeNode* const user) const {
  return m_buffer_handler->onProcessDone(user);
}

bool DepthMapRequest::flush() const {
  return m_buffer_handler->flush();
}

std::shared_ptr<BaseBufferHandler> DepthMapRequest::getBufferHandler() const {
  return m_buffer_handler;
}

DepthMapRequest::eFlowControl DepthMapRequest::__decideFlowControl() const {
  TRACE_FUNC_ENTER();
  DepthMapRequest::eFlowControl flowControl = FLOW_NORMAL;
  const int32_t& rotAngle = m_ext_param->m_module_rot;
  if (rotAngle != 0 && rotAngle != 180) {
    flowControl = FLOW_SLANT;
  }
  TRACE_FUNC_EXIT();
  return flowControl;
}

bool DepthMapRequest::__decideQueueDepth() const {
  TRACE_FUNC_ENTER();
  TRACE_FUNC_EXIT();
  return m_pipe_usage.isQueuedDepth();
}

bool DepthMapRequest::__decideSkipDepth() const {
  TRACE_FUNC_ENTER();
  bool ret = false;
  const uint32_t reqNo = m_req_no > 0 ? m_req_no - 1 : m_req_no;
  const size_t depthFre = m_pipe_usage.getDepthFrequency();
  if (!isFullPack()) {
    ret = true;
  } else if (m_pipe_usage.isDepthFreControl() &&
             (depthFre && (reqNo % depthFre != 0) &&
             !m_pipe_usage.isForceN3DPath())) {
    ret = true;
  }
  TRACE_FUNC_EXIT();
  return ret;
}

bool DepthMapRequest::__decideTriggerFEFM() const {
  TRACE_FUNC_ENTER();
  IMetadata *pHalIn1 = nullptr, *pHalIn2 = nullptr, *pAppIn = nullptr;
  bool ret = getExtMeta(BID_META_IN_HAL_MAIN1, pHalIn1) &&
             getExtMeta(BID_META_IN_HAL_MAIN2, pHalIn2) &&
             getExtMeta(BID_META_IN_APP, pAppIn);
  if (!ret) {
    VSDOF_LOGE("Cannot get external meta data!!! "
               "[reqNo:%u, frameNo:%u, main1(%u):%p, main2(%u):%p], appIn(%p)",
               m_req_no, m_frame_no,
               m_master_id, static_cast<void*>(pHalIn1),
               m_slave_id, static_cast<void*>(pHalIn2),
               static_cast<void*>(pAppIn));
    return ret;
  }
  // per-frame setMetadata to check if needFEFM or not
  const auto stereoInfoProvider =
      StereoHAL::IStereo3AInfoProvider::getInstance();
  if (!stereoInfoProvider->setMetadata(m_master_id, m_frame_no, pHalIn1)) {
    VSDOF_LOGE("Cannot set HalMetaIn1 to IStereo3AInfoProvider!");
    ret = false;
  }
  if (!stereoInfoProvider->setMetadata(m_slave_id, m_frame_no, pHalIn2)) {
    VSDOF_LOGE("Cannot set HalMetaIn2 to IStereo3AInfoProvider!");
    ret = false;
  }
  const auto pFeFm = StereoHAL::IStereoFeFmSettingProvider::getInstance();

  float zoomRatio = 1.0f;
  if (!tryGetMetadata<MFLOAT>(pAppIn, MTK_CONTROL_HAL_ZOOM_RATIO, zoomRatio)) {
    AEE_ASSERT("[N3DNode] Cannot find MTK_CONTROL_HAL_ZOOM_RATIO meta!");
  }
  StereoHAL::FeFmTriggerQueryParam query(
    StereoSettingProvider::getBasePreviewCropRatio(1.0f / zoomRatio),
    m_frame_no, m_frame_no);

  ret = pFeFm->isFeFmTrigger(query) && isFullPack();
  TRACE_FUNC_EXIT();
  return ret;
}

bool DepthMapRequest::__decideSmoothDepth() const {
  TRACE_FUNC_ENTER();
  bool ret = m_pipe_usage.isGFOn() && isPowerSaving();
  TRACE_FUNC_EXIT();
  return ret;
}

bool DepthMapRequest::__decideMEAIDepth() const {
  TRACE_FUNC_ENTER();
  bool ret = m_pipe_usage.isMEOn() && isFullPack();
  TRACE_FUNC_EXIT();
  return ret;
}

bool DepthMapRequest::__decideDpeP4() const {
  TRACE_FUNC_ENTER();
  bool ret = m_pipe_usage.isDpeP4On();
  TRACE_FUNC_EXIT();
  return ret;
}

DepthMapRequest::CBInfo DepthMapRequest::__decideRequestCBRule() const {
  TRACE_FUNC_ENTER();
  FeaturePipeParam::eResultMsg msg = FeaturePipeParam::RESULT_INVALID;
  std::bitset<WAIT_TOTAL> decision;
  decision.reset();

  // external buffer release flow always happened
  decision.set(WAIT_EXT_BUF_REL_DEPTH);
  decision.set(WAIT_EXT_BUF_REL_FE);

  const bool bQueueDepth = __decideQueueDepth();
  const bool bSkipDepth = __decideSkipDepth();
  const bool bSmoothDepth = __decideSmoothDepth();

  // Case 1: Normal Flow
  if (!bQueueDepth && !bSkipDepth && !bSmoothDepth) {
    decision.set(WAIT_BG_FLOW);
    msg = FeaturePipeParam::RESULT_DEPTH_READY;
  // Case 2: QueuedDepth Flow
  } else if (bQueueDepth && !bSkipDepth && !bSmoothDepth) {
    decision.set(WAIT_FG_FLOW);
    decision.set(WAIT_BG_FLOW);
    msg = FeaturePipeParam::RESULT_DEPTH_READY;
  // Case 3: SkipDepth Flow
  } else if (!bQueueDepth && bSkipDepth && !bSmoothDepth) {
    decision.set(WAIT_FG_FLOW);
    msg = FeaturePipeParam::RESULT_SKIP_DEPTH;
  // Case 4: SmoothDepth Flow
  } else if (!bQueueDepth && !bSkipDepth && bSmoothDepth) {
    decision.set(WAIT_BG_FLOW);
    msg = FeaturePipeParam::RESULT_SMOOTH_DEPTH;
  // Case 5: QueuedDepth + SkipDepth
  } else if (bQueueDepth && bSkipDepth && !bSmoothDepth) {
    decision.set(WAIT_FG_FLOW);
    msg = FeaturePipeParam::RESULT_SKIP_DEPTH;
  // Case 6: QueuedDepth + SmoothDepth
  } else if (bQueueDepth && !bSkipDepth && bSmoothDepth) {
    decision.set(WAIT_BG_FLOW);
    msg = FeaturePipeParam::RESULT_SMOOTH_DEPTH;
  // Case 7: SkipDepth + SmoothDepth (PS)
  } else if (!bQueueDepth && bSkipDepth && bSmoothDepth) {
    decision.set(WAIT_FG_FLOW);
    msg = FeaturePipeParam::RESULT_SKIP_DEPTH;
  } else {
    AEE_ASSERT("[%s] FATAL ERROR, Check SW Flow!!!", __FUNCTION__);
    return CBInfo();
  }

  CBInfo cbInfo(msg, decision);

  TRACE_FUNC_EXIT();
  return cbInfo;
}

}  // namespace NSDepthMap
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam
