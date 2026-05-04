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

#define LOG_TAG "DepthMapPipe/D_ME"

#include "6.0/nodes/MENode.h"

#include <memory>
#include <utility>

#include "6.0/utils/Log.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_SFPIPE_DEPTH);

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace NSDepthMap {

#define PIPE_CLASS_TAG "D_ME"

MENode::MENode(const char* name,
               const NodeID_T& nodeID,
               const PipeNodeConfigs& config)
    : CamNodeULogHandler(Utils::ULog::MOD_SFPIPE_DEPTH),
      DepthMapPipeNode(name, nodeID, config) {
  CAM_ULOGM_TAGLIFE("MENode::ctor");
  this->addWaitQueue(&m_request_queue);
  VSDOF_LOGI("ctor, this(%p)", this);
}

MENode::~MENode() {
  CAM_ULOGM_TAGLIFE("MENode::dtor");
  VSDOF_LOGI("dtor, this(%p)", this);
}

MBOOL MENode::onData(DataID id, const RequestPtr& data) {
  CAM_ULOGM_TAGLIFE("MENode::onData");
  TRACE_FUNC_ENTER();
  MBOOL ret = MTRUE;
  VSDOF_DEBUG("reqNo(%u) dataID(%s)", data->getRequestNo(), ID2Name(id));
  switch (id) {
    case ME_ENQUE:
      m_request_queue.enque(data);
      break;
    default:
      ret = MFALSE;
      break;
  }
  TRACE_FUNC_EXIT();
  return ret;
}

MBOOL MENode::onInit() {
  VSDOF_LOGI("+");
  VSDOF_LOGI("-");
  return MTRUE;
}

MBOOL MENode::onUninit() {
  VSDOF_LOGI("+");
  VSDOF_LOGI("-");
  return MTRUE;
}

MBOOL MENode::onThreadStart() {
  CAM_ULOGM_TAGLIFE("MENode::onThreadStart");
  VSDOF_LOGI("+");
  // apply idle prefer for ME enque
  setThreadSetting();
  // Counting Semaphore
  m_semaphore = std::make_shared<CountingSemaphore>(m_concurrent_users);

  // Callback function for ME client
  // NOTE: Must be light-way operation
  const std::function<void(P2G::MENotifyEvent)> fn_me_callback =
   [&](P2G::MENotifyEvent evt) {
    switch (evt.eType) {
      case P2G::ME_NOTIFY_WAIT_FINISH: {
        CAM_ULOGMI("[MENotifyEvent] MeProvider notify to stop!");
      } break;
      case P2G::ME_NOTIFY_UPDATE: {
        const uint32_t preFrameNo = evt.prevFrameNo;
        const uint32_t curFrameNo = evt.currFrameNo;

        std::ostringstream oss;
        oss << "[MENotifyEvent] "
            << "ME_NOTIFY_UPDATE["
            << "PreFrameNo:" << preFrameNo << " "
            << "CurFrameNo:" << curFrameNo << " ";
        // not current ME
        if (curFrameNo - preFrameNo != 1) {
          oss << "LatestMeMap";
        // current ME
        } else {
          oss << "CurMeMap";
        }
        m_semaphore->release();
        oss << "]";
        CAM_ULOGMD("%s", oss.str().c_str());
      } break;
      default:
        CAM_ULOGME("Undefined ME Event ERROR(%d)", evt.eType);
        break;
    }
  };
  // Create ME Client
  {
    CAM_ULOGM_TAGLIFE("MENode::registerME");
    m_me_client = P2G::MECli::createInstance(PIPE_CLASS_TAG,
                                           m_pipe_usage.getFakeMasterSensorID(),
                                           fn_me_callback);
    if (m_me_client == nullptr || !P2G::MECli::registerME(m_me_client)) {
      VSDOF_LOGE("MEClient:%p creation failed! Check MEProvider!!!",
                static_cast<void*>(m_me_client.get()));
      cleanUp();
      return MFALSE;
    }
  }
  // Create ImgStream instance
  {
    CAM_ULOGM_TAGLIFE("MENode::init ImgStream");
    m_imgstream = NSImgStream::IImgStream::createInstance(
      EIGHTCC(PIPE_CLASS_TAG));
    NSImgStream::ImgInitParam imgInitParam;
    imgInitParam.mMaxFps = m_pipe_usage.getReqFPS();
    imgInitParam.mPriority = m_pipe_usage.isStereoRecord()
                           ? NSImgStream::IMG_PRIORITY_RECORD
                           : NSImgStream::IMG_PRIORITY_PREVIEW;
    imgInitParam.mMaxNumOfInflightRequests =
                                  m_pipe_usage.getImgStreamMaxInflightReqNum();
    if (m_imgstream == nullptr || !m_imgstream->init(imgInitParam)) {
      VSDOF_LOGE("ImgStream create instance failed!");
      cleanUp();
      return MFALSE;
    }
  }
  VSDOF_LOGI("-");
  return MTRUE;
}

MBOOL MENode::onThreadStop() {
  CAM_ULOGM_TAGLIFE("MENode::onThreadStop");
  VSDOF_LOGI("+");
  cleanUp();
  VSDOF_LOGI("-");
  return MTRUE;
}

MBOOL MENode::onThreadLoop() {
  RequestPtr data;
  if (!waitAllQueue()) {
    return MFALSE;
  }
  if (!m_request_queue.deque(data)) {
    VSDOF_LOGE("request deque out of sync");
    return MFALSE;
  }

  TRACE_FUNC_ENTER();
  data->m_timer.startME();
  markNodeEnter(data);
  processME(data);
  TRACE_FUNC_EXIT();
  return MTRUE;
}

MVOID MENode::onFlush() {
  VSDOF_LOGI("+ extDep=%d", this->getExtThreadDependency());
  RequestPtr data;
  while (m_request_queue.deque(data)) {
    data->onProcessDone(this);
  }
  DepthMapPipeNode::onFlush();
  VSDOF_LOGI("-");
}

bool MENode::processME(const RequestPtr& data) {
  CAM_ULOGM_TAGLIFE("MENode::processME");
  TRACE_FUNC_ENTER();
  // acquire MeMap from MeProvider
  acquireMeMap(data);
  // rotate MeMap by RotateMMap Lib
  rotateMeMap(data);

  std::shared_ptr<T_Param> param = std::make_shared<T_Param>();
  bool ret = m_flow_option->buildImgParam(this->getNodeId(), data, *param);
  if (!this->isBypassMode() && !data->isPowerSaving()) {
    CookieStore* cookie = nullptr;
    cookie = new CookieStore(data, *this);
    debugImgParams(*param);
    ret &= enqueFeatureStream(param, cookie);
  } else {
    handleResultData(data);
  }
  TRACE_FUNC_EXIT();
  return ret;
}

bool MENode::acquireMeMap(const RequestPtr& data) {
  CAM_ULOGM_TAGLIFE("MENode::acquireMeMap");
  TRACE_FUNC_ENTER();
  bool ret = true;
  const auto handler = data->getBufferHandler();
  const auto requestNo = data->getRequestNo();
  const auto user = this->getNodeId();
  P2G::MEResult meResult;
  {
    data->m_timer.startMEAcquireMap();
    // waiting for ME is acquired
    m_semaphore->acquire();
    // lifecycle of MeMap will be hold until release is called
    meResult = m_me_client->acquire();
    data->m_timer.stopMEAcquireMap();
  }
  // ME L0 size
  const MSize meL0Size = meResult.mME_L0_Size;
  // ME WMap precision
  const int32_t meWMapPrecision = 32;
  //
  mcam::IImageBuffer* pExtMeMap = meResult.pME_MMAP;
  mcam::IImageBuffer* pIntMeMap = nullptr;
  handler->requestBuffer(user, BID_ME_IN_WARPMAP, pIntMeMap);
  if (pExtMeMap == nullptr || pIntMeMap == nullptr) {
    VSDOF_LOGE("pExtMeMap:%p, pIntMeMap:%p",
               static_cast<void*>(pExtMeMap), static_cast<void*>(pIntMeMap));
    return false;
  }
  // set internal MeMap image size
  const MSize szMeMap = pExtMeMap->getImgSize();
  pIntMeMap->setExtParam(szMeMap);
  // buffer address by plane
  uint8_t* pSrcX = reinterpret_cast<uint8_t*>(pExtMeMap->getBufVA(0));
  uint8_t* pSrcY = reinterpret_cast<uint8_t*>(pExtMeMap->getBufVA(1));
  uint8_t* pDstX = reinterpret_cast<uint8_t*>(pIntMeMap->getBufVA(0));
  uint8_t* pDstY = reinterpret_cast<uint8_t*>(pIntMeMap->getBufVA(1));
  // stride
  const size_t srcStrideX = pExtMeMap->getBufStridesInPixel(0);
  const size_t srcStrideY = pExtMeMap->getBufStridesInPixel(1);
  const size_t dstStrideX = pIntMeMap->getBufStridesInPixel(0);
  const size_t dstStrideY = pIntMeMap->getBufStridesInPixel(1);

  auto CopyBufferByPlane = [&](uint8_t* __pSrc, uint8_t*& __pDst,
                               const size_t __srcStride,
                               const size_t __dstStride) {
    for (size_t row = 0; row < szMeMap.h; row++) {
      ::memcpy(__pDst, __pSrc, szMeMap.w);
      __pDst += __dstStride;
      __pSrc += __srcStride;
    }
  };
  // copy x plane
  CopyBufferByPlane(pSrcX, pDstX, srcStrideX, dstStrideX);
  // copy y plane
  CopyBufferByPlane(pSrcY, pDstY, srcStrideY, dstStrideY);

  std::ostringstream oss;
  oss << "MeMapSize:" << szMeMap.w << "x" << szMeMap.h << " "
      << "MeL0Size:" << meL0Size.w << "x" << meL0Size.h << " "
      << "pExtMeMap:" << pExtMeMap << " pIntMeMap:" << pIntMeMap << " "
      << "srcStrideX:" << srcStrideX << " srcStrideY:" << srcStrideY << " "
      << "dstStrideX:" << dstStrideX << " dstStrideY:" << dstStrideY << " ";

  // User must release MeResult
  {
    m_me_client->release(meResult);
  }

  // Calculate Power Saving
  bool powerSavingFlag = false;
  bool overrideFlag = false;
  {
    // Only ps debug mode will per-frame Get/Set prop
    if (m_pipe_usage.isForcePSDebug()) {
      overrideFlag = GETPROP("vendor.debug.DepthPipe.forceps.enable", 0) == 1
                       ? true : false;
      SETPROP("vendor.debug.DepthPipe.forceps.enable", "0");
    }
    // TODO(MTK): add threshold tuning value to StereoTuningProvider
    const auto pProvider = IStereoSizeProvider::getInstance();
    auto scen = m_pipe_usage.getStereoScenario();
    const MSize imgContentSize = pProvider->getBufferSize(E_RECT_IN_M, scen);

    data->m_timer.startMEPowerSaving();
    AlgoSWUtil::PSInfo info(pIntMeMap,
                            meL0Size,
                            pIntMeMap->getImgSize(),
                            pIntMeMap->getBufStridesInPixel(0),
                            meWMapPrecision,
                            imgContentSize,
                            0, 0, 0, 0);
    powerSavingFlag = AlgoSWUtil::runPowerSaving(info);
    if (powerSavingFlag || overrideFlag) {
      this->handleData(NOTIFY_PS_EVENT, data);
    }
    data->m_timer.stopMEPowerSaving();
  }
  oss << "PS Result:" << powerSavingFlag;

  VSDOF_DEBUG("%s", oss.str().c_str());

  TRACE_FUNC_EXIT();
  return ret;
}

bool MENode::rotateMeMap(const RequestPtr& data) {
  CAM_ULOGM_TAGLIFE("MENode::rotateMeMap");
  bool ret = true;
  TRACE_FUNC_ENTER();
  const auto user = this->getNodeId();
  const auto handler = data->getBufferHandler();
  mcam::IImageBuffer* pMeMap = nullptr;
  mcam::IImageBuffer* pRotMeMap_MVY = nullptr;
  mcam::IImageBuffer* pRotMeMap_Depth = nullptr;
  handler->getEnqueBuffer(user, BID_ME_IN_WARPMAP, pMeMap);
  handler->requestBuffer(user, BID_ME_ROT_WARPMAP_MV_Y, pRotMeMap_MVY);
  handler->requestBuffer(user, BID_ME_ROT_WARPMAP_DLDEPTH_DEPTHMAP,
                         pRotMeMap_Depth);
  if (pMeMap == nullptr ||
      pRotMeMap_MVY == nullptr ||
      pRotMeMap_Depth == nullptr) {
    VSDOF_LOGE("pMeMap:%p, pRotMeMap_MVY:%p, pRotMeMap_Depth:%p",
                static_cast<void*>(pMeMap),
                static_cast<void*>(pRotMeMap_MVY),
                static_cast<void*>(pRotMeMap_Depth));
    return false;
  }

  auto RunMMRotate = [&](mcam::IImageBuffer* __pMMap,
                         mcam::IImageBuffer* __pRotMMap,
                         const int32_t __rotAngle,
                         const StereoHAL::StereoArea __imgArea) -> void {
    AlgoSWUtil::MMRotInfo info(__pMMap, __pRotMMap, __rotAngle, __imgArea);
    if (!AlgoSWUtil::runMMRotate(info)) {
      AEE_ASSERT("runMMRotate Failed");
      return;
    }
  };
  {
    const auto rotAngle = data->getModuleRot();
    const auto pProvider = IStereoSizeProvider::getInstance();
    const auto scen = m_pipe_usage.getStereoScenario();
    auto szMeMap = pProvider->getBufferSize(E_ME_WARP_MAP, scen);
    auto szMV_Y = pProvider->getBufferSize(E_MV_Y, scen);
    auto szDLDepth = pProvider->getBufferSize(E_VAIDEPTH_DEPTHMAP, scen);
    data->m_timer.startMERotateMap();
    {
      CAM_ULOGM_TAGLIFE("MENode::runMMRotate::MV_Y");
      RunMMRotate(pMeMap, pRotMeMap_MVY, rotAngle, szMV_Y);
    }
    {
      CAM_ULOGM_TAGLIFE("MENode::runMMRotate::Depth");
      pRotMeMap_Depth->setExtParam(szDLDepth / 2);
      RunMMRotate(pMeMap, pRotMeMap_Depth, rotAngle, szDLDepth);
    }
    data->m_timer.stopMERotateMap();
  }
  TRACE_FUNC_EXIT();
  return ret;
}

bool MENode::enqueFeatureStream(std::shared_ptr<T_Param>& param,
                                CookieStore* cookie) {
  TRACE_FUNC_ENTER();
  RequestPtr data = cookie->mReq;
  bool ret = true;
  // callback
  param->mpfnCB = &onImgStreamCB;
  param->mpCookie = reinterpret_cast<void*>(cookie);
  // enque
  {
    CAM_ULOGM_TAGLIFE("MENode::enqueFeatureStream");
    VSDOF_LOGD("ReqNo(%u) enque start", data->getRequestNo());
    data->m_timer.startMEDrv();
    this->incExtThreadDependency();
    // handles ImgParam lifecycle to ImgStream
    ret = m_imgstream->enque(std::move(param));
  }
  // error handling
  if (!ret) {
    AEE_ASSERT("[MENode] ImgStream enque failed");
    return ret;
  }
  TRACE_FUNC_EXIT();
  return ret;
}

void MENode::onImgStreamCB(const std::shared_ptr<const T_Param> param) {
  TRACE_FUNC_ENTER();
  CookieStore* cookie = reinterpret_cast<CookieStore*>(param->mpCookie);
  class MENode& user = reinterpret_cast<class MENode&>(cookie->mNode);
  RequestPtr data = cookie->mReq;
  delete cookie;
  data->m_timer.stopMEDrv();
  VSDOF_LOGD("ReqNo(%u) callback done in %d ms, T_Param ref count=%ld",
             data->getRequestNo(), data->m_timer.getElapsedMEDrv(),
             param.use_count());
  user.handleResultData(data);
  user.decExtThreadDependency();
  // lifecycel of T_Param ends here!!!
  TRACE_FUNC_EXIT();
}

void MENode::handleResultData(const RequestPtr& data) {
  CAM_ULOGM_TAGLIFE("MENode::handleResultData");
  TRACE_FUNC_ENTER();
  // stop overall timer
  data->m_timer.stopME();
  markNodeExit(data);
  // check flush status
  if (!mpNodeSignal->getStatus(NodeSignal::STATUS_IN_FLUSH)) {
    // config buffer to next node
    configureToNext(data);
  }
  // request done section
  data->onProcessDone(this);
  TRACE_FUNC_EXIT();
}

void MENode::configureToNext(const RequestPtr& data) {
  TRACE_FUNC_ENTER();
  // NDD dump before handleData to avoid timing issue
  this->handleNddDump(TO_DUMP_NDD_ME, data);

  const auto srcUser = this->getNodeId();
  const auto dstUser = eDPETHMAP_PIPE_NODEID_DLDEPTH;
  const auto handler = data->getBufferHandler();

  mcam::IImageBuffer* pWarpPreMV_Y = nullptr;
  mcam::IImageBuffer* pWarpPreDepth = nullptr;
  if (handler->getEnqueBuffer(srcUser, BID_ME_OUT_MV_Y_PRE, pWarpPreMV_Y)) {
    pWarpPreMV_Y->syncCache(mcam::eCACHECTRL_INVALID);
  }
  if (handler->getEnqueBuffer(srcUser, BID_ME_OUT_DLDEPTH_DEPTHMAP_PRE,
                              pWarpPreDepth)) {
    pWarpPreDepth->syncCache(mcam::eCACHECTRL_INVALID);
  }
  handler->configOutBuffer(srcUser, BID_ME_OUT_MV_Y_PRE, dstUser);
  handler->configOutBuffer(srcUser, BID_ME_OUT_DLDEPTH_DEPTHMAP_PRE, dstUser);

  this->handleDataAndDump(ME_TO_DLDEPTH_WARP_PRE, data);
  TRACE_FUNC_EXIT();
}

void MENode::cleanUp() {
  VSDOF_LOGI("+");
  if (m_imgstream != nullptr) {
    CAM_ULOGM_TAGLIFE("MENode::uninit ImgStream");
    m_imgstream->uninit();
    m_imgstream = nullptr;
  }
  m_semaphore = nullptr;
  if (m_me_client != nullptr) {
    CAM_ULOGM_TAGLIFE("MENode::unregisterME");
    P2G::MECli::unregisterME(m_me_client);
    m_me_client = nullptr;
  }
  VSDOF_LOGI("-");
}

}  // namespace NSDepthMap
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam
