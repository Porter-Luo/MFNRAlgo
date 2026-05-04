/* Copyright Statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein
 * is confidential and proprietary to MediaTek Inc. and/or its licensors.
 * Without the prior written permission of MediaTek inc. and/or its licensors,
 * any reproduction, modification, use or disclosure of MediaTek Software,
 * and information contained herein, in whole or in part, shall be strictly
 * prohibited.
 *
 * MediaTek Inc. (C) 2020. All rights reserved.
 *
 * BY OPENING THIS FILE, RECEIVER HEREBY UNEQUIVOCALLY ACKNOWLEDGES AND AGREES
 * THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK SOFTWARE")
 * RECEIVED FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO RECEIVER ON
 * AN "AS-IS" BASIS ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL WARRANTIES,
 * EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE IMPLIED WARRANTIES OF
 * MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE OR NONINFRINGEMENT.
 * NEITHER DOES MEDIATEK PROVIDE ANY WARRANTY WHATSOEVER WITH RESPECT TO THE
 * SOFTWARE OF ANY THIRD PARTY WHICH MAY BE USED BY, INCORPORATED IN, OR
 * SUPPLIED WITH THE MEDIATEK SOFTWARE, AND RECEIVER AGREES TO LOOK ONLY TO SUCH
 * THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO. RECEIVER EXPRESSLY
 * ACKNOWLEDGES THAT IT IS RECEIVER'S SOLE RESPONSIBILITY TO OBTAIN FROM ANY
 * THIRD PARTY ALL PROPER LICENSES CONTAINED IN MEDIATEK SOFTWARE. MEDIATEK
 * SHALL ALSO NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE RELEASES MADE TO
 * RECEIVER'S SPECIFICATION OR TO CONFORM TO A PARTICULAR STANDARD OR OPEN
 * FORUM. RECEIVER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND
 * CUMULATIVE LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER
 * WILL BE, AT MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT
 * ISSUE, OR REFUND ANY SOFTWARE LICENSE FEES OR SERVICE CHARGE PAID BY RECEIVER
 * TO MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 * The following software/firmware and/or related documentation ("MediaTek
 * Software") have been modified by MediaTek Inc. All revisions are subject to
 * any receiver's applicable license agreements with MediaTek Inc.
 */

#include "nodes/vrpP2ANode.h"

#include <faces.h>  // for MtkCameraFaceMetadata

#include <memory>
#include <utility>
#include <vector>
#include <string>
#include <map>

/* ULOG usage */
#define LOG_TAG "VRP-P2ANODE"
#include "../inc/utils/VrpLog.h"
#include "../inc/utils/VrpTrace.h"
#include "../inc/utils/VrpSyncControl.h"
// #include "mtkcam-interfaces/utils/std/ULog.h"
CAM_ULOG_DECLARE_MODULE_ID(MOD_VRP_P2A);

#include "mtkcam-core/hw/imgstream/IImgStreamDef.h"

#include "mtkcam-interfaces/utils/metadata/IMetadata.h"
#include "mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h"
#include "mtkcam-interfaces/thirdparty/mtk/mtk_streaming_feature_type.h"
#include "mtkcam-interfaces/feature/utils/MTKFeatureMapper.h"
#include "mtkcam-interfaces/coredev/types.h"
#include "mtkcam-interfaces/utils/ndd/ndd_autogen_def.h"
#include "tuning_mapping/cam_idx_struct_ext.h"


using NSCam::v3::CoreDev::CoreDevType;
using NSCam::TuningUtils::eCoreEngineInfo;

#define P2A_LOGI(fmt, ...) LOGI("(vrp%d) " fmt, mUserId.second, ##__VA_ARGS__)
#define P2A_LOGD(fmt, ...) LOGD("(vrp%d) " fmt, mUserId.second, ##__VA_ARGS__)
#define P2A_LOGD2(fmt, ...) LOGD2("(vrp%d) " fmt, mUserId.second, ##__VA_ARGS__)
#define P2A_LOGW(fmt, ...) LOGW("(vrp%d) " fmt, mUserId.second, ##__VA_ARGS__)
#define P2A_LOGE(fmt, ...) LOGE("(vrp%d) " fmt, mUserId.second, ##__VA_ARGS__)

namespace NSCam {
namespace Vrp {

#define MAX_INFLIGHT_REQ_ME 3
#define MAX_INFLIGHT_REQ_DS 6
#define MAX_INFLIGHT_REQ_DIP 6

#define CUSTOM_HINT_PASS1 0x1002
#define CUSTOM_HINT_PASS2 0x1003

std::atomic<uint64_t> vrpP2ANode::InflightQueue::mUniqueId = 1;
int vrpP2ANode::UserIdPool::count = 0;
std::map<int, std::vector<VrpUserId>> vrpP2ANode::UserIdPool::userIdMap;

static inline string toString(mcam::IImageBuffer* imgBuf, char* name) {
  std::stringstream ss;
  ss << name << "(0x" << std::hex << imgBuf << std::dec
     << ", s:" << imgBuf->getImgSize().w << "x"
     << imgBuf->getImgSize().h << "/"
     << imgBuf->getBufStridesInBytes(0)
     << ", f:" << imgBuf->getImgFormat()
     << ", d:" << imgBuf->getColorSpace() << ") ";
  return ss.str();
}

inline static
GroupSync
makeGroupSync(int32_t priority,
  std::shared_ptr<VrpSyncControl::SyncHandle> handle) {
  auto prev = handle->mPrev;
  auto curr = handle->mCurr;
  if (priority == 0) {
    LOGD("preview : handle(%p), prev.mR(%p), curr.mP(%p)",
      handle.get(), prev.mR.get(), curr.mP.get());
    return GroupSync(prev.mR, curr.mP);
  } else if (priority == 1) {
    LOGD("record : handle(%p), curr.mP(%p), curr.mR(%p)",
      handle.get(), curr.mP.get(), curr.mR.get());
    return GroupSync(curr.mP, curr.mR);
  } else {
    return GroupSync();
  }
}

vrpP2ANode::vrpP2ANode() {
  MUINT32 logLevel =
    NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.mtkcam.p2.log", 0);
  mLog = NSCam::Feature::makeLogger("", "VRP", logLevel);

  mForceDsMode = NSCam::Utils::Properties::property_get_int32(
                  "vendor.debug.vrp.mcnr.dsmode", 0);

  mForceLayer = NSCam::Utils::Properties::property_get_int32(
                  "vendor.debug.vrp.mcnr.layer", 0);

  mForcePFT = NSCam::Utils::Properties::property_get_int32(
                "vendor.debug.mcnr.force.pft", -1);

  mInkMode = NSCam::Utils::Properties::property_get_int32(
                "vendor.debug.vrp.mcnr.inkmode", -1);

  mUseZoomFlow =
    NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.camera.vrp.zoom", 1);

  mForceHWMM = NSCam::Utils::Properties::property_get_int32(
                "vendor.debug.camera.vrp.hwmm", -1);

  mForceCost = NSCam::Utils::Properties::property_get_int32(
                          "vendor.debug.vrp.force.cost", 1);

  mForceCostThreshold = NSCam::Utils::Properties::property_get_int32(
                          "vendor.debug.vrp.force.cost.threshold", -1);
  mForceCostInterval0 = NSCam::Utils::Properties::property_get_int32(
                          "vendor.debug.vrp.force.cost.interval0", -1);
  mForceCostInterval1 = NSCam::Utils::Properties::property_get_int32(
                          "vendor.debug.vrp.force.cost.interval1", -1);
  mForceCostInterval2 = NSCam::Utils::Properties::property_get_int32(
                          "vendor.debug.vrp.force.cost.interval2", -1);

  mDebugPass = NSCam::Utils::Properties::property_get_int32(
                          "vendor.debug.vrp.debug.pass", 0);

  uint32_t dipVer = 0;
  if (!IImgStream::queryImgsysInfo(IMG_SYS_INFO_DIPVERSION, dipVer)) {
    LOGE("query dip version failed");
  }
  mIspVer = (dipVer == NSImgStream::IMG_DIP_HW_VERSION_70) ? 70 :
            (dipVer == NSImgStream::IMG_DIP_HW_VERSION_71) ? 71 :
            (dipVer == NSImgStream::IMG_DIP_HW_VERSION_7S) ? 75 :
            0;
}

vrpP2ANode::vrpP2ANode(const ResultCb_T& cb) : vrpP2ANode() {
  mOnResultCb = cb;
}

vrpP2ANode::vrpP2ANode(ResultCb_T&& cb) : vrpP2ANode() {
  mOnResultCb = std::move(cb);
}

vrpP2ANode::~vrpP2ANode() {
  UserIdPool::getUserIdPool().putUserId(mSensorId, mUserId);
}

int vrpP2ANode::init(const std::shared_ptr<Vrp::Config>& cfg) {
  FUNCTION_TRACE();
  int err = 0;
  getDumpCtrl();

  mConfig = cfg;
  auto configYuvMcnr = static_cast<ConfigYuvMcnr*>(cfg.get());
  mIsHdr10 = (configYuvMcnr->outputMain)?
                hdr10::isHdrStandard(
                  configYuvMcnr->outputMain->getDynamicRangeProfile()) :
                false;
  mSensorId = configYuvMcnr->masterId;
  mUserId = std::move(UserIdPool::getUserIdPool().getUserId(mSensorId));
  mNDD = NSCam::TuningUtils::INdd::getInstance();
  if (mNDD == nullptr) {
    P2A_LOGE("get NDD instance failed");
  }
  mEnableNDD = mNDD && mNDD->is_enable_ndd();

  auto odt = NSCam::TuningUtils::IOdtUtils::getInstance(mSensorId);
  mEnableODT = odt && odt->is_enable();


  for (size_t i = 0; i < NUM_OF_PHASE; ++i) {
    char userName[8] = {};
    SPRINT(userName, sizeof(userName), "vrp%zu_%d", i, mUserId.second);
    mvpImgStream[i] = IImgStream::createInstance(EIGHTCC(userName));
  }

  char p2gUser[8] = {};
  SPRINT(p2gUser, sizeof(p2gUser), "vrp%d", mUserId.second);
  // create mP2GMgr
  mP2GMgr = IP2GMgr::createInstance(p2gUser);
  if (cc_unlikely(mP2GMgr == nullptr)) {
    P2A_LOGE("create IP2GMgr failed");
    return err;
  }

  err = initImgStream(cfg);
  if (cc_unlikely(err != E_OK))
    return err;

  err = configP2G(cfg);

  initBufferPool(cfg);

  mDrawUtil.setEnable(isEnableDraw());

  return err;
}

int vrpP2ANode::uninit() {
  FUNCTION_TRACE();
  int err = 0;
  P2A_LOGD("uninit");
  {
    FUNCTION_TRACE_NAME("ImgStream uninit");
    for (size_t i = 0; i < NUM_OF_PHASE; ++i) {
      err = (mvpImgStream[i]->uninit()) ? E_OK : E_UNKNOW_ERROR;
      if (cc_unlikely(err != E_OK))
        P2A_LOGE("ImgStream uninit failed");
    }
  }

  {
    FUNCTION_TRACE_NAME("P2G uninit");
    mP2GMgr->uninit();
  }

  uninitBufferPool();

  return err;
}

int vrpP2ANode::startPhaseThreads() {
  FUNCTION_TRACE();
  mInflightQueue.reopen();

  P2A_LOGD2("start thread(s) [+]");
  for (size_t i = 0; i < mP2GMgr->getNumPhase(); ++i) {
    char queueName[80] = {0};
    SPRINT(queueName, sizeof(queueName), "VRP-%s", phaseToName(i));

    mPhaseQueue[i] = CTM::CentralTaskMgr::createQueue(
                        CTM::CentralTaskMgr::QueueParam(
                          std::string(queueName), CTM::kGlobalSerial));
    mPostCbTaskQueue[i] = CTM::CentralTaskMgr::createQueue(
                            CTM::CentralTaskMgr::QueueParam(
                              std::string(queueName) + "-PostCb",
                              CTM::kGlobalSerial));
  }
  P2A_LOGD2("start thread(s) [-]");
  return E_OK;
}

int vrpP2ANode::stopPhaseThreads() {
  FUNCTION_TRACE();
  // wait all inflight requests finished first
  P2A_LOGI("wait inflight requests done [+]");
  mInflightQueue.close();
  P2A_LOGI("wait inflight requests done [-]");

  return E_OK;
}

int vrpP2ANode::flush() {
  FUNCTION_TRACE();
  // wait all inflight requests finished first
  P2A_LOGI("flush inflight requests[+]");
  mInflightQueue.flush();
  mNeedReset = true;
  P2A_LOGI("flush inflight requests[-]");

  return E_OK;
}

int vrpP2ANode::initImgStream(const std::shared_ptr<Vrp::Config>& cfg) {
  NSImgStream::ImgInitParam initParam;
  ConfigYuvMcnr* mcnrCfg = static_cast<ConfigYuvMcnr*>(cfg.get());

  int32_t maxW = 0, maxH = 0;
  for (auto& [sensorId, stream] : mcnrCfg->mInStreamMap) {
    switch (mcnrCfg->fid) {
    case FID_HWME:
    case FID_PURE_HWME:
      maxW = (stream.inputStat0->getImgSize().w > maxW) ?
                stream.inputStat0->getImgSize().w : maxW;
      maxH = (stream.inputStat0->getImgSize().h > maxH) ?
                stream.inputStat0->getImgSize().h : maxH;
      break;
    default:
      maxW = (stream.inputMain->getImgSize().w > maxW) ?
                stream.inputMain->getImgSize().w : maxW;
      maxH = (stream.inputMain->getImgSize().h > maxH) ?
                stream.inputMain->getImgSize().h : maxH;
      break;
    }
  }

  mMaxInSize = MSize(maxW, maxH);
  // low latency need to use the highest dvfs level
  initParam.mMaxFps = mcnrCfg->fps;
  initParam.mMaxInOutWidth = mMaxInSize.w;
  initParam.mMaxInOutHeight = mMaxInSize.h;
  constexpr int64_t stream_priority[] =
    { NSImgStream::IMG_PRIORITY_DEFAULT,
      NSImgStream::IMG_PRIORITY_PREVIEW,
      NSImgStream::IMG_PRIORITY_RECORD,
      NSImgStream::IMG_PRIORITY_AUX_1,
      NSImgStream::IMG_PRIORITY_AUX_2
    };
  initParam.mPriority =
    (mcnrCfg->priority == -1) ?
    NSImgStream::IMG_PRIORITY_PREVIEW :
    static_cast<NSImgStream::IMG_PRIORITY>(stream_priority[mcnrCfg->priority]);
  {
    FUNCTION_TRACE_NAME("ImgStream init");
    int maxInflightReqNum = 0;
    for (size_t i = 0; i < NUM_OF_PHASE; ++i) {
      switch (i) {
        case PHASE_P2A: {
          bool needGenP1F1 =
            (mcnrCfg->mInStreamMap[mcnrCfg->masterId].inputScaled0 == nullptr);
          maxInflightReqNum = (needGenP1F1) ? 1 : 0;
          break;
        }
        case PHASE_ME: {
          maxInflightReqNum = MAX_INFLIGHT_REQ_ME;
          break;
        }
        case PHASE_DS: {
          maxInflightReqNum = MAX_INFLIGHT_REQ_DS;
          break;
        }
        case PHASE_DIP: {
          maxInflightReqNum = MAX_INFLIGHT_REQ_DIP;
          break;
        }
      }
      initParam.mMaxNumOfInflightRequests = maxInflightReqNum;
      if (!mvpImgStream[i]->init(initParam)) {
        P2A_LOGE("ImgStream init failed");
        return -E_UNKNOW_ERROR;
      }
    }
  }

  return E_OK;
}

int vrpP2ANode::configP2G(const std::shared_ptr<Vrp::Config>& cfg) {
  FUNCTION_TRACE();
  if (cc_unlikely(mP2GMgr == nullptr)) {
    P2A_LOGE("cannot config P2G due to no P2GMgr instance(%p)", mP2GMgr.get());
    return -E_UNKNOW_ERROR;
  }

  mP2GMgrConfig = std::make_shared<IP2GMgr::Config>();
  if (cc_unlikely(mP2GMgrConfig == nullptr)) {
    P2A_LOGE("cannot config P2G due to allocate mP2GMgrConfig failed");
    return -E_UNKNOW_ERROR;
  }

  *mP2GMgrConfig = makeConfig(cfg);
  {
    FUNCTION_TRACE_NAME("P2G init");
    if (!mP2GMgr->init(*mP2GMgrConfig.get())) {
      P2A_LOGE("P2G init failed");
      return -E_UNKNOW_ERROR;
    }
  }

  // create loop data
  // P2G init must be called before allocate
  {
    FUNCTION_TRACE_NAME("P2G prepare buffer");
    mP2GMgr->allocate(IP2GMgr::OUT_BUFFER);
    mP2GMgr->allocate(IP2GMgr::WORK_BUFFER);
    mLoopData = mP2GMgr->makeInitLoopData();
  }

  return E_OK;  // TODO(Peter): should check error code from IP2GMgr::init
}

void vrpP2ANode::initBufferPool(const std::shared_ptr<Vrp::Config>& cfg) {
  if (mIsHdr10) {
    mTccsoBufferPool = NSCamFeature::NSFeaturePipe::ImageBufferPool::create(
                          "VRP", "vrp.tccso"
                          , MSize(108*sizeof(int32_t), 1), NSCam::eImgFmt_Y8,
                          (mcam::eBUFFER_USAGE_HW_CAMERA_READWRITE |
                           mcam::eBUFFER_USAGE_SW_MASK));
    mTccsoBufferPool->allocate(10);
  }
}

void vrpP2ANode::uninitBufferPool() {
  if (mTccsoBufferPool) {
    NSCamFeature::NSFeaturePipe::ImageBufferPool::destroy(mTccsoBufferPool);
  }
}

int vrpP2ANode::runP2(std::shared_ptr<Request> req) {
  char naming[80] = {0};
  SPRINT(naming, sizeof(naming), "VRP-Request-cam%d-%d|%d|request:%d",
    mSensorId, mUserId.second, req->requestId, req->requestId);
  FUNCTION_TRACE_ASYNC_BEGIN(naming, req->requestId);
  FUNCTION_TRACE();
  // to run P2 operations, P2GMgr must be here.

  P2A_LOGI("requestNo %d +", req->requestId);
  if (cc_unlikely(mP2GMgr == nullptr)) {
    P2A_LOGE("cannot runP2 due to no P2GMgr(%p)", mP2GMgr.get());
    return -E_UNKNOW_ERROR;
  }

  std::shared_ptr<NodeRequest> nodeRequest =
      std::make_shared<NodeRequest>(std::move(req));

  std::vector<P2G_IO> groupIO;
  PathTable pathTable;

  groupIO.emplace_back(makeIO(nodeRequest));
  {
    FUNCTION_TRACE_F_BEGIN("VRP-calcPath-cam%d-%d", mSensorId, mUserId.second);
    pathTable = mP2GMgr->calcPath(groupIO);
    FUNCTION_TRACE_F_END()
  }
  size_t phase_cnt = pathTable.mPaths.size();
  nodeRequest->setPathTable(std::move(pathTable));

  auto b = mInflightQueue.fly(nodeRequest);
  if (cc_unlikely(b == false)) {
    P2A_LOGE("InflightQueue has been closed, shouldn't enque request");
    return -E_INVALID_STATE;
  }
  for (int i = 1; i < phase_cnt; i++) {
    dispatch(i, nodeRequest);
  }
  runPath(0, nodeRequest);
  return E_OK;
}

void vrpP2ANode::runPath(int phase, std::shared_ptr<NodeRequest>& nodeRequest) {
  FUNCTION_TRACE_F_BEGIN("Vrp-request:%d, Vrp-phase:%d,(%p),",
    nodeRequest->mRequest->requestId, phase, this)
  char naming[80] = {0};
  auto reqId = nodeRequest->mRequest->requestId;
  SPRINT(naming, sizeof(naming), "VRP-%s-cam%d-%d|%d|request:%d",
    phaseToName(phase), mSensorId, mUserId.second, reqId, reqId);
  FUNCTION_TRACE_ASYNC_BEGIN(naming, reqId);
  // compose a RunCtrl within the given Request
  P2A_LOGD2("requestNo %d run phase %d +",
            nodeRequest->mRequest->requestId, phase);

  auto& runCtrl = nodeRequest->mRunCtrl[phase];
  composeRunCtrl(runCtrl, phase, nodeRequest);
  RefPath& path =
      nodeRequest->mPathTable.mPaths[phase];

  NSCam::NSCamFeature::NSFeaturePipe::P2G::run(path, mP2GMgr, runCtrl);

  FUNCTION_TRACE_F_END()
}

void
vrpP2ANode::
dispatch(int phase, std::shared_ptr<NodeRequest>& nodeRequest) {
  FUNCTION_TRACE();
  if (cc_unlikely(phase >= mP2GMgr->getNumPhase())) {
    P2A_LOGE("wrong phase %d", phase);
    return;
  }
  CTM::CentralTaskMgr::asyncPost(
    mPhaseQueue[phase], &vrpP2ANode::runPath, this, phase, nodeRequest);

  P2A_LOGD2("requestNo %d dispatch to phase %d",
            nodeRequest->mRequest->requestId, phase);
}

IP2GMgr::Config vrpP2ANode::makeConfig(
    const std::shared_ptr<Vrp::Config>& cfg) {
  if (cc_unlikely(cfg == nullptr)) {
    P2A_LOGE("the given Vrp::Config is NULL");
    return IP2GMgr::Config();
  }

  switch (cfg->fid) {
    case FID_YUV_MCNR:
    case FID_YUV_MCNR_LOW_LATENCY:
    case FID_HWME:
      return makeConfig_YuvMcnr(static_cast<ConfigYuvMcnr*>(cfg.get()));
    case FID_PURE_HWME:
      return makeConfig_PureHwme(static_cast<ConfigYuvMcnr*>(cfg.get()));

    default:
      return IP2GMgr::Config();
  }
  __builtin_unreachable();
  return IP2GMgr::Config();
}

IP2GMgr::Config vrpP2ANode::makeConfig_YuvMcnr(const Vrp::ConfigYuvMcnr* cfg) {
  // TODO(Peter): convert Vrp::ConfigYuvMcnr to IP2GMgr::Config

  IP2GMgr::Config config;
  MCNR::Property mcnr;
  MCNR::ConfigMap mcnrCfgs;
  MCNR::InSizeMap inSizes;
  mIsInWarp = cfg->enableInlineWarp;
  mEnablePQ = cfg->enablePQ;
  int32_t masterId = cfg->masterId;
  mWarpmapBasedSize = cfg->warpmapBasedSize;

  for (int32_t sensorId : cfg->sensorIds) {
    auto& inStreams = cfg->mInStreamMap.at(sensorId);
    MSize f0Size = (inStreams.inputMain) ? inStreams.inputMain->getImgSize() :
                                           mWarpmapBasedSize;
    MSize f1Size =
        (inStreams.inputScaled0) ?
          inStreams.inputScaled0->getImgSize() :
          MSize(0, 0);
    MSize meSize =
        (inStreams.inputStat0) ?
          inStreams.inputStat0->getImgSize() :
          MSize(0, 0);
    MSize wmpSize = (mIsInWarp && inStreams.warpTable) ?
                      inStreams.warpTable->getImgSize() :
                      MSize(0, 0);
    mWarpMapRatio =
      (mIsInWarp) ? cfg->warpMapRatio : mWarpMapRatio;

    // TODO(Peter): give F0's size
    SENSOR_ID sid(sensorId);
    inSizes[sid].mP1F0 = f0Size;
    // size is 16-align which is safe to avoid hw constraint
    inSizes[sid].mP2F0 =
      (mIsInWarp) ?
        (isValidRegion(cfg->inlineWarpROI)) ?
          MSize(cfg->inlineWarpROI.s.w, cfg->inlineWarpROI.s.h) :
          align_n(
            MSizeF(f0Size.w * mWarpMapRatio.w, f0Size.h * mWarpMapRatio.h), 2)
        : f0Size;
    inSizes[sid].mP1F1 = f1Size;
    inSizes[sid].mP2F1 = MSize(0, 0);  // generated by P2G/MCNR_Rule
    inSizes[sid].mP1ME = meSize;
    inSizes[sid].mP2ME = MSize(0, 0);  // generated by P2G/MCNR_Rule
    inSizes[sid].mWMP = wmpSize;

    auto& f0WarpCrop = mF0WarpCrops[sensorId];

    if (mIsInWarp && isValidRegion(cfg->inlineWarpROI)) {
      f0WarpCrop = cfg->inlineWarpROI;
    } else {
      f0WarpCrop.p.x =
        static_cast<float>(inSizes[sid].mP1F0.w - inSizes[sid].mP2F0.w)/2.0f;
      f0WarpCrop.p.y =
        static_cast<float>(inSizes[sid].mP1F0.h - inSizes[sid].mP2F0.h)/2.0f;
      f0WarpCrop.s.w = static_cast<float>(inSizes[sid].mP2F0.w);
      f0WarpCrop.s.h = static_cast<float>(inSizes[sid].mP2F0.h);
    }

    auto dsMode = (cfg->dsLevel == ConfigYuvMcnr::DS_2) ? MCNR::DSMode::D2 :
                  (cfg->dsLevel == ConfigYuvMcnr::DS_42)? MCNR::DSMode::D42 :
                                                          MCNR::DSMode::D4;
    mcnrCfgs[sid].mDSMode = mForceDsMode == 1 ? MCNR::DSMode::D2 :
                            mForceDsMode == 2 ? MCNR::DSMode::D4 :
                            mForceDsMode == 3 ? MCNR::DSMode::D42 :
                                                dsMode;

    auto layer = (cfg->layer == -1) ?
      MCNR_Layer_TBL.at(mcnrCfgs[sid].mDSMode) : cfg->layer;
    mcnrCfgs[sid].mLayer = mForceLayer ? mForceLayer : layer;

    mcnrCfgs[sid].mUsePFT = (mForcePFT == -1) ?
                              ((cfg->usePFT == -1) ?
                                (mcnrCfgs[sid].mUsePFT && isPFTAllowed(cfg)) :
                                (cfg->usePFT && isPFTAllowed(cfg))) :
                              mForcePFT;

    mcnrCfgs[sid].mUseHWMM = (mForceHWMM != -1) ? mForceHWMM :
                               (cfg->useHWMM == -1) ?
                                  mcnrCfgs[sid].mUseHWMM : !!cfg->useHWMM;

    mcnrCfgs[sid].mIsoThreshold = (cfg->isoThreshold == -1) ?
                                   mcnrCfgs[sid].mIsoThreshold :
                                   cfg->isoThreshold;

    mcnrCfgs[sid].mIsoOffset = (cfg->isoOffset == -1) ?
                                mcnrCfgs[sid].mIsoOffset :
                                cfg->isoOffset;

    // If it is 1st pass in two pass mode, force off
    mcnrCfgs[sid].mUseAIColor = (cfg->customHint == CUSTOM_HINT_PASS1) ?
                                  0 : ((cfg->useAIColor == -1) ?
                                        mcnrCfgs[sid].mUseAIColor :
                                        cfg->useAIColor);

    mcnrCfgs[sid].mPreviousTNC = (cfg->previousTNC == -1) ?
                                  mcnrCfgs[sid].mPreviousTNC :
                                  cfg->previousTNC;

    mcnrCfgs[sid].mUseAISeg = (cfg->useAISeg == -1) ?
                               mcnrCfgs[sid].mUseAISeg :
                               cfg->useAISeg;

    P2A_LOGI(
      "sensor %d, P1F0(%dx%d), P2F0(%dx%d), P1F1(%dx%d), P2F1(%dx%d), "
      "P1ME(%dx%d), P2ME(%dx%d) WarpMapRatio(%fx%f), F0WarpCrop(%f,%f,%fx%f), "
      "DSMode: %d, Layer: %d, PFT: %d, HWMM: %d, isoThreshold: %d, "
      "isoOffset: %d, useAIColor: %d, previousTNC: %d, useAISeg: %d",
       sensorId,
       inSizes[sid].mP1F0.w, inSizes[sid].mP1F0.h,
       inSizes[sid].mP2F0.w, inSizes[sid].mP2F0.h,
       inSizes[sid].mP1F1.w, inSizes[sid].mP1F1.h,
       inSizes[sid].mP2F1.w, inSizes[sid].mP2F1.h,
       inSizes[sid].mP1ME.w, inSizes[sid].mP1ME.h,
       inSizes[sid].mP2ME.w, inSizes[sid].mP2ME.h,
       mWarpMapRatio.w, mWarpMapRatio.h,
       f0WarpCrop.p.x, f0WarpCrop.p.y, f0WarpCrop.s.w, f0WarpCrop.s.h,
       mcnrCfgs[sid].mDSMode, mcnrCfgs[sid].mLayer, mcnrCfgs[sid].mUsePFT,
       mcnrCfgs[sid].mUseHWMM, mcnrCfgs[sid].mIsoThreshold,
       mcnrCfgs[sid].mIsoOffset, mcnrCfgs[sid].mUseAIColor,
       mcnrCfgs[sid].mPreviousTNC, mcnrCfgs[sid].mUseAISeg);
  }

  MCNR::InMode inMode;
  auto& inStreams = cfg->mInStreamMap.at(masterId);
  if (inStreams.inputMain && inStreams.inputScaled0 && inStreams.inputStat0)
    inMode = MCNR::InMode::F0_F1_ME;
  else if (inStreams.inputMain && inStreams.inputScaled0)
    inMode = MCNR::InMode::F0_F1;
  else if (inStreams.inputMain)
    inMode = MCNR::InMode::F0;
  else if (inStreams.inputStat0)
    inMode = MCNR::InMode::ME;
  else
    inMode = MCNR::InMode::UNKNOWN;

  mcnr.mInMode = inMode;
  mcnr.mOutMode = cfg->fid == FID_HWME ?
    MCNR::OutMode::ME : MCNR::OutMode::MCNR;
  mcnr.mMayLostMode =
    (cfg->dynamicInput == ConfigYuvMcnr::DynamicInput::ME) ?
      MCNR::MayLostMode::ME :
    (cfg->dynamicInput == ConfigYuvMcnr::DynamicInput::F1_ME) ?
      MCNR::MayLostMode::F1_ME :
    MCNR::MayLostMode::NONE;
  mcnr.mIsInWarp = mIsInWarp;
  mcnr.mIsSMVR = false;
  mcnr.mIsEarlyEnque = (cfg->fid == FID_YUV_MCNR_LOW_LATENCY) ? true : false;
  mcnr.mEnDynSize = false;
  mcnr.mInkMode = isEnableDebug()? mInkMode: mcnr.mInkMode;
  mcnr.mProbeDL = mProbeDL;
  mcnr.mUseZoomFlow = mUseZoomFlow;
  mcnr.mZoomReserveMargin = cfg->zoomReserveMargin;

  MSize P1F0 = inSizes[SENSOR_ID(cfg->sensorIds[0])].mP1F0;

  mcnr.mCostInfo.mNeedCost = mForceCost;
  mcnr.mCostInfo.mNeedFillMeta = isEnableDraw();
  mcnr.mCostInfo.mIs4K = is4K(P1F0);
  mcnr.mCostInfo.mFps = cfg->fps;
  mcnr.mCostInfo.mForceThreshold = mForceCostThreshold;
  mcnr.mCostInfo.mForceInterval0 = mForceCostInterval0;
  mcnr.mCostInfo.mForceInterval1 = mForceCostInterval1;
  mcnr.mCostInfo.mForceInterval2 = mForceCostInterval2;


  config.mNeedFull = false;   // no need img3o_f0
  config.mMCNRInSizes = inSizes;
  config.mMCNRConfigs = mcnrCfgs;
  config.mMCNRProperty = mcnr;
  config.mFPS = cfg->fps;
  config.mMaxInSize = mMaxInSize;  // TODO(Peter): give F0's size
  config.mMasterID =
      SENSOR_ID(cfg->masterId);  // TODO(Peter): give the activated
                                 //              sensor ID
  for (int32_t sid : cfg->sensorIds) {
    config.mSensorIDs.emplace_back(SENSOR_ID(sid));
  }

  config.mPhase =
      mcnr.mIsEarlyEnque ? PhaseProfile::ONE_NODE :
      mcnr.mOutMode == MCNR::OutMode::ME ? PhaseProfile::HWME :
      PhaseProfile::DEFAULT;

  config.mP1F0Format =
    (inStreams.inputMain) ?
      static_cast<NSCam::EImageFormat>(inStreams.inputMain->getImgFormat())
      : eImgFmt_MTK_YUV_P010;
  config.mP1F1Format =
    (inStreams.inputScaled0) ?
      static_cast<NSCam::EImageFormat>(inStreams.inputScaled0->getImgFormat())
      : eImgFmt_MTK_YUV_P012;

  config.mEnableUFBCYUV = !(mEnableNDD || mEnableODT);

  IP2GMgr::Config::MECliGroup group;
  group.mPack = 0;
  group.mFlags.supportAISS = cfg->supportAISS;
  group.mFlags.supportAISeg = cfg->supportAISeg;

  config.mProvideME = group.mPack;

  if (mIsHdr10)
    config.mColorSpace = mcam::Dataspace::BT2020_PQ;

  return config;
}

IP2GMgr::Config vrpP2ANode::makeConfig_PureHwme(const Vrp::ConfigYuvMcnr* cfg) {
  IP2GMgr::Config config;
  MCNR::Property mcnrProp;
  MCNR::ConfigMap mcnrCfgs;
  MCNR::InSizeMap inSizes;
  const auto& masterId = cfg->masterId;

  for (const auto& sensorId : cfg->sensorIds) {
    const auto& inStreams = cfg->mInStreamMap.at(sensorId);
    const auto& meSize = inStreams.inputStat0 ?
      inStreams.inputStat0->getImgSize() : MSize(0, 0);

    SENSOR_ID sid(sensorId);

    inSizes[sid].mP1ME = meSize;
    mcnrCfgs[sid].mDSMode = MCNR::DSMode::D4;  // Dummy
    {
      static const bool useHwmm = NSCam::Utils::Properties::property_get_bool(
        "vendor.debug.camera.vrp.openme.hwmm", 0);
      mcnrCfgs[sid].mUseHWMM = useHwmm;
    }
    config.mSensorIDs.emplace_back(sensorId);
  }

  const auto& inStreams = cfg->mInStreamMap.at(masterId);

  mcnrProp.mInMode = MCNR::InMode::ME_L0_L1;
  mcnrProp.mOutMode = MCNR::OutMode::ME;

  config.mMCNRInSizes = inSizes;
  config.mMCNRProperty = mcnrProp;
  config.mMCNRConfigs = mcnrCfgs;
  config.mMasterID = SENSOR_ID(cfg->masterId);
  config.mPhase = PhaseProfile::HWME;

  return config;
}

P2G_IO vrpP2ANode::makeIO(std::shared_ptr<NodeRequest> nodeRequest) {
  auto& req = nodeRequest->mRequest;
  if (cc_unlikely(req == nullptr || req->perframe == nullptr)) {
    P2A_LOGE("the given request is NULL");
    return P2G_IO();
  }
  switch (req->perframe->fid) {
    case FID_YUV_MCNR:
    case FID_YUV_MCNR_2PASS:
      return makeIO_YuvMcnr(nodeRequest.get());
    case FID_YUV_MCNR_LOW_LATENCY:
      return makeIO_YuvMcnrLT(nodeRequest.get());
    case FID_HWME:
      return makeIO_YuvMcnrHwme(nodeRequest.get());
    case FID_PURE_HWME:
      return makeIO_YuvMcnrPureHwme(nodeRequest.get());
    default:
      return P2G_IO();
  }

  __builtin_unreachable();
  return P2G_IO();
}

P2G_IO vrpP2ANode::makeIO_YuvMcnr(NodeRequest* nodeRequest) {
  FUNCTION_TRACE();
  std::stringstream ss;
  // TODO(mtk): convert Vrp::PerframeYuvMcnr to P2G_IO.
  auto req = static_cast<PerframeYuvMcnr*>(
                nodeRequest->mRequest->perframe.get());
  P2G_IO io;
  auto passData = NSCam::NSCamFeature::NSFeaturePipe::P2G::makePassData();
  if (cc_unlikely(passData == nullptr)) {
    LOGA("makePassData failed!");
  }
  MSize f0Size = (req->inputMain)? req->inputMain->getImgSize() :
                                   mWarpmapBasedSize;
  MSize f1Size = (req->inputScaled0)? req->inputScaled0->getImgSize() :
                                      MSize(0, 0);
  MSize meSize = (req->inputStat0)? req->inputStat0->getImgSize() :
                                    MSize(0, 0);
  MSize wmpSize = (req->inputWarpMap)? req->inputWarpMap->getImgSize() :
                                       MSize(0, 0);
  MRectF f0WarpCrop = isValidRegion(req->descriptor.inlineWarpROI)?
                        req->descriptor.inlineWarpROI :
                        mF0WarpCrops[req->sensorId];
  MSize p2F0Size =
      align_n(
        MSizeF(f0Size.w * mWarpMapRatio.w, f0Size.h * mWarpMapRatio.h), 2);

  MINT64 timestamp = -1;
  auto TIMESTAMP_TAG = MTK_P1NODE_FRAME_START_TIMESTAMP_BOOT;
  if (req->fid == FID_YUV_MCNR_LOW_LATENCY)
    TIMESTAMP_TAG = MTK_P1NODE_FRAME_START_TIMESTAMP_LOW_LATENCY;
  if (!IMetadata::getEntry<MINT64>(req->inputHalMeta.get(),
        TIMESTAMP_TAG, timestamp)) {
    P2A_LOGE("get timestamp from metadata failed");
  }

  passData->mTimestamp = timestamp;
  passData->mP1FrameStartTS = timestamp;
  passData->mIsMaster = MTRUE;       // always be MTRUE currently.
  passData->mNeedDump = false;       // no need to dump
  // use FPS 0 to keep the highest dvfs level in low latency mode
  passData->mFPS = mP2GMgrConfig->mFPS;
  // TODO(Peter): not sure if we need mLog in VRP.
  // passData->mLog = request->mLog;

  passData->mZoomROI =
      MRectF();  // TODO(Peter): need to know how to configure this
  passData->mZoomROIDomain =
          NSCam::NSCamFeature::NSFeaturePipe::P2G::ZOOM_DOMAIN_P2F0;
  passData->mP1F0Desc.mInlineTrans.mWarpCrop = f0WarpCrop;

  passData->mP1F0Desc.mTGClip =
      PPUtil::ClipInfo(f0Size, MRect(MPoint(0, 0), f0Size));

  passData->mP1F0Desc.mTGClipOut = f0Size;
  // add setting mISO, if iso exceeds threshold, TNR will be off
  IMetadata exifMeta;
  int32_t iso = 1;
  if (IMetadata::getEntry<IMetadata>(
        req->inputHalMeta.get(), MTK_3A_EXIF_METADATA, exifMeta)) {
    if (!IMetadata::getEntry<MINT32>(
          &exifMeta, MTK_3A_EXIF_AE_ISO_SPEED, iso)) {
      P2A_LOGE("cannot get MTK_3A_EXIF_AE_ISO_SPEED");
    }
  } else {
    P2A_LOGE("cannot get MTK_3A_EXIF_METADATA");
  }
  passData->mISO = iso;

  // TNR control
  IMetadata::IEntry const& entryTNROffIds =
    req->inputAppMeta.get()->entryFor(
      MTK_STREAMING_FEATURE_TNR_OFF_BY_PHYSICALIDS);
  if (!entryTNROffIds.isEmpty()) {
    for (int i = 0; i < entryTNROffIds.count(); i++) {
      auto id = entryTNROffIds.itemAt(i, Type2Type<MINT32>());
      // -1 indicates all sensor off
      if (id == req->sensorId || id == -1) {
        io.mFrameSetting.mTNROff = true;
        P2A_LOGD("Disable TNR for sensor %d", id);
        break;
      }
    }
  }

  // 3rd party FD
  IMetadata::IEntry const& entryFaceRects =
    req->inputAppMeta.get()->entryFor(MTK_POSTPROCDEV_FACE_RECTS);

  if (entryFaceRects.isEmpty()) {
    P2A_LOGD2("Didn't set MTK_POSTPROCDEV_FACE_RECTS");
  } else {
    auto faceData = std::make_shared<MtkCameraFaceMetadata>();

    faceData->number_of_faces = entryFaceRects.count()/4;
    for (int i = 0; i < entryFaceRects.count(); i+=4) {
      auto left = entryFaceRects.itemAt(i, Type2Type<MINT32>());
      auto top = entryFaceRects.itemAt(i+1, Type2Type<MINT32>());
      auto right = entryFaceRects.itemAt(i+2, Type2Type<MINT32>());
      auto bottom = entryFaceRects.itemAt(i+3, Type2Type<MINT32>());
      faceData->faces[i/4].rect[0] = left;
      faceData->faces[i/4].rect[1] = top;
      faceData->faces[i/4].rect[2] = right;
      faceData->faces[i/4].rect[3] = bottom;
      faceData->faces[i/4].score = 100;
    }
    passData->mNewFD = FaceData(faceData, sizeof(MtkCameraFaceMetadata));
  }

  // 3rd party warp
  IMetadata::IEntry const& entryWarpInfo =
    req->inputAppMeta.get()->entryFor(MTK_POSTPROCDEV_PROCESSED_WARP_INFO);
  // if gpu warp, need to fill mWarpInfo. Else, no need fill it.
  if (entryWarpInfo.isEmpty()) {
    P2A_LOGD2("Didn't set MTK_POSTPROCDEV_PROCESSED_WARP_INFO");
  } else {
    auto originalW = entryWarpInfo.itemAt(0, Type2Type<MINT32>());
    auto originalH = entryWarpInfo.itemAt(1, Type2Type<MINT32>());
    auto warppedW = entryWarpInfo.itemAt(2, Type2Type<MINT32>());
    auto warppedH = entryWarpInfo.itemAt(3, Type2Type<MINT32>());
    auto warppedLTX = entryWarpInfo.itemAt(4, Type2Type<MINT32>());
    auto warppedLTY = entryWarpInfo.itemAt(5, Type2Type<MINT32>());
    auto warppedRTX = entryWarpInfo.itemAt(6, Type2Type<MINT32>());
    auto warppedRTY = entryWarpInfo.itemAt(7, Type2Type<MINT32>());
    auto warppedLBX = entryWarpInfo.itemAt(8, Type2Type<MINT32>());
    auto warppedLBY = entryWarpInfo.itemAt(9, Type2Type<MINT32>());
    auto warppedRBX = entryWarpInfo.itemAt(10, Type2Type<MINT32>());
    auto warppedRBY = entryWarpInfo.itemAt(11, Type2Type<MINT32>());

    passData->mP1F0Desc.mWarpInfo.mInSize = MSize(originalW, originalH);
    passData->mP1F0Desc.mWarpInfo.mOutSize = MSize(warppedW, warppedH);
    passData->mP1F0Desc.mWarpInfo.mPts.mX0Y0 = MPointF(warppedLTX, warppedLTY);
    passData->mP1F0Desc.mWarpInfo.mPts.mX0Y1 = MPointF(warppedLBX, warppedLBY);
    passData->mP1F0Desc.mWarpInfo.mPts.mX1Y0 = MPointF(warppedRTX, warppedRTY);
    passData->mP1F0Desc.mWarpInfo.mPts.mX1Y1 = MPointF(warppedRBX, warppedRBY);
  }

  // 3rd party crop
  IMetadata::IEntry const& entryCropInfo =
    req->inputAppMeta.get()->entryFor(MTK_POSTPROCDEV_PROCESSED_CROP_INFO);

  if (entryCropInfo.isEmpty()) {
    P2A_LOGD2("Didn't set MTK_POSTPROCDEV_PROCESSED_CROP_INFO");
  } else {
    auto croppedL = entryCropInfo.itemAt(0, Type2Type<MINT32>());
    auto croppedT = entryCropInfo.itemAt(1, Type2Type<MINT32>());
    auto croppedW = entryCropInfo.itemAt(2, Type2Type<MINT32>());
    auto croppedH = entryCropInfo.itemAt(3, Type2Type<MINT32>());
    passData->mP1F0Desc.mPostClip.updateCrop(
      MRect(MPoint(croppedL, croppedT), MSize(croppedW, croppedH)));
  }

  // p1 crop & resize
  IMetadata::IEntry const& entryP1CropInfo =
    req->inputHalMeta.get()->entryFor(MTK_POSTPROC_P1_CROP_INFO);

  if (entryP1CropInfo.isEmpty()) {
    P2A_LOGD2("Didn't set MTK_POSTPROC_P1_CROP_INFO");
  } else {
    auto p1CropX = entryP1CropInfo.itemAt(0, Type2Type<MINT32>());
    auto p1CropY = entryP1CropInfo.itemAt(1, Type2Type<MINT32>());
    auto p1CropW = entryP1CropInfo.itemAt(2, Type2Type<MINT32>());
    auto p1CropH = entryP1CropInfo.itemAt(3, Type2Type<MINT32>());
    auto p1ResizeW = entryP1CropInfo.itemAt(4, Type2Type<MINT32>());
    auto p1ResizeH = entryP1CropInfo.itemAt(5, Type2Type<MINT32>());

    passData->mP1F0Desc.mTGClip =
      PPUtil::ClipInfo(
        MSize(p1CropW, p1CropH),
        MRect(MPoint(p1CropX, p1CropY), MSize(p1CropW, p1CropH)));
    passData->mP1F0Desc.mTGClipOut =
      (p1ResizeW > 0 && p1ResizeH > 0) ? MSize(p1ResizeW, p1ResizeH) : f0Size;
  }


  int action = static_cast<int32_t>(NSIspTuning::EAction_Preview);
  if (!IMetadata::getEntry<MINT32>(req->inputHalMeta.get(),
                                   MTK_NDD_ACTION_VALUE,
                                   action)) {
    P2A_LOGD("get MTK_NDD_ACTION_VALUE failed");
  }
  req->tuningAction = action;
  passData->mTuningAction = action;

  req->nddControl = mForceNdd || mEnableNDD;
  if (!IMetadata::getEntry<MINT32>(req->inputAppMeta.get(),
                                   MTK_POSTPROCDEV_VSE_NDD_CONTROL,
                                   req->nddControl)) {
    P2A_LOGD("get MTK_POSTPROCDEV_VSE_NDD_CONTROL failed, use default %d",
              req->nddControl);
  }

  MINT32 customHint = req->customHint;
  if (!IMetadata::getEntry<MINT32>(req->inputAppMeta.get(),
                                   MTK_POSTPROCDEV_VSE_CUSTOM_HINT_FOR_TUNING,
                                   customHint)) {
    P2A_LOGD(
      "get MTK_POSTPROCDEV_VSE_CUSTOM_HINT_FOR_TUNING failed, use default %d",
      customHint);
  }
  if (customHint != -1) {
    updateTuningHint(
      customHint, req->inputAppMeta.get(), req->inputHalMeta.get());
  }
  req->customHint = customHint;

  MINT32 frameNo = 0;
  if (!IMetadata::getEntry<MINT32>(req->inputHalMeta.get(),
                                   MTK_PIPELINE_FRAME_NUMBER,
                                   frameNo)) {
    P2A_LOGW("get MTK_PIPELINE_FRAME_NUMBER failed");
  }
  MINT32 requestNo = 0;
  if (!IMetadata::getEntry<MINT32>(req->inputHalMeta.get(),
                                   MTK_PIPELINE_REQUEST_NUMBER,
                                   requestNo)) {
    P2A_LOGW("get MTK_PIPELINE_REQUEST_NUMBER failed");
  }

  nodeRequest->mLog = NSCam::Feature::makeFrameLogger(
                        mLog, frameNo, requestNo, mVrpFrameNo++);
  passData->mLog = nodeRequest->mLog;

  // update tuning feature index for NDD & tuning
  // need to be called before setNDDData
  updateTuningFeature(req);

  IMetadata::setEntry<MINT32>(req->inputHalMeta.get(),
                              MTK_P2NODE_HINTINFO,
                              mIsInWarp? 1 : 0);

  setNDDData(passData->mNDDData, req);
  passData->mIsInlineWarpCost = req->isInlineWarpCost;

  io.mFrameSetting.mPassData = passData;
  io.mFrameSetting.mInSize = f0Size;
  // TODO(Peter): sensor ID.
  io.mFrameSetting.mSensorID = SENSOR_ID(req->sensorId);

  int64_t count = req->concurrentCount;
  int64_t order = req->concurrentPriority;
  // TODO(Peter): if record group & record start, need reset TNC & TNR?
  bool hasConcurrent = (count != 0);
  if (hasConcurrent) {
    auto handle = VrpSyncControl::getInstance().requestSync(requestNo, count);
    io.mFrameSetting.mGroupSync = makeGroupSync(order, handle);
  }

  io.mFrameSetting.mResetTNR =
    (mLastCustomHint != req->customHint || mNeedReset || req->resetTNR)?
      true : false;
  mLastCustomHint = req->customHint;
  if (mNeedReset) mNeedReset = false;

  io.mLoopIn = mLoopData;
  io.mLoopOut = NSCam::NSCamFeature::NSFeaturePipe::P2G::IO::makeLoopData();
  mLoopData = io.mLoopOut;

  io.mIn.mAppInMeta = req->inputAppMeta.get();
  io.mIn.mHalInMeta = req->inputHalMeta.get();
  io.mOut.mAppOutMeta = req->outputAppMeta.get();
  io.mOut.mHalOutMeta = req->outputHalMeta.get();

  MINT usage_rw = mcam::eBUFFER_USAGE_HW_CAMERA_READWRITE;
  MINT usage_r = mcam::eBUFFER_USAGE_HW_CAMERA_READ;
  MINT usage_sw = mcam::eBUFFER_USAGE_SW_READ_OFTEN;

  if (mDumpCtrl || req->nddControl || isEnableDraw()) {
    usage_rw |= usage_sw;
    usage_r |= usage_sw;
  }

#define APPEND_BUF_STR(buf) \
  { \
    if (!isUserLevel()) \
      ss << toString(req->buf.get(), #buf); \
  }

  if (req->inputMain.get()) {
    req->inputMain->lockBuf("VRP", usage_r);
    req->mResourceStatus[PerframeYuvMcnr::IN_MAIN] = PerframeYuvMcnr::USING;
    APPEND_BUF_STR(inputMain);
  }
  if (req->inputScaled0.get()) {
    req->inputScaled0->lockBuf("VRP", usage_r);
    req->mResourceStatus[PerframeYuvMcnr::IN_SCALED0] = PerframeYuvMcnr::USING;
    APPEND_BUF_STR(inputScaled0);
  }
  if (req->inputStat0.get()) {
    req->inputStat0->lockBuf("VRP", usage_r);
    req->mResourceStatus[PerframeYuvMcnr::IN_STAT0] = PerframeYuvMcnr::USING;
    APPEND_BUF_STR(inputStat0);
  }
  if (req->inputTStat0.get()) {
    req->inputTStat0->lockBuf("VRP", usage_r);
    req->mResourceStatus[PerframeYuvMcnr::IN_TSTAT0] = PerframeYuvMcnr::USING;
    APPEND_BUF_STR(inputTStat0);
  }
  if (req->outputMain.get()) {
    req->outputMain->lockBuf("VRP", usage_rw);
    req->mResourceStatus[PerframeYuvMcnr::OUT_MAIN] = PerframeYuvMcnr::USING;
    APPEND_BUF_STR(outputMain);
  }
  if (req->outputMain2.get()) {
    req->outputMain2->lockBuf("VRP", usage_rw);
    req->mResourceStatus[PerframeYuvMcnr::OUT_MAIN2] = PerframeYuvMcnr::USING;
    APPEND_BUF_STR(outputMain2);
  }
  if (req->outputTiny.get()) {
    req->outputTiny->lockBuf("VRP", usage_rw);
    req->mResourceStatus[PerframeYuvMcnr::OUT_TINY] = PerframeYuvMcnr::USING;
    APPEND_BUF_STR(outputTiny);
  }
  if (req->inputWarpMap.get()) {
    req->inputWarpMap->lockBuf("VRP", usage_r | usage_sw);
    req->mResourceStatus[PerframeYuvMcnr::IN_WARPMAP] = PerframeYuvMcnr::USING;
    APPEND_BUF_STR(inputWarpMap);
  }
  if (req->inputTWarpMap.get()) {
    req->inputTWarpMap->lockBuf("VRP", usage_r | usage_sw);
    req->mResourceStatus[PerframeYuvMcnr::IN_TWARPMAP] = PerframeYuvMcnr::USING;
    APPEND_BUF_STR(inputTWarpMap);
  }
  if (req->inputBlurMapMain.get()) {
    req->inputBlurMapMain->lockBuf("VRP", usage_r | usage_sw);
    req->mResourceStatus[PerframeYuvMcnr::IN_BLURMAP_MAIN] =
      PerframeYuvMcnr::USING;
    APPEND_BUF_STR(inputBlurMapMain);
  }
  if (req->inputBlurMapScaled0.get()) {
    req->inputBlurMapScaled0->lockBuf("VRP", usage_r | usage_sw);
    req->mResourceStatus[PerframeYuvMcnr::IN_BLURMAP_SCALED0] =
      PerframeYuvMcnr::USING;
    APPEND_BUF_STR(inputBlurMapScaled0);
  }
  if (req->outputMmap.get()) {
    req->outputMmap->lockBuf("VRP", usage_r | usage_sw);
    req->mResourceStatus[PerframeYuvMcnr::OUT_MMAP] = PerframeYuvMcnr::USING;
    APPEND_BUF_STR(outputMmap);
  }
  if (req->outputConf.get()) {
    req->outputConf->lockBuf("VRP", usage_r | usage_sw);
    req->mResourceStatus[PerframeYuvMcnr::OUT_CONF] = PerframeYuvMcnr::USING;
    APPEND_BUF_STR(outputConf);
  }


  P2A_LOGD("requestNo %d io: %s",
            nodeRequest->mRequest->requestId, ss.str().c_str());

  // TODO(Peter): assign the correct LazyImg
  io.mIn.mP1_F0 = GImg::make(req->inputMain.get());
  io.mIn.mP1_F1 = GImg::make(req->inputScaled0.get());
  io.mIn.mP1_ME = GImg::make(req->inputStat0.get());
  io.mIn.mP1_ME_PREV = GImg::make(req->inputTStat0.get());

  io.mIn.mWMP_F0 = GImg::make(req->inputWarpMap.get());

  io.mIn.mBMP_F0 = GImg::make(req->inputBlurMapMain.get());
  io.mIn.mBMP_F1 = GImg::make(req->inputBlurMapScaled0.get());

  auto getRoiUnion = [this, &passData](MRectF& roi) {
    auto& zoomROI = passData->mZoomROI;
    if (!isValidRegion(zoomROI)) {
      zoomROI = roi;
      return;
    }
    if (roi.p.x < zoomROI.p.x)
      zoomROI.p.x = roi.p.x;
    if (roi.p.y < zoomROI.p.y)
      zoomROI.p.y = roi.p.y;
    if (roi.s.w > zoomROI.s.w)
      zoomROI.s.w = roi.s.w;
    if (roi.s.h > zoomROI.s.h)
      zoomROI.s.h = roi.s.h;
  };

  if (req->outputMain) {
    PPUtil::OutAttr attr = PPUtil::OutAttr();
    NSCam::MRectF& outputROI = req->descriptor.outputROI;
    refineCrop(f0WarpCrop, outputROI, attr.mCrop);
    getRoiUnion(attr.mCrop);
    attr.setScale(req->outputMain->getImgSize());
    attr.mTransform = toTransform(req->descriptor.orientationOutputMain,
                                  req->descriptor.flipOutputMain);
    attr.mPQ = true;

    auto outputMain = GImg::make(req->outputMain.get(), attr);
    if (mIsHdr10 && mEnablePQ) {
      auto imageBuf = mTccsoBufferPool->requestIIBuffer();
      nodeRequest->mTccso1 = imageBuf;
      if (imageBuf) {
        PPUtil::PQTccsoPtr tccsoImp =
          std::make_shared<PPUtil::PQDIPTccsoImp>(imageBuf);
        outputMain->setTccso(tccsoImp);
      }
    }
    if (mEnablePQ || req->enablePQ) {
      io.mOut.mOut.push_back(outputMain);
    } else {
      io.mOut.mIMG3O = outputMain;
    }
  }

  if (req->outputMain2) {
    PPUtil::OutAttr attr2 = PPUtil::OutAttr();
    NSCam::MRectF& outputROI2 = req->descriptor.outputROI2;
    refineCrop(f0WarpCrop, outputROI2, attr2.mCrop);
    getRoiUnion(attr2.mCrop);
    attr2.setScale(req->outputMain2->getImgSize());
    attr2.mTransform = toTransform(req->descriptor.orientationOutputMain2,
                                req->descriptor.flipOutputMain2);
    attr2.mPQ = true;

    auto outputMain2 = GImg::make(req->outputMain2.get(), attr2);
    if (mIsHdr10 && mEnablePQ) {
      auto imageBuf = mTccsoBufferPool->requestIIBuffer();
      nodeRequest->mTccso2 = imageBuf;
      if (imageBuf) {
        PPUtil::PQTccsoPtr tccsoImp =
          std::make_shared<PPUtil::PQDIPTccsoImp>(imageBuf);
        outputMain2->setTccso(tccsoImp);
      }
    }

    io.mOut.mOut.push_back(outputMain2);
  }

  if (req->outputTiny) {
    PPUtil::OutAttr attrTiny = PPUtil::OutAttr();
    NSCam::MRectF& outputROI_Tiny = req->descriptor.outputROI_Tiny;
    refineCrop(f0WarpCrop, outputROI_Tiny, attrTiny.mCrop);
    getRoiUnion(attrTiny.mCrop);
    attrTiny.setScale(req->outputTiny->getImgSize());
    attrTiny.mTransform = toTransform(req->descriptor.orientationOutputTiny,
                                      req->descriptor.flipOutputTiny);
    io.mOut.mIMG2O = GImg::make(req->outputTiny.get(), attrTiny);
  }

  if (req->customHint == CUSTOM_HINT_PASS1) {
    io.mFrameSetting.mSkipTncso = true;
    if (mIspVer == 75) {
      io.mFrameSetting.mImg2oType = IMG_OUTPUT_TYPE::F1;
    } else {
      io.mFrameSetting.mImg2oType = IMG_OUTPUT_TYPE::ME;
    }
  }

  if (req->fid == FID_HWME) {
    if (req->outputMmap) {
      auto outputMmap = GImg::make(req->outputMmap.get());
      io.mOut.mMMAPO = outputMmap;
    }

    if (req->outputConf) {
      auto outputConf = GImg::make(req->outputConf.get());
      io.mOut.mCONFO = outputConf;
    }
  }

  return io;
}

void vrpP2ANode::refineCrop(MRectF& base, MRectF& requested, MRectF& refined) {
  auto adjustROI =
    [](const MRectF& base, const MSize& adjust, MRectF& newRoi) -> void {
    newRoi.p.x = static_cast<float>(base.s.w - adjust.w) / 2.0f;
    newRoi.p.y = static_cast<float>(base.s.h - adjust.h) / 2.0f;
    newRoi.s = adjust;
  };

  if (requested.s.w > base.s.w && requested.s.h < base.s.h) {
    float newCrop_h = requested.s.h * base.s.w / requested.s.w;
    auto crop_s = align_n(MSizeF(base.s.w, newCrop_h), 2);
    adjustROI(base, crop_s, refined);
  } else if (requested.s.w < base.s.w
                            && requested.s.h > base.s.h) {
    float newCrop_w = requested.s.w * base.s.h / requested.s.h;
    auto crop_s = align_n(MSizeF(newCrop_w, base.s.h), 2);
    adjustROI(base, crop_s, refined);
  } else {
    if ((requested.s.w > 0 && requested.s.h > 0) &&
        ((requested.p.x + requested.s.w <= base.s.w) &&
         (requested.p.y + requested.s.h <= base.s.h))) {
      refined = requested;
    } else {
      refined = MRect(MPoint(0, 0), MSize(base.s.w, base.s.h));
    }
  }
  P2A_LOGD("VRP request roi (%f,%f, %fx%f), base(%f,%f,%fx%f),"
           " adjustROI(%f,%f,%fx%f)",
            requested.p.x, requested.p.y, requested.s.w, requested.s.h,
            base.p.x, base.p.y, base.s.w, base.s.h,
            refined.p.x, refined.p.y, refined.s.w, refined.s.h);
}

P2G_IO vrpP2ANode::makeIO_YuvMcnrLT(NodeRequest* nodeRequest) {
  auto req = static_cast<PerframeYuvMcnrLT*>(
                nodeRequest->mRequest->perframe.get());
  using NSCamFeature::NSFeaturePipe::P2G::PassValue;
  P2G_IO io = makeIO_YuvMcnr(nodeRequest);
  if (cc_unlikely(io.mFrameSetting.mPassData == nullptr)) {
    LOGA("passData is null");
  }

  int64_t syncId = -1;
  if (!IMetadata::getEntry<MINT64>(req->inputAppMeta.get(),
        MTK_LOW_LATENCY_FEATURE_CONTROL_SYNC_ID, syncId)) {
    P2A_LOGW("get SYNC_ID from metadata failed");
  }

  // update passdata
  auto passData = makePassData(io.mFrameSetting.mPassData);
  passData->mSyncID = syncId;
  io.mFrameSetting.mPassData = std::move(passData);
  return io;
}

P2G_IO vrpP2ANode::makeIO_YuvMcnrHwme(NodeRequest* nodeRequest) {
  auto req = static_cast<PerframeYuvMcnrLT*>(
                nodeRequest->mRequest->perframe.get());
  using NSCamFeature::NSFeaturePipe::P2G::PassValue;
  P2G_IO io = makeIO_YuvMcnr(nodeRequest);
  if (cc_unlikely(io.mFrameSetting.mPassData == nullptr)) {
    LOGA("passData is null");
  }

  // update passdata
  auto passData = makePassData(io.mFrameSetting.mPassData);
  io.mFrameSetting.mPassData = std::move(passData);
  return io;
}

P2G_IO vrpP2ANode::makeIO_YuvMcnrPureHwme(NodeRequest* nodeRequest) {
  FUNCTION_TRACE();

  std::stringstream ss;
  P2G_IO io;

  auto req = static_cast<PerframeYuvMcnr*>(
    nodeRequest->mRequest->perframe.get());
  auto passData = NSCam::NSCamFeature::NSFeaturePipe::P2G::makePassData();

  if (cc_unlikely(passData == nullptr)) {
    LOGA("makePassData failed!");
  }

  MINT64 timestamp = -1;

  if (!IMetadata::getEntry<MINT64>(req->inputHalMeta.get(),
        MTK_P1NODE_FRAME_START_TIMESTAMP_BOOT, timestamp)) {
    P2A_LOGE("get timestamp from metadata failed");
  }

  passData->mTimestamp = timestamp;
  passData->mP1FrameStartTS = timestamp;

  int action = static_cast<int32_t>(NSIspTuning::EAction_Preview);
  if (!IMetadata::getEntry<MINT32>(req->inputHalMeta.get(),
                                   MTK_NDD_ACTION_VALUE,
                                   action)) {
    P2A_LOGE("get MTK_NDD_ACTION_VALUE failed");
  }
  passData->mTuningAction = action;

  req->nddControl = mForceNdd || mEnableNDD;
  if (!IMetadata::getEntry<MINT32>(req->inputAppMeta.get(),
                                   MTK_POSTPROCDEV_VSE_NDD_CONTROL,
                                   req->nddControl)) {
    P2A_LOGD("get MTK_POSTPROCDEV_VSE_NDD_CONTROL failed, use default %d",
          req->nddControl);
  }

  MINT32 customHint = req->customHint;
  if (!IMetadata::getEntry<MINT32>(req->inputAppMeta.get(),
                                   MTK_POSTPROCDEV_VSE_CUSTOM_HINT_FOR_TUNING,
                                   customHint)) {
    LOGD("get MTK_POSTPROCDEV_VSE_CUSTOM_HINT_FOR_TUNING failed, use default %d"
          , customHint);
  }
  if (customHint != -1) {
    updateTuningHint(
      customHint, req->inputAppMeta.get(), req->inputHalMeta.get());
  }
  req->customHint = customHint;

  MINT32 frameNo = 0;
  if (!IMetadata::getEntry<MINT32>(req->inputHalMeta.get(),
                                   MTK_PIPELINE_FRAME_NUMBER,
                                   frameNo)) {
    LOGW("get MTK_PIPELINE_FRAME_NUMBER failed");
  }
  MINT32 requestNo = 0;
  if (!IMetadata::getEntry<MINT32>(req->inputHalMeta.get(),
                                   MTK_PIPELINE_REQUEST_NUMBER,
                                   requestNo)) {
    LOGW("get MTK_PIPELINE_REQUEST_NUMBER failed");
  }

  nodeRequest->mLog =
    NSCam::Feature::makeFrameLogger(mLog, frameNo, requestNo, mVrpFrameNo++);
  passData->mLog = nodeRequest->mLog;

  // update tuning feature index for NDD & tuning
  // need to be called before setNDDData
  updateTuningFeature(req);
  setNDDData(passData->mNDDData, req);

  io.mFrameSetting.mPassData = passData;
  io.mFrameSetting.mSensorID = SENSOR_ID(req->sensorId);

  io.mLoopIn = io.mLoopOut = mLoopData;  // Dummy

  io.mIn.mAppInMeta = req->inputAppMeta.get();
  io.mIn.mHalInMeta = req->inputHalMeta.get();
  io.mOut.mAppOutMeta = req->outputAppMeta.get();
  io.mOut.mHalOutMeta = req->outputHalMeta.get();

  const auto& usageNDD = mDumpCtrl || req->nddControl || isEnableDraw() ?
    mcam::eBUFFER_USAGE_SW_READ_OFTEN : 0;

#define PREPARE_INPUT(name, resId)                                             \
  if (req->name.get()) {                                                       \
    req->name->lockBuf("VRP", mcam::eBUFFER_USAGE_HW_CAMERA_READ | usageNDD);  \
    req->mResourceStatus[PerframeYuvMcnr::resId] = PerframeYuvMcnr::USING;     \
    ss << #name "(" << std::hex << req->name.get() << std::dec                 \
       << ", s:" << req->name->getImgSize().w << "x"                           \
       << req->name->getImgSize().h << "/"                                     \
       << req->name->getBufStridesInBytes(0)                                   \
       << ", f:" << req->name->getImgFormat()                                  \
       << ", d:" << req->name->getColorSpace() << ") ";                        \
  }

  PREPARE_INPUT(inputStat0, IN_STAT0);
  PREPARE_INPUT(inputStat1, IN_STAT1);
  PREPARE_INPUT(inputTStat0, IN_TSTAT0);
  PREPARE_INPUT(inputTStat1, IN_TSTAT1);

#undef PREPARE_INPUT

  if (req->outputMmap.get()) {
    req->outputMmap->lockBuf("VRP", mcam::eBUFFER_USAGE_HW_CAMERA_WRITE |
                                    usageNDD);
    req->mResourceStatus[PerframeYuvMcnr::OUT_MMAP] = PerframeYuvMcnr::USING;
    ss << "outputMmap(" << std::hex << req->outputMmap.get() << std::dec
       << ", s:" << req->outputMmap->getImgSize().w << "x"
       << req->outputMmap->getImgSize().h << "/"
       << req->outputMmap->getBufStridesInBytes(0)
       << ", f:" << req->outputMmap->getImgFormat()
       << ", d:" << req->outputMmap->getColorSpace() << ") ";
  }

  P2A_LOGI("%s", ss.str().c_str());

  io.mIn.mME_L0 = GImg::make(req->inputStat0.get());
  io.mIn.mME_L1 = GImg::make(req->inputStat1.get());
  io.mIn.mME_L0_PREV = GImg::make(req->inputTStat0.get());
  io.mIn.mME_L1_PREV = GImg::make(req->inputTStat1.get());

  io.mOut.mMMAPO = GImg::make(req->outputMmap.get());

  return io;
}

void vrpP2ANode::composeRunCtrl(
  RunCtrl& ctrl, size_t phase, std::shared_ptr<NodeRequest> nodeRequest) {
  FUNCTION_TRACE();
  char ctrlName[8] = {};
  SPRINT(ctrlName, sizeof(ctrlName),
           "vrp%zu-%d", phase, mUserId.second);
  PerframeYuvMcnr* pf =
    static_cast<PerframeYuvMcnr*>(nodeRequest->mRequest->perframe.get());
  bool isNdd = (pf->nddControl)? true : false;

  DumpInfo info;
  info.mNeedDump = isNdd;
  if (info.mNeedDump) {
    info.mIsNdd = isNdd;
    info.mDumpScope.setDumpLevel(DUMP_SCOPE::ALL);
    info.mpCostPort = std::make_shared<CostPort>();
    info.mpUseICGyroBuf = std::make_shared<bool>();
  }
  ctrl.mName = ctrlName;
  ctrl.mDumpInfo = info;

  int64_t count = nodeRequest->mRequest->perframe->concurrentCount;
  int64_t order = nodeRequest->mRequest->perframe->concurrentPriority;
  bool hasConcurrent = (count != 0);

  // Async call of ImgStream
  ctrl.mFunc_ImgStreamAsync = [nodeRequest, this, phase, isNdd](
                                  const ImgParamsSP& params,
                                  const RunInfo& runInfo) {
    FUNCTION_TRACE_F_BEGIN("ImgStreamAsync(%p) ReqId:%d ,Phase:%zu",
      this, nodeRequest->mRequest->requestId, phase)
    char naming[80] = {0};
    auto p_data = new vrpP2ANodeEnqData;  // will be deleted in
                                          // onImgStreamCallbackAsync
    p_data->pNode = this;
    p_data->nodeRequest = nodeRequest;
    p_data->mOnFrameDone = runInfo.mFrameDone;
    p_data->phase = phase;
    p_data->mHwEnqPackCnt = runInfo.mEnqPackCnt.mImgStrm;
    p_data->mIsLastPack = runInfo.mIsLastPack;
    p_data->mNeedDump = isNdd || (mDumpCtrl >= 2);

    params->mpCookie = reinterpret_cast<void*>(p_data);
    params->mpfnCB = vrpP2ANode::onImgStreamCallbackAsync;

    nodeRequest->mTimer_HW[phase].start();
    nodeRequest->incReqRefCnt(phase);

    SPRINT(naming, sizeof(naming), "VRP-%s_HW-cam%d-%d",
            phaseToName(phase), mSensorId, mUserId.second);
    FUNCTION_TRACE_ASYNC_BEGIN(naming, nodeRequest->mRequest->requestId);
    if (!mvpImgStream[phase]->enque(params)) {
      LOGE("phase %zu enque imgstream fail", phase);
    }
    runInfo.notifyEnque();
    C2PSMachine::notifyTaskEnd(this, getC2PSTask(phase));
    FUNCTION_TRACE_F_END()
  };

  ctrl.mFunc_ImgStreamBlocking = [nodeRequest, this, phase](
                                     const ImgParamsSP& params,
                                     const RunInfo& info) {
    FUNCTION_TRACE_F_BEGIN("ImgStreamBlocking(%p) ReqId:%d ,Phase:%zu",
     this, nodeRequest->mRequest->requestId, phase)
    WaitNotifyCB cb;

    params->mpCookie = reinterpret_cast<WaitNotifyCB*>(&cb);
    params->mpfnCB =
      [](const std::shared_ptr<const NSImgStream::ImgParams> p) -> void {
        auto cookie = p->mpCookie;
        if (cc_unlikely(cookie == nullptr)) {
          LOGE("the given cookie is null");
          return;
        }

        WaitNotifyCB* cb = reinterpret_cast<WaitNotifyCB*>(cookie);
        cb->onNotify();
      };

    nodeRequest->mTimer_HW[phase].start();

    {
      FUNCTION_TRACE_F_BEGIN("VRP-%s_HW-cam%d-%d",
        phaseToName(phase), mSensorId, mUserId.second);
      if (!mvpImgStream[phase]->enque(params)) {
        LOGE("phase %zu enque imgstream fail", phase);
      }
      info.notifyEnque();
      cb.wait();
      FUNCTION_TRACE_F_END();
    }
    dumpP2IO(phase, *params, nodeRequest);
    FUNCTION_TRACE_F_END()
  };

  std::weak_ptr<NodeRequest> weak_req = nodeRequest;

  ctrl.mFunc_OverrideISPHal =
  [nodeRequest, phase, this]
  (const ISPParams& params, const RunInfo& runInfo) {
    C2PSTaskExtraParams extraParam = {
      .isDynamicTid = true
    };
    C2PSMachine::notifyTaskStart(this, getC2PSTask(phase), extraParam);

    nodeRequest->mTimer_SW[phase].start();
    mP2GMgr->callISPHal(params, runInfo);
    nodeRequest->mTimer_SW[phase].stop();
  };

  ctrl.mFunc_OverrideFWMVP =
  [reqId = nodeRequest->mRequest->requestId, phase, this]
  (const FWMVPParams& params, const RunInfo& runInfo) {
    FUNCTION_TRACE_F_BEGIN("P2G callFWMVP(%p) ReqId:%d ,Phase:%zu",
        this, reqId, phase)
      mP2GMgr->callFWMVP(params, runInfo);
    FUNCTION_TRACE_F_END()
  };

  ctrl.mFunc_OverrideWMR =
  [reqId = nodeRequest->mRequest->requestId, phase, this]
  (const WMRParams& params, const RunInfo& runInfo) {
    FUNCTION_TRACE_F_BEGIN("P2G callWMR(%p) ReqId:%d ,Phase:%zu",
        this, reqId, phase)
      mP2GMgr->callWMR(params, runInfo);
    FUNCTION_TRACE_F_END()
  };

  ctrl.mFunc_OverrideGyro =
  [reqId = nodeRequest->mRequest->requestId, weak_req, phase, this]
  (const GyroParams& params, const RunInfo& runInfo) {
    if (auto req = weak_req.lock(); req != nullptr)
    FUNCTION_TRACE_F_BEGIN("P2G callGyro(%p) ReqId:%d ,Phase:%zu",
        this, reqId, phase)
      mP2GMgr->callGyro(params, runInfo);
    FUNCTION_TRACE_F_END()
  };

  ctrl.mFunc_RequestInitRef =
  [=, this]() {
    nodeRequest->initReqRefCnt(phase);
  };

  ctrl.mFunc_RequestIncRef =
  [=, this]() {
    nodeRequest->incReqRefCnt(phase);
  };

  ctrl.mFunc_RequestDecRef =
  [=, this]() mutable {
    onPathFinished(phase, nodeRequest);
  };

  ctrl.mTaskQueue = mPhaseQueue[phase];
}

int vrpP2ANode::invokeOnResultCb(std::shared_ptr<Request>&& req) {
  FUNCTION_TRACE();
  if (cc_unlikely(!mOnResultCb)) {
    P2A_LOGE("vrpP2ANode::mOnResultCb hasn't been set");
    return -1;
  }

  dumpImage(req);

  PerframeYuvMcnr* pf = static_cast<PerframeYuvMcnr*>(req->perframe.get());
  char naming[80] = {0};

#define UNLOCK_IMG(img)                                                        \
  if (pf->img.get()) {                                                         \
    pf->img->unlockBuf("VRP");                                                 \
  }

  UNLOCK_IMG(inputMain);
  UNLOCK_IMG(inputScaled0);
  UNLOCK_IMG(inputStat0);
  UNLOCK_IMG(inputTStat0);
  UNLOCK_IMG(inputStat1);
  UNLOCK_IMG(inputTStat1);
  UNLOCK_IMG(inputWarpMap);
  UNLOCK_IMG(inputTWarpMap);
  UNLOCK_IMG(outputMain);
  UNLOCK_IMG(outputMain2);
  UNLOCK_IMG(outputTiny);
  UNLOCK_IMG(outputMmap);
  UNLOCK_IMG(outputConf);

#undef UNLOCK_IMG

  mTimer.updateTimeMark();
  auto fps = mTimer.getFPS();

  int requestNo = req->requestId;
  P2A_LOGI("requestNo %d, fps: %05.2f", requestNo, fps);

  mOnResultCb(std::move(req));
  SPRINT(naming, sizeof(naming), "VRP-Request-cam%d-%d|%d|request:%d",
           mSensorId, mUserId.second, requestNo, requestNo);
  FUNCTION_TRACE_ASYNC_END(naming, requestNo);
  return 0;
}

void vrpP2ANode::onImgStreamCallbackAsync(
    const std::shared_ptr<const NSImgStream::ImgParams> p) {
  auto cookie = p->mpCookie;
  if (cc_unlikely(cookie == nullptr)) {
    LOGE("invalid cookie(NULL) from IImgStream::ImgParams");
    return;
  }

  vrpP2ANodeEnqData* data = reinterpret_cast<vrpP2ANodeEnqData*>(cookie);
  auto phase = data->phase;
  auto reqId = data->nodeRequest->mRequest->requestId;
  auto& timer = data->nodeRequest->mTimer_HW[phase];
  auto& execTime = data->nodeRequest->mExecTime_HW[phase];
  auto& vrpP2ANode = data->pNode;
  auto sensorId = vrpP2ANode->mSensorId;
  auto userId = vrpP2ANode->mUserId.second;
  //

  timer.stop();
  execTime += timer.getRecordMS();
  LOGD("(vrp%d) requestNo %d, phase %d driver callback, hw time: %u, "
       "pack: %d, last pack: %d",
        userId, reqId, phase, timer.getRecordMS(),
        data->mHwEnqPackCnt, data->mIsLastPack);

  char naming[80] = {0};

  SPRINT(naming, sizeof(naming), "VRP-%s_HW-cam%d-%d",
          phaseToName(phase), sensorId, userId);
  FUNCTION_TRACE_ASYNC_END(naming, reqId);

  if (data->mNeedDump) {
    CTM::CentralTaskMgr::asyncPost(
      vrpP2ANode->mPostCbTaskQueue[phase],
      [=]() {
        vrpP2ANode->doPostCbTask(p);
      });
  } else {
    vrpP2ANode->doPostCbTask(p);
  }
}

void vrpP2ANode::drawDebug(PerframeYuvMcnr* pf) {
#define DRAW_DEBUG(img)                                                        \
  if (pf->img.get()) {                                                         \
    mDrawUtil.draw(                                                            \
      pf->img.get(), pf->inputHalMeta.get(), pf->outputHalMeta.get(),          \
      pf->inputAppMeta.get());                                                 \
  }

  DRAW_DEBUG(outputMain);
  DRAW_DEBUG(outputMain2);
  DRAW_DEBUG(outputTiny);
  DRAW_DEBUG(outputMmap);
  DRAW_DEBUG(outputConf);

#undef DRAW_DEBUG
}

void
vrpP2ANode::
doPostCbTask(const std::shared_ptr<const NSImgStream::ImgParams> p) {
  auto cookie = p->mpCookie;
  if (cc_unlikely(cookie == nullptr)) {
    LOGE("invalid cookie(NULL) from IImgStream::ImgParams");
    return;
  }

  vrpP2ANodeEnqData* data = reinterpret_cast<vrpP2ANodeEnqData*>(cookie);
  auto phase = data->phase;

  PerframeYuvMcnr* pf =
    static_cast<PerframeYuvMcnr*>(data->nodeRequest->mRequest->perframe.get());

  data->pNode->drawDebug(pf);
  data->mOnFrameDone.notify();
  data->pNode->dumpP2IO(phase, *p, data->nodeRequest);
  data->pNode->onPathFinished(phase, data->nodeRequest);

  delete data;
}

void
vrpP2ANode::
onPathFinished(size_t phase, std::shared_ptr<NodeRequest>& nodeReq) {
  if (nodeReq->decReqRefCnt(phase))
    return;

  auto nodeRequest = nodeReq;

  FUNCTION_TRACE();
  P2A_LOGD2("requestNo %d run phase %zu -",
             nodeRequest->mRequest->requestId, phase);
  char naming[80] = {0};
  auto reqId = nodeRequest->mRequest->requestId;

  if (nodeRequest->isLastRun()) {
    doPostProc(nodeRequest);
    std::stringstream ss;
    if (!isUserLevel()) {
      for (int i = 0; i < NUM_OF_PHASE; i++) {
        auto time_sw = nodeRequest->mTimer_SW[i].getRecordMS();
        auto time_hw = nodeRequest->mExecTime_HW[i];
        ss << i << "(sw:" << time_sw << "/hw:" << time_hw << "), ";
      }

      P2A_LOGD("requestNo %d, execution time: %s",
                nodeRequest->mRequest->requestId, ss.str().c_str());
    }

    invokeOnResultCb(std::move(nodeRequest->mRequest));
    // the flight should land
    auto b = mInflightQueue.landed(nodeRequest->getFlightId());

    if (cc_unlikely(b == false)) {
      P2A_LOGW("Flight %llu not found in InflightQueue",
           nodeRequest->getFlightId());
    }
  }
  // release resources held by runctrl
  nodeRequest->mRunCtrl[phase] = RunCtrl();
  mP2GMgr->recycle(nodeRequest->mPathTable.mPaths[phase],
                   nodeRequest->mLog.getLogFrameID(),
                   phaseToName(phase));

  SPRINT(naming, sizeof(naming), "VRP-%s-cam%d-%d|%d|request:%d",
    phaseToName(phase), mSensorId, mUserId.second, reqId, reqId);
  FUNCTION_TRACE_ASYNC_END(naming, reqId);
}

void vrpP2ANode::doPostProc(std::shared_ptr<NodeRequest>& nodeRequest) {
  PerframeYuvMcnr* pf =
      static_cast<PerframeYuvMcnr*>(nodeRequest->mRequest->perframe.get());
  if (mIsHdr10) {
    auto configYuvMcnr = static_cast<ConfigYuvMcnr*>(mConfig.get());
    if (configYuvMcnr->enableHdr10Meta) {
      if (pf->outputMain && nodeRequest->mTccso1) {
        auto tccsoMain = nodeRequest->mTccso1->getBufPtr();
        auto outputMain = pf->outputMain.get();
        auto appMetaOut = pf->outputAppMeta.get();
        mHdrHelper.updateHDR10pMetadata(
          tccsoMain,
          outputMain,
          configYuvMcnr->outputMain->getDynamicRangeProfile(),
          appMetaOut);
      }
      if (pf->outputMain2 && nodeRequest->mTccso2) {
        auto tccsoMain2 = nodeRequest->mTccso2->getBufPtr();
        auto outputMain2 = pf->outputMain2.get();
        auto appMetaOut = pf->outputAppMeta.get();
        mHdrHelper.updateHDR10pMetadata(
          tccsoMain2,
          outputMain2,
          configYuvMcnr->outputMain2->getDynamicRangeProfile(),
          appMetaOut);
      }
    }
  }
}

void vrpP2ANode::getDumpCtrl() {
  mForceNdd = NSCam::Utils::Properties::property_get_int32(
              "vendor.debug.camera.vrp.force.ndd", 0);
  // 1: in/out, 2: per run p2 io, 3: force ndd
  mDumpCtrl = NSCam::Utils::Properties::property_get_int32(
              "vendor.debug.camera.vrp.dump", 0);
  // 1: enable intermediate port, e.g. img3o, wpeo
  mProbeDL = NSCam::Utils::Properties::property_get_int32(
              "vendor.debug.fpipe.mcnr.probe_dl", 0);
  P2A_LOGI("mForceNdd(%d), mDumpCtrl(%d), mProbeDL(%d)",
                            mForceNdd, mDumpCtrl, mProbeDL);
}

inline bool vrpP2ANode::isPerframeDumpEnable() {
  // 1: in/out, 2: per run p2 io, 3: force ndd
  bool enableDump = false;
  if (mDumpCtrl)
    enableDump = NSCam::Utils::Properties::property_get_int32(
                  "vendor.debug.camera.vrp.dump.start", 0);
  return enableDump;
}

void vrpP2ANode::dumpP2IO(int phase, const NSImgStream::ImgParams& params,
                          const std::shared_ptr<NodeRequest>& nodeRequest) {
  if (mDumpCtrl < 2 || !isPerframeDumpEnable())
    return;
  PerframeYuvMcnr* pf =
    static_cast<PerframeYuvMcnr*>(nodeRequest->mRequest->perframe.get());
  auto& frameParams = params.mvFrameParams;
  for (auto& f : frameParams) {
    auto out = f.mvOut;

    for (auto& o : out) {
      if (o.mBuffer) {
        auto fmt = o.mBuffer->getImgFormat();

        char path[256] = {};
        SPRINT(path, sizeof(path),
            "/data/vendor/camera_dump/vrpmcnr-%04d-%d-p%d-%s-PW%dx%d-%zu.%s",
            nodeRequest->mRequest->requestId, pf->customHint, phase,
            NSCam::NSCamFeature::NSFeaturePipe::P2G::toName(
              (NSImgStream::IMG_PORT)o.mPortIdx),
            o.mBuffer->getImgSize().w, o.mBuffer->getImgSize().h,
            o.mBuffer->getBufStridesInBytes(0),
            Utils::Format::queryImageFormatName(fmt).c_str());

        o.mBuffer->saveToFile(path);
        P2A_LOGD("dump req %d, phase %d img: %s",
                  nodeRequest->mRequest->requestId, phase, path);
      }
    }

    auto in = f.mvIn;
    for (auto& i : in) {
      if (i.mBuffer) {
        auto fmt = i.mBuffer->getImgFormat();

        char path[256] = {};
        SPRINT(path, sizeof(path),
            "/data/vendor/camera_dump/vrpmcnr-%04d-%d-p%d-%s-PW%dx%d-%zu.%s",
            nodeRequest->mRequest->requestId, pf->customHint, phase,
            NSCam::NSCamFeature::NSFeaturePipe::P2G::toName(
              (NSImgStream::IMG_PORT)i.mPortIdx),
            i.mBuffer->getImgSize().w, i.mBuffer->getImgSize().h,
            i.mBuffer->getBufStridesInBytes(0),
            Utils::Format::queryImageFormatName(fmt).c_str());

        i.mBuffer->saveToFile(path);
        P2A_LOGD("dump req %d, phase %d img: %s",
                  nodeRequest->mRequest->requestId, phase, path);
      }
    }
  }
}

void vrpP2ANode::setNDDData(NSCam::TuningUtils::NddData &nddData,
                            PerframeYuvMcnr* req) {
  auto pMeta = req->inputHalMeta.get();
  auto nddControl = req->nddControl;
  auto sensorId = req->sensorId;
  if (nddControl) {
    if (mNDD && pMeta) {
      IMetadata::setEntry<MINT32>(
        pMeta, MTK_NDD_CORE_ENGINE_ID, CoreDevType::STREAM_DEV);

      auto coreEngineFunc =
        (req->customHint == 0x1002) ? eCoreEngineInfo::k2PASS_MCNR_1RUN :
        (req->customHint == 0x1003) ? eCoreEngineInfo::k2PASS_MCNR_2RUN :
        (req->fid == FID_HWME) ? eCoreEngineInfo::kHWME :
        eCoreEngineInfo::kMCNR;
      IMetadata::setEntry<MINT32>(pMeta, MTK_NDD_CORE_ENGINE_FUNC,
                                  static_cast<MINT32>(coreEngineFunc));

      auto category = NSCam::TuningUtils::eCategory::kSTREAMING;
      mNDD->query_ndd_info(*pMeta, category, nddData);
      nddData.sensorId = static_cast<NSCam::TuningUtils::eSensorId>(sensorId);
      if (mNDD->is_enable_ndd())
        mNDD->dump_buffer(*pMeta);
    }
  }
  P2A_LOGD("ndd control: %d, sensorId: %d, action: %d",
        nddControl, sensorId, nddData.action);
}

void vrpP2ANode::updateTuningFeature(const PerframeYuvMcnr* req) {
  int64_t halFeature = 0;
  bool useCustom = false;
  if (IMetadata::getEntry(
        req->inputHalMeta.get(), MTK_FEATURE_STREAMING, halFeature)) {
    P2A_LOGD("get MTK_FEATURE_STREAMING(%" PRId64 ") from in hal meta. "
             "skip updating tuning feature", halFeature);
  } else {
    useCustom = true;
    int64_t feature = 0;
    if (!IMetadata::getEntry<MINT64>(req->inputAppMeta.get(),
                                    MTK_POSTPROCDEV_VSE_FEATURE_HINT,
                                    feature)) {
      feature = MTK_POSTPROCDEV_VSE_FEATURE_HINT_PREVIEW;
      P2A_LOGD(
        "get MTK_POSTPROCDEV_VSE_FEATURE_HINT failed, use default %" PRId64 "",
        feature);
    }
    halFeature = postprocDevToHalFeature(feature);
    IMetadata::setEntry(req->inputHalMeta.get(),
                        MTK_FEATURE_STREAMING,
                        halFeature);
    P2A_LOGD(
      "cannot get MTK_FEATURE_STREAMING, use custom(%" PRId64 ")", feature);
  }

  EMappingScenario mappingScenario = eMappingScenario_Preview;
  if (halFeature & NSCam::NSPipelinePlugin::MTK_STREAMING_FEATURE_VIDEO) {
    mappingScenario = eMappingScenario_Video;
  }

  if (useCustom) {
    MTKFeatureMapper* pMapper = MTKFeatureMapper::getInstance();
    pMapper->updateMtkTuningFeatureIndex(req->inputHalMeta.get(),
                                          false/* isPhysical*/,
                                          mappingScenario,
                                          eSensorComb_Single,
                                          "VRP");
  }

  // MCNR CShot set tuning feature as preview
  if (req->tuningAction ==
        static_cast<uint32_t>(NSIspTuning::EAction_Capture)) {
    if (IMetadata::setEntry<MINT64>(
          req->inputHalMeta.get(), MTK_TUNING_FEATURE_CAPTURE_HINT,
          NSIspTuning::EFeature_Preview) == METADATA_OK) {
      P2A_LOGD("MCNR CShot set preview feature to metadata");
    } else {
      P2A_LOGE("Failed to set tuning feature");
    }
  }

  // after feature mapper
  mRecorderUtil.writeScenarioRecorderResult(
    req, (mappingScenario == eMappingScenario_Preview) ?
         "CamActPrv" : "CamActRecord");
}

inline const char* vrpP2ANode::nddControlToName(int nddControl) {
  switch (nddControl) {
    case MTK_POSTPROCDEV_VSE_NDD_CONTROL_PREVIEW:
      return "vrp-preview";
    case MTK_POSTPROCDEV_VSE_NDD_CONTROL_ANALYSIS:
      return "vrp-analysis";
    case MTK_POSTPROCDEV_VSE_NDD_CONTROL_AUXILIARY:
      return "vrp-auxiliary";
    default:
      return "vrp-unknown";
  }
}

int64_t vrpP2ANode::postprocDevToHalFeature(int64_t feature) {
  int64_t streamingFeature = 0;
  if (feature & MTK_POSTPROCDEV_VSE_FEATURE_HINT_PREVIEW) {
    streamingFeature |= NSCam::NSPipelinePlugin::MTK_STREAMING_FEATURE_PREVIEW;
  }
  if (feature & MTK_POSTPROCDEV_VSE_FEATURE_HINT_VIDEO) {
    streamingFeature |= NSCam::NSPipelinePlugin::MTK_STREAMING_FEATURE_VIDEO;
  }
  if (feature & MTK_POSTPROCDEV_VSE_FEATURE_HINT_EIS) {
    streamingFeature |= NSCam::NSPipelinePlugin::MTK_STREAMING_FEATURE_EIS;
  }
  if (feature & MTK_POSTPROCDEV_VSE_FEATURE_HINT_VHDR) {
    streamingFeature |= NSCam::NSPipelinePlugin::MTK_STREAMING_FEATURE_VHDR;
  }
  if (feature & MTK_POSTPROCDEV_VSE_FEATURE_HINT_E2EHDR) {
    streamingFeature |= NSCam::NSPipelinePlugin::MTK_STREAMING_FEATURE_E2EHDR;
  }
  if (feature & MTK_POSTPROCDEV_VSE_FEATURE_HINT_VSDOF) {
    streamingFeature |= NSCam::NSPipelinePlugin::MTK_STREAMING_FEATURE_VSDOF;
  }

  P2A_LOGD2("postprocDev feature=0x%" PRIx64 ", halFeature=0x%" PRIx64 "",
        feature, streamingFeature);

  return streamingFeature;
}

int32_t vrpP2ANode::toTransform(const uint32_t rotate, const uint32_t flip) {
  if (flip == 0 /* flip: none */) {
    if (rotate == 0)
      return 0;  // do nothing about flip and rotate
    if (rotate == 90)
      return eTransform_ROT_90;  // 4
    if (rotate == 180)
      return eTransform_ROT_180;  // 3
    if (rotate == 270)
      return eTransform_ROT_270;  // 7
  }

  if (flip == 1 /* flip: vertical */) {
    if (rotate == 0)
      return eTransform_FLIP_V;  // 2
    if (rotate == 90)
      return eTransform_FLIP_V | eTransform_ROT_90;  // 6
    if (rotate == 180) {
      P2A_LOGD2("original setting: (flip, rotate) = (v, 180), "
                 "mapping to (h, 0) to fit driver enum");
      return eTransform_FLIP_H;
    }
    if (rotate == 270) {
      P2A_LOGD2("original setting: (flip, rotate) = (v, 270), "
                 "mapping to (h, 90) to fit driver enum");
      return eTransform_FLIP_H | eTransform_ROT_90;
    }
  }

  if (flip == 2 /* flip: horizontal */) {
    if (rotate == 0)
      return eTransform_FLIP_H;  // 1
    if (rotate == 90)
      return eTransform_FLIP_H | eTransform_ROT_90;  // 5
    if (rotate == 180) {
      P2A_LOGD2("original setting: (flip, rotate) = (h, 180), "
                 "mapping to (v, 0) to fit driver enum");
      return eTransform_FLIP_V;
    }
    if (rotate == 270) {
      P2A_LOGD2("original setting: (flip, rotate) = (h, 270), "
                 "mapping to (v, 90) to fit driver enum");
      return eTransform_FLIP_V | eTransform_ROT_90;
    }
  }

  P2A_LOGE("not supported setting: (flip, rotate) = (%d, %d)", flip, rotate);
  return 0;
}

void vrpP2ANode::updateTuningHint(
  int32_t tuningHint, IMetadata* appMeta, IMetadata* halMeta) {
  int32_t ispHint = -1;
  switch (tuningHint) {
    case CUSTOM_HINT_PASS1:
      ispHint = NSIspTuning::ECustomFeature_Streaming_moon_cat;
      break;
    case CUSTOM_HINT_PASS2:
      ispHint = NSIspTuning::ECustomFeature_Streaming_need_ion;
      break;
    default:
      ispHint = tuningHint;
  }
  if (ispHint != -1) {
    IMetadata::setEntry<MINT32>(
      appMeta, MTK_CONTROL_STREAMING_HINT_FOR_CUSTOM_TUNING, ispHint);
    IMetadata::setEntry<MINT32>(
      halMeta, MTK_NDD_CUSTOM_HINT, ispHint);
    P2A_LOGI("update MTK_CONTROL_STREAMING_HINT_FOR_CUSTOM_TUNING, "
             "cust(%d) isp(%d)", tuningHint, ispHint);
  }
}

bool vrpP2ANode::isPFTAllowed(const Vrp::ConfigYuvMcnr* cfg) {
  return (cfg->customHint != CUSTOM_HINT_PASS1 &&
          cfg->fid != FID_HWME);
}

bool vrpP2ANode::isEnableDraw() {
  return mDrawUtil.isEnableDraw() && isEnableDebug();
}

bool vrpP2ANode::isEnableDebug() {
  auto configYuvMcnr = static_cast<ConfigYuvMcnr*>(mConfig.get());
  auto customHint = configYuvMcnr->customHint;
  switch (mDebugPass) {
    case 0:
      return (customHint == -1 || customHint == CUSTOM_HINT_PASS2);
    case 1:
      return (customHint == CUSTOM_HINT_PASS1);
    case 2:
      return (customHint == CUSTOM_HINT_PASS2);
    default:
      return false;
  }
}

void vrpP2ANode::dumpImage(const std::shared_ptr<Request>& req) {
  if (mDumpCtrl < 1 || !isPerframeDumpEnable())
    return;

  PerframeYuvMcnr* pf = static_cast<PerframeYuvMcnr*>(req->perframe.get());

#define DUMP_IMG(bufName) \
  if (pf->bufName) { \
    char path[256] = {}; \
    auto& img = pf->bufName; \
    auto fmt = img->getImgFormat(); \
    SPRINT(path, sizeof(path), \
             "/data/vendor/camera_dump/vrpmcnr-%04d-%d-" \
             #bufName"-PW%dx%d-%zu.%s", \
             req->requestId, pf->customHint, \
             img->getImgSize().w, img->getImgSize().h, \
             img->getBufStridesInBytes(0), \
             Utils::Format::queryImageFormatName(fmt).c_str()); \
    img->saveToFile(path); \
    P2A_LOGD("dump req %d, output: %s", req->requestId, path); \
  }

  DUMP_IMG(outputMain);
  DUMP_IMG(outputMain2);
  DUMP_IMG(outputTiny);

  DUMP_IMG(inputMain);
  DUMP_IMG(inputScaled0);
  DUMP_IMG(inputStat0);
  DUMP_IMG(inputTStat0);
  DUMP_IMG(inputWarpMap);
  DUMP_IMG(inputTWarpMap);

  DUMP_IMG(outputMmap);
  DUMP_IMG(outputConf);
}

C2PSInternalTask vrpP2ANode::getC2PSTask(int phase) {
  switch (phase) {
    case 1:
      return C2PSInternalTask::TASK_MESW;
    case 2:
      return C2PSInternalTask::TASK_DSSW;
    case 3:
      return C2PSInternalTask::TASK_DIPSW;
    default:
      return C2PSInternalTask::TASK_NONE;
  }
}

};  // namespace Vrp
};  // namespace NSCam
