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

#define LOG_TAG "MtkCam/CamCtrl"

#include "../../../../hw/camsys/cam_ctrl/CamFlow/CamAssist.h"

#include <algorithm>
#include <memory>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include "mtkcam-core/hw/external/IExternalIsp.h"
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
namespace NSCam {
namespace camsys {
namespace camctrl {

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
// CamAssist_Configurer
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
void CamAssist_Configurer::operator()(void) {
  U_if(!mspExeCtx) {
    LL0("(!mspExeCtx)");
    return;
  }
  uint32_t const& mode = mspExeCtx->mMode;
  mspExeCtx->mJobCondReadyToInform = (uint32_t)(JobReadyCondition::Non);
  mspExeCtx->mJobCondReadyToQueue = (uint32_t)(JobReadyCondition::Non);
  uint32_t job_cond_base = 0;  // common for ReadyToInform and ReadyToQueue
  switch (mode) {
    case CAM_CTRL_MODE_SIMPLE:  // always in passive mode
      job_cond_base |= (uint32_t)(JobReadyCondition::Buf);
      break;
    case CAM_CTRL_MODE_TRIVIAL:  // always in passive mode
      job_cond_base |= (uint32_t)(JobReadyCondition::Buf);
      job_cond_base |= (uint32_t)(JobReadyCondition::Aaa);
      break;
    case CAM_CTRL_MODE_OFFLINE:  // always in passive mode
      job_cond_base |= (uint32_t)(JobReadyCondition::Buf);
      job_cond_base |= (uint32_t)(JobReadyCondition::Isp);
      break;
    case CAM_CTRL_MODE_NORMAL:  // no common base condition
    default:
      break;
  }
  //
  uint32_t job_cond_inform = job_cond_base;
  switch (mode) {
    case CAM_CTRL_MODE_NORMAL:
      if (!mspExeCtx->mbPassiveExecution) {
        job_cond_inform |= (uint32_t)(JobReadyCondition::Buf);
        job_cond_inform |= (uint32_t)(JobReadyCondition::Isp);
        job_cond_inform |= (uint32_t)(JobReadyCondition::Aaa);
      } else {  // in passive mode
        job_cond_inform |= (uint32_t)(JobReadyCondition::Aaa_Notify);
      }
      break;
    default:
      break;
  }
  mspExeCtx->mJobCondReadyToInform = job_cond_inform;
  //
  uint32_t job_cond_queue = job_cond_base;
  switch (mode) {
    case CAM_CTRL_MODE_NORMAL:
      job_cond_queue |= (uint32_t)(JobReadyCondition::Buf);
      job_cond_queue |= (uint32_t)(JobReadyCondition::Isp);
      job_cond_queue |= (uint32_t)(JobReadyCondition::Aaa);
      break;
    default:
      break;
  }
  mspExeCtx->mJobCondReadyToQueue = job_cond_queue;
  //
  // configure workable Cam-Buf set
  auto add_buf = [&](uint32_t cam_buf) -> void {
    mspExeCtx->mWorkableCamBufSet |= (1 << cam_buf);
  };
  mspExeCtx->mWorkableCamBufSet = 0x0;
  switch (mode) {
    case CAM_CTRL_MODE_NORMAL:
      for (uint32_t t = CAM_BUF_1ST; t < CAM_BUF_NUM; t++) {
        add_buf((uint32_t)(t));  // all CAM_BUF are workable
      }
      break;
    case CAM_CTRL_MODE_OFFLINE:
      add_buf((uint32_t)(CAM_BUF_CFG));
      break;
    case CAM_CTRL_MODE_SIMPLE:
    case CAM_CTRL_MODE_TRIVIAL:
    default:
      break;
  }
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
// CamAssist_JobHelper
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

/******************************************************************************
 *
 ******************************************************************************/
jobid_t CamAssist_JobHelper::genPadJobId(int32_t manualPrefix) {
  U_if(!mspNumMgr) {
    MY_LOGE("(!mspNumMgr)");
    return JOB_ID_UNDEF;
  }
  if (manualPrefix != REQ_ID_UNDEF) {
    return mspNumMgr->genJobId(manualPrefix, REQ_ID_UNDEF);
  }
  JobNumMgr::Presetor pst(mspNumMgr);
  pst.reply(true);
  return pst.getJobId();
}

/******************************************************************************
 *
 ******************************************************************************/
void CamAssist_JobHelper::padJobCreate(SpJob& rSpJob,
                                       bool initial,
                                       jobid_t pendingJid,
                                       jobid_t jobId,
                                       int32_t manualPrefix) {
  LL2();
  jobid_t job_id = jobId;
  if (job_id == JOB_ID_UNDEF) {
    job_id = genPadJobId(manualPrefix);
  }
  LL1("set:" JID_STR " - get:" JID_STR, JID_NUM(jobId), JID_NUM(job_id));
  if (mspExeCtx->mspPipeDrv->isOffline()) {
    rSpJob = std::make_shared<StreamJob>(mLog,
        std::in_place_type<RawPipeJob_T>);
  } else {
    rSpJob = std::make_shared<StreamJob>(mLog,
        std::in_place_type<SenPipeJob_T>);
  }
  U_if(!rSpJob || job_id == JOB_ID_UNDEF) {
    MY_LOGE("(!rSpJob) or invalid job_id(" JID_STR ")", JID_NUM(job_id));
    return;
  }
  U_if(!mspExeCtx) {
    LL0("(!mspExeCtx)");
    return;
  }
  rSpJob->setup(job_id);
  rSpJob->mopSensorMode = mspExeCtx->mopSensorMode;
  rSpJob->mbVhdrFusEnable = mspExeCtx->mbRealVhdrFusEnable;
  rSpJob->mbDolFusEnable = mspExeCtx->mbRealDolFusEnable;
  rSpJob->mupPadMetaSet.reset();
  rSpJob->mupPadMetaSet = std::make_unique<mtk_hal3a_metaset>();
  U_if(!rSpJob->mupPadMetaSet) {
    MY_LOGE("(!rSpJob->mupPadMetaSet) job_id(" JID_STR ")", JID_NUM(job_id));
    return;
  }
  rSpJob->mupPadMetaSet->dummy = true;
  rSpJob->mupPadMetaSet->skip_exposure_setting = initial;
  rSpJob->mupPadMetaSet->dummy_generated_by_request_id = pendingJid;
  rSpJob->mvpSetting.resize(rSpJob->mFrameNumSet.size());
  L_if(rSpJob->mopSensorMode.has_value())
    LL2(JID_STR " sensor mode (%d)", JID_NUM(rSpJob->id()),
      rSpJob->mopSensorMode.value());
}

/******************************************************************************
 *
 ******************************************************************************/
void CamAssist_JobHelper::padJobDestroy(SpJob& rSpJob) {
  LL2();
  U_if(!rSpJob) {
    LL0("(!rSpJob)");
    return;
  }
  jobStoreBufUninit(rSpJob);
  rSpJob->mupPadMetaSet.reset();
  rSpJob.reset();
}

/******************************************************************************
 *
 ******************************************************************************/
bool CamAssist_JobHelper::reqJobReceiving(
    SpJob& rSpJob,
    std::shared_ptr<ICamCtrlJobber>& spJobber,
    int32_t manualPrefix) {
  U_if(!spJobber) {
    LL0("(!spJobber)");
    return false;
  }
  U_if((!mspExeCtx) || (!mspExeCtx->mspNumMgr) || (!mspExeCtx->mspPipeDrv)) {
    LL0("(!mspExeCtx) || (!mspNumMgr) || (!mspPipeDrv)");
    return false;
  }
  CAM_TRACE_F_LV(mspExeCtx->mbTraceDebug, "reqJobReceiving");
  LL3("JobReceiving: Jobber: %d", spJobber->id());
  if (mspExeCtx->mspPipeDrv->isOffline()) {
    rSpJob = std::make_shared<StreamJob>(mLog,
        std::in_place_type<RawPipeJob_T>);
  } else {
    rSpJob = std::make_shared<StreamJob>(mLog,
        std::in_place_type<SenPipeJob_T>);
  }
  U_if(!rSpJob) {
    LL0("(!rSpJob)");
    return false;
  }
  rSpJob->mspJobber = spJobber;
  U_if(!(rSpJob->mspJobber)) {
    LL0("(!(rSpJob->mspJobber))");
    return false;
  }
  rSpJob->mspCtrlJob = rSpJob->mspJobber->acquireJobLock(mspExeCtx->getName());
  U_if(!(rSpJob->mspCtrlJob)) {
    LL0("(!(rSpJob->mspCtrlJob))");
    return false;
  }
  //
  if (manualPrefix != REQ_ID_UNDEF) {
    rSpJob->setup(mspExeCtx->mspNumMgr->genJobId(manualPrefix,
                                                rSpJob->mspCtrlJob->mQid));
  } else {
    rSpJob->setup(mspExeCtx->mspNumMgr->acquireJobId(mspExeCtx->getLastSofSn(),
                                                    rSpJob->mspCtrlJob->mQid));
  }
  rSpJob->mbTrivialAaaSetting = (mspExeCtx->mMode == CAM_CTRL_MODE_TRIVIAL);
  rSpJob->mvpSetting.resize(rSpJob->mFrameNumSet.size());
  LL2("ccJob(%d)-Frame[%zu]-Meta[%zu]-Info[%zu] " JID_STR,
      rSpJob->mspCtrlJob->mQid, rSpJob->mspCtrlJob->mFrameSet.size(),
      rSpJob->mspCtrlJob->mMetaSet.size(), rSpJob->mspCtrlJob->mInfoSet.size(),
      JID_NUM(rSpJob->id()));
  return true;
}

/******************************************************************************
 *
 ******************************************************************************/
bool CamAssist_JobHelper::reqJobReleasing(
    SpJob& rSpJob,
    std::shared_ptr<ICamCtrlJobber>& spJobber) {
  U_if((!mspExeCtx)) {
    LL0("(!mspExeCtx)");
    return false;
  }
  CAM_TRACE_F_LV(mspExeCtx->mbTraceDebug, "reqJobReleasing");
  U_if(!rSpJob) {
    LL0("(!rSpJob)");
    return false;
  }
  LL3("JobReleasing: SpJob:" JID_STR, JID_NUM(rSpJob->id()));
  U_if(!(rSpJob->mspJobber) || !(rSpJob->mspCtrlJob)) {
    LL0("(!(mspJobber&&mspCtrlJob))");
    return false;
  }
  jobStoreBufUninit(rSpJob);
  if (rSpJob->mspJobber->releaseJobUnlock(rSpJob->mspCtrlJob)) {
    spJobber = rSpJob->mspJobber;
  } else {
    LL0("releaseJobUnlock fail - return false");
    return false;
  }  // rSpJob.mspCtrlJob has been reset in releaseJobUnlock()
  rSpJob->mspJobber.reset();
  return true;
}

/******************************************************************************
 *
 ******************************************************************************/
void CamAssist_JobHelper::jobStoreBufInit(SpJob& rSpJob) {
  U_if(!mspExeCtx) {
    LL0("(!mspExeCtx)");
    return;
  }
  U_if(!rSpJob) {
    LL0("(!rSpJob)");
    return;
  }
  LL3("init:" JID_STR, JID_NUM(rSpJob->id()));
  rSpJob->mvJobBufAtt = mspExeCtx->mvCfgBufAtt;
  // it can modify Buffer-Attribute here for specific job/buffer path/delivery
  for (uint32_t t = CAM_BUF_1ST; t < CAM_BUF_NUM; t++) {
    LL3("BufAtt[x%X]" JID_STR, rSpJob->mvJobBufAtt[t], JID_NUM(rSpJob->id()));
    if (!(rSpJob->isBufOn(t)))
      continue;
    if (!(mspExeCtx->mvStoreBuf[t]))
      continue;
    U_if(!rSpJob->mopSensorMode.has_value())
      continue;
    auto spStorageBuffer =
      mspExeCtx->mvStoreBuf[t]->getStorageBuffer(rSpJob->mopSensorMode.value());
    if (!spStorageBuffer)
      continue;
    if (!rSpJob->isBufAttrib(t, BufAtt::Group_Enq))
      continue;
    auto pBuf = spStorageBuffer->subscribe();
    if (mspExeCtx->mDisableEnQAndSend.load(std::memory_order_acquire)) {
      LL0("Already flush");
      return;
    }
    U_if(pBuf == nullptr) {
      LL0("(!mvSubBuf[%d])", t);
      MY_LOGA(false, "CANNOT acquire available buffer");
      return;
    }
    if (mLog.Lv >= LOG_LV1) {
      pBuf->storeStreamJobId(rSpJob->id());
      pBuf->updateBufState(CAM_BUF_CAMCTRL, t, rSpJob->id());
    }
    {
      std::lock_guard l(rSpJob->mBufMtx);
      rSpJob->mvSubBuf[t] = std::move(pBuf);
    }
  }
}

/******************************************************************************
 *
 ******************************************************************************/
void CamAssist_JobHelper::jobStoreBufUninit(SpJob& rSpJob) {
  U_if(!mspExeCtx) {
    LL0("(!mspExeCtx)");
    return;
  }
  U_if(!rSpJob) {
    LL0("(!rSpJob)");
    return;
  }
  LL3("uninit:" JID_STR, JID_NUM(rSpJob->id()));
  LL3("[CamBuf] reset +++");
  for (uint32_t t = CAM_BUF_1ST; t < CAM_BUF_NUM; t++) {
    std::lock_guard l(rSpJob->mBufMtx);
    rSpJob->mvSubBuf[t].reset();
  }
  LL3("[CamBuf] reset ---");
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
// CamAssist_BufMapper
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

/******************************************************************************
 *
 ******************************************************************************/
void CamAssist_BufMapper::operator()(uint16_t sensorMode) {
  editConfiguration();
  prepareConfiguration();
  applyConfiguration(sensorMode);
}

/******************************************************************************
 *
 ******************************************************************************/
void CamAssist_BufMapper::editConfiguration(void) {
  U_if(!mspExeCtx) {
    MY_LOGF("[Assert] (!mspExeCtx)");
    return;
  }
  auto& camInit = mspExeCtx->mCamInit;
  auto pExternalIsp = NSCam::external::IExternalIsp::loadModule();
//
#if 0
  auto user_assign = [&](CamCtrlCfg::AppointData::BufSrc const src,
                         CamAssist_BufMapper::Cfg& rCfg) -> void {
    if (src == CamCtrlCfg::AppointData::BufSrc::UserProvided) {
      rCfg.mAttrib |= (uint32_t)(BufAtt::FromUser);
    } else if (src == CamCtrlCfg::AppointData::BufSrc::PrivateProtected) {
      rCfg.mAttrib |= (uint32_t)(BufAtt::Secure);
      rCfg.mSecType = (uint32_t)(SecType::mem_protected);
    } else if (src == CamCtrlCfg::AppointData::BufSrc::PrivateSecure) {
      rCfg.mAttrib |= (uint32_t)(BufAtt::Secure);
      rCfg.mSecType = (uint32_t)(SecType::mem_secure);
    }
  };
#endif
  auto has_buf = [&](uint32_t cam_buf) -> bool {
    return (mspExeCtx->mWorkableCamBufSet & (1 << cam_buf)) ? true : false;
  };
  auto incPrivateDmaSize = [&](uint32_t sensorMode) -> void {
    auto it = mspExeCtx->mPrivateDmaSizeMap.find(sensorMode);
    if (it != mspExeCtx->mPrivateDmaSizeMap.end())
      it->second++;
    else
      mspExeCtx->mPrivateDmaSizeMap.emplace(sensorMode, 1);
  };
  //
  if (has_buf((uint32_t)CAM_BUF_CFG)) {
    CamAssist_BufMapper::Cfg& rCfg = mvBufCfg[CAM_BUF_CFG];
    auto dma = (int32_t)(camcoordinator::PrivateDma::CFG);
    std::unordered_map<int32_t, std::vector<CamAssist_BufMapper::Info>> res;
    query(dma, res);
    if (res.empty()) {
      LL0("[NotSupport] getPrivateNodeInfo[%d]", dma);
    } else {
      rCfg.mAttrib |= (uint32_t)(BufAtt::On);
      rCfg.mAttrib |= (uint32_t)(BufAtt::Group_Enq);
      // prvDma 1-to-1 nodeId
      L_if(!res.begin()->second.empty())
        rCfg.mNodeID = (int32_t)(res.begin()->second[0].mNodeId);
      rCfg.mDmaID = dma;
      {
        std::lock_guard l(mspExeCtx->mPrivateDmaMapMtx);
        mspExeCtx->mPrivateDmaMap.emplace(rCfg.mNodeID, CAM_BUF_CFG);
      }
      for (const auto& [sensorMode, cInfo] : res) {
        std::vector<StorageBuffer::ChannelInfo> channelInfo;
        for (const auto& info : cInfo) {
          channelInfo.emplace_back(StorageBuffer::ChannelInfo(
              info.mChannelId, info.mFeatureInfo, info.mDepth,
              info.mStride * info.mSize.h));
          incPrivateDmaSize(sensorMode);
        }
        rCfg.mChannelInfoMap.emplace(sensorMode, channelInfo);
      }
      dump("CAM_BUF_CFG", CAM_BUF_CFG, rCfg);
    }
  }
  if (has_buf((uint32_t)CAM_BUF_META0)) {
    CamAssist_BufMapper::Cfg& rCfg = mvBufCfg[CAM_BUF_META0];
    auto dma = (int32_t)(camcoordinator::PrivateDma::Meta0);
    std::unordered_map<int32_t, std::vector<CamAssist_BufMapper::Info>> res;
    query(dma, res);
    if (res.empty()) {
      LL0("[NotSupport] getPrivateNodeInfo[%d]", dma);
    } else {
      rCfg.mAttrib |= (uint32_t)(BufAtt::On);
      rCfg.mAttrib |= (uint32_t)(BufAtt::Group_Aaa);
      L_if(!res.begin()->second.empty())
        rCfg.mNodeID = (int32_t)(res.begin()->second[0].mNodeId);
      rCfg.mDmaID = dma;
      rCfg.mStrExport = "MetaStt0";
      {
        std::lock_guard l(mspExeCtx->mPrivateDmaMapMtx);
        mspExeCtx->mPrivateDmaMap.emplace(rCfg.mNodeID, CAM_BUF_META0);
      }
      for (const auto& [sensorMode, cInfo] : res) {
        std::vector<StorageBuffer::ChannelInfo> channelInfo;
        for (const auto& info : cInfo) {
          channelInfo.emplace_back(StorageBuffer::ChannelInfo(
              info.mChannelId, info.mFeatureInfo, info.mDepth,
              info.mStride * info.mSize.h));
          incPrivateDmaSize(sensorMode);
        }
        rCfg.mChannelInfoMap.emplace(sensorMode, channelInfo);
      }
      dump("CAM_BUF_META0", CAM_BUF_META0, rCfg);
    }
  }
  if (has_buf((uint32_t)CAM_BUF_EXT_META0) && mspExeCtx->mIsExternalIsp) {
    CamAssist_BufMapper::Cfg& rCfg = mvBufCfg[CAM_BUF_EXT_META0];
    auto dma = (int32_t)(camcoordinator::PrivateDma::ExtMeta0);
    std::unordered_map<int32_t, std::vector<CamAssist_BufMapper::Info>> res;
    query(dma, res);
    if (res.empty()) {
      LL0("[NotSupport] getPrivateNodeInfo[%d]", dma);
    } else {
      rCfg.mAttrib |= (uint32_t)(BufAtt::On);
      rCfg.mAttrib |= (uint32_t)(BufAtt::Group_Aaa);
      L_if(!res.begin()->second.empty())
        rCfg.mNodeID = (int32_t)(res.begin()->second[0].mNodeId);
      rCfg.mDmaID = dma;
      rCfg.mStrExport = "ExtMetaStt0";
      {
        std::lock_guard l(mspExeCtx->mPrivateDmaMapMtx);
        mspExeCtx->mPrivateDmaMap.emplace(rCfg.mNodeID, CAM_BUF_EXT_META0);
      }
      for (const auto& [sensorMode, cInfo] : res) {
        std::vector<StorageBuffer::ChannelInfo> channelInfo;
        for (const auto& info : cInfo) {
          channelInfo.emplace_back(StorageBuffer::ChannelInfo(
              info.mChannelId, info.mFeatureInfo, info.mDepth,
              info.mStride * info.mSize.h));
          incPrivateDmaSize(sensorMode);
        }
        rCfg.mChannelInfoMap.emplace(sensorMode, channelInfo);
      }
      dump("CAM_BUF_EXT_META0", CAM_BUF_EXT_META0, rCfg);
    }
  }
  if (has_buf((uint32_t)CAM_BUF_META1)) {
    CamAssist_BufMapper::Cfg& rCfg = mvBufCfg[CAM_BUF_META1];
    auto dma = (int32_t)(camcoordinator::PrivateDma::Meta1);
    std::unordered_map<int32_t, std::vector<CamAssist_BufMapper::Info>> res;
    query(dma, res);
    if (res.empty()) {
      LL0("[NotSupport] getPrivateNodeInfo[%d]", dma);
    } else {
      rCfg.mAttrib |= (uint32_t)(BufAtt::On);
      rCfg.mAttrib |= (uint32_t)(BufAtt::Group_Aaa);
      L_if(!res.begin()->second.empty())
        rCfg.mNodeID = (int32_t)(res.begin()->second[0].mNodeId);
      rCfg.mDmaID = dma;
      rCfg.mStrExport = "MetaStt1";
      {
        std::lock_guard l(mspExeCtx->mPrivateDmaMapMtx);
        mspExeCtx->mPrivateDmaMap.emplace(rCfg.mNodeID, CAM_BUF_META1);
      }
      for (const auto& [sensorMode, cInfo] : res) {
        std::vector<StorageBuffer::ChannelInfo> channelInfo;
        for (const auto& info : cInfo) {
          channelInfo.emplace_back(StorageBuffer::ChannelInfo(
              info.mChannelId, info.mFeatureInfo, info.mDepth,
              info.mStride * info.mSize.h));
          incPrivateDmaSize(sensorMode);
        }
        rCfg.mChannelInfoMap.emplace(sensorMode, channelInfo);
      }
      dump("CAM_BUF_META1", CAM_BUF_META1, rCfg);
    }
  }
  if (has_buf((uint32_t)CAM_BUF_METASV0)) {
    CamAssist_BufMapper::Cfg& rCfg = mvBufCfg[CAM_BUF_METASV0];
    auto dma = (int32_t)(camcoordinator::PrivateDma::CamSV);
    std::unordered_map<int32_t, std::vector<CamAssist_BufMapper::Info>> res;
    query(dma, res);
    if (res.empty()) {
      LL0("[NotSupport] getPrivateNodeInfo[%d]", dma);
    } else {
      rCfg.mAttrib |= (uint32_t)(BufAtt::On);
      rCfg.mAttrib |= (uint32_t)(BufAtt::Group_Aaa);
      L_if(!res.begin()->second.empty())
        rCfg.mNodeID = (int32_t)(res.begin()->second[0].mNodeId);
      rCfg.mDmaID = dma;
      rCfg.mStrExport = "MetaSttSV0";
      {
        std::lock_guard l(mspExeCtx->mPrivateDmaMapMtx);
        mspExeCtx->mPrivateDmaMap.emplace(rCfg.mNodeID, CAM_BUF_METASV0);
      }
      for (const auto& [sensorMode, cInfo] : res) {
        std::vector<StorageBuffer::ChannelInfo> channelInfo;
        for (const auto& info : cInfo) {
          uint32_t finalLength = (info.mOverrideSize > 0)
                                   ? info.mOverrideSize
                                   : info.mStride * info.mSize.h;
          channelInfo.emplace_back(StorageBuffer::ChannelInfo(
              info.mChannelId, info.mFeatureInfo, info.mDepth,
              finalLength));
          incPrivateDmaSize(sensorMode);
        }
        rCfg.mChannelInfoMap.emplace(sensorMode, channelInfo);
      }
      //
      dump("CAM_BUF_METASV0", CAM_BUF_METASV0, rCfg);
    }
  }
  if (has_buf((uint32_t)CAM_BUF_AIAWB)) {
    CamAssist_BufMapper::Cfg& rCfg = mvBufCfg[CAM_BUF_AIAWB];
    auto dma = (int32_t)(camcoordinator::PrivateDma::AiAwb);
    std::unordered_map<int32_t, std::vector<CamAssist_BufMapper::Info>> res;
    query(dma, res);
    if (res.empty()) {
      LL0("[NotSupport] getPrivateNodeInfo[%d]", dma);
    } else {
      rCfg.mAttrib |= (uint32_t)(BufAtt::On);
      if (mspExeCtx->mbEnableAiseg) {
        rCfg.mAttrib |= (uint32_t)(BufAtt::Group_Aiseg);
      } else {
        rCfg.mAttrib |= (uint32_t)(BufAtt::Group_Aaa);
      }
      L_if(!res.begin()->second.empty())
        rCfg.mNodeID = (int32_t)(res.begin()->second[0].mNodeId);
      rCfg.mDmaID = dma;
      rCfg.mStrExport = "AiAwb";
      {
        std::lock_guard l(mspExeCtx->mPrivateDmaMapMtx);
        mspExeCtx->mPrivateDmaMap.emplace(rCfg.mNodeID, CAM_BUF_AIAWB);
      }
      for (const auto& [sensorMode, cInfo] : res) {
        std::vector<StorageBuffer::ChannelInfo> channelInfo;
        for (const auto& info : cInfo) {
          channelInfo.emplace_back(StorageBuffer::ChannelInfo(
              info.mChannelId, info.mFeatureInfo, info.mDepth,
              info.mStride * info.mSize.h));
          auto& rBufFmt = channelInfo.back().mBufFmtCfg;
          rBufFmt.mUsage = (mcam::eBUFFER_USAGE_HW_CAMERA_READWRITE |
                            mcam::eBUFFER_USAGE_SW_READ_OFTEN |
                            mcam::eBUFFER_USAGE_SW_WRITE_OFTEN);
          rBufFmt.mFormat = (uint32_t)(info.mFormat);
          rBufFmt.mW = info.mSize.w;
          rBufFmt.mH = info.mSize.h;
          incPrivateDmaSize(sensorMode);
        }
        rCfg.mChannelInfoMap.emplace(sensorMode, channelInfo);
      }
      //
      dump("CAM_BUF_AIAWB", CAM_BUF_AIAWB, rCfg);
    }
  }
  if (has_buf((uint32_t)CAM_BUF_RAWI)) {
    CamAssist_BufMapper::Cfg& rCfg = mvBufCfg[CAM_BUF_RAWI];
    auto dma = (int32_t)(camcoordinator::PrivateDma::RAWI);
    std::unordered_map<int32_t, std::vector<CamAssist_BufMapper::Info>> res;
    query(dma, res);
    if (res.empty()) {
      LL0("[NotSupport] getPrivateNodeInfo[%d]", dma);
    } else {
      rCfg.mAttrib |= (uint32_t)(BufAtt::On);
      L_if(!res.begin()->second.empty())
        rCfg.mNodeID = (int32_t)(res.begin()->second[0].mNodeId);
      rCfg.mDmaID = dma;
      rCfg.mStrExport = "RAWI";  // [TODO] maybe no need
      if (camInit.mEnableSecure) {
        rCfg.mSecType = static_cast<uint32_t>(camInit.mSecType);
        rCfg.mAttrib |= static_cast<uint32_t>(BufAtt::Secure);
      }
      {
        std::lock_guard l(mspExeCtx->mPrivateDmaMapMtx);
        mspExeCtx->mPrivateDmaMap.emplace(rCfg.mNodeID, CAM_BUF_RAWI);
      }
      for (const auto& [sensorMode, cInfo] : res) {
        std::vector<StorageBuffer::ChannelInfo> channelInfo;
        for (const auto& info : cInfo) {
          channelInfo.emplace_back(StorageBuffer::ChannelInfo(
              info.mChannelId, info.mFeatureInfo, info.mDepth,
              info.mStride * info.mSize.h));
          auto& rBufFmt = channelInfo.back().mBufFmtCfg;
          rBufFmt.mUsage = RAWI_BUF_USAGE;
          rBufFmt.mFormat = (uint32_t)(info.mFormat);
          rBufFmt.mW = info.mSize.w;
          rBufFmt.mH = info.mSize.h;
          rBufFmt.mS0 = info.mStride;
          incPrivateDmaSize(sensorMode);
        }
        rCfg.mChannelInfoMap.emplace(sensorMode, channelInfo);
      }
      //
      dump("CAM_BUF_RAWI", CAM_BUF_RAWI, rCfg);
    }
  }
  if (has_buf((uint32_t)CAM_BUF_IMGO)) {
    CamAssist_BufMapper::Cfg& rCfg = mvBufCfg[CAM_BUF_IMGO];
    auto dma = (int32_t)(camcoordinator::PrivateDma::IMGO);
    std::unordered_map<int32_t, std::vector<CamAssist_BufMapper::Info>> res;
    query(dma, res);
    if (res.empty()) {
      LL0("[NotSupport] getPrivateNodeInfo[%d]", dma);
    } else {
      rCfg.mAttrib |= (uint32_t)(BufAtt::On);
      L_if(!res.begin()->second.empty())
        rCfg.mNodeID = (int32_t)(res.begin()->second[0].mNodeId);
      rCfg.mDmaID = dma;
      rCfg.mStrExport = "IMGO";  // [TODO] maybe no need
      if (camInit.mEnableSecure) {
        rCfg.mSecType = static_cast<uint32_t>(camInit.mSecType);
        rCfg.mAttrib |= static_cast<uint32_t>(BufAtt::Secure);
      }
      {
        std::lock_guard l(mspExeCtx->mPrivateDmaMapMtx);
        mspExeCtx->mPrivateDmaMap.emplace(rCfg.mNodeID, CAM_BUF_IMGO);
      }
      for (const auto& [sensorMode, cInfo] : res) {
        std::vector<StorageBuffer::ChannelInfo> channelInfo;
        for (const auto& info : cInfo) {
          channelInfo.emplace_back(StorageBuffer::ChannelInfo(
              info.mChannelId, info.mFeatureInfo, info.mDepth,
              info.mStride * info.mSize.h));
          auto& rBufFmt = channelInfo.back().mBufFmtCfg;
          rBufFmt.mUsage = RAWI_BUF_USAGE;
          rBufFmt.mFormat = (uint32_t)(info.mFormat);
          rBufFmt.mW = info.mSize.w;
          rBufFmt.mH = info.mSize.h;
          rBufFmt.mS0 = info.mStride;
          rBufFmt.mColorArrangement = info.mColorArrangement;
          incPrivateDmaSize(sensorMode);
        }
        rCfg.mChannelInfoMap.emplace(sensorMode, channelInfo);
      }
      //
      dump("CAM_BUF_IMGO", CAM_BUF_IMGO, rCfg);
    }
  }
  if (has_buf((uint32_t)CAM_BUF_MRAW_CFG)) {
    CamAssist_BufMapper::Cfg& rCfg = mvBufCfg[CAM_BUF_MRAW_CFG];
    auto dma = (int32_t)(camcoordinator::PrivateDma::MRawCFG);
    std::unordered_map<int32_t, std::vector<CamAssist_BufMapper::Info>> res;
    query(dma, res);
    if (res.empty()) {
      LL0("[NotSupport] getPrivateNodeInfo[%d]", dma);
    } else {
      rCfg.mAttrib |= (uint32_t)(BufAtt::On);
      rCfg.mAttrib |= (uint32_t)(BufAtt::Group_Enq);
      L_if(!res.begin()->second.empty())
        rCfg.mNodeID = (int32_t)(res.begin()->second[0].mNodeId);
      rCfg.mDmaID = dma;
      {
        std::lock_guard l(mspExeCtx->mPrivateDmaMapMtx);
        mspExeCtx->mPrivateDmaMap.emplace(rCfg.mNodeID, CAM_BUF_MRAW_CFG);
      }
      for (const auto& [sensorMode, cInfo] : res) {
        std::vector<StorageBuffer::ChannelInfo> channelInfo;
        for (const auto& info : cInfo) {
          channelInfo.emplace_back(StorageBuffer::ChannelInfo(
              info.mChannelId, info.mFeatureInfo, info.mDepth,
              info.mStride * info.mSize.h));
          incPrivateDmaSize(sensorMode);
        }
        rCfg.mChannelInfoMap.emplace(sensorMode, channelInfo);
      }
      dump("CAM_BUF_MRAW_CFG", CAM_BUF_MRAW_CFG, rCfg);
    }
  }
  if (has_buf((uint32_t)CAM_BUF_MRAW_META0)) {
    CamAssist_BufMapper::Cfg& rCfg = mvBufCfg[CAM_BUF_MRAW_META0];
    auto dma = (int32_t)(camcoordinator::PrivateDma::MRaw0);
    std::unordered_map<int32_t, std::vector<CamAssist_BufMapper::Info>> res;
    query(dma, res);
    if (res.empty()) {
      LL0("[NotSupport] getPrivateNodeInfo[%d]", dma);
    } else {
      rCfg.mAttrib |= (uint32_t)(BufAtt::On);
      rCfg.mAttrib |= (uint32_t)(BufAtt::Group_Aaa);
      L_if(!res.begin()->second.empty())
        rCfg.mNodeID = (int32_t)(res.begin()->second[0].mNodeId);
      rCfg.mDmaID = dma;
      rCfg.mStrExport = "MrawMeta0";
      {
        std::lock_guard l(mspExeCtx->mPrivateDmaMapMtx);
        mspExeCtx->mPrivateDmaMap.emplace(rCfg.mNodeID, CAM_BUF_MRAW_META0);
      }
      for (const auto& [sensorMode, cInfo] : res) {
        std::vector<StorageBuffer::ChannelInfo> channelInfo;
        for (const auto& info : cInfo) {
          uint32_t finalLength = (info.mOverrideSize > 0)
                                   ? info.mOverrideSize
                                   : info.mStride * info.mSize.h;
          channelInfo.emplace_back(StorageBuffer::ChannelInfo(
              info.mChannelId, info.mFeatureInfo, info.mDepth,
              finalLength));
          incPrivateDmaSize(sensorMode);
        }
        rCfg.mChannelInfoMap.emplace(sensorMode, channelInfo);
      }
      dump("CAM_BUF_MRAW_META0", CAM_BUF_MRAW_META0, rCfg);
    }
  }
// [Session] decided by AppointData from User;
#if 0
  if (has_buf((uint32_t)CAM_BUF_RAWI)) {
    CamAssist_BufMapper::Cfg& rCfg = mvBufCfg[CAM_BUF_RAWI];
    for (auto data : mspExeCtx->mvApptData) {
      if (data.eUsage == CamCtrlCfg::AppointData::BufUsage::RawInOverwrite) {
        rCfg.mAttrib |= (uint32_t)(BufAtt::On);
        rCfg.mNodeID = (int32_t)(data.eNode);
        user_assign(data.eSrc, rCfg);
        // [TODO] setup rCfg.mBufFmtCfg from NDD or ...
        dump("CAM_BUF_RAWI", CAM_BUF_RAWI, rCfg);
        break;
      }
    }
  }
#endif
  {
    std::lock_guard l(mspExeCtx->mPrivateDmaMapMtx);
    for (const auto& [nodeId, e] : mspExeCtx->mPrivateDmaMap) {
      mspExeCtx->mPrivateNodeIds |= static_cast<uint64_t>(1u) << nodeId;
    }
  }
}

/******************************************************************************
 *
 ******************************************************************************/
void CamAssist_BufMapper::prepareConfiguration(void) {
  U_if(!mspExeCtx) {
    MY_LOGF("[Assert] (!mspExeCtx)");
    return;
  }
  for (uint32_t t = CAM_BUF_1ST; t < CAM_BUF_NUM; t++) {
    CamAssist_BufMapper::Cfg& rCfg = mvBufCfg[t];
    LL3("[CAM_BUF=%d] Attrib[x%X]", t, rCfg.mAttrib);
    std::shared_ptr<ExecutionContext::StoreBuffer> spBuf =
        std::make_shared<ExecutionContext::StoreBuffer>(mLog);
    U_if(!spBuf) {
      LL0("[CAM_BUF:NotCreate] StoreBuffer[%d]", t);
      MY_LOGA(false, "[NotCreate] StoreBuffer[%d]", t);
      continue;
    }
    if (!(rCfg.mAttrib & (uint32_t)(BufAtt::On)))
      continue;
    if (rCfg.mAttrib & (uint32_t)(BufAtt::FromUser))
      continue;
    if (rCfg.mNodeID == CAM_PIPE_NODE_ID_UNDEF)
      continue;
    if (rCfg.mChannelInfoMap.empty())
      continue;
    spBuf->mNodeID = rCfg.mNodeID;
    // assign SubBufExport
    if (rCfg.mStrExport.length() > 0) {  // mStrExport assigned
      spBuf->mspExport = std::make_shared<SubBufExport>();
      U_if(!(spBuf->mspExport)) {
        LL0("[CAM_BUF:NotCreate] Export[%d]=[%s]", t, rCfg.mStrExport.c_str());
        MY_LOGA(false, "[NotCreate] SubBufExport[%d]=[%s]", t,
                rCfg.mStrExport.c_str());
        continue;
      }
      spBuf->mspExport->note(mLog, rCfg.mStrExport.c_str());
    }
    //
    for (const auto& [sensorMode, vInfo] : rCfg.mChannelInfoMap) {
      U_if(vInfo.empty())
        continue;
      bool isFmtImgBuf = (vInfo[0].mBufFmtCfg.mFormat !=
                (uint32_t)(eImgFmt_UNKNOWN));
      std::vector<uint32_t> vChannelId;
      for (const auto& channel : vInfo) {
        vChannelId.push_back(channel.mChannelId);
      }
      std::sort(vChannelId.begin(), vChannelId.end());
      ExecutionContext::StoreBuffer::MyCustomInfo val =
        ExecutionContext::StoreBuffer::MyCustomInfo(MSize(
          vInfo[0].mBufFmtCfg.mW,
          vInfo[0].mBufFmtCfg.mH),
          vInfo[0].mBufFmtCfg.mFormat,
          std::move(vChannelId));
      if (!isFmtImgBuf) {
        val.mWidth = vInfo[0].mLength;
        val.mHeight = 1;
        val.mFormat = (uint32_t)(NSCam::eImgFmt_BLOB);
      }
      spBuf->mvBufferInfoMap.emplace(sensorMode, val);
    }
    // save buffer information and attribution
    mspExeCtx->mvCfgBufAtt[t] = rCfg.mAttrib;
    mspExeCtx->mvStoreBuf[t] = spBuf;
  }
}

/******************************************************************************
 *
 ******************************************************************************/
void CamAssist_BufMapper::applyConfiguration(uint16_t sensorMode) {
  U_if(!mspExeCtx) {
    MY_LOGF("[Assert] (!mspExeCtx)");
    return;
  }
  for (uint32_t t = CAM_BUF_1ST; t < CAM_BUF_NUM; t++) {
    CamAssist_BufMapper::Cfg& rCfg = mvBufCfg[t];
    LL3("[CAM_BUF=%d] Attrib[x%X]", t, rCfg.mAttrib);
    if (!(rCfg.mAttrib & (uint32_t)(BufAtt::On)))
      continue;
    if (rCfg.mAttrib & (uint32_t)(BufAtt::FromUser))
      continue;
    if (rCfg.mNodeID == CAM_PIPE_NODE_ID_UNDEF)
      continue;
    if (rCfg.mChannelInfoMap.empty())
      continue;
    auto spBuf = mspExeCtx->mvStoreBuf[t];
    //
    const auto& it = rCfg.mChannelInfoMap.find(sensorMode);
    if (it == rCfg.mChannelInfoMap.end()) {
      MY_LOGE("%s : cannot get sensor mode %d", ENUM_BUF_STR[t], sensorMode);
      continue;
    }
    if (it->second.empty())
      continue;
    //
    ExecutionContext::StoreBuffer::MyCustomInfo key;
    if (auto iter = spBuf->mvBufferInfoMap.find(sensorMode);
      iter != spBuf->mvBufferInfoMap.end()) {
      key = iter->second;
    } else {
      MY_LOGE("%s : cannot find sensor mode: %d", ENUM_BUF_STR[t], sensorMode);
      continue;
    }
    //
    std::lock_guard<std::mutex> _l(spBuf->mStorageBufferMapLock);
    if (auto iter = spBuf->mvStorageBufferMap.find(key);
      iter != spBuf->mvStorageBufferMap.end()) {
      LL2("same info (%s) alreay exist", key.toStr().c_str());
      continue;
    }
    // build StorageBuffer
    bool isFmtImgBuf = (it->second[0].mBufFmtCfg.mFormat !=
                        (uint32_t)(eImgFmt_UNKNOWN));
    bool isMultiChanl = it->second.size() > 1;
    std::shared_ptr<StorageBuffer> spStorageBuffer = nullptr;
    uint32_t heapSize = 1;
    if (isMultiChanl) {
      spStorageBuffer = std::make_shared<StorageBuffer_Mixture>(
          mLog, t, rCfg.mSecType, it->second);
    } else if (isFmtImgBuf) {
      uint32_t chunkSize =
          (mspExeCtx->mMaxVhdrExpNum > 0 && mspExeCtx->mbVhdrFusEnable) ?
                                           mspExeCtx->mMaxVhdrExpNum : 1;
      if (mspExeCtx->mRGBWOutputMode == MTK_SENSOR_RGBW_DUAL)
        chunkSize *= 2;
      chunkSize *= mspExeCtx->mCamInit.mBatchNum;
      if (mspExeCtx->mbEnableMultiFd && t == CAM_BUF_IMGO) {
        heapSize = chunkSize;
        chunkSize = 1;
      }
      spStorageBuffer = std::make_shared<StorageBuffer_Image>(
          mLog, t, rCfg.mSecType, it->second[0].mBufFmtCfg, chunkSize,
          heapSize, mspExeCtx->mExpBufType);
      LL0("id(%s) chunkSize(%d) heapSize(%d)",
          ENUM_BUF_STR[t], chunkSize, heapSize);
    } else {
      spStorageBuffer = std::make_shared<StorageBuffer_Unity>(
          mLog, t, rCfg.mSecType, it->second[0].mLength,
          it->second[0].mChannelId, it->second[0].mFeatureInfo);
    }
    std::shared_ptr<AlterableThread> spTd = nullptr;
    if (mNeedCreationThread) {
      if (!mvBufCreationThread.empty()) {
        spTd = mvBufCreationThread.back();
        mvBufCreationThread.pop_back();
      }
      if (!spTd)
        spTd = std::make_shared<AlterableThread>(mLog, "CamCtrl_Buffer",
                                                 CAM_NV_BUF_CREATION);
    }
    auto firstAmt = it->second[0].mAmount;  // [TEMP] use first amount
    U_if(!spStorageBuffer ||
         firstAmt != spStorageBuffer->create(firstAmt)) {
      LL0("[CAM_BUF:NotCreate] StorageBuffer[%d]*%d", t, firstAmt);
      MY_LOGA(false, "[NotCreate] StorageBuffer[%d]*%d", t, firstAmt);
      continue;
    }
    spBuf->mvStorageBufferMap.emplace(key, spStorageBuffer);
    dump(t, rCfg);
  }
  mvBufCreationThread.clear();  // no-used threads DTOR : exit()
}

/******************************************************************************
 *
 ******************************************************************************/
void CamAssist_BufMapper::query(int32_t const& rID,
  std::unordered_map<int32_t, std::vector<CamAssist_BufMapper::Info>>& rInfo) {
  U_if(!mspExeCtx || !mspExeCtx->mspCamAgent) {
    MY_LOGF("[Assert] (!mspExeCtx) or mspExeCtx->mspCamAgent NULL");
    return;
  }
  auto vNodeInfosMap = mspExeCtx->mspCamAgent->getAllPrivateNodeInfos(
      mspExeCtx->mSensorID, (camcoordinator::PrivateDma)rID);
  if (vNodeInfosMap.empty()) {
    LL0("[CAM_BUF:NotSupport] getPrivateNodeInfos[%d] is empty", rID);
    return;
  }
  auto pExternalIsp = NSCam::external::IExternalIsp::loadModule();
  int32_t externalDepth =
    pExternalIsp ?
     pExternalIsp->queryAdditionalBufDepth(mspExeCtx->mSensorID) : 0;
  if (static_cast<camcoordinator::PrivateDma>(rID) ==
      camcoordinator::PrivateDma::IMGO) {
    auto& vNodeInfos = vNodeInfosMap.begin()->second;
    mspExeCtx->mExpBufType = vNodeInfos.begin()->second->exposureBufferType;
  }
  for (const auto& [ sensorMode, vNodeInfos ] : vNodeInfosMap) {
    std::vector<CamAssist_BufMapper::Info> vinfo;
    for (const auto& [ chanlId, info ] : vNodeInfos) {
      vinfo.emplace_back(CamAssist_BufMapper::Info(
          info->format, info->bufferDepth + mDefBufDepth + externalDepth,
          info->stride, info->drvNodeId, chanlId, info->vcFeature,
          info->sizeImage, info->sensorFormatOrder, info->size));
    }
    rInfo.emplace(sensorMode, vinfo);
    if (static_cast<camcoordinator::PrivateDma>(rID) ==
        camcoordinator::PrivateDma::CFG) {
      mspExeCtx->mPdiSizeMap.emplace(sensorMode,
        vNodeInfos.begin()->second->pdeInfo.pdi_max_size);
      mspExeCtx->mCaciSizeMap.emplace(sensorMode,
        vNodeInfos.begin()->second->caci_size);
      mtk_camsys_info info;
      info.size_after_frz.width = vNodeInfos.begin()->second->cac_w;
      info.size_after_frz.height = vNodeInfos.begin()->second->cac_h;
      mspExeCtx->vCamsysInfoMap.emplace(sensorMode, info);
      LL1("Mode[%d] pdi_max_size(%d), caci_size(%d), cac_w(%d), cac_h(%d)",
        sensorMode,
        vNodeInfos.begin()->second->pdeInfo.pdi_max_size,
        vNodeInfos.begin()->second->caci_size,
        vNodeInfos.begin()->second->cac_w,
        vNodeInfos.begin()->second->cac_h);
    } else if (static_cast<camcoordinator::PrivateDma>(rID) ==
        camcoordinator::PrivateDma::Meta0) {
      mspExeCtx->mPdoSizeMap.emplace(sensorMode,
        vNodeInfos.begin()->second->pdeInfo.pdo_max_size);
      LL1("Mode[%d] pdo_max_size(%d)",
        sensorMode,
        vNodeInfos.begin()->second->pdeInfo.pdo_max_size);
    }
  }
  LL1("[CAM_BUF:DMA:%d] DefDepth[%d] ExternalDepth[%d]",
    rID, mDefBufDepth, externalDepth);
  for (const auto& [sensorMode, cInfo] : rInfo) {
    std::string dumpStr;
    for (const auto& info : cInfo) {
      info.toStr(dumpStr);
    }
    LL1("[CAM_BUF:DMA:%d] Mode[%d] %s", rID, sensorMode, dumpStr.c_str());
  }
  return;
}

/******************************************************************************
 *
 ******************************************************************************/
void CamAssist_BufMapper::dump(char const* str,
                               uint32_t const& rType,
                               CamAssist_BufMapper::Cfg const& rCfg) {
  LL2("[%s==%d] Attrib[x%X] Node[%d] Dma[%d] Export[%s] Sec[%d]",
      str, rType, rCfg.mAttrib, rCfg.mNodeID, rCfg.mDmaID,
      rCfg.mStrExport.c_str(), rCfg.mSecType);
  for (const auto& [sensorMode, cInfo] : rCfg.mChannelInfoMap) {
    std::string dumpStr;
    for (const auto& info : cInfo) {
      info.toStr(dumpStr);
    }
    LL2("[%s==%d] Mode[%d] ChanInfo[%s]",
      str, rType, sensorMode, dumpStr.c_str());
  }
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
// CamAssist_Launcher
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

/******************************************************************************
 *
 ******************************************************************************/
bool CamAssist_Launcher::execution(void) {
  CAM_TRACE_F_BEGIN(LOG_LV1, "CamAssist_Launcher::execution", mSensorID);
  launch();
  if (mOptPromise.has_value()) {
    mOptPromise->set_value();
  }
  CAM_TRACE_F_END()
  return false;  // false: to exit
}

/******************************************************************************
 *
 ******************************************************************************/
void CamAssist_Launcher::launch(void) {
  std::lock_guard<std::mutex> _l(mLock);
  LL1("+++");
  U_if(mbIsLaunched.load(std::memory_order_acquire)) {
    LL0("already lauched, return")
    return;
  }
  U_if(!mspExeCtx) {
    MY_LOGF("[Assert] (!rspExeCtx) NULL");
    return;
  }
  if (isInParallel() && !mvParallelCreatingThread.empty()) {
    for (auto wpThd : mvParallelCreatingThread) {
      auto spThd = wpThd.lock();
      L_if(spThd) spThd->enter();
    }
  }
  if (mspHandleIsp) {
    HandleIspCfg cfg;
    cfg.sensor_mode = mspExeCtx->mCamInit.mSensorMode;
    cfg.sensor_w = mspExeCtx->mCamInit.mSensorSize.w;
    cfg.sensor_h = mspExeCtx->mCamInit.mSensorSize.h;
    cfg.ctrl_stage = mspExeCtx->mCamInit.mTuneCtrlStage;
    cfg.ctrl_action = mspExeCtx->mCamInit.mTuneCtrlAction;
    cfg.appMeta = mspExeCtx->mCamInit.mCfgAppMeta;
    cfg.halMeta = mspExeCtx->mCamInit.mCfgHalMeta;
    cfg.subsample_count = mspExeCtx->mCamInit.mBatchNum;
    cfg.isExternalIsp = mspExeCtx->mIsExternalIsp;
    cfg.mMaxVhdrExpNum = mspExeCtx->mMaxVhdrExpNum;
    mspHandleIsp->config(cfg);
  }
  if (mspHandleAaa) {
    int32_t ret = mspHandleAaa->config();
    if (ret == 0)
      mspHandleAaa->start();
    else
      MY_LOGF("[Assert] IHal3AFlowCtrl->config fail - return(%d)", ret);
    if (mspExeCtx->mIsLaggingLaunch) {
      LL0("Lagging launch and suspend 3A");
      mspHandleAaa->standby(0);
    }
  }
  if (mspReqRegCfgCtrl && mspExeCtx->mspReqReg) {
    mspExeCtx->mspReqReg->config(mspReqRegCfgCtrl);
    mspExeCtx->mspReqReg->start();
  }
  if (mspHandleAiseg) {
    int32_t ret = mspHandleAiseg->config();
    if (ret == 0) {
      HandleAisegStartInfo info;
      info.sensor_w = mspExeCtx->mCamInit.mSensorSize.w;
      info.sensor_h = mspExeCtx->mCamInit.mSensorSize.h;
      info.appMeta = &(mspExeCtx->mCamInit.mCfgAppMeta);
      info.halMeta = &(mspExeCtx->mCamInit.mCfgHalMeta);
      mspHandleAiseg->start(info);
    } else {
      MY_LOGF("[Assert] AisegHal->config fail - return(%d)", ret);
    }
  }
  mbIsLaunched.store(true, std::memory_order_release);
  LL1("---");
}

/******************************************************************************
 *
 ******************************************************************************/
void CamAssist_Launcher::launchExceptionRecovery(void) {
  std::lock_guard<std::mutex> _l(mLock);
  LL0("+++");  // no-need/should-not call mvParallelCreatingThread exit()
  if (mspReqRegCfgCtrl && mspExeCtx->mspReqReg)
    mspExeCtx->mspReqReg->stop();
  if (mspHandleAaa)
    mspHandleAaa->stop();
  LL0("---");
}

};  // namespace camctrl
};  // namespace camsys
};  // namespace NSCam
