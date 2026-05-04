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

#include "../../../hw/camsys/cam_ctrl/CamCtrl.h"

#include <algorithm>
#include <memory>
#include <string>

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
namespace NSCam {
namespace camsys {
namespace camctrl {

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
// CamCtrlJobber
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

/******************************************************************************
 *
 ******************************************************************************/
CamCtrlJobber::CamCtrlJobber(std::shared_ptr<CamCtrlJob> spJob)
    : mspJob(spJob) {
  // LL("CTOR (%d)", (mspJob.get()) ? mspJob->mQid : REQ_ID_UNDEF);
}

/******************************************************************************
 *
 ******************************************************************************/
CamCtrlJobber::CamCtrlJobber(void) {
  // LL("CamCtrlJobber CTOR (_)");
}

/******************************************************************************
 *
 ******************************************************************************/
CamCtrlJobber::~CamCtrlJobber(void) {
  // LL("DTOR (%d)", (mspJob.get()) ? mspJob->mQid : REQ_ID_UNDEF);
}

/******************************************************************************
 *
 ******************************************************************************/
int32_t CamCtrlJobber::id(void) {
  if (mspJob.get())
    return mspJob->mQid;
  return REQ_ID_UNDEF;
}

/******************************************************************************
 *
 ******************************************************************************/
int32_t CamCtrlJobber::assign(std::shared_ptr<CamCtrlJob> const& rspJob) {
  mspJob = rspJob;
  return id();
}

/******************************************************************************
 *
 ******************************************************************************/
std::shared_ptr<CamCtrlJob> CamCtrlJobber::acquireJobLock(
    std::string const& rUserStr) {
  // FL_I;
  std::shared_ptr<CamCtrlJob> spRetJob;  // is nullptr
  // lock first   //[TODO] with W-Lock
  mLock.lock();  // the unlocking will be executed in releaseJobUnlock()
  // until got lock
  mUserName = rUserStr;
  // LL("[JobCnt-unlock][R](%d) cur-Cnt(%d) exp-Cnt(%d) user[%s]",
  //  ((mspJob.get()) ? mspJob->mQid : REQ_ID_UNDEF), mspJob.use_count(),
  //  mRefCntAsLocking, mUserName.c_str());
  if (mspJob.use_count() != 1) {
    MY_LOGW(
        "[JobCnt-lock] spCamCtrlJob did not reset "
        "Current(%ld) != Expected(%d) user[%s]",
        mspJob.use_count(), mRefCntAsLocking, mUserName.c_str());
    return spRetJob;  // return a NULL-Job
  }
  spRetJob = mspJob;
  // FL_O;
  return spRetJob;
}

/******************************************************************************
 *
 ******************************************************************************/
bool CamCtrlJobber::releaseJobUnlock(std::shared_ptr<CamCtrlJob>& rSpJob) {
  // FL_I;
  if (rSpJob == nullptr) {
    MY_LOGE("rSpJob is NULL");
    return false;
  }
  if (rSpJob.get() != mspJob.get()) {
    MY_LOGE("rSpJob is INVALID %p != %p", rSpJob.get(), mspJob.get());
    return false;
  }
  rSpJob.reset();
  // LL("[JobCnt-unlock][R](%d) cur-Cnt(%d) exp-Cnt(%d) user[%s]",
  //  ((mspJob.get()) ? mspJob->mQid : REQ_ID_UNDEF), mspJob.use_count(),
  //  mRefCntAsLocking, mUserName.c_str());
  if (mspJob.use_count() != mRefCntAsLocking) {
    MY_LOGW(
        "[JobCnt-unlock] spCamCtrlJob did not reset "
        "Current(%ld) != Expected(%d) user[%s]",
        mspJob.use_count(), mRefCntAsLocking, mUserName.c_str());
    return false;  // it not unlock done,
  }  // hence others cannot lock success and blocking in acquireLock()
  mUserName.clear();
  mLock.unlock();  // the locking was executed in acquireJobLock()
  // FL_O;
  return true;
}

/******************************************************************************
 *
 ******************************************************************************/
bool CamCtrlJobber::isEmpty(void) {  // [TODO] with R-Lock
  return (mspJob.get() == nullptr);
}

/******************************************************************************
 *
 ******************************************************************************/
bool CamCtrlJobber::isInUse(
    std::string const& rUserStr) {  // [TODO] with R-Lock
  return (rUserStr == mUserName);
}

/******************************************************************************
 *
 ******************************************************************************/
std::string const& CamCtrlJobber::getUser(void) {  // [TODO] with R-Lock
  return mUserName;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
// ICamCtrlJobber
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

/******************************************************************************
 *
 ******************************************************************************/
std::shared_ptr<ICamCtrlJobber> ICamCtrlJobber::createJobber(void) {
  // LL("createJobber");
  std::shared_ptr<ICamCtrlJobber> sp_jobber = nullptr;
  std::shared_ptr<CamCtrlJobber> sp_jobber_imp =
      std::make_shared<CamCtrlJobber>();
  if (sp_jobber_imp)
    sp_jobber = std::static_pointer_cast<ICamCtrlJobber>(sp_jobber_imp);
  return sp_jobber;
}

/******************************************************************************
 *
 ******************************************************************************/
std::shared_ptr<ICamCtrlJobber> ICamCtrlJobber::createJobber(
    std::shared_ptr<CamCtrlJob> const& rspJob) {
  // LL("createJobber(%d)", (rspJob.get()) ? rspJob->mQid : REQ_ID_UNDEF);
  std::shared_ptr<ICamCtrlJobber> sp_jobber = nullptr;
  std::shared_ptr<CamCtrlJobber> sp_jobber_imp =
      std::make_shared<CamCtrlJobber>(rspJob);
  if (sp_jobber_imp)
    sp_jobber = std::static_pointer_cast<ICamCtrlJobber>(sp_jobber_imp);
  return sp_jobber;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
// CamCtrl
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

/******************************************************************************
 *
 ******************************************************************************/
void CamCtrl::open(CamCtrlParam const& rParam) {
  mParam = rParam;
  mOpenId = rParam.mOpenId;
  mMode =
      static_cast<CAM_CTRL_MODE>(NSCam::Utils::Properties::property_get_int32(
          CC_CMD_STR_SET_CC_MODE, rParam.mMode));
  uint32_t type = (NSCam::Utils::Properties::property_get_int32(
      CC_CMD_STR_SET_CC_TYPE, rParam.mType));
  mType = static_cast<CAM_CTRL_MODE>(
      type & ((uint32_t)(~(CAM_CTRL_TYPE_EX_BIT_FIELD))));
  mExSet =
      static_cast<uint32_t>(type & ((uint32_t)(CAM_CTRL_TYPE_EX_BIT_FIELD)));
  mLog.Lv = std::max(mLog.Lv, 1);
  int32_t log_level = NSCam::Utils::Properties::property_get_int32(
      CC_CMD_STR_SET_LOG_LEVEL, CC_CMD_VAL_SET_LOG_LEVEL);
  uint32_t log_meta =
      static_cast<uint32_t>(NSCam::Utils::Properties::property_get_int64(
          CC_CMD_STR_ENABLE_LOG_META, CC_CMD_VAR_ENABLE_LOG_META));
  uint32_t streamCtrl =
      static_cast<uint32_t>(NSCam::Utils::Properties::property_get_int32(
          CC_CMD_STR_AVAILABLE_STREAMS, CC_CMD_VAR_AVAILABLE_STREAMS));
  mBatchLogEn = rParam.mBatchLogEn;
  LL0("[CC_CFG] <%d_x%X> OpenID:%d Mode:%d Type:%d Ex:x%X %s=(%d) "
      "mLog.Lv[%d]|%s=(0x%X)|%s=%d|mBatchLogEn:%d",
      mParam.mMode, mParam.mType, mOpenId, mMode, mType, mExSet,
      CC_CMD_STR_SET_LOG_LEVEL, log_level, mLog.Lv, CC_CMD_STR_ENABLE_LOG_META,
      log_meta, CC_CMD_STR_AVAILABLE_STREAMS, streamCtrl, mBatchLogEn);
  if (log_level >= 0)
    mLog.Lv = log_level;
  mLog.Id = mOpenId;
  mLog.opt = std::make_shared<LogInfo::Opt>();
  QUERY_LOG_EN(DETAILS_DEBUG, mLog.opt->logd_en);
  QUERY_LOG_EN(DETAILS_DECISION_KEY, mLog.opt->log_deckey_en);
  mLog.opt->MetaLog = log_meta;
  mLog.opt->StreamCtrl = streamCtrl;
  mLog.opt->batchLogEn = mBatchLogEn;
  //
  U_if(mMode >= CAM_CTRL_MODE_MAX) {
    MY_LOGE("mMode(%d) > CAM_CTRL_MODE_MAX(%d)", mMode, CAM_CTRL_MODE_MAX);
    return;
  }
  U_if(mType > CAM_CTRL_TYPE_MAX) {
    MY_LOGE("type(0x%X) > MAX(0x%X)", mType, CAM_CTRL_TYPE_MAX);
    return;
  }
  U_if(!mspCamAgent) {
    MY_LOGE("DID-NOT-set-agent");
    return;
  }
  if (mspCamProc) {
    mspCamProc.reset();
  }
  CAM_CTRL_MODE cMode = static_cast<CAM_CTRL_MODE>(mMode);
  CAM_CTRL_TYPE cType = static_cast<CAM_CTRL_TYPE>(mType);
  switch (cMode) {
    case CAM_CTRL_MODE_NORMAL: {
      std::shared_ptr<CamProcess_Normal> pProc =
          std::make_shared<CamProcess_Normal>(mLog, mOpenId, cMode, cType,
                                              mExSet, mspCamAgent,
                                              rParam.mIsYuvSensor,
                                              rParam.mIsExternalIsp,
                                              rParam.mbDisableInflightPad);
      mspCamProc = std::static_pointer_cast<CamProcess>(pProc);
      LL0("CC_mode:%d CamProc_Normal:%p CamProc:%p", cMode, pProc.get(),
          mspCamProc.get());
    } break;
    case CAM_CTRL_MODE_SIMPLE: {
      std::shared_ptr<CamProcess_Simple> pProc =
          std::make_shared<CamProcess_Simple>(mLog, mOpenId, cMode, cType,
                                              mExSet, mspCamAgent);
      mspCamProc = std::static_pointer_cast<CamProcess>(pProc);
      LL0("CC_mode:%d CamProc_Simple:%p CamProc:%p", cMode, pProc.get(),
          mspCamProc.get());
    } break;
    case CAM_CTRL_MODE_TRIVIAL: {
      std::shared_ptr<CamProcess_Trivial> pProc =
          std::make_shared<CamProcess_Trivial>(mLog, mOpenId, cMode, cType,
                                               mExSet, mspCamAgent);
      mspCamProc = std::static_pointer_cast<CamProcess>(pProc);
      LL0("CC_mode:%d CamProc_Trivial:%p CamProc:%p", cMode, pProc.get(),
          mspCamProc.get());
    } break;
    case CAM_CTRL_MODE_OFFLINE: {
      std::shared_ptr<CamProcess_Offline> pProc =
          std::make_shared<CamProcess_Offline>(
              mLog, rParam.mSensorIdList, cMode, cType, mExSet, mspCamAgent);
      mspCamProc = std::static_pointer_cast<CamProcess>(pProc);
      LL0("CC_mode:%d CamProc_Offline:%p CamProc:%p", cMode, pProc.get(),
          mspCamProc.get());
    } break;
    default:
      break;
  }
  SHOW_LOG_INFO;
  return;
}

/******************************************************************************
 *
 ******************************************************************************/
void CamCtrl::close(void) {
  L_if(mspCamProc) mspCamProc.reset();
  return;
}

/******************************************************************************
 *
 ******************************************************************************/
int32_t CamCtrl::init(CamCtrlInit const& rInit) {
  std::lock_guard<std::mutex> _l(mOpLock);
  int32_t res = LAUNCH_RESULT_OK;
  if (mInited)
    return LAUNCH_RESULT_INVALID_OPERATION;
  mInited = true;
  mInit = rInit;
  U_if(!mspCamProc) return LAUNCH_RESULT_INVALID_OPERATION;
  CAM_TRACE_F_BEGIN(LOG_LV1, "CamCtrl::init", mOpenId);
  res = mspCamProc->init(mInit);
  CAM_TRACE_F_END();
  return res;
}

/******************************************************************************
 *
 ******************************************************************************/
void CamCtrl::uninit(void) {
  std::lock_guard<std::mutex> _l(mOpLock);
  if (!mInited)
    return;
  mInited = false;
  CAM_TRACE_F_BEGIN(LOG_LV1, "CamCtrl::uninit", mOpenId);
  L_if(mspCamProc) mspCamProc->uninit();
  CAM_TRACE_F_END();
  return;
}

/******************************************************************************
 *
 ******************************************************************************/
void CamCtrl::prestart(CamCtrlPreStart const& rPreStart) {
  std::lock_guard<std::mutex> _l(mOpLock);
  mPreStart = rPreStart;
  CAM_TRACE_F_BEGIN(LOG_LV1, "CamCtrl::prestart", mOpenId);
  L_if(mspCamProc) mspCamProc->prestart(mPreStart);
  CAM_TRACE_F_END();
  return;
}

/******************************************************************************
 *
 ******************************************************************************/
int32_t CamCtrl::config(CamCtrlCfg const& rCfg) {
  std::lock_guard<std::mutex> _l(mOpLock);
  if (!mInited)
    return LAUNCH_RESULT_INVALID_OPERATION;
  mCfg = rCfg;
  CAM_TRACE_F_BEGIN(LOG_LV1, "CamCtrl::config", mOpenId);
  L_if(mspCamProc) mspCamProc->config(mCfg);
  CAM_TRACE_F_END();
  //
  return LAUNCH_RESULT_OK;
}

/******************************************************************************
 *
 ******************************************************************************/
int32_t CamCtrl::start(CamCtrlStart const& rStart) {
  std::lock_guard<std::mutex> _l(mOpLock);
  int32_t res = LAUNCH_RESULT_OK;
  if (!mInited)
    return LAUNCH_RESULT_INVALID_OPERATION;
  CAM_TRACE_F_BEGIN(LOG_LV1, "CamCtrl::start", mOpenId);
  L_if(mspCamProc) res =
      mspCamProc->start(CamProcess::LaunchType::common, rStart);
  CAM_TRACE_F_END();
  return res;
}

/******************************************************************************
 *
 ******************************************************************************/
void CamCtrl::stop(CamCtrlStop const& rStop) {
  std::lock_guard<std::mutex> _l(mOpLock);
  if (!mInited)
    return;
  CAM_TRACE_F_BEGIN(LOG_LV1, "CamCtrl::stop", mOpenId);
  L_if(mspCamProc) mspCamProc->stop(CamProcess::LaunchType::common, rStop);
  CAM_TRACE_F_END();
  return;
}

/******************************************************************************
 *
 ******************************************************************************/
int32_t CamCtrl::startStream(CamCtrlStart const& rStart) {
  std::lock_guard<std::mutex> _l(mOpLock);
  int32_t res = LAUNCH_RESULT_OK;
  if (!mInited)
    return LAUNCH_RESULT_INVALID_OPERATION;
  CAM_TRACE_F_BEGIN(LOG_LV1, "CamCtrl::startStream", mOpenId);
  L_if(mspCamProc) res =
    mspCamProc->start(CamProcess::LaunchType::streaming, rStart);
  CAM_TRACE_F_END();
  return res;
}

/******************************************************************************
 *
 ******************************************************************************/
void CamCtrl::stopStream(CamCtrlStop const& rStop) {
  std::lock_guard<std::mutex> _l(mOpLock);
  if (!mInited)
    return;
  CAM_TRACE_F_BEGIN(LOG_LV1, "CamCtrl::stopStream", mOpenId);
  L_if(mspCamProc) mspCamProc->stop(CamProcess::LaunchType::streaming, rStop);
  CAM_TRACE_F_END();
  return;
}

/******************************************************************************
 *
 ******************************************************************************/
bool CamCtrl::preEnQ(std::shared_ptr<ICamCtrlJobber>& rspJobber) {
  // std::lock_guard<std::mutex> _l(mOpLock);
  // if (!mInited) return false;
  //
  bool ret = true;
  L_if(mspCamProc) ret = mspCamProc->preEnQ(rspJobber);
  return ret;
}

/******************************************************************************
 *
 ******************************************************************************/
bool CamCtrl::tryEnQ(std::shared_ptr<ICamCtrlJobber>& rspJobber) {
  // std::lock_guard<std::mutex> _l(mOpLock);
  // if (!mInited) return false;
  //
  L_if(mspCamProc) mspCamProc->tryEnQ(rspJobber);
  return true;
}

/******************************************************************************
 *
 ******************************************************************************/
bool CamCtrl::available(void) {
  // std::lock_guard<std::mutex> _l(mOpLock);
  // if (!mInited) return false;
  //
  L_if(mspCamProc) return mspCamProc->available();
  return true;
}

/******************************************************************************
 *
 ******************************************************************************/
int32_t CamCtrl::doInitPad(void) {
  // std::lock_guard<std::mutex> _l(mOpLock);
  // if (!mInited) return false;
  //
  L_if(mspCamProc) return mspCamProc->doInitPad();
  return -1;
}


/******************************************************************************
 *
 ******************************************************************************/
void CamCtrl::resumePeripheral(void) {
  L_if(mspCamProc) mspCamProc->resumePeripheral();
}

/******************************************************************************
 *
 ******************************************************************************/
void CamCtrl::waitPeripheralDone(void) {
  L_if(mspCamProc) mspCamProc->waitPeripheralDone();
}

/******************************************************************************
 *
 ******************************************************************************/
void CamCtrl::setAgent(
    std::shared_ptr<NSCam::camsys::camcoordinator::ICamCoordinatorAgent> const&
        rspAgent) {
  U_if(!rspAgent) LL0("NULL-CamAgent:%p", rspAgent.get());
  mspCamAgent = rspAgent;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
// ICamCtrl
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

/******************************************************************************
 *
 ******************************************************************************/
std::shared_ptr<ICamCtrl> ICamCtrl::createInstance(void) {
  std::shared_ptr<ICamCtrl> spCamCtrl = std::make_shared<CamCtrl>();
  LL("CamCtrl-CreateInstance[%p]", spCamCtrl.get());
  return spCamCtrl;
}

};  // namespace camctrl
};  // namespace camsys
};  // namespace NSCam
