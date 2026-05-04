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

#include "../../../../hw/camsys/cam_ctrl/CamFlow/CamProcess.h"

#include <algorithm>
#include <map>
#include <memory>
#include <string>
#include <utility>
#include <vector>

using NSCam::v3::pipeline::NSP1Node::NDDUtil;

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
namespace NSCam {
namespace camsys {
namespace camctrl {

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
// CamProcess::ReadoutLoop
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

/******************************************************************************
 *
 ******************************************************************************/
void CamProcess::ReadoutLoop::config(std::shared_ptr<CamProcess>& rspProcess) {
  LL0("this:%p", this);
  mwpProcess = rspProcess;
}

/******************************************************************************
 *
 ******************************************************************************/
bool CamProcess::ReadoutLoop::execution(void) {
#if 0
  std::shared_ptr<CamProcess> spProcess = mwpProcess.lock();
  LL3("self:%p spProc:%p", this, spProcess.get());
  U_if(!spProcess) {
    LL0("(!spProcess) return");
    return false;  // exit-loop
  }
  // the procedure of CamProcess
  U_if(!spProcess->isActive()) return false;  // exit-loop
  spProcess->runDeQ();
  spProcess->wakeUpDeQ();
#endif
  return true;  // go-on
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
// CamProcess::CamEvtListener
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

/******************************************************************************
 *
 ******************************************************************************/
CamProcess::CamEvtListener::CamEvtListener(
    LogInfo const& rLog,
    IRequestProcedure::IEvtListener::ID id,
    std::shared_ptr<HandlePipeDrv_T>& rspPipeDrv,
    std::shared_ptr<PipeData> rspPipeData)
    : mLog(rLog), mEvtID(id) {
  // SHOW_LOG_INFO;
  LL0("[CE::L] mEvtID:%d pPipeDrv:%p", id, rspPipeDrv.get());
  mspPipeDrv.reset();
  if (rspPipeDrv.get())
    mspPipeDrv = rspPipeDrv;
  mspPipeData.reset();
  if (rspPipeData.get())
    mspPipeData = rspPipeData;
}

/******************************************************************************
 *
 ******************************************************************************/
CamProcess::CamEvtListener::~CamEvtListener(void) {
  mspPipeDrv.reset();
}

/******************************************************************************
 *
 ******************************************************************************/
CamProcess::CamEvtListener::MsgRes CamProcess::CamEvtListener::wait(void) {
  LL3("EvtID:%d", mEvtID);
  {  // consider the wait/signal timing for mMsg assignment
    std::lock_guard<std::mutex> _l(mMsgLock);
    mIsBySignal = false;
    mMsg = SignalMessageReserved_Invalid;  // clear msg
  }
  CamProcess::CamEvtListener::MsgRes retMsg;
  //
  if (mEvtID == IRequestProcedure::IEvtListener::ID_SOF) {
    retMsg = waitForSOF();
  } else if (mEvtID == IRequestProcedure::IEvtListener::ID_DUE) {
    retMsg = waitForDUE();
  }
  return retMsg;
}

/******************************************************************************
 *
 ******************************************************************************/
void CamProcess::CamEvtListener::signal(jobid_t message) {
  LL3("msg:" P64_STR, P64_NUM(message));
  if (message == MSG_EXIT) {  // stop streaming
    LL0("msg:" P64_STR " - EXIT", P64_NUM(message));
  }  // MSG_EXIT MUST != SignalMessageReserved_Invalid
  {  // consider the wait/signal timing for mMsg assignment
    std::lock_guard<std::mutex> _l(mMsgLock);
    mIsBySignal = true;
    mMsg = message;
  }
  if (mspPipeDrv.get()) {
    intptr_t msg = (intptr_t)message;
    if (mEvtID == IRequestProcedure::IEvtListener::ID_SOF) {
      mspPipeDrv->signal_SOF(msg);
    } else if (mEvtID == IRequestProcedure::IEvtListener::ID_DUE) {
      mspPipeDrv->signal_DUE(msg);
    }
    LL2("[WaitMsg][%d] mMsg:" P64_STR " msg:" P64_STR, mEvtID, P64_NUM(mMsg),
        P64_NUM(message));
  }
}

/******************************************************************************
 *
 ******************************************************************************/
CamProcess::CamEvtListener::MsgRes CamProcess::CamEvtListener::waitForSOF(
    void) {
  bool wait_done = false;
  int64_t msg = 0;
  pipemgr::isp7::SofEvent event;
  if (mspPipeDrv.get()) {
    wait_done = mspPipeDrv->wait_SOF(msg, event);
  }
  CamProcess::CamEvtListener::MsgRes retMsg;
  {  // consider assignment, MsgRes::Response from SensorPipe or member
    std::lock_guard<std::mutex> _l(mMsgLock);
    retMsg.sof.Done = wait_done;
    if (wait_done) {
      if (mIsBySignal) {
        retMsg.sof.Response = mMsg;
      } else {
        retMsg.sof.Response = msg;  // msg from SensorPipe
      }
      retMsg.sof.SofIdx = event.eventSequenceNum;
      retMsg.sof.ProcessingNum = event.sofSequenceNum;
    } else if (mIsBySignal) {
      retMsg.sof.Response = mMsg;
    }
  }
  LL3("[JobSof] SOF (%d)[x%" PRIx64 "] wait_done(%d) msg(0x%" PRIx64
      ") - retMsg.sof.Response(0x%" PRIx64 ")",
      mIsBySignal, mMsg, wait_done, msg, retMsg.sof.Response);
  if (wait_done) {
    mspPipeData->updatePipeData(event);
  }
  return retMsg;
}

/******************************************************************************
 *
 ******************************************************************************/
CamProcess::CamEvtListener::MsgRes CamProcess::CamEvtListener::waitForDUE(
    void) {
  bool wait_done = false;
  int64_t msg = 0;
  if (mspPipeDrv.get()) {
    wait_done = mspPipeDrv->wait_DUE(msg);
  }
  CamProcess::CamEvtListener::MsgRes retMsg;
  {  // consider assignment, MsgRes::Response from SensorPipe or member
    std::lock_guard<std::mutex> _l(mMsgLock);
    retMsg.due.Done = wait_done;
    if (wait_done) {
      if (mIsBySignal) {
        retMsg.due.Response = mMsg;
      } else {
        retMsg.due.Response = msg;  // msg from SensorPipe
      }
    } else if (mIsBySignal) {
      retMsg.sof.Response = mMsg;
    }
  }
  LL3("[JobSof] DUE (%d)[x%" PRIx64 "] wait_done(%d) msg(0x%" PRIx64
      ") - retMsg.due.Response(0x%" PRIx64 ")",
      mIsBySignal, mMsg, wait_done, msg, retMsg.due.Response);
  return retMsg;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
// CamProcess
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

/******************************************************************************
 *
 ******************************************************************************/
CamProcess::CamProcess(LogInfo const& rLog,
                       int32_t const& rSensorID,
                       CAM_CTRL_MODE const& rMode,
                       CAM_CTRL_TYPE const& rType,
                       uint32_t const& rExSet,
                       std::shared_ptr<ICamCoordinatorAgent> const& rspCamAgent,
                       bool isYuvSensor,
                       bool isExternalIsp,
                       bool bDisableInflightPad)
    : mLog(rLog),
      mSensorID(rSensorID),
      mMode(rMode),
      mType(rType),
      mExSet(rExSet) {
  // SHOW_LOG_INFO;
  FL_I;
  CAM_TRACE_F_BEGIN(LOG_LV1, "CamProcess::CTOR", mSensorID);
  //
  {
    mbBufReleased = ((NSCam::Utils::Properties::property_get_int32(
                        CC_CMD_STR_DISABLE_SUSPEND_RELEASE_BUFFER,
                        CC_CMD_VAR_DISABLE_SUSPEND_RELEASE_BUFFER))
                        ? false
                        : true);
    mbReleaseBufferWithDebounce =
      (NSCam::Utils::Properties::property_get_int32(
        CC_CMD_STR_ENABLE_RELEASE_BUFFER_WITH_DEBOUNCE,
        CC_CMD_VAR_ENABLE_RELEASE_BUFFER_WITH_DEBOUNCE) > 0);
    if (mbReleaseBufferWithDebounce) {
      mReleaseBufferMaxDebounceCnt =
        NSCam::Utils::Properties::property_get_int32(
          CC_CMD_STR_RELEASE_BUFFER_MAX_DEBOUNCE_CNT,
          CC_CMD_VAR_RELEASE_BUFFER_MAX_DEBOUNCE_CNT);
    }
    mReqRegID = IRequestRegulator::ID_UNKNOWN;  // offline
    if (mMode == CAM_CTRL_MODE_SIMPLE || mMode == CAM_CTRL_MODE_TRIVIAL)
      mReqRegID = IRequestRegulator::ID_IMAGE_ON_DEMAND;
    else if (mMode == CAM_CTRL_MODE_NORMAL)
      mReqRegID = (mType == CAM_CTRL_TYPE_ODT)
                      ? IRequestRegulator::ID_STT_ON_DEMAND
                      : IRequestRegulator::ID_CONTINUOUS_STT;
  }
  {  // decide whether evtLoop thread is enabled
    mEvtLoop.setLog(mLog);
    mEvtLoop.init();
    int32_t disable_event_thd_def = CC_CMD_VAL_DISABLE_EVENT_LOOP_THREAD;
    if (mMode == CAM_CTRL_MODE_SIMPLE || mMode == CAM_CTRL_MODE_TRIVIAL ||
        mMode == CAM_CTRL_MODE_OFFLINE)
      disable_event_thd_def = 1;
    int32_t disable_event_thd = disable_event_thd_def;
    int32_t disable_event_thd_cmd =
        NSCam::Utils::Properties::property_get_int32(
            CC_CMD_STR_DISABLE_EVENT_LOOP_THREAD,
            CC_CMD_VAL_DISABLE_EVENT_LOOP_THREAD);
    if (disable_event_thd_cmd != CC_CMD_VAL_DISABLE_EVENT_LOOP_THREAD)
      disable_event_thd = disable_event_thd_cmd;
    if (disable_event_thd == 1)
      mEvtLoop.setPassive();
    LL0("%s : cmd:%d def:%d final[%d]", CC_CMD_STR_DISABLE_EVENT_LOOP_THREAD,
        disable_event_thd_cmd, disable_event_thd_def, disable_event_thd);
  }
  //
  mspExeCtx = std::make_shared<ExecutionContext>(mLog);
  LL1("This:%p mspExeCtx:%p", this, mspExeCtx.get());
  L_if(mspExeCtx.get() != nullptr) {
    char str[256] = {0};
    U_if(0 > snprintf(str, sizeof(str), "CamCtrl[%d][%d:0x%X]",
      mSensorID, mMode, mType)) {
      MY_LOGW("snprintf failed");
    }
    std::string str_name(str);
    mspExeCtx->setName(str_name);
    mspExeCtx->mSensorID = mSensorID;
    mspExeCtx->mMode = mMode;
    mspExeCtx->mType = mType;
    mspExeCtx->mbPassiveExecution = mEvtLoop.isPassive();
    mspExeCtx->mspCamAgent.reset();
    mspExeCtx->mspCamAgent = rspCamAgent;
    if (rspCamAgent != nullptr) {
      mspExeCtx->mpCamDeliver = rspCamAgent->getCamDeliver();
    }
    mspExeCtx->mspPipeDrv.reset();
    mspExeCtx->mIsYuvSensor = isYuvSensor;
    mspExeCtx->mIsExternalIsp = isExternalIsp;
    L_if(mspExeCtx->mspCamAgent.get() != nullptr) {
      CAM_TRACE_F_BEGIN(LOG_LV1, "CamProcess::PipeDrv", mSensorID);
      mspExeCtx->mspSensorPipeProvider.reset();
      mspExeCtx->mspRawPipeProvider.reset();
      if (mMode == CAM_CTRL_MODE_OFFLINE) {  // or ID_ODT
        mspExeCtx->mspRawPipeProvider =
            mspExeCtx->mspCamAgent->getRawPipeProvider();
        U_if(!mspExeCtx->mspRawPipeProvider) FTL_RET(RET_VOID);
        std::shared_ptr<HandlePipeDrv_Raw_T> spHandlePipeDrvRaw =
            std::make_shared<HandlePipeDrv_Raw_T>(
                "Raw_PIPEDRV", mLog, 0, mspExeCtx->mspRawPipeProvider);
        if (spHandlePipeDrvRaw.get()) {
          spHandlePipeDrvRaw->init();
          mspExeCtx->mspPipeDrv = std::static_pointer_cast<HandlePipeDrv_T>(
              spHandlePipeDrvRaw);  // cast of shared_ptr
        }
      } else {
        mspExeCtx->mspSensorPipeProvider =
            mspExeCtx->mspCamAgent->getSensorPipeProvider();
        U_if(!mspExeCtx->mspSensorPipeProvider) FTL_RET(RET_VOID);
        std::shared_ptr<HandlePipeDrv_Sen_T> spHandlePipeDrvSen =
            std::make_shared<HandlePipeDrv_Sen_T>(
                "Sen_PIPEDRV", mLog, mSensorID,
                mspExeCtx->mspSensorPipeProvider,
                isYuvSensor, isExternalIsp);
        if (spHandlePipeDrvSen.get()) {
          spHandlePipeDrvSen->init();
          mspExeCtx->mspPipeDrv = std::static_pointer_cast<HandlePipeDrv_T>(
              spHandlePipeDrvSen);  // cast of shared_ptr
        }
      }
      L_if(mspExeCtx->mspPipeDrv.get()) mspExeCtx->mspPipeDrv->log();
      CAM_TRACE_F_END();
    }
    //
    {  // decide whether launch thread is enabled
      int32_t disable_launch_thd_def =
          CC_CMD_VAL_DISABLE_ASSIST_LAUNCHER_THREAD;
      if (mMode == CAM_CTRL_MODE_SIMPLE || mMode == CAM_CTRL_MODE_TRIVIAL)
        disable_launch_thd_def = 1;
      int32_t disable_launch_thd = disable_launch_thd_def;
      int32_t disable_launch_thd_cmd =
          NSCam::Utils::Properties::property_get_int32(
              CC_CMD_STR_DISABLE_ASSIST_LAUNCHER_THREAD,
              CC_CMD_VAL_DISABLE_ASSIST_LAUNCHER_THREAD);
      if (disable_launch_thd_cmd != CC_CMD_VAL_DISABLE_ASSIST_LAUNCHER_THREAD)
        disable_launch_thd = disable_launch_thd_cmd;
      mspExeCtx->mInitWithParallel.store((disable_launch_thd == 0),
                                         std::memory_order_release);
      LL0("%s : cmd:%d def:%d final[%d]",
          CC_CMD_STR_DISABLE_ASSIST_LAUNCHER_THREAD, disable_launch_thd_cmd,
          disable_launch_thd_def, disable_launch_thd);
    }
    //
    if (mReqRegID != IRequestRegulator::ID_UNKNOWN) {
      CAM_TRACE_F_BEGIN(LOG_LV1, "CamProcess::ReqReg", mSensorID);
      mspExeCtx->mspReqReg = std::static_pointer_cast<HandleReqReg_T>(
          std::make_shared<HandleReqReg_EXT_T>("EXT_REQREG", mLog,
                                                mReqRegID, mSensorID));
      L_if(mspExeCtx->mspReqReg) mspExeCtx->mspReqReg->log();
      CAM_TRACE_F_END();
      if (mReqRegID == IRequestRegulator::ID_CONTINUOUS_STT ||
          mReqRegID == IRequestRegulator::ID_STT_ON_DEMAND) {
        mInflightPadJob = true;
        int32_t disable_prv_pad = NSCam::Utils::Properties::property_get_int32(
            CC_CMD_STR_DISABLE_INFLIGHT_PAD, CC_CMD_VAL_DISABLE_INFLIGHT_PAD);
        if (disable_prv_pad > 0)
          mInflightPadJob = false;
        if (bDisableInflightPad)
          mInflightPadJob = false;
        LL0("%s=%d ReqRegID=%d InflightPadJob=%d",
            CC_CMD_STR_DISABLE_INFLIGHT_PAD, disable_prv_pad, mReqRegID,
            mInflightPadJob);
      }
      mspReqRegCfg = std::make_shared<ReqRegCfg>();
      L_if(mspReqRegCfg) mspReqRegCfg->mpProc =
          static_cast<IRequestProcedure*>(this);
    }  // else : no need the RequestRegulator
    //
    mspExeCtx->mspPipeData = std::make_shared<PipeData>(mLog);
    //
    mspExeCtx->mspNumMgr = std::make_shared<JobNumMgr>(mLog);
    L_if(mspExeCtx->mspNumMgr) mspExeCtx->mspNumMgr->reset();
    //
    mspCfger = std::make_shared<CamAssist_Configurer>(mspExeCtx);
    L_if(mspCfger) (*mspCfger)();
    //
    mspJobAst = std::make_shared<CamAssist_JobHelper>();
    L_if(mspJobAst) mspJobAst->configure(mspExeCtx, mspExeCtx->mspNumMgr);
    //
    mspBufMap = std::make_shared<CamAssist_BufMapper>(mspExeCtx);
    //
    mspLauncher = std::make_shared<CamAssist_Launcher>(mspExeCtx);
    //
    if (mspExeCtx && mspExeCtx->mspMetaDump != nullptr)
      mspExeCtx->mspMetaDump.reset();
    U_if(MetadataDumper::isCtrlOn(mLog)) mspExeCtx->mspMetaDump =
        std::make_shared<MetadataDumper>(mLog);
    if (mReqRegID == IRequestRegulator::ID_CONTINUOUS_STT && mspExeCtx) {
      mspExeCtx->mspPipeEvt =
        std::make_shared<ExecutionContext::PipeEvtListener>(mLog, mspExeCtx);
    }
    //
    mspExeCtx->mbEnableAiseg = (NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.aiseg.enable", MTKCAM_AISEG_SUPPORT) > 0);
  }
  LL1("mspExeCtx:%p", mspExeCtx.get());
  mspExeCtx->mbEnableStartSensor =
    NSCam::Utils::Properties::property_get_int32(
      CC_CMD_STR_ENABLE_START_SENSOR, CC_CMD_VAL_ENABLE_START_SENSOR);
  CAM_TRACE_F_END();
  FL_O;
}

/******************************************************************************
 *
 ******************************************************************************/
CamProcess::~CamProcess(void) {
  FL_I;
  if (mspExeCtx && mspExeCtx->mspPipeDrv.get() != nullptr) {
    mspExeCtx->mspPipeDrv->uninit();
    mEvtLoop.uninit();
    mspExeCtx->clearStoreBuffer();
    mspExeCtx.reset();
  }
  FL_O;
}

/******************************************************************************
 *
 ******************************************************************************/
void CamProcess::open(void) {
  CAM_TRACE_F_BEGIN(LOG_LV1, "CamProcess::open", mSensorID);
  L_if(mspExeCtx && mspExeCtx->mspReqReg) mspExeCtx->mspReqReg->open();
  CAM_TRACE_F_END();
}

/******************************************************************************
 *
 ******************************************************************************/
void CamProcess::close(void) {
  CAM_TRACE_F_BEGIN(LOG_LV1, "CamProcess::close", mSensorID);
  L_if(mspExeCtx && mspExeCtx->mspReqReg) mspExeCtx->mspReqReg->close();
  CAM_TRACE_F_END();
}

/******************************************************************************
 *
 ******************************************************************************/
int32_t CamProcess::init(CamCtrlInit const& rInit) {
  int32_t res = LAUNCH_RESULT_OK;
  U_if(!mspExeCtx || !mspExeCtx->mspCamAgent) {
    MY_LOGF("[Assert] mspExeCtx: %p || mspExeCtx->mspCamAgent is nullptr",
            mspExeCtx.get());
    return res;
  }
  CAM_TRACE_F_BEGIN(LOG_LV1, "CamProcess::init", mSensorID);
  mspExeCtx->mCamInit = rInit;
  mspExeCtx->mMaxVhdrExpNum = rInit.mMaxVhdrExpNum;
  mspExeCtx->mRGBWOutputMode = rInit.mRGBWOutputMode;
  mspExeCtx->mbTraceDebug = rInit.mbTraceDebug;
  mspExeCtx->mbVhdrFusEnable = rInit.mbVhdrFusEnable;
  if (mType == CAM_CTRL_TYPE_ODT) {
    if (mspExeCtx->mMaxVhdrExpNum > 0 && mspExeCtx->mbVhdrFusEnable) {
      mspExeCtx->mLastOdtValidExpNum = rInit.mCfgValidExpNum;
    } else {
      mspExeCtx->mLastOdtValidExpNum = 1;
    }
  }
  mspExeCtx->mbEnableMultiFd = rInit.mMaxVhdrExpNum > 0 &&
                              rInit.mRGBWOutputMode != MTK_SENSOR_RGBW_DUAL &&
                              NSCam::camsys::p1dma::queryP1DmaMultiFDSupport();
  mspExeCtx->mExposureBase = rInit.mExposureBase;
  mspExeCtx->mSensorSize = rInit.mSensorSize;
  mspExeCtx->mopSensorMode = rInit.mSensorMode;
  mspExeCtx->mopPrepareNewSensorMode = rInit.mSensorMode;
  mspExeCtx->mIsLaggingLaunch = rInit.mbIsLaggingLaunch;
  mspExeCtx->mPublicNodeIds = rInit.mPublicNodeIds;
  L_if(mspExeCtx->mspReqReg) {
    mspExeCtx->mspReqReg->init();
  }
  U_if(mspExeCtx->mspMetaDump) {
    mspExeCtx->mspMetaDump->log(JOB_ID_UNDEF, &rInit.mCfgAppMeta, "MW.cfg-APP");
    mspExeCtx->mspMetaDump->log(JOB_ID_UNDEF, &rInit.mCfgHalMeta, "MW.cfg-HAL");
  }
  //
  int32_t internal_readout_thread_def = 0;
#if CC_CFG_ENABLE_INTERNAL_READOUT_THREAD
  internal_readout_thread_def = 1;
#endif
  int32_t internal_readout_thread = internal_readout_thread_def;
  int32_t internal_readout_thread_cmd =
      NSCam::Utils::Properties::property_get_int32(
          CC_CMD_STR_ENABLE_INTERNAL_READOUT_THREAD,
          CC_CMD_VAL_ENABLE_INTERNAL_READOUT_THREAD);
  if (internal_readout_thread_cmd != CC_CMD_VAL_ENABLE_INTERNAL_READOUT_THREAD)
    internal_readout_thread = internal_readout_thread_cmd;
  LL0("%s : cmd:%d def:%d final[%d]", CC_CMD_STR_ENABLE_INTERNAL_READOUT_THREAD,
      internal_readout_thread_cmd, internal_readout_thread_def,
      internal_readout_thread);
  auto spThis = shared_from_this();
  std::shared_ptr<CamProcess> spProcess =
      std::static_pointer_cast<CamProcess>(spThis);
  if (mMode == CAM_CTRL_MODE_OFFLINE) {
    mspExeCtx->mspRawPipeJob =
      std::make_shared<ExecutionContext::RawPipeJobListener>(mLog,
                                                             spProcess);
  } else {
    mspExeCtx->mspSensorPipeJob =
      std::make_shared<ExecutionContext::SensorPipeJobListener>(mLog,
                                                                spProcess);
  }
  if (internal_readout_thread > 0) {
    mspReadoutLoop = std::make_shared<ReadoutLoop>(mLog);
    L_if(mspReadoutLoop) mspReadoutLoop->config(spProcess);
  }
  if (rInit.mIsFlushReCfg) {
    res = mspExeCtx->mspCamAgent->preReconfigure(mSensorID,
                                                 rInit.mFlushReCfgFrameNo);
  }
  //
  L_if(mspLauncher) {
    std::vector<std::weak_ptr<ProcedureThread>>* pTd = nullptr;
    std::vector<std::weak_ptr<ProcedureThread>> vTd;
    bool isParallel =
      mspExeCtx->mInitWithParallel.load(std::memory_order_acquire);
    if (isParallel) {
      pTd = &vTd;
      std::shared_ptr<AlterableThread> spEvtTd = mEvtLoop.getExeThread().lock();
      if (spEvtTd)
        vTd.emplace_back(std::static_pointer_cast<ProcedureThread>(spEvtTd));
      if (mspReadoutLoop)
        vTd.emplace_back(
            std::static_pointer_cast<ProcedureThread>(mspReadoutLoop));
    }
    U_if(mType == CAM_CTRL_TYPE_ODT) isParallel = false;
    mspLauncher->setup(isParallel, mspReqRegCfg, pTd);
    LL0("isInParallel=%d ThdNum:%zu", mspLauncher->isInParallel(), vTd.size());
    mspLauncher->trigger();
  }
  CAM_TRACE_F_BEGIN(LOG_LV1, "CamAgent::configSensor", mSensorID);
  if (!rInit.mIsFlushReCfg)
    res = mspExeCtx->mspCamAgent->configSensor(mSensorID);
  else
    res = mspExeCtx->mspCamAgent->configSensor(mSensorID,
        rInit.mFlushReCfgFrameNo, rInit.mCfgHalMeta);
  setLaunchState(LaunchState::sensor_config);
  U_if(res != 0) {
    MY_LOGW("CamAgent::configSensor return ErrorCode(%d)", res);
    if (mspLauncher)
      mspLauncher->terminate();  // join Launcher as Exception-Handling
    return res;
  }
  if (rInit.mbIsOfflineSync || rInit.mbIsLaggingLaunch) {
    L_if(mspLauncher) mspLauncher->finish();
  }
  CAM_TRACE_F_END();
  //
  auto const pHalSensorList = NSCam::IHalSensorList::get();
  if (pHalSensorList) {
    auto sensorDevId = pHalSensorList->querySensorDevIdx(mSensorID);
    NSCam::SensorStaticInfo info;
    pHalSensorList->querySensorStaticInfo(sensorDevId, &info);
    auto mode_size = sizeof(info.mode_stats)/sizeof(info.mode_stats[0]);
    for (uint16_t mode = 0; mode < mode_size; mode++) {
      mspExeCtx->mMaxFrameLengthMap.emplace(
        mode, info.mode_stats[mode].max_framelength);
      mspExeCtx->mFineIntegLineMap.emplace(
        mode, info.mode_stats[mode].fine_integ_line);
    }
  } else {
    LL0("cannot get sensorlist");
  }
  CAM_TRACE_F_END();
  return res;
}

/******************************************************************************
 *
 ******************************************************************************/
void CamProcess::uninit(void) {
  CAM_TRACE_F_BEGIN(LOG_LV1, "CamProcess::uninit", mSensorID);
  L_if(mspExeCtx && mspExeCtx->mspReqReg) mspExeCtx->mspReqReg->uninit();
  mspReadoutLoop.reset();
  CAM_TRACE_F_END();
}

/******************************************************************************
 *
 ******************************************************************************/
int32_t CamProcess::config(CamCtrlCfg const& rCfg) {
  int32_t res = LAUNCH_RESULT_OK;
  U_if(!mspExeCtx) {
    MY_LOGF("[Assert] mspExeCtx NULL");
    return LAUNCH_RESULT_INVALID_OPERATION;
  }
  CAM_TRACE_F_BEGIN(LOG_LV1, "CamProcess::config", mSensorID);
  mspExeCtx->mCamCfg = rCfg;
  mspExeCtx->mbEarlyReply = rCfg.mIsEarlyReply;
  mspExeCtx->mbEarlyDispatch = rCfg.mbEarlyDispatch;
  //
  LL0("[config_check] ApptData[%zu]", rCfg.mvAppointData.size());
  mspExeCtx->mwpCamNotify = rCfg.mwpNotify;
  mspExeCtx->mpP1OfflineNotify = rCfg.mpP1OfflineNotify;
  mspExeCtx->mvApptData = rCfg.mvAppointData;
  //
  U_if(!mspExeCtx->mspCamAgent) {
    MY_LOGF("[Assert] mspExeCtx->mspCamAgent NULL");
    return LAUNCH_RESULT_INVALID_OPERATION;
  }
  CAM_TRACE_F_BEGIN(LOG_LV1, "CamAgent::configNonLaggingP1Drv", mSensorID);
  // if configNonLaggingP1Drv in request time, bypass halmeata to CamAgent
  if (rCfg.mReCfgHalMeta.isEmpty() || rCfg.mReCfgFrameNo < 0) {
    res = mspExeCtx->mspCamAgent->configNonLaggingP1Drv();
  } else {
    if (rCfg.mIsFlushReCfg) {
      res = mspExeCtx->mspCamAgent->configP1DrvAfterFlush(mSensorID,
                                              rCfg.mReCfgFrameNo,
                                              rCfg.mReCfgHalMeta);
    } else {
      res = mspExeCtx->mspCamAgent->configP1Drv(mSensorID, rCfg.mReCfgFrameNo,
                                              rCfg.mReCfgHalMeta);
    }
  }
  U_if(res != 0) {
    MY_LOGW("CamAgent::configNonLaggingP1Drv return ErrorCode(%d)", res);
    if (mspLauncher)
      mspLauncher->terminate();  // join Launcher as Exception-Handling
    return res;
  }
  CAM_TRACE_F_END();
  if (mspBufMap && mspExeCtx->mopSensorMode.has_value())
    (*mspBufMap)(mspExeCtx->mopSensorMode.value());
  CAM_TRACE_F_END();
  return res;
}

/******************************************************************************
 *
 ******************************************************************************/
void CamProcess::prestart(CamCtrlPreStart const& rPreStart) {
  U_if(!mspExeCtx || !mspExeCtx->mspCamAgent || !mspExeCtx->mspReqReg) {
    MY_LOGF("[Assert] mspExeCtx: %p || mspExeCtx->mspCamAgent || "
            "mspExeCtx->mspReqReg is nullptr", mspExeCtx.get());
    return;
  }
  U_if(mspExeCtx->mspMetaDump) {
    mspExeCtx->mspMetaDump->log(JOB_ID_UNDEF, &rPreStart.mAppMeta,
                                "MW.prestart-APP");
    mspExeCtx->mspMetaDump->log(JOB_ID_UNDEF, &rPreStart.mHalMeta,
                                "MW.prestart-HAL");
  }
  if (rPreStart.mbIsRawSwitch && mbBufReleased && mspBufMap) {
    LL1("Recreate storagebuffer in resume flow");
    CAM_TRACE_F_BEGIN(LOG_LV1, "CamCtrl::Recreate storagebuffer", mSensorID);
    mspBufMap->applyConfiguration(rPreStart.mSensorMode);
    CAM_TRACE_F_END();
  }
  bool isReconfig = rPreStart.mFrameNo >= 0;
  bool isOfflineSync = isReconfig || rPreStart.mbIsOfflineSync;
  L_if(mspExeCtx->mopSensorMode.has_value())
    LL0("Prestart: isReconfig(%d) isOfflineSync(%d) targetMode(%d) prvMode(%d)"
        " FrameNo(%d) ", isReconfig, isOfflineSync, rPreStart.mSensorMode,
        mspExeCtx->mopSensorMode.value(), rPreStart.mFrameNo);
  if (isReconfig) {
    CAM_TRACE_F_BEGIN(LOG_LV1, "3A::reConfig3A", mSensorID);
    reConfig3A(rPreStart);
    CAM_TRACE_F_END();
    CAM_TRACE_F_BEGIN(LOG_LV1, "ISP::reConfigISP", mSensorID);
    reConfigISP(rPreStart);
    CAM_TRACE_F_END();
    CAM_TRACE_F_BEGIN(LOG_LV1, "Aiseg::reConfigAiseg", mSensorID);
    reConfigAiseg(rPreStart);
    CAM_TRACE_F_END();
  }
  if (isOfflineSync) {
    CAM_TRACE_F_BEGIN(LOG_LV1, "3A::set3ASyncSetting", mSensorID);
    set3ASyncSetting(rPreStart);
    CAM_TRACE_F_END();
  }
  CAM_TRACE_F_BEGIN(LOG_LV1, "SensorPipe::setSensorControl", mSensorID);
  setSensorInitialSetting(rPreStart);
  CAM_TRACE_F_END();
  if (isReconfig) {
    CAM_TRACE_F_BEGIN(LOG_LV1, "CamAgent::configSensor", mSensorID);
    mspExeCtx->mspCamAgent->configSensor(mSensorID, rPreStart.mFrameNo,
                                        rPreStart.mHalMeta);
    CAM_TRACE_F_END();
  }
  // Lock Ois Cases
  // Case 1 : bLockOis + resume stage laggingLaunch sensor
  // Case 2 : bLockOis + config stage
  if (mspExeCtx->mCamInit.mbLockOis &&
      ((rPreStart.mbIsLagging == 1 && rPreStart.mFrameNo >= 0) ||
        rPreStart.mFrameNo == -1)) {
    if (!mspExeCtx->mCamInit.mpSensorDataProvider) {
      MY_LOGE("pSensorProvider is null");
    } else {
      CAM_TRACE_F_BEGIN(LOG_LV1, "OIS::waitOisLock", mSensorID);
      if (!mspExeCtx->mCamInit.mpSensorDataProvider->waitOisLock()) {
        MY_LOGW("OIS lock not ready");
      }
      CAM_TRACE_F_END();
    }
  }
  if (isReconfig) {
    mspExeCtx->mspReqReg->resume();
  }
  if (!rPreStart.mbIsRawSwitch && mspExeCtx->mbEnableStartSensor) {
    CAM_TRACE_F_BEGIN(LOG_LV1, "SensorPipe::startSensor", mSensorID);
    L_if(mspExeCtx->mspPipeDrv)
      mspExeCtx->mspPipeDrv->startSensor();
    CAM_TRACE_F_END();
  }
  if (isReconfig && rPreStart.mbIsLagging == false) {
    CAM_TRACE_F_BEGIN(LOG_LV1, "CamAgent::config", mSensorID);
    mspExeCtx->mspCamAgent->configP1Drv(mSensorID, rPreStart.mFrameNo,
                                              rPreStart.mHalMeta);
    CAM_TRACE_F_END();
  }
  // store new sensor mode
  mspExeCtx->mopSensorMode = rPreStart.mSensorMode;
  mspExeCtx->mopPrepareNewSensorMode = rPreStart.mSensorMode;
  //
  mspExeCtx->mbPrepVhdrFusEnable = rPreStart.mbVhdrFusEnable;
  mspExeCtx->mbRealVhdrFusEnable = rPreStart.mbVhdrFusEnable;
  mspExeCtx->mbRealDolFusEnable = rPreStart.mbDolFusEnable;
  return;
}

/******************************************************************************
 *
 ******************************************************************************/
int32_t CamProcess::start(LaunchType const type, CamCtrlStart const& rStart) {
  U_if(!mspExeCtx) {
    MY_LOGF("[Assert] mspExeCtx NULL");
    return LAUNCH_RESULT_INVALID_OPERATION;
  }
  int32_t res = LAUNCH_RESULT_OK;
  LaunchState state = getLaunchState();
  mLaunchType.store(type, std::memory_order_release);
  LL1("LaunchType(%d) LaunchState[%d]", type, state);
  if (isActive()) {
    LL0("no-need to start(%d) LaunchState[%d]", type, getLaunchState());
    return res;
  }
  CAM_TRACE_F_BEGIN(LOG_LV1, "CamProcess::start", mSensorID);
  mEvtLoop.startLoop();  // without enterThread() first
  //
  L_if(mspExeCtx->mspPipeDrv) {
    if (mMode == CAM_CTRL_MODE_OFFLINE) {
      auto rspRawPipeJobListener =
        std::static_pointer_cast<IRawPipeJobListener_T>(
        mspExeCtx->mspRawPipeJob);
      LL0("mspPipeDrv->start with RawPipeJobListener(%p)",
        rspRawPipeJobListener.get());
      res = mspExeCtx->mspPipeDrv->start(rspRawPipeJobListener);
    } else {
      auto rspListener =
        std::static_pointer_cast<pipemgr::isp7::IEventListener>(
        mspExeCtx->mspPipeEvt);
      auto rspSensorPipeJobListener =
        std::static_pointer_cast<ISensorPipeJobListener_T>(
        mspExeCtx->mspSensorPipeJob);
      LL0("mspPipeDrv->start with listener(%p) SensorPipeJobListener(%p)",
          rspListener.get(), rspSensorPipeJobListener.get());
      res = mspExeCtx->mspPipeDrv->start(rspListener, rspSensorPipeJobListener);
    }
  }
  U_if(res != LAUNCH_RESULT_OK) return res;
  L_if(type == LaunchType::streaming && mbBufReleased && mspBufMap &&
       !rStart.mbP1Only && mspExeCtx->mopSensorMode.has_value()) {
    LL1("Recreate storagebuffer in resume flow");
    CAM_TRACE_F_BEGIN(LOG_LV1, "CamCtrl::Recreate storagebuffer", mSensorID);
    mspBufMap->applyConfiguration(mspExeCtx->mopSensorMode.value());
    CAM_TRACE_F_END();
  }
  CAM_TRACE_F_BEGIN(LOG_LV1, "CamAgent::informInflight", mSensorID);
  L_if(mspExeCtx->mspCamAgent) {
    if (type == LaunchType::streaming)
      mspExeCtx->mspCamAgent->notifyResumeDone(mSensorID);
    mspExeCtx->mspCamAgent->informInflight(mSensorID, true);  // mSensorID
  }
  mspExeCtx->mDisableEnQAndSend.store(false, std::memory_order_release);
  CAM_TRACE_F_END();
  //
  L_if(mspLauncher) mspLauncher->finish();  // Launcher join/done
  //
  setLaunchState(LaunchState::common_on);
  if (mspReadoutLoop) {
    mspReadoutLoop->start();  // call start directly, no-matter enter() or not
    LL3("[ReadoutLoop] mspReadoutLoop(%p) after start", mspReadoutLoop.get());
  }
  CAM_TRACE_F_END();
  return res;
}

/******************************************************************************
 *
 ******************************************************************************/
void CamProcess::stop(LaunchType const type,
    CamCtrlStop const& rStop __attribute__((unused))) {
  LaunchState state = getLaunchState();
  LL1("LaunchType(%d) LaunchState[%d]", type, state);
  CAM_TRACE_F_BEGIN(LOG_LV1, "CamProcess::stop", mSensorID);
  bool skip_stop = (state == LaunchState::idle);
  if (skip_stop) {
    LL0("no-need to stop(%d) LaunchState[%d]", type, getLaunchState());
    return;
  }
  L_if(mspExeCtx && mspExeCtx->mspCamAgent) {
    {
      auto pTB = CAM_ULOG_TIMEBOMB_VERBOSE_CREATE(Utils::ULog::MOD_P1NODE_BASIC,
          "Camcoordinator",
          2500, 2500, 2500,
          "notifyBreakFrameSync timeout");
      CAM_TRACE_F_BEGIN(LOG_LV1, "CamAgent::notifyBreakFrameSync", mSensorID);
      mspExeCtx->mspCamAgent->notifyBreakFrameSync(mSensorID);
      CAM_TRACE_F_END();
    }
  }
  {
    std::lock_guard<std::mutex> _l(mDropLock);
    L_if(mspExeCtx) {
      mspExeCtx->mDisableEnQAndSend.store(true, std::memory_order_release);
    }
  }
  L_if(mspExeCtx && mspExeCtx->mspCamAgent) {
    {
      auto pTB = CAM_ULOG_TIMEBOMB_VERBOSE_CREATE(Utils::ULog::MOD_P1NODE_BASIC,
          "Camcoordinator",
          1500, 1500, 1500,
          "informInflight timeout");
      CAM_TRACE_F_BEGIN(LOG_LV1, "CamAgent::informInflight", mSensorID);
      mspExeCtx->mspCamAgent->informInflight(mSensorID, false);
      CAM_TRACE_F_END();
    }
  }
  L_if(mspExeCtx) {
    {
      std::lock_guard l(mspExeCtx->mTbMapMtx);
      mspExeCtx->mTbMap.clear();
    }
  }
  L_if(mspExeCtx && mspExeCtx->mspCamAgent) {
    LL0("CamAgent stop type[%d]", type);
    if (type == LaunchType::streaming) {
      CAM_TRACE_F_BEGIN(LOG_LV1, "CamAgent::notifySuspend", mSensorID);
      mspExeCtx->mspCamAgent->notifySuspend(mSensorID);
      CAM_TRACE_F_END();
    }
  }
  // maybe remove +++
  {
    std::lock_guard<std::mutex> _l(mDropLock);
    if (mMode != CAM_CTRL_MODE_OFFLINE) {
      notifyAgentDrop();
    }
  }
  // maybe remove ---
  // clear buffer in CamCtrl first
  clearQueJobWithDropBack(QueType::Prepare);
  clearQueJobWithDropBack(QueType::Abandon);
  mEvtLoop.stopLoop();
  L_if(mspExeCtx && mspExeCtx->mspPipeDrv) {
    if (type == LaunchType::streaming) {
      setLaunchState(LaunchState::streaming_off);
      mspExeCtx->mspPipeDrv->pause();
    } else {
      setLaunchState(LaunchState::idle);
      mspExeCtx->mspPipeDrv->stop();
    }
    if (mspExeCtx->mbEnableStartSensor)
      mspExeCtx->mspPipeDrv->stopSensor();
  }
  CAM_TRACE_F_BEGIN(LOG_LV1, "CamProcess::StoppingLocking", mSensorID);
  { std::lock_guard<std::mutex> _l(mStoppingLock); }
  CAM_TRACE_F_END();
  // clear buffer in sensorPipe after stop/pause
  {
    std::lock_guard<std::mutex> _l(mStoppingLock);
    clearQueJobWithDropBack(QueType::Process);
    clearQueJobWithDropBack(QueType::Readout);
  }
  L_if(mspExeCtx && mspExeCtx->mspReqReg) {
    if (type == LaunchType::streaming)
      mspExeCtx->resetPipeQueCnt();
    else
      mspExeCtx->mspReqReg->stop();
    mspExeCtx->mRequestEnrolled.store(false, std::memory_order_release);
  }
  if (getMode() != CAM_CTRL_MODE_NORMAL)
    CamProcess::releaseStorageBuffer(type);
  CAM_TRACE_F_BEGIN(LOG_LV1, "CamAgent::flush", mSensorID);
  L_if(mspExeCtx && mspExeCtx->mspCamAgent) {
    if (type == LaunchType::streaming) {
      LL0("no-need to flush CamAgent LaunchType[%d]", type);
    } else {
      mspExeCtx->mspCamAgent->flush(mSensorID);  // mSensorID
    }
  }
  CAM_TRACE_F_END();
  {
    // for Job sequence, clear Prepare => Process => Readout => Abandon
    std::lock_guard<std::mutex> _l(mStoppingLock);
    clearQueJobWithDropBack(QueType::Prepare);
    clearQueJobWithDropBack(QueType::Process);
    clearQueJobWithDropBack(QueType::Readout);
    clearQueJobWithDropBack(QueType::Abandon);
  }
  if (mspReadoutLoop)
    mspReadoutLoop->exit();  // without stop first
  CAM_TRACE_F_BEGIN(LOG_LV1, "CamProcess::EvtLoopJoin", mSensorID);
  mEvtLoop.exitThread();
  CAM_TRACE_F_END();
  CAM_TRACE_F_END();
}

/******************************************************************************
 *
 ******************************************************************************/
void CamProcess::releaseStorageBuffer(LaunchType const type,
                                      bool const isRawSwitch) {
  // clear buffer in Storagebuffer
  if (mspExeCtx) {
    if (type == LaunchType::streaming && mbBufReleased) {
      if (mspExeCtx->mspCamAgent && isRawSwitch) {
        CAM_TRACE_SF_LV_BEGIN(mspExeCtx->mbTraceDebug,
                            "CamAgent::waitUntilRawSwitchOnDeqDone",
                            mspExeCtx->mRawSwitchFrameNo, mspExeCtx->mSensorID);
        mspExeCtx->mspCamAgent->waitUntilRawSwitchOnDeqDone(
                            mspExeCtx->mSensorID, mspExeCtx->mRawSwitchFrameNo);
        CAM_TRACE_SF_LV_END();
      }
      LL1("Release storagebuffer in suspend flow rs(%d)", isRawSwitch);
      mspExeCtx->clearStoreBuffer();
    }
  }
}

/******************************************************************************
 *
 ******************************************************************************/
bool CamProcess::preEnQ(std::shared_ptr<ICamCtrlJobber>& spJobber) {
  LL1("Active(%d) QueuedCnt(%" PRId64 ") ccJobID(%d)", isActive(),
      getQueuedCnt(), ((spJobber) ? spJobber->id() : (-1)));
  // U_if(!isActive()) return;  // no-matter before/after active
  bool ret = true;
  SpJob spJob = nullptr;
  CamProcess::prepareArrivalJob(spJobber, spJob);
  U_if(!spJob) {
    LL0("NO-Job");
    return false;
  }
  if (mspExeCtx && spJob->mspCtrlJob && spJob->mspCtrlJob->mbRestreaming) {
    mspExeCtx->mIsRestreamingPad = true;
    mspExeCtx->mRestreamingPadIsEnq.store(false, std::memory_order_release);
  }
  if (mspJobAst == nullptr) {
    MY_LOGE("mspJobAst == nullptr");
    return false;
  }
  mspJobAst->jobStoreBufInit(spJob);
  std::lock_guard<std::mutex> _l(mDropLock);
  auto job_id = spJob->id();
  if (mspExeCtx->mDisableEnQAndSend.load(std::memory_order_acquire)) {
    {
      JobScopeLock sl(spJob);
      mspExeCtx->delJob(QueType::Prepare, job_id);  // remove this pad job
    }
    LL0("No preEnQ after notify drop");
    return false;
  }
  U_if(mspExeCtx->mspMetaDump && spJob->mspCtrlJob &&
       !(spJob->mspCtrlJob->mMetaSet.empty())) {
    mspExeCtx->mspMetaDump->log(
        job_id, &(spJob->mspCtrlJob->mMetaSet[0]->appMeta), "MW.que-APP");
    mspExeCtx->mspMetaDump->log(
        job_id, &(spJob->mspCtrlJob->mMetaSet[0]->halMeta), "MW.que-HAL");
  }
  //
  L_if(mpCamOpFactory) {
    CamOperation* pCamOp = mpCamOpFactory->create();
    L_if(pCamOp) {
      pCamOp->remount(JobOperation::Cfg(QueType::Prepare, spJob->id()));
      SpJob& spPreJob = pCamOp->mJobOp.job();
      L_if(spPreJob) {
        spPreJob->setReceiveDone(true);   // directly set true after locking
        spPreJob->setBufInfoReady(true);  // directly set true after locking
      }
      pCamOp->onDirectlyProcess();
      U_if(pCamOp->mJobOp.job() == nullptr) {
        mspExeCtx->getJob(QueType::Abandon, job_id, spJob);
        LL_AS(spJob, mLog.Id, "Abandon-Job-Found " JID_STR, JID_NUM(job_id));
        mspExeCtx->delJob(QueType::Abandon, job_id);  // remove this abandon job
        ret = false;
        notifyAbnormalFrmID(job_id);
      }
    }
    mpCamOpFactory->destroy(pCamOp);
  }
  // Let regulator enque after enqueued.
  mspExeCtx->mRequestEnrolled.store(true, std::memory_order_release);
  return ret;
}

/******************************************************************************
 *
 ******************************************************************************/
void CamProcess::tryEnQ(std::shared_ptr<ICamCtrlJobber>& spJobber) {
  LL2("Active(%d) QueuedCnt(%" PRId64 ") ccJobID(%d)", isActive(),
      getQueuedCnt(), ((spJobber) ? spJobber->id() : (-1)));
  U_if(!isActive()) return;  // should not be called before active
  CAM_CHECK_FPS("EnQ");
  SpJob spJob = nullptr;
  prepareArrivalJob(spJobber, spJob);
  U_if(!mspExeCtx || !spJob) return;
  U_if(mspExeCtx->mspMetaDump && spJob->mspCtrlJob &&
       !(spJob->mspCtrlJob->mMetaSet.empty())) {
    mspExeCtx->mspMetaDump->log(
        spJob->id(), &(spJob->mspCtrlJob->mMetaSet[0]->appMeta), "MW.que-APP");
    mspExeCtx->mspMetaDump->log(
        spJob->id(), &(spJob->mspCtrlJob->mMetaSet[0]->halMeta), "MW.que-HAL");
  }
  auto isAbandonMode = false;
  if (spJob->mspCtrlJob != nullptr && spJob->mspCtrlJob->mbAbandonMode) {
    isAbandonMode = true;
    JobScopeLock sl(spJob);
    spJob->setBufInfoReady(true);
  }
  if (isAbandonMode && spJob->mDirectEnQ) {
    auto jobId = spJob->id();
    MY_LOGD("Seamless abandon");
    constexpr auto queType = QueType::Prepare;
    mspExeCtx->delJob(queType, jobId);  // del first
    clearQueJobWithDropBack(queType, true);
    mspExeCtx->addJob(queType, spJob);
    {
      JobScopeLock sl(spJob);
      spJob->setSettingNotifyDone(true);
    }
    bool dummy1, dummy2;
    runEnQ(jobId, 0, true, dummy1, dummy2);
  } else if (mspExeCtx->mspReqReg) {
    mspExeCtx->mspReqReg->enrollRequest(spJob->id());
  }
  mspExeCtx->mRequestEnrolled.store(true, std::memory_order_release);
}

/******************************************************************************
 *
 ******************************************************************************/
bool CamProcess::available(void) {
  U_if(!mspExeCtx || !mspExeCtx->mspReqReg) return true;  // e.g. offline
  return mspExeCtx->mspReqReg->available();
}

/******************************************************************************
 *
 ******************************************************************************/
int32_t CamProcess::doInitPad(bool restreaming_pad __attribute__((unused))) {
  return 0;
}

/******************************************************************************
 *
 ******************************************************************************/
void CamProcess::resumePeripheral(void) {}

/******************************************************************************
 *
 ******************************************************************************/
void CamProcess::waitPeripheralDone(void) {}

/******************************************************************************
 *
 ******************************************************************************/
void CamProcess::cueFrameStart(bool isAvailableForNextReq
                               __attribute__((unused))) {
  triggerFrameStart();
}

/******************************************************************************
 *
 ******************************************************************************/
bool CamProcess::hintForEnQ(jobid_t const& jobId,
                            int32_t const& sofIdx,
                            jobid_t const& idWhoGenPad,
                            jobid_t& resId,
                            bool isTryAlt,
                            bool onReady) {
  LL2("job:" JID_STR " sofIdx(%d) idWhoGenPad:" JID_STR,
    JID_NUM(jobId), sofIdx, JID_NUM(idWhoGenPad));
  bool done = false;
  bool isEnQ = false;
  bool isDrop = false;
  if (mspExeCtx->mDisableEnQAndSend.load(std::memory_order_acquire)) {
    resId = JOB_ID_UNDEF;
    return (isEnQ);
  }
  CAM_TRACE_F_BEGIN(LOG_LV1, "hintForEnQ", jobId);
  SpJob pPendingJob;
  // regulator hint to enque job which is not pad
  if (jobId != JOB_ID_UNDEF) {
    // resId == JOB_ID_UNDEF : enque fail or getSetting fail
    // done : enque fail is true, getSetting fail is false
    resId = CamProcess::runEnQ(jobId, sofIdx, onReady, done, isDrop,
        &pPendingJob);
    if (resId != JOB_ID_UNDEF) {
      isEnQ = true;
    }
    if (pPendingJob != nullptr && !pPendingJob->mIs3aNeedPad) {
      pPendingJob.reset();
    }
  }
  jobid_t req_id = resId;
  jobid_t pad_id = JOB_ID_UNDEF;
  // enque fail or pad
  // enable pad only after request enrolled
  if (!isDrop && !isEnQ &&
      ((mInflightPadJob && isTryAlt) || jobId == JOB_ID_UNDEF) &&
      mspExeCtx->mRequestEnrolled.load(std::memory_order_acquire)) {
    jobid_t hintProviderId = (jobId != JOB_ID_UNDEF) ? jobId : idWhoGenPad;
    PadParam param;
    param.mbOnReady = onReady;
    param.mPendingJid = hintProviderId;
    param.pReqJob = pPendingJob.get();
    resId = insertPadJob(param);
    pad_id = resId;
    isEnQ = resId == JOB_ID_UNDEF ? false : true;
  }
  if (done)
    resId = jobId;  // replace resId while done, even inserted PadJob
  LL_AS((req_id == JOB_ID_UNDEF) || (mLog.Lv > LOG_LV1), mLog.Id,
        "done=%d isTryAlt(%d) onReady(%d) sofIdx(%d) jobId(" JID_STR
        ") EnQ(" JID_STR ") Pad(" JID_STR ") resId(" JID_STR ")",
        done, isTryAlt, onReady, sofIdx, JID_NUM(jobId), JID_NUM(req_id),
        JID_NUM(pad_id), JID_NUM(resId));
  CAM_TRACE_F_END();
  return (isEnQ || isDrop);
}

/******************************************************************************
 *
 ******************************************************************************/
IRequestProcedure::IEvtListener* CamProcess::createEvtListener(
    IRequestProcedure::IEvtListener::ID id) {
  CamEvtListener* pCamEvt = new CamEvtListener(mLog, id, mspExeCtx->mspPipeDrv,
                                               mspExeCtx->mspPipeData);
  if (pCamEvt) {
    std::lock_guard<std::mutex> _l(mCamEvtLock);
    mvpCamEvt.push_back(pCamEvt);
  }
  LL1("id:%d - return pCamEvt:%p cast:%p", id, pCamEvt,
      (static_cast<IEvtListener*>(pCamEvt)));
  return (static_cast<IEvtListener*>(pCamEvt));
}

/******************************************************************************
 *
 ******************************************************************************/
void CamProcess::destroyEvtListener(
    IRequestProcedure::IEvtListener* pEvtListener) {
  std::lock_guard<std::mutex> _l(mCamEvtLock);
  auto it = std::find(mvpCamEvt.begin(), mvpCamEvt.end(), pEvtListener);
  if (it != mvpCamEvt.end()) {
    mvpCamEvt.erase(it);
    delete pEvtListener;  // ~CamEvtListener()
  } else {
    MY_LOGW("[%p] NOT-FOUND", (void*)pEvtListener);
    LL1("return pEvtListener:%p", pEvtListener);
  }
}

/******************************************************************************
 *
 ******************************************************************************/
void CamProcess::reConfig3A(CamCtrlPreStart const& rPreStart
                                  __attribute__((unused))) {
  //
}

/******************************************************************************
 *
 ******************************************************************************/
void CamProcess::reConfigISP(CamCtrlPreStart const& rPreStart
                                  __attribute__((unused))) {
  //
}

/******************************************************************************
 *
 ******************************************************************************/
void CamProcess::reConfigAiseg(CamCtrlPreStart const& rPreStart
                                  __attribute__((unused))) {
  //
}

/******************************************************************************
 *
 ******************************************************************************/
void CamProcess::set3ASyncSetting(CamCtrlPreStart const& rPreStart
                                  __attribute__((unused))) {
  //
}

/******************************************************************************
 *
 ******************************************************************************/
void CamProcess::notifyRequestDrain(uint64_t const& frameNo) {
  //
}

/******************************************************************************
 *
 ******************************************************************************/
void CamProcess::suspend3A(uint64_t const& frameNo
                           __attribute__((unused))) {
  //
}

/******************************************************************************
 *
 ******************************************************************************/
void CamProcess::suspendAiseg(void) {
  //
}

/******************************************************************************
 *
 ******************************************************************************/
void CamProcess::setSensorInitialSetting(CamCtrlPreStart const& rPreStart
                                         __attribute__((unused))) {
  // set sensor initial setting with specific value
}

/******************************************************************************
 *
 ******************************************************************************/
void CamProcess::fillJobSetting(SpJob& rSpJob) {
  std::shared_ptr<CamCtrlJob>& spCtrlJob = rSpJob->mspCtrlJob;
  if (spCtrlJob) {
    // prepare output data
    if (rSpJob->mPipeJob.isSen()) {
      if (spCtrlJob->mSeamlessSwitchSensorMode != -1) {
        rSpJob->mopSensorMode = spCtrlJob->mSeamlessSwitchSensorMode;
        rSpJob->mbSensorModeChanged = true;
        mspExeCtx->resetDebounceCnt();
        mspExeCtx->mopPrepareNewSensorMode =
          spCtrlJob->mSeamlessSwitchSensorMode;
        mspExeCtx->mHasModeChanged.store(true, std::memory_order_release);
        mspExeCtx->mbPrepVhdrFusEnable = spCtrlJob->mbVhdrFusEnable;
      } else {
        rSpJob->mopSensorMode = mspExeCtx->mopPrepareNewSensorMode;
      }
    } else if (rSpJob->mPipeJob.isRaw()) {
      rSpJob->mopSensorMode = mspExeCtx->mopSensorMode;
    }
    rSpJob->mPreDummyCount = spCtrlJob->mPreDummyCount;
    rSpJob->mbPreDummyProlongFrameLength =
        spCtrlJob->mbPreDummyProlongFrameLength;
    if (mspExeCtx->mHasModeChanged.load(std::memory_order_acquire)) {
      rSpJob->mDebounceCnt = mspExeCtx->incAndGetDebounceCnt();
    }
  }
  rSpJob->mbVhdrFusEnable = mspExeCtx->mbPrepVhdrFusEnable;
  rSpJob->mbNeedVhdrTimestamp =
      (mspExeCtx->mMaxVhdrExpNum > 1 &&
      mspExeCtx->mType != CAM_CTRL_TYPE_ODT);
  L_if(rSpJob->mopSensorMode.has_value())
    LL2(JID_STR " sensor mode (%d)", JID_NUM(rSpJob->id()),
      rSpJob->mopSensorMode.value());
}

/******************************************************************************
 *
 ******************************************************************************/
void CamProcess::prepareArrivalJob(std::shared_ptr<ICamCtrlJobber>& spJobber,
                                   SpJob& rSpJob) {
  U_if(!mspExeCtx || (!mspJobAst)) return;
  int32_t manualPrefix = getManualPrefix();
  U_if(!mspJobAst->reqJobReceiving(rSpJob, spJobber, manualPrefix)) return;
  U_if(!rSpJob) {
    LL0("NO-Job");
    return;
  }
  LL3("SpJob" JID_STR, JID_NUM(rSpJob->id()));
  JobScopeLock sl(rSpJob);
  std::shared_ptr<CamCtrlJob>& spCtrlJob = rSpJob->mspCtrlJob;
  if (spCtrlJob) {
    if (spCtrlJob->mbRawSwitchOff) {
      MY_LOGD(LOG_TAG_ENQ "-NO ENQ" JID_STR, JID_NUM(rSpJob->id()));
      notifyAbnormalFrmID(rSpJob->id());
      mspExeCtx->mRequestEnrolled.store(false, std::memory_order_release);
      notifyRequestDrain(rSpJob->mFrmId);
      mspExeCtx->mRawSwitchFrameNo = rSpJob->mFrmId;
      mspExeCtx->mbIsRawSwitching.store(true, std::memory_order_release);
      mspExeCtx->mbRawSwitchEnqDone.store(false, std::memory_order_release);
      mspExeCtx->mbRawSwitchDeqDone.store(false, std::memory_order_release);
      // Need to atomic raw switch and enq job
      // If doRawSwitchOff is done which returns true, suspend 3A & Aiseg and
      // release working buffer.
      // IsRawSwitching done only after 3A & Aiseg suspend
      if (mspExeCtx->doRawSwitchOff()) {
        std::lock_guard<std::mutex> _l(mStoppingLock);
        suspend3A(mspExeCtx->mRawSwitchFrameNo);
        suspendAiseg();
        releaseStorageBuffer(LaunchType::streaming, true);
        mspExeCtx->mbIsRawSwitching.store(false, std::memory_order_release);
      } else {
        // make sure raw switch is done if IsRawSwitching = false
        CAM_TRACE_SF_LV_BEGIN(mspExeCtx->mbTraceDebug,
                           "CamCtrl::waitRawSwitchOff",
                            rSpJob->id(), mspExeCtx->mSensorID);
        std::unique_lock<std::mutex> _l(mspExeCtx->mRawSwitchLock);
        mspExeCtx->mRawSwitchCv.wait(_l, [&] {
          MY_LOGD("wait raw switch done...");
          return !mspExeCtx->mbIsRawSwitching.load(
            std::memory_order_acquire);});
        CAM_TRACE_SF_LV_END();
        suspend3A(mspExeCtx->mRawSwitchFrameNo);
        suspendAiseg();
        releaseStorageBuffer(LaunchType::streaming, true);
      }
      rSpJob.reset();
      return;
    } else if (spCtrlJob->mbSuspend) {
      MY_LOGD(LOG_TAG_ENQ "-DROP" JID_STR, JID_NUM(rSpJob->id()));
      L_if(mspExeCtx->mspCamAgent) {
        auto pTB = CAM_ULOG_TIMEBOMB_VERBOSE_CREATE(
            Utils::ULog::MOD_P1NODE_BASIC,
            "Camcoordinator",
            500, 500, 500,
            "notifyBreakFrameSync timeout");
        CAM_TRACE_SF_LV_BEGIN(mspExeCtx->mbTraceDebug,
            "CamAgent::notifyBreakFrameSync",
            rSpJob->id(), mspExeCtx->mSensorID);
        mspExeCtx->mspCamAgent->notifyBreakFrameSync(mSensorID);
        CAM_TRACE_SF_LV_END();
      }
      notifyAbnormalFrmID(rSpJob->id());
      mspExeCtx->mRequestEnrolled.store(false, std::memory_order_release);
      notifyRequestDrain(rSpJob->mFrmId);
      {
        std::unique_lock<std::mutex> _l(mspExeCtx->mDrainMtx);
        mspExeCtx->mDrainCv.wait(_l, [&] {
          MY_LOGD("wait enq done to drain, job remain: %zu",
                  mspExeCtx->useQue(QueType::Prepare).size());
          return mspExeCtx->useQue(QueType::Prepare).empty();});
      }
      mspExeCtx->mspPipeDrv->drain();
      {
        std::unique_lock<std::mutex> _l(mspExeCtx->mDrainMtx);
        mspExeCtx->mDrainCv.wait(_l, [&] {
          MY_LOGD("wait deq done, job remain: process(%zu) readout(%zu)",
                  mspExeCtx->useQue(QueType::Process).size(),
                  mspExeCtx->useQue(QueType::Readout).size());
          return mspExeCtx->useQue(QueType::Process).empty() &&
                 mspExeCtx->useQue(QueType::Readout).empty();});
      }
      rSpJob.reset();
      return;
    }
    mspExeCtx->mbVhdrFusEnable = spCtrlJob->mbVhdrFusEnable;
  }
  mspExeCtx->addJob(QueType::Prepare, rSpJob);
  rSpJob->setQueType((int32_t)QueType::Prepare);
  fillJobSetting(rSpJob);
  U_if(!rSpJob->mopSensorMode.has_value()) return;
  // check and create buffer
  if (rSpJob->mbSensorModeChanged) {
    L_if(mspBufMap) {
      LL1("Create storagebuffer");
      mspBufMap->applyConfiguration(rSpJob->mopSensorMode.value());
    }
  }
  // release buffer when count to max debounce count
  if (mbReleaseBufferWithDebounce &&
    rSpJob->mDebounceCnt == mReleaseBufferMaxDebounceCnt &&
    mspExeCtx->mHasModeChanged.exchange(false, std::memory_order_acq_rel)) {
    mspExeCtx->clearStorageBuffer(rSpJob->mopSensorMode.value());
  }
}

/******************************************************************************
 *
 ******************************************************************************/
bool CamProcess::packageFinishJob(std::shared_ptr<ICamCtrlJobber>& spJobber) {
  U_if(!mpCamOpFactory || !mspExeCtx || !mspJobAst) return false;
  uint8_t const unknown = 0;
  uint8_t const found = 1;
  uint8_t const done = 2;
  uint8_t state = unknown;
  CamOperation* pCamOp = mpCamOpFactory->create();
  do {
    state = unknown;
    L_if(pCamOp) {
      pCamOp->remount(JobOperation::Cfg(QueType::Readout));
      SpJob& out_job = pCamOp->mJobOp.job();
      if (out_job) {
        auto jobId = out_job->id();
        state = found;
        if (!CAM_BIT(out_job->getReadoutState(),
            (uint32_t)(CamBufOutState::ready_all_bit))) {
          continue;  // re-try as ReadoutState not complete
        } else {
          // skip if dummy
          if (auto spCtrlJob = out_job->mspCtrlJob; spCtrlJob) {
            // dump target
            auto vType = {CAM_BUF_IMGO};
            for (auto type : vType) {
              if (!mspExeCtx->mvStoreBuf[type])
                continue;
              auto nodeId =
                (pipemgr::isp7::NodeId)mspExeCtx->mvStoreBuf[type]->mNodeID;
              // skip if camctrljob have same dma buffer
              auto isRepeatingBuf = [&](void) -> bool {
                for (auto& dataInfo : spCtrlJob->mInfoSet) {
                  if (nodeId == dataInfo.id)
                    return !(type == CAM_BUF_IMGO &&
                             spCtrlJob->mIsNeedImgo.has_value() &&
                             spCtrlJob->mIsNeedImgo.value());
                }
                return false;
              };
              if (isRepeatingBuf())
                continue;
              auto isMultiImgo = [&](void) -> bool {
                for (auto& dataInfo : spCtrlJob->mInfoSet) {
                  if (dataInfo.id == pipemgr::isp7::NODE_ID_MAIN_STREAM)
                    return true;
                }
                return false;
              };
              // Only camctrl imgo case. Overwrite nodeId for pass NDD rule
              if (type == CAM_BUF_IMGO && !isMultiImgo())
                nodeId = pipemgr::isp7::NODE_ID_MAIN_STREAM;
              std::shared_ptr<SubBufExport> spExp = nullptr;
              if (NDDUtil::queryIsNDDEnable()) {
                std::shared_ptr<StorageBuffer::Subscriber> spSub =
                    out_job->mvSubBuf[type];
                std::shared_ptr<ExecutionContext::StoreBuffer> spBuf =
                    mspExeCtx->mvStoreBuf[type];
                U_if(!spSub || !spBuf) {
                  LL3("return Buf[%d] spSub(%p) spBuf(%p)" JID_STR,
                      type, spSub.get(), spBuf.get(), JID_NUM(out_job->id()));
                  continue;
                }
                spExp = spBuf->mspExport;
                U_if(!spExp) {
                  LL3("return Buf[%d] spExp(%p)" JID_STR, type, spExp.get(),
                      JID_NUM(out_job->id()));
                  continue;
                }
                if (out_job->mFrameNumSet.size() != 0 && !isMultiImgo()) {
                  spExp->enroll(out_job->mFrameNumSet[0], type, spSub);
                  spExp->setNddJobId(jobId);
                } else {
                  LL0("meta FrameNumSet.size() == 0");
                }
                out_job->spExp = spExp;
              }
              out_job->dumpBuffer(type, nodeId, spExp.get());
            }
          }
        }
        pCamOp->onPostResult();
        if (!out_job) {
          mspExeCtx->getJob(QueType::Abandon, jobId, out_job);
          LL_AS(out_job, mLog.Id, "Abandon-Job-Found " JID_STR, JID_NUM(jobId));
          clearQueJobWithDropBack(QueType::Abandon);
          break;
        }
        {
          std::lock_guard<std::mutex> _l(mspExeCtx->mDrainMtx);
          delQueJob(QueType::Readout, out_job->id());
        }
        // release buffer directly after sensor mode change frame been dequeued
        if (!mbReleaseBufferWithDebounce && out_job->mbSensorModeChanged &&
          out_job->mopSensorMode.has_value()) {
          mspExeCtx->clearStorageBuffer(out_job->mopSensorMode.value());
        }
        //
        if (mspJobAst->reqJobReleasing(out_job, spJobber))
          state = done;
      }
    }
  } while (state == found);
  mpCamOpFactory->destroy(pCamOp);
  if (state == done)
    return true;
  return false;
}

/******************************************************************************
 *
 ******************************************************************************/
jobid_t CamProcess::runEnQ(jobid_t const jobId,
                           int32_t const sofIdx __attribute__((unused)),
                           bool const onReady,
                           bool& rDone,
                           bool& rDrop,
                           SpJob* pSpJob) {
  jobid_t ret_id = JOB_ID_UNDEF;
  U_if(!mpCamOpFactory || !mspExeCtx || !(mspExeCtx->mspPipeData) ||
       !(mspExeCtx->mspPipeDrv)) return ret_id;
  if (mspJobAst == nullptr) {
    MY_LOGE("mspJobAst == nullptr");
    return ret_id;
  }
  {
    SpJob pJob;
    mspExeCtx->getJob(QueType::Prepare, jobId, pJob);
    if (pJob) {
      CAM_TRACE_SF_LV_BEGIN(mspExeCtx->mbTraceDebug,
                            "CamCtrl::jobStoreBufInit",
                            pJob->id(), mspExeCtx->mSensorID);
      mspJobAst->jobStoreBufInit(pJob);
      CAM_TRACE_SF_LV_END();
    }
  }
  std::lock_guard<std::mutex> _l(mDropLock);
  if (mspExeCtx->mDisableEnQAndSend.load(std::memory_order_acquire)) {
    LL0("No enque after agent notify drop");
    return ret_id;
  }
  CamOperation* pCamOp = mpCamOpFactory->create();
  L_if(pCamOp) {
    LL3("remount " JID_STR, JID_NUM(jobId));
    pCamOp->remount(JobOperation::Cfg(QueType::Prepare, jobId));
    SpJob& spJob = pCamOp->mJobOp.job();
    if (spJob) {
      if (pSpJob != nullptr) {
        *pSpJob = spJob;
      }
      // [FIXME] remove this
      spJob->mPadJobId = mspJobAst->genPadJobId();
      auto qid = (spJob->mspCtrlJob) ? spJob->mspCtrlJob->mQid : -1;
      spJob->mbHintOnReady = onReady;
      pCamOp->onEnQ();
      if (spJob && spJob->mIs3aNeedPad) {
        mspJobAst->jobStoreBufUninit(spJob);
        LL0("Need to uninit storageBuf, when 3a not ready for getSetting");
      }
      if (qid >= 0) {
        CAM_TRACE_F_ASYNC_END(LOG_LV1, "Cam:%d@P1-ENQ|%d|FrameNo:%d",
          mspExeCtx->mSensorID, qid, qid);
      }
    }
    if (spJob) {
      ret_id = spJob->id();
    } else if (pCamOp->mJobOp.isDrop()) {
      rDone = true;
      rDrop = true;
    }
  }
  mpCamOpFactory->destroy(pCamOp);
  if (ret_id != JOB_ID_UNDEF) {
    rDone = true;
  } else {
    {
      SpJob done_job = nullptr;
      mspExeCtx->getJob(QueType::Abandon, jobId, done_job);
      U_if(done_job) {
        rDone = true;
        rDrop = true;
      }
      LL_AS(rDone, mLog.Id, "Abandon-Job-Found " JID_STR, JID_NUM(jobId));
    }
    clearQueJobWithDropBack(QueType::Abandon);
  }
  return ret_id;
}

/******************************************************************************
 *
 ******************************************************************************/
bool CamProcess::goDeQ(const PipeJob_T& pipeJob,
                       std::shared_ptr<ICamCtrlJobber>& jobber) {
  U_if(!mpCamOpFactory || !mspJobAst || !mspExeCtx ||
       !(mspExeCtx->mspNumMgr)) return false;
  jobid_t ret_id = JOB_ID_UNDEF;
  bool is_pad_readout = false;
  bool need_suspend_3A = false;
  CamOperation* pCamOp = mpCamOpFactory->create();
  L_if(pCamOp) {
    if (!(pCamOp->onDeQ(pipeJob))) {
      mpCamOpFactory->destroy(pCamOp);
      return false;
    }
    L_if(pCamOp->mJobOp.job()) {
      ret_id = pCamOp->mJobOp.job()->id();
      need_suspend_3A = pCamOp->mJobOp.job()->mbRawSwitchLastDeq;
      LL3("ReadoutQ.size(%zu) JobDeQ.id(" JID_STR ") suspend3A(%d)",
          mspExeCtx->mReadoutQ.size(),
          JID_NUM(pCamOp->mJobOp.job()->id()),
          need_suspend_3A);
    }
  }  // (is_pad_readout == false) : readout job is not pad or readout fail
  is_pad_readout = mspExeCtx->mspNumMgr->isPadJob(ret_id);
  mpCamOpFactory->destroy(pCamOp);
  //
  if (is_pad_readout) {
    LL1("pad_readout: " JID_STR, JID_NUM(ret_id));
    SpJob spJob = nullptr;
    if ([&](void) -> bool {
        std::lock_guard<std::mutex> _l(mspExeCtx->mDrainMtx);
        return popQueJob(QueType::Readout, spJob, ret_id) && spJob;}()) {
      mspJobAst->padJobDestroy(spJob);
    }
    mspExeCtx->mDrainCv.notify_one();
    if (need_suspend_3A) {
      {
        std::unique_lock<std::mutex> _l(mspExeCtx->mRawSwitchLock);
        mspExeCtx->mbIsRawSwitching.store(false, std::memory_order_release);
      }
      mspExeCtx->mRawSwitchCv.notify_one();
    }
    return false;
  } else {
    auto ret = packageFinishJob(jobber);
    if (!ret)
      LL0("packageFinishJob return false");  // should not be empty-result
    mspExeCtx->mDrainCv.notify_one();
    // suspend3A should be after packageFinishJob
    if (need_suspend_3A) {
      {
        std::unique_lock<std::mutex> _l(mspExeCtx->mRawSwitchLock);
        mspExeCtx->mbIsRawSwitching.store(false, std::memory_order_release);
      }
      mspExeCtx->mRawSwitchCv.notify_one();
    }
    return ret;
  }
  return true;
}

/******************************************************************************
 *
 ******************************************************************************/
jobid_t CamProcess::insertPadJob(PadParam const& rParam) {
  auto pReqJob = rParam.pReqJob;
  jobid_t ret_id = JOB_ID_UNDEF;
  U_if(!mspExeCtx || !mspJobAst || !mpCamOpFactory) return ret_id;
  LL1("Active(%d) QueuedCnt(%" PRId64 ")", isActive(), getQueuedCnt());
  CAM_TRACE_F_BEGIN(LOG_LV1, "insertPadJob", getQueuedCnt());
  LL2("PadParam: mbForInitial(%d), mbOnReady(%d), mbRestreaming(%d), "
    "mPendingJid(" JID_STR ")",
    rParam.mbForInitial, rParam.mbOnReady, rParam.mbRestreaming,
    JID_NUM(rParam.mPendingJid));
  SpJob spJob = nullptr;
  jobid_t padJobId = pReqJob != nullptr ? pReqJob->mPadJobId : JOB_ID_UNDEF;
  bool usePreDummySetting = false;
  SpJob spPendingJob = nullptr;
  auto isPadExist = [&](void) -> bool {
    for (auto it = mspExeCtx->mvReservedPad.begin();
              it != mspExeCtx->mvReservedPad.end(); it++) {
      if (*it == rParam.mPendingJid) {
        it = mspExeCtx->mvReservedPad.erase(it);
        return true;
      }
    }
    return false;
  };
  if (isPadExist()) {
    LL1("Pad Exist: init(%d) id(%" PRId64 ")",
         rParam.mbForInitial, rParam.mPendingJid);
    mspJobAst->padJobCreate(spJob, rParam.mbForInitial, rParam.mPendingJid,
      rParam.mPendingJid, REQ_ID_UNDEF);
  } else {
    {
      mspExeCtx->getJob(QueType::Prepare, rParam.mPendingJid, spPendingJob);
      if (spPendingJob) {
        if (spPendingJob->mPreDummyCount > 0) {
          usePreDummySetting = true;
        }
      }
    }
    if (usePreDummySetting) {
      // gen pad job id without manual prefix
      mspJobAst->padJobCreate(spJob, rParam.mbForInitial, rParam.mPendingJid,
        JOB_ID_UNDEF, REQ_ID_UNDEF);
    } else {
      int32_t manualPrefix = getManualPrefix();
      mspJobAst->padJobCreate(spJob, rParam.mbForInitial, rParam.mPendingJid,
        padJobId, manualPrefix);
    }
  }
  if (spJob != NULL) {
    JobScopeLock sl(spJob);
    spJob->mbHintOnReady = rParam.mbOnReady;
    spJob->mbUseInitSetting = rParam.mbRestreaming;
    // find ProlongFrameLength hint from mPendingJid
    if (spPendingJob && usePreDummySetting) {
      // get from 3a latest api & set to job
      spJob->mPreDummySettingId = getLatestSettingID();
      if (spPendingJob->mbPreDummyProlongFrameLength) {
        spJob->mopProlongFrameLength = true;
      }
      --spPendingJob->mPreDummyCount;
    }
    mspExeCtx->addJob(QueType::Prepare, spJob);
    spJob->setQueType((int32_t)QueType::Prepare);

    if (pReqJob != nullptr) {
      JobScopeLock sl(spJob);
      spJob->setSettingReady(true);
      spJob->swapSetting(*pReqJob);
#if MTKCAM_CAMCTRL_LOG_LEVEL_DEFAULT > 2
      for (uint32_t t = CAM_BUF_1ST; t < CAM_BUF_NUM; t++) {
        if (spJob->mvSubBuf[t]) {
          spJob->mvSubBuf[t]->storeStreamJobId(spJob->id());
        }
      }
#endif
    } else {
      mspJobAst->jobStoreBufInit(spJob);
    }
  }
  std::lock_guard<std::mutex> _l(mDropLock);
  if (mspExeCtx->mDisableEnQAndSend.load(std::memory_order_acquire)) {
    {
      JobScopeLock sl(spJob);
      if (spJob != NULL)
        mspExeCtx->delJob(QueType::Prepare, spJob->id());  // remove this padjob
    }
    LL0("No enque after agent notify drop");
    return ret_id;
  }
  U_if(!spJob) {
    LL0("NO-Job");
    return ret_id;
  }

  CamOperation* pCamOp = mpCamOpFactory->create();
  L_if(pCamOp) {
    LL2("[PadJob] remount " JID_STR, JID_NUM(spJob->id()));
    pCamOp->remount(JobOperation::Cfg(QueType::Prepare, spJob->id()));
    pCamOp->onDirectlyProcess();
    ret_id = pCamOp->mJobOp.jobID();
    U_if(ret_id == JOB_ID_UNDEF) {
      LL0("[PadJob] NOT-Process-OK - " JID_STR, JID_NUM(spJob->id()));
      if (spJob != NULL) {
        mspExeCtx->delJob(QueType::Prepare, spJob->id());  // remove this padjob
        mspExeCtx->delJob(QueType::Abandon, spJob->id());  // remove this padjob
        notifyAbnormalFrmID(spJob->id());
        mspJobAst->padJobDestroy(spJob);
      }
    }
  }
  mpCamOpFactory->destroy(pCamOp);
  CAM_TRACE_F_END();
  return ret_id;
}

/******************************************************************************
 *
 ******************************************************************************/
bool CamProcess::popQueJob(QueType type, SpJob& rSpJob, jobid_t id) {
  if (mspExeCtx) {
    SpJob spJob = nullptr;
    mspExeCtx->getJob(type, id, spJob);
    if (spJob) {
      rSpJob = spJob;
      return mspExeCtx->delJob(type, spJob->id());
    }
  }
  return false;
}

/******************************************************************************
 *
 ******************************************************************************/
bool CamProcess::delQueJob(QueType type, jobid_t id) {
  if (mspExeCtx && id != JOB_ID_UNDEF) {
    return mspExeCtx->delJob(type, id);
  }
  return false;
}

/******************************************************************************
 *
 ******************************************************************************/
void CamProcess::clearQueJobWithDropBack(QueType type, bool abandon) {
  U_if(!mspExeCtx) return;
  U_if(!mspJobAst) return;
  std::shared_ptr<ICamCtrlNotify> spCamNotify = mspExeCtx->mwpCamNotify.lock();
  while (!(mspExeCtx->useQue(type).empty())) {
    SpJob spJob = nullptr;
    if (popQueJob(type, spJob) && spJob) {
      LL1("QueType[%d] drain +++" JID_STR, type,
          JID_NUM((spJob) ? (spJob->id()) : (REQ_ID_UNDEF)));
      notifyAbnormalFrmID(spJob->id());
      if (spJob->mspCtrlJob) {
        if (mspExeCtx->mspCamAgent) {
          camcoordinator::SyncResultInputParams input;
          input.CamId = mspExeCtx->mSensorID;
          input.frameNum = spJob->mspCtrlJob->mQid;    // Qid is f-num from user
          input.requestNum = spJob->mspCtrlJob->mQid;  // no r-num, use f-num
          input.HalControl = &(spJob->mspCtrlJob->mMetaSet[0]->halMeta);
          mspExeCtx->mspCamAgent->notifyDrop(input);
        }
        if (abandon && [&spJob]() {
          JobScopeLock sl(spJob);
          return (spJob->getTuningReady() || spJob->getSettingReady());
        }()) {
          MY_LOGW("Need getResult");
          mspExeCtx->addJob(type, spJob);
          CamOperation* pCamOp = mpCamOpFactory->create();
          auto jobId = spJob->id();
          L_if(pCamOp) {
            LL3("remount " JID_STR, JID_NUM(jobId));
            pCamOp->remount(JobOperation::Cfg(type, jobId));
            SpJob& spJob = pCamOp->mJobOp.job();
            if (spJob) {
              pCamOp->onHandlePostResult();
            }
          }
          mpCamOpFactory->destroy(pCamOp);
          mspExeCtx->delJob(type, jobId);
        }
        JobScopeLock sl(spJob);
        std::shared_ptr<ICamCtrlJobber> spJobber =
            ICamCtrlJobber::createJobber();
        auto qid = spJob->mspCtrlJob->mQid;
        mspJobAst->reqJobReleasing(spJob, spJobber);
        if (spCamNotify && spJobber && spJobber->id() != REQ_ID_UNDEF) {
          spCamNotify->dropSubmission(spJobber);
          if (type == QueType::Process || type == QueType::Abandon) {
            CAM_TRACE_F_ASYNC_END(LOG_LV1, "Cam:%d@P1-ENQ-DEQ|%d|FrameNo:%d",
            mspExeCtx->mSensorID, qid, qid);
          }
        }
      } else {
        JobScopeLock sl(spJob);
        mspJobAst->padJobDestroy(spJob);
      }
    }
    LL1("QueType[%d] drain ---" JID_STR, type,
        JID_NUM((spJob) ? (spJob->id()) : (REQ_ID_UNDEF)));
  }
}

/******************************************************************************
 *
 ******************************************************************************/
void CamProcess::notifyAgentDrop(void) {
  U_if(!mspExeCtx) return;
  U_if(!mspExeCtx->mspCamAgent) return;
  auto dropAllQue = [this](QueType type) -> void {
    for (int i = 0; i < mspExeCtx->useQue(type).size(); i++) {
      LL1("QueType[%d] drain agent +++", type);
      SpJob spJob = nullptr;
      mspExeCtx->useQue(type).at(i, spJob);
      if (spJob && spJob->mspCtrlJob) {
        JobScopeLock sl(spJob);
        if (!mspExeCtx->useQue(type).check(spJob->id())) {
          LL0("Job-" JID_STR " in QueType[%d] is not exist",
              JID_NUM(spJob->id()), type);
          continue;
        } else {
          camcoordinator::SyncResultInputParams input;
          input.CamId = mspExeCtx->mSensorID;
          input.frameNum = spJob->mspCtrlJob->mQid;    // Qid is f-num from user
          input.requestNum = spJob->mspCtrlJob->mQid;  // no r-num, use f-num
          input.HalControl = &(spJob->mspCtrlJob->mMetaSet[0]->halMeta);
          mspExeCtx->mspCamAgent->notifyDrop(input);
        }
      }
      LL1("QueType[%d] drain agent ---" JID_STR, type,
          JID_NUM((spJob) ? (spJob->id()) : (REQ_ID_UNDEF)));
    }
  };
  dropAllQue(QueType::Prepare);
  dropAllQue(QueType::Abandon);
}

/******************************************************************************
 *
 ******************************************************************************/
int32_t CamProcess::getManualPrefix(void) {
  return REQ_ID_UNDEF;
}

/******************************************************************************
 *
 ******************************************************************************/
void CamProcess::notifyAbnormalFrmID(jobid_t const jobId
                                  __attribute__((unused))) {
  //
}

/******************************************************************************
 *
 ******************************************************************************/
jobid_t CamProcess::getLatestSettingID(void) {
  return JOB_ID_UNDEF;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
// CamProcess_Simple
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

/******************************************************************************
 *
 ******************************************************************************/
CamProcess_Simple::CamProcess_Simple(
    LogInfo const& rLog,
    int32_t const& rSensorID,
    CAM_CTRL_MODE const& rMode,
    CAM_CTRL_TYPE const& rType,
    uint32_t const& rExSet,
    std::shared_ptr<ICamCoordinatorAgent> const& rspCamAgent)
    : CamProcess(rLog, rSensorID, rMode, rType, rExSet, rspCamAgent) {
  // SHOW_LOG_INFO;
  FL_I;
  if (mspExeCtx) {
    mpOpFactory = new CamOpImpFactory<CamOperation_Simple>(
        CamOperation_Simple(mspExeCtx));
    L_if(mpOpFactory)
      CamProcess::setCamOpFactory(static_cast<CamOpFactory*>(mpOpFactory));
    FL_O;
  }
}

/******************************************************************************
 *
 ******************************************************************************/
CamProcess_Simple::~CamProcess_Simple(void) {
  FL_I;
  CamProcess::resetCamOpFactory();
  if (mpOpFactory)
    delete mpOpFactory;
  FL_O;
}

/******************************************************************************
 *
 ******************************************************************************/
int32_t CamProcess_Simple::init(CamCtrlInit const& rInit) {
  int32_t res = 0;
  CAM_TRACE_F_BEGIN(LOG_LV1, "CamProcess_Simple::init", mSensorID);
  L_if(mpOpFactory) {
    mEvtLoop.clear();
    mEvtExeSof.config(mpOpFactory);
    mEvtLoop.set(static_cast<EvtResponse*>(&mEvtExeSof));
  }
  L_if(mspLauncher) mspLauncher->reset();
  res = CamProcess::init(rInit);  // include Launcher setup for parallel thread
  U_if(res != 0) return res;
  CAM_TRACE_F_END();
  return res;
}

/******************************************************************************
 *
 ******************************************************************************/
void CamProcess_Simple::uninit(void) {
  CAM_TRACE_F_BEGIN(LOG_LV1, "CamProcess_Simple::uninit", mSensorID);
  mEvtLoop.clear();
  CamProcess::uninit();
  CAM_TRACE_F_END();
}

/******************************************************************************
 *
 ******************************************************************************/
int32_t CamProcess_Simple::config(CamCtrlCfg const& rCfg) {
  int32_t res = 0;
  CAM_TRACE_F_BEGIN(LOG_LV1, "CamProcess_Simple::config", mSensorID);
  res = CamProcess::config(rCfg);
  mEvtExeSof.setLog(mLog);
  CAM_TRACE_F_END();
  return res;
}

/******************************************************************************
 *
 ******************************************************************************/
void CamProcess_Simple::clearQueJobWithDropBack(QueType type, bool abandon) {
  U_if(!mspExeCtx) return;
  U_if(!mspJobAst) return;
  std::shared_ptr<ICamCtrlNotify> spCamNotify = mspExeCtx->mwpCamNotify.lock();
  while (!(mspExeCtx->useQue(type).empty())) {
    LL1("QueType[%d] drain +++", type);
    SpJob spJob = nullptr;
    if (popQueJob(type, spJob) && spJob) {
      if (spJob->mspCtrlJob) {
        JobScopeLock sl(spJob);
        std::shared_ptr<ICamCtrlJobber> spJobber =
            ICamCtrlJobber::createJobber();
        mspJobAst->reqJobReleasing(spJob, spJobber);
        if (spCamNotify && spJobber && spJobber->id() != REQ_ID_UNDEF)
          spCamNotify->dropSubmission(spJobber);
      } else {
        JobScopeLock sl(spJob);
        mspJobAst->padJobDestroy(spJob);
      }
    }
    LL1("QueType[%d] drain ---" JID_STR, type,
        JID_NUM((spJob) ? (spJob->id()) : (REQ_ID_UNDEF)));
  }
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
// CamProcess_Trivial
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

/******************************************************************************
 *
 ******************************************************************************/
CamProcess_Trivial::CamProcess_Trivial(
    LogInfo const& rLog,
    int32_t const& rSensorID,
    CAM_CTRL_MODE const& rMode,
    CAM_CTRL_TYPE const& rType,
    uint32_t const& rExSet,
    std::shared_ptr<ICamCoordinatorAgent> const& rspCamAgent)
    : CamProcess(rLog, rSensorID, rMode, rType, rExSet, rspCamAgent),
      CamProcess_Simple(rLog, rSensorID, rMode, rType, rExSet, rspCamAgent) {
  // SHOW_LOG_INFO;
  FL_I;
  if (mspExeCtx) {
    std::shared_ptr<HandleAaa_HAL_T> spAaa =
        std::make_shared<HandleAaa_HAL_T>("HAL_AAA", mLog, mSensorID);
    L_if(spAaa) mspHandleAaa = std::static_pointer_cast<HandleAaa_T>(spAaa);
    L_if(mspHandleAaa) mspHandleAaa->log();
    //
    mpOpFactory = new CamOpImpFactory<CamOperation_Trivial>(
        CamOperation_Trivial(mspExeCtx, mspHandleAaa));
    L_if(mpOpFactory)
      CamProcess::setCamOpFactory(static_cast<CamOpFactory*>(mpOpFactory));
    FL_O;
  }
}

/******************************************************************************
 *
 ******************************************************************************/
CamProcess_Trivial::~CamProcess_Trivial(void) {
  FL_I;
  L_if(mspHandleAaa) mspHandleAaa.reset();
  CamProcess::resetCamOpFactory();
  if (mpOpFactory)
    delete mpOpFactory;
  FL_O;
}

/******************************************************************************
 *
 ******************************************************************************/
int32_t CamProcess_Trivial::init(CamCtrlInit const& rInit) {
  int32_t res = LAUNCH_RESULT_OK;
  CAM_TRACE_F_BEGIN(LOG_LV1, "CamProcess_Trivial::init", mSensorID);
  L_if(mspHandleAaa) {  // mspExeCtx->mCamInit not ready
    mspHandleAaa->init();
    HandleAaaCfg cfg;
    cfg.pListener = nullptr;
    cfg.subsample_count = rInit.mBatchNum;
    cfg.request_count = 1;
    cfg.sensor_mode = rInit.mSensorMode;
    cfg.sensor_w = rInit.mSensorSize.w;
    cfg.sensor_h = rInit.mSensorSize.h;
    cfg.bit_mode = 0;  // [TODO] check bit_mode usage from AAA
    cfg.appMeta = rInit.mCfgAppMeta;
    cfg.halMeta = rInit.mCfgHalMeta;
    LL0("[Cfg::Meta] APP:%d HAL:%d", cfg.appMeta.count(), cfg.halMeta.count());
    mspHandleAaa->prepare(cfg);
  }
  //
  L_if(mpOpFactory) {
    mEvtLoop.clear();
    mEvtExeSof.config(mpOpFactory);
    mEvtLoop.set(static_cast<EvtResponse*>(&mEvtExeSof));
  }
  //
  L_if(mspLauncher && mspHandleAaa) {
    std::shared_ptr<HandleIsp_T> spHandleIsp;
    std::shared_ptr<HandleAiseg_T> spHandleAiseg;
    spHandleIsp.reset();
    spHandleAiseg.reset();
    mspLauncher->reset();
    mspLauncher->setup(spHandleIsp, mspHandleAaa, spHandleAiseg);
  }
  res = CamProcess::init(rInit);  // include Launcher setup for parallel thread
  U_if(res != 0) return res;
  CAM_TRACE_F_END();
  return res;
}

/******************************************************************************
 *
 ******************************************************************************/
void CamProcess_Trivial::uninit(void) {
  CAM_TRACE_F_BEGIN(LOG_LV1, "CamProcess_Trivial::uninit", mSensorID);
  L_if(mspHandleAaa) mspHandleAaa->uninit();
  mEvtLoop.clear();
  CamProcess::uninit();
  CAM_TRACE_F_END();
}

/******************************************************************************
 *
 ******************************************************************************/
int32_t CamProcess_Trivial::config(CamCtrlCfg const& rCfg) {
  int32_t res = 0;
  CAM_TRACE_F_BEGIN(LOG_LV1, "CamProcess_Trivial::config", mSensorID);
  res = CamProcess::config(rCfg);
  mEvtExeSof.setLog(mLog);
  CAM_TRACE_F_END();
  return res;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
// CamProcess_Offline
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

/******************************************************************************
 *
 ******************************************************************************/
CamProcess_Offline::CamProcess_Offline(
    LogInfo const& rLog,
    std::vector<int32_t> const& sensorIdList,
    CAM_CTRL_MODE const& rMode,
    CAM_CTRL_TYPE const& rType,
    uint32_t const& rExSet,
    std::shared_ptr<ICamCoordinatorAgent> const&
        rspCamAgent)  // ID_IMAGE_ON_DEMAND
    : CamProcess(rLog,
                 camsys::pipemgr::isp7::NO_SENSOR,
                 rMode,
                 rType,
                 rExSet,
                 rspCamAgent) {
  // SHOW_LOG_INFO;
  FL_I;
  if (mspExeCtx) {
    mspHandleIsp =
        std::make_shared<HandleIspOffline>("HAL_ISP", mLog, sensorIdList);
    L_if(mspHandleIsp) mspHandleIsp->log();
    //
    mpOpFactory = new CamOpImpFactory<CamOperation_Offline>(
        CamOperation_Offline(mspExeCtx, mspHandleIsp));
    L_if(mpOpFactory)
      CamProcess::setCamOpFactory(static_cast<CamOpFactory*>(mpOpFactory));
    FL_O;
  }
}

/******************************************************************************
 *
 ******************************************************************************/
CamProcess_Offline::~CamProcess_Offline(void) {
  FL_I;
  L_if(mspHandleIsp) mspHandleIsp.reset();
  CamProcess::resetCamOpFactory();
  if (mpOpFactory)
    delete mpOpFactory;
  FL_O;
}

/******************************************************************************
 *
 ******************************************************************************/
int32_t CamProcess_Offline::init(CamCtrlInit const& rInit) {
  int32_t res = LAUNCH_RESULT_OK;
  CAM_TRACE_F_BEGIN(LOG_LV1, "CamProcess_Offline::init", mSensorID);
  L_if(mspHandleIsp) mspHandleIsp->init();
  //
  L_if(mspLauncher && mspHandleIsp) {
    mspLauncher->reset();
    mspLauncher->setup(mspHandleIsp, nullptr, nullptr);
  }
  res = CamProcess::init(rInit);  // include Launcher setup for parallel thread
  U_if(res != 0) return res;
  CAM_TRACE_F_END();
  return res;
}

/******************************************************************************
 *
 ******************************************************************************/
void CamProcess_Offline::uninit(void) {
  CAM_TRACE_F_BEGIN(LOG_LV1, "CamProcess_Offline::uninit", mSensorID);
  L_if(mspHandleIsp) mspHandleIsp->uninit();
  mEvtLoop.clear();
  CamProcess::uninit();
  CAM_TRACE_F_END();
}

/******************************************************************************
 *
 ******************************************************************************/
int32_t CamProcess_Offline::config(CamCtrlCfg const& rCfg) {
  int32_t res = 0;
  CAM_TRACE_F_BEGIN(LOG_LV1, "CamProcess_Offline::config", mSensorID);
  res = CamProcess::config(rCfg);
  CAM_TRACE_F_END();
  return res;
}

/******************************************************************************
 *
 ******************************************************************************/
void CamProcess_Offline::tryEnQ(std::shared_ptr<ICamCtrlJobber>& spJobber) {
  LL2("Active(%d) ccJobID(%d)", isActive(), (spJobber) ? spJobber->id() : (-1));
  CamProcess::preEnQ(spJobber);
  return;
}

/******************************************************************************
 *
 ******************************************************************************/
void CamProcess_Offline::clearQueJobWithDropBack(QueType type,
    bool abandon __attribute__((unused))) {
  U_if(!mspExeCtx) return;
  U_if(!mspJobAst) return;
  while (!(mspExeCtx->useQue(type).empty())) {
    LL1("QueType[%d] drain +++", type);
    SpJob spJob = nullptr;
    if (popQueJob(type, spJob) && spJob) {
      if (spJob->mspCtrlJob) {
        JobScopeLock sl(spJob);
        std::shared_ptr<ICamCtrlJobber> spJobber =
            ICamCtrlJobber::createJobber();
        mspJobAst->reqJobReleasing(spJob, spJobber);
        if (spJobber && spJobber->id() != REQ_ID_UNDEF)
          mspExeCtx->mpP1OfflineNotify->dropSubmission(spJobber);
      } else {
        JobScopeLock sl(spJob);
        mspJobAst->padJobDestroy(spJob);
      }
    }
    LL1("QueType[%d] drain ---" JID_STR, type,
        JID_NUM((spJob) ? (spJob->id()) : (REQ_ID_UNDEF)));
  }
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
// CamProcess_Normal
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

/******************************************************************************
 *
 ******************************************************************************/
CamProcess_Normal::CamProcess_Normal(
    LogInfo const& rLog,
    int32_t const& rSensorID,
    CAM_CTRL_MODE const& rMode,
    CAM_CTRL_TYPE const& rType,
    uint32_t const& rExSet,
    std::shared_ptr<ICamCoordinatorAgent> const&
        rspCamAgent,
    bool isYuvSensor,
    bool isExternalIsp,
    bool bDisableInflightPad)  // ID_CONTINUOUS_STT
    : CamProcess(rLog, rSensorID, rMode, rType, rExSet, rspCamAgent,
        isYuvSensor, isExternalIsp, bDisableInflightPad) {
  // SHOW_LOG_INFO;
  FL_I;
  LL1("This:%p mspExeCtx:%p", this, mspExeCtx.get());
  if (mspExeCtx) {
    std::shared_ptr<HandleIsp_HAL_T> spIsp =
        std::make_shared<HandleIsp_HAL_T>("HAL_ISP", mLog, mSensorID);
    L_if(spIsp) mspHandleIsp = std::static_pointer_cast<HandleIsp_T>(spIsp);
    L_if(mspHandleIsp) mspHandleIsp->log();
    //
    std::shared_ptr<HandleAaa_HAL_T> spAaa =
        std::make_shared<HandleAaa_HAL_T>("HAL_AAA", mLog, mSensorID);
    L_if(spAaa) mspHandleAaa = std::static_pointer_cast<HandleAaa_T>(spAaa);
    L_if(mspHandleAaa) mspHandleAaa->log();
    //
    if (mspExeCtx->mbEnableAiseg) {
      std::shared_ptr<HandleAiseg_HAL_T> spAiseg =
        std::make_shared<HandleAiseg_HAL_T>("HAL_Aiseg", mLog, mSensorID);
      L_if(spAiseg)
        mspHandleAiseg = std::static_pointer_cast<HandleAiseg_T>(spAiseg);
      L_if(mspHandleAiseg) mspHandleAiseg->log();
    }
    //
    mpOpFactory = new CamOpImpFactory<CamOperation_Normal>(
        CamOperation_Normal(
          mspExeCtx, mspHandleIsp, mspHandleAaa, mspHandleAiseg));

    L_if(mpOpFactory) {
    CamProcess::setCamOpFactory(static_cast<CamOpFactory*>(mpOpFactory));
    }
  }
  L_if(mspReqRegCfg && mspHandleAaa) {
    mAaaCondition.config(mspHandleAaa, this);
    mspReqRegCfg->mpCond = static_cast<IRequestCondition*>(&mAaaCondition);
  }
  FL_O;
}

/******************************************************************************
 *
 ******************************************************************************/
CamProcess_Normal::~CamProcess_Normal(void) {
  FL_I;
  L_if(mspHandleAaa) mspHandleAaa.reset();
  L_if(mspHandleIsp) mspHandleIsp.reset();
  CamProcess::resetCamOpFactory();
  if (mpOpFactory)
    delete mpOpFactory;
  FL_O;
}

/******************************************************************************
 *
 ******************************************************************************/
int32_t CamProcess_Normal::init(CamCtrlInit const& rInit) {
  int32_t res = LAUNCH_RESULT_OK;
  CAM_TRACE_F_BEGIN(LOG_LV1, "CamProcess_Normal::init", mSensorID);
  L_if(mspHandleIsp) mspHandleIsp->init();
  L_if(mspHandleAaa) {  // mspExeCtx->mCamInit not ready
    mspHandleAaa->init();
    HandleAaaCfg cfg;
    cfg.pListener = (static_cast<IHandleAaaListener*>(this));
    cfg.subsample_count = rInit.mBatchNum;
    cfg.request_count = 1;
    cfg.sensor_mode = rInit.mSensorMode;
    cfg.sensor_w = rInit.mSensorSize.w;
    cfg.sensor_h = rInit.mSensorSize.h;
    cfg.bit_mode = 0;  // [TODO] check bit_mode usage from AAA
    cfg.appMeta = rInit.mCfgAppMeta;
    cfg.halMeta = rInit.mCfgHalMeta;
    LL0("[Cfg::Meta] APP:%d HAL:%d", cfg.appMeta.count(), cfg.halMeta.count());
    mspHandleAaa->prepare(cfg);
  }
  L_if(mspHandleAiseg) {
    HandleAisegCfg cfg;
    cfg.pListener = (static_cast<IHandleAisegListener*>(this));
    cfg.aisegConfigSetting = rInit.mAisegConfigSetting;
    mspHandleAiseg->prepare(cfg);
  }
  //
  L_if(mpOpFactory) {
    mEvtLoop.clear();
    mEvtExeSof.config(mpOpFactory);
    mEvtExeReady.config(mpOpFactory);
    mEvtExeReadyPassive.config(mpOpFactory);
#if 0
    LL1("mEvtExeSof:%p static-cast:%p reinterpret-cast:%p", &mEvtExeSof,
        static_cast<EvtResponse*>(&mEvtExeSof),
        reinterpret_cast<EvtResponse*>(&mEvtExeSof));
    LL1("mEvtExeReady:%p static-cast:%p reinterpret-cast:%p", &mEvtExeReady,
        static_cast<EvtResponse*>(&mEvtExeReady),
        reinterpret_cast<EvtResponse*>(&mEvtExeReady));
#endif
    EvtResponse* pReady =
        (mEvtLoop.isPassive())
            ? (static_cast<EvtResponse*>(&mEvtExeReadyPassive))
            : (static_cast<EvtResponse*>(&mEvtExeReady));
    mEvtLoop.set(static_cast<EvtResponse*>(&mEvtExeSof)).set(pReady);
  }
  //
  L_if(mspLauncher && mspHandleIsp && mspHandleAaa) {
    mspLauncher->reset();
    mspLauncher->setup(mspHandleIsp, mspHandleAaa, mspHandleAiseg);
    mspLauncher->setupPromise();
  }
  res = CamProcess::init(rInit);  // include Launcher setup for parallel thread
  U_if(res != 0) return res;
  CAM_TRACE_F_END();
  return res;
}

/******************************************************************************
 *
 ******************************************************************************/
void CamProcess_Normal::uninit(void) {
  CAM_TRACE_F_BEGIN(LOG_LV1, "CamProcess_Normal::uninit", mSensorID);
  L_if(mspHandleAaa) mspHandleAaa->uninit();
  L_if(mspHandleIsp) mspHandleIsp->uninit();
  mEvtLoop.clear();
  CamProcess::uninit();
  CAM_TRACE_F_END();
}

/******************************************************************************
 *
 ******************************************************************************/
int32_t CamProcess_Normal::config(CamCtrlCfg const& rCfg) {
  int32_t res = LAUNCH_RESULT_OK;
  CAM_TRACE_F_BEGIN(LOG_LV1, "CamProcess_Normal::config", mSensorID);
  //
  res = CamProcess::config(rCfg);
  U_if(res != 0) return res;
  //
  mEvtExeSof.setLog(mLog);
  mEvtExeReady.setLog(mLog);
  mEvtExeSttRtn.setLog(mLog);
  mEvtExeReadyPassive.setLog(mLog);
  U_if(!mspExeCtx) return LAUNCH_RESULT_INVALID_OPERATION;
  CAM_TRACE_F_END();
  return res;
}

/******************************************************************************
 *
 ******************************************************************************/
void CamProcess_Normal::prestart(CamCtrlPreStart const& rPreStart) {
  CamProcess::prestart(rPreStart);
  // raw switch resume 3A & Aiseg
  if (rPreStart.mbIsRawSwitch || rPreStart.mbIsLagging) {
    L_if(mspHandleAaa) mspHandleAaa->restreaming();
    L_if(mspHandleAiseg) mspHandleAiseg->resume();
  }
  return;
}

/******************************************************************************
 *
 ******************************************************************************/
int32_t CamProcess_Normal::start(LaunchType const type,
                                 CamCtrlStart const& rStart) {
  int32_t res = LAUNCH_RESULT_OK;
  U_if(!mspExeCtx) {
    MY_LOGF("[Assert] mspExeCtx NULL");
    return LAUNCH_RESULT_INVALID_OPERATION;
  }
  LaunchState state = getLaunchState();
  LL1("LaunchType(%d) LaunchState[%d]", type, state);
  if (isActive()) {
    LL0("no-need to start(%d) LaunchState[%d]", type, getLaunchState());
    return res;
  }
  CAM_TRACE_F_BEGIN(LOG_LV1, "CamProcess_Normal::start", mSensorID);
  //
  bool restreaming_pad = false;
  if (type == LaunchType::streaming && state == LaunchState::streaming_off &&
      !rStart.mbP1Only) {
    restreaming_pad = true;       // always pad one as restreaming
    L_if(mspHandleAaa) {
      mspHandleAaa->restreaming();  // Launcher setup without ISP/AAA execution
    }
    L_if(mspHandleAiseg) {
      mspHandleAiseg->resume();
    }
    L_if(mspLauncher) {
      mspLauncher->reset();
    }
  }
  res = CamProcess::start(type, rStart);  // include Launcher::finish()
  U_if(res != LAUNCH_RESULT_OK) return res;
  // get CAC-Info after start/restreaming
  L_if(mspHandleAaa && mspExeCtx->mopSensorMode.has_value()) {
    auto CamsysInfo = mspExeCtx->vCamsysInfoMap.find(*mspExeCtx->mopSensorMode);
    if (CamsysInfo != mspExeCtx->vCamsysInfoMap.end()) {
      mspHandleAaa->setCamsysInfo(CamsysInfo->second);
    }
  }
  //
  bool do_pad =
      (rStart.mIsNeedPad &&
       ((restreaming_pad) || (CamProcess::getQueuedCnt() == 0 &&
                      mspExeCtx->mCamCfg.mbInitRequest == false)));
  int32_t enable_init_pad = 0;
  if (do_pad) {
    enable_init_pad = doInitPad(restreaming_pad);
  }
  LL0("pad=%d reStream(%d) QueCnt(%" PRId64 ") InitReq(%d)", enable_init_pad,
    restreaming_pad, CamProcess::getQueuedCnt(),
    mspExeCtx->mCamCfg.mbInitRequest);

  CAM_TRACE_F_END();
  return res;
}

/******************************************************************************
 *
 ******************************************************************************/
int32_t CamProcess_Normal::doInitPad(bool restreaming_pad) {
  int32_t enable_init_pad =
      restreaming_pad == true
          ? NSCam::Utils::Properties::property_get_int32(
                CC_CMD_STR_ENABLE_RESUME_PAD, CC_CMD_VAL_ENABLE_RESUME_PAD)
          : NSCam::Utils::Properties::property_get_int32(
                CC_CMD_STR_ENABLE_INITIAL_PAD, CC_CMD_VAL_ENABLE_INITIAL_PAD);

  if (enable_init_pad > 0) {
    int32_t init_pad_cnt = enable_init_pad;
    PadParam camCtrlPadParam;
    mspHandleAaa->presetActive();
    camCtrlPadParam.mbRestreaming = restreaming_pad;
    camCtrlPadParam.mbForInitial = true;
    while (--init_pad_cnt >= 0)
      insertPadJob(camCtrlPadParam);
  }
  return enable_init_pad;
}

/******************************************************************************
 *
 ******************************************************************************/
void CamProcess_Normal::resumePeripheral(void) {
  mspHandleAaa->notifyPeripheralResume();
}

/******************************************************************************
 *
  ******************************************************************************/
void CamProcess_Normal::waitPeripheralDone(void) {
  mspHandleAaa->waitPeripheralResumeDone();
}
/******************************************************************************
 *
 ******************************************************************************/
void CamProcess_Normal::stop(LaunchType const type, CamCtrlStop const& rStop) {
  LaunchState state = getLaunchState();
  LL1("LaunchType(%d) LaunchState[%d]", type, state);
  if (state == LaunchState::idle) {
    LL0("no-need to stop(%d) LaunchState[%d]", type, state);
    return;
  }
  CAM_TRACE_F_BEGIN(LOG_LV1, "CamProcess_Normal::stop", mSensorID);
  if (type == LaunchType::streaming && rStop.mbIsLowtoHigh) {
    L_if(mspHandleAaa) {
      mspHandleAaa->preStandby(rStop.mFrameNo);
    }
  }
  CamProcess::stop(type, rStop);
  if (rStop.mbP1Only) {
    LL0("only need to stop p1");
    return;
  }
  if (type == LaunchType::streaming) {
    // current state might be updated by CamProcess::stop()
    if (getLaunchState() == LaunchState::streaming_off) {
      mspHandleAaa->standby(rStop.mFrameNo);
      L_if(mspHandleAiseg) {
        mspHandleAiseg->suspend();
      }
    } else {
      LL0("no-need to stopStream(%d) LaunchState[%d]", type, getLaunchState());
      return;
    }
  } else {
    mspHandleAaa->stop();
    L_if(mspHandleAiseg) {
      aiseg_stop_info_t aiseg_stop_info = {};
      mspHandleAiseg->stop(aiseg_stop_info);
    }
  }
  CamProcess::releaseStorageBuffer(type);
  for (uint32_t t = CAM_BUF_1ST; t < CAM_BUF_NUM; t++) {
    if (!(mspExeCtx->mvStoreBuf[t]))
      continue;
    std::shared_ptr<SubBufExport> spExp = mspExeCtx->mvStoreBuf[t]->mspExport;
    if (!spExp)
      continue;
    spExp->clearAll();
  }
  CAM_TRACE_F_END();
}

/******************************************************************************
 *
 ******************************************************************************/
bool CamProcess_Normal::preEnQ(std::shared_ptr<ICamCtrlJobber>& spJobber) {
  U_if(!mspExeCtx || !mspExeCtx->mspReqReg || !mspJobAst || !mspHandleAaa)
    return false;
  mspHandleAaa->presetActive();
  bool ret = true;
  ret = CamProcess::preEnQ(spJobber);
  if (!ret) return ret;
  // Enque dummy frame after restreaming frame
  if (mspExeCtx->mIsRestreamingPad) {
    doInitPad(true);
    // dummy for 1st SOF
    int32_t manualPrefix = getManualPrefix();
    jobid_t padJobId = mspJobAst->genPadJobId(manualPrefix);
    mspExeCtx->mvReservedPad.emplace_back(padJobId);
    mspExeCtx->mspReqReg->enrollRequest(padJobId);
    // set restreaming enq done
    mspExeCtx->mIsRestreamingPad = false;
    mspExeCtx->mRestreamingPadIsEnq.store(true, std::memory_order_release);
  }
  return ret;
}

/******************************************************************************
 *
 ******************************************************************************/
void CamProcess_Normal::tryEnQ(std::shared_ptr<ICamCtrlJobber>& spJobber) {
  CamProcess::tryEnQ(spJobber);
}

/******************************************************************************
 *
 ******************************************************************************/
void CamProcess_Normal::notifySettingReadyEvent(jobid_t const requestId) {
  LL3("requestId" JID_STR, JID_NUM(requestId));
  triggerAaaSettingReady(requestId);
}

/******************************************************************************
 *
 ******************************************************************************/
void CamProcess_Normal::notifySttBufDoneEvent(
    const std::map<uint64_t, uint32_t>& request_id_map) {
  U_if(!mspExeCtx || !mpOpFactory) return;

  auto retrieverPushBack = [&](uint64_t sttNum, uint32_t t) -> void {
    if (!(mspExeCtx->mvStoreBuf[t]))
      return;
    std::shared_ptr<SubBufExport> spExp = mspExeCtx->mvStoreBuf[t]->mspExport;
    if (!spExp)
      return;
    spExp->retrieverPushBack(sttNum);
  };

  for (auto const & [ sttNum, sttTypeId ] : request_id_map) {
    LL2("Got STT done : " JID_STR "%d", JID_NUM(sttNum), sttTypeId);
    if (sttTypeId & mtk::hal3a::Mtk3ASttTypeId::kAAO)
      retrieverPushBack(sttNum, CAM_BUF_META0);
    if (sttTypeId & mtk::hal3a::Mtk3ASttTypeId::kAFO)
      retrieverPushBack(sttNum, CAM_BUF_META1);
    if (sttTypeId & mtk::hal3a::Mtk3ASttTypeId::kAi3aO)
      retrieverPushBack(sttNum, CAM_BUF_AIAWB);
    if (sttTypeId & mtk::hal3a::Mtk3ASttTypeId::kCamsv)
      retrieverPushBack(sttNum, CAM_BUF_METASV0);
    if (sttTypeId & mtk::hal3a::Mtk3ASttTypeId::kMraw)
      retrieverPushBack(sttNum, CAM_BUF_MRAW_META0);
    if (sttTypeId & mtk::hal3a::Mtk3ASttTypeId::kCustomAAO)
      retrieverPushBack(sttNum, CAM_BUF_EXT_META0);
  }
  //
  CamOperation_Normal camOp(mpOpFactory->get());
  camOp.onSttReturn();  // recycle STT directly
                        // or call signalAaaSttRtn to CamResponse_Normal_SttRtn
}

/******************************************************************************
 *
 ******************************************************************************/
void CamProcess_Normal::notifyai3aoBufDoneEvent(
    int64_t request_id) {
  U_if(!mspExeCtx || !mpOpFactory) return;

  auto retrieverPushBack = [&](uint64_t sttNum, uint32_t t) -> void {
    if (!(mspExeCtx->mvStoreBuf[t]))
      return;
    std::shared_ptr<SubBufExport> spExp = mspExeCtx->mvStoreBuf[t]->mspExport;
    if (!spExp)
      return;
    LL2("Got Ai3ao done : " JID_STR, JID_NUM(sttNum));
    spExp->retrieverPushBack(sttNum);
    spExp->removeWithRetriever();
  };

  retrieverPushBack(request_id, CAM_BUF_AIAWB);
}

/******************************************************************************
 *
 ******************************************************************************/
void CamProcess_Normal::reConfig3A(CamCtrlPreStart const& rPreStart) {
  L_if(mspHandleAaa && mspExeCtx) {
    mspHandleAaa->reConfig(rPreStart);
  }
}

/******************************************************************************
 *
 ******************************************************************************/
void CamProcess_Normal::reConfigISP(CamCtrlPreStart const& rPreStart) {
  L_if(mspHandleIsp && mspExeCtx) {
      HandleIspReCfg re_cfg;
      re_cfg.seamless_sensor_mode = rPreStart.mSensorMode;
      re_cfg.target_sensor_w = rPreStart.mSensorSize.w;
      re_cfg.target_sensor_h = rPreStart.mSensorSize.h;
      re_cfg.appMeta = rPreStart.mAppMeta;
      re_cfg.halMeta = rPreStart.mHalMeta;
      mspHandleIsp->reConfig(re_cfg);
  }
}

/******************************************************************************
 *
 ******************************************************************************/
void CamProcess_Normal::reConfigAiseg(CamCtrlPreStart const& rPreStart) {
  L_if(mspHandleAiseg && mspExeCtx) {
      HandleAisegReCfg re_cfg;
      re_cfg.target_sensor_w = rPreStart.mSensorSize.w;
      re_cfg.target_sensor_h = rPreStart.mSensorSize.h;
      re_cfg.appMeta = rPreStart.mAppMeta;
      re_cfg.halMeta = rPreStart.mHalMeta;
      mspHandleAiseg->reConfig(re_cfg);
  }
}

/******************************************************************************
 *
 ******************************************************************************/
void CamProcess_Normal::
notifyEarlyResultEvent(uint64_t requestId, IMetadata& meta) {
  U_if(!mspExeCtx) return;

  std::shared_ptr<ICamCtrlJobber> spJobber =
            ICamCtrlJobber::createJobber();
  int32_t frameNo = static_cast<uint32_t>(requestId);
  {
    auto spJob = std::make_shared<CamCtrlJob>(frameNo);
    spJobber->assign(spJob);
  }
  std::shared_ptr<ICamCtrlNotify> spCamNotify =
        mspExeCtx->mwpCamNotify.lock();
  auto job = spJobber->acquireJobLock(std::string("CamProcess"));
  if (spCamNotify && job) {
    job->mQid = frameNo;
    mtk_hal3a_metaset metaSet;
    auto& item = job->mMetaSet.emplace_back(&metaSet);
    item->appMeta = meta;
    job->mReplyMode = CAM_CTRL_REPLY_MODE::CAM_CTRL_PARTIAL_REPLY;
    spCamNotify->replySubmission(job);
  }
  if (!spJobber->releaseJobUnlock(job)) {
    MY_LOGW("releaseJobUnlock failed");
  }
}

/******************************************************************************
 *
 ******************************************************************************/
void CamProcess_Normal::set3ASyncSetting(CamCtrlPreStart const& rPreStart) {
  // only set 3ASync in prestart during request time
  if (mspExeCtx && mspExeCtx->mspNumMgr) {
    mtk_hal3a_metaset metaset = {};
    metaset.appMeta = rPreStart.mAppMeta;
    metaset.halMeta = rPreStart.mHalMeta;
    int32_t prefix = ((int32_t)(0x3ACA));
    auto FrameNo = mspExeCtx->mspNumMgr->genJobId(prefix, rPreStart.mFrameNo);
    L_if(mspHandleAaa) {
      mspHandleAaa->setInitInfo(FrameNo, metaset);
      mspHandleAaa->markInitInfoExpired();
    }
  }
}

/******************************************************************************
 *
 ******************************************************************************/
void CamProcess_Normal::notifyRequestDrain(uint64_t const& frameNo) {
  L_if(mspHandleAaa) {
    mspHandleAaa->preStandby(frameNo);
  }
}

/******************************************************************************
 *
 ******************************************************************************/
void CamProcess_Normal::suspend3A(uint64_t const& frameNo) {
  L_if(mspHandleAaa) {
    mspHandleAaa->standby(frameNo);
  }
}

/******************************************************************************
 *
 ******************************************************************************/
void CamProcess_Normal::suspendAiseg() {
  L_if(mspHandleAiseg) {
    mspHandleAiseg->suspend();
  }
}

/******************************************************************************
 *
 ******************************************************************************/
void CamProcess_Normal::setSensorInitialSetting(
    CamCtrlPreStart const& rPreStart) {
  L_if(mspHandleAaa && mspExeCtx && mspExeCtx->mspPipeDrv) {
    if (rPreStart.mFrameNo >= 0 || rPreStart.mbIsOfflineSync)
      mspHandleAaa->updateInitInfo(rPreStart);
    auto sensorCtrl = mspHandleAaa->getInitInfo();
    mspExeCtx->mSensorCtrl = sensorCtrl;
    mspExeCtx->prevTimeoutMs = std::max(static_cast<int>(sensorCtrl.exposure.
      table[AE_EXP_MODE_NE_T].exposure_ns / 1'000'000), 200);
    mspExeCtx->mspPipeDrv->setSensorControl(sensorCtrl);
    mspHandleAaa->markInitInfoExpired();
  }
}

/******************************************************************************
 *
 ******************************************************************************/
void CamProcess_Normal::prepareArrivalJob(
    std::shared_ptr<ICamCtrlJobber>& spJobber,
    SpJob& rSpJob) {
  CamProcess::prepareArrivalJob(spJobber, rSpJob);
  if (rSpJob)
    setCtrl(rSpJob->id());
}

/******************************************************************************
 *
 ******************************************************************************/
bool CamProcess_Normal::packageFinishJob(
    std::shared_ptr<ICamCtrlJobber>& spJobber) {
  return CamProcess::packageFinishJob(spJobber);
}

/******************************************************************************
 *
 ******************************************************************************/
jobid_t CamProcess_Normal::runEnQ(jobid_t const jobId,
                                  int32_t const sofIdx,
                                  bool const onReady,
                                  bool& rDone,
                                  bool& rDrop,
                                  SpJob* pSpJob) {
  return CamProcess::runEnQ(jobId, sofIdx, onReady, rDone, rDrop, pSpJob);
}

/******************************************************************************
 *
 ******************************************************************************/
bool CamProcess_Normal::goDeQ(const PipeJob_T& pipeJob,
                              std::shared_ptr<ICamCtrlJobber>& jobber) {
  return CamProcess::goDeQ(pipeJob, jobber);
}

/******************************************************************************
 *
 ******************************************************************************/
jobid_t CamProcess_Normal::setCtrl(jobid_t jobId) {
  jobid_t ret_id = JOB_ID_UNDEF;
  L_if(mpOpFactory) {
    CamOperation_Normal camOp(mpOpFactory->get(),
                              JobOperation::Cfg(QueType::Prepare, jobId));
    camOp.onControlSet();
    SpJob& spJob = camOp.mJobOp.job();
    U_if(!spJob) {
      LL0("NO-Job");
      return ret_id;
    }
    ret_id = spJob->id();
    spJob->setReceiveDone(true);
  }
  return ret_id;
}

/******************************************************************************
 *
 ******************************************************************************/
int32_t CamProcess_Normal::getManualPrefix(void) {
  int32_t manualPrefix = REQ_ID_UNDEF;
  if (mspHandleAaa) {
    manualPrefix = mspHandleAaa->getSerialPrefix();
  }
  return manualPrefix;
}

/******************************************************************************
 *
 ******************************************************************************/
void CamProcess_Normal::notifyAbnormalFrmID(jobid_t const jobId) {
  if (mspHandleAaa) {
    mspHandleAaa->notifyAbnormalFrmID(jobId);
  }
}

/******************************************************************************
 *
 ******************************************************************************/
jobid_t CamProcess_Normal::getLatestSettingID(void) {
  jobid_t latestId = JOB_ID_UNDEF;
  if (mspHandleAaa) {
    latestId = mspHandleAaa->getLatestSettingID();
  }
  return latestId;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
// CamProcess_Normal::CamAaaCondition
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

/******************************************************************************
 *
 ******************************************************************************/
bool CamProcess_Normal::CamAaaCondition::availableForNextRequest(void) {
  if (mspHandleAaa)
    return mspHandleAaa->availableForNextRequest();
  return true;
}

bool CamProcess_Normal::CamAaaCondition::isNeedUserPadding(
    uint64_t request_id) {
  bool result3A = false;
  bool resultUser = false;
  if (mspHandleAaa)
    result3A = mspHandleAaa->isNeed3APaddingAndCount(request_id);
  // check if this id need pre dummy
  L_if(mpCamProcess && mpCamProcess->mspExeCtx) {
    SpJob spJob = nullptr;
    mpCamProcess->mspExeCtx->getJob(QueType::Prepare, request_id, spJob);
    U_if(!spJob) {
      MY_LOGE("NO-Job");
    } else {
      if (spJob->mPreDummyCount > 0) {
        resultUser = true;
      }
    }
  }
  return (result3A || resultUser);
}

void CamProcess_Normal::CamAaaCondition::notifyEnQRequestId(
    uint64_t request_id) {
  if (mspHandleAaa) {
    mspHandleAaa->notifyEnQRequestId(request_id);
  }
  return;
}

void CamProcess_Normal::CamAaaCondition::queryScenario(int32_t& scenario,
  std::vector<uint8_t>* const v_scen_param_buf) {
  if (mspHandleAaa) {
    mspHandleAaa->queryScenario(scenario, v_scen_param_buf);
  }
  return;
}

std::string CamProcess_Normal::CamAaaCondition::getDebugInfo() {
  if (mspHandleAaa) {
    return mspHandleAaa->getDebugInfo();
  }
  return "";
}

};  // namespace camctrl
};  // namespace camsys
};  // namespace NSCam
