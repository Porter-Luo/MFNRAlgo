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
//
#include <memory>
#include <utility>

#include "../../../../hw/camsys/cam_ctrl/HandleModule/HandlePipeDrv.h"
#include "mtkcam-core/hw/camsys/pipe_mgr/isp7/PipeConfig.h"

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
namespace NSCam {
namespace camsys {
namespace camctrl {

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
// HandlePipeDrv_T
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

/******************************************************************************
 *
 ******************************************************************************/
template <>
HandlePipeDrv_Sen_T::HandlePipeDrv(
    const char* str,
    LogInfo const& rLog,
    int32_t const id,
    std::shared_ptr<pipemgr::isp7::ISensorPipeProvider> spProvider,
    bool isYuvSensor,
    bool isExternalIsp) : mIsYuvSensor(isYuvSensor),
                          mIsExternalIsp(isExternalIsp) {
  HANDLE_SETUP(rLog, str, "CAMSYS=PipeMgr");
  mpPipeDrvProvider.reset();
  if (spProvider.get())
    mpPipeDrvProvider = spProvider;
  auto const pHalSensorList = NSCam::IHalSensorList::get();
  U_if(!pHalSensorList) {
    LL0("cannot get sensorlist");
    return;
  }
  mOpenId = id;
  mSensorDevId = pHalSensorList->querySensorDevIdx(mOpenId);
  mSensorEntityId = IMGSENSOR_SENSOR_IDX_MAP(mSensorDevId);
  LL0("Camera Device ID(%d), IHALSensor ID(%d),"
      " Sensor Driver sub-device ID(%d)",
      mOpenId, mSensorDevId, mSensorEntityId);
}

/******************************************************************************
 *
 ******************************************************************************/
template <>
uint32_t HandlePipeDrv_Sen_T::id(void) {
  if (mpPipeDrv.get())
    return mpPipeDrv->getId();
  return 0;
}

/******************************************************************************
 *
 ******************************************************************************/
template <>
void HandlePipeDrv_Sen_T::init(void) {
  if (mpPipeDrvProvider.get()) {
    mpPipeDrv.reset();
    HANDLE_GATE_OUT(kTbKeyOff, kTbMsFun>>1,
        kTbMsFun, "PipeDRV::createSensorPipe",
        0, kTraceLevel);
    MY_LOGD("mIsExternalIsp:%d mIsYuvSensor:%d", mIsExternalIsp, mIsYuvSensor);
    mpPipeDrv = mpPipeDrvProvider->createSensorPipe(mSensorEntityId,
        (mIsExternalIsp ? pipemgr::isp7::EXTERNAL_ISP : pipemgr::isp7::IMAGER)
        | (mIsYuvSensor ? pipemgr::isp7::AP_MIPI_DATA_YUV
          : pipemgr::isp7::AP_MIPI_DATA_RAW), mOpenId);
    HANDLE_GATE_RET();
  }
}

/******************************************************************************
 *
 ******************************************************************************/
template <>
void HandlePipeDrv_Sen_T::uninit(void) {
  if (mpPipeDrvProvider.get()) {
    HANDLE_GATE_OUT(kTbKeyOff, kTbMsFun>>1,
        kTbMsFun, "PipeDRV::destroySensorPipe", 0,
        kTraceLevel);
    mpPipeDrvProvider->destroySensorPipe(id(),
        (mIsExternalIsp ? pipemgr::isp7::EXTERNAL_ISP : pipemgr::isp7::IMAGER)
        | (mIsYuvSensor ? pipemgr::isp7::AP_MIPI_DATA_YUV
          : pipemgr::isp7::AP_MIPI_DATA_RAW));
    HANDLE_GATE_RET();
    mpPipeDrv.reset();
  }
}

/******************************************************************************
 *
 ******************************************************************************/
template <>
void HandlePipeDrv_Sen_T::startSensor(void) {
  U_if(!mpPipeDrv) FTL_RET(RET_VOID);
#if CC_CFG_ENABLE_PIPEDRV_SENSOR_CTRL
  HANDLE_GATE_OUT(kTbKeyOff, kTbMsFun>>1,
      kTbMsFun, "PipeDRV::startSensor", 0, kTraceLevel);
  mpPipeDrv->startSensor();
  HANDLE_GATE_RET();
#endif
}

/******************************************************************************
 *
 ******************************************************************************/
template <>
void HandlePipeDrv_Sen_T::stopSensor(void) {
  U_if(!mpPipeDrv) FTL_RET(RET_VOID);
#if CC_CFG_ENABLE_PIPEDRV_SENSOR_CTRL
  HANDLE_GATE_OUT(kTbKeyOff, kTbMsFun>>1,
      kTbMsFun, "PipeDRV::stopSensor", 0, kTraceLevel);
  mpPipeDrv->stopSensor();
  HANDLE_GATE_RET();
#endif
}

/******************************************************************************
 *
 ******************************************************************************/
template <>
int32_t HandlePipeDrv_Sen_T::start(void) {
  int32_t res = LAUNCH_RESULT_OK;
  U_if(!mpPipeDrv) FTL_RET(LAUNCH_RESULT_INVALID_OPERATION);
  HANDLE_GATE_OUT(kTbKeyExt, kTbMsFun>>1,
      kTbMsFun, "PipeDRV::start", 0, kTraceLevel);
  res = mpPipeDrv->start();
  U_if(res != CCRES_DRV_OK) {
    LL0("!PipeDrv - start fail (%d)", res);
    return LAUNCH_RESULT_START_FAIL;
  }
  HANDLE_GATE_RET();
  return res;
}

/******************************************************************************
 *
 ******************************************************************************/
template <>
int32_t HandlePipeDrv_Sen_T::start(
      const std::shared_ptr<IEventListener_T>& rspListener,
      const std::shared_ptr<ISensorPipeJobListener_T>& rspJobListener) {
  int32_t res = LAUNCH_RESULT_OK;
  int32_t res_Pipe = CCRES_DRV_OK;
  U_if(!mpPipeDrv) FTL_RET(LAUNCH_RESULT_INVALID_OPERATION);
  HANDLE_GATE_OUT(kTbKeyExt, kTbMsFun>>1,
      kTbMsFun, "PipeDRV::start", 0, kTraceLevel);
  res_Pipe = mpPipeDrv->start(rspListener, rspJobListener);
  U_if(res_Pipe != CCRES_DRV_OK) {
    LL0("!PipeDrv - start fail (%d)", res_Pipe);
    return LAUNCH_RESULT_START_FAIL;
  }
  HANDLE_GATE_RET();
  return res;
}

/******************************************************************************
 *
 ******************************************************************************/
template <>
void HandlePipeDrv_Sen_T::stop(void) {
  U_if(!mpPipeDrv) FTL_RET(RET_VOID);
  HANDLE_GATE_OUT(kTbKeyExt, kTbMsStopFun>>1,
      kTbMsStopFun, "PipeDRV::stop", 0, kTraceLevel);
  mpPipeDrv->stop(pipemgr::isp7::RELEASE_ALL);
  HANDLE_GATE_RET();
}

/******************************************************************************
 *
 ******************************************************************************/
template <>
void HandlePipeDrv_Sen_T::pause(bool keepBuf) {
  U_if(!mpPipeDrv) FTL_RET(RET_VOID);
  HANDLE_GATE_OUT(kTbKeyOff, kTbMsFun>>1,
      kTbMsFun, "PipeDRV::pause", 0, kTraceLevel);
  if (keepBuf)
    mpPipeDrv->stop(pipemgr::isp7::KEEP_LINK_AND_BUF);
  else
    mpPipeDrv->stop(pipemgr::isp7::KEEP_LINK_ONLY);
  HANDLE_GATE_RET();
}

/******************************************************************************
 *
 ******************************************************************************/
template <>
void HandlePipeDrv_Sen_T::setSensorControl(SensorDrvCtrl& setting) {
  U_if(!mpPipeDrv) FTL_RET(RET_VOID);
#if CC_CFG_ENABLE_PIPEDRV_SENSOR_CTRL
  HANDLE_GATE_OUT(kTbKeyOff, kTbMsFun>>1,
        kTbMsFun, "PipeDRV::setSensorControl", 0,
        kTraceLevel);
  mpPipeDrv->setSensorControl(setting);
  HANDLE_GATE_RET();
#endif
}

/******************************************************************************
 *
 ******************************************************************************/
template <>
int32_t HandlePipeDrv_Sen_T::enque(
    PipeDrvJob& job,
    std::unique_ptr<pipemgr::isp7::IRequestLicense>&& rupReqLcns) {
  int32_t res = 0;
  U_if(!mpPipeDrv) FTL_RET(res);
  U_if(!job.isSen()) FTL_RET(res);
  SenPipeJob_T& rJob = job.senPipeJob();
  jobid_t jid = rJob.getJobId();
  LL3("Cam_Pipe_ENQ " JID_STR " +++", JID_NUM(jid));
  {
    HANDLE_GATE_OUT(kTbKeyOff, kTbMsReq>>1,
        kTbMsReq, "PipeDRV::enque", jid, kTraceLevel);
    res = mpPipeDrv->enque(rJob, std::move(rupReqLcns));
    HANDLE_GATE_RET();
  }
  LL3("Cam_Pipe_ENQ " JID_STR " ---", JID_NUM(jid));
  return res;
}

/******************************************************************************
 *
 ******************************************************************************/
template <>
bool HandlePipeDrv_Sen_T::wait_SOF(
  int64_t& message, pipemgr::isp7::SofEvent& event) {
  bool res = false;
  U_if(!mpPipeDrv) FTL_RET(res);
  LL3("Cam_Pipe_WaitSOF +++");
  {
    HANDLE_GATE_OUT(kTbKeyOff, kTbMsFun>>1,
        kTbMsFun, "PipeDRV::waitSOF", 0, kTraceLevel);
    res = mpPipeDrv->waitSof(message, event);
    HANDLE_GATE_RET();
  }
  LL3("Cam_Pipe_WaitSOF ---");
  return res;
}

/******************************************************************************
 *
 ******************************************************************************/
template <>
void HandlePipeDrv_Sen_T::signal_SOF(int64_t const& message) {
  U_if(!mpPipeDrv) FTL_RET(RET_VOID);
  LL3("Cam_Pipe_SignalSOF +++");
  {
    HANDLE_GATE_OUT(kTbKeyOff, kTbMsFun>>1,
        kTbMsFun, "PipeDRV::signalSOF", 0, kTraceLevel);
    mpPipeDrv->signalSof(message);
    HANDLE_GATE_RET();
  }
  LL3("Cam_Pipe_SignalSOF ---");
}

/******************************************************************************
 *
 ******************************************************************************/
template <>
bool HandlePipeDrv_Sen_T::wait_DUE(int64_t& message) {
  bool res = false;
  U_if(!mpPipeDrv) FTL_RET(res);
  LL3("Cam_Pipe_WaitDUE +++");
  {
    HANDLE_GATE_OUT(kTbKeyOff, kTbMsFun>>1,
        kTbMsFun, "PipeDRV::waitDUE", 0, kTraceLevel);
    res = mpPipeDrv->waitRequestDue(message);
    HANDLE_GATE_RET();
  }
  LL3("Cam_Pipe_WaitDUE ---");
  return res;
}

/******************************************************************************
 *
 ******************************************************************************/
template <>
void HandlePipeDrv_Sen_T::signal_DUE(int64_t const& message) {
  U_if(!mpPipeDrv) FTL_RET(RET_VOID);
  LL3("Cam_Pipe_SignalDUE +++");
  {
    HANDLE_GATE_OUT(kTbKeyOff, kTbMsFun>>1,
        kTbMsFun, "PipeDRV::signalDUE", 0, kTraceLevel);
    mpPipeDrv->signalRequestDue(message);
    HANDLE_GATE_RET();
  }
  LL3("Cam_Pipe_SignalDUE ---");
}

/******************************************************************************
 *
 ******************************************************************************/
template <>
void HandlePipeDrv_Sen_T::drain(void) {
  U_if(!mpPipeDrv) FTL_RET(RET_VOID);
  LL0("PipeDrv Drain +++");
  mpPipeDrv->drain();
  LL0("PipeDrv Drain ---");
}

/******************************************************************************
 *
 ******************************************************************************/
template <>
void HandlePipeDrv_Sen_T::waitUntilDrain(void) {
  U_if(!mpPipeDrv) FTL_RET(RET_VOID);
  HANDLE_GATE_OUT(kTbKeyOff, kTbMsFun>>1,
      kTbMsFun, "PipeDRV::waitDrain", 0, kTraceLevel);
  LL0("PipeDrv waitUntilDrain +++");
  mpPipeDrv->waitUntilDrain();
  LL0("PipeDrv waitUntilDrain ---");
  HANDLE_GATE_RET();
}

/******************************************************************************
 *
 ******************************************************************************/
template <>
int32_t HandlePipeDrv_Sen_T::signalLastEnqueDone(void) {
  int32_t res = 0;
  U_if(!mpPipeDrv) FTL_RET(res);
  HANDLE_GATE_OUT(kTbKeyOff, kTbMsFun>>1,
      kTbMsFun, "PipeDRV::signalLastEnqueDone", 0,
                  kTraceLevel);
  LL3("PipeDrv signalLastEnqueDone +++");
  res = (int32_t)mpPipeDrv->signalLastEnqueDone();
  LL3("PipeDrv signalLastEnqueDone ---");
  HANDLE_GATE_RET();
  return res;
}

/******************************************************************************
 *
 ******************************************************************************/
template <>
int32_t HandlePipeDrv_Sen_T::signalLastDequeDone(void) {
  int32_t res = 0;
  U_if(!mpPipeDrv) FTL_RET(res);
  HANDLE_GATE_OUT(kTbKeyOff, kTbMsFun>>1,
      kTbMsFun, "PipeDRV::signalLastDequeDone", 0,
                  kTraceLevel);
  LL3("PipeDrv signalLastDequeDone +++");
  res = (int32_t)mpPipeDrv->signalLastDequeDone();
  LL3("PipeDrv signalLastDequeDone ---");
  HANDLE_GATE_RET();
  return res;
}

/******************************************************************************
 *
 ******************************************************************************/
template <>
void HandlePipeDrv_Sen_T::cleanBufferCache(uint64_t nodeIds) {
  U_if(!mpPipeDrv) return;
  LL3("PipeDrv cleanBufferCache +++");
  mpPipeDrv->cleanBufferCache(nodeIds);
  LL3("PipeDrv cleanBufferCache ---");
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
// HandlePipeDrv_Raw_T
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

/******************************************************************************
 *
 ******************************************************************************/
template <>
HandlePipeDrv_Raw_T::HandlePipeDrv(
    const char* str,
    LogInfo const& rLog,
    int32_t const id,
    std::shared_ptr<pipemgr::isp7::IRawPipeProvider> spProvider,
    bool isYuvSensor __attribute__((unused)),
    bool isExternalIsp __attribute__((unused))) {
  HANDLE_SETUP(rLog, str, "CAMSYS=PipeMgr");
  mpPipeDrvProvider.reset();
  if (spProvider.get())
    mpPipeDrvProvider = spProvider;
  mOpenId = id;
  LL0("OpenId(%d)", mOpenId);
}

/******************************************************************************
 *
 ******************************************************************************/
template <>
uint32_t HandlePipeDrv_Raw_T::id(void) {
  if (mpPipeDrv.get())
    return mpPipeDrv->getId();
  return 0;
}

/******************************************************************************
 *
 ******************************************************************************/
template <>
void HandlePipeDrv_Raw_T::init(void) {
  if (mpPipeDrvProvider.get()) {
    mpPipeDrv.reset();
    HANDLE_GATE_OUT(kTbKeyOff, kTbMsFun>>1,
        kTbMsFun, "RawPipeDRV::createRawPipe", 0,
        kTraceLevel);
    mpPipeDrv = mpPipeDrvProvider->createRawPipe(mOpenId);
    if (mpPipeDrv == nullptr) {
      MY_LOGE("createRawPipe fail sensor:%" PRId32, mOpenId);
    }
    HANDLE_GATE_RET();
  }
}

/******************************************************************************
 *
 ******************************************************************************/
template <>
void HandlePipeDrv_Raw_T::uninit(void) {
  if (mpPipeDrvProvider.get()) {
    HANDLE_GATE_OUT(kTbKeyOff, kTbMsFun>>1,
        kTbMsFun, "RawPipeDRV::destroyRawPipe", 0,
        kTraceLevel);
    mpPipeDrvProvider->destroyRawPipe(mOpenId);
    HANDLE_GATE_RET();
    mpPipeDrv.reset();
  }
}

/******************************************************************************
 *
 ******************************************************************************/
template <>
int32_t HandlePipeDrv_Raw_T::start(void) {
  int32_t res = LAUNCH_RESULT_OK;
  U_if(!mpPipeDrv) FTL_RET(LAUNCH_RESULT_INVALID_OPERATION);
  HANDLE_GATE_OUT(kTbKeyOff, kTbMsFun>>1,
      kTbMsFun, "RawPipeDRV::start", 0, kTraceLevel);
  res = mpPipeDrv->start();
  U_if(res != CCRES_DRV_OK) {
    LL0("!PipeDrv - start fail (%d)", res);
    return LAUNCH_RESULT_START_FAIL;
  }
  HANDLE_GATE_RET();
  return res;
}

/******************************************************************************
 *
 ******************************************************************************/
template <>
int32_t HandlePipeDrv_Raw_T::start(
      const std::shared_ptr<IRawPipeJobListener_T>& rspJobListener) {
  int32_t res = LAUNCH_RESULT_OK;
  U_if(!mpPipeDrv) FTL_RET(LAUNCH_RESULT_INVALID_OPERATION);
  HANDLE_GATE_OUT(kTbKeyExt, kTbMsFun>>1,
      kTbMsFun, "PipeDRV::start", 0, kTraceLevel);
  res = mpPipeDrv->start(rspJobListener);
  U_if(res != CCRES_DRV_OK) {
    LL0("!PipeDrv - start fail (%d)", res);
    return LAUNCH_RESULT_START_FAIL;
  }
  HANDLE_GATE_RET();
  return res;
}

/******************************************************************************
 *
 ******************************************************************************/
template <>
void HandlePipeDrv_Raw_T::stop(void) {
  U_if(!mpPipeDrv) FTL_RET(RET_VOID);
  HANDLE_GATE_OUT(kTbKeyOff, kTbMsStopFun>>1,
      kTbMsStopFun, "RawPipeDRV::stop", 0, kTraceLevel);
  mpPipeDrv->stop(pipemgr::isp7::RELEASE_ALL);
  HANDLE_GATE_RET();
}

/******************************************************************************
 *
 ******************************************************************************/
template <>
int32_t HandlePipeDrv_Raw_T::enque(
    PipeDrvJob& job,
    std::unique_ptr<pipemgr::isp7::IRequestLicense>&& rupReqLcns) {
  int32_t res = 0;
  U_if(!mpPipeDrv) FTL_RET(res);
  U_if(!job.isRaw()) FTL_RET(res);
  RawPipeJob_T& rJob = job.rawPipeJob();
  jobid_t jid = rJob.getJobId();
  LL3("Cam_Pipe_ENQ " JID_STR " +++", JID_NUM(jid));
  {
    HANDLE_GATE_OUT(kTbKeyOff, kTbMsReq>>1,
        kTbMsReq, "RawPipeDRV::enque", jid, kTraceLevel);
    res = mpPipeDrv->enque(rJob, std::move(rupReqLcns));
    HANDLE_GATE_RET();
  }
  LL3("Cam_Pipe_ENQ " JID_STR " ---", JID_NUM(jid));
  return res;
}

/******************************************************************************
 *
 ******************************************************************************/
template <>
bool HandlePipeDrv_Raw_T::isOffline() {
  LL3();
  return true;
}

};  // namespace camctrl
};  // namespace camsys
};  // namespace NSCam
