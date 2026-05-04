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

#ifndef HW_CAMSYS_CAM_CTRL_HANDLEMODULE_HANDLEPIPEDRV_H_
#define HW_CAMSYS_CAM_CTRL_HANDLEMODULE_HANDLEPIPEDRV_H_

#include <variant>
#include <memory>
#include <utility>
#include <vector>

#include "../HandleModule/Handle_Settle.h"
#include "../Including/Unitization.h"

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
namespace NSCam {
namespace camsys {
namespace camctrl {

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

/******************************************************************************
 *
 ******************************************************************************/
typedef pipemgr::isp7::PipeJob PipeJob_T;
typedef pipemgr::isp7::RawPipeJob RawPipeJob_T;
typedef pipemgr::isp7::SensorPipeJob SenPipeJob_T;
typedef std::vector<pipemgr::isp7::DataInfo> PipeJobData_T;
typedef pipemgr::isp7::mtk_cam_front_end_setting PipeJobSetting_T;
typedef decltype(pipemgr::isp7::PipeJob::port_selector)
  PipeJobPortSelector_T;
typedef decltype(pipemgr::isp7::PipeJob::APU_port_selector_in)
  PipeJobPortSelectorApuIn_T;
typedef decltype(pipemgr::isp7::PipeJob::APU_port_selector_out)
  PipeJobPortSelectorApuOut_T;
typedef pipemgr::isp7::IEventListener IEventListener_T;
typedef decltype(pipemgr::isp7::PipeJob::timeoutMs) PipeJobTimeoutMs_T;
typedef pipemgr::isp7::IPipeJobListener<pipemgr::isp7::SensorPipeJob&>
  ISensorPipeJobListener_T;
typedef pipemgr::isp7::IPipeJobListener<pipemgr::isp7::RawPipeJob&>
  IRawPipeJobListener_T;

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

/******************************************************************************
 *
 ******************************************************************************/
class Handle_PipeDrv {
 public:
  Handle_PipeDrv() = default;
  virtual ~Handle_PipeDrv() = default;
};

class Handle_PipeDrvProvider {
 public:
  Handle_PipeDrvProvider() = default;
  virtual ~Handle_PipeDrvProvider() = default;
};

/******************************************************************************
 *
 ******************************************************************************/
class PipeDrvJob {
 public:
  template <typename T>
  explicit PipeDrvJob(std::in_place_type_t<T> t) : mVarPipeJob(t) {
  }

  PipeJob_T& getPipeJob() {
      if (auto pRawPipeJob = std::get_if<RawPipeJob_T>(&mVarPipeJob)) {
        return *pRawPipeJob;
      } else {
        return std::get<SenPipeJob_T>(mVarPipeJob);
      }
  }
  bool isRaw(void) {
    return std::holds_alternative<RawPipeJob_T>(mVarPipeJob);
  }
  bool isSen(void) {
    return std::holds_alternative<SenPipeJob_T>(mVarPipeJob);
  }
  void setSyncId(int64_t id) {
    return getPipeJob().setSyncId(id);
  }
  void setJobId(jobid_t id) {
    return getPipeJob().setJobId(id);
  }
  jobid_t getJobId(void) {
    return getPipeJob().getJobId();
  }
  PipeJobData_T& data(void) {
    return getPipeJob().node_data;
  }
  PipeJobTimeoutMs_T& timeoutMs(void) {
    return getPipeJob().timeoutMs;
  }
  PipeJobPortSelector_T& portSelector(void) {
    return getPipeJob().port_selector;
  }
  PipeJobPortSelectorApuIn_T& portSelectorApuIn(void) {
    return getPipeJob().APU_port_selector_in;
  }
  PipeJobPortSelectorApuOut_T& portSelectorApuOut(void) {
    return getPipeJob().APU_port_selector_out;
  }
  PipeJobSetting_T& setting(void) {
    return std::get<SenPipeJob_T>(mVarPipeJob).front_end_data;
  }
  RawPipeJob_T& rawPipeJob(void) {
    return std::get<RawPipeJob_T>(mVarPipeJob);
  }
  SenPipeJob_T& senPipeJob(void) {
    return std::get<SenPipeJob_T>(mVarPipeJob);
  }

 private:
  std::variant<SenPipeJob_T, RawPipeJob_T> mVarPipeJob;
};

/******************************************************************************
 *
 ******************************************************************************/
template <class _Base_, class _Module_PIPEDRV_, class _Module_PIPEDRV_PROVIDER_>
class HandlePipeDrv : public virtual _Base_ {
 public:
  HandlePipeDrv() = default;
  HandlePipeDrv([[maybe_unused]] const char* str,
                [[maybe_unused]] LogInfo const& rLog,
                [[maybe_unused]] int32_t const id,
                [[maybe_unused]] std::shared_ptr<_Module_PIPEDRV_PROVIDER_>
                    spProvider = nullptr,
                [[maybe_unused]] bool isYuvSensor = false,
                [[maybe_unused]] bool isExternalIsp = false) {
    HANDLE_SETUP(rLog, str, "CAMSYS=PipeMgr");
    mpPipeDrvProvider.reset();
    mpPipeDrv.reset();
    // getModuleImpInstance();
  }
  virtual ~HandlePipeDrv() {
    // putModuleImpInstance();
  }

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  HandlePipeDrv API.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  virtual uint32_t id(void) {
    LL3();
    return 0;
  }
  virtual void init(void) { LL3(); }
  virtual void uninit(void) { LL3(); }
  virtual void startSensor(void) { LL3(); }
  virtual void stopSensor(void) { LL3(); }
  virtual int32_t start(void) {
    LL3();
    return 0;
  }
  virtual int32_t start(
      [[maybe_unused]] const std::shared_ptr<IEventListener_T>& rspListener,
      [[maybe_unused]] const std::shared_ptr<ISensorPipeJobListener_T>&
        rspJobListener) {
    LL3();
    return 0;
  }
  virtual int32_t start(
      [[maybe_unused]] const std::shared_ptr<IRawPipeJobListener_T>&
        rspJobListener) {
    LL3();
    return 0;
  }
  virtual void stop(void) { LL3(); }
  virtual void pause([[maybe_unused]] bool keepBuf = false) { LL3(); }
  virtual void setSensorControl([[maybe_unused]] SensorDrvCtrl& setting) {
    LL3();
  }
  virtual int32_t enque(
      [[maybe_unused]] PipeDrvJob& job,
      [[maybe_unused]] std::unique_ptr<
        pipemgr::isp7::IRequestLicense>&& rupReqLcns) {
    LL3();
    return 0;
  }
  virtual bool wait_SOF([[maybe_unused]] int64_t& message,
                        [[maybe_unused]] pipemgr::isp7::SofEvent& event) {
    LL3();
    return false;
  }
  virtual void signal_SOF([[maybe_unused]] int64_t const& message) { LL3(); }
  virtual bool wait_DUE([[maybe_unused]] int64_t& message) {
    LL3();
    return false;
  }
  virtual void signal_DUE([[maybe_unused]] int64_t const& message) { LL3(); }
  virtual void drain(void) { LL3(); }
  virtual void waitUntilDrain(void) { LL3(); }
  virtual int32_t signalLastEnqueDone(void) {
    LL3();
    return 0;
  }
  virtual int32_t signalLastDequeDone(void) {
    LL3();
    return 0;
  }
  virtual bool isOffline(void) {
    LL3();
    return (mOpenId == -1);
  }
  virtual void cleanBufferCache(uint64_t) {
    LL3();
  }

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Data Member.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 protected:
  LogInfo mLog;
  int32_t mOpenId = -1;
  int32_t mSensorDevId = -1;
  int32_t mSensorEntityId = -1;
  bool mIsYuvSensor = false;
  bool mIsExternalIsp = false;

 private:  // the following member MUST NOT be usable/visible in derived class
  std::shared_ptr<_Module_PIPEDRV_> mpPipeDrv = nullptr;
  std::shared_ptr<_Module_PIPEDRV_PROVIDER_> mpPipeDrvProvider = nullptr;

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Function Member. (Specific Operation) (Individually Implementation)
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 private:  // the following member MUST NOT be usable/visible in derived class
};

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

/******************************************************************************
 *
 ******************************************************************************/
typedef HandlePipeDrv<Handle_Settle, Handle_PipeDrv, Handle_PipeDrvProvider>
    HandlePipeDrv_T;
typedef HandlePipeDrv<HandlePipeDrv_T,
                      pipemgr::isp7::ISensorPipe,
                      pipemgr::isp7::ISensorPipeProvider>
    HandlePipeDrv_Sen_T;
typedef HandlePipeDrv<HandlePipeDrv_T,
                      pipemgr::isp7::IRawPipe,
                      pipemgr::isp7::IRawPipeProvider>
    HandlePipeDrv_Raw_T;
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
    bool isExternalIsp);
template <>
uint32_t HandlePipeDrv_Sen_T::id(void);
template <>
void HandlePipeDrv_Sen_T::init(void);
template <>
void HandlePipeDrv_Sen_T::uninit(void);
template <>
void HandlePipeDrv_Sen_T::startSensor(void);
template <>
void HandlePipeDrv_Sen_T::stopSensor(void);
template <>
int32_t HandlePipeDrv_Sen_T::start(void);
template <>
int32_t HandlePipeDrv_Sen_T::start(
      const std::shared_ptr<IEventListener_T>& rspListener,
      const std::shared_ptr<ISensorPipeJobListener_T>& rspJobListener);
template <>
void HandlePipeDrv_Sen_T::stop(void);
template <>
void HandlePipeDrv_Sen_T::pause(bool keepBuf);
template <>
void HandlePipeDrv_Sen_T::setSensorControl(SensorDrvCtrl& setting);
template <>
int32_t HandlePipeDrv_Sen_T::enque(
    PipeDrvJob& job,
    std::unique_ptr<pipemgr::isp7::IRequestLicense>&& rupReqLcns);
template <>
bool HandlePipeDrv_Sen_T::wait_SOF(
  int64_t& message, pipemgr::isp7::SofEvent& event);
template <>
void HandlePipeDrv_Sen_T::signal_SOF(int64_t const& message);
template <>
bool HandlePipeDrv_Sen_T::wait_DUE(int64_t& message);
template <>
void HandlePipeDrv_Sen_T::signal_DUE(int64_t const& message);
template <>
void HandlePipeDrv_Sen_T::drain(void);
template <>
void HandlePipeDrv_Sen_T::waitUntilDrain(void);
template <>
int32_t HandlePipeDrv_Sen_T::signalLastEnqueDone(void);
template <>
int32_t HandlePipeDrv_Sen_T::signalLastDequeDone(void);
template <>
void HandlePipeDrv_Sen_T::cleanBufferCache(uint64_t);
template <>
HandlePipeDrv_Raw_T::HandlePipeDrv(
    const char* str,
    LogInfo const& rLog,
    int32_t const id,
    std::shared_ptr<pipemgr::isp7::IRawPipeProvider> spProvider,
    bool isYuvSensor,
    bool isExternalIsp);
template <>
uint32_t HandlePipeDrv_Raw_T::id(void);
template <>
void HandlePipeDrv_Raw_T::init(void);
template <>
void HandlePipeDrv_Raw_T::uninit(void);
template <>
int32_t HandlePipeDrv_Raw_T::start(void);
template <>
int32_t HandlePipeDrv_Raw_T::start(
      const std::shared_ptr<IRawPipeJobListener_T>& rspJobListener);
template <>
void HandlePipeDrv_Raw_T::stop(void);
template <>
int32_t HandlePipeDrv_Raw_T::enque(
    PipeDrvJob& job,
    std::unique_ptr<pipemgr::isp7::IRequestLicense>&& rupReqLcns);
template <>
bool HandlePipeDrv_Raw_T::isOffline();

};  // namespace camctrl
};  // namespace camsys
};  // namespace NSCam

#endif  //  HW_CAMSYS_CAM_CTRL_HANDLEMODULE_HANDLEPIPEDRV_H_
