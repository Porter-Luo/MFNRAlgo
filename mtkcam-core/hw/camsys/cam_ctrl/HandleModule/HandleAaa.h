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

#ifndef HW_CAMSYS_CAM_CTRL_HANDLEMODULE_HANDLEAAA_H_
#define HW_CAMSYS_CAM_CTRL_HANDLEMODULE_HANDLEAAA_H_

#include <map>
#include <memory>
#include <vector>
#include <string>
#include <array>

#include "../DataContext/ExecutionContext.h"
#include "../EquipUtility/StorageBuffer.h"
#include "HandlePipeDrv.h"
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
class Handle_Aaa {
 public:
  Handle_Aaa() = default;
  virtual ~Handle_Aaa() = default;
};

/******************************************************************************
 *
 ******************************************************************************/
class IHandleAaaListener {
 public:
  virtual ~IHandleAaaListener() = default;

 public:
  virtual void notifySettingReadyEvent(jobid_t const requestId) = 0;
  virtual void notifySttBufDoneEvent(
      const std::map<uint64_t, uint32_t>& request_id_map) = 0;
  virtual void notifyEarlyResultEvent(
    uint64_t requestId, IMetadata& meta) = 0;
};

/******************************************************************************
 *
 ******************************************************************************/
class HandleAaaCfg {
 public:
  HandleAaaCfg()
      : pListener(nullptr),
        subsample_count(1),
        request_count(1),
        sensor_mode(0),
        bit_mode(mtk::hal3a::kBitMode_12Bit) {}
  virtual ~HandleAaaCfg() = default;

 public:
  IHandleAaaListener* pListener = nullptr;
  //
  uint32_t subsample_count = 1;
  uint32_t request_count = 1;
  uint32_t sensor_mode = 0;
  uint32_t sensor_w = 0;
  uint32_t sensor_h = 0;
  uint32_t bit_mode = 0;
  //
  NSCam::IMetadata appMeta;
  NSCam::IMetadata halMeta;
};

/******************************************************************************
 *
 ******************************************************************************/
template <class _Base_, class _Module_AAA_, class _Module_AAA_Listener_>
class HandleAaa : public virtual _Base_, public virtual _Module_AAA_Listener_ {
 public:
  HandleAaa() = default;
  HandleAaa(const char* str, LogInfo const& rLog, uint32_t sensor_id) {
    HANDLE_SETUP(rLog, str, "CAMSYS=HAL_3A");
    mSensorID = sensor_id;
    mp3A = nullptr;
    getModuleImpInstance();
  }
  virtual ~HandleAaa() { putModuleImpInstance(); }

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  HandleAaa API.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  virtual void init(void) { markInitInfoExpired(); }
  virtual void uninit(void) { markInitInfoExpired(); }
  //
  virtual void prepare(HandleAaaCfg const& rAaaCfg) {
    mpListener = rAaaCfg.pListener;
    mCfgData.subsample_count = rAaaCfg.subsample_count;
    mCfgData.request_count = rAaaCfg.request_count;
    mCfgData.sensor_mode = rAaaCfg.sensor_mode;
    mCfgData.sensor_tg_width = rAaaCfg.sensor_w;
    mCfgData.sensor_tg_height = rAaaCfg.sensor_h;
    // mCfgData.bit_mode = rAaaCfg.bit_mode;//[TODO] check bit mode
    // DO-NOT assign bit mode, use CTOR default value
    mCfgData.appMeta = rAaaCfg.appMeta;
    mCfgData.halMeta = rAaaCfg.halMeta;
    mCfgData.p_3a_listener = this;
    LL1("[CAM_HANDLE][config-HalAAA] s-mode(%d) cnt(sub:%d-req:%d) meta(%d,%d)",
        mCfgData.sensor_mode, mCfgData.subsample_count, mCfgData.request_count,
        mCfgData.appMeta.count(), mCfgData.halMeta.count());
    restoreInitInfo();
  }
  //
  virtual int32_t config(void) {
    LL3();
    return 0;
  }
  //
  virtual int32_t reConfig(
        CamCtrlPreStart const& rPreStart __attribute__((unused))) {
    LL3();
    return 0;
  }
  //
  virtual int32_t start(void) {
    int32_t ret = 0;
    ret = streamOn();
    if (!Handle_Settle::isActive())
      Handle_Settle::setActive();
    return ret;
  }
  virtual int32_t stop(void) {
    int32_t ret = 0;
    Handle_Settle::setInactiveAndWaitExeEnd();
    ret = streamOff();
    return ret;
  }
  //
  virtual int32_t notifyStartOfFrame(mtk_hal3a_sof_info const& info
                                     __attribute__((unused))) {
    LL3();
    HANDLE_PROCESS_PROTECT(0);
    return 0;
  }
  virtual std::string getDebugInfo() {
    return "";
  }
  //
  virtual void markInitInfoExpired(void) {
    mbInitInfoExpired.store(true, std::memory_order_release);
  }
  virtual SensorDrvCtrl& getInitInfo(void) {
    restoreInitInfo();
    return mInitInfo.sensor.ctrl;
  }
  //
  virtual void updateInitInfo(CamCtrlPreStart const& rPreStart) {
    mCfgData.appMeta = rPreStart.mAppMeta;
    mCfgData.halMeta = rPreStart.mHalMeta;
    mCfgData.sensor_mode = rPreStart.mSensorMode;
    mCfgData.sensor_tg_width = rPreStart.mSensorSize.w;
    mCfgData.sensor_tg_height = rPreStart.mSensorSize.h;
    LL1("[CAM_HANDLE][updateInitInfo-HalAAA] app meta(%d) hal meta(%d) "
        "sensor mode(%d) sensor size(%dx%d)",
        mCfgData.appMeta.count(), mCfgData.halMeta.count(),
        mCfgData.sensor_mode, mCfgData.sensor_tg_width,
        mCfgData.sensor_tg_height);
  }
  virtual void setInitInfo([[maybe_unused]] uint64_t const frameNo,
                           [[maybe_unused]] mtk_hal3a_metaset const& metaSet) {
    LL3();
  }
  //
  virtual int32_t setControl(
      [[maybe_unused]] std::vector<jobid_t> const& reqID,
      [[maybe_unused]] std::vector<mtk_hal3a_metaset*> const& requestQ) {
    LL3();
    return 0;
  }
  virtual int32_t getSetting(
      [[maybe_unused]] std::vector<jobid_t> const& reqID,
      [[maybe_unused]] bool const& onReady,
      [[maybe_unused]] std::vector<mtk_hal3a_setting*>& requestQ,
      [[maybe_unused]] jobid_t altJobId) {
    LL3();
    return 0;
  }
  virtual int32_t getResult(
      [[maybe_unused]] std::vector<jobid_t> const& reqID,
      [[maybe_unused]] std::vector<mtk_hal3a_metaset*>& requestQ) {
    LL3();
    return 0;
  }
  //
  virtual int32_t passSttBuffer(
      [[maybe_unused]] jobid_t id,
      [[maybe_unused]] const std::vector<jobid_t>& reqID,
      [[maybe_unused]] const std::array<std::shared_ptr<
        StorageBuffer::Subscriber>, CAM_BUF_NUM>& spSubArr,
      [[maybe_unused]] const std::array<std::shared_ptr<
        ExecutionContext::StoreBuffer>, CAM_BUF_NUM>& spBufArr,
      [[maybe_unused]] uint32_t passBufState,
      [[maybe_unused]] const PipeJobData_T& pipeJob) {
    LL3();
    return 0;
  }
#if 0
  virtual int32_t recycleSttBuffer(uint32_t type, intptr_t buffer) { LL3(); }
#endif
  //
  virtual bool availableForNextRequest(void) {
    LL3();
    HANDLE_PROCESS_PROTECT(false);
    return true;
  }

  virtual bool isNeed3APaddingAndCount([[maybe_unused]] uint64_t request_id) {
    LL3();
    HANDLE_PROCESS_PROTECT(false);
    return false;
  }

  virtual void notifyEnQRequestId([[maybe_unused]] uint64_t request_id) {
    LL3();
    HANDLE_PROCESS_PROTECT();
    return;
  }

  virtual void queryScenario(int32_t& scenario,
                             std::vector<uint8_t>* const v_scen_param_buf) {
    LL3();
    HANDLE_PROCESS_PROTECT();
    return;
  }
  //
  virtual void standby(uint64_t frameNo __attribute__((unused))) { LL3(); }
  virtual void preStandby(uint64_t frameNo __attribute__((unused))) { LL3(); }
  virtual void restreaming(void) { LL3(); }
  //
  virtual void presetActive(void) {
    if (!Handle_Settle::isActive())
      Handle_Settle::setActive();
  }
  //
  virtual void setCamsysInfo([[maybe_unused]] mtk_camsys_info& info) { LL3(); }

  virtual void notifyPeripheralResume(void) { LL3(); }
  virtual void waitPeripheralResumeDone(void) { LL3(); }
  //
  virtual int32_t getSerialPrefix(void) {
    LL3();
    return 0;
  }
  virtual void notifyAbnormalFrmID([[maybe_unused]] jobid_t const jobId) {
    LL3();
    return;
  }
  virtual jobid_t getLatestSettingID(void) {
    LL3();
    return JOB_ID_UNDEF;
  }

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  _Module_AAA_Listener_ (IHal3AListener) API.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  void notifySettingReady(uint64_t request_id) override {
    LL3(JID_STR, JID_NUM(request_id));
    CAM_TRACE_F_BEGIN(LOG_LV1, "notifySettingReady", request_id);
    L_if(mpListener) mpListener->notifySettingReadyEvent(request_id);
    CAM_TRACE_F_END();
  };
  void notifySttBufDone(
      const std::map<uint64_t, uint32_t>& request_id_map) override {
    U_if(request_id_map.empty()) {
      LL0("notifySttBufDone() received empty argument");
      return;
    }
    CAM_TRACE_F_BEGIN(LOG_LV1, "notifySttBufDone",
                      request_id_map.begin()->first);
    L_if(mpListener) mpListener->notifySttBufDoneEvent(request_id_map);
    CAM_TRACE_F_END();
  };
  void notifyEarlyResult(
    uint64_t requestId, IMetadata& meta) override {
    LL3(JID_STR, JID_NUM(requestId));
    CAM_TRACE_F_BEGIN(LOG_LV1, "notifyEarlyResult", requestId);
    L_if(mpListener) mpListener->notifyEarlyResultEvent(requestId, meta);
    CAM_TRACE_F_END();
  }
  //
  void notify(mtk::hal3a::IHal3AListener::E_NOTIFY_ID_T e_id
              __attribute__((unused)),
              intptr_t i4_arg1 __attribute__((unused)),
              intptr_t i4_arg2 __attribute__((unused)),
              intptr_t i4_arg3 __attribute__((unused))) override {
    return;
  };

 protected:
  int32_t streamOn(void) {
    LL3();
    return 0;
  }
  int32_t streamOff(void) {
    LL3();
    return 0;
  }
  //
  void restoreInitInfo(void) {
    LL3();
    if (mbInitInfoExpired.load(std::memory_order_acquire)) {
      mInitInfo.sensor.ctrl.exposure = {};
      acquireInitInfo();
      mbInitInfoExpired.store(false, std::memory_order_release);
    }
  }
  void acquireInitInfo(void) { LL3(); }

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Data Member.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 protected:
  LogInfo mLog;
  std::atomic<bool> mbInitInfoExpired = false;

 private:  // the following member MUST NOT be usable/visible in derived class
  std::shared_ptr<mtk::hal3a::IHal3AFlowCtrl> mspAaaFlowlCtrl;
  //
  int32_t mSensorID = -1;
  mtk_hal3a_config mCfgData;
  mtk_hal3a_initial_info mInitInfo;
  //
  IHandleAaaListener* mpListener = nullptr;
  _Module_AAA_* mp3A = nullptr;
  bool mbEnableAiseg = (NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.aiseg.enable", MTKCAM_AISEG_SUPPORT) > 0);

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Function Member. (Specific Operation) (Individually Implementation)
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 private:  // the following member MUST NOT be usable/visible in derived class
  virtual void getModuleImpInstance(void) { LL3(); }
  virtual void putModuleImpInstance(void) { LL3(); }
};

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

/******************************************************************************
 *
 ******************************************************************************/
typedef HandleAaa<Handle_Settle, Handle_Aaa, mtk::hal3a::IHal3AListener>
    HandleAaa_T;
typedef HandleAaa<HandleAaa_T,
                  mtk::hal3a::IHal3AFlowCtrl,
                  mtk::hal3a::IHal3AListener>
    HandleAaa_HAL_T;
/******************************************************************************
 *
 ******************************************************************************/
template <>
void HandleAaa_HAL_T::getModuleImpInstance(void);
template <>
void HandleAaa_HAL_T::putModuleImpInstance(void);
template <>
int32_t HandleAaa_HAL_T::config(void);
template <>
int32_t HandleAaa_HAL_T::reConfig(CamCtrlPreStart const& rPreStart);
template <>
int32_t HandleAaa_HAL_T::setControl(
    std::vector<jobid_t> const& reqID,
    std::vector<mtk_hal3a_metaset*> const& requestQ);
template <>
int32_t HandleAaa_HAL_T::getSetting(std::vector<jobid_t> const& reqID,
                                    bool const& onReady,
                                    std::vector<mtk_hal3a_setting*>& requestQ,
                                    jobid_t altJobId);
template <>
int32_t HandleAaa_HAL_T::getResult(std::vector<jobid_t> const& reqID,
                                   std::vector<mtk_hal3a_metaset*>& requestQ);
template <>
int32_t HandleAaa_HAL_T::passSttBuffer(
    jobid_t id,
    const std::vector<jobid_t>& reqID,
    const std::array<std::shared_ptr<StorageBuffer::Subscriber>, CAM_BUF_NUM>&
      spSubArr,
    const std::array<std::shared_ptr<ExecutionContext::StoreBuffer>,
      CAM_BUF_NUM>& spBufArr,
    uint32_t passBufState,
    const PipeJobData_T& pipeJob);
template <>
void HandleAaa_HAL_T::standby(uint64_t frameNo);
template <>
void HandleAaa_HAL_T::preStandby(uint64_t frameNo);
template <>
void HandleAaa_HAL_T::restreaming(void);
template <>
int32_t HandleAaa_HAL_T::getSerialPrefix(void);
template <>
void HandleAaa_HAL_T::notifyAbnormalFrmID(jobid_t const jobId);
template <>
jobid_t HandleAaa_HAL_T::getLatestSettingID(void);
template <>
void HandleAaa_HAL_T::setCamsysInfo(mtk_camsys_info& info);
template <>
void HandleAaa_HAL_T::setInitInfo(uint64_t frameNo,
                                  const mtk_hal3a_metaset& metaSet);
template <>
void HandleAaa_HAL_T::acquireInitInfo(void);
template <>
int32_t HandleAaa_HAL_T::streamOn(void);
template <>
int32_t HandleAaa_HAL_T::streamOff(void);
template <>
int32_t HandleAaa_HAL_T::notifyStartOfFrame(const mtk_hal3a_sof_info& info);
template <>
bool HandleAaa_HAL_T::availableForNextRequest(void);
template <>
bool HandleAaa_HAL_T::isNeed3APaddingAndCount(uint64_t request_id);
template <>
void HandleAaa_HAL_T::notifyEnQRequestId(uint64_t request_id);
template <>
std::string HandleAaa_HAL_T::getDebugInfo();

};  // namespace camctrl
};  // namespace camsys
};  // namespace NSCam

#endif  //  HW_CAMSYS_CAM_CTRL_HANDLEMODULE_HANDLEAAA_H_
