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

#ifndef HW_CAMSYS_CAM_CTRL_HANDLEMODULE_HANDLEAISEG_H_
#define HW_CAMSYS_CAM_CTRL_HANDLEMODULE_HANDLEAISEG_H_

#include <map>
#include <memory>
#include <vector>
#include <string>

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
class Handle_Aiseg {
 public:
  Handle_Aiseg() = default;
  virtual ~Handle_Aiseg() = default;
};

/******************************************************************************
 *
 ******************************************************************************/
class IHandleAisegListener {
 public:
  virtual ~IHandleAisegListener() = default;

 public:
  virtual void notifyai3aoBufDoneEvent(int64_t request_id) = 0;
};

/******************************************************************************
 *
 ******************************************************************************/
class HandleAisegCfg {
 public:
  HandleAisegCfg()
      : pListener(nullptr) {}
  virtual ~HandleAisegCfg() = default;

 public:
  IHandleAisegListener* pListener = nullptr;
  aiseg_config_setting_t aisegConfigSetting = {};
};

/******************************************************************************
 *
 ******************************************************************************/
class HandleAisegReCfg {
 public:
  HandleAisegReCfg() = default;
  virtual ~HandleAisegReCfg() = default;

 public:
  uint32_t target_sensor_w = 0;
  uint32_t target_sensor_h = 0;
  NSCam::IMetadata appMeta;
  NSCam::IMetadata halMeta;
};

/******************************************************************************
 *
 ******************************************************************************/
class HandleAisegStartInfo {
 public:
  HandleAisegStartInfo() = default;
  virtual ~HandleAisegStartInfo() = default;

 public:
  uint32_t sensor_w = 0;
  uint32_t sensor_h = 0;
  NSCam::IMetadata* appMeta;
  NSCam::IMetadata* halMeta;
};

/******************************************************************************
 *
 ******************************************************************************/
class PassingAi3aData {
 public:
  PassingAi3aData() = default;
  virtual ~PassingAi3aData() = default;

 public:
  jobid_t mReqId = JOB_ID_UNDEF;
  void* mBufVa;
  int32_t mImgFd = (-1);
  MRect mR1Crop;
  MRect mR3Crop;
  NSCam::IMetadata* mAppMeta;
  NSCam::IMetadata* mHalMeta;
};

/******************************************************************************
 *
 ******************************************************************************/
template <class _Base_, class _Module_Aiseg_, class _Module_AISEG_Listener_>
class HandleAiseg : public virtual _Base_,
                    public virtual _Module_AISEG_Listener_ {
 public:
  HandleAiseg() = default;
  HandleAiseg(const char* str, LogInfo const& rLog, uint32_t sensor_id) {
    HANDLE_SETUP(rLog, str, "CAMSYS=HAL_AISEG");
    mSensorID = sensor_id;
    mspAiseg = nullptr;
    getModuleImpInstance();
  }
  virtual ~HandleAiseg() { putModuleImpInstance(); }

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  HandleAiseg API.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  virtual void prepare(HandleAisegCfg const& rAisegCfg) {
    LL3();
    mpListener = rAisegCfg.pListener;
    mConfigSetting = rAisegCfg.aisegConfigSetting;
  }
  //
  virtual int32_t config(void) {
    LL3();
    return 0;
  }
  //
  virtual int32_t reConfig(
      [[maybe_unused]] HandleAisegReCfg const& rAisegReCfg) {
    LL3();
    return 0;
  }
  //
  virtual int32_t start(
      [[maybe_unused]] HandleAisegStartInfo& aiseg_start_info) {
    LL3();
    return 0;
  }
  virtual int32_t stop(
      [[maybe_unused]] aiseg_stop_info_t& aiseg_stop_info) {
    LL3();
    return 0;
  }
  //
  virtual int32_t passAi3aoBuffer(
      [[maybe_unused]] PassingAi3aData& data) {
    LL3();
    return 0;
  }
  //
  virtual int32_t queryAi3aoCrop(
      [[maybe_unused]] MRect& crop) {
    LL3();
    return 0;
  }
  //
  virtual int32_t suspend(void) {
    LL3();
    return 0;
  }
  //
  virtual int32_t resume(void) {
    LL3();
    return 0;
  }

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  _Module_Aiseg_Listener_ (IAisegListener) API.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  void notifyai3aoBufDone(
      const int64_t request_id) override {
    CAM_TRACE_F_BEGIN(LOG_LV1, "notifyai3aoBufDone", request_id);
    L_if(mpListener) mpListener->notifyai3aoBufDoneEvent(request_id);
    CAM_TRACE_F_END();
  };

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Data Member.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 protected:
  LogInfo mLog;

 private:  // the following member MUST NOT be usable/visible in derived class
  std::shared_ptr<_Module_Aiseg_> mspAiseg;
  //
  int32_t mSensorID = -1;
  //
  aiseg_config_setting_t mConfigSetting;
  aiseg_start_info_t mStartInfo;
  //
  IHandleAisegListener* mpListener = nullptr;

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
typedef HandleAiseg<Handle_Settle, Handle_Aiseg, IAisegListener>
    HandleAiseg_T;
typedef HandleAiseg<HandleAiseg_T,
                  AisegHal,
                  IAisegListener>
    HandleAiseg_HAL_T;
/******************************************************************************
 *
 ******************************************************************************/
template<>
void HandleAiseg_HAL_T::getModuleImpInstance(void);
template<>
void HandleAiseg_HAL_T::putModuleImpInstance(void);
template<>
int32_t HandleAiseg_HAL_T::config(void);
template<>
int32_t HandleAiseg_HAL_T::reConfig(HandleAisegReCfg const& rAisegReCfg);
template<>
int32_t HandleAiseg_HAL_T::start(
    HandleAisegStartInfo& aiseg_start_info);
template<>
int32_t HandleAiseg_HAL_T::stop(aiseg_stop_info_t& aiseg_stop_info);
template<>
int32_t HandleAiseg_HAL_T::passAi3aoBuffer(PassingAi3aData& rData);
template<>
int32_t HandleAiseg_HAL_T::queryAi3aoCrop(MRect& crop);
template<>
int32_t HandleAiseg_HAL_T::suspend(void);
template<>
int32_t HandleAiseg_HAL_T::resume(void);

};  // namespace camctrl
};  // namespace camsys
};  // namespace NSCam

#endif  //  HW_CAMSYS_CAM_CTRL_HANDLEMODULE_HANDLEAISEG_H_
