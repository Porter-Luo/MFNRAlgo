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

#ifndef HW_CAMSYS_CAM_CTRL_HANDLEMODULE_HANDLEREQREG_H_
#define HW_CAMSYS_CAM_CTRL_HANDLEMODULE_HANDLEREQREG_H_

#include <memory>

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
class Handle_ReqReg {
 public:
  Handle_ReqReg() = default;
  virtual ~Handle_ReqReg() = default;
  IRequestRegulator::ID id(void) { return IRequestRegulator::ID::ID_UNKNOWN; }
  void open(void) {}
  void close(void) {}
  void init(void) {}
  void uninit(void) {}
  void start(void) {}
  void stop(void) {}
  bool config([[maybe_unused]] IRequestProcedure* pProc,
              [[maybe_unused]] intptr_t data) {
    return false;
  }
  bool config([[maybe_unused]] IRequestCondition* pCond,
              [[maybe_unused]] intptr_t data) {
    return false;
  }
};

/******************************************************************************
 *
 ******************************************************************************/
class ReqRegCfg final {
 public:
  ReqRegCfg() = default;
  ~ReqRegCfg() = default;

 public:
  IRequestProcedure* mpProc = nullptr;
  intptr_t mDataProc = 0;
  IRequestCondition* mpCond = nullptr;
  intptr_t mDataCond = 0;
};

/******************************************************************************
 *
 ******************************************************************************/
template <class _Base_, class _Module_REQREG_>
class HandleReqReg : public virtual _Base_ {
 public:
  HandleReqReg() = default;
  HandleReqReg(const char* str, LogInfo const& rLog,
               IRequestRegulator::ID id, int32_t sensorID) {
    HANDLE_SETUP(rLog, str, "CAMSYS=RequestRegulator");
    mID = id;
    mSensorID = sensorID;
    mspReqReg.reset();
    getModuleImpInstance();
  }
  virtual ~HandleReqReg() { putModuleImpInstance(); }

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  HandleReqReg API.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  virtual IRequestRegulator::ID id(void) {
    if (mspReqReg)
      return mspReqReg->id();
    return IRequestRegulator::ID::ID_UNKNOWN;
  }
  //
  virtual void open(void) {
    HANDLE_GATE_OUT(Handle_Settle::kTbKeyOff, Handle_Settle::kTbMsFun>>1,
                    Handle_Settle::kTbMsFun,
                    "ReqReg::open", 0, Handle_Settle::kTraceLevel);
    L_if(mspReqReg) mspReqReg->open();
    HANDLE_GATE_RET();
  }
  virtual void close(void) {
    HANDLE_GATE_OUT(Handle_Settle::kTbKeyOff, Handle_Settle::kTbMsFun>>1,
                    Handle_Settle::kTbMsFun,
                    "ReqReg::close", 0, Handle_Settle::kTraceLevel);
    L_if(mspReqReg) mspReqReg->close();
    HANDLE_GATE_RET();
  }
  //
  virtual void init(void) {
    HANDLE_GATE_OUT(Handle_Settle::kTbKeyOff, Handle_Settle::kTbMsFun>>1,
                    Handle_Settle::kTbMsFun,
                    "ReqReg::init", 0, Handle_Settle::kTraceLevel);
    L_if(mspReqReg) mspReqReg->init();
    HANDLE_GATE_RET();
  }
  virtual void uninit(void) {
    HANDLE_GATE_OUT(Handle_Settle::kTbKeyOff, Handle_Settle::kTbMsFun>>1,
                    Handle_Settle::kTbMsFun,
                    "ReqReg::uninit", 0, Handle_Settle::kTraceLevel);
    L_if(mspReqReg) mspReqReg->uninit();
    HANDLE_GATE_RET();
  }
  //
  virtual bool config(std::shared_ptr<ReqRegCfg> const& rspCfg) {
    bool res = false;
    U_if(!mspReqReg || !rspCfg) return res;
    //
    HANDLE_GATE_OUT(Handle_Settle::kTbKeyOff, Handle_Settle::kTbMsFun>>1,
                    Handle_Settle::kTbMsFun,
                    "ReqReg::config_p", 0, Handle_Settle::kTraceLevel);
    L_if(rspCfg->mpProc) res =
        mspReqReg->config(rspCfg->mpProc, rspCfg->mDataProc);
    HANDLE_GATE_RET();
    if (res == false) {
      MY_LOGW("RequestRegulator::config_IRequestProcedure return %d", res);
      return res;
    }
    //
    HANDLE_GATE_OUT(Handle_Settle::kTbKeyOff, Handle_Settle::kTbMsFun>>1,
                    Handle_Settle::kTbMsFun,
                    "ReqReg::config_c", 0, Handle_Settle::kTraceLevel);
    L_if(rspCfg->mpCond) res =
        mspReqReg->config(rspCfg->mpCond, rspCfg->mDataCond);
    HANDLE_GATE_RET();
    if (res == false) {
      MY_LOGW("RequestRegulator::config_IRequestCondition return %d", res);
      return res;
    }
    return true;
  }
  //
  virtual void start(void) {
    HANDLE_GATE_OUT(Handle_Settle::kTbKeyOff, Handle_Settle::kTbMsFun>>1,
                    Handle_Settle::kTbMsFun,
                    "ReqReg::start", 0, Handle_Settle::kTraceLevel);
    L_if(mspReqReg) mspReqReg->start();
    HANDLE_GATE_RET();
  }
  virtual void stop(void) {
    HANDLE_GATE_OUT(Handle_Settle::kTbKeyDef, Handle_Settle::kTbMsStopFun>>1,
                    Handle_Settle::kTbMsStopFun,
                    "ReqReg::stop", 0, Handle_Settle::kTraceLevel);
    L_if(mspReqReg) mspReqReg->stop();
    HANDLE_GATE_RET();
  }
  virtual void resume(void) {
    LL3();
  }
  //
  virtual void enrollRequest([[maybe_unused]] jobid_t const& ReqId,
                             [[maybe_unused]] intptr_t data = 0) {
    LL3();
  }
  virtual void informReady([[maybe_unused]] jobid_t const& ReqId,
                           [[maybe_unused]] intptr_t data = 0) {
    LL3();
  }
  virtual void informCount([[maybe_unused]] int64_t const& count) { LL3(); }
  //
  virtual bool available(void) {
    LL3();
    return false;
  }
  //
  virtual void signal(
      [[maybe_unused]] std::unique_ptr<IEvtListener::Msg>&& msg) { LL3(); }

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Data Member.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 protected:
  LogInfo mLog;

 private:  // the following member MUST NOT be usable/visible in derived class
  std::shared_ptr<_Module_REQREG_> mspReqReg = nullptr;
  IRequestRegulator::ID mID = IRequestRegulator::ID::ID_UNKNOWN;
  int32_t mSensorID = -1;

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Function Member. (Specific Operation) (Individually Implementation)
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 private:  // the following member MUST NOT be usable/visible in derived class
  virtual void getModuleImpInstance(void) {}
  virtual void putModuleImpInstance(void) {}
};

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

/******************************************************************************
 *
 ******************************************************************************/
typedef HandleReqReg<Handle_Settle, Handle_ReqReg> HandleReqReg_T;
typedef HandleReqReg<HandleReqReg_T, IRequestRegulator> HandleReqReg_EXT_T;
/******************************************************************************
 *
 ******************************************************************************/
template <>
void HandleReqReg_EXT_T::getModuleImpInstance(void);
template <>
void HandleReqReg_EXT_T::putModuleImpInstance(void);
template <>
void HandleReqReg_EXT_T::enrollRequest(jobid_t const& ReqId, intptr_t data);
template <>
void HandleReqReg_EXT_T::informReady(jobid_t const& ReqId, intptr_t data);
template <>
void HandleReqReg_EXT_T::informCount(int64_t const& count);
template <>
bool HandleReqReg_EXT_T::available(void);
template <>
void HandleReqReg_EXT_T::signal(std::unique_ptr<IEvtListener::Msg>&& msg);
template <>
void HandleReqReg_EXT_T::resume(void);

};  // namespace camctrl
};  // namespace camsys
};  // namespace NSCam

#endif  //  HW_CAMSYS_CAM_CTRL_HANDLEMODULE_HANDLEREQREG_H_
