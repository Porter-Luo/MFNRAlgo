/* Copyright Statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein
 * is confidential and proprietary to MediaTek Inc. and/or its licensors.
 * Without the prior written permission of MediaTek inc. and/or its licensors,
 * any reproduction, modification, use or disclosure of MediaTek Software,
 * and information contained herein, in whole or in part, shall be strictly
 * prohibited.
 */
/* MediaTek Inc. (C) 2010. All rights reserved.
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

/********************************************************************************************
 *     LEGAL DISCLAIMER
 *
 *     (Header of MediaTek Software/Firmware Release or Documentation)
 *
 *     BY OPENING OR USING THIS FILE, BUYER HEREBY UNEQUIVOCALLY ACKNOWLEDGES
AND AGREES
 *     THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK SOFTWARE")
RECEIVED
 *     FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO BUYER ON AN
"AS-IS" BASIS
 *     ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL WARRANTIES, EXPRESS OR
IMPLIED,
 *     INCLUDING BUT NOT LIMITED TO THE IMPLIED WARRANTIES OF MERCHANTABILITY,
FITNESS FOR
 *     A PARTICULAR PURPOSE OR NONINFRINGEMENT. NEITHER DOES MEDIATEK PROVIDE
ANY WARRANTY
 *     WHATSOEVER WITH RESPECT TO THE SOFTWARE OF ANY THIRD PARTY WHICH MAY BE
USED BY,
 *     INCORPORATED IN, OR SUPPLIED WITH THE MEDIATEK SOFTWARE, AND BUYER AGREES
TO LOOK
 *     ONLY TO SUCH THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO.
MEDIATEK SHALL ALSO
 *     NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE RELEASES MADE TO BUYER'S
SPECIFICATION
 *     OR TO CONFORM TO A PARTICULAR STANDARD OR OPEN FORUM.
 *
 *     BUYER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND CUMULATIVE
LIABILITY WITH
 *     RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER WILL BE, AT
MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT ISSUE, OR
REFUND ANY SOFTWARE LICENSE
 *     FEES OR SERVICE CHARGE PAID BY BUYER TO MEDIATEK FOR SUCH MEDIATEK
SOFTWARE AT ISSUE.
 *
 *     THE TRANSACTION CONTEMPLATED HEREUNDER SHALL BE CONSTRUED IN ACCORDANCE
WITH THE LAWS
 *     OF THE STATE OF CALIFORNIA, USA, EXCLUDING ITS CONFLICT OF LAWS
PRINCIPLES.
 ************************************************************************************************/
#ifndef INCLUDE_MTKCAM_CORE_HW_CAMSYS_REQUEST_REGULATOR_IREQUESTREGULATOR_H_
#define INCLUDE_MTKCAM_CORE_HW_CAMSYS_REQUEST_REGULATOR_IREQUESTREGULATOR_H_

#include <stdint.h>
#include <memory>
#include <string>
#include <vector>
#include "mtkcam-core/hw/camsys/cam_ctrl/ICamCtrl.h"

/******************************************************************************
 *
 ******************************************************************************/
class IRequestCondition {
 public:
  virtual ~IRequestCondition() = default;

 public:
  virtual bool availableForNextRequest(void) = 0;
  virtual bool isNeedUserPadding(uint64_t request_id) = 0;
  virtual void notifyEnQRequestId(uint64_t request_id) = 0;
  virtual void queryScenario(int32_t& scenario,
                             std::vector<uint8_t>* const v_scen_param_buf) = 0;
  virtual std::string getDebugInfo() = 0;
};

/******************************************************************************
 *
 ******************************************************************************/
class IRequestProcedure {
 public:
  class IEvtListener {
   public:
    enum ID : int32_t {
      ID_UNKNOWN = 0,
      //
      ID_SOF,
      ID_DUE,
    };

    enum MSG : int64_t {
      MSG_EXIT = ((int64_t)(-1)),
    };

    class MsgRes {
     public:
      struct Sof {
        bool Done = false;     // true: done; false: the return by signal()
        int64_t Response = 0;  // the message from signal()
        int32_t SofIdx = 0;
        int32_t ProcessingNum = 0;
      };

      struct Due {
        bool Done = false;     // true: done; false: the return by signal()
        int64_t Response = 0;  // the message from signal()
      };

     public:
      MsgRes() : id(ID_UNKNOWN) {}

     public:
      enum ID id = ID_UNKNOWN;
      union {
        Sof sof;
        Due due;
      };
    };

   public:
    virtual ~IEvtListener() = default;

   public:
    virtual MsgRes wait(void) = 0;
    virtual void signal(int64_t message) = 0;
  };

 public:
  virtual ~IRequestProcedure() = default;

 public:
  virtual void cueFrameStart(bool isAvailableForNextReq) = 0;
  virtual bool hintForEnQ(
      int64_t const& ReqId,
      int32_t const& sofIdx,
      int64_t const& idWhoGenPad,
      int64_t& resId,
      bool isTryAlt,
      bool onReady) = 0;  // return EnQ result (actually/really EnQed ReqId)
  virtual IEvtListener* createEvtListener(IEvtListener::ID id) = 0;
  virtual void destroyEvtListener(IEvtListener* pEvtListener) = 0;
};

/******************************************************************************
 *
 ******************************************************************************/
class IRequestRegulator : public NSCam::camsys::camctrl::IEvtListener {
 public:
  enum ID {
    ID_UNKNOWN = 0,
    ID_STT_ON_DEMAND,
    ID_CONTINUOUS_STT,
    ID_IMAGE_ON_DEMAND,  // STT is not continually required
  };

 public:
  enum CMD {
    CMD_UNKNOWN = 0,
    CMD_DUMP,
  };

 protected:
  IRequestRegulator() = default;

 public:
  virtual ~IRequestRegulator() = default;

 public:
  virtual IRequestRegulator::ID id(void) = 0;
  //
  virtual void open(void) = 0;
  virtual void close(void) = 0;
  //
  virtual void init(void) = 0;
  virtual void uninit(void) = 0;
  //
  virtual bool config(IRequestProcedure* pProc, intptr_t data = 0) = 0;
  virtual bool config(IRequestCondition* pCond, intptr_t data = 0) = 0;
  //
  virtual void start(void) = 0;
  virtual void stop(void) = 0;
  //
  virtual void resume(void) = 0;
  //
  virtual void enrollRequest(int64_t const& ReqId, intptr_t data = 0) = 0;
  virtual void informReady(int64_t const& ReqId, intptr_t data = 0) = 0;
  virtual void informCount(int32_t count) = 0;
  /**
   * @brief for CamCtrl to notify rergulator abandon mode
   * @param
   * @return
   */
  virtual void notifyAbandon(void) = 0;
  //
  virtual bool available(void) = 0;
//
#if 0
    virtual bool        sendCmd(IRequestRegulator::CMD const cmd,
                            intptr_t arg1 = 0, intptr_t arg2 = 0,
                            intptr_t arg3 = 0, intptr_t arg4 = 0) = 0;
#endif

 public:
  static std::shared_ptr<IRequestRegulator> createInstance(
      IRequestRegulator::ID id, int32_t sensor_id);
};

#endif  // INCLUDE_MTKCAM_CORE_HW_CAMSYS_REQUEST_REGULATOR_IREQUESTREGULATOR_H_
