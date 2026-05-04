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

#include "../../../../hw/camsys/cam_ctrl/HandleModule/HandleReqReg.h"

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
namespace NSCam {
namespace camsys {
namespace camctrl {

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
// HandleReqReg_EXT_T
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

/******************************************************************************
 *
 ******************************************************************************/
template <>
void HandleReqReg_EXT_T::getModuleImpInstance(void) {
  if (mspReqReg)
    mspReqReg.reset();
  mspReqReg = IRequestRegulator::createInstance(mID, mSensorID);
  LL1("[CAM_HANDLE][getInstance-ReqReg] %d", mID);
}

/******************************************************************************
 *
 ******************************************************************************/
template <>
void HandleReqReg_EXT_T::putModuleImpInstance(void) {
  if (mspReqReg)
    mspReqReg.reset();
  LL1("[CAM_HANDLE][putInstance-ReqReg]");
}

/******************************************************************************
 *
 ******************************************************************************/
template <>
void HandleReqReg_EXT_T::enrollRequest(jobid_t const& ReqId, intptr_t data) {
  U_if(!mspReqReg) return;
  LL3("[CAM_HANDLE][ReqReg::enrollRequest]" JID_STR, JID_NUM(ReqId));
  HANDLE_GATE_OUT(kTbKeyOff, kTbMsReq>>1,
        kTbMsReq, "ReqReg::enrollRequest", ReqId,
        mbTraceDebug);
  mspReqReg->enrollRequest(ReqId, data);
  HANDLE_GATE_RET();
}

/******************************************************************************
 *
 ******************************************************************************/
template <>
void HandleReqReg_EXT_T::informReady(jobid_t const& ReqId, intptr_t data) {
  U_if(!mspReqReg) return;
  LL3("[CAM_HANDLE][ReqReg::informReady]" JID_STR, JID_NUM(ReqId));
  HANDLE_GATE_OUT(kTbKeyOff, kTbMsReq>>1,
          kTbMsReq, "ReqReg::informReady", ReqId,
          kTraceLevel);
  mspReqReg->informReady(ReqId, data);
  HANDLE_GATE_RET();
}

/******************************************************************************
 *
 ******************************************************************************/
template <>
void HandleReqReg_EXT_T::informCount(int64_t const& count) {
  U_if(!mspReqReg) return;
  LL3("[CAM_HANDLE][ReqReg::informCount] count(%" PRId64 ")", count);
  HANDLE_GATE_OUT(kTbKeyOff, kTbMsReq>>1,
          kTbMsReq, "ReqReg::informCount", count,
          mbTraceDebug);
  mspReqReg->informCount(count);
  HANDLE_GATE_RET();
}

/******************************************************************************
 *
 ******************************************************************************/
template <>
bool HandleReqReg_EXT_T::available(void) {
  U_if(!mspReqReg) return false;
  bool ret = false;
  HANDLE_GATE_OUT(kTbKeyOff, kTbMsReq>>1,
      kTbMsReq, "ReqReg::available", 0, mbTraceDebug);
  ret = mspReqReg->available();
  HANDLE_GATE_RET();
  LL3("[CAM_HANDLE][available-ReqReg] ret:%d", ret);
  return ret;
}

/******************************************************************************
 *
 ******************************************************************************/
template <>
void HandleReqReg_EXT_T::signal(std::unique_ptr<IEvtListener::Msg>&& msg) {
  U_if(!mspReqReg) return;
  LL3("[CAM_HANDLE][ReqReg::signal]");
  HANDLE_GATE_OUT(kTbKeyOff, kTbMsReq>>1,
      kTbMsReq, "ReqReg::signal", 0, kTraceLevel);
  mspReqReg->signal(std::move(msg));
  HANDLE_GATE_RET();
}

/******************************************************************************
 *
 ******************************************************************************/
template <>
void HandleReqReg_EXT_T::resume(void) {
  U_if(!mspReqReg) return;
  LL3("[CAM_HANDLE][ReqReg::resume]");
  HANDLE_GATE_OUT(kTbKeyOff, kTbMsReq>>1,
      kTbMsReq, "ReqReg::resume", 0, kTraceLevel);
  mspReqReg->resume();
  HANDLE_GATE_RET();
}

};  // namespace camctrl
};  // namespace camsys
};  // namespace NSCam
