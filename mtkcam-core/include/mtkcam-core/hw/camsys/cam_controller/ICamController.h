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

#ifndef INCLUDE_MTKCAM_CORE_HW_CAMSYS_CAM_CONTROLLER_ICAMCONTROLLER_H_
#define INCLUDE_MTKCAM_CORE_HW_CAMSYS_CAM_CONTROLLER_ICAMCONTROLLER_H_

#include <memory>

#include "mtkcam-core/hw/camsys/cam_ctrl/ICamCtrl.h"
#include "mtkcam-interfaces/hw/camsys/cam_coordinator/types.h"

namespace NSCam {
namespace camsys {
namespace camctrl {

class ICamController : protected ICamCtrl {
 public:
  virtual ~ICamController() = default;
  virtual void setupAgent(camcoordinator::AgentKey_T agentKey) = 0;
  virtual camcoordinator::AgentKey_T getAgentKey() const = 0;

  using ICamCtrl::open;
  using ICamCtrl::close;
  using ICamCtrl::init;
  using ICamCtrl::uninit;
  using ICamCtrl::prestart;
  using ICamCtrl::config;
  using ICamCtrl::start;
  using ICamCtrl::stop;
  using ICamCtrl::startStream;
  using ICamCtrl::stopStream;
  using ICamCtrl::preEnQ;
  using ICamCtrl::tryEnQ;
  using ICamCtrl::available;
  using ICamCtrl::doInitPad;
  using ICamCtrl::sendFrameInfo;
  using ICamCtrl::acquireNextRequest;
  using ICamCtrl::waitResumeOK;
  using ICamCtrl::notifyDrop;
  using ICamCtrl::resumePeripheral;
  using ICamCtrl::waitPeripheralDone;
  using ICamCtrl::preFlush;

 private:
  void setAgent(
      const std::shared_ptr<
        NSCam::camsys::camcoordinator::ICamCoordinatorAgent>&) override {}

 public:
  static std::shared_ptr<ICamController> createInstance();
  static camcoordinator::AgentKey_T registerForAgentKey(
      const camcoordinator::AgentParams&);
};

}  // namespace camctrl
}  // namespace camsys
}  // namespace NSCam

#endif  // INCLUDE_MTKCAM_CORE_HW_CAMSYS_CAM_CONTROLLER_ICAMCONTROLLER_H_
