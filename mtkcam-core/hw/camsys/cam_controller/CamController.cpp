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

#define LOG_TAG "MtkCam/CamController"

#include "hw/camsys/cam_controller/CamController.h"

#include <memory>

#include "hw/camsys/cam_coordinator/CamCoordinatorImp.h"
#include "mtkcam-interfaces/hw/camsys/cam_coordinator/ICamCoordinator.h"

using NSCam::camsys::camcoordinator::P1ConfigureParams;

namespace NSCam {
namespace camsys {
namespace camctrl {

// static
std::shared_ptr<ICamController> ICamController::createInstance() {
  return std::make_shared<CamController>();
}

// static
camcoordinator::AgentKey_T ICamController::registerForAgentKey(
    const camcoordinator::AgentParams& agentParams) {
  return camcoordinator::ICamCoordinator::getInstance()->registerForAgentKey(
      agentParams);
}

CamController::CamController() : mpCamCtrl(ICamCtrl::createInstance()) {}

CamController::~CamController() {
  if (mAgentKey != 0) {
    camcoordinator::ICamCoordinator::getInstance()->unregisterAgentKey(
        mAgentKey);
  }
}

void CamController::open(CamCtrlParam const& rParam) {
  return mpCamCtrl->open(rParam);
}

void CamController::close(void) {
  return mpCamCtrl->close();
}

int32_t CamController::init(CamCtrlInit const& rInit) {
  return mpCamCtrl->init(rInit);
}

void CamController::uninit(void) {
  return mpCamCtrl->uninit();
}

void CamController::prestart(CamCtrlPreStart const& rPreStart) {
  return mpCamCtrl->prestart(rPreStart);
}

int32_t CamController::config(CamCtrlCfg const& rCfg) {
  return mpCamCtrl->config(rCfg);
}

int32_t CamController::start(CamCtrlStart const& rStart) {
  return mpCamCtrl->start(rStart);
}

void CamController::stop(CamCtrlStop const& rStop) {
  return mpCamCtrl->stop(rStop);
}

int32_t CamController::startStream(CamCtrlStart const& rStart) {
  return mpCamCtrl->startStream(rStart);
}

void CamController::stopStream(CamCtrlStop const& rStop) {
  return mpCamCtrl->stopStream(rStop);
}

bool CamController::preEnQ(std::shared_ptr<ICamCtrlJobber>& rspJobber) {
  return mpCamCtrl->preEnQ(rspJobber);
}

bool CamController::tryEnQ(std::shared_ptr<ICamCtrlJobber>& rspJobber) {
  return mpCamCtrl->tryEnQ(rspJobber);
}

bool CamController::available(void) {
  return mpCamCtrl->available();
}

int32_t CamController::doInitPad(void) {
  return mpCamCtrl->doInitPad();
}

void CamController::resumePeripheral(void) {
  mpCamCtrl->resumePeripheral();
}

void CamController::waitPeripheralDone(void) {
  mpCamCtrl->waitPeripheralDone();
}

void CamController::setupAgent(camcoordinator::AgentKey_T agentKey) {
  std::shared_ptr<camcoordinator::ICamCoordinator> pCamCoordinator =
      camcoordinator::ICamCoordinator::getInstance();
  if (!pCamCoordinator) {
    // MY_LOGE("no pCamCoordinator !");
    return;
  }

  auto pImp = camcoordinator::CamCoordinatorImp::castFrom(pCamCoordinator);
  if (!pImp) {
    // MY_LOGE("no pImp !");
    return;
  }

  mAgentKey = agentKey;
  mpAgent = pImp->getAgent(agentKey);
  mpCamCtrl->setAgent(mpAgent);
}

}  // namespace camctrl
}  // namespace camsys
}  // namespace NSCam
