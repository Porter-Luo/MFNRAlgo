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

#ifndef HW_CAMSYS_CAM_CTRL_CAMCTRL_H_
#define HW_CAMSYS_CAM_CTRL_CAMCTRL_H_

#include <memory>
#include <string>

#include "./CamFlow/CamProcess.h"
#include "./Including/Unitization.h"
#include "mtkcam-core/hw/camsys/cam_ctrl/ICamCtrl.h"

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
class CamCtrlJobber : public virtual ICamCtrlJobber {
 public:
  explicit CamCtrlJobber(std::shared_ptr<CamCtrlJob> spJob);
  CamCtrlJobber();
  virtual ~CamCtrlJobber();

 public:
  int32_t id(void) override;
  int32_t assign(std::shared_ptr<CamCtrlJob> const& rspJob) override;
  std::shared_ptr<CamCtrlJob> acquireJobLock(
      std::string const& rUserStr) override;
  bool releaseJobUnlock(std::shared_ptr<CamCtrlJob>& rSpJob) override;
  bool isEmpty(void) override;
  bool isInUse(std::string const& rUserStr) override;
  std::string const& getUser(void) override;

 private:
  std::shared_ptr<CamCtrlJob> mspJob;
  // only one user (this CamCtrlJobber) holds this CamCtrlJob
  const int32_t mRefCntAsLocking = 1;
  std::string mUserName;
  mutable std::mutex mLock;
};

/******************************************************************************
 *
 ******************************************************************************/
class CamCtrl : public virtual ICamCtrl {
 public:
  CamCtrl() { LL("[CTOR]"); }
  virtual ~CamCtrl() { LL("[DTOR]"); }

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  ICamCtrl API.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  void open(CamCtrlParam const& rParam) override;
  void close(void) override;
  //
  int32_t init(CamCtrlInit const& rInit) override;
  void uninit(void) override;
  //
  void prestart(CamCtrlPreStart const& rPreStart) override;
  int32_t config(CamCtrlCfg const& rCfg) override;
  //
  int32_t start(CamCtrlStart const& rStart) override;
  void stop(CamCtrlStop const& rStop) override;
  int32_t startStream(CamCtrlStart const& rStart) override;
  void stopStream(CamCtrlStop const& rStop) override;
  //
  bool preEnQ(std::shared_ptr<ICamCtrlJobber>& rspJobber) override;
  bool tryEnQ(std::shared_ptr<ICamCtrlJobber>& rspJobber) override;
  //
  bool available(void) override;
  //
  int32_t doInitPad(void) override;
  //
  void resumePeripheral(void) override;

  void waitPeripheralDone(void) override;
  void setAgent(std::shared_ptr<
                NSCam::camsys::camcoordinator::ICamCoordinatorAgent> const&
                    rspAgent) override;
  int32_t sendFrameInfo(int32_t const sensorId, uint32_t const frameNo,
                   IMetadata& appMeta, IMetadata& halMeta) override {
      return mspCamAgent->sendMwFrameNo(sensorId, frameNo, appMeta, halMeta);
  }
  bool acquireNextRequest(uint32_t const sensorId,
                          uint32_t const frameNo) override {
      return mspCamAgent->isNeedReturnOK(sensorId, frameNo);
  }
  void waitResumeOK(uint32_t const sensorId,
                    uint32_t const frameNo) override {
      auto pTB = CAM_ULOG_TIMEBOMB_VERBOSE_CREATE(
            Utils::ULog::MOD_P1NODE_BASIC,
            "Camcoordinator",
            1000, 3000, 3000,
            "isResumeOK timeout");
      return mspCamAgent->isResumeOK(sensorId, frameNo);
  }
  int32_t notifyDrop(
        NSCam::camsys::camcoordinator::SyncResultInputParams const& input)
        override {
      return mspCamAgent->notifyDrop(input);
  }
  void preFlush(int32_t const sensorId) override {
    return mspCamAgent->preFlush(sensorId);
  }

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Function Member.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 protected:
  // uint32_t type(void) { return mType; }  // return ICamCtrl::TYPE

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Data Member.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 protected:
  int32_t mOpenId = -1;
  uint32_t mMode = static_cast<uint32_t>(CAM_CTRL_MODE_NORMAL);
  uint32_t mType = static_cast<uint32_t>(CAM_CTRL_TYPE_COMMON);
  uint32_t mExSet = static_cast<uint32_t>(CAM_CTRL_TYPE_EX_DEFAULT);
  bool mBatchLogEn = true;
  //
  LogInfo mLog;
  //
  std::shared_ptr<NSCam::camsys::camcoordinator::ICamCoordinatorAgent>
      mspCamAgent = nullptr;
  //
  CamCtrlParam mParam;
  CamCtrlInit mInit;
  CamCtrlCfg mCfg;
  CamCtrlPreStart mPreStart;
  //
 private:
  mutable std::mutex mOpLock;
  bool mInited = false;
  //
  std::shared_ptr<CamProcess> mspCamProc;
};

};  // namespace camctrl
};  // namespace camsys
};  // namespace NSCam

#endif  //  HW_CAMSYS_CAM_CTRL_CAMCTRL_H_
