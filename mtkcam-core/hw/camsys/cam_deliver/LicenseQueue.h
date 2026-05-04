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
 * MediaTek Inc. (C) 2021. All rights reserved.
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

#ifndef HW_CAMSYS_CAM_DELIVER_LICENSEQUEUE_H_
#define HW_CAMSYS_CAM_DELIVER_LICENSEQUEUE_H_
//
#include <map>
#include <mutex>
#include <memory>
#include <set>
#include <unordered_map>
#include <vector>
//
#include "mtkcam-core/hw/camsys/pipe_mgr/isp7/IPipeMgr.h"
//
using NSCam::camsys::pipemgr::isp7::IRequestLicense;
using NSCam::camsys::pipemgr::isp7::IPipeMgr;
/******************************************************************************
 *
 ******************************************************************************/
namespace NSCam {
namespace camsys {
namespace camcoordinator {

class LicenseQueue {
 public:
  explicit LicenseQueue(const int32_t logLevel);
  virtual ~LicenseQueue();

 public:
  auto pushLicense(
      const uint32_t sensorId,
      const uint32_t frameNo,
      std::unique_ptr<IRequestLicense> pLicense)
  -> void;

  auto popLicenseLocked(
      const uint32_t sensorId,
      const uint32_t frameNo)
  -> std::unique_ptr<IRequestLicense>;

  auto changeFramesFD(
      const std::set<uint32_t> vFrameNo)
  -> int32_t;

  auto releaseLicense(
      const uint32_t sensorId,
      const uint32_t frameNo)
  -> void;

  auto clear()
  -> void;

 private:
  auto isLicenseExist(
      const SensorId_T sensorId,
      const uint32_t frameNo)
  -> bool;

  auto popLicense(
      const uint32_t sensorId,
      const uint32_t frameNo)
  -> std::unique_ptr<IRequestLicense>;

  auto releaseLicense(
      std::unique_ptr<IRequestLicense> pLicense)
  -> void;

  std::mutex mLock;
  std::shared_ptr<IPipeMgr> mpPipeMgr;
  // <frameNo, <sensorId, license>>
  std::map<uint32_t, SensorMap<std::unique_ptr<IRequestLicense>>> mQueue;

 private:
  int32_t mLogLevel = 0;
};
}  // namespace camcoordinator
}  // namespace camsys
}  // namespace NSCam
/******************************************************************************
 *
 ******************************************************************************/

#endif  // HW_CAMSYS_CAM_DELIVER_LICENSEQUEUE_H_
