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
/* MediaTek Inc. (C) 2021. All rights reserved.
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

#ifndef FEATURE_SENSORCONTROL_SYNCFOVMGR_H_
#define FEATURE_SENSORCONTROL_SYNCFOVMGR_H_
//
//
#include <memory>
#include <string>
#include <vector>

#include "pipeline/hwnode/MyUtils.h"
#include "SyncFovAlign.h"
#include "mtkcam-interfaces/aaahal/aaa_hal_ctrl/ISync3AData.h"
#include "mtkcam-interfaces/feature/sensorcontrol/ISyncFovMgr.h"
//
#include "mtkcam-core/thirdparty/customer/customer_fov_sync_data.h"
#include "mtkcam-interfaces/utils/hw/IGenericContainer.h"
/******************************************************************************
 *
 ******************************************************************************/
namespace NSCam {
namespace sensorcontrol {

class SyncFovMgr : public ISyncFovMgr {
  using fov_align_resultT = mtk::hal3a::fov_align_result;
  using Customer_FOV_Sync_Data = NSCam::v3::Customer_FOV_Sync_Data;

 public:
  SyncFovMgr();
  ~SyncFovMgr();

 public:
  auto queryFovAlign(
      SyncFovMgrConfigParams const& input,
      std::shared_ptr<PhysicalCropControlInfo> pPhysicalCropControlInfo)
      -> bool override;

  // config custom ROI
  auto configCustROI(CustFovConfig const& input) -> bool override;

  auto configSensorInfo(std::vector<int32_t> const& sensorIdList,
                        CameraInfoMapT const& vCameraInfos,
                        SensorMap<MRect> const& vActiveArrayRegion,
                        SensorMap<MSize> const& vSensorSize) -> bool override;

  auto configAfInfo(float afDistance) -> bool override;

 private:
  auto convertToTgDomain(
                      int32_t sensorId,
                      MRect const &srcRect,
                      MRect &dstRect) -> bool;

  auto getCustROI(cust_sync_fov_result& fovResult) -> bool;

 private:
  std::mutex mLock;

  std::string const mInstanceName;

  bool fIsUseCustomROI;
  float fAfDistance;  // MTK_LENS_FOCUS_DISTANCE
  uint32_t fSlaveStartStreamingReqNo;
  bool fIsSlaveStreaming;

  std::vector<int32_t> vSensorId;
  SensorMap<MSize> smSensorSize;  // pSensorControlInfo.mSensorFullSize.w/h
  SensorMap<float> smSensorFOV_H;

  std::vector<CustFovConfig> vCustFOV;
  std::shared_ptr<Customer_FOV_Sync_Data> pCustFov;
  std::shared_ptr<cust_sync_fov_result> pCustFovInfo;
  // transform active domain to sensor domain
  SensorMap<NSCam::v3::simpleTransform> mvSimpleTransform;
  SensorMap<MRect> mvActiveArrayRegion;
  SensorMap<MSize> mvSensorSize;

  // generic container: read fov sync data
  std::shared_ptr<NSCam::IGenericContainer<
      std::shared_ptr<Customer_FOV_Sync_Data>>::Reader>
      mpCustFovReader;

  std::shared_ptr<NSCam::IGenericContainer<
      std::shared_ptr<SyncFovMgr3AData>>::Reader>
      mpSyncFov3AReader;
};

};      // namespace sensorcontrol
};      // namespace NSCam
#endif  // FEATURE_SENSORCONTROL_SYNCFOVMGR_H_
