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
/* MediaTek Inc. (C) 2020. All rights reserved.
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

#ifndef COREDEV_COREDEVICECAPIMPL_H_
#define COREDEV_COREDEVICECAPIMPL_H_

#include <mtkcam-core/coredev/IFeatureSettingPolicy_ISP.h>
#include <mtkcam-core/coredev/IISPPipelineModel.h>
#include <mtkcam-interfaces/pipeline/pipeline/IPipelineContext.h>
#include <mtkcam-interfaces/pipeline/pipeline/IPipelineContextBuilder.h>
#include <iostream>
#include <memory>
#include <mutex>
#include <unordered_map>
#include <vector>
#include "CoreDeviceBase.h"
#include "ISPStreamBuffers.h"

using std::shared_ptr;
using std::vector;

namespace NSCam {
namespace v3 {
namespace CoreDev {
namespace model {

// My defined wrapper ==> .h
class CoreDeviceCapImpl
    : public CoreDeviceBase,
      public std::enable_shared_from_this<CoreDeviceCapImpl> {
 public:
  using UserConfigurationParams =
      NSCam::v3::coredev::model::UserConfigurationParams;
  using UserRequestParams = NSCam::v3::coredev::model::UserRequestParams;
  using IISPPipelineModel = NSCam::v3::coredev::model::IISPPipelineModel;
  using IISPPipelineModelCallback =
      NSCam::v3::coredev::model::IISPPipelineModelCallback;

 public:
  virtual ~CoreDeviceCapImpl();
  explicit CoreDeviceCapImpl(int32_t id);

 public:
  int32_t configureCore(InternalStreamConfig const& config,
    ConfigResult& result) override;
  int32_t processReqCore(int32_t reqNo,
                                 vector<shared_ptr<RequestData>> reqs) override;
  int32_t closeCore() override;

  int32_t flushCore() override;

 public:
  virtual int32_t convertMetaToUserConfig(
      InternalStreamConfig const& config,
      shared_ptr<UserConfigurationParams>& param);
  virtual int32_t convertReqsToUserReqs(
      vector<shared_ptr<RequestData>>& reqs,
      vector<shared_ptr<UserRequestParams>>& ppl_requests);

 private:
  auto overrideStreamConfig(shared_ptr<UserConfigurationParams>& params,
    ConfigResult& result) -> void;

 private:
  int32_t mId = 0;
  int32_t mCamId = -1;
  shared_ptr<UserConfigurationParams> mConfigParams;
  std::timed_mutex mLock;
  shared_ptr<IISPPipelineModel> mPipelineModel = nullptr;
  shared_ptr<IISPPipelineModelCallback> mPipelineCallback = nullptr;
};

class CoreDeviceCallback
    : public NSCam::v3::coredev::model::IISPPipelineModelCallback {
 public:
  using UserOnFrameUpdated = NSCam::v3::coredev::model::UserOnFrameUpdated;

 public:
  virtual ~CoreDeviceCallback();
  explicit CoreDeviceCallback(shared_ptr<CoreDeviceBase> pDevice);

 public:  ////        Operations.
  auto onFrameUpdated(UserOnFrameUpdated const& params)
      -> void override;
  auto registerReq(uint32_t const& req) -> void override;
  auto waitForReqDrained(int32_t const& operation) -> void override;

 public:
  virtual int32_t convertUserUpdateToResultData(
      UserOnFrameUpdated const& params,
      ResultData& result);

 private:
  std::weak_ptr<CoreDeviceBase> mwpDevice;
  // std::unordered_map<uint32_t, std::shared_ptr<mcam::IImageBufferHeap> >
  // mResultImageMap;
};

};  // namespace model
};  // namespace CoreDev
};  // namespace v3
};  // namespace NSCam
#endif  // COREDEV_COREDEVICECAPIMPL_H_
