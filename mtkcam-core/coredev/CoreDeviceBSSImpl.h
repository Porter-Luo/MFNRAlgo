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
#ifndef COREDEV_COREDEVICEBSSIMPL_H_
#define COREDEV_COREDEVICEBSSIMPL_H_

#include <CoreDeviceBase.h>
#include <mtkcam-interfaces/feature/bsscore/IBssCore.h>
#include <mtkcam-interfaces/utils/sys/SensorProvider.h>

#include <memory>
#include <mutex>
#include <vector>

using BSScore::BssRequest;
using NSCam::Utils::SensorProvider;

namespace NSCam {
namespace v3 {
namespace CoreDev {
namespace model {

class CoreDeviceBSSImpl : public CoreDeviceBase {
 public:
  virtual ~CoreDeviceBSSImpl();
  explicit CoreDeviceBSSImpl(int32_t id);

  int32_t configureCore(InternalStreamConfig const& config,
                        ConfigResult& result) override;
  int32_t processReqCore(int32_t reqNo,
                         vector<shared_ptr<RequestData>> reqs) override;
  int32_t closeCore() override;

 private:
  int processBssReq(const vector<std::shared_ptr<RequestData>>& vpRequest);

  std::shared_ptr<BSScore::IBssCore> initBssCore(
      std::shared_ptr<RequestData> req);

  vector<std::shared_ptr<IImageBuffer>> getInputBuffer(
      const vector<std::shared_ptr<RequestData>>& vpRequest);

  void releaseInputBuffer(
      const vector<std::shared_ptr<IImageBuffer>>& vpInBuffer);

  vector<std::shared_ptr<BssRequest>> prepareBssRequest(
      const vector<std::shared_ptr<RequestData>>& vpRequest,
      const vector<std::shared_ptr<IImageBuffer>>& vpInBuffer,
      MINT32& uniqueKey);

  void setCallbackData(ResultData& result, IMetadata& outMeta);

  void setFeatureMeta(
          IMetadata* pHalMeta, IMetadata* pAppMeta, MINT32& uniqueKey);

  void mapIspTuningToFeature(const int32_t& ispTuning, int64_t& feature);

 private:
  mutable std::mutex mRequestLock;
  int32_t mLogLevel = 0;
};

};      // namespace model
};      // namespace CoreDev
};      // namespace v3
};      // namespace NSCam
#endif  // COREDEV_COREDEVICEBSSIMPL_H_
