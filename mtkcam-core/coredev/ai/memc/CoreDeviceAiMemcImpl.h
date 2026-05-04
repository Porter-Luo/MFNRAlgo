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
/* MediaTek Inc. (C) 2023. All rights reserved.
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
#ifndef COREDEV_AI_MEMC_COREDEVICEAIMEMCIMPL_H_
#define COREDEV_AI_MEMC_COREDEVICEAIMEMCIMPL_H_

#include <CoreDeviceBase.h>

#include <coredev/ai/memc/AiMemcLibrary.h>
#include <coredev/ai/utils/ThreadSafeQueue.h>

#include <map>
#include <memory>
#include <string>
#include <thread>
#include <vector>

namespace NSCam {
namespace v3 {
namespace CoreDev {
namespace model {

class CoreDeviceAiMemcImpl : public CoreDeviceBase {
 public:
  virtual ~CoreDeviceAiMemcImpl();
  explicit CoreDeviceAiMemcImpl(int32_t id);

  int32_t configureCore(InternalStreamConfig const& config,
                        ConfigResult& result) override;
  int32_t processReqCore(int32_t reqNo,
                         vector<shared_ptr<RequestData>> reqs) override;
  int32_t closeCore() override;

  int32_t flushCore() override;

  void DoCallback(ResultData& result);

  uint32_t getWidth() { return mWidth; }

  uint32_t getHeight() { return mHeight; }

  uint32_t getFormat() { return mFormat; }

  void setWidth(uint32_t w) { mWidth = w; }

  void setHeight(uint32_t h) { mHeight = h; }

  void setFormat(uint32_t f) { mFormat = f; }

 private:
  std::shared_ptr<void> mAiMemc;
  uint32_t mWidth;
  uint32_t mHeight;
  uint32_t mFormat;
};

class AiMemcBase {
 public:
  virtual ~AiMemcBase();
  explicit AiMemcBase(CoreDeviceAiMemcImpl* device, std::string name);

  virtual int32_t ApplyMemc(std::vector<std::shared_ptr<RequestData>> reqs);

  int32_t Flush();

  void CreateApuHandler();

  uint32_t mWidth;
  uint32_t mHeight;
  uint32_t mFormat;

 protected:
  enum class RequestType : uint8_t {
    TYPE_UNDEFINED = 0,
    TYPE_PROCESS_REQUEST = 1,
    TYPE_CALLBACK_DIRECTLY = 2,
    TYPE_WAIT_RESPONSE = 3,
    TYPE_FLUSH = 4,
  };

  struct MetaData {
    MetaData(std::vector<std::shared_ptr<RequestData>> reqs,
             uint32_t aiMemcReqId = 0,
             bool success = true)
        : mRequests(reqs), mAiMemcReqId(aiMemcReqId), mSuccess(success) {}

    std::vector<std::shared_ptr<RequestData>> mRequests;
    uint32_t mAiMemcReqId;
    bool mSuccess;
  };

  struct RequestMsg {
    RequestMsg(RequestType reqType, std::shared_ptr<MetaData>& data)
        : mType(reqType), mData(data) {}

    RequestType mType;
    std::shared_ptr<MetaData> mData;
  };

 private:
  enum class MemcState : uint8_t {
    STATE_INIT = 0,
    STATE_ODD_FRAME = 1,
    STATE_EVEN_FRAME = 2,
  };

 protected:
  virtual void DoInference(std::vector<std::shared_ptr<RequestData>>& newReqs);

 private:
  // Entry point for the worker thread
  void Process();
  void ProcessResult();

  void TransitionTo(MemcState newState,
                    std::vector<std::shared_ptr<RequestData>>& reqs);

  void Bypassing(std::vector<std::shared_ptr<RequestData>>& reqs, bool success);
  void DoCallback(std::shared_ptr<MetaData>& data);

  MINT64 GetSensorTimestamp(std::shared_ptr<RequestData> req);
  MINT64 GetReadoutTimestamp(std::shared_ptr<RequestData> req);

  const std::string ToString(MemcState state);

 protected:
  ThreadSafeQueue<vector<shared_ptr<RequestData>>> mRequests;
  ThreadSafeQueue<std::shared_ptr<RequestMsg>> mProcessQueue;
  std::shared_ptr<AiMemcLibrary> mAiMemcLibrary;
  void* mAiMemcHandler = nullptr;
  CoreDeviceAiMemcImpl* mDevice = nullptr;

 private:
  ThreadSafeQueue<std::shared_ptr<RequestMsg>> mRequestQueue;

  std::unique_ptr<std::thread> mWorkingThread = nullptr;
  std::unique_ptr<std::thread> mResultThread = nullptr;

  MemcState mState = MemcState::STATE_INIT;

  std::map<int, MINT64> mSensorTimestampMap;
  std::map<int, MINT64> mReadoutTimestampMap;

  // CoreDeviceAiMemcImpl* mDevice = nullptr;
  const std::string mName = "";
};

class AiMemc : public AiMemcBase {
 public:
  virtual ~AiMemc();
  explicit AiMemc(CoreDeviceAiMemcImpl* device,
                  std::string name,
                  MemcExeMode mode = MemcExeMode::Normal);
  void DoInference(std::vector<std::shared_ptr<RequestData>>& newReqs) override;

 private:
  MemcExeMode mExeMode = MemcExeMode::Normal;
};

};  // namespace model
};  // namespace CoreDev
};  // namespace v3
};  // namespace NSCam

#endif  // COREDEV_AI_MEMC_COREDEVICEAIMEMCIMPL_H_
