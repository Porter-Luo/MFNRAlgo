/*
 * Copyright (C) 2021 MediaTek Inc.
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *      http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

#ifndef HW_CAMSYS_PIPE_MGR_ISP7SP_INCLUDE_INTERNAL_MTKCAM_CORE_HW_CAMSYS_PIPE_MGR_ISP7SP_REQUESTLICENSE_H_
#define HW_CAMSYS_PIPE_MGR_ISP7SP_INCLUDE_INTERNAL_MTKCAM_CORE_HW_CAMSYS_PIPE_MGR_ISP7SP_REQUESTLICENSE_H_

#include <mtkcam-core/hw/camsys/pipe_mgr/isp7/IRequestLicense.h>
#include <mtkcam-interfaces/utils/sys/FileDescriptor.h>

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <memory>
#include <mutex>
#include <utility>
#include <list>

namespace NSCam {
namespace camsys {
namespace pipemgr {
namespace isp7 {

class RequestLicense final : public virtual IRequestLicense {
 public:
  RequestLicense() = delete;
  explicit RequestLicense(int32_t reqFd);

  class UserInfo final {
   public:
    explicit UserInfo(int32_t reqFd) : mRequestFd{reqFd}, mUserCnt{1} {};
    explicit UserInfo(::NSCam::utils::sys::FileDescriptor&& reqFd)
      : mRequestFd(std::move(reqFd)), mUserCnt{1} {};

    // disallow copyable constructor and assignment operator
    UserInfo(const UserInfo& rhs) = delete;
    UserInfo& operator=(const UserInfo& rhs) = delete;

    void wait();
    void done();

    // @return A positive value that indicates the amount of users holding
    // the same RequestLicense.
    int32_t getCnt() const;
    // increment the user count by 1 and return it.
    // @return A value greater than 1 is returned that indicates the amount
    // of users holding the same RequestLicense.
    int32_t incCnt();
    // decrement the user count by 1 and then return the pre-decrement one
    // @return return true if there is no any user hodling this RequestLicense.
    // Otherwise return false.
    bool decCnt();
    // a convenience method to check whether there exist user(s) holding
    // the same RequestLicense.
    // @return return true if there exist user hodling this RequestLicense.
    // Otherwise return false.
    bool hasUser() const;
    // raise the requestEnqueued flag of the request file descriptor.
    // and record which sensorId/UId has enqueued
    void raiseRequestEnqueued(int32_t id);
    // a convenience method to check whether the requst file descriptor
    // is enqueued or not.
    // @return return true if the request file descriptor is enqueued.
    // Otherwise return false.
    bool requestEnqueued() const;

    auto& getEnqueIdList() const {
      // std::lock_guard<std::mutex> _l(mEnqueIdLock);
      return mEnqueIdList;
    }

    inline int32_t getFD() const {
      std::lock_guard<std::mutex> _l(mRequestFdLock);
      return mRequestFd.get();
    }

    inline uint64_t getFDTag() const {
      std::lock_guard<std::mutex> _l(mRequestFdLock);
      return mRequestFd.myTag();
    }

    inline void releaseFD() {
      std::lock_guard<std::mutex> _l(mRequestFdLock);
      mRequestFd.release();
    }
    // decrement the enque count by 1.
    // @return return true if it is the last user try to reinit or close.
    // Otherwise return false.
    bool decEnqueCnt() {
      return (--mEnqueCnt) <= 0;
    }

    void recordTimePoint() {
      timePoint_ = std::chrono::steady_clock::now();
    }

    auto getTimePoint() const {
      return timePoint_;
    }

   private:
    mutable std::mutex mRequestFdLock;
    ::NSCam::utils::sys::FileDescriptor mRequestFd;

    std::atomic_bool mHasEnqued { false };

    // initial value is set to 1,
    // increment by 1 per RequestLicense's duplication and
    // decrement by 1 per RequestLicense's release.
    std::atomic_int32_t mUserCnt;

    mutable std::mutex mSyncLock;
    std::condition_variable mSyncCond;

    // initial value is set to 0,
    // increment by 1 per sensor enqued
    // decrement by 1 per RequestLicense's recycle.
    std::atomic_int32_t mEnqueCnt {0};

    // a recording list of enqued-sensorId along with this file descriptor
    // currently mEnqueIdList is protected by infoSetLock_. No need mEnqueIdLock
    // mutable std::mutex mEnqueIdLock;
    std::list<int32_t> mEnqueIdList;

    // a timepoint when this requestFd raised enqueued or sent to kernel
    // timePoint_ is protected by infoSetLock_/releasedInfoSetLock_ in RLM.
    std::chrono::time_point<std::chrono::steady_clock> timePoint_;
  };  // class UserInfo

  explicit RequestLicense(
    const std::shared_ptr<RequestLicense::UserInfo>& userInfo);
  explicit RequestLicense(
    std::shared_ptr<RequestLicense::UserInfo>&& userInfo);

  // RequestLicenseMgr invalidates the RequestLicense instance after
  // releasing it.
  void invalidate();
  int32_t getFD() override;

  void onRequestRelease() override;
  void registerListener(std::weak_ptr<ILicenseCallBack> listener,
                        uint64_t userData) override;

 private:
  mutable std::mutex mUserInfoLock;
  std::shared_ptr<RequestLicense::UserInfo> mUserInfo;
  std::weak_ptr<ILicenseCallBack> listener_;
  uint64_t userData_ = 0;
};  // class RequestLicense

}  // namespace isp7
}  // namespace pipemgr
}  // namespace camsys
}  // namespace NSCam

#endif  // HW_CAMSYS_PIPE_MGR_ISP7SP_INCLUDE_INTERNAL_MTKCAM_CORE_HW_CAMSYS_PIPE_MGR_ISP7SP_REQUESTLICENSE_H_
