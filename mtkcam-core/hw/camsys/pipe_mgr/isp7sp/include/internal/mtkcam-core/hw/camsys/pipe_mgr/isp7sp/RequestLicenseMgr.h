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

#ifndef HW_CAMSYS_PIPE_MGR_ISP7SP_INCLUDE_INTERNAL_MTKCAM_CORE_HW_CAMSYS_PIPE_MGR_ISP7SP_REQUESTLICENSEMGR_H_
#define HW_CAMSYS_PIPE_MGR_ISP7SP_INCLUDE_INTERNAL_MTKCAM_CORE_HW_CAMSYS_PIPE_MGR_ISP7SP_REQUESTLICENSEMGR_H_

#include <internal/mtkcam-core/hw/camsys/pipe_mgr/isp7sp/RequestLicense.h>
#include <internal/mtkcam-core/hw/camsys/pipe_mgr/utils/Log.h>
#include <mtkcam-core/hw/camsys/pipe_mgr/isp7/IRequestLicenseOperator.h>
#include <mtkcam-interfaces/utils/sys/FileDescriptor.h>

#include <mc/MtkCameraV4L2API.h>

#include <list>
#include <map>
#include <memory>
#include <mutex>
#include <unordered_map>
#include <utility>

namespace NSCam {
namespace camsys {
namespace pipemgr {
namespace isp7 {

class PipeMgr;

class RequestLicenseMgr final : public virtual IRequestLicenseOperator {
 public:
  // embed source information into sensorId/Uid
  enum Source : int32_t {
    SOURCE_SENSOR = 0x01000000,
    SOURCE_RAW = 0x02000000,
    SOURCE_MASK = 0x0F000000
  };

  RequestLicenseMgr() = delete;
  explicit RequestLicenseMgr(std::shared_ptr<PipeMgr> pipemgr);
  ~RequestLicenseMgr();

  std::unique_ptr<IRequestLicense> acquire() override;
  std::unique_ptr<IRequestLicense> duplicate(int32_t availableFd) override;
  void release(std::unique_ptr<IRequestLicense>&& reqLicense,
               bool synchronous, bool verbose) override;

  /**
   * @brief Recycle the request file descriptor if possible.
   *
   * @param requestFd a request file descriptor to be reused.
   * @param skipReinitRequest:
   * close request file descriptor if true; otherwise re-init it.
   * @return EPipeMgr::NO_ERROR if the requestFd has been recycled
   * successfully and its ownership is transferred to RequestLicenseMgr.
   *
   * EPipeMgr::NO_OPERATION is returned either the requestFd
   * does not reside in the released information set or
   * the requestFd is still in use by driver.
   * The requestFd ownership retains as is.
   *
   * EPipeMgr::NO_ERROR is returned for other unexpected error
   * so as the requestFd cannot be recycled and its ownership retains as is.
   */
  EPipeMgr recycle(
    int mediaDevId,
    MtkCameraV4L2API& v4l2API,
    int32_t requestFd,
    bool skipReinitRequest = false);

  /**
   * @brief raise the requestEnqueued flag of the request file descriptor.
   *
   * @param requestFd a request file descriptor that has been enqueued.
   * @param id the sensorId raise this request enqued
   */
  void raiseRequestEnqueued(int32_t requestFd, int32_t id);

  /*
   * @brief A query function to check if requestFd resides in infoSet_ or not.
   *        Used as a hint to judge if request has been sent to kernel.
   *
   * @param requestFd a request file descriptor that user wants to query about.
   */
  bool isInInfoSet(int32_t requestFd);

  /*
   * @brief check is valid release order
   *
   * @param requestFd the fd to be queued to kernel
   * @param userInfo the UserInfo related to this requestFd
   */
  void checkValidOrder(
    int32_t requestFd,
    const std::shared_ptr<RequestLicense::UserInfo>& userInfo);

  /*
   * @brief allocate media requests for later use
   */
  void preAllocateRequests();

  /*
   * @brief remove tracking list of a specific id
   *
   * @param id the one to be removed from requestFdsToBeQueued_
   */
  void clearTracking(int32_t id);

  /*
  * @brief get timepoint of specific requestFd
  *
  * @param requestFd the request file descriptor to be queried
  * @return recorded timepoint for queried requestFd
  *         retrun default timepoint when requestFd is not found
  */
  auto getTimePoint(int32_t requestFd) const {
    if (std::lock_guard _l(releasedInfoSetLock_);
        releasedInfoSet_.count(requestFd) && releasedInfoSet_.at(requestFd))
      return releasedInfoSet_.at(requestFd)->getTimePoint();
    if (std::lock_guard _l(infoSetLock_);
        infoSet_.count(requestFd) && infoSet_.at(requestFd))
      return infoSet_.at(requestFd)->getTimePoint();
    return std::chrono::time_point<std::chrono::steady_clock>{};
  }

  void dump(bool isInfoSetLocked = false,
            bool isRequestFdsToBeQueuedLocked = false,
            bool isSpareRequestFdsLocked = false) const;

 private:
  static constexpr int kMinimumSpareRequestFds = 3;

  std::shared_ptr<PipeMgr> pipemgr_;

  mutable std::mutex infoSetLock_;
  // key: request open file descriptor, value: UserInfo
  std::unordered_map<
    int32_t, std::shared_ptr<RequestLicense::UserInfo>> infoSet_;

  mutable std::mutex releasedInfoSetLock_;
  // key: request open file descriptor, value: released UserInfo
  // NOTE: a UserInfo instance is added into this set when
  // there is no user holding it.
  // a UserInfo instance in this set is removed when
  // its request file descriptor can be reinitialized or
  // the RequestLicenseMgr instance is destroyed.
  std::unordered_map<
    int32_t, std::shared_ptr<RequestLicense::UserInfo>> releasedInfoSet_;

  mutable std::mutex spareRequestFdsLock_;
  std::list<::NSCam::utils::sys::FileDescriptor> spareRequestFds_;

  // a tracking list of request file descriptors whose buffers have been
  // enqueued to the driver while the request is not.
  // [KEY] sensorId/UId [VALUE] a list of file descriptor
  //                            HEAD -> TAIL follows the enqueued order
  mutable std::mutex requestFdsToBeQueuedLock_;
  std::map<int32_t, std::list<int32_t>> requestFdsToBeQueued_;

  void dumpInfoSet() const;
  void dumpInfoSetLocked() const;
  void dumpRequestFdsToBeQueued() const;
  void dumpRequestFdsToBeQueuedLocked() const;
  void dumpSpareRequestFds() const;
  void dumpSpareRequestFdsLocked() const;
};  // class RequestLicenseMgr

class AutoReleaser {
 public:
  AutoReleaser() = delete;
  AutoReleaser(std::unique_ptr<IRequestLicense>& lcns,
               std::shared_ptr<RequestLicenseMgr>& releaser)
     : reqLicense_(lcns), reqLicenseMgr_(releaser) {}

  ~AutoReleaser() {
    if (UNLIKELY(reqLicense_)) {
      reqLicenseMgr_->release(std::move(reqLicense_), false, true);
    }
  }

 private:
  std::unique_ptr<IRequestLicense>& reqLicense_;
  std::shared_ptr<RequestLicenseMgr>& reqLicenseMgr_;
};  // class AutoReleaser

}  // namespace isp7
}  // namespace pipemgr
}  // namespace camsys
}  // namespace NSCam

#endif  // HW_CAMSYS_PIPE_MGR_ISP7SP_INCLUDE_INTERNAL_MTKCAM_CORE_HW_CAMSYS_PIPE_MGR_ISP7SP_REQUESTLICENSEMGR_H_
