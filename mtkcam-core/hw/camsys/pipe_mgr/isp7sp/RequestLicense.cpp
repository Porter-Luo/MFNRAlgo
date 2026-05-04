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

#define LOG_TAG "MtkCam/RequestLicense"

#include <unistd.h>

#include <internal/mtkcam-core/hw/camsys/pipe_mgr/utils/Log.h>
#include <internal/mtkcam-core/hw/camsys/pipe_mgr/isp7sp/RequestLicense.h>

#include <memory>

CAM_ULOG_DECLARE_MODULE_ID(MOD_PIPEMGR_BASIC)

namespace NSCam {
namespace camsys {
namespace pipemgr {
namespace isp7 {

RequestLicense::RequestLicense(int32_t reqFd)
  : mUserInfo(std::make_shared<RequestLicense::UserInfo>(reqFd)) {
}

RequestLicense::RequestLicense(
    const std::shared_ptr<RequestLicense::UserInfo>& userInfo)
  : mUserInfo(userInfo) {
  mUserInfo->incCnt();
}

RequestLicense::RequestLicense(
    std::shared_ptr<RequestLicense::UserInfo>&& userInfo)
  : mUserInfo(userInfo) {
  userInfo.reset();
}

void RequestLicense::invalidate() {
  std::unique_lock<std::mutex> _l(mUserInfoLock);
  mUserInfo.reset();
}

int32_t RequestLicense::getFD() {
  std::unique_lock<std::mutex> _l(mUserInfoLock);
  return mUserInfo ?  mUserInfo->getFD() : -1;
}

void RequestLicense::onRequestRelease() {
  if (std::shared_ptr<ILicenseCallBack> lcb = listener_.lock()) {
    lcb->notifyRelease(userData_);
  } else {
    DLOGD("null request license");
  }
}

void RequestLicense::registerListener(
  std::weak_ptr<ILicenseCallBack> listener, uint64_t userData) {
  listener_ = listener;
  userData_ = userData;
  DLOGD("Get Listener of userData(%" PRIu64 ") for requestFd(%d)",
        userData, mUserInfo->getFD());
}

void RequestLicense::UserInfo::wait() {
  LOGV("wait +");
  std::unique_lock<std::mutex> _l(mSyncLock);
  mSyncCond.wait(_l);
  LOGV("wait -");
}

void RequestLicense::UserInfo::done() {
  LOGV("done +");
  std::lock_guard<std::mutex> _l(mSyncLock);
  mSyncCond.notify_all();
  LOGV("done -");
}

int32_t RequestLicense::UserInfo::getCnt() const {
  return mUserCnt.load(std::memory_order_relaxed);
}

int32_t RequestLicense::UserInfo::incCnt() {
  return ++mUserCnt;
}

bool RequestLicense::UserInfo::decCnt() {
  return mUserCnt-- == 1;
}

bool RequestLicense::UserInfo::hasUser() const {
  return getCnt() > 0;
}

void RequestLicense::UserInfo::raiseRequestEnqueued(int32_t id) {
  mHasEnqued.store(true, std::memory_order_release);
  ++mEnqueCnt;
  // std::lock_guard<std::mutex> _l(mEnqueIdLock);
  mEnqueIdList.emplace_back(id);
}

bool RequestLicense::UserInfo::requestEnqueued() const {
  return mHasEnqued.load(std::memory_order_acquire);
}

}  // namespace isp7
}  // namespace pipemgr
}  // namespace camsys
}  // namespace NSCam
