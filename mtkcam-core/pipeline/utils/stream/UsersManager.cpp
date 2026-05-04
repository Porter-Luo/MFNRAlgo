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

#define LOG_TAG "MtkCam/streambuf"
//
#include "pipeline/utils/stream/UsersManager.h"

#include <errno.h>

#include <memory>
#include <sstream>
#include <string>
#include <vector>

#include "MyUtils.h"
#include "mtkcam-interfaces/pipeline/utils/stream/Factory.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_PIPELINE_UTILITY);

/******************************************************************************
 *
 ******************************************************************************/
#define MY_LOGV(fmt, arg...) CAM_ULOGMV("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGD(fmt, arg...) CAM_ULOGMD("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGI(fmt, arg...) CAM_ULOGMI("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGW(fmt, arg...) CAM_ULOGMW("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGE(fmt, arg...) CAM_ULOGME("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGF(fmt, arg...) CAM_ULOGM_FATAL("[%s] " fmt, __FUNCTION__, ##arg)
//
#define MY_LOGV_IF(cond, ...) \
  do {                        \
    if (cond) {               \
      MY_LOGV(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGD_IF(cond, ...) \
  do {                        \
    if (cond) {               \
      MY_LOGD(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGI_IF(cond, ...) \
  do {                        \
    if (cond) {               \
      MY_LOGI(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGW_IF(cond, ...) \
  do {                        \
    if (cond) {               \
      MY_LOGW(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGE_IF(cond, ...) \
  do {                        \
    if (cond) {               \
      MY_LOGE(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGF_IF(cond, ...) \
  do {                        \
    if (cond) {               \
      MY_LOGF(__VA_ARGS__);   \
    }                         \
  } while (0)

namespace NSCam {
namespace v3 {
namespace Utils {

/******************************************************************************
 *
 ******************************************************************************/
std::shared_ptr<IUsersManager> makeUsersManager(MakeUsersManager const& arg) {
  return std::make_shared<UsersManager>(arg.subject, arg.name);
}

/******************************************************************************
 *
 ******************************************************************************/
UsersManager::UsersManager(Subject_T subject, std::string const& name)
    : mSubject(subject), mSubjectName(name) {}

/******************************************************************************
 *
 ******************************************************************************/
auto UsersManager::getSubject() const -> Subject_T {
  return mSubject;
}

/******************************************************************************
 *
 ******************************************************************************/
char const* UsersManager::getSubjectName() const {
  return mSubjectName.data();
}

/******************************************************************************
 *
 ******************************************************************************/
void UsersManager::reset() {
  std::lock_guard<std::shared_timed_mutex> _l(mRWLock);
  //
  mUserInit = false;
  mProducerMap.clear();
  mConsumerMap.clear();
  mbNeedWaitReleaseStatus = false;
  mHaveAllUsersReleased = -1;
  mHaveAllProducerUsersReleased = -1;
  mHaveAllProducerUsersUsed = -1;
  mHaveAllUsersReleasedOrPreReleased = -1;
  mHaveAllProducerUsersReleasedOrPreReleased = -1;
}

/******************************************************************************
 *
 ******************************************************************************/
bool UsersManager::isActive() const {
  return mUserInit;
}

/******************************************************************************
 *
 ******************************************************************************/
auto UsersManager::queryUser_(UserId_T const userId) const
    -> std::shared_ptr<MyUser> {
  std::shared_ptr<MyUser> pUser;
  //
  auto pIt = mProducerMap.find(userId);
  auto cIt = mConsumerMap.find(userId);
  if ((pUser = (pIt != mProducerMap.end())
                   ? (pIt->second)
                   : (cIt != mConsumerMap.end() ? cIt->second : nullptr)) ==
      nullptr) {
    MY_LOGE("Subject:%s cannot find userId:%#" PRIxPTR
            " "
            "#Producers:%zu #Consumers:%zu",
            getSubjectName(), userId, mProducerMap.size(), mConsumerMap.size());
    NSCam::Utils::dumpCallStack(LOG_TAG);
    return nullptr;
  }
  //
  return pUser;
}

/******************************************************************************
 *
 ******************************************************************************/
auto UsersManager::addUser(User const& usr) -> int {
  std::lock_guard<std::shared_timed_mutex> _l(mRWLock);
  //
  if (mUserInit) {
    MY_LOGW("[subject:%#" PRIx64 " %s]-EEXIST", mSubject, getSubjectName());
    return -EEXIST;
  }

  auto pMyUser = std::make_shared<MyUser>(usr);
  MY_LOGF_IF(!pMyUser.get(), "std::make_shared<MyUser>()");

  switch (pMyUser->mCategory) {
    case Category::PRODUCER: {
      mProducerMap.emplace(pMyUser->mUserId, pMyUser);
    } break;
      //
    case Category::CONSUMER: {
      mConsumerMap.emplace(pMyUser->mUserId, pMyUser);
      // update usage of consumer group.
      mConsumerUsage |= pMyUser->mUsage;
    } break;
      //
    default:
      break;
  }
  //
  MY_LOGD_IF(0, "Subject:%s userId:%#" PRIxPTR " Category:%d", getSubjectName(),
             pMyUser->mUserId, pMyUser->mCategory);

  return 0;
}

/******************************************************************************
 *
 ******************************************************************************/
int UsersManager::finishUserSetup() {
  mUserInit = true;
  MY_LOGD_IF(0, "[subject:%#" PRIx64 " %s]", mSubject, getSubjectName());
  return 0;
}

/******************************************************************************
 *
 ******************************************************************************/
uint32_t UsersManager::markUserStatus(UserId_T userId,
                                      uint32_t const statusMask) {
  uint32_t mask = statusMask;
  //
  std::lock_guard<std::shared_timed_mutex> _l(mRWLock);
  std::lock_guard<std::mutex> _lw(mWaitUserStatusLock);
  //
  if (!mUserInit) {
    MY_LOGW("[subject:%#" PRIx64 " %s]-ENODEV", mSubject, getSubjectName());
    return 0;
  }
  //
  auto pMyUser = queryUser_(userId);
  if (pMyUser == 0) {
    return 0;
  }
  //
  for (uint32_t bitmask = 1; 0 != mask; bitmask <<= 1) {
    // skip if not intending to be marked.
    if (bitmask != (bitmask & mask)) {
      continue;
    }

    // clear this bit.
    mask &= ~bitmask;

    // skip if marked before.
    if (bitmask == (bitmask & pMyUser->mUserStatus)) {
      MY_LOGW_IF(0,
                 "[subject:%#" PRIx64 " userId:%#" PRIxPTR
                 " userStatus:%#x] "
                 "bit %#x/%#x has been marked",
                 mSubject, userId, pMyUser->mUserStatus, bitmask, statusMask);
      continue;
    }

    // mark this bit.
    pMyUser->mUserStatus |= bitmask;

    //
    MyUserMap* pUserMap;
    switch (pMyUser->mCategory) {
      case Category::PRODUCER:
        pUserMap = &mProducerMap;
        break;
      case Category::CONSUMER:
        pUserMap = &mConsumerMap;
        break;
      default:
        MY_LOGE("Wrong Category: %d", pMyUser->mCategory);
        return 0;
    }

    size_t index = std::distance((*pUserMap).begin(), (*pUserMap).find(userId));
    switch (bitmask) {
      case UserStatus::USED:
        pUserMap->mBitSetUsed.set(index);
        break;
        //
      case UserStatus::RELEASE:
        pUserMap->mBitSetReleased.set(index);
        updateUserStatusLocked();
        // [Bg service] check all user release, and then release waitlock
        if (mHaveAllUsersReleased == 0 && mbNeedWaitReleaseStatus) {
          // all user release, broadcast all wait thread.
          mWaitUserStatusCond.notify_all();
        }
        break;
        //
      case UserStatus::PRE_RELEASE:
        pUserMap->mBitSetPreReleased.set(index);
        break;
        //
      default:
        break;
    }
  }
  //
  updateUserStatusLocked();
  //
  return pMyUser->mUserStatus;
}

/******************************************************************************
 *
 ******************************************************************************/
uint32_t UsersManager::getUserStatus(UserId_T userId) const {
  if (!mUserInit) {
    MY_LOGW("[subject:%#" PRIx64 " %s]-ENODEV", mSubject, getSubjectName());
    return 0;
  }
  //
  auto pMyUser = queryUser_(userId);
  if (pMyUser == 0) {
    return 0;
  }
  //
  return pMyUser->mUserStatus;
}

/******************************************************************************
 *
 ******************************************************************************/
uint32_t UsersManager::getUserCategory(UserId_T userId) const {
  if (!mUserInit) {
    MY_LOGW("[subject:%#" PRIx64 " %s]-ENODEV", mSubject, getSubjectName());
    return Category::NONE;
  }
  //
  auto pMyUser = queryUser_(userId);
  if (pMyUser == 0) {
    return Category::NONE;
  }
  //
  return pMyUser->mCategory;
}

/******************************************************************************
 *
 ******************************************************************************/
uint64_t UsersManager::queryGroupUsage(UserId_T userId) const {
  if (!mUserInit) {
    MY_LOGW("[subject:%#" PRIx64 " %s]-ENODEV", mSubject, getSubjectName());
    return 0;
  }
  //
  auto pMyUser = queryUser_(userId);
  if (!pMyUser.get()) {
    return 0;
  }
  //
  uint64_t groupUsage = 0;
  switch (pMyUser->mCategory) {
    case Category::PRODUCER:
      groupUsage = pMyUser->mUsage;
      break;
      //
    case Category::CONSUMER: {
      groupUsage = mConsumerUsage;
    } break;
      //
    default:
      break;
  }

  return groupUsage;
}

/******************************************************************************
 *
 ******************************************************************************/
size_t UsersManager::getNumberOfProducers() const {
  if (!mUserInit) {
    MY_LOGW("[subject:%#" PRIx64 " %s]-ENODEV", mSubject, getSubjectName());
    return 0;
  }
  //
  return mProducerMap.size();
}

/******************************************************************************
 *
 ******************************************************************************/
size_t UsersManager::getNumberOfConsumers() const {
  if (!mUserInit) {
    MY_LOGW("[subject:%#" PRIx64 " %s]-ENODEV", mSubject, getSubjectName());
    return 0;
  }
  //
  return mConsumerMap.size();
}

/******************************************************************************
 *
 ******************************************************************************/
int UsersManager::haveAllUsersReleased() const {
  if (!mUserInit) {
    MY_LOGW("[subject:%#" PRIx64 " %s]-ENODEV", mSubject, getSubjectName());
    return -ENODEV;
  }
  //
  if (0 == mHaveAllUsersReleased) {
    MY_LOGD_IF(0,
               "[subject:%#" PRIx64
               "] "
               "[Consumer] size:%zu #released:%s "
               "[Producer] size:%zu #released:%s ",
               mSubject, mConsumerMap.size(),
               mConsumerMap.mBitSetReleased.to_string().c_str(),
               mProducerMap.size(),
               mProducerMap.mBitSetReleased.to_string().c_str());
  }
  //
  return mHaveAllUsersReleased;
}

/******************************************************************************
 *
 ******************************************************************************/
uint32_t UsersManager::getAllUsersStatus() const {
  if (0 == mHaveAllUsersReleased) {
    return UserStatus::RELEASE;
  } else if (0 == mHaveAllUsersReleasedOrPreReleased) {
    return UserStatus::PRE_RELEASE;
  }
  //
  return 0;
}

/******************************************************************************
 *
 ******************************************************************************/
int UsersManager::haveAllProducerUsersReleased() const {
  if (!mUserInit) {
    MY_LOGW("[subject:%#" PRIx64 " %s]-ENODEV", mSubject, getSubjectName());
    return -ENODEV;
  }
  //
  return mHaveAllProducerUsersReleased;
}

/******************************************************************************
 *
 ******************************************************************************/
int UsersManager::haveAllProducerUsersUsed() const {
  if (!mUserInit) {
    MY_LOGW("[subject:%#" PRIx64 " %s]-ENODEV", mSubject, getSubjectName());
    return -ENODEV;
  }
  //
  return mHaveAllProducerUsersUsed;
}

/******************************************************************************
 *
 ******************************************************************************/
static std::string toString(const UsersManager::MyUser& o) {
  std::ostringstream oss;
  oss << std::showbase << std::hex << "{ userId:" << o.mUserId;

  if (auto s = o.mUserStatus) {
    oss << toString(static_cast<IUsersManager::UserStatus::E>(s));
  }

  if (o.mUsage) {
    oss << " usage:" << o.mUsage;
  }
  oss << " }";

  return oss.str();
}

/******************************************************************************
 *
 ******************************************************************************/
static void printMyUserMap(IPrinter* printer,
                           const UsersManager::MyUserMap& map,
                           const char* prefix,
                           const char* title) {
  if (map.size()) {
    std::ostringstream oss;
    oss << std::showbase << std::hex << "#" << map.size();
#if 1
    if (map.mBitSetUsed.any()) {
      oss << " Used:" << map.mBitSetUsed.to_ulong();
    }
    if (map.mBitSetReleased.any()) {
      oss << " Released:" << map.mBitSetReleased.to_ulong();
    }
    if (map.mBitSetPreReleased.any()) {
      oss << " PreReleased:" << map.mBitSetPreReleased.to_ulong();
    }
#endif
    printer->printFormatLine("%s%s%s", prefix, title, oss.str().c_str());
  }

  for (auto const& pair : map) {
    auto pUser = pair.second;
    if (pUser != nullptr) {
      printer->printFormatLine("%s %s", prefix, toString(*pUser).c_str());
    }
  }
}

/******************************************************************************
 *
 ******************************************************************************/
auto UsersManager::dumpStateLocked(IPrinter* printer) const -> void {
  if (!mUserInit) {
    printer->printFormatLine("%#" PRIx64 "(%s) -ENODEV", mSubject,
                             getSubjectName());
    return;
  }

  printer->printFormatLine("%#" PRIx64 "(%s) ", mSubject, getSubjectName());
  printMyUserMap(printer, mProducerMap, "    ", "Producer");
  printMyUserMap(printer, mConsumerMap, "    ", "Consumer");
}

/******************************************************************************
 *
 ******************************************************************************/
auto UsersManager::dumpState(IPrinter* printer) const -> void {
  if (mRWLock.try_lock_shared()) {
    dumpStateLocked(printer);
    mRWLock.unlock_shared();
  } else {
    printer->printLine("Fail on try_lock_shared");
  }
}

/******************************************************************************
 *
 ******************************************************************************/
auto UsersManager::dumpState(IPrinter* printer,
                             const std::vector<std::string>& options __unused)
    -> void {
  if (mRWLock.try_lock_shared()) {
    if (!mUserInit) {
      printer->printFormatLine("%#" PRIx64 "(%s) -ENODEV", mSubject,
                               getSubjectName());
    } else {
      printMyUserMap(printer, mProducerMap, "", "Producer");
      printMyUserMap(printer, mConsumerMap, "", "Consumer");
    }

    mRWLock.unlock_shared();
  } else {
    printer->printLine("Fail on try_lock_shared");
  }
}

/******************************************************************************
 *
 ******************************************************************************/
int UsersManager::waitUserReleaseStatus(std::string caller) {
  std::unique_lock<std::mutex> _l(mWaitUserStatusLock);
  if (haveAllUsersReleased() == 0) {
    MY_LOGD("[%s:%s] all user already released.", caller.c_str(),
            mSubjectName.c_str());
    return 0;
  }
  mbNeedWaitReleaseStatus = true;
  MY_LOGI("[%s:%s] needs wait release status +", caller.c_str(),
          mSubjectName.c_str());
  if (mWaitUserStatusCond.wait_for(_l, std::chrono::seconds(30)) ==
      std::cv_status::timeout) {
    MY_LOGW("timeout!!");
    return -1;
  }
  MY_LOGI("[%s:%s] needs wait release status -", caller.c_str(),
          mSubjectName.c_str());
  return 0;
}

/******************************************************************************
 *
 ******************************************************************************/
int UsersManager::haveAllProducerUsersReleasedOrPreReleased() const {
  if (!mUserInit) {
    MY_LOGW("[subject:%#" PRIx64 " %s]-ENODEV", mSubject, getSubjectName());
    return -ENODEV;
  }
  //
  return mHaveAllProducerUsersReleasedOrPreReleased;
}

/******************************************************************************
 *
 ******************************************************************************/
int UsersManager::haveAllUsersReleasedOrPreReleased() const {
  if (!mUserInit) {
    MY_LOGW("[subject:%#" PRIx64 " %s]-ENODEV", mSubject, getSubjectName());
    return -ENODEV;
  }
  //
  return mHaveAllUsersReleasedOrPreReleased;
}

/******************************************************************************
 *
 ******************************************************************************/
void UsersManager::updateUserStatusLocked() {
  if (-1 == mHaveAllProducerUsersReleased) {
    mHaveAllProducerUsersReleased =
        mProducerMap.size() == mProducerMap.mBitSetReleased.count() ? 0 : -1;
  }
  //
  if (-1 == mHaveAllUsersReleased) {
    mHaveAllUsersReleased =
        (mConsumerMap.size() == mConsumerMap.mBitSetReleased.count() &&
        mProducerMap.size() == mProducerMap.mBitSetReleased.count()) ? 0 : -1;
  }
  //
  if (-1 == mHaveAllProducerUsersUsed) {
    mHaveAllProducerUsersUsed =
        mProducerMap.size() == mProducerMap.mBitSetUsed.count() ? 0 : -1;
  }
  //
  if (-1 == mHaveAllUsersReleasedOrPreReleased) {
    std::bitset<32> const consumer =
        mConsumerMap.mBitSetReleased | mConsumerMap.mBitSetPreReleased;
    std::bitset<32> const producer =
        mProducerMap.mBitSetReleased | mProducerMap.mBitSetPreReleased;
    if (-1 == mHaveAllProducerUsersReleasedOrPreReleased) {
      mHaveAllProducerUsersReleasedOrPreReleased =
        producer.count() == mProducerMap.size() ? 0 : -1;
    }
    mHaveAllUsersReleasedOrPreReleased =
        (consumer.count() == mConsumerMap.size() &&
        producer.count() == mProducerMap.size()) ? 0 : -1;
  }
}

};  // namespace Utils
};  // namespace v3
};  // namespace NSCam
