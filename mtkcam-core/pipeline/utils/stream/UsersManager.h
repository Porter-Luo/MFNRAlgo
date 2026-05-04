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
 * MediaTek Inc. (C) 2010. All rights reserved.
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

#ifndef PIPELINE_UTILS_STREAM_USERSMANAGER_H_
#define PIPELINE_UTILS_STREAM_USERSMANAGER_H_
//
#include <bitset>
#include <condition_variable>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <set>
#include <shared_mutex>
#include <string>
#include <utility>
#include <vector>
//
#include "mtkcam-interfaces/pipeline/stream/IUsersManager.h"


/******************************************************************************
 *
 ******************************************************************************/
namespace NSCam {
namespace v3 {
namespace Utils {


/**
 * An implementation of subject users manager.
 */
class UsersManager
  : public virtual IUsersManager {
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  Definitions.
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  /**
   * The type of a fence in order to sync. accessing a given subject.
   */
  struct MyUser {
    UserId_T                        mUserId;
    uint64_t                        mUsage;
    uint32_t                        mCategory;
    uint32_t                        mUserStatus = 0;

    explicit MyUser(User const& user)
            : mUserId(user.mUserId)
            , mUsage(user.mUsage)
            , mCategory(user.mCategory)
            , mUserStatus(0) {
          }
  };

  struct MyUserMap
    : public std::map<UserId_T, std::shared_ptr<MyUser>> {
    using ParentT = std::map<UserId_T, std::shared_ptr<MyUser> >;
    std::bitset<32>                 mBitSetUsed;
    std::bitset<32>                 mBitSetReleased;
    std::bitset<32>                 mBitSetPreReleased;

    auto  clear() -> void {
            ParentT::clear();
            mBitSetUsed.reset();
            mBitSetReleased.reset();
            mBitSetPreReleased.reset();
          }
  };

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  Data Members.
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 private:
  Subject_T const                     mSubject;
  std::string                         mSubjectName;
  mutable std::shared_timed_mutex     mRWLock;
  bool                                mUserInit = false;
  MyUserMap                           mProducerMap;
  MyUserMap                           mConsumerMap;
  uint64_t                            mConsumerUsage = 0;

 private:                             // [Bg service] data members
  mutable std::mutex                  mWaitUserStatusLock;
  mutable std::condition_variable     mWaitUserStatusCond;
  bool                                mbNeedWaitReleaseStatus = false;

 private:                    // Status of UsersManager
  int                        mHaveAllUsersReleased = -1;
  int                        mHaveAllProducerUsersReleased = -1;
  int                        mHaveAllProducerUsersUsed = -1;
  int                        mHaveAllUsersReleasedOrPreReleased = -1;
  int                        mHaveAllProducerUsersReleasedOrPreReleased = -1;
 public:
        UsersManager(Subject_T subject, std::string const& name);

 protected:
  auto  queryUser_(UserId_T const userId) const -> std::shared_ptr<MyUser>;
  auto  updateUserStatusLocked() -> void;

  auto  dumpStateLocked(IPrinter* printer) const -> void;

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  IUsersManager Interfaces.
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  auto  getSubject() const -> Subject_T override;
  auto  getSubjectName() const -> char const* override;
  auto  dumpState(IPrinter* printer) const -> void override;
  auto  dumpState(
          IPrinter* printer,
          const std::vector<std::string>& options) -> void override;

 public:
  auto  addUser(User const& usr) -> int override;
  auto  finishUserSetup() -> int override;
  auto  reset() -> void override;
  auto  isActive() const -> bool override;

 public:
  auto  markUserStatus(UserId_T userId, uint32_t const statusMask)
          -> uint32_t override;
  auto  getUserStatus(UserId_T userId) const -> uint32_t override;
  auto  getUserCategory(UserId_T userId) const -> uint32_t override;
  auto  queryGroupUsage(UserId_T userId) const -> uint64_t override;

  auto  getNumberOfProducers() const -> size_t override;
  auto  getNumberOfConsumers() const -> size_t override;

 public:
  auto  haveAllUsersReleased() const -> int override;
  auto  getAllUsersStatus() const -> uint32_t override;
  auto  haveAllProducerUsersReleased() const -> int override;
  auto  haveAllProducerUsersUsed() const -> int override;
  auto  waitUserReleaseStatus(std::string caller) -> int override;
  auto  haveAllProducerUsersReleasedOrPreReleased() const -> int override;
  auto  haveAllUsersReleasedOrPreReleased() const -> int override;
};


/******************************************************************************
 *
 ******************************************************************************/
};      // namespace Utils
};      // namespace v3
};      // namespace NSCam
#endif  // PIPELINE_UTILS_STREAM_USERSMANAGER_H_

