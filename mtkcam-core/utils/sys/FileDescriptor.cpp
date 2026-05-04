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

#define LOG_TAG "FileDescriptor"

#include <mtkcam-interfaces/utils/sys/FileDescriptor.h>

// TODO(MTK): need a wrapper to isolate AOSP header
#include <android/fdsan.h>
#include <unistd.h>

#include <mtkcam-interfaces/utils/std/ULog.h>

namespace NSCam {
namespace utils {
namespace sys {

CAM_ULOG_DECLARE_MODULE_ID(MOD_UTILITY_FILE_DESCRIPTOR);

FileDescriptor::FileDescriptor(int fd, uint64_t expectedTag)
  : mFd(fd) {
  exchangeTag(fd, expectedTag, myTag());
}

FileDescriptor::~FileDescriptor() {
  reset();
}

int FileDescriptor::get() const {
  std::lock_guard<std::mutex> _l(mFdLock);

  return mFd;
}

int FileDescriptor::dup() const {
  std::lock_guard<std::mutex> _l(mFdLock);

  return ::dup(mFd);
}

void FileDescriptor::reset(int newFd, uint64_t expectedTag) {
  std::lock_guard<std::mutex> _l(mFdLock);

  if (mFd != -1) {
    CAM_ULOGMV("%s close mFd(%d)", __FUNCTION__, mFd);
    close(mFd, myTag());
  }

  mFd = newFd;
  exchangeTag(mFd, expectedTag, myTag());
}

int FileDescriptor::release() {
  std::lock_guard<std::mutex> _l(mFdLock);

  int fd = mFd;
  mFd = -1;

  return fd;
}

FileDescriptor::FileDescriptor(FileDescriptor&& rhs) : mFd(-1) {
  std::lock_guard<std::mutex> _l(rhs.mFdLock);

  if (mFd != -1) {
    CAM_ULOGMV("%s close mFd(%d)", __FUNCTION__, mFd);
    close(mFd, myTag());
  }

  mFd = rhs.mFd;
  rhs.mFd = -1;
  exchangeTag(mFd, rhs.myTag(), myTag());
}

FileDescriptor& FileDescriptor::operator=(FileDescriptor&& rhs) {
  if (this != &rhs) {
    std::unique_lock<std::mutex> _l(mFdLock, std::defer_lock);
    std::unique_lock<std::mutex> _r(rhs.mFdLock, std::defer_lock);
    std::lock(_l, _r);

    if (mFd != -1) {
      CAM_ULOGMV("%s close mFd(%d)", __FUNCTION__, mFd);
      close(mFd, myTag());
    }

    mFd = rhs.mFd;
    rhs.mFd = -1;
    exchangeTag(mFd, rhs.myTag(), myTag());
  }

  return *this;
}

void FileDescriptor::exchangeTag(
  int fd, uint64_t oldTag, uint64_t newTag) {
    if (android_fdsan_exchange_owner_tag) {
        android_fdsan_exchange_owner_tag(fd, oldTag, newTag);
    }
}

int FileDescriptor::close(int fd, uint64_t tag) {
    if (android_fdsan_close_with_tag) {
        return android_fdsan_close_with_tag(fd, tag);
    } else {
        return ::close(fd);
    }
}

uint64_t FileDescriptor::myTag() const {
  return reinterpret_cast<uint64_t>(this);
}

std::ostream& operator<<(std::ostream& out, const FileDescriptor& fd) {
  out << fd.get();
  return out;
}

}  // namespace sys
}  // namespace utils
}  // namespace NSCam
