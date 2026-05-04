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

#define LOG_TAG "imgstream-RegisteredFdMgr"

#include "hw/imgstream/src/main/1.0/RegisteredFdMgr.h"

#include <functional>
#include <iomanip>
#include <ios>
#include <map>
#include <memory>
#include <mutex>
#include <ostream>
#include <sstream>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include "mtkcam-interfaces/utils/fdsan/IFdsanUtils.h"

#include "ImgS-Compiler.h"
#include "ImgS-Logs.h"
#include "ImgS-LogTool.h"
#include "ImgS-MyLogs.h"
#include "ImgS-Properties.h"
#include "ImgS-Trace.h"

namespace NSCam {
namespace NSImgStream {

/******************************************************************************
 *
 ******************************************************************************/
static const char
kTRACETAG_RegisteredFdCount[] = "ImgStreamMgr-#Registered Fd Count";


/******************************************************************************
 *
 ******************************************************************************/
#define FDSAN_GET_OWNER_TAG(fd) \
  mtkcam_fdsan_get_owner_tag(fd, true)

#define FDSAN_CREATE_OWNER_TAG(tag) \
  mtkcam_fdsan_create_tag(reinterpret_cast<uint64_t>(tag), true)

#define FDSAN_EXCHANGE_OWNER_TAG(fd, expected_tag, new_tag) \
  mtkcam_fdsan_exchange_tag(fd, expected_tag, new_tag, true)

/**
 * fdsan mask
 *
 * | reserved | log level | fdsan on/off |
 * |  31 ~ 8  |   7 ~ 4   |     3 ~ 0    |
 *
 * fdsan on/off
 *    0x1: check to see whether fd has a fdsan owner.
 *    0x2: force to set a fdsan owner tag t an unowned fd.
 *
 * log level
 *    0x1: LOGD
 *    0x2: LOGI (default)
 *    0x3: LOGW
 *    0x4: LOGE
 */
static const uint64_t kFdsanOwner = FDSAN_CREATE_OWNER_TAG(0x000fd700000fd7UL);
static const int32_t kFdsanMask = imgs_property_get_int32(
        "persist.vendor.camera.imgstream.RegisteredFdMgr.fdsan", 0x23);


#define FDSAN_OWNER_CHECK_ON()          (0 != (kFdsanMask & 0x01))
#define FDSAN_UNOWNED_FD_PROTECT_ON()   (0 != (kFdsanMask & 0x02))
static auto gFdsanLogPrinter = []() {
  switch ((kFdsanMask & 0xf0) >> 4) {
    case 4: return LogPrinterE(nullptr);
    case 3: return LogPrinterW(nullptr);
    case 2: return LogPrinterI(nullptr);
    case 1: return LogPrinterD(nullptr);
    default: break;
  }
  return LogPrinterV(nullptr);
}();

/******************************************************************************
 *
 ******************************************************************************/
static inline
timespec
timespec_diff(const timespec& a, const timespec& b) {
  timespec result = { .tv_sec  = a.tv_sec  - b.tv_sec,
                      .tv_nsec = a.tv_nsec - b.tv_nsec };
  if (result.tv_nsec < 0) {
      --result.tv_sec;
      result.tv_nsec += 1000000000L;
  }
  return result;
}

/******************************************************************************
 *
 ******************************************************************************/
std::ostream&
operator<<(std::ostream& oss, const RegisteredFdMgr::Record& o) {
  std::ios::fmtflags flags(oss.flags());
  oss << "{"
      << ((o.fdsan != 0) ? " fdsan" : "      ")
      << " tid=" << std::left << std::setw(5) << o.tid
      << ' ' << convertToFormattedLogTime(o.tsUser);

  if (o.tsKernel.tv_sec != 0) {
    auto diff = timespec_diff(o.tsKernel, o.tsUser);
    oss << '+' << std::left << std::setw(6)
        << (diff.tv_sec * 1000000L + diff.tv_nsec / 1000L);
  }

  oss << " }";
  oss.flags(flags);
  return oss;
}

/******************************************************************************
 *
 ******************************************************************************/
auto
RegisteredFdMgr::
toString() const -> std::string {
  std::ostringstream oss;
  {
    std::lock_guard<std::mutex> _l(mRegisteredFdMapLock);
    oss << "<<Registered Fd>>[" << mRegisteredFdMap.size() << "]=";
    for (auto const& item : mRegisteredFdMap) {
      oss << ' ' << item.first;
    }
  }
  return oss.str();
}

/******************************************************************************
 *
 ******************************************************************************/
void
RegisteredFdMgr::
print(NSCam::IPrinter* printer) const {
  size_t fdsize = 0;
  std::vector<std::ostringstream> voss;
  voss.reserve(16);
  {
    constexpr size_t RESERVEDSIZE = 940;

    std::lock_guard<std::mutex> _l(mRegisteredFdMapLock);
    auto const& map = mRegisteredFdMap;

    fdsize = map.size();
    auto oss = voss.emplace(voss.end(), std::string(RESERVEDSIZE, '\0'));
    int count = 0;
    for (auto const& x : map) {
      if (auto s = x.second.get()) {
        (*oss) << ' ' << std::right << std::setw(4) << x.first << *s;
        // "  748{ fdsan tid=6341  05-23 08:46:04.282309+000000 }"
        // ((1024-83) / 53) = 17
        if (++count >= 17) {
          oss = voss.emplace(voss.end(), std::string(RESERVEDSIZE, '\0'));
          count = 0;
        }
      }
    }
  }

  printer->printFormatLine(
      "<<Registered Fd>>[%zu] fdsanmask=0x%x fdsanowner=%" PRIx64,
      fdsize, kFdsanMask, kFdsanOwner);
  for (auto const& oss : voss) {
    printer->printFormatLine("%s", oss.str().c_str());
  }
}

/******************************************************************************
 *
 ******************************************************************************/
void
RegisteredFdMgr::
accessSafely(std::function<void(RegisteredFdMapT const&)> cb) const {
  std::lock_guard<std::mutex> _l(mRegisteredFdMapLock);
  cb(mRegisteredFdMap);
}

/******************************************************************************
 *
 ******************************************************************************/
void
RegisteredFdMgr::
accessSafely(std::function<void(RegisteredFdMapT&)> cb) {
  std::lock_guard<std::mutex> _l(mRegisteredFdMapLock);
  cb(mRegisteredFdMap);
}

/******************************************************************************
 *
 ******************************************************************************/
bool
RegisteredFdMgr::
attachFd(int fd, bool syncToKernel) {
  IMGS_TRACE_NAME(D_FDMAP, "RegisteredFdMgr::attachFd");

  bool result = true;
  do {
    auto s = std::make_shared<Record>();
    MY_LOGF_IF(!s, "make_shared<Record>");

    s->tid = static_cast<int>(gettid());
    getCurrentLogTime(s->tsUser);
    if (syncToKernel) {
      s->tsKernel = s->tsUser;
    }

    size_t registeredFdCount = 0;
    {
      std::lock_guard<std::mutex> _l(mRegisteredFdMapLock);
      auto ret = mRegisteredFdMap.try_emplace(fd, s);
      registeredFdCount = mRegisteredFdMap.size();
      if (cc_unlikely(!ret.second)) {  // not inserted?
        result = false;
        std::ostringstream oss;
        oss << "Try to register the same fd:" << fd << " twice!"
            << "\nThe first time is: " << (*ret.first->second);
        MY_LOGE("%s", oss.str().c_str());
        break;
      }

      if (1 == registeredFdCount) {
        mSubDev = IDefaultSubDeviceProvider::instance().acquire(mEccID);
      }
      if (syncToKernel && mSubDev) {
        mSubDev->mapIOVA({fd});
      }
    }
    CAM_TRACE_INT(kTRACETAG_RegisteredFdCount, registeredFdCount);

    if (FDSAN_OWNER_CHECK_ON()) {
      if (0 == FDSAN_GET_OWNER_TAG(fd)) {  // unowned fd?
        std::ostringstream oss;
        oss << '[' << __FUNCTION__ << "] fd:" << fd << " has no fdsan owner.";

        if (FDSAN_UNOWNED_FD_PROTECT_ON()) {
          // In order to prevent fd from being closed before deregistering it,
          // we force to set a fdsasn owner tag to this unowned fd.
          oss << " exchange its fdsan owner: 0(unowned) -> "
              << std::hex << kFdsanOwner;
          gFdsanLogPrinter.printFormatLine("%s", oss.str().c_str());

          s->fdsan = kFdsanOwner;
          FDSAN_EXCHANGE_OWNER_TAG(fd, 0, s->fdsan);
        } else {
          gFdsanLogPrinter.printFormatLine("%s", oss.str().c_str());
        }
      }
    }
  } while (0);
  return result;
}

/******************************************************************************
 *
 ******************************************************************************/
bool
RegisteredFdMgr::
detachFd(int fd, bool syncToKernel) {
  IMGS_TRACE_NAME(D_FDMAP, "RegisteredFdMgr::detachFd");

  bool result = true;
  do {
    std::shared_ptr<Record> erasedRecord;
    size_t registeredFdCount = 0;
    {
      std::lock_guard<std::mutex> _l(mRegisteredFdMapLock);
      auto it = mRegisteredFdMap.find(fd);
      if (cc_unlikely(it == mRegisteredFdMap.end())) {
        result = false;
        MY_LOGE("Cannot find fd:%d to unregister!", fd);
        break;
      }
      erasedRecord = it->second;
      mRegisteredFdMap.erase(it);
      registeredFdCount = mRegisteredFdMap.size();

      if (syncToKernel && mSubDev) {
        mSubDev->unmapIOVA({fd});
      }
      if (0 == registeredFdCount) {
        IDefaultSubDeviceProvider::instance().release(mEccID, mSubDev);
      }
    }
    CAM_TRACE_INT(kTRACETAG_RegisteredFdCount, registeredFdCount);

    // reset fdsan owner if needed
    if (erasedRecord) {
      if (erasedRecord->fdsan != 0) {
        gFdsanLogPrinter.printFormatLine(
            "[%s] fd:%d exchange its fdsan owner: %" PRIx64 " -> 0(unowned)",
            __FUNCTION__, fd, erasedRecord->fdsan);
        FDSAN_EXCHANGE_OWNER_TAG(fd, erasedRecord->fdsan, 0);
      }
    }
  } while (0);

  return result;
}


};  // namespace NSImgStream
};  // namespace NSCam
