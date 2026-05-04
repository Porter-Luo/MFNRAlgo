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
 * MediaTek Inc. (C) 2022. All rights reserved.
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

#define LOG_TAG "imgstream-V4L2SubDevice"

#include <linux/videodev2.h>
#include <mtk_imgsys.h>  // kernel-headers

#include <algorithm>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <unordered_set>
#include <utility>
#include <vector>

#include "IDeviceEnumerator.h"
#include "ImgS-Aee.h"
#include "ImgS-Compiler.h"
#include "ImgS-Logs.h"
#include "ImgS-MyLogs.h"
#include "ImgS-swconfigs.h"
#include "ImgS-Trace.h"
#include "IV4L2SubDevice.h"
#include "SystemCall.h"
#include "TimeGuard.h"


namespace NSCam {
namespace NSImgStream {

/******************************************************************************
 *
 ******************************************************************************/
class V4L2SubDevice : public IV4L2SubDevice {
 private:
  const std::string mDevPath;
  const std::string mEntityName;  // just for debug
  const int         mOpenFlags = O_RDWR | O_NONBLOCK;
  int               mDevFd = -1;

 private:
  bool  isOpen() const { return (mDevFd != -1); }
  int   getFd() const { return mDevFd; }

 public:
        V4L2SubDevice(
            const std::string& devPath,
            const std::string& entityName) :
            mDevPath(devPath),
            mEntityName(entityName) {}

 public:
  auto  toString() const -> std::string {
          std::ostringstream oss;
          oss << "V4L2SubDevice: "
              << mDevFd << " -> " << mDevPath << " (" << mEntityName << ')';
          oss << " flags=0x" << std::hex << mOpenFlags;
          return oss.str();
        }

  void  dumpState(NSCam::IPrinter* printer) const {
          printer->printFormatLine("%s", toString().c_str());
        }

 public:
  int   getDeviceFd() const { return mDevFd; }

  int   openDevice() {
          IMGS_TRACE_NAME(I_INIT, "V4L2SubDevice::openDevice");
          {
            if (cc_unlikely(isOpen())) {
              MY_LOGW("%s %d was opened", mDevPath.c_str(), mDevFd);
              return -EEXIST;
            }

            int ret = System::Open(mDevPath.c_str(), mOpenFlags,
                          reinterpret_cast<uint64_t>(&mDevFd));
            if (cc_unlikely(ret < 0)) {
              MY_LOGW("Failed to open %s ret=%d", mDevPath.c_str(), ret);
              return ret;
            }
            mDevFd = ret;
          }
          return 0;
        }

  int   closeDevice() {
          IMGS_TRACE_NAME(I_INIT, "V4L2SubDevice::closeDevice");
          if (cc_unlikely(!isOpen())) {
            MY_LOGV("%s %d was closed", mDevPath.c_str(), mDevFd);
            return -EINVAL;
          }

          int ret = System::Close(mDevFd, reinterpret_cast<uint64_t>(&mDevFd));
          if (cc_unlikely(ret < 0)) {
            MY_LOGE("Failed to close %s %d", mDevPath.c_str(), mDevFd);
            return ret;
          }

          mDevFd = -1;
          return 0;
        }

  int   subscribe() {
          IMGS_TRACE_NAME(I_INIT, "V4L2SubDevice::subscribe");
          struct v4l2_event_subscription event;
          memset(&event, 0, sizeof(event));
          event.type = V4L2_EVENT_FRAME_SYNC;
          int ret = System::Ioctl(getFd(), VIDIOC_SUBSCRIBE_EVENT, &event);
          if (cc_unlikely(ret < 0)) {
            MY_LOGE("Failed to VIDIOC_SUBSCRIBE_EVENT: %d", ret);
            TRIGGER_AEE_IMGSYS_KERNEL("VIDIOC_SUBSCRIBE_EVENT err=%d(%s)",
                ret, strerror(-ret));
          }
          return ret;
        }

  int   unsubscribe() {
          IMGS_TRACE_NAME(I_INIT, "V4L2SubDevice::unsubscribe");
          struct v4l2_event_subscription event;
          memset(&event, 0, sizeof(event));
          event.type = V4L2_EVENT_FRAME_SYNC;
          int ret = System::Ioctl(getFd(), VIDIOC_UNSUBSCRIBE_EVENT, &event);
          if (cc_unlikely(ret < 0)) {
            MY_LOGE("Failed to VIDIOC_UNSUBSCRIBE_EVENT: %d", ret);
            TRIGGER_AEE_IMGSYS_KERNEL("VIDIOC_UNSUBSCRIBE_EVENT err=%d(%s)",
                ret, strerror(-ret));
          }
          return ret;
        }

  int   queryEvent(SceneEvent& event) {
          int ret = System::DQueueEvent(getFd(), &event);
          return ret;
        }

  int   setInitInfo(init_info* info) {
          IMGS_TRACE_NAME(I_INIT, "V4L2SubDevice::setInitInfo");
          int ret = System::Ioctl(getFd(), MTKDIP_IOC_S_INIT_INFO, info);
          if (cc_unlikely(ret < 0)) {
            MY_LOGE("Failed to MTKDIP_IOC_S_INIT_INFO: %d", ret);
            TRIGGER_AEE_IMGSYS_KERNEL("MTKDIP_IOC_S_INIT_INFO fail err=%d(%s)",
                ret, strerror(-ret));
            return ret;
          }
          return 0;
        }

  int   requestMemory(const RequestMemory& args __unused) {
#if defined(MTKDIP_IOC_ALOC_BUF) && defined(MTKDIP_IOC_FREE_BUF)
          int ret;
          int cmd = (args.request ? MTKDIP_IOC_ALOC_BUF : MTKDIP_IOC_FREE_BUF);
          const char* str = (args.request ? "ALOC_BUF" : "FREE_BUF");
          std::string msg(str);
          msg += " is_smvr=" + std::to_string(args.is_smvr);
          msg += " is_capture=" + std::to_string(args.is_capture);

          IMGS_TRACE_FMT_NAME(I_INIT,
              "V4L2SubDevice::requestMemory(%s)", msg.c_str());
          {
            auto timebomb = MAKE_TIMEBOMB_MS(
                    MTKDIP_IOC_ALOC_FREE_BUF_TIMEOUT_MS,
                    "ImgsysKernel", "MTKDIP_IOC_%s timed out. %s",
                    str, msg.c_str());
            CpuTimeProfiler ctpf(true);
            struct mem_info info{
              .is_smvr = args.is_smvr,
              .is_capture = args.is_capture,
            };
            ret = System::Ioctl(getFd(), cmd, &info);
            MY_LOGI("(%s) cputime %sns",
                    msg.c_str(),
                    std::to_string(ctpf.elapsedTime()).c_str());
          }
          if (cc_unlikely(ret < 0)) {
            MY_LOGE("Failed on (%s) fd=%d err=%d(%s)",
                    msg.c_str(), getFd(), ret, strerror(-ret));
            TRIGGER_AEE_IMGSYS_KERNEL("MTKDIP_IOC_%s fail err=%d(%s) fd=%d %s",
                str, ret, strerror(-ret), getFd(), msg.c_str());
            return ret;
          }
#endif
          return 0;
        }

  int   mapKVA(const std::unordered_set<int>& fd) {
          IMGS_TRACE_NAME(I_INIT, "V4L2SubDevice::mapKVA");

          std::vector<int> data;
          data.reserve(fd.size());
          data.insert(data.end(), fd.begin(), fd.end());

          for (int index = 0, remain = fd.size(); remain > 0;
              index += FD_MAX, remain -= FD_MAX) {
            struct fd_info fds;
            if (remain > FD_MAX) {
              fds.fd_num = FD_MAX;
              std::copy_n(data.begin() + index, FD_MAX, fds.fds);
            } else {
              fds.fd_num = remain;
              std::copy_n(data.begin() + index, remain, fds.fds);
            }

            int ret = System::Ioctl(getFd(), MTKDIP_IOC_ADD_KVA, &fds);
            if (cc_unlikely(ret < 0)) {
              MY_LOGE("Failed to MTKDIP_IOC_ADD_KVA: %d", ret);
              TRIGGER_AEE_IMGSYS_KERNEL("MTKDIP_IOC_ADD_KVA err=%d(%s)",
                  ret, strerror(-ret));
              return ret;
            }
          }
          return 0;
        }

  int   unmapKVA(const std::unordered_set<int>& fd) {
          IMGS_TRACE_NAME(I_INIT, "V4L2SubDevice::unmapKVA");

          std::vector<int> data;
          data.reserve(fd.size());
          data.insert(data.end(), fd.begin(), fd.end());

          for (int index = 0, remain = fd.size(); remain > 0;
              index += FD_MAX, remain -= FD_MAX) {
            struct fd_info fds;
            if (remain > FD_MAX) {
              fds.fd_num = FD_MAX;
              std::copy_n(data.begin() + index, FD_MAX, fds.fds);
            } else {
              fds.fd_num = remain;
              std::copy_n(data.begin() + index, remain, fds.fds);
            }

            int ret = System::Ioctl(getFd(), MTKDIP_IOC_DEL_KVA, &fds);
            if (cc_unlikely(ret < 0)) {
              MY_LOGE("Failed to MTKDIP_IOC_DEL_KVA: %d", ret);
              TRIGGER_AEE_IMGSYS_KERNEL("MTKDIP_IOC_DEL_KVA err=%d(%s)",
                  ret, strerror(-ret));
              return ret;
            }
          }
          return 0;
        }

  int   mapIOVA(const std::unordered_set<int>& iova) {
          IMGS_TRACE_FMT_NAME(I_FDMAP, "V4L2SubDevice::mapIOVA #%zu",
                              iova.size());
          std::vector<int> data;
          data.reserve(iova.size());
          data.insert(data.end(), iova.begin(), iova.end());

          for (size_t i = 0; i < data.size();) {
            struct fd_tbl fds;
            fds.fd_num = std::min(data.size() - i, static_cast<size_t>(FD_MAX));
            fds.fds = reinterpret_cast<unsigned int*>(&data[i]);
            int ret = System::AddIova(getFd(), MTKDIP_IOC_ADD_IOVA, &fds);
            if (cc_unlikely(ret < 0)) {
              MY_LOGE("MTKDIP_IOC_ADD_IOVA:%d err:%d(%s) fd_num:%d i:%zu",
                      ret, errno, strerror(errno), fds.fd_num, i);
              TRIGGER_AEE_IMGSYS_KERNEL("MTKDIP_IOC_ADD_IOVA err=%d(%s)",
                ret, strerror(-ret));
              return ret;
            }
            i += fds.fd_num;
          }

          return 0;
        }

  int   unmapIOVA(const std::unordered_set<int>& iova) {
          IMGS_TRACE_FMT_NAME(I_FDMAP, "V4L2SubDevice::unmapIOVA #%zu",
                              iova.size());
          std::vector<int> data;
          data.reserve(iova.size());
          data.insert(data.end(), iova.begin(), iova.end());

          for (size_t i = 0; i < data.size();) {
            struct fd_tbl fds;
            fds.fd_num = std::min(data.size() - i, static_cast<size_t>(FD_MAX));
            fds.fds = reinterpret_cast<unsigned int*>(&data[i]);
            int ret = System::DelIova(getFd(), MTKDIP_IOC_DEL_IOVA, &fds);
            if (cc_unlikely(ret < 0)) {
              MY_LOGE("MTKDIP_IOC_DEL_IOVA:%d err:%d(%s) fd_num:%d i:%zu",
                      ret, errno, strerror(errno), fds.fd_num, i);
              return ret;
            }
            i += fds.fd_num;
          }

          return 0;
        }

  int   acquireFenceFd(std::vector<int>& fencelist) {
          IMGS_TRACE_FMT_NAME(V, "V4L2SubDevice::acquireFenceFd #%zu",
                              fencelist.size());

          struct fd_tbl fds;
          fds.fd_num = fencelist.size();
          fds.fds = reinterpret_cast<unsigned int*>(fencelist.data());
          int ret = System::Ioctl(getFd(), MTKDIP_IOC_ADD_FENCE, &fds);
          if (cc_unlikely(ret < 0)) {
            MY_LOGE("Failed to MTKDIP_IOC_ADD_FENCE: %d", ret);
            TRIGGER_AEE_IMGSYS_KERNEL("MTKDIP_IOC_ADD_FENCE err=%d(%s)",
                ret, strerror(-ret));
            return ret;
          }
          return 0;
        }

  int   releaseFenceFd(const std::vector<int>& fencelist) {
          IMGS_TRACE_FMT_NAME(V, "V4L2SubDevice::releaseFenceFd #%zu",
                              fencelist.size());

          struct fd_tbl fds;
          fds.fd_num = fencelist.size();
          MY_LOGI("fence size(%zu/%d)\n", fencelist.size(), fds.fd_num);
          // std::copy_n(fencelist.begin(), fds.fd_num, fds.fds);
          fds.fds = reinterpret_cast<unsigned int*>
                      (const_cast<int*>(fencelist.data()));
          int ret = System::Ioctl(getFd(), MTKDIP_IOC_DEL_FENCE, &fds);
          if (cc_unlikely(ret < 0)) {
            MY_LOGE("Failed to MTKDIP_IOC_DEL_FENCE: %d", ret);
            TRIGGER_AEE_IMGSYS_KERNEL("MTKDIP_IOC_DEL_FENCE err=%d(%s)",
                ret, strerror(-ret));
            return ret;
          }
          return 0;
        }

  int   setControl(int code, int32_t value) {
          IMGS_TRACE_NAME(I_INIT, "V4L2SubDevice::setControl");

          struct ctrl_info ctrl;
          ctrl.id = code;
          ctrl.value = static_cast<int32_t>(value);
          int ret = System::Ioctl(getFd(), MTKDIP_IOC_SET_CONTROL, &ctrl);
          if (cc_unlikely(ret < 0)) {
            MY_LOGE("Failed to MTKDIP_IOC_SET_CONTROL: %d", ret);
            return ret;
          }
          return ret;
        }

  int   getControl(int code, int32_t* value) {
          IMGS_TRACE_NAME(I_INIT, "V4L2SubDevice::getControl");

          struct ctrl_info ctrl;
          ctrl.id = code;
          int ret = System::Ioctl(getFd(), MTKDIP_IOC_GET_CONTROL, &ctrl);
          if (cc_unlikely(ret < 0)) {
            MY_LOGE("Failed to MTKDIP_IOC_GET_CONTROL: %d", ret);
            return ret;
          }

          if (value) {
            *value = ctrl.value;
          }
          return ret;
        }
};


/******************************************************************************
 *
 ******************************************************************************/
class DefaultSubDeviceProvider : public IDefaultSubDeviceProvider {
 private:
  mutable std::mutex              mLock;
  std::shared_ptr<V4L2SubDevice>  mSubDev;
  std::unordered_set<EIGHTCC>     mUsers;

 private:
          bool  initSubDevice();
          void  deinitSubDevice();

 public:
  virtual void  dumpState(NSCam::IPrinter* printer) const;

 public:
  virtual auto  acquire(const EIGHTCC& userId)
                    -> std::shared_ptr<IV4L2SubDevice>;
  virtual void  release(const EIGHTCC& userId,
                        std::shared_ptr<IV4L2SubDevice>& subdev);
};

IDefaultSubDeviceProvider&
IDefaultSubDeviceProvider::instance() {
  static DefaultSubDeviceProvider instance;
  return instance;
}

void
DefaultSubDeviceProvider::
dumpState(NSCam::IPrinter* printer) const {
  {
    std::lock_guard<std::mutex> _l(mLock);
    printer->printFormatLine("<<DefaultSubDeviceProvider>> Users[%zu]=%s",
        mUsers.size(),
        [this]() {
          std::stringstream oss;
          oss << '{';
          for (const auto& id : mUsers)
            oss << ' ' << id.c_str();
          oss << " }";
          return oss.str();
        }().c_str());

    if (mSubDev)
      mSubDev->dumpState(printer);
  }
}

auto
DefaultSubDeviceProvider::
acquire(const EIGHTCC& userId)-> std::shared_ptr<IV4L2SubDevice> {
  std::lock_guard<std::mutex> _l(mLock);
  auto ret = mUsers.insert(userId);
  MY_LOGF_IF(!ret.second, "A same user id %s has existed.", userId.c_str());
  if (mUsers.size() == 1) {   // the 1st user
    if (cc_unlikely(!initSubDevice()))
      return nullptr;
  }
  return mSubDev;
}

void
DefaultSubDeviceProvider::
release(const EIGHTCC& userId,
        std::shared_ptr<IV4L2SubDevice>& subdev) {
  std::lock_guard<std::mutex> _l(mLock);
  subdev = nullptr;
  mUsers.erase(userId);
  if (mUsers.empty()) {
    deinitSubDevice();
  }
}

/******************************************************************************
 *
 ******************************************************************************/
bool
DefaultSubDeviceProvider::
initSubDevice() {
  IMGS_TRACE_NAME(I_INIT, "DefaultSubDeviceProvider::initSubDevice");

  auto& de = IDeviceEnumerator::instance();
  auto entityName = de.getDefaultSubDevEntityName();
  auto devPath = de.determineDefaultSubDevnodePath();
  MY_LOGF_IF(entityName.empty(), "Bad default subdev entity name");
  MY_LOGF_IF(devPath.empty(), "Bad default subdev dev node path");

  mSubDev = std::make_shared<V4L2SubDevice>(devPath, entityName);
  MY_LOGF_IF(!mSubDev, "Bad mSubDev");

  int ret = mSubDev->openDevice();
  if (cc_unlikely(ret)) {
    return false;
  }

  /* Subscribe event */
  ret = mSubDev->subscribe();
  if (cc_unlikely(ret)) {
    return false;
  }

  return true;
}

/******************************************************************************
 *
 ******************************************************************************/
void
DefaultSubDeviceProvider::
deinitSubDevice() {
  IMGS_TRACE_NAME(I_INIT, "DefaultSubDeviceProvider::deinitSubDevice");

  if (cc_likely(mSubDev)) {
    /* UnSubscrible event */
    mSubDev->unsubscribe();
    mSubDev->closeDevice();
    mSubDev = nullptr;
  }
}

};  // namespace NSImgStream
};  // namespace NSCam
