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

#define LOG_TAG "imgstream-syscall"

#include <dirent.h>
#include <errno.h>
#include <limits.h>
#include <sys/stat.h>
#include <unistd.h>

#include <linux/media.h>
#include <linux/videodev2.h>

#include <string>
#include <vector>

#include "ImgS-Aee.h"
#include "ImgS-Compiler.h"
#include "ImgS-Logs.h"
#include "ImgS-MyLogs.h"
#include "ImgS-Trace.h"
#include "SystemCall.h"

#include "mtkcam-interfaces/utils/debug/Properties.h"
#include "mtkcam-interfaces/utils/fdsan/IFdsanUtils.h"
#include "mtkcam-interfaces/utils/std/Trace.h"

#define FDSAN_CREATE_OWNER_TAG(tag) \
  mtkcam_fdsan_create_tag(reinterpret_cast<uint64_t>(tag), true)

#define FDSAN_EXCHANGE_OWNER_TAG(fd, expected_tag, new_tag) \
  mtkcam_fdsan_exchange_tag(fd, expected_tag, new_tag, true)

#define FDSAN_CLOSE_WITH_TAG(fd, tag) \
  mtkcam_fdsan_close_with_tag(fd, tag, true)

/******************************************************************************
 *
 ******************************************************************************/
namespace NSCam {
namespace NSImgStream {
namespace System {

static void dumpProcessFileState() {
  std::string path = "/proc/self/fd";
  DIR* dir = opendir(path.c_str());
  if (cc_unlikely(!dir))
    return;

  struct dirent* dp;
  while ((dp = readdir(dir)) != nullptr) {
    std::string filename = path + "/" + dp->d_name;
    struct stat sb;
    if (cc_unlikely(lstat(filename.c_str(), &sb) < 0)) {
      continue;
    }
    if (dp->d_type == DT_LNK) {
      size_t bufsize = (sb.st_size > 0) ? (sb.st_size + 1) : PATH_MAX;
      std::string buf(bufsize, '\0');
      ssize_t nbytes = readlink(filename.c_str(), buf.data(), bufsize);
      if (cc_unlikely(nbytes < 0)) {
        continue;
      }
      buf[nbytes < bufsize ? nbytes : bufsize - 1] = '\0';
      MY_LOGI("%s -> %s", dp->d_name, buf.c_str());
    }
  }
  closedir(dir);
}

static void handleErrno(int err) {
  switch (err) {
  case EMFILE:  // Too many open files
    dumpProcessFileState();
    break;
  case 0:
  default:
    break;
  }
}

int EventFD(unsigned int initval, int flags, uint64_t ownerTag) {
  IMGS_TRACE_CALL(I);
  int ret = ::eventfd(initval, flags);
  if (cc_unlikely(ret < 0)) {
    int err = -errno;
    MY_LOGE("eventfd(%u, %#x) return %d: err=%d(%s)",
            initval, flags, ret, err, strerror(-err));
    handleErrno(-err);
    return err;
  }

  FDSAN_EXCHANGE_OWNER_TAG(ret, 0, FDSAN_CREATE_OWNER_TAG(ownerTag));
  return ret;
}


DIR* OpenDir(const char* name) {
  IMGS_TRACE_CALL(I);
  DIR* pDir = ::opendir(name);

  if (cc_unlikely(pDir == NULL)) {
    int err = -errno;
    MY_LOGE("opendir(%s) return NULL: err=%d(%s)", name, err, strerror(-err));
    handleErrno(-err);
    return NULL;
  }
  return pDir;
}

int CloseDir(DIR* dir) {
  IMGS_TRACE_CALL(I);
  int ret = ::closedir(dir);
  if (cc_unlikely(ret < 0)) {
    int err = -errno;
    MY_LOGE("closedir() return %d: err=%d(%s)", ret, err, strerror(-err));
    handleErrno(-err);
    return err;
  }
  return ret;
}

struct dirent* ReadDir(DIR* dir) {
  IMGS_TRACE_CALL(I);
  dirent* pDirEnt = ::readdir(dir);

  if (cc_unlikely(pDirEnt == NULL)) {
    int err = -errno;
    MY_LOGE("readdir() return NULL: err=%d(%s)", err, strerror(-err));
    handleErrno(-err);
    return NULL;
  }

  return pDirEnt;
}

int ReadLink(const char* path, char* buf, size_t bufsiz) {
  IMGS_TRACE_CALL(I);
  int ret = ::readlink(path, buf, bufsiz);
  if (cc_unlikely(ret < 0)) {
    int err = -errno;
    MY_LOGE("readlink(%s) return %d: err=%d(%s)",
            path, ret, err, strerror(-err));
    handleErrno(-err);
    return err;
  }

  return ret;
}

int Open(const char* path, int flags, uint64_t ownerTag) {
  IMGS_TRACE_CALL(I);
  struct stat st = {};
  int ret = System::Stat(path, &st);
  if (cc_unlikely(ret < 0)) {
    ret = -errno;
    MY_LOGE("Invalid device %s: %s", path, strerror(errno));
    handleErrno(-ret);
    return ret;
  }

  if (cc_unlikely(!S_ISCHR(st.st_mode) && !S_ISBLK(st.st_mode))) {
    MY_LOGE("Invalid device node: %s", path);
    return -ENODEV;
  }

  ret = ::open(path, flags);
  if (cc_unlikely(ret < 0)) {
    int err = -errno;
    MY_LOGE("open(%s) return %d: err=%d(%s)", path, ret, err, strerror(-err));
    handleErrno(-err);
    return err;
  }

  FDSAN_EXCHANGE_OWNER_TAG(ret, 0, FDSAN_CREATE_OWNER_TAG(ownerTag));
  return ret;
}

int Stat(const char* path, struct stat* buf) {
  IMGS_TRACE_CALL(V);
  int ret = ::stat(path, buf);
  if (cc_unlikely(ret < 0)) {
    ret = -errno;
    MY_LOGE("stat(%s): %s", path, strerror(errno));
    handleErrno(-ret);
  }

  return ret;
}

ssize_t Read(int fd, void *buf, size_t count) {
  IMGS_TRACE_CALL(I);
  ssize_t ret = ::read(fd, buf, count);
  if (cc_unlikely(ret < 0)) {
    int err = -errno;
    MY_LOGE("read(%d, %p, %zu) return %zd: err=%d(%s)",
            fd, buf, count, ret, err, strerror(-err));
    handleErrno(-err);
    return err;
  }

  return ret;
}

ssize_t Write(int fd, const void *buf, size_t count) {
  IMGS_TRACE_CALL(I);
  ssize_t ret = ::write(fd, buf, count);
  if (cc_unlikely(ret < 0)) {
    int err = -errno;
    MY_LOGE("write(%d, %p, %zu) return %zd: err=%d(%s)",
            fd, buf, count, ret, err, strerror(-err));
    handleErrno(-err);
    return err;
  }

  return ret;
}

int Ioctl(int fd, int request, void* arg,
    uint32_t logmask) {
  IMGS_TRACE_CALL(V);
  int ret;
  {
    ret = ::ioctl(fd, request, arg);
  }

  if (cc_unlikely(ret < 0 && (logmask & 0x1))) {
    int err = -errno;
    MY_LOGE("ioctl(%d, %#x): %d(%s)",
            fd, request, err, strerror(-err));
    handleErrno(-err);
    return err;
  }

  return ret;
}

int Close(int fd, uint64_t ownerTag) {
  IMGS_TRACE_CALL(I);
  int ret = FDSAN_CLOSE_WITH_TAG(fd, FDSAN_CREATE_OWNER_TAG(ownerTag));
  if (cc_unlikely(ret < 0)) {
    int err = -errno;
    MY_LOGE("close(%d) return %d: err=%d(%s)", fd, ret, err, strerror(-err));
    handleErrno(-err);
    return err;
  }

  return ret;
}

int AllocMediaRequest(int devfd, uint64_t ownerTag) {
  IMGS_TRACE_NAME(D_INIT, "MEDIA_IOC_REQUEST_ALLOC");
  int fd = -1;
  int ret = ::ioctl(devfd, MEDIA_IOC_REQUEST_ALLOC, &fd);
  if (cc_unlikely(ret < 0)) {
    int err = -errno;
    MY_LOGE("ioctl(%d, MEDIA_IOC_REQUEST_ALLOC) return %d: err=%d(%s)",
            devfd, ret, err, strerror(-err));
    handleErrno(-err);
    TRIGGER_AEE_IMGSYS_KERNEL("MEDIA_IOC_REQUEST_ALLOC err=%d(%s)",
        err, strerror(-err));
    return err;
  }

  FDSAN_EXCHANGE_OWNER_TAG(fd, 0,
      FDSAN_CREATE_OWNER_TAG(ownerTag));
  return fd;
}

int ReinitMediaRequest(int requestfd) {
  int ret = ::ioctl(requestfd, MEDIA_REQUEST_IOC_REINIT, NULL);
  if (cc_unlikely(ret < 0)) {
    int err = -errno;
    MY_LOGE("ioctl(%d, MEDIA_REQUEST_IOC_REINIT): err=%d(%s)",
            requestfd, err, strerror(-err));
    handleErrno(-err);
    TRIGGER_AEE_IMGSYS_KERNEL("MEDIA_REQUEST_IOC_REINIT err=%d(%s)",
        err, strerror(-err));
    return err;
  }
  return 0;
}

int QueueMediaRequest(int requestfd) {
  IMGS_TRACE_NAME(I_ENQ, "MEDIA_REQUEST_IOC_QUEUE");
  {
    TimeProfiler tpf;
    int ret = ::ioctl(requestfd, MEDIA_REQUEST_IOC_QUEUE, NULL);
    auto elapsedTimeNS = tpf.elapsedTime();
    if (cc_unlikely(elapsedTimeNS > 2000000)) {
      MY_LOGW("ioctl(%d, MEDIA_REQUEST_IOC_QUEUE) takes %s ns",
              requestfd, std::to_string(elapsedTimeNS).c_str());
    }
    if (cc_likely(ret == 0))
      return 0;
  }

  int err = -errno;
  {
    MY_LOGE("ioctl(%d, MEDIA_REQUEST_IOC_QUEUE): err=%d(%s)",
            requestfd, err, strerror(-err));
    handleErrno(-err);
    TRIGGER_AEE_IMGSYS_KERNEL("MEDIA_REQUEST_IOC_QUEUE err=%d(%s)",
        err, strerror(-err));
  }
  return err;
}

int QueueVideoNodeBuf(int devfd, void* arg) {
  IMGS_TRACE_NAME(D_ENQ, "VIDIOC_QBUF");
  {
    TimeProfiler tpf;
    int ret = ::ioctl(devfd, VIDIOC_QBUF, arg);
    auto elapsedTimeNS = tpf.elapsedTime();
    if (cc_unlikely(elapsedTimeNS > 2000000)) {
      MY_LOGW("ioctl(%d, VIDIOC_QBUF) takes %s ns",
              devfd, std::to_string(elapsedTimeNS).c_str());
    }
    if (cc_likely(ret == 0))
      return 0;
  }

  int err = -errno;
  {
    MY_LOGE("ioctl(%d, VIDIOC_QBUF): %d(%s)", devfd, err, strerror(-err));
    handleErrno(-err);
    TRIGGER_AEE_IMGSYS_KERNEL("VIDIOC_QBUF err=%d(%s)",
        err, strerror(-err));
  }
  return err;
}

int DQueueVideoNodeBuf(int devfd, void* arg) {
  IMGS_TRACE_NAME(D_CB, "VIDIOC_DQBUF");
  {
    int ret = ::ioctl(devfd, VIDIOC_DQBUF, arg);
    if (cc_likely(ret == 0))
      return 0;
  }

  int err = -errno;
  if (cc_unlikely(EAGAIN != -err)) {
    MY_LOGE("ioctl(%d, VIDIOC_DQBUF): %d(%s)", devfd, err, strerror(-err));
    handleErrno(-err);
    TRIGGER_AEE_IMGSYS_KERNEL("VIDIOC_DQBUF err=%d(%s)", err, strerror(-err));
  }
  return err;
}

int DQueueEvent(int devfd, void* arg) {
  IMGS_TRACE_NAME(DQEVENT, "VIDIOC_DQEVENT");
  int ret = ::ioctl(devfd, VIDIOC_DQEVENT, arg);
  if (cc_unlikely(ret < 0)) {
    int err = -errno;
    MY_LOGE("ioctl(%d, VIDIOC_DQEVENT): %d(%s)",
            devfd, err, strerror(-err));
    handleErrno(-err);
    TRIGGER_AEE_IMGSYS_KERNEL("VIDIOC_DQEVENT err=%d(%s)", err, strerror(-err));
    return err;
  }
  return 0;
}

int TimerFDCreate(int clockid, int flags, uint64_t ownerTag) {
  IMGS_TRACE_CALL(I);
  int ret = ::timerfd_create(clockid, flags);
  if (cc_unlikely(ret < 0)) {
    int err = -errno;
    MY_LOGE("timerfd_create() return %d: err=%d(%s)", ret, err, strerror(-err));
    handleErrno(-err);
    return err;
  }

  FDSAN_EXCHANGE_OWNER_TAG(ret, 0, FDSAN_CREATE_OWNER_TAG(ownerTag));
  return ret;
}

int TimerFDSetTime(int fd, int flags,
                   const struct itimerspec *new_value,
                   struct itimerspec *old_value) {
  IMGS_TRACE_CALL(D);
  int ret = ::timerfd_settime(fd, flags, new_value, old_value);
  if (cc_unlikely(ret < 0)) {
    int err = -errno;
    MY_LOGE("timerfd_settime(%d) return %d: err=%d(%s)",
            fd, ret, err, strerror(-err));
    handleErrno(-err);
    return err;
  }

  return ret;
}

int TimerFDGetTime(int fd, struct itimerspec* curr_value) {
  IMGS_TRACE_CALL(D);
  int ret = ::timerfd_gettime(fd, curr_value);
  if (cc_unlikely(ret < 0)) {
    int err = -errno;
    MY_LOGE("timerfd_gettime(%d) return %d: err=%d(%s)",
            fd, ret, err, strerror(-err));
    handleErrno(-err);
    return err;
  }

  return ret;
}

int EPollCreate(int size, uint64_t ownerTag) {
  IMGS_TRACE_CALL(I);
  int ret = ::epoll_create(size);
  if (cc_unlikely(ret < 0)) {
    int err = -errno;
    MY_LOGE("epoll_create() return %d: err=%d(%s)", ret, err, strerror(-err));
    handleErrno(-err);
    return err;
  }

  FDSAN_EXCHANGE_OWNER_TAG(ret, 0, FDSAN_CREATE_OWNER_TAG(ownerTag));
  return ret;
}

int EPollCtlAdd(int epfd, int fd, struct epoll_event* event) {
  IMGS_TRACE_CALL(D);
  int ret = ::epoll_ctl(epfd, EPOLL_CTL_ADD, fd, event);
  if (cc_unlikely(ret < 0)) {
    int err = -errno;
    MY_LOGE("epoll_ctl(%d, EPOLL_CTL_ADD, %d) return %d: err=%d(%s)",
            epfd, fd, ret, err, strerror(-err));
    handleErrno(-err);
    return err;
  }
  return 0;
}

int EPollCtlMod(int epfd, int fd, struct epoll_event* event) {
  IMGS_TRACE_CALL(D);
  int ret = ::epoll_ctl(epfd, EPOLL_CTL_MOD, fd, event);
  if (cc_unlikely(ret < 0)) {
    int err = -errno;
    MY_LOGE("epoll_ctl(%d, EPOLL_CTL_MOD, %d) return %d: err=%d(%s)",
            epfd, fd, ret, err, strerror(-err));
    handleErrno(-err);
    return err;
  }
  return 0;
}

int EPollCtlDel(int epfd, int fd, struct epoll_event* event) {
  IMGS_TRACE_CALL(D);
  int ret = ::epoll_ctl(epfd, EPOLL_CTL_DEL, fd, event);
  if (cc_unlikely(ret < 0)) {
    int err = -errno;
    MY_LOGE("epoll_ctl(%d, EPOLL_CTL_DEL, %d) return %d: err=%d(%s)",
            epfd, fd, ret, err, strerror(-err));
    handleErrno(-err);
    return err;
  }
  return 0;
}

int EPollWait(int epfd, struct epoll_event* events,
                      int maxevents, int timeout) {
  IMGS_TRACE_CALL(D);
  int ret = ::epoll_wait(epfd, events, maxevents, timeout);
  if (cc_unlikely(ret < 0)) {
    int err = -errno;
    if (cc_unlikely(err != -EINTR)) {
      MY_LOGE("epoll_wait(%d, maxevents=%d, timeout=%d) return %d: err=%d(%s)",
              epfd, maxevents, timeout, ret, err, strerror(-err));
      handleErrno(-err);
    }
    return err;
  }

  return ret;
}

int AddIova(int fd, int code, void* arg) {
  IMGS_TRACE_CALL(V);
  int ret = ::ioctl(fd, code, arg);
  if (cc_unlikely(ret < 0)) {
    int err = -errno;
    MY_LOGE("ioctl(%d, %#x): %d(%s)",
            fd, code, err, strerror(-err));
    handleErrno(-err);
    TRIGGER_AEE_IMGSYS_KERNEL("MTKDIP_IOC_ADD_IOVA err=%d(%s)",
        err, strerror(-err));
    return err;
  }
  return 0;
}

int DelIova(int fd, int code, void* arg) {
  IMGS_TRACE_CALL(V);
  int ret = ::ioctl(fd, code, arg);
  if (cc_unlikely(ret < 0)) {
    int err = -errno;
    MY_LOGE("ioctl(%d, %#x): %d(%s)",
            fd, code, err, strerror(-err));
    handleErrno(-err);
    TRIGGER_AEE_IMGSYS_KERNEL("MTKDIP_IOC_DEL_IOVA err=%d(%s)",
        err, strerror(-err));
    return err;
  }
  return 0;
}

};  // namespace System
};  // namespace NSImgStream
};  // namespace NSCam
