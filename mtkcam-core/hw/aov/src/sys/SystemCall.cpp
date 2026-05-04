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

#include "SystemLog.h"
#include "SystemCall.h"
#include "TimeMerit.h"

namespace SystemCall {

int eventFD(unsigned int initval, int flags) {
  int ret = ::eventfd(initval, flags);
  if (ret < 0) {
    ret = -errno;
    LOG_ERR("failed to create event fd: %s", strerror(errno));
  }

  return ret;
}

int open(const char* path, int flags) {
  struct stat st = {};
  int ret = ::stat(path, &st);
  if (ret < 0) {
    ret = -errno;
    LOG_ERR("invalid device %s: %s", path, strerror(errno));
    return ret;
  }

  if (!S_ISCHR(st.st_mode) && !S_ISBLK(st.st_mode)) {
    LOG_ERR("invalid device node: %s", path);
    return -ENODEV;
  }

  ret = ::open(path, flags);
  if (ret < 0) {
    ret = -errno;
    LOG_ERR("failed to open %s: %s", path, strerror(errno));
  }

  return ret;
}

int stat(const char* path, struct stat* buf) {
  int ret = ::stat(path, buf);
  if (ret < 0) {
    ret = -errno;
    LOG_ERR("failed to stat %s: %s", path, strerror(errno));
  }

  return ret;
}

ssize_t read(int fd, void *buf, size_t count) {
  ssize_t ret = ::read(fd, buf, count);
  if (ret < 0) {
    ret = -errno;
    LOG_ERR("failed to read fd(%d): %s", fd, strerror(errno));
  }

  return ret;
}

ssize_t write(int fd, const void *buf, size_t count) {
  ssize_t ret = ::write(fd, buf, count);
  if (ret < 0) {
    ret = -errno;
    LOG_ERR("failed to write fd(%d): %s", fd, strerror(errno));
  }

  return ret;
}

int ioctl(int fd, int request, void* arg,
  bool profile, const char* info) {
  int ret;

  if (profile) {
    struct timespec acc;

    TIME_RESET(acc);

    if (arg) {
      TIME_CALL_R(acc, ret, ::ioctl, fd, request, arg);
    } else {
      TIME_CALL_R(acc, ret, ::ioctl, fd, request);
    }

    int64_t value = TIME_TO_MS(acc);
    if (value > 2) {
      LOG_INF("%s(%d) ioctl(%d) time: %lld ms", info, fd, request, value);
    }
  } else {
    if (arg) {
      ret = ::ioctl(fd, request, arg);
    } else {
      ret = ::ioctl(fd, request);
    }
  }

  if (ret < 0) {
    LOG_INF("ioctl(%d) ret(%d), errno(%d)", fd, ret, errno);
  }

  if ((ret < 0) && (ret != EAGAIN)) {
    ret = -errno;
    LOG_ERR("failed to ioctl fd(%d): %s", fd, strerror(errno));
  }

  return ret;
}

int poll(struct pollfd* pfd, nfds_t nfds, int timeout) {
  int ret = ::poll(pfd, nfds, timeout);
  if (ret < 0) {
    ret = -errno;
    LOG_ERR("failed to poll fds: %s", strerror(errno));
  }

  return ret;
}

void* memMap(int fd,
             unsigned int isoutput,
             unsigned int length,
             unsigned int offset) {
  void *ret;

  if (isoutput) {
    ret = ::mmap(NULL, length, PROT_WRITE, MAP_SHARED, fd, offset);
  } else {
    ret = ::mmap(NULL, length, PROT_READ | PROT_WRITE, MAP_SHARED, fd, offset);
  }

  if (ret == MAP_FAILED) {
    LOG_ERR("failed to mmap(%d) t(%d), l(%d), o(%d): %s",
      fd, isoutput, length, offset, strerror(errno));
  }

  return ret;
}

void memUnMap(void* buffer, unsigned int length) {
  int ret = ::munmap(buffer, length);
  if (ret < 0) {
    LOG_ERR("failed to munmap(%p), l(%d): %s", buffer, length, strerror(errno));
  }
}

int close(int fd) {
  int ret = ::close(fd);
  if (ret < 0) {
    ret = -errno;
    LOG_ERR("failed to close fd(%d): %s", fd, strerror(errno));
  }

  return ret;
}

int readLink(const char* path, char* buf, size_t bufsiz) {
  int ret = ::readlink(path, buf, bufsiz);
  if (ret < 0) {
    ret = -errno;
    LOG_ERR("failed to read link %s: %s", path, strerror(errno));
    return ret;
  }

  return ret;
}

DIR* openDir(const char* name) {
  DIR* pDir = ::opendir(name);

  if (pDir == NULL) {
    LOG_ERR("failed to open %s: %s", name, strerror(errno));
    return NULL;
  }
  return pDir;
}

struct dirent* readDir(DIR* dir) {
  dirent* pDirEnt = ::readdir(dir);

  if (pDirEnt == NULL) {
    LOG_ERR("failed to read directory: %s", strerror(errno));
    return NULL;
  }
  return pDirEnt;
}

int closeDir(DIR* dir) {
  int ret = ::closedir(dir);
  if (ret < 0) {
    ret = -errno;
    LOG_ERR("failed to close directory: %s", strerror(errno));
  }
  return ret;
}

int timerFDCreate(int clockid, int flags) {
  int ret = ::timerfd_create(clockid, flags);
  if (ret < 0) {
    ret = -errno;
    LOG_ERR("failed to create timer: %s", strerror(errno));
  }

  return ret;
}

int timerFDSetTime(int fd, int flags,
                   const struct itimerspec *new_value,
                   struct itimerspec *old_value) {
  int ret = ::timerfd_settime(fd, flags, new_value, old_value);
  if (ret < 0) {
    ret = -errno;
    LOG_ERR("failed to ste timer(%d) time: %s", fd, strerror(errno));
  }

  return ret;
}

int epollCreate(int size) {
  int ret = ::epoll_create(size);
  if (ret < 0) {
    ret = -errno;
    LOG_ERR("failed to epoll create: %s", strerror(errno));
  }

  return ret;
}

int epollCtl(int epfd, int op, int fd, struct epoll_event *event) {
  int ret = ::epoll_ctl(epfd, op, fd, event);
  if (ret < 0) {
    ret = -errno;
    LOG_ERR("failed to epoll control: %s", strerror(errno));
  }

  return ret;
}

int epollWait(int epfd, struct epoll_event *events,
                      int maxevents, int timeout) {
  int ret = ::epoll_wait(epfd, events, maxevents, timeout);
  if (ret < 0) {
    ret = -errno;
    if (ret != -EINTR) {
      LOG_ERR("failed to epoll wait: %s", strerror(errno));
    }
  }

  return ret;
}

}  // namespace SystemCall
