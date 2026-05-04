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

#ifndef HW_IMGSTREAM_INC_UTILS_SYS_SYSTEMCALL_H_
#define HW_IMGSTREAM_INC_UTILS_SYS_SYSTEMCALL_H_

#include <dirent.h>
#include <sys/epoll.h>
#include <sys/eventfd.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <sys/timerfd.h>

namespace NSCam {
namespace NSImgStream {
namespace System {

DIR* OpenDir(const char* name);
int CloseDir(DIR* dir);
struct dirent* ReadDir(DIR* dir);
int ReadLink(const char* path, char* buf, size_t bufsiz);

int Stat(const char* path, struct stat* buf);
int Open(const char* path, int flags, uint64_t ownerTag);
int Close(int fd, uint64_t ownerTag);
ssize_t Read(int fd, void* buf, size_t count);
ssize_t Write(int fd, const void* buf, size_t count);

/**
 * @param logmask A log mask to enable corresponding log levels.
 *        0x1: LOGE, 0x2: LOGW, 0x4: LOGD
 */
int Ioctl(int fd, int code, void* arg, uint32_t logmask = 0x3);

int AllocMediaRequest(int devfd, uint64_t ownerTag);
int ReinitMediaRequest(int requestfd);
int QueueMediaRequest(int requestfd);
int QueueVideoNodeBuf(int devfd, void* arg);
int DQueueVideoNodeBuf(int devfd, void* arg);
int DQueueEvent(int devfd, void* arg);

int TimerFDCreate(int clockid, int flags, uint64_t ownerTag);
int TimerFDGetTime(int fd, struct itimerspec* curr_value);
int TimerFDSetTime(
        int fd,
        int flags,
        const struct itimerspec* new_value,
        struct itimerspec* old_value);

int EventFD(unsigned int initval, int flags, uint64_t ownerTag);

int EPollCreate(int size, uint64_t ownerTag);
int EPollCtlAdd(int epfd, int fd, struct epoll_event* event);
int EPollCtlMod(int epfd, int fd, struct epoll_event* event);
int EPollCtlDel(int epfd, int fd, struct epoll_event* event);
int EPollWait(int epfd, struct epoll_event* events, int maxevents, int timeout);

// Standalone functions for MIPS analysis.
int AddIova(int fd, int code, void* arg);
int DelIova(int fd, int code, void* arg);

};  // namespace System
};  // namespace NSImgStream
};  // namespace NSCam

#endif  //  HW_IMGSTREAM_INC_UTILS_SYS_SYSTEMCALL_H_
