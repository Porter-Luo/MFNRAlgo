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

#ifndef HW_IMGSTREAM_INC_UTILS_SYS_IMGS_TIMESPEC_H_
#define HW_IMGSTREAM_INC_UTILS_SYS_IMGS_TIMESPEC_H_

#include <time.h>


static inline bool operator==(const timespec& lhs, const timespec& rhs) {
  return (lhs.tv_nsec == rhs.tv_nsec) && (lhs.tv_sec == rhs.tv_sec);
}

static inline bool operator<(const timespec& lhs, const timespec& rhs) {
  return (lhs.tv_sec == rhs.tv_sec)
            ? (lhs.tv_nsec < rhs.tv_nsec)
            : (lhs.tv_sec < rhs.tv_sec);
}

static inline bool operator<=(const timespec& lhs, const timespec& rhs) {
  return (lhs < rhs) || (lhs == rhs);
}


/**
 * Calculates the difference between start and end, in milliseconds.
 */
static constexpr int difftimeInMs(const timespec& end, const timespec& start) {
  return ((end.tv_nsec - start.tv_nsec) +
          (end.tv_sec - start.tv_sec) * 1000000000LL) / 1000000;
}


/**
 * Calculates the difference between start and end, in microseconds.
 */
static constexpr auto difftimeInUs(const timespec& end, const timespec& start) {
  return ((end.tv_nsec - start.tv_nsec) +
          (end.tv_sec - start.tv_sec) * 1000000000LL) / 1000;
}


/**
 * Calculates the difference between start and end, in nanoseconds.
 */
static constexpr auto difftimeInNs(const timespec& end, const timespec& start) {
  return ((end.tv_nsec - start.tv_nsec) +
          (end.tv_sec - start.tv_sec) * 1000000000LL);
}


/**
 * Add nanoseconds to a timespec.
 */
static constexpr timespec timespec_add_ns(timespec ts, uint64_t ns) {
  enum { NSEC_PER_SEC = 1000000000ULL };
  ts.tv_nsec += ns;
  while (ts.tv_nsec >= NSEC_PER_SEC) {
    ts.tv_nsec -= NSEC_PER_SEC;
    ts.tv_sec++;
  }
  return ts;
}


#endif  // HW_IMGSTREAM_INC_UTILS_SYS_IMGS_TIMESPEC_H_
