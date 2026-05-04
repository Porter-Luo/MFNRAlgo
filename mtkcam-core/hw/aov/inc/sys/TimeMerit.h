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

#ifndef HW_AOV_INC_SYS_TIMEMERIT_H_
#define HW_AOV_INC_SYS_TIMEMERIT_H_

#include <time.h>

#if defined MTKCAM_USER_LOAD
#define TIME_START(start)   \
  do {    \
  } while (0);

#define TIME_END(end)   \
  do {    \
  } while (0);


#define TIME_DIFF_TO_US(start, end)({\
    int64_t retval = 0;\
    retval;\
  })

#else
#define TIME_START(start)   \
  do {    \
    clock_gettime(CLOCK_MONOTONIC, &start);    \
  } while (0);

#define TIME_END(end)   \
  do {    \
    clock_gettime(CLOCK_MONOTONIC, &end);  \
  } while (0);

#define TIME_DIFF_TO_US(start, end)({\
        int64_t retval = 0;\
        struct timespec diff;\
        time_diff_time(&start, &end, &diff);\
        retval = time_to_micro_sec(&diff);\
        retval;\
    })

#endif


#define TIME_ACC(start, end, acc)        \
  do {                                   \
    time_accumulate(&start, &end, &acc); \
  } while (0);

#define TIME_RESET(acc) \
  do {                  \
    acc.tv_sec = 0;     \
    acc.tv_nsec = 0;    \
  } while (0);

#define TIME_CALL_V(acc, func, ...) \
  do {                              \
    struct timespec start;          \
    struct timespec end;            \
    TIME_START(start);              \
    func(__VA_ARGS__);              \
    TIME_END(end);                  \
    TIME_ACC(start, end, acc)       \
  } while (0);

#define TIME_CALL_R(acc, ret, func, ...) \
  do {                                   \
    struct timespec start;               \
    struct timespec end;                 \
    TIME_START(start);                   \
    ret = func(__VA_ARGS__);             \
    TIME_END(end);                       \
    TIME_ACC(start, end, acc)            \
  } while (0);

#define TIME_TO_MS(period) time_to_mili_sec(&period)

#define TIME_TO_US(period) time_to_micro_sec(&period)

void time_diff_time(struct timespec* start,
                    struct timespec* end,
                    struct timespec* diff);

void time_accumulate(struct timespec* start,
                     struct timespec* end,
                     struct timespec* acc);

int64_t time_to_mili_sec(struct timespec* period);

int64_t time_to_micro_sec(struct timespec* period);

#endif  // HW_AOV_INC_SYS_TIMEMERIT_H_
