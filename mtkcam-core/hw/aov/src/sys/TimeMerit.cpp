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

#include "TimeMerit.h"

void time_diff_time(struct timespec* start,
                    struct timespec* end,
                    struct timespec* diff) {
  if ((end->tv_nsec - start->tv_nsec) < 0) {
    diff->tv_sec  = end->tv_sec - start->tv_sec - 1;
    diff->tv_nsec = 1000000000L + end->tv_nsec - start->tv_nsec;
  } else {
    diff->tv_sec  = end->tv_sec - start->tv_sec;
    diff->tv_nsec = end->tv_nsec - start->tv_nsec;
  }
}

void time_accumulate(struct timespec* start,
                     struct timespec* end,
                     struct timespec* acc) {
  struct timespec diff;

  time_diff_time(start, end, &diff);

  if ((acc->tv_nsec + diff.tv_nsec) >= 1000000000L) {
    acc->tv_sec  = acc->tv_sec + diff.tv_sec + 1;
    acc->tv_nsec = acc->tv_nsec - 1000000000L + diff.tv_nsec;
  } else {
    acc->tv_sec  = acc->tv_sec + diff.tv_sec;
    acc->tv_nsec = acc->tv_nsec + diff.tv_nsec;
  }
}

int64_t time_to_mili_sec(struct timespec* period) {
  int64_t time_val = 0;

  if (period->tv_sec > 0) {
    time_val += ((int64_t)(period->tv_sec) * 1000);
  }

  if (period->tv_nsec > 0) {
    int64_t temp = (period->tv_nsec / 1000000);
    time_val += temp;

    temp = (int64_t)(period->tv_nsec) - temp * 1000000;
    if (temp >= 500000) {
        time_val++;
    }
  }

  return time_val;
}

int64_t time_to_micro_sec(struct timespec* period) {
  int64_t time_val = 0;

  if (period->tv_sec > 0) {
    time_val += ((int64_t)(period->tv_sec) * 1000000);
  }

  if (period->tv_nsec > 0) {
    int64_t temp = ((int64_t)(period->tv_nsec) / 1000);
    time_val += temp;

    temp = (int64_t)(period->tv_nsec) - temp * 1000;
    if (temp >= 500) {
        time_val++;
    }
  }

  return time_val;
}
