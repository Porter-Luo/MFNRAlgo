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

#define LOG_TAG "StrobeUtils"

#include <strobe_utils.h>

#include <unistd.h>
#include <time.h>

void sleepMs(int ms) {
    usleep(ms * 1000);
}

int64_t getMs() {
  struct timespec ts;
  clock_gettime(CLOCK_MONOTONIC, &ts);
  return (int64_t)ts.tv_sec * 1000 + ts.tv_nsec / 1000000;
}

/***********************************************************
 * Interp utils
 **********************************************************/
template <class TX, class TY>
TY interpLine(TX x1, TY y1, TX x2, TY y2, TX x) {
  return y1 + (y2 - y1) / (x2 - x1) * (x - x1);
}
template int interpLine<int, int>(int x1, int y1, int x2, int y2, int x);
template float interpLine<int, float>(int x1,
                                      float y1,
                                      int x2,
                                      float y2,
                                      int x);
template float interpLine<float, float>(float x1,
                                        float y1,
                                        float x2,
                                        float y2,
                                        float x);

template <class TX, class TY>
TY interpTable(int n, TX* xNode, TY* yNode, TX x) {
  int i;
  TY y = yNode[0];
  TX xStart = xNode[0];
  TX xEnd;
  TY yStart = yNode[0];
  TY yEnd;

  if (x <= xNode[0]) {
    /* less than xMin */
    x = xNode[0];
    y = yNode[0];
  } else if (x >= xNode[n - 1]) {
    /* larger than xMax */
    x = xNode[n - 1];
    y = yNode[n - 1];
  } else {
    /* in the middle of the table */
    for (i = 1; i < n; i++) {
      xEnd = xNode[i];
      yEnd = yNode[i];
      if (x <= xEnd) {
        y = interpLine(xStart, yStart, xEnd, yEnd, x);
        break;
      }
      xStart = xEnd;
      yStart = yEnd;
    }
  }

  return y;
}
template int interpTable<int, int>(int n, int* xNode, int* yNode, int x);
template float interpTable<int, float>(int n, int* xNode, float* yNode, int x);
template float interpTable<float, float>(int n,
                                         float* xNode,
                                         float* yNode,
                                         float x);
