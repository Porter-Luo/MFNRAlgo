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

#ifndef AAA_PERIPHERALDRIVER_STROBE_STROBE_UTILS_H_
#define AAA_PERIPHERALDRIVER_STROBE_STROBE_UTILS_H_

/* aaa common headers */
#include <stdlib.h>
#include <mtkcam-core/aaa/aaahal/source/Hal3A/utils/property_utils.h>
#include "mtkcam-interfaces/utils/std/ULog.h"

/***********************************************************
 * Log
 **********************************************************/
/* android property */
#define PROP_STROBE_IS_DEBUG "vendor.strobe_is_debug"

CAM_ULOG_DECLARE_MODULE_ID(MOD_PHASED_OUT);

static int isDebug = 0;
#define logD(fmt, arg...)     \
  do {                        \
    if (isDebug)              \
      CAM_ULOGMI(fmt, ##arg); \
  } while (0)
#define logI(fmt, arg...)   \
  do {                      \
    CAM_ULOGMI(fmt, ##arg); \
  } while (0)
#define logE(fmt, arg...)   \
  do {                      \
    CAM_ULOGME(fmt, ##arg); \
  } while (0)

static inline void setDebug() {
  getPropInt(PROP_STROBE_IS_DEBUG, &isDebug, 0);
}

int64_t getMs();
void sleepMs(int ms);

template <class TX, class TY>
TY interpLine(TX x1, TY y1, TX x2, TY y2, TX x);

template <class TX, class TY>
TY interpTable(int n, TX* xNode, TY* yNode, TX x);

#endif  // AAA_PERIPHERALDRIVER_STROBE_STROBE_UTILS_H_
