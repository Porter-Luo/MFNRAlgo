/* Copyright Statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein
 * is confidential and proprietary to MediaTek Inc. and/or its licensors.
 * Without the prior written permission of MediaTek inc. and/or its licensors,
 * any reproduction, modification, use or disclosure of MediaTek Software,
 * and information contained herein, in whole or in part, shall be strictly
 * prohibited.
 *
 * MediaTek Inc. (C) 2020. All rights reserved.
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

#ifndef FEATURE_VRP_INC_UTILS_VRPLOG_H_
#define FEATURE_VRP_INC_UTILS_VRPLOG_H_

/* ULOG usage */
#include "mtkcam-interfaces/utils/std/ULog.h"
#include "mtkcam-interfaces/utils/debug/Properties.h"

namespace NSCam {
namespace Vrp {

extern int LOG_LEVEL;
extern int CAM_LOG_LEVEL;
extern char BUILD_TYPE[32];

static bool isUserLevel() {
#if MTKCAM_TARGET_BUILD_VARIANT != 'u'
  return false;
#else
  return (CAM_LOG_LEVEL < 3);
#endif
}

};  // namespace Vrp
};  // namespace NSCam

#define LOGI(fmt, ...) \
    { \
      if (NSCam::Vrp::LOG_LEVEL >= 1) { \
        CAM_ULOGMI("[%s]" fmt "\n", __FUNCTION__, ##__VA_ARGS__); \
      } \
    }

#define LOGD(fmt, ...) { \
      if (NSCam::Vrp::LOG_LEVEL >= 1) { \
        CAM_ULOGMD("[%s]" fmt "\n", __FUNCTION__, ##__VA_ARGS__); \
      } \
    }

#define LOGD2(fmt, ...) { \
      if (NSCam::Vrp::LOG_LEVEL >= 2) { \
        CAM_ULOGMD("[%s]" fmt "\n", __FUNCTION__, ##__VA_ARGS__); \
      } \
    }

// When assert is triggered,
// It is needless to do the following stuff, so we restart the process
#define LOGA(fmt, ...) \
  { \
    CAM_ULOGM_ASSERT(false, "[%s]" fmt "\n", __FUNCTION__, ##__VA_ARGS__); \
  }

#define LOGW(fmt, ...) CAM_ULOGMW("[%s]" fmt "\n", __FUNCTION__, ##__VA_ARGS__);
#define LOGE(fmt, ...) CAM_ULOGME("[%s]" fmt "\n", __FUNCTION__, ##__VA_ARGS__);

#define SPRINT(str, len, fmt, ...)                                           \
  {                                                                          \
    if (0 > snprintf(str, len, fmt, ##__VA_ARGS__))                          \
      LOGE("snprintf fail");                                                 \
  }

#endif  // FEATURE_VRP_INC_UTILS_VRPLOG_H_
