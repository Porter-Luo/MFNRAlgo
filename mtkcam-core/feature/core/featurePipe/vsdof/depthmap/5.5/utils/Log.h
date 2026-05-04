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

#ifndef FEATURE_CORE_FEATUREPIPE_VSDOF_DEPTHMAP_5_5_UTILS_LOG_H_
#define FEATURE_CORE_FEATUREPIPE_VSDOF_DEPTHMAP_5_5_UTILS_LOG_H_

#ifndef LOG_TAG
#error "Must define LOG_TAG before include Log.h"
#endif

#include <string>

#include "mtkcam-interfaces/utils/std/ULog.h"

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace NSDepthMap {

class LogSetting {
 public:
  static int32_t logLevel();

 private:
  static int32_t sLogLevel;
};

#ifdef VSDOF_LOGI
#undef VSDOF_LOGI
#endif

#ifdef VSDOF_LOGW
#undef VSDOF_LOGW
#endif

#ifdef VSDOF_LOGD
#undef VSDOF_LOGD
#endif

#ifdef VSDOF_LOGE
#undef VSDOF_LOGE
#endif

#ifdef VSDOF_DEBUG
#undef VSDOF_DEBUG
#endif

#ifdef TRACE_FUNC_ENTER()
#undef TRACE_FUNC_ENTER()
#endif

#ifdef TRACE_FUNC_EXIT()
#undef TRACE_FUNC_EXIT()
#endif

#ifdef AEE_ASSERT
#undef AEE_ASSERT
#endif

#define VSDOF_LOGI(fmt, arg...)                       \
  CAM_ULOGMI("[%s] " fmt, __FUNCTION__, ##arg);

#define VSDOF_LOGW(fmt, arg...)                       \
  CAM_ULOGMW("[%s] " fmt, __FUNCTION__, ##arg);

#define VSDOF_LOGD(fmt, arg...)                       \
  CAM_ULOGMD("[%s] " fmt, __FUNCTION__, ##arg);

#define VSDOF_LOGE(fmt, arg...)                       \
  CAM_ULOGME("[%s] " fmt, __FUNCTION__, ##arg);

#define VSDOF_DEBUG(fmt, arg...)                      \
  do {                                                \
    if (LogSetting::logLevel() >= 1) {                \
      CAM_ULOGMD("[%s] " fmt, __FUNCTION__, ##arg);   \
    }                                                 \
  } while (0)

#define TRACE_FUNC_ENTER()                            \
  do {                                                \
    if (LogSetting::logLevel() >= 2) {                \
      CAM_ULOGMD("[%s] +", __FUNCTION__);             \
    }                                                 \
  } while (0)

#define TRACE_FUNC_EXIT()                             \
  do {                                                \
    if (LogSetting::logLevel() >= 2) {                \
      CAM_ULOGMD("[%s] -", __FUNCTION__);             \
    }                                                 \
  } while (0)

#define AEE_ASSERT(fmt, arg...)                                           \
  do {                                                                    \
    NSCam::Utils::Aee::triggerAeeWarning(LOG_TAG, NULL, fmt, ##arg);      \
  } while (0)

}  // namespace NSDepthMap
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam

#endif  // FEATURE_CORE_FEATUREPIPE_VSDOF_DEPTHMAP_5_5_UTILS_LOG_H_
