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

#define LOG_TAG "MtkCam/HwInfoHelper"
//

#include <mtkcam-interfaces/utils/debug/Properties.h>
#include <mtkcam-interfaces/utils/std/Log.h>
#include <mtkcam-interfaces/utils/std/ULog.h>

#include <mtkcam-interfaces/utils/hw/HwInfoHelper.h>

#include <limits>
#include <map>
#include <memory>
#include <string>
#include <vector>

#define MY_LOGV(fmt, arg...) CAM_ULOGMV("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGD(fmt, arg...) CAM_ULOGMD("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGI(fmt, arg...) CAM_ULOGMI("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGW(fmt, arg...) CAM_ULOGMW("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGE(fmt, arg...) CAM_ULOGME("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGF(fmt, arg...) CAM_ULOGME("[Fatal][%s] " fmt, __FUNCTION__, ##arg)
//
#define MY_LOGV_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGV(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGD_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGD(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGI_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGI(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGW_IF(cond, ...)    \
  do {                           \
    if (__ulog_unlikely(cond)) { \
      MY_LOGW(__VA_ARGS__);      \
    }                            \
  } while (0)
#define MY_LOGE_IF(cond, ...)    \
  do {                           \
    if (__ulog_unlikely(cond)) { \
      MY_LOGE(__VA_ARGS__);      \
    }                            \
  } while (0)
#define MY_LOGF_IF(cond, ...)    \
  do {                           \
    if (__ulog_unlikely(cond)) { \
      MY_LOGF(__VA_ARGS__);      \
    }                            \
  } while (0)

#define FUNC_START MY_LOGD("+")
#define FUNC_END MY_LOGD("-")

CAM_ULOG_DECLARE_MODULE_ID(MOD_UTILITY);
//
using NSCam::eImgFmt_YUY2;
using NSCam::eImgFmt_BAYER10;
using NSCam::eImgFmt_BAYER12;
using NSCam::eImgFmt_BAYER10_UNPAK;
using NSCam::eImgFmt_BAYER12_UNPAK;
using NSCam::eImgFmt_FG_BAYER10;
using NSCam::eImgFmt_FG_BAYER12;
using NSCam::eImgFmt_BAYER8;
using NSCam::eImgFmt_STA_BYTE;
using NSCam::eImgFmt_STA_2BYTE;
using NSCam::eImgFmt_BAYER16_APPLY_LSC;
using NSCam::eImgFmt_Y8;
using NSCam::eImgFmt_NV16;
using NSCam::eImgFmt_MTK_YUV_P010;
using NSCam::eImgFmt_NV21;
using NSCam::eImgFmt_NV12;
using NSCam::eImgFmt_YV12;
using NSCam::eImgFmt_YUV_P010;
//
using NSCam::BufPlanes;
using NSCam::MSize;
//
using NSCam::JpegInfoHelper;

/******************************************************************************
*
******************************************************************************/
auto
JpegInfoHelper::getDefaultBufPlanes_JpegYuv(BufPlanes& bufPlanes,
                                           int format,
                                           MSize const& imgSize) -> bool {
#define ALIGN(_value_, _align_) (((_value_) + (_align_ - 1)) & ~(_align_ - 1))

    auto addBufPlane = [](size_t idx, BufPlanes& bufPlanes, size_t height,
                          size_t stride) {
      bufPlanes.planes[idx] = {
          .sizeInBytes = (height * stride),
          .rowStrideInBytes = stride,
      };
    };

    MY_LOGF_IF(imgSize.w <= 0 || imgSize.h <= 0, "bad imgSize:%dx%d", imgSize.w,
               imgSize.h);
    switch (format) {
      case eImgFmt_NV12:
      case eImgFmt_NV21: {
        // 16x16 byte alignment for the constraint of yuv input to Jpeg HW
        auto w = ALIGN(imgSize.w, 16);
        auto h = ALIGN(imgSize.h, 16);
        bufPlanes.count = 2;
        addBufPlane(0, bufPlanes, h, w);
        addBufPlane(1, bufPlanes, h >> 1, w);
      } break;

      case eImgFmt_YUV_P010: {
        // 16x16 byte alignment for the constraint of yuv input to Jpeg HW
        auto w = ALIGN(imgSize.w, 16);
        auto h = ALIGN(imgSize.h, 16);
        bufPlanes.count = 2;
        addBufPlane(0, bufPlanes, h, w << 1);
        addBufPlane(1, bufPlanes, h >> 1, w << 1);
      } break;

      case eImgFmt_YUY2: {
        // 32x8 byte alignment for the constraint of yuv input to Jpeg HW
        bufPlanes.count = 1;
        addBufPlane(0, bufPlanes, ALIGN(imgSize.h, 8),
                    ALIGN(imgSize.w << 1, 32));
      } break;

      case eImgFmt_YV12: {
        bufPlanes.count = 3;
        addBufPlane(0, bufPlanes, imgSize.h, imgSize.w);
        addBufPlane(1, bufPlanes, imgSize.h >> 1, imgSize.w >> 1);
        addBufPlane(2, bufPlanes, imgSize.h >> 1, imgSize.w >> 1);
      } break;

      default:
        MY_LOGE("unsupported format:%#x", format);
        return false;
        break;
    }

    return true;
#undef ALIGN
}

