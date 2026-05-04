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

#define LOG_TAG "IspExifSwTag"

#include <isphalimp/utils/ExifSwTag.h>
#include <isphalimp/utils/Log.h>
#include <Log_util.h>

#if MTKCAM_HAVE_AEE_FEATURE == 1
#include <mtkcam-interfaces/utils/std/Aee.h>  // triggerAeeException
#define AEE_ASSERT_ISP_EXIF(FMT, ARG...) \
    do { \
        HAL_LLE1("triggerAeeException()"); \
        NSCam::Utils::Aee::triggerAeeException( \
                     LOG_TAG, NULL, FMT, ##ARG); \
        int ret = raise(SIGKILL); \
        if (ret != 0) { \
            HAL_LLE1("SIGKILL(%d)", ret); \
        } \
    } while (0)
#else
#define AEE_ASSERT_ISP_EXIF(FMT, ARG...) HAL_LLE1(FMT, ##ARG);
#endif

namespace mtk {
namespace isphal {

void* getExifSwTagPointer(module_exif_info& exif_info) {
  if (exif_info.src_buf_size != ((exif_info.eEnd - exif_info.eStart -1) * 4)) {
    HAL_LLE1("%s exif struct not sync with EXIF SW_TAG eNum. "
                    "src_buf_size(%d) eNumSize(%d) eStart(%d) eEnd(%d)",
                    exif_info.module_name, exif_info.src_buf_size,
                    (exif_info.eEnd - exif_info.eStart -1) * 4,
                    exif_info.eStart, exif_info.eEnd);
    AEE_ASSERT_ISP_EXIF("Error: %s exif struct not match EXIF SW_TAG eNum\n"
                        "CRDISPATCH_KEY:ALG_EXIF_SIZE_CHECK",
                        exif_info.module_name);
    return nullptr;
  }
  if (exif_info.p_dest_buf == nullptr) {
    return nullptr;
  }
  NSIspExifDebug::IspDebugTag* rTags =
    reinterpret_cast<NSIspExifDebug::IspDebugTag*>(exif_info.p_dest_buf);
  return &(rTags[exif_info.eStart + 1]);
}

};  // namespace isphal
};  // namespace mtk

