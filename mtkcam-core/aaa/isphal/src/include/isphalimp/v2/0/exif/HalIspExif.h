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

#ifndef AAA_ISPHAL_SRC_INCLUDE_ISPHALIMP_V2_0_EXIF_HALISPEXIF_H_
#define AAA_ISPHAL_SRC_INCLUDE_ISPHALIMP_V2_0_EXIF_HALISPEXIF_H_
#include <isphal/utils/Size.h>  // Size

#include <isphalimp/utils/TuningBuffer.h>  // TuningBuffer
#include <IspBlock.h>
#include <IspBlockControls.h>
#include <tuning/TuningDataProvider.h>
#include <isphal/TuningParam.h>

// debug header
#include <dbg_aaa_param.h>

#include <array>  // std::array
#include <cstdint>  // uint32_t
#include <functional>  // std::function
#include <memory>
#include <vector>
#include <utility>
#include <string>
#include <unordered_map>

namespace mtk {
namespace isphal {
namespace v1 {

/**
 * Control flow of tuning. Manage the ISP block pipelines.
 * Caller must invoke createTuningControlFlow to create the specified
 * tuning control flow.
 */
class HalIspExif {
 public:
    /**
     * get camsys exif message.
     *  @param[in] ctrl         Per-frame control
     *  @param[in/out] result   Return parameters includes exif, tuning data
     */
    static void getCamSysDebugInfo(
        size_t sensor_idx, size_t sensor_dev_id, uint64_t user_id,
        mtk::isphal::v1_0::IspBlockControl* camSysInfo,
        mtk::isphal::v1_0::ReturnParamP1* result_P1);

    /**
     * get imgsys exif message.
     *  @param[in] ctrl         Per-frame control
     *  @param[in/out] result   Return parameters includes exif, tuning data
     */
    static void getImgSysDebugInfo(
        size_t sensor_idx, size_t sensor_dev_id, uint64_t user_id,
        mtk::isphal::v1_0::IspBlockControl* imgSysInfo,
        mtk::isphal::v1_0::ReturnParamDip* result_P2);

    static bool getP1ExifSizeInfo(MUINT32& u4RegCount,
        MUINT32& u4StartRegCount);

    static bool getP2ExifSizeInfo(MUINT32& u4RegCount,
        MUINT32& u4StartRegCount);

 private:
    static void setIspIdx(
        NSIspExifDebug::IspDebugTag* rTags, int index, int value);

    static void setP2FaceExif(
        NSIspExifDebug::IspDebugTag* rTags,
        mtk::isphal::v1_0::IspBlockControl* camSysInfo);

    static void setModuleControlExif(
        NSIspExifDebug::IspDebugTag* rTags,
        mtk::isphal::v1_0::IspBlockControl* sysInfo);

    static void setTripodTemporalSmoothExif(
        NSIspExifDebug::IspDebugTag* rTags,
        mtk::isphal::v1_0::IspBlockControl* camSysInfo);
};

};  // namespace v1
};  // namespace isphal
};  // namespace mtk
#endif  // AAA_ISPHAL_SRC_INCLUDE_ISPHALIMP_V2_0_EXIF_HALISPEXIF_H_

