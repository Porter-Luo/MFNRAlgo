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

#ifndef AAA_ISPHAL_INCLUDE_V1_0_ISPHAL_TUNINGPARAM_H_
#define AAA_ISPHAL_INCLUDE_V1_0_ISPHAL_TUNINGPARAM_H_

#include <mtkcam-interfaces/isphal/Buffer.h>  // mtk::isphal::Buffer
#include <mtkcam-interfaces/isphal/IspTuningMeta.h>
#include <mtkcam-interfaces/utils/TuningUtils/FileDumpNamingRule.h>

#include <mtkcam-interfaces/isphal/Predefines.h>
#include <isphal/utils/Size.h>
#include <isphal/IspControls.h>

#include <cstdint>  // uint32_t, int32_t
#include <bitset>  // std::bitset

namespace mtk {
namespace isphal {
namespace v1_0 {


/**
 * Mediatek ISP supports frontal binning function, if caller provided this
 * information, the ISP hal may provide much better IQ ISP setting.
 */
enum FrontalBinInfo {
    kFrontalBinUnknown = 0,
    kFrontalBinEnabled,
    kFrontalBinDisabled,
};

/**
 * Catprue mode hint, if the request is not capture, gives to default value
 * kCaptureModeNone(0).
 *  @kCaptureModeNode: None capture mode.
 *  @kCaptureModeNormal: Normal case capture.
 */
enum CaptureMode {
    kCaptureModeNone = 0,
    kCaptureModeNormal,
};

static_assert(sizeof(float) == 4, "size of float is supposed to be 4 bytes");

enum { ISP_P2_SHADING_BUFFER_SIZE = 33000 };

/**
 * Shading table ISP info.
 *  @ref_width: The width of the image which is the given shading table
 *      generated from.
 *  @ref_height: The height of the image which generates the given shading
 *      table.
 */
struct ShadingIspInfo {
    size_t ref_width;
    size_t ref_height;
    bool data_valid;
    uint8_t data[ISP_P2_SHADING_BUFFER_SIZE];
    mtk::isphal::Buffer shd_buffer;
};

/**
 * Mediatek ISP driver exif info buffer, maximum size is ISP_EXIF_SIZE.
 */
enum { ISP_EXIF_SIZE = 65533};
struct ExifInfo {
    bool valid;
    uint8_t data[ISP_EXIF_SIZE];
} MTK_ISPHAL_ALIGN_DEFAULT;

/**
 * Control Tuning Paramters for Mediatek P1 driver.
 *  @par
 *  @param magic_num The identify ID.
 *  @param is_need_exif; a flag indicate that need to dump exif
 *  @param capture_mode; indicate this frame is a capture frame
 *  @param cam_info; The given cam_info setup by ihalisp
 *      as the input of getCamSysMetaTuning, and its also the result of p1
 *  // TODO:
 */
struct TuningParamP1 {
    uint64_t magic_num;
    int32_t  subsample_count;
    uint8_t  is_need_exif;

    mtk::isphal::v1_0::CaptureMode capture_mode;
    mtk::isphal::v1_0::IspPerframeControl* cam_info;

    // TODO(MTK): Yang check the purpose of this member
    mtk::isphal::v1_0::FrontalBinInfo frontal_bin_info;
    // Need to set p1 3a tuning, and get hal result ?
} MTK_ISPHAL_ALIGN_DEFAULT;


/**
 * The output data of ISP Hal
 *
 *  @param stt_bufs Statistic buffers for output, if the feature was disabled
 *      (or not support), the related buffer would be nullptr.
 *  @param isp_func_refine The ISP function refine set which allows user to
 *      refine the enable of the ISP function(s).
 *  @param exif The EXIF, maybe not updated if the given configuration says
 *      there's no need to update EXIF.
 *  @param tuning_data The result to P1 ISP hardware, see struct IspTuningBuffer
 *      for more information.
 *  @color_correction_transform a transform matrix used for color correction currently
 *  @cam_info: pipeline config carry to DIP
 */
struct ReturnParamP1 {
    const mtk::isphal::IspTuningBufferP1* tuning_data;
    mtk::isphal::v1_0::ExifInfo exif;
    mtk::isphal::v1_0::ColorCorrectionTransform color_correction_transform;
} MTK_ISPHAL_ALIGN_DEFAULT;


/**
 * Tuning Paramter for DIP.
 *
 *  @param magic_num The identify ID.
 *  @param sequence_num The sequnce number of the.
 *  @param iso_value Real ISO information to hint ISP hal to generate the
 *      related settings.
 *  @param is_need_exif Describes that ISP hal shall fill up EXIF informatio
 *      or not.
 *  @param is_need_dump_exif Describes that ISP hal shall dump EXIF informatio
 *      or not.
 *  @param pNR3DBuf;  a buffer provided by upper layer for 3D noise reduction
 *  @param capture_mode; indicate this frame is a capture frame
 *  @param multi_frame_config; see mtk::isphal::v1_0::MultiframeConfig
 *      for more information.
 *  @param rrz_info; rrz info about in/out/crop size and region
 *  @param cam_info; The given cam_info setup by ihalisp
 *      as the input of getImgSysMetaTuning

 *  @param frontal_bin_info Describes the frontal binning information.
 *      read-only
 */
struct TuningParamDip {
    uint64_t magic_num;
    int32_t sequence_num;
    int32_t iso_value;
    uint8_t is_need_exif;
    uint8_t is_need_dump_exif;
    NSCam::TuningUtils::FILE_DUMP_NAMING_HINT hint;
    const void* pNR3DBuf;
    mtk::isphal::v1_0::CaptureMode capture_mode;

    mtk::isphal::v1_0::ShadingIspInfo shd_info;

    mtk::isphal::v1_0::IspPerframeControl cam_info;

    const IspTuningStatisticsP2 *tuning_stat;
} MTK_ISPHAL_ALIGN_DEFAULT;  // struct TuningParam


/**
 * The output data of ISP Hal
 *  @param tuning_data The result to DIP ISP hardware, see struct IspTuningBuffer for
 *          more information.
 *  @param exif The EXIF, maybe not updated if the given configuration says
 *      there's no need to update EXIF.
 *  @param stt_bufs Statistic buffers for output, if the feature was disabled
 *      (or not support), the related buffer would be nullptr.
 *  @param tone_map_curve; To report current tone map curve for android meta
 */
struct ReturnParamDip {
    const mtk::isphal::IspTuningBufferP2 *tuning_data;
    mtk::isphal::v1_0::ExifInfo exif;
    mtk::isphal::v1_0::ToneMapCurve tone_map_curve;
} MTK_ISPHAL_ALIGN_DEFAULT;

};  // namespace v1_0
};  // namespace isphal
};  // namespace mtk

#endif  // AAA_ISPHAL_INCLUDE_V1_0_ISPHAL_TUNINGPARAM_H_

