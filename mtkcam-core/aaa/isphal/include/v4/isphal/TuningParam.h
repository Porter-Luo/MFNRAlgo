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

#ifndef AAA_ISPHAL_INCLUDE_V4_ISPHAL_TUNINGPARAM_H_
#define AAA_ISPHAL_INCLUDE_V4_ISPHAL_TUNINGPARAM_H_

#include <mtkcam-interfaces/isphal/Buffer.h>  // mtk::isphal::Buffer
#include <mtkcam-interfaces/isphal/IspTuningMeta.h>

#include <mtkcam-interfaces/isphal/Predefines.h>
#include <isphal/utils/Size.h>
#include <isphal/IspControls.h>

// debug dump
#include <mtkcam-interfaces/utils/TuningUtils/FileDumpNamingRule.h>

#include <cstdint>  // uint32_t, int32_t
#include <bitset>   // std::bitset
#include <vector>   // std::vector
#include <string>   // std::string
#include <utility>  // std::pair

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

struct HalIspInputSetup {
  // app meta part
  uint8_t tone_map_mode;
  uint8_t edge_mode;
  uint8_t nr_mode;
};

/**
 * Mediatek ISP driver exif info buffer, maximum size is ISP_EXIF_SIZE.
 */
enum { ISP_EXIF_SIZE = 65404 };
struct ExifInfo {
    bool valid;
    uint8_t data[ISP_EXIF_SIZE];
} MTK_ISPHAL_ALIGN_DEFAULT;

struct ExifInfoinQue {
    bool valid;
    std::vector<uint8_t> data;
} MTK_ISPHAL_ALIGN_DEFAULT;

struct ExifInfoP2 {
    bool valid;
    uint32_t size;
    uint8_t* data;
} MTK_ISPHAL_ALIGN_DEFAULT;

struct ExifInfo3A {
    uint32_t size;
    uint8_t* data;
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
    uint64_t aaa_magic_num;
    int32_t  subsample_count;
    uint8_t  is_need_exif;

    IspTuningCamsysControl tuning_control;

    mtk::isphal::v1_0::CaptureMode capture_mode;
    mtk::isphal::v1_0::IspPerframeControl* cam_info;
    mtk::isphal::v1_0::IspReadOnlyControl* cam_info_3a;

    // params for p1 reprocessing
    const uint8_t* shading_table;
    uint32_t shading_table_size;
    const uint8_t* ltm_data;
    uint32_t ltm_data_size;
    bool ltm_data_valid;
    const uint8_t* ltm_data_w;
    uint32_t ltm_data_size_w;
    bool ltm_data_valid_w;

    const uint8_t* pModulesCtrl;
    uint32_t modules_ctrl_size;

    // debug string for ndd
    string debugPreFix;

    // TODO(MTK): Yang check the purpose of this member
    mtk::isphal::v1_0::FrontalBinInfo frontal_bin_info;
    // Need to set p1 3a tuning, and get hal result ?

    const IspTuningStatisticsP1 *tuning_stat;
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
 *  @param exif_wPath The EXIF of W path, maybe not updated if the given configuration says
 *      there's no need to update EXIF.
 *  @param tuning_data The result to P1 ISP hardware, see struct IspTuningBuffer
 *      for more information.
 *  @color_correction_transform a transform matrix used for color correction currently
 *  @cam_info: pipeline config carry to DIP
 */
struct ReturnParamP1 {
    mtk::isphal::IspTuningBufferP1* tuning_data;
    mtk::isphal::v1_0::ExifInfoinQue exif;
    mtk::isphal::v1_0::ExifInfoinQue exif_wPath;
    mtk::isphal::v1_0::ColorCorrectionTransform color_correction_transform;
    uint64_t meta_size;


    // port number and select value
    std::pair<uint32_t, uint8_t*> raw_in_select;
    std::pair<uint32_t, uint8_t*> raw_out_select;
    std::pair<uint32_t, uint8_t*> raw_resize_out_select;

    void init(IspTuningBufferP1* _tuning_data) {
        tuning_data = _tuning_data;
        raw_in_select = std::make_pair(0, nullptr);
        raw_out_select = std::make_pair(0, nullptr);
        raw_resize_out_select = std::make_pair(0, nullptr);
    }
} MTK_ISPHAL_ALIGN_DEFAULT;

/**
 * ISP special bit setting for AI-NR or customer's flow.
 *
 *  @enable Flag to check if is special bit.
 *  @hlr_bit The bit for hlr.
 *  @ltm_bit The bit for ltm.
 */
struct SpecialBitInfo {
    bool enable;
    uint8_t hlr_bit;
    uint8_t ltm_bit;
    SpecialBitInfo()
      : enable(false), hlr_bit(12), ltm_bit(12) {}
} MTK_ISPHAL_ALIGN_DEFAULT;

/**
 * Tuning Paramter for DIP.
 *
 *  @param magic_num The identify ID.
 *  @param is_need_exif Describes that ISP hal shall fill up EXIF informatio
 *      or not.
 *  @param capture_mode; indicate this frame is a capture frame

 *  @param cam_info; The given cam_info setup by ihalisp
 *      as the input of getImgSysMetaTuning
 */
struct TuningParamDip {
    bool    is_batch;
    uint8_t is_need_exif;
    bool    is_backup_caminfo_3a;

    mtk::isphal::v1_0::CaptureMode capture_mode;

    mtk::isphal::v1_0::HalIspInputSetup camsys_history;

    mtk::isphal::v1_0::IspPerframeControl* cam_info;
    const mtk::isphal::v1_0::IspReadOnlyControl* cam_info_3a;
    const uint8_t* shading_table;
    const uint8_t* shading_table_w;
    uint32_t shading_table_size = 0;
    const uint8_t* tsfso;
    uint32_t tsfso_size;
    const uint8_t* ltm_data = nullptr;
    uint32_t ltm_data_size = 0;
    bool ltm_data_valid = false;
    const uint8_t* ltm_data_w = nullptr;
    uint32_t ltm_data_size_w = 0;
    bool ltm_data_valid_w = false;

    const uint8_t* pModulesCtrl;
    uint32_t modules_ctrl_size;

    mtk::isphal::v1_0::ExifInfo3A exif_3a;

    mtk::isphal::v1_0::SpecialBitInfo bit_info;
    uint32_t non_bs_size = 0;
    int32_t tsfs_bit_depth = -1;
    int c3d_tbl_custom_enable;

    TuningParamDip()
      : is_batch(0),
        is_need_exif(0),
        is_backup_caminfo_3a(false),
        capture_mode(kCaptureModeNone),
        cam_info_3a(nullptr),
        shading_table(nullptr),
        shading_table_w(nullptr),
        shading_table_size(0),
        tsfso(nullptr),
        tsfso_size(0),
        pModulesCtrl(nullptr),
        modules_ctrl_size(0),
        c3d_tbl_custom_enable(0) {
      memset(&camsys_history, 0, sizeof(camsys_history));
      memset(&cam_info, 0, sizeof(cam_info));
      memset(&exif_3a, 0, sizeof(exif_3a));
      memset(&bit_info, 0, sizeof(bit_info));
    }
} MTK_ISPHAL_ALIGN_DEFAULT;  // struct TuningParam

struct TuningParamStage {
    std::vector<mtk::isphal::v1_0::IspImgSysControl*> imgsys_info;
    std::vector<const IspTuningStatisticsP2*> tuning_stat;
    std::vector<bool> is_bs;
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
    std::vector<mtk::isphal::IspTuningBufferP2 *> tuning_data;
    mtk::isphal::v1_0::ExifInfoP2 exif;
    mtk::isphal::v1_0::ToneMapCurve tone_map_curve;
    uint64_t meta_size;

    // port number and select value
    std::pair<uint32_t, uint8_t*> raw_in_select;
    std::pair<uint32_t, uint8_t*> raw_out_select;

    ReturnParamDip() {
      raw_in_select = {};
      raw_out_select = {};
      meta_size = 0;
      memset(&exif, 0, sizeof(exif));
      memset(&tone_map_curve, 0, sizeof(tone_map_curve));
    }
} MTK_ISPHAL_ALIGN_DEFAULT;

};  // namespace v1_0
};  // namespace isphal
};  // namespace mtk

#endif  // AAA_ISPHAL_INCLUDE_V4_ISPHAL_TUNINGPARAM_H_

