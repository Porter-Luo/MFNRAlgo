/* Copyright Statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein
 * is confidential and proprietary to MediaTek Inc. and/or its licensors.
 * Without the prior written permission of MediaTek inc. and/or its licensors,
 * any reproduction, modification, use or disclosure of MediaTek Software,
 * and information contained herein, in whole or in part, shall be strictly prohibited.
 */
/* MediaTek Inc. (C) 2019. All rights reserved.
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
 * THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO. RECEIVER EXPRESSLY ACKNOWLEDGES
 * THAT IT IS RECEIVER'S SOLE RESPONSIBILITY TO OBTAIN FROM ANY THIRD PARTY ALL PROPER LICENSES
 * CONTAINED IN MEDIATEK SOFTWARE. MEDIATEK SHALL ALSO NOT BE RESPONSIBLE FOR ANY MEDIATEK
 * SOFTWARE RELEASES MADE TO RECEIVER'S SPECIFICATION OR TO CONFORM TO A PARTICULAR
 * STANDARD OR OPEN FORUM. RECEIVER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND
 * CUMULATIVE LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER WILL BE,
 * AT MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT ISSUE,
 * OR REFUND ANY SOFTWARE LICENSE FEES OR SERVICE CHARGE PAID BY RECEIVER TO
 * MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 * The following software/firmware and/or related documentation ("MediaTek Software")
 * have been modified by MediaTek Inc. All revisions are subject to any receiver's
 * applicable license agreements with MediaTek Inc.
 */

 /**
 * @file camera_custom_mtk_feature_mapping.cpp
 * @brief Construct the map of MTK feature/sensor combination to MtkFeatureTuningIndex
 */

// Standard C header file
#include <map>

// mtkcam global header file
#include "mtkcam-interfaces/feature/utils/camera_mtk_feature_mapping.h"
#include "mtkcam-interfaces/thirdparty/mtk/mtk_feature_type.h"
#include "mtkcam-interfaces/thirdparty/mtk/mtk_streaming_feature_type.h"

#include "include/mtk_sub_feature_type.h"
#include "include/mtk_streaming_sub_feature_type.h"

#include "tuning_mapping/cam_idx_struct_ext.h"

// using namespace NSCam::NSPipelinePlugin;
// using namespace NSIspTuning;
using std::map;

#define MTK_STREAMING_FEATURE_MAPPING_TABLE_START() \
const map<MappingKey, MappingValue> gMtkStreamingFeatureTuningIndexMap = {
//
#define MTK_CAPTURE_FEATURE_MAPPING_TABLE_START() \
const map<MappingKey, MappingValue> gMtkCaptureFeatureTuningIndexMap = {
//
#define MTK_FEATURE_MAPPING_TABLE_END() \
};

#define ADD_ITEM(iMappingKey, iMappingValue) {iMappingKey, iMappingValue},

#define ADD_KEY(iScenario, iSensorComb, iFeatureID, iSubFeatureID) { \
    iScenario, \
    iSensorComb, \
    iFeatureID, \
    iSubFeatureID \
}

#define TOSTR(iIndex) #iIndex

#define ADD_VALUE(iIndex) { \
    NSIspTuning::iIndex, \
    TOSTR(iIndex) \
}

#define STREAM(f) NSCam::NSPipelinePlugin::MTK_STREAMING_FEATURE_##f
#define SUB_STREAM(f) NSCam::NSPipelinePlugin::MTK_STREAMING_SUB_FEATURE_##f

// MTK Feature Tuning Index Mapping Table
MTK_STREAMING_FEATURE_MAPPING_TABLE_START()
    // Streaming: Preview
    ADD_ITEM(
        ADD_KEY(eMappingScenario_Preview, eSensorComb_Single,
            STREAM(PREVIEW), SUB_STREAM(NON)),
        ADD_VALUE(EFeature_Preview))
    ADD_ITEM(
        ADD_KEY(eMappingScenario_Preview, eSensorComb_Single,
            STREAM(PREVIEW)|STREAM(EIS), SUB_STREAM(NON)),
        ADD_VALUE(EFeature_Preview_eis))
    ADD_ITEM(
        ADD_KEY(eMappingScenario_Preview, eSensorComb_Single,
            STREAM(PREVIEW)|STREAM(VHDR), SUB_STREAM(NON)),
        ADD_VALUE(EFeature_Preview_vhdr))
    ADD_ITEM(
        ADD_KEY(eMappingScenario_Preview, eSensorComb_Single,
            STREAM(PREVIEW)|STREAM(E2EHDR), SUB_STREAM(NON)),
        ADD_VALUE(EFeature_Preview_e2ehdr))
    ADD_ITEM(
        ADD_KEY(eMappingScenario_Preview, eSensorComb_Single,
            STREAM(PREVIEW)|STREAM(EIS)|STREAM(VHDR), SUB_STREAM(NON)),
        ADD_VALUE(EFeature_Preview_eis_vhdr))
    ADD_ITEM(
        ADD_KEY(eMappingScenario_Preview, eSensorComb_Single,
            STREAM(PREVIEW)|STREAM(VHDR)|STREAM(E2EHDR), SUB_STREAM(NON)),
        ADD_VALUE(EFeature_Preview_vhdr_e2ehdr))
    ADD_ITEM(
        ADD_KEY(eMappingScenario_Preview, eSensorComb_Single,
            STREAM(PREVIEW)|STREAM(EIS)|STREAM(VHDR)|STREAM(E2EHDR),
            SUB_STREAM(NON)),
        ADD_VALUE(EFeature_Preview_eis_vhdr_e2ehdr))
    // VSDOF
    ADD_ITEM(
        ADD_KEY(eMappingScenario_Preview, eSensorComb_BayerBayer,
            STREAM(PREVIEW)|STREAM(VSDOF), SUB_STREAM(NON)),
        ADD_VALUE(EFeature_Preview_vsdof_bayerbayer))
    ADD_ITEM(
        ADD_KEY(eMappingScenario_Preview, eSensorComb_BayerMono,
            STREAM(PREVIEW)|STREAM(VSDOF), SUB_STREAM(NON)),
        ADD_VALUE(EFeature_Preview_vsdof_bayermono))
    ADD_ITEM(
        ADD_KEY(eMappingScenario_Preview, eSensorComb_BayerBayer,
            STREAM(PREVIEW)|STREAM(EIS)|STREAM(VSDOF), SUB_STREAM(NON)),
        ADD_VALUE(EFeature_Preview_vsdof_eis_bayerbayer))
    ADD_ITEM(
        ADD_KEY(eMappingScenario_Preview, eSensorComb_BayerMono,
            STREAM(PREVIEW)|STREAM(EIS)|STREAM(VSDOF), SUB_STREAM(NON)),
        ADD_VALUE(EFeature_Preview_vsdof_eis_bayermono))
    ADD_ITEM(
        ADD_KEY(eMappingScenario_Preview, eSensorComb_BayerBayer,
            STREAM(PREVIEW)|STREAM(VHDR)|STREAM(VSDOF), SUB_STREAM(NON)),
        ADD_VALUE(EFeature_Preview_vsdof_bayerbayer))
    ADD_ITEM(
        ADD_KEY(eMappingScenario_Preview, eSensorComb_BayerMono,
            STREAM(PREVIEW)|STREAM(VHDR)|STREAM(VSDOF), SUB_STREAM(NON)),
        ADD_VALUE(EFeature_Preview_vsdof_bayermono))
    ADD_ITEM(
        ADD_KEY(eMappingScenario_Preview, eSensorComb_BayerBayer,
            STREAM(PREVIEW)|STREAM(EIS)|STREAM(VHDR)|STREAM(VSDOF),
            SUB_STREAM(NON)),
        ADD_VALUE(EFeature_Preview_vsdof_eis_bayerbayer))
    ADD_ITEM(
        ADD_KEY(eMappingScenario_Preview, eSensorComb_BayerMono,
            STREAM(PREVIEW)|STREAM(EIS)|STREAM(VHDR)|STREAM(VSDOF),
            SUB_STREAM(NON)),
        ADD_VALUE(EFeature_Preview_vsdof_eis_bayermono))

    // Streaming: Video
    ADD_ITEM(
        ADD_KEY(eMappingScenario_Video, eSensorComb_Single,
            STREAM(VIDEO), SUB_STREAM(NON)),
        ADD_VALUE(EFeature_Video))
    ADD_ITEM(
        ADD_KEY(eMappingScenario_Video, eSensorComb_Single,
            STREAM(VIDEO)|STREAM(EIS), SUB_STREAM(NON)),
        ADD_VALUE(EFeature_Video_eis))
    ADD_ITEM(
        ADD_KEY(eMappingScenario_Video, eSensorComb_Single,
            STREAM(VIDEO)|STREAM(VHDR), SUB_STREAM(NON)),
        ADD_VALUE(EFeature_Video_vhdr))
    ADD_ITEM(
        ADD_KEY(eMappingScenario_Video, eSensorComb_Single,
            STREAM(VIDEO)|STREAM(E2EHDR), SUB_STREAM(NON)),
        ADD_VALUE(EFeature_Video_e2ehdr))
    ADD_ITEM(
        ADD_KEY(eMappingScenario_Video, eSensorComb_Single,
            STREAM(VIDEO)|STREAM(VIDEO_AINR), SUB_STREAM(NON)),
        ADD_VALUE(EFeature_Video_ainr))
    ADD_ITEM(
        ADD_KEY(eMappingScenario_Video, eSensorComb_Single,
            STREAM(VIDEO)|STREAM(EIS)|STREAM(VHDR), SUB_STREAM(NON)),
        ADD_VALUE(EFeature_Video_eis_vhdr))
    ADD_ITEM(
        ADD_KEY(eMappingScenario_Video, eSensorComb_Single,
            STREAM(VIDEO)|STREAM(EIS)|STREAM(VIDEO_AINR), SUB_STREAM(NON)),
        ADD_VALUE(EFeature_Video_ainr))
    ADD_ITEM(
        ADD_KEY(eMappingScenario_Video, eSensorComb_Single,
            STREAM(VIDEO)|STREAM(VHDR)|STREAM(E2EHDR), SUB_STREAM(NON)),
        ADD_VALUE(EFeature_Video_vhdr_e2ehdr))
    ADD_ITEM(
        ADD_KEY(eMappingScenario_Video, eSensorComb_Single,
            STREAM(VIDEO)|STREAM(VHDR)|STREAM(VIDEO_AINR), SUB_STREAM(NON)),
        ADD_VALUE(EFeature_Video_ainr_vhdr))
    ADD_ITEM(
        ADD_KEY(eMappingScenario_Video, eSensorComb_Single,
            STREAM(VIDEO)|STREAM(EIS)|STREAM(VHDR)|STREAM(E2EHDR),
            SUB_STREAM(NON)),
        ADD_VALUE(EFeature_Video_eis_vhdr_e2ehdr))
    ADD_ITEM(
        ADD_KEY(eMappingScenario_Video, eSensorComb_Single,
            STREAM(VIDEO)|STREAM(EIS)|STREAM(VHDR)|STREAM(VIDEO_AINR),
            SUB_STREAM(NON)),
        ADD_VALUE(EFeature_Video_ainr_vhdr))

    // VSDOF
    ADD_ITEM(
        ADD_KEY(eMappingScenario_Video, eSensorComb_BayerBayer,
            STREAM(VIDEO)|STREAM(VSDOF), SUB_STREAM(NON)),
        ADD_VALUE(EFeature_Video_vsdof_bayerbayer))
    ADD_ITEM(
        ADD_KEY(eMappingScenario_Video, eSensorComb_BayerMono,
            STREAM(VIDEO)|STREAM(VSDOF), SUB_STREAM(NON)),
        ADD_VALUE(EFeature_Video_vsdof_bayermono))
    ADD_ITEM(
        ADD_KEY(eMappingScenario_Video, eSensorComb_BayerBayer,
            STREAM(VIDEO)|STREAM(EIS)|STREAM(VSDOF), SUB_STREAM(NON)),
        ADD_VALUE(EFeature_Video_vsdof_eis_bayerbayer))
    ADD_ITEM(
        ADD_KEY(eMappingScenario_Video, eSensorComb_BayerMono,
            STREAM(VIDEO)|STREAM(EIS)|STREAM(VSDOF), SUB_STREAM(NON)),
        ADD_VALUE(EFeature_Video_vsdof_eis_bayermono))
    ADD_ITEM(
        ADD_KEY(eMappingScenario_Video, eSensorComb_BayerBayer,
            STREAM(VIDEO)|STREAM(VHDR)|STREAM(VSDOF), SUB_STREAM(NON)),
        ADD_VALUE(EFeature_Video_vsdof_bayerbayer))
    ADD_ITEM(
        ADD_KEY(eMappingScenario_Video, eSensorComb_BayerMono,
            STREAM(VIDEO)|STREAM(VHDR)|STREAM(VSDOF), SUB_STREAM(NON)),
        ADD_VALUE(EFeature_Video_vsdof_bayermono))
    ADD_ITEM(
        ADD_KEY(eMappingScenario_Video, eSensorComb_BayerBayer,
            STREAM(VIDEO)|STREAM(EIS)|STREAM(VHDR)|STREAM(VSDOF),
            SUB_STREAM(NON)),
        ADD_VALUE(EFeature_Video_vsdof_eis_bayerbayer))
    ADD_ITEM(
        ADD_KEY(eMappingScenario_Video, eSensorComb_BayerMono,
            STREAM(VIDEO)|STREAM(EIS)|STREAM(VHDR)|STREAM(VSDOF),
            SUB_STREAM(NON)),
        ADD_VALUE(EFeature_Video_vsdof_eis_bayermono))
MTK_FEATURE_MAPPING_TABLE_END()
#undef STREAM
#undef SUB_STREAM

#define CAP(f) NSCam::NSPipelinePlugin::MTK_FEATURE_##f
#define SUB_CAP(f) NSCam::NSPipelinePlugin::MTK_SUB_FEATURE_##f
#define CAP_NO_FEATURE NSCam::NSPipelinePlugin::NO_FEATURE_NORMAL

MTK_CAPTURE_FEATURE_MAPPING_TABLE_START()
    // Capture: Default camera behavior (R2Y, R2R, R2J)
    ADD_ITEM(
        ADD_KEY(eMappingScenario_Capture, eSensorComb_Single,
            CAP_NO_FEATURE, SUB_CAP(NON)),
        ADD_VALUE(EFeature_Capture_simple))
    ADD_ITEM(
        ADD_KEY(eMappingScenario_Capture, eSensorComb_Single,
            CAP(CSHOT), SUB_CAP(NON)),
        ADD_VALUE(EFeature_Capture_cshot))
    ADD_ITEM(
        ADD_KEY(eMappingScenario_Capture, eSensorComb_Single,
            CAP(CSHOT)|CAP(NR), SUB_CAP(NON)),
        ADD_VALUE(EFeature_Capture_cshot_lpnr))
    ADD_ITEM(
        ADD_KEY(eMappingScenario_Capture, eSensorComb_Single,
            CAP(NR), SUB_CAP(NON)),
        ADD_VALUE(EFeature_Capture_lpnr))
    ADD_ITEM(
        ADD_KEY(eMappingScenario_Capture, eSensorComb_Single,
            CAP(REMOSAIC), SUB_CAP(NON)),
        ADD_VALUE(EFeature_Capture_remosaic))
    ADD_ITEM(
        ADD_KEY(eMappingScenario_Capture, eSensorComb_Single,
            CAP(REMOSAIC)|CAP(NR), SUB_CAP(NON)),
        ADD_VALUE(EFeature_Capture_remosaic_single_nr))
    ADD_ITEM(
        ADD_KEY(eMappingScenario_Capture, eSensorComb_Single,
            CAP(MFNR), SUB_CAP(NON)),
        ADD_VALUE(EFeature_Capture_mfnr))
    ADD_ITEM(
        ADD_KEY(eMappingScenario_Capture, eSensorComb_Single,
            CAP(MFNR)|CAP(NR), SUB_CAP(NON)),
        ADD_VALUE(EFeature_Capture_mfnr_single_nr))
    ADD_ITEM(
        ADD_KEY(eMappingScenario_Capture, eSensorComb_Single,
            CAP(REMOSAIC)|CAP(MFNR), SUB_CAP(NON)),
        ADD_VALUE(EFeature_Capture_remosaic_mfnr))
    ADD_ITEM(
        ADD_KEY(eMappingScenario_Capture, eSensorComb_Single,
            CAP(REMOSAIC)|CAP(MFNR)|CAP(NR), SUB_CAP(NON)),
        ADD_VALUE(EFeature_Capture_remosaic_mfnr_single_nr))
    ADD_ITEM(
        ADD_KEY(eMappingScenario_Capture, eSensorComb_Single,
            CAP(AINR), SUB_CAP(NON)),
        ADD_VALUE(EFeature_Capture_ainr))
    ADD_ITEM(
        ADD_KEY(eMappingScenario_Capture, eSensorComb_Single,
            CAP(AINR)|CAP(NR), SUB_CAP(NON)),
        ADD_VALUE(EFeature_Capture_ainr))
    ADD_ITEM(
        ADD_KEY(eMappingScenario_Capture, eSensorComb_Single,
            CAP(AINR)|CAP(AISHUTTER1), SUB_CAP(NON)),
        ADD_VALUE(EFeature_Capture_aishutter1))  // deprecate after ISP7
    ADD_ITEM(
        ADD_KEY(eMappingScenario_Capture, eSensorComb_Single,
            CAP(AINR)|CAP(AISHUTTER1)|CAP(NR), SUB_CAP(NON)),
        ADD_VALUE(EFeature_Capture_aishutter1))  // deprecate after ISP7
    ADD_ITEM(
        ADD_KEY(eMappingScenario_Capture, eSensorComb_Single,
            CAP(AIHDR), SUB_CAP(NON)),
        ADD_VALUE(EFeature_Capture_aihdr_se))
    ADD_ITEM(
        ADD_KEY(eMappingScenario_Capture, eSensorComb_Single,
            CAP(AIHDR)|CAP(NR), SUB_CAP(NON)),
        ADD_VALUE(EFeature_Capture_aihdr_se))
    ADD_ITEM(
        ADD_KEY(eMappingScenario_Capture, eSensorComb_Single,
            CAP(AIHDR), SUB_CAP(AIFR)),
        ADD_VALUE(EFeature_Capture_aihdr_se_aifr))
    ADD_ITEM(
        ADD_KEY(eMappingScenario_Capture, eSensorComb_Single,
            CAP(AIHDR)|CAP(NR), SUB_CAP(AIFR)),
        ADD_VALUE(EFeature_Capture_aihdr_se_aifr))
    ADD_ITEM(
        ADD_KEY(eMappingScenario_Capture, eSensorComb_Single,
            CAP(AIHDR), SUB_CAP(NE)),
        ADD_VALUE(EFeature_Capture_aihdr_ne))
    ADD_ITEM(
        ADD_KEY(eMappingScenario_Capture, eSensorComb_Single,
            CAP(AIHDR)|CAP(NR), SUB_CAP(NE)),
        ADD_VALUE(EFeature_Capture_aihdr_ne))
    ADD_ITEM(
        ADD_KEY(eMappingScenario_Capture, eSensorComb_Single,
            CAP(AIHDR), SUB_CAP(NE)|SUB_CAP(AIFR)),
        ADD_VALUE(EFeature_Capture_aihdr_ne_aifr))
    ADD_ITEM(
        ADD_KEY(eMappingScenario_Capture, eSensorComb_Single,
            CAP(AIHDR)|CAP(NR), SUB_CAP(NE)|SUB_CAP(AIFR)),
        ADD_VALUE(EFeature_Capture_aihdr_ne_aifr))
    ADD_ITEM(
        ADD_KEY(eMappingScenario_Capture, eSensorComb_Single,
            CAP(AISHUTTER2), SUB_CAP(NON)),
        ADD_VALUE(EFeature_Capture_aimotion_unblur_ldr))
    ADD_ITEM(
        ADD_KEY(eMappingScenario_Capture, eSensorComb_Single,
            CAP(AISHUTTER2)|CAP(NR), SUB_CAP(NON)),
        ADD_VALUE(EFeature_Capture_aimotion_unblur_ldr))
    ADD_ITEM(
        ADD_KEY(eMappingScenario_Capture, eSensorComb_Single,
            CAP(AISHUTTER2), SUB_CAP(HDR)),
        ADD_VALUE(EFeature_Capture_aimotion_unblur_hdr))
    ADD_ITEM(
        ADD_KEY(eMappingScenario_Capture, eSensorComb_Single,
            CAP(AISHUTTER2)|CAP(NR), SUB_CAP(HDR)),
        ADD_VALUE(EFeature_Capture_aimotion_unblur_hdr))
    ADD_ITEM(
        ADD_KEY(eMappingScenario_Capture, eSensorComb_Single,
            CAP(AISHUTTER2), SUB_CAP(AIFR)),
        ADD_VALUE(EFeature_Capture_aimotion_unblur_ldr_aifr))
    ADD_ITEM(
        ADD_KEY(eMappingScenario_Capture, eSensorComb_Single,
            CAP(AISHUTTER2)|CAP(NR), SUB_CAP(AIFR)),
        ADD_VALUE(EFeature_Capture_aimotion_unblur_ldr_aifr))
    ADD_ITEM(
        ADD_KEY(eMappingScenario_Capture, eSensorComb_Single,
            CAP(AISHUTTER2), SUB_CAP(HDR)|SUB_CAP(AIFR)),
        ADD_VALUE(EFeature_Capture_aimotion_unblur_hdr_aifr))
    ADD_ITEM(
        ADD_KEY(eMappingScenario_Capture, eSensorComb_Single,
            CAP(AISHUTTER2)|CAP(NR), SUB_CAP(HDR)|SUB_CAP(AIFR)),
        ADD_VALUE(EFeature_Capture_aimotion_unblur_hdr_aifr))

    // Capture: YUV Reprocessing (APP YUV in / YUV out)
    ADD_ITEM(
        ADD_KEY(eMappingScenario_Yuv_Reprocessing, eSensorComb_Single,
            CAP_NO_FEATURE, SUB_CAP(NON)),
        ADD_VALUE(EFeature_Capture_yuv_reprocessing_default))
    ADD_ITEM(
        ADD_KEY(eMappingScenario_Yuv_Reprocessing, eSensorComb_Single,
            CAP(NR), SUB_CAP(NON)),
        ADD_VALUE(EFeature_Capture_yuv_reprocessing_with_single_nr))

    // Capture: YUV Encode Jpeg (APP YUV in / JPEG out)
    ADD_ITEM(
        ADD_KEY(eMappingScenario_Yuv_Encode_Jpeg, eSensorComb_Single,
            CAP_NO_FEATURE, SUB_CAP(HDR)),
        ADD_VALUE(EFeature_Capture_yuv_encode_jpeg_default))
    ADD_ITEM(
        ADD_KEY(eMappingScenario_Yuv_Encode_Jpeg, eSensorComb_Single,
            CAP_NO_FEATURE, SUB_CAP(AIFR)),
        ADD_VALUE(EFeature_Capture_yuv_encode_jpeg_default))
    ADD_ITEM(
        ADD_KEY(eMappingScenario_Yuv_Encode_Jpeg, eSensorComb_Single,
            CAP_NO_FEATURE, SUB_CAP(HDR)|SUB_CAP(AIFR)),
        ADD_VALUE(EFeature_Capture_yuv_encode_jpeg_default))
    ADD_ITEM(
        ADD_KEY(eMappingScenario_Yuv_Encode_Jpeg, eSensorComb_Single,
            CAP_NO_FEATURE, SUB_CAP(NON)),
        ADD_VALUE(EFeature_Capture_yuv_encode_jpeg_default))
    ADD_ITEM(
        ADD_KEY(eMappingScenario_Yuv_Encode_Jpeg, eSensorComb_Single,
            CAP(NR), SUB_CAP(NON)),
        ADD_VALUE(EFeature_Capture_yuv_encode_jpeg_with_single_nr))
    ADD_ITEM(
        ADD_KEY(eMappingScenario_Yuv_Encode_Jpeg, eSensorComb_Single,
            CAP(NR), SUB_CAP(HDR)),
        ADD_VALUE(EFeature_Capture_yuv_encode_jpeg_with_single_nr))
    ADD_ITEM(
        ADD_KEY(eMappingScenario_Yuv_Encode_Jpeg, eSensorComb_Single,
            CAP(NR), SUB_CAP(AIFR)),
        ADD_VALUE(EFeature_Capture_yuv_encode_jpeg_with_single_nr))
    ADD_ITEM(
        ADD_KEY(eMappingScenario_Yuv_Encode_Jpeg, eSensorComb_Single,
            CAP(NR), SUB_CAP(HDR)|SUB_CAP(AIFR)),
        ADD_VALUE(EFeature_Capture_yuv_encode_jpeg_with_single_nr))
MTK_FEATURE_MAPPING_TABLE_END()
#undef CAP
#undef SUB_CAP
#undef CAP_NO_FEATURE
