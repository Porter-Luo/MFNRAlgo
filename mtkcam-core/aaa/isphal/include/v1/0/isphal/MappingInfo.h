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

#ifndef AAA_ISPHAL_INCLUDE_V1_0_ISPHAL_MAPPINGINFO_H_
#define AAA_ISPHAL_INCLUDE_V1_0_ISPHAL_MAPPINGINFO_H_

#include <isphal/utils/Size.h>
#include <isphal/utils/ImageFormats.h>
#include <mtkcam-interfaces/isphal/Buffer.h>    // mtk::isphal::Buffer
#include <mtkcam-interfaces/isphal/Predefines.h>  // MTK_ISPHAL_ALIGN_DEFAULT

// custom
// TODO(MTK): Yang decouple custom folder from the outside of sandbox
// #include <isp_tuning/ver1/isp_tuning_custom.h>  // eISP_FEATURE_TOP_CONTROL

#include <cstdint>  // uint32_t, int32_t
#include <bitset>  // std::bitset

namespace mtk {
namespace isphal {
namespace v1_0 {

enum EFrontBin_T {
    EFrontBin_No,
    EFrontBin_Yes,
    EFrontBin_NUM,
};

enum ESize_T {
    ESize_SIZE_00,
    ESize_SIZE_01,
    ESize_SIZE_02,
    ESize_SIZE_03,
    ESize_NUM,
};

enum EFlash_T {
    EFlash_No,
    EFlash_MainFlash,
    EFlash_PreFlash,
    EFlash_Torch,
    EFlash_NUM,
};

enum EApp_T {
    EApp_MTKCam,
    EApp_Facebook,
    EApp_Line,
    EApp_QQ,
    EApp_Wechat,
    EApp_Skype,
    EApp_Normal,
    EApp_Professional,
    EApp_FaceBeauty,
    EApp_HDR,
    EApp_Panorama,
    EApp_Video,
    EApp_3rd_party,
    EApp_END2ENDHDR,
    EApp_NUM,
};

enum EFaceDetection_T {
    EFaceDetection_No,
    EFaceDetection_Yes,
    EFaceDetection_NUM,
};

enum ECustom_00_T {
    ECustom_00_Custom_00_00,
    ECustom_00_Custom_00_01,
    ECustom_00_Custom_00_02,
    ECustom_00_NUM,
};

enum ECustom_01_T {
    ECustom_01_Custom_01_00,
    ECustom_01_Custom_01_01,
    ECustom_01_Custom_01_02,
    ECustom_01_NUM,
};

enum EZoom_T {
    EZoom_IDX_00,
    EZoom_IDX_01,
    EZoom_IDX_02,
    EZoom_IDX_03,
    EZoom_NUM,
};

enum EIspLV_T {
    EIspLV_IDX_00,
    EIspLV_IDX_01,
    EIspLV_IDX_02,
    EIspLV_IDX_03,
    EIspLV_IDX_04,
    EIspLV_IDX_05,
    EIspLV_IDX_06,
    EIspLV_IDX_07,
    EIspLV_IDX_08,
    EIspLV_IDX_09,
    EIspLV_NUM,
};

enum ELV_T {
    ELV_IDX_00,
    ELV_IDX_01,
    ELV_IDX_02,
    ELV_IDX_03,
    ELV_IDX_04,
    ELV_IDX_05,
    ELV_NUM,
};

enum ECT_T {
    ECT_IDX_00,
    ECT_IDX_01,
    ECT_IDX_02,
    ECT_IDX_03,
    ECT_IDX_04,
    ECT_IDX_05,
    ECT_IDX_06,
    ECT_IDX_07,
    ECT_IDX_08,
    ECT_IDX_09,
    ECT_NUM,
};

enum EISO_T {
    EISO_IDX_00,
    EISO_IDX_01,
    EISO_IDX_02,
    EISO_IDX_03,
    EISO_IDX_04,
    EISO_IDX_05,
    EISO_IDX_06,
    EISO_IDX_07,
    EISO_IDX_08,
    EISO_IDX_09,
    EISO_IDX_10,
    EISO_IDX_11,
    EISO_IDX_12,
    EISO_IDX_13,
    EISO_IDX_14,
    EISO_IDX_15,
    EISO_IDX_16,
    EISO_IDX_17,
    EISO_IDX_18,
    EISO_IDX_19,
    EISO_NUM,
};

#define NVRAM_ISP_REGS_ISO_GROUP_NUM    (10)

struct CAM_IDX_QRY_COMB {
    NSIspTuning::EIspProfile_T isp_profile;
    uint32_t eFeature;
    uint32_t eStage;
    uint32_t eCustomTuningHint;
    uint32_t eSensorFeatureMode;
    uint32_t eSensorMode;
    // EFrontBin_T eFrontBin;
    ESize_T eSize;
    EFlash_T eFlash;
    EApp_T eApp;
    EFaceDetection_T eFaceDetection;
    ECustom_00_T eCustom_00;
    ECustom_00_T eCustom_01;
    EZoom_T eZoom_Idx;
    // EIspLV_T eIspLV_Idx;
    ELV_T eLV_Idx;
    ECT_T eCT_Idx;
    EISO_T eISO_Idx[NVRAM_ISP_REGS_ISO_GROUP_NUM];
};

};  // namespace v1_0
};  // namespace isphal
};  // namespace mtk

#endif  // AAA_ISPHAL_INCLUDE_V1_0_ISPHAL_MAPPINGINFO_H_
