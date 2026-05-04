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

#ifndef AAA_ISPHAL_SRC_V4_ISP_INTERPOLATION_FW_TNR_ISP_TNRFW_H_
#define AAA_ISPHAL_SRC_V4_ISP_INTERPOLATION_FW_TNR_ISP_TNRFW_H_
#ifdef _WIN32
// =========== TNR_LOCAL_SIMULATION ===========
#include <vector>
#include "./isp_swtnr_list_Param.h"
#include "./mtk_img_reg_user.h"
#include "./isp7_fw_me_dll.h"
#include "./tnr_hw_reg.h"
#else
#include <../fw_me/isp7_fw_me_dll.h>
#include <BasicModule/auto/isp/isp_db_Type.h>
#include <camera_custom_isp_nvram.h>
#include <camsys/mtk_cam_metabuf.h>  // metabuffer
#include <imgsys/mtk_img_metabuf.h>  // metabuffer
#include <vector>
#endif

struct TNR_SW_EXIF {
  int32_t SW_TNR_GENERAL;
  int32_t SW_TNR_COMPENSATION;
  int32_t SW_TNR_ESTIMATION;
  int32_t SW_TNR_DETECTION;
  int32_t SW_TNR_MAPPING;
  int32_t SW_TNR_BLENDING;
  int32_t SW_TNR_ALPHA0;
  int32_t SW_TNR_ALPHA1;
  int32_t SW_TNR_ALPHA2;
  int32_t SW_TNR_ALPHA3;
  int32_t SW_TNR_ALPHA4;
  int32_t SW_TNR_ALPHA5;
  int32_t SW_TNR_ITUNE;
  int32_t SW_TNR_MULTISCALE_ROLLING0;
  int32_t SW_TNR_MULTISCALE_ROLLING1;
  int32_t SW_TNR_MULTISCALE_ROLLING2;
  int32_t SW_TNR_MS_ROLL_THRESHOLD0;
  int32_t SW_TNR_MS_ROLL_THRESHOLD1;
  int32_t SW_TNR_MULTISCALE_ACCUMULATION0;
  int32_t SW_TNR_MULTISCALE_ACCUMULATION1;
  int32_t SW_TNR_MULTISCALE_ACCUMULATION2;
  int32_t SW_TNR_FREQUENCY_THRESHOLD0;
  int32_t SW_TNR_FREQUENCY_THRESHOLD1;
  int32_t SW_TNR_GRADIENT_THRESHOLD0;
  int32_t SW_TNR_GRADIENT_THRESHOLD1;
  int32_t SW_TNR_GRADIENT_THRESHOLD2;
  int32_t SW_TNR_MEAN_THRESHOLD0;
  int32_t SW_TNR_MEAN_THRESHOLD1;
  int32_t SW_TNR_MEAN_THRESHOLD2;
  int32_t SW_TNR_RESIDUE_THRESHOLD0;
  int32_t SW_TNR_RESIDUE_THRESHOLD1;
  int32_t SW_TNR_RESIDUE_THRESHOLD2;
  int32_t SW_TNR_BRIGHTNESS_COMPENSATION0;
  int32_t SW_TNR_LUMINANCE_ENHANCEMENT3;
  int32_t SW_TNR_LUMINANCE_ENHANCEMENT0;
  int32_t SW_TNR_LUMINANCE_ENHANCEMENT1;
  int32_t SW_TNR_LUMINANCE_ENHANCEMENT2;
  int32_t SW_TNR_TEXTURE_CONFIDENCE2;
  int32_t SW_TNR_TEXTURE_CONFIDENCE3;
  int32_t SW_TNR_TEXTURE_CONFIDENCE0;
  int32_t SW_TNR_TEXTURE_CONFIDENCE1;
  int32_t SW_TNR_VAR_THD_CUR_SCALE0;
  int32_t SW_TNR_VAR_THD_CUR_SCALE1;
  int32_t SW_TNR_VAR_THD_CUR_SCALE2;
  int32_t SW_TNR_VAR_THD_CUR_SCALE3;
  int32_t SW_TNR_VAR_THD_CUR_SCALE4;
  int32_t SW_TNR_VAR_THD_CUR_SCALE5;
  int32_t SW_TNR_VAR_CUR_UB0;
  int32_t SW_TNR_VAR_CUR_UB1;
  int32_t SW_TNR_VAR_THD0_PRE_SCALE0;
  int32_t SW_TNR_VAR_THD1_PRE_SCALE0;
  int32_t SW_TNR_VAR_THD2_PRE_SCALE0;
  int32_t SW_TNR_VAR_THD3_PRE_SCALE0;
  int32_t SW_TNR_VAR_THD0_PRE_SCALE1;
  int32_t SW_TNR_VAR_THD1_PRE_SCALE1;
  int32_t SW_TNR_VAR_THD2_PRE_SCALE1;
  int32_t SW_TNR_VAR_THD3_PRE_SCALE1;
  int32_t SW_TNR_VAR_THD0_PRE_SCALE2;
  int32_t SW_TNR_VAR_THD1_PRE_SCALE2;
  int32_t SW_TNR_VAR_THD2_PRE_SCALE2;
  int32_t SW_TNR_VAR_THD3_PRE_SCALE2;
  int32_t SW_TNR_VAR_THD0_PRE_SCALE3;
  int32_t SW_TNR_VAR_THD1_PRE_SCALE3;
  int32_t SW_TNR_VAR_THD2_PRE_SCALE3;
  int32_t SW_TNR_VAR_THD3_PRE_SCALE3;
  int32_t SW_TNR_VAR_THD0_PRE_SCALE4;
  int32_t SW_TNR_VAR_THD1_PRE_SCALE4;
  int32_t SW_TNR_VAR_THD2_PRE_SCALE4;
  int32_t SW_TNR_VAR_THD3_PRE_SCALE4;
  int32_t SW_TNR_VAR_THD0_PRE_SCALE5;
  int32_t SW_TNR_VAR_THD1_PRE_SCALE5;
  int32_t SW_TNR_VAR_THD2_PRE_SCALE5;
  int32_t SW_TNR_VAR_THD3_PRE_SCALE5;
  int32_t SW_TNR_VAR_UB_PRE_SCALE0;
  int32_t SW_TNR_VAR_UB_PRE_SCALE1;
  int32_t SW_TNR_VAR_UB_PRE_SCALE2;
  int32_t SW_TNR_VAR_UB_PRE_SCALE3;
  int32_t SW_TNR_VAR_UB_PRE_SCALE4;
  int32_t SW_TNR_VAR_UB_PRE_SCALE5;
  int32_t SW_TNR_EDGE_CONFIDENCE0;
  int32_t SW_TNR_EDGE_CONFIDENCE1;
  int32_t SW_TNR_GLOBAL_FREQUENCY0;
  int32_t SW_TNR_GLOBAL_FREQUENCY1;
  int32_t SW_TNR_GLOBAL_FREQUENCY2;
  int32_t SW_TNR_MOTION_DETECTION0;
  int32_t SW_TNR_MOTION_DETECTION1;
  int32_t SW_TNR_FREQUENCY_DIFFERENCE0;
  int32_t SW_TNR_FREQUENCY_DIFFERENCE1;
  int32_t SW_TNR_FREQUENCY_DIFFERENCE2;
  int32_t SW_TNR_FD_KERNEL0;
  int32_t SW_TNR_FD_KERNEL1;
  int32_t SW_TNR_FD_KERNEL2;
  int32_t SW_TNR_FD_KERNEL3;
  int32_t SW_TNR_FD_KERNEL4;
  int32_t SW_TNR_FD_KERNEL5;
  int32_t SW_TNR_FD_KERNEL6;
  int32_t SW_TNR_FD_KERNEL7;
  int32_t SW_TNR_FREQUENCY_ADAPTIVE0;
  int32_t SW_TNR_FREQUENCY_ADAPTIVE1;
  int32_t SW_TNR_FREQUENCY_ADAPTIVE2;
  int32_t SW_TNR_FREQUENCY_ADAPTIVE3;
  int32_t SW_TNR_FREQUENCY_ADAPTIVE4;
  int32_t SW_TNR_GRADIENT_DIFFERENCE0;
  int32_t SW_TNR_GRADIENT_DIFFERENCE1;
  int32_t SW_TNR_GRADIENT_DIFFERENCE2;
  int32_t SW_TNR_GD_VARIANCE0;
  int32_t SW_TNR_GD_VARIANCE1;
  int32_t SW_TNR_GD_VARIANCE2;
  int32_t SW_TNR_GRADIENT_DIFFERENCE3;
  int32_t SW_TNR_GRADIENT_DIFFERENCE4;
  int32_t SW_TNR_GRADIENT_DIFFERENCE5;
  int32_t SW_TNR_GRADIENT_DIFFERENCE6;
  int32_t SW_TNR_GRADIENT_DIFFERENCE7;
  int32_t SW_TNR_GRADIENT_ADAPTIVE0;
  int32_t SW_TNR_GRADIENT_ADAPTIVE1;
  int32_t SW_TNR_GRADIENT_ADAPTIVE2;
  int32_t SW_TNR_GRADIENT_ADAPTIVE3;
  int32_t SW_TNR_GRADIENT_ADAPTIVE4;
  int32_t SW_TNR_MEAN_DIFFERENCE0;
  int32_t SW_TNR_MEAN_DIFFERENCE1;
  int32_t SW_TNR_MEAN_DIFFERENCE2;
  int32_t SW_TNR_MEAN_DIFFERENCE3;
  int32_t SW_TNR_MEAN_DIFFERENCE4;
  int32_t SW_TNR_MD_VARIANCE0;
  int32_t SW_TNR_MD_VARIANCE1;
  int32_t SW_TNR_MD_VARIANCE2;
  int32_t SW_TNR_MEAN_DIFFERENCE5;
  int32_t SW_TNR_MEAN_DIFFERENCE6;
  int32_t SW_TNR_MEAN_DIFFERENCE7;
  int32_t SW_TNR_RD_Y_VARIANCE0;
  int32_t SW_TNR_RD_Y_VARIANCE1;
  int32_t SW_TNR_RD_Y_VARIANCE2;
  int32_t SW_TNR_RD_UV_VARIANCE0;
  int32_t SW_TNR_RD_UV_VARIANCE1;
  int32_t SW_TNR_RD_UV_VARIANCE2;
  int32_t SW_TNR_MEAN_DIFFERENCE8;
  int32_t SW_TNR_MEAN_DIFFERENCE9;
  int32_t SW_TNR_MEAN_DIFFERENCE10;
  int32_t SW_TNR_MEAN_DIFFERENCE11;
  int32_t SW_TNR_MEAN_ADAPTIVE0;
  int32_t SW_TNR_MEAN_ADAPTIVE1;
  int32_t SW_TNR_MEAN_ADAPTIVE2;
  int32_t SW_TNR_MEAN_ADAPTIVE3;
  int32_t SW_TNR_MEAN_ADAPTIVE4;
  int32_t SW_TNR_MLA0;
  int32_t SW_TNR_MLA1;
  int32_t SW_TNR_MLA2;
  int32_t SW_TNR_MVP0;
  int32_t SW_TNR_MVP1;
  int32_t SW_TNR_MVP2;
  int32_t SW_TNR_MOTION_ACCUMULATION0;
  int32_t SW_TNR_MOTION_ACCUMULATION1;
  int32_t SW_TNR_MOTION_ACCUMULATION2;
  int32_t SW_TNR_MOTION_ACCUMULATION3;
  int32_t SW_TNR_MOTION_ACCUMULATION;
  int32_t SW_TNR_BLENDING_THRESHOLD0;
  int32_t SW_TNR_BLENDING_THRESHOLD1;
  int32_t SW_TNR_BLENDING_THRESHOLD2;
  int32_t SW_TNR_BLENDING_THRESHOLD3;
  int32_t SW_TNR_BLENDING_THRESHOLD4;
  int32_t SW_TNR_BLENDING_THRESHOLD5;
  int32_t SW_TNR_BLENDING_THRESHOLD6;
  int32_t SW_TNR_BLENDING_THRESHOLD7;
  int32_t SW_TNR_BLENDING_THRESHOLD8;
  int32_t SW_TNR_BLENDING_THRESHOLD9;
  int32_t SW_TNR_BLENDING_THRESHOLD10;
  int32_t SW_TNR_BLENDING_THRESHOLD11;
  int32_t SW_TNR_ENHANCEMENT_RATE;
  int32_t SW_TNR_LUMINANCE_CONTROL0;
  int32_t SW_TNR_LUMINANCE_CONTROL1;
  int32_t SW_TNR_SHADING_LINK;
  int32_t SW_TNR_ALPHA_MAPPING0;
  int32_t SW_TNR_ALPHA_MAPPING1;
  int32_t SW_TNR_ALPHA_MAPPING2;
  int32_t SW_TNR_ALPHA_MAPPING3;
  int32_t SW_TNR_ALPHA_MAPPING4;
  int32_t SW_TNR_ALPHA_MAPPING5;
  int32_t SW_TNR_ALPHA_MAPPING6;
  int32_t SW_TNR_DYNAMIC_ALPHA0;
  int32_t SW_TNR_DYNAMIC_ALPHA1;
  int32_t SW_TNR_DYNAMIC_ALPHA2;
  int32_t SW_TNR_DYNAMIC_ALPHA3;
  int32_t SW_TNR_DYNAMIC_ALPHA4;
  int32_t SW_TNR_DYNAMIC_ALPHA5;
  int32_t SW_TNR_DYNAMIC_ALPHA6;
  int32_t SW_TNR_DYNAMIC_ALPHA7;
  int32_t SW_TNR_DYNAMIC_ALPHA8;
  int32_t SW_TNR_DYNAMIC_ALPHA9;
  int32_t SW_TNR_DYNAMIC_ALPHA10;
  int32_t SW_TNR_DYNAMIC_ALPHA11;
  int32_t SW_TNR_DYNAMIC_ALPHA12;
  int32_t SW_TNR_DYNAMIC_ALPHA13;
  int32_t SW_TNR_DYNAMIC_ALPHA14;
  int32_t SW_TNR_DYNAMIC_ALPHA15;
  int32_t SW_TNR_DYNAMIC_ALPHA16;
  int32_t SW_TNR_DYNAMIC_ALPHA17;
  int32_t SW_TNR_WEIGHTING_CONVERSION;
  int32_t SW_TNR_STNLM_BLENDING0;
  int32_t SW_TNR_STNLM_BLENDING1;
  int32_t SW_TNR_STNLM_BLENDING2;
  int32_t SW_TNR_STNLM_BLENDING3;
  int32_t SW_TNR_STNLM_BLENDING4;
  int32_t SW_TNR_STNLM_BLENDING5;
  int32_t SW_TNR_STNLM_BLENDING6;
  int32_t SW_TNR_STNLM_BLENDING7;
  int32_t SW_TNR_STNLM_BLENDING8;
  int32_t SW_TNR_STNLM_BLENDING9;
  int32_t SW_TNR_STNLM_BLENDING10;
  int32_t SW_TNR_STNLM_BLENDING11;
  int32_t SW_TNR_STNLM_BLENDING12;
  int32_t SW_TNR_STNLM_BLENDING13;
  int32_t SW_TNR_STNLM_BLENDING14;
  int32_t SW_TNR_STNLM_BLENDING15;
  int32_t SW_TNR_STNLM_BLENDING16;
  int32_t SW_TNR_STNLM_BLENDING17;
  int32_t SW_TNR_FALLBACK_MIXING0;
  int32_t SW_TNR_FALLBACK_MIXING1;
  int32_t SW_TNR_FALLBACK_MIXING2;
  int32_t SW_TNR_FALLBACK;
  int32_t SW_TNR_GUIDE;
  int32_t SW_TNR_UPNR_IMG0;
  int32_t SW_TNR_UPNR_IMG1;
  int32_t SW_TNR_UPNR_IMG2;
  int32_t SW_TNR_UPNR_IMG3;
  int32_t SW_TNR_UPNR_IMG4;
  int32_t SW_TNR_RSV_A;
  int32_t SW_TNR_RSV_B;
  int32_t SW_TNR_RSV_C;
  int32_t SW_TNR_RSV_D;
  int32_t SW_TNR_RSV_E;
  int32_t SW_TNR_RSV_F;
  int32_t SW_TNR_RSV_G;
  int32_t SW_TNR_RSV_H;
};

class isp_tnrfw {
 public:
  isp_tnrfw()
      : logen(0),
        TNR_gfExpMax{0},
        first_in(1),
        pre_TNR_SE_STRENGTH(0),
        pre_SE_Curve{0},
        pre_LE_GAMMA0{0},
        pre_LE_GAMMA1{0},
        pre_LE_GAMMA2{0},
        pre_LE_GAMMA3{0},
        pre_LE_GAMMA4{0},
        pre_LE_GAMMA5{0},
        scale0_first_in(1),
        scale1_first_in(1),
        scale2_first_in(1),
        scale3_first_in(1),
        scale4_first_in(1),
        scale5_first_in(1),
        pre_GF_EXP_MAX(0),
        pre_TNR_LE_GAMMA0(0),
        pre_TNR_LE_GAMMA1(0),
        pre_TNR_LE_GAMMA2(0),
        pre_TNR_LE_GAMMA3(0),
        pre_TNR_LE_GAMMA4(0),
        pre_TNR_LE_GAMMA5(0),
        BD_THD0_L_Y(0),
        BD_THD0_H_Y(0),
        BD_THD1_L_Y(0),
        BD_THD1_H_Y(0),
        pre_TNR_FD_SLK_WEIGHT(0),
        pre_TNR_FD_SLK_RATE_INV(0),
        FD_SLK_UPDATE(0),
        FD_SLK_WEIGHT(0),
        FD_SLK_RATE_INV(0),
        FD_SLK_RATE{0},
        pre_TNR_GD_VAR{0},
        pre_TNR_GD_VAR0(0),
        pre_TNR_GD_VAR1(0),
        pre_TNR_GD_VAR2(0),
        pre_TNR_GD_VAR3(0),
        pre_TNR_GD_VAR4(0),
        pre_TNR_GD_VAR5(0),
        GDS_THDS{0},
        GDS_WGTS{0},
        GDS_SLOPS{0},
        pre_GD_FILTER_STD{0},
        pre_TNR_GD_SLK_WEIGHT(0),
        pre_TNR_GD_SLK_RATE_INV(0),
        GD_SLK_UPDATE(0),
        GD_SLK_WEIGHT(0),
        GD_SLK_RATE_INV(0),
        GD_SLK_RATE{0},
        pre_TNR_MD_VAR{0},
        pre_TNR_MD_VAR0(0),
        pre_TNR_MD_VAR1(0),
        pre_TNR_MD_VAR2(0),
        pre_TNR_MD_VAR3(0),
        pre_TNR_MD_VAR4(0),
        pre_TNR_MD_VAR5(0),
        MDS_THDS{0},
        MDS_WGTS{0},
        MDS_SLOPS{0},
        pre_MD_FILTER_STD{0},
        pre_TNR_MD_SLK_WEIGHT(0),
        pre_TNR_MD_SLK_RATE_INV(0),
        MD_SLK_UPDATE(0),
        MD_SLK_WEIGHT(0),
        MD_SLK_RATE_INV(0),
        MD_SLK_RATE{0},
        pre_TNR_RD_VAR_Y{0},
        pre_TNR_RD_Y_VAR0(0),
        pre_TNR_RD_Y_VAR1(0),
        pre_TNR_RD_Y_VAR2(0),
        pre_TNR_RD_Y_VAR3(0),
        pre_TNR_RD_Y_VAR4(0),
        pre_TNR_RD_Y_VAR5(0),
        RDS_THDS_Y{0},
        RDS_WGTS_Y{0},
        RDS_SLOPS_Y{0},
        pre_RD_STD_Y{0},
        pre_TNR_RD_VAR_UV{0},
        pre_TNR_RD_UV_VAR0(0),
        pre_TNR_RD_UV_VAR1(0),
        pre_TNR_RD_UV_VAR2(0),
        pre_TNR_RD_UV_VAR3(0),
        pre_TNR_RD_UV_VAR4(0),
        pre_TNR_RD_UV_VAR5(0),
        RDS_THDS_UV{0},
        RDS_WGTS_UV{0},
        RDS_SLOPS_UV{0},
        pre_RD_STD_UV{0},
        pre_TNR_RD_SLK_WEIGHT(0),
        pre_TNR_RD_SLK_RATE_INV(0),
        RD_SLK_UPDATE(0),
        RD_SLK_WEIGHT(0),
        RD_SLK_RATE_INV(0),
        RD_SLK_RATE{0} {}

  ~isp_tnrfw() {}

  void TNR_SW2HW(isp_swtnr_Param& rTNR_SW,
                 mtk_img_uapi_regmap_raw_tnr& rTNR_HW,
                 int scale_total,
                 int scale_index,
                 int frame_index,
                 const FW_ME_FST* fw_me_fst,
                 int* curveTCY,
                 TNR_SW_EXIF* rExif_info,
                 int DS_MODE);

  void TNR_SW2HW_BasicSetting(isp_swtnr_Param& rTNR_SW,
                              mtk_img_uapi_regmap_raw_tnr& rTNR_HW,
                              int scale_total,
                              int scale_index,
                              int scale_index_original,
                              int frame_index,
                              const FW_ME_FST* fw_me_fst,
                              int* curveTCY,
                              int DS_MODE);

  void TNR_SW2HW_CompensationStage(isp_swtnr_Param& rTNR_SW,
                                   mtk_img_uapi_regmap_raw_tnr& rTNR_HW,
                                   int scale_total,
                                   int scale_index,
                                   int scale_index_original,
                                   int frame_index,
                                   const FW_ME_FST* fw_me_fst,
                                   int* curveTCY,
                                   int DS_MODE);

  void TNR_SW2HW_EstimationStage(isp_swtnr_Param& rTNR_SW,
                                 mtk_img_uapi_regmap_raw_tnr& rTNR_HW,
                                 int scale_total,
                                 int scale_index,
                                 int scale_index_original,
                                 int frame_index,
                                 const FW_ME_FST* fw_me_fst,
                                 int* curveTCY,
                                 int DS_MODE);

  void TNR_SW2HW_DetectionStage(isp_swtnr_Param& rTNR_SW,
                                mtk_img_uapi_regmap_raw_tnr& rTNR_HW,
                                int scale_total,
                                int scale_index,
                                int scale_index_original,
                                int frame_index,
                                const FW_ME_FST* fw_me_fst,
                                int* curveTCY,
                                int DS_MODE);

  void TNR_SW2HW_MappingStage(isp_swtnr_Param& rTNR_SW,
                              mtk_img_uapi_regmap_raw_tnr& rTNR_HW,
                              int scale_total,
                              int scale_index,
                              int scale_index_original,
                              int frame_index,
                              const FW_ME_FST* fw_me_fst,
                              int* curveTCY,
                              int DS_MODE);

  void TNR_SW2HW_BlendingStage(isp_swtnr_Param& rTNR_SW,
                               mtk_img_uapi_regmap_raw_tnr& rTNR_HW,
                               int scale_total,
                               int scale_index,
                               int scale_index_original,
                               int frame_index,
                               const FW_ME_FST* fw_me_fst,
                               int* curveTCY,
                               int DS_MODE);

  void TNR_DetectionFD(isp_swtnr_Param& rTNR_SW,
                       mtk_img_uapi_regmap_raw_tnr& rTNR_HW,
                       int scale_total,
                       int scale_index,
                       int scale_index_original,
                       int frame_index,
                       const FW_ME_FST* fw_me_fst,
                       int* curveTCY,
                       int DS_MODE);

  void TNR_DetectionGD(isp_swtnr_Param& rTNR_SW,
                       mtk_img_uapi_regmap_raw_tnr& rTNR_HW,
                       int scale_total,
                       int scale_index,
                       int scale_index_original,
                       int frame_index,
                       const FW_ME_FST* fw_me_fst,
                       int* curveTCY,
                       int DS_MODE);

  void TNR_DetectionMD(isp_swtnr_Param& rTNR_SW,
                       mtk_img_uapi_regmap_raw_tnr& rTNR_HW,
                       int scale_total,
                       int scale_index,
                       int scale_index_original,
                       int frame_index,
                       const FW_ME_FST* fw_me_fst,
                       int* curveTCY,
                       int DS_MODE);

  void TNR_DetectionRD(isp_swtnr_Param& rTNR_SW,
                       mtk_img_uapi_regmap_raw_tnr& rTNR_HW,
                       int scale_total,
                       int scale_index,
                       int scale_index_original,
                       int frame_index,
                       const FW_ME_FST* fw_me_fst,
                       int* curveTCY,
                       int DS_MODE);

  void TNR_GFMaxCurve(isp_swtnr_Param& rTNR_SW,
                      mtk_img_uapi_regmap_raw_tnr& rTNR_HW);

  void TNR_GFMinCurve(isp_swtnr_Param& rTNR_SW,
                      mtk_img_uapi_regmap_raw_tnr& rTNR_HW);

  void TNR_HW_ForceTuning(isp_swtnr_Param& rTNR_SW,
                          mtk_img_uapi_regmap_raw_tnr& rTNR_HW);

  void TNR_SW_ForceTuning_Part0(isp_swtnr_Param& rTNR_SW,
                                mtk_img_uapi_regmap_raw_tnr& rTNR_HW);

  void TNR_SW_ForceTuning_Part1(isp_swtnr_Param& rTNR_SW,
                                mtk_img_uapi_regmap_raw_tnr& rTNR_HW);

  void TNR_SW_ForceTuning_Part2(isp_swtnr_Param& rTNR_SW,
                                mtk_img_uapi_regmap_raw_tnr& rTNR_HW);

  void TNR_SW_ForceTuning_Part3(isp_swtnr_Param& rTNR_SW,
                                mtk_img_uapi_regmap_raw_tnr& rTNR_HW);

  void TNR_LECurve(mtk_img_uapi_regmap_raw_tnr& rTNR_HW, int* curve);

 private:
  void TNR_SW2HW_DetectionStage_0(isp_swtnr_Param& rTNR_SW,
                                  mtk_img_uapi_regmap_raw_tnr& rTNR_HW,
                                  int scale_total,
                                  int scale_index,
                                  int scale_index_original,
                                  int frame_index,
                                  const FW_ME_FST* fw_me_fst,
                                  int* curveTCY,
                                  int DS_MODE);

  void TNR_SW2HW_DetectionStage_1(isp_swtnr_Param& rTNR_SW,
                                  mtk_img_uapi_regmap_raw_tnr& rTNR_HW,
                                  int scale_total,
                                  int scale_index,
                                  int scale_index_original,
                                  int frame_index,
                                  const FW_ME_FST* fw_me_fst,
                                  int* curveTCY,
                                  int DS_MODE);

  void TNR_SW2HW_DetectionStage_2(isp_swtnr_Param& rTNR_SW,
                                  mtk_img_uapi_regmap_raw_tnr& rTNR_HW,
                                  int scale_total,
                                  int scale_index,
                                  int scale_index_original,
                                  int frame_index,
                                  const FW_ME_FST* fw_me_fst,
                                  int* curveTCY,
                                  int DS_MODE);

  void TNR_DetectionRD_0(isp_swtnr_Param& rTNR_SW,
                         mtk_img_uapi_regmap_raw_tnr& rTNR_HW,
                         int scale_total,
                         int scale_index,
                         int scale_index_original,
                         int frame_index,
                         const FW_ME_FST* fw_me_fst,
                         int* curveTCY,
                         int DS_MODE);

  void TNR_DetectionRD_1(isp_swtnr_Param& rTNR_SW,
                         mtk_img_uapi_regmap_raw_tnr& rTNR_HW,
                         int scale_total,
                         int scale_index,
                         int scale_index_original,
                         int frame_index,
                         const FW_ME_FST* fw_me_fst,
                         int* curveTCY,
                         int DS_MODE);

  void TNR_DetectionRD_2(isp_swtnr_Param& rTNR_SW,
                         mtk_img_uapi_regmap_raw_tnr& rTNR_HW,
                         int scale_total,
                         int scale_index,
                         int scale_index_original,
                         int frame_index,
                         const FW_ME_FST* fw_me_fst,
                         int* curveTCY,
                         int DS_MODE);

  void TNR_DetectionMD_0(isp_swtnr_Param& rTNR_SW,
                         mtk_img_uapi_regmap_raw_tnr& rTNR_HW,
                         int scale_total,
                         int scale_index,
                         int scale_index_original,
                         int frame_index,
                         const FW_ME_FST* fw_me_fst,
                         int* curveTCY,
                         int DS_MODE);

  void TNR_DetectionMD_1(isp_swtnr_Param& rTNR_SW,
                         mtk_img_uapi_regmap_raw_tnr& rTNR_HW,
                         int scale_total,
                         int scale_index,
                         int scale_index_original,
                         int frame_index,
                         const FW_ME_FST* fw_me_fst,
                         int* curveTCY,
                         int DS_MODE);

  void TNR_DetectionMD_2(isp_swtnr_Param& rTNR_SW,
                         mtk_img_uapi_regmap_raw_tnr& rTNR_HW,
                         int scale_total,
                         int scale_index,
                         int scale_index_original,
                         int frame_index,
                         const FW_ME_FST* fw_me_fst,
                         int* curveTCY,
                         int DS_MODE);

  bool logen;
  int TNR_gfExpMax[256];
  // int curve255[1792];
  int first_in;
  int pre_TNR_SE_STRENGTH;
  int pre_SE_Curve[65];
  int pre_LE_GAMMA0[256];
  int pre_LE_GAMMA1[256];
  int pre_LE_GAMMA2[256];
  int pre_LE_GAMMA3[256];
  int pre_LE_GAMMA4[256];
  int pre_LE_GAMMA5[256];
  int scale0_first_in, scale1_first_in, scale2_first_in, scale3_first_in,
      scale4_first_in, scale5_first_in;
  int pre_GF_EXP_MAX;
  int pre_TNR_LE_GAMMA0, pre_TNR_LE_GAMMA1, pre_TNR_LE_GAMMA2,
      pre_TNR_LE_GAMMA3, pre_TNR_LE_GAMMA4, pre_TNR_LE_GAMMA5;
  int BD_THD0_L_Y, BD_THD0_H_Y, BD_THD1_L_Y, BD_THD1_H_Y;
  // FD
  int pre_TNR_FD_SLK_WEIGHT, pre_TNR_FD_SLK_RATE_INV, FD_SLK_UPDATE;
  float FD_SLK_WEIGHT, FD_SLK_RATE_INV, FD_SLK_RATE[6];
  // GD
  int pre_TNR_GD_VAR[6], pre_TNR_GD_VAR0, pre_TNR_GD_VAR1;
  int pre_TNR_GD_VAR2, pre_TNR_GD_VAR3, pre_TNR_GD_VAR4, pre_TNR_GD_VAR5;
  float GDS_THDS[24], GDS_WGTS[4], GDS_SLOPS[24], pre_GD_FILTER_STD[12];
  int pre_TNR_GD_SLK_WEIGHT, pre_TNR_GD_SLK_RATE_INV, GD_SLK_UPDATE;
  float GD_SLK_WEIGHT, GD_SLK_RATE_INV, GD_SLK_RATE[6];
  // MD
  int pre_TNR_MD_VAR[6], pre_TNR_MD_VAR0, pre_TNR_MD_VAR1;
  int pre_TNR_MD_VAR2, pre_TNR_MD_VAR3, pre_TNR_MD_VAR4, pre_TNR_MD_VAR5;
  float MDS_THDS[24], MDS_WGTS[4], MDS_SLOPS[24], pre_MD_FILTER_STD[12];
  int pre_TNR_MD_SLK_WEIGHT, pre_TNR_MD_SLK_RATE_INV, MD_SLK_UPDATE;
  float MD_SLK_WEIGHT, MD_SLK_RATE_INV, MD_SLK_RATE[6];
  // RD
  int pre_TNR_RD_VAR_Y[6], pre_TNR_RD_Y_VAR0, pre_TNR_RD_Y_VAR1;
  int pre_TNR_RD_Y_VAR2, pre_TNR_RD_Y_VAR3, pre_TNR_RD_Y_VAR4;
  int pre_TNR_RD_Y_VAR5;
  float RDS_THDS_Y[24], RDS_WGTS_Y[4], RDS_SLOPS_Y[24], pre_RD_STD_Y[12];
  int pre_TNR_RD_VAR_UV[6], pre_TNR_RD_UV_VAR0, pre_TNR_RD_UV_VAR1;
  int pre_TNR_RD_UV_VAR2, pre_TNR_RD_UV_VAR3, pre_TNR_RD_UV_VAR4;
  int pre_TNR_RD_UV_VAR5;
  float RDS_THDS_UV[24], RDS_WGTS_UV[4], RDS_SLOPS_UV[24], pre_RD_STD_UV[12];
  int pre_TNR_RD_SLK_WEIGHT, pre_TNR_RD_SLK_RATE_INV, RD_SLK_UPDATE;
  float RD_SLK_WEIGHT, RD_SLK_RATE_INV, RD_SLK_RATE[6];
};

#ifdef _WIN32
#else
namespace NSIspTuning {
void TNR_SW2HW_MFNR(isp_swtnr_Param& rTNR_SW,                 // SW reg settings
                    mtk_img_uapi_regmap_raw_tnr& rTNR_HW,     // HW reg settings
                    mtk_img_uapi_tnr_param_prot& rTNR_PARAM,  // tnr param
                    int scale_total,
                    int scale_index,
                    int frame_total,
                    int frame_index,
                    int fall_back_rate,  // From ME FW
                    const int* curveTCY);
}  // namespace NSIspTuning
#endif

#endif  // AAA_ISPHAL_SRC_V4_ISP_INTERPOLATION_FW_TNR_ISP_TNRFW_H_
