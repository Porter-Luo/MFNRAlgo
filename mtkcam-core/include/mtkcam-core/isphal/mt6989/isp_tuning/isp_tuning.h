/* Copyright Statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein
 * is confidential and proprietary to MediaTek Inc. and/or its licensors.
 * Without the prior written permission of MediaTek inc. and/or its licensors,
 * any reproduction, modification, use or disclosure of MediaTek Software,
 * and information contained herein, in whole or in part, shall be strictly prohibited.
 */
/* MediaTek Inc. (C) 2010. All rights reserved.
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

/********************************************************************************************
 *     LEGAL DISCLAIMER
 *
 *     (Header of MediaTek Software/Firmware Release or Documentation)
 *
 *     BY OPENING OR USING THIS FILE, BUYER HEREBY UNEQUIVOCALLY ACKNOWLEDGES AND AGREES
 *     THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK SOFTWARE") RECEIVED
 *     FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO BUYER ON AN "AS-IS" BASIS
 *     ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL WARRANTIES, EXPRESS OR IMPLIED,
 *     INCLUDING BUT NOT LIMITED TO THE IMPLIED WARRANTIES OF MERCHANTABILITY, FITNESS FOR
 *     A PARTICULAR PURPOSE OR NONINFRINGEMENT. NEITHER DOES MEDIATEK PROVIDE ANY WARRANTY
 *     WHATSOEVER WITH RESPECT TO THE SOFTWARE OF ANY THIRD PARTY WHICH MAY BE USED BY,
 *     INCORPORATED IN, OR SUPPLIED WITH THE MEDIATEK SOFTWARE, AND BUYER AGREES TO LOOK
 *     ONLY TO SUCH THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO. MEDIATEK SHALL ALSO
 *     NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE RELEASES MADE TO BUYER'S SPECIFICATION
 *     OR TO CONFORM TO A PARTICULAR STANDARD OR OPEN FORUM.
 *
 *     BUYER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND CUMULATIVE LIABILITY WITH
 *     RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER WILL BE, AT MEDIATEK'S OPTION,
TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT ISSUE, OR REFUND ANY SOFTWARE LICENSE
 *     FEES OR SERVICE CHARGE PAID BY BUYER TO MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 *     THE TRANSACTION CONTEMPLATED HEREUNDER SHALL BE CONSTRUED IN ACCORDANCE WITH THE LAWS
 *     OF THE STATE OF CALIFORNIA, USA, EXCLUDING ITS CONFLICT OF LAWS PRINCIPLES.
 ************************************************************************************************/
#ifndef INCLUDE_MTKCAM_CORE_ISPHAL_MT6989_ISP_TUNING_ISP_TUNING_H_
#define INCLUDE_MTKCAM_CORE_ISPHAL_MT6989_ISP_TUNING_ISP_TUNING_H_

#include <map>

#include "isp_tuning/isp_tuning_sensor.h"
#include "tuning_mapping/cam_idx_struct_ext.h"

#define ISP_STANDARD_CCM_ACC (9)

#define ISP_STANDARD_GGM_ENDVAR (1023)

#define ISP_STANDARD_C2G_CNV_00 (512)   // 512
#define ISP_STANDARD_C2G_CNV_01 (0)     // 0
#define ISP_STANDARD_C2G_CNV_02 (718)   // 718
#define ISP_STANDARD_C2G_CNV_10 (512)   // 512
#define ISP_STANDARD_C2G_CNV_11 (1872)  // -176
#define ISP_STANDARD_C2G_CNV_12 (1682)  // -366
#define ISP_STANDARD_C2G_CNV_20 (512)   // 512
#define ISP_STANDARD_C2G_CNV_21 (907)   // 907
#define ISP_STANDARD_C2G_CNV_22 (0)     // 0

#define ISP_STANDARD_G2C_CNV_00 (153)   // 153
#define ISP_STANDARD_G2C_CNV_01 (301)   // 301
#define ISP_STANDARD_G2C_CNV_02 (58)    // 58
#define ISP_STANDARD_G2C_CNV_10 (1962)  // -86
#define ISP_STANDARD_G2C_CNV_11 (1878)  // -170
#define ISP_STANDARD_G2C_CNV_12 (256)   // 256
#define ISP_STANDARD_G2C_CNV_20 (256)   // 256
#define ISP_STANDARD_G2C_CNV_21 (1834)  // -214
#define ISP_STANDARD_G2C_CNV_22 (2006)  // -42


#define ISP_HDR10P_C2G_CNV_00 (512)   // 512
#define ISP_HDR10P_C2G_CNV_01 (0)     // 0
#define ISP_HDR10P_C2G_CNV_02 (755)   // 755
#define ISP_HDR10P_C2G_CNV_10 (512)   // 512
#define ISP_HDR10P_C2G_CNV_11 (1964)  // -84
#define ISP_HDR10P_C2G_CNV_12 (1755)  // -293
#define ISP_HDR10P_C2G_CNV_20 (512)   // 512
#define ISP_HDR10P_C2G_CNV_21 (963)   // 963
#define ISP_HDR10P_C2G_CNV_22 (0)     // 0

#define ISP_HDR10P_G2C_CNV_00 (135)   // 135
#define ISP_HDR10P_G2C_CNV_01 (347)   // 347
#define ISP_HDR10P_G2C_CNV_02 (30)    // 30
#define ISP_HDR10P_G2C_CNV_10 (1977)  // -71
#define ISP_HDR10P_G2C_CNV_11 (1863)  // -185
#define ISP_HDR10P_G2C_CNV_12 (256)   // 256
#define ISP_HDR10P_G2C_CNV_20 (256)   // 256
#define ISP_HDR10P_G2C_CNV_21 (1813)  // -235
#define ISP_HDR10P_G2C_CNV_22 (2027)  // -21

#define ISP_DEFAULT_CRM_BIT (14)
#define ISP_DEFAULT_DRZ1N_PATH_SELECT (MTK_CAM_UAPI_DRZH1N_SEL_FROM_DRZ3_4)

namespace NSIspTuning {


/*******************************************************************************
*
*******************************************************************************/
typedef enum MERROR_ENUM {
    MERR_OK         = 0,
    MERR_UNKNOWN    = 0x80000000,  // Unknown error
    MERR_UNSUPPORT,
    MERR_BAD_PARAM,
    MERR_BAD_CTRL_CODE,
    MERR_BAD_FORMAT,
    MERR_BAD_ISP_DRV,
    MERR_BAD_NVRAM_DRV,
    MERR_BAD_SENSOR_DRV,
    MERR_BAD_SYSRAM_DRV,
    MERR_SET_ISP_REG,
    MERR_NO_MEM,
    MERR_NO_SYSRAM_MEM,
    MERR_NO_RESOURCE,
    MERR_CUSTOM_DEFAULT_INDEX_NOT_FOUND,
    MERR_CUSTOM_NOT_READY,
    MERR_PREPARE_HW,
    MERR_APPLY_TO_HW,
    MERR_CUSTOM_ISO_ENV_ERR,
    MERR_CUSTOM_CT_ENV_ERR
} MERROR_ENUM_T;

/*******************************************************************************
* Operation Mode
*******************************************************************************/
typedef enum {
    EOperMode_Normal    = 0,
    EOperMode_PureRaw,
    EOperMode_Meta,
    EOperMode_EM,
    EOperMpde_Factory
} EOperMode_T;

typedef enum {
    ERawType_Proc = 0,
    ERawType_Pure = 1,
    ERawType_PartialProc_afterBPC = 2
} ERawType_T;

typedef enum {
    ERaw2Yuv      = 0,
    EYuv2Yuv      = 1,
    ERaw2Yuv_MONO = 5  // without CamInfo
} EP2IN_FMT_T;

typedef enum {
    ENormalUpdate      = 0,
    EPartKeep          = 1,
    EAllKeep           = 2,
    ELPCNR_8Bit_Pass1  = 3,
    ELPCNR_8Bit_Pass2  = 4,
    EContinuousShots   = 5,
    ELPCNR_10Bit_Pass1 = 6,
    ELPCNR_10Bit_Pass2 = 7,
    EIdenditySetting   = 8,
} EP2UPDATE_MODE;

typedef enum {
    EHWHDRType_None = 0,
    EHWHDRType_mStream = 1,
    EHWHDRType_Stagger2 = 2,
    EHWHDRType_Stagger3 = 3
} EHWHDRType_T;

/*******************************************************************************
* VHDR operator bit
*******************************************************************************/

enum EExposure_T {
  EExposure_OFF,
  EExposure_NE,
  EExposure_SE,
  EExposure_ME,
  EExposure_NUM
};

struct vhdr_operator_info {
  EExposure_T exp_mode;
  unsigned int operator_bit;
};

struct vhdr_operator_infos {
  uint32_t crm_operator_bit;
  vhdr_operator_info r1;
  vhdr_operator_info r2;
  vhdr_operator_info r3;
  uint32_t er_mapping;
};

#define INIT_VHDR_TBL_ELEMENT(sensorFeature, crm_op_bit, r1_exp, r1_op_bit, \
                              r2_exp, r2_op_bit, r3_exp, r3_op_bit,         \
                              mapping)                                      \
{sensorFeature, {.crm_operator_bit = crm_op_bit,                            \
                 .r1 = {.exp_mode = r1_exp, .operator_bit = r1_op_bit},     \
                 .r2 = {.exp_mode = r2_exp, .operator_bit = r2_op_bit},     \
                 .r3 = {.exp_mode = r3_exp, .operator_bit = r3_op_bit},     \
                 .er_mapping = mapping}}

static const std::map<ESensorFeature_T, vhdr_operator_infos>
  vhdr_mapping_tbl_sup_2_exp = {
  // R1
  INIT_VHDR_TBL_ELEMENT(ESensorFeature_rcfg_1exp_ne, 14,
                        EExposure_NE, 16, EExposure_OFF, 0, EExposure_OFF, 0,
                        0),
  INIT_VHDR_TBL_ELEMENT(ESensorFeature_dcg_2exp_dcg12, 14,
                        EExposure_NE, 18, EExposure_OFF, 0, EExposure_OFF, 0,
                        0),
  INIT_VHDR_TBL_ELEMENT(ESensorFeature_dcg_2exp_dcg14, 14,
                        EExposure_NE, 20, EExposure_OFF, 0, EExposure_OFF, 0,
                        0),
  INIT_VHDR_TBL_ELEMENT(ESensorFeature_tcg_3exp_tcg16, 18,
                        EExposure_NE, 20, EExposure_OFF, 0, EExposure_OFF, 0,
                        0),
  INIT_VHDR_TBL_ELEMENT(ESensorFeature_tcg_3exp_tcg18, 18,
                        EExposure_NE, 20, EExposure_OFF, 0, EExposure_OFF, 0,
                        0),
  INIT_VHDR_TBL_ELEMENT(ESensorFeature_fc_2exp_mqd12, 14,
                        EExposure_NE, 18, EExposure_OFF, 0, EExposure_OFF, 0,
                        0),
  INIT_VHDR_TBL_ELEMENT(ESensorFeature_fc_2exp_mqd14, 14,
                        EExposure_NE, 20, EExposure_OFF, 0, EExposure_OFF, 0,
                        0),
  // R1 + R2
  INIT_VHDR_TBL_ELEMENT(ESensorFeature_ms_2exp_se_ne, 14,
                        EExposure_NE, 16, EExposure_SE, 16, EExposure_OFF, 0,
                        0),
  INIT_VHDR_TBL_ELEMENT(ESensorFeature_ms_2exp_ne_se, 14,
                        EExposure_NE, 16, EExposure_SE, 16, EExposure_OFF, 0,
                        0),
  INIT_VHDR_TBL_ELEMENT(ESensorFeature_stg_2exp_ne_se, 14,
                        EExposure_NE, 16, EExposure_SE, 16, EExposure_OFF, 0,
                        0),
  INIT_VHDR_TBL_ELEMENT(ESensorFeature_fmtfc_2exp_ne_se, 14,
                        EExposure_NE, 16, EExposure_SE, 16, EExposure_OFF, 0,
                        0),
  INIT_VHDR_TBL_ELEMENT(ESensorFeature_fc_2exp_quad, 14,
                        EExposure_NE, 16, EExposure_SE, 16, EExposure_OFF, 0,
                        0),
  INIT_VHDR_TBL_ELEMENT(ESensorFeature_dcg_3exp_dcg12_sge, 14,
                        EExposure_NE, 16, EExposure_SE, 14, EExposure_OFF, 0,
                        0),
  INIT_VHDR_TBL_ELEMENT(ESensorFeature_dcg_3exp_dcg14_sge, 14,
                        EExposure_NE, 16, EExposure_SE, 12, EExposure_OFF, 0,
                        0),
  INIT_VHDR_TBL_ELEMENT(ESensorFeature_dcg_2exp_hcg_lcg, 14,
                        EExposure_NE, 16, EExposure_SE, 16, EExposure_OFF, 0,
                        0),
  INIT_VHDR_TBL_ELEMENT(ESensorFeature_qdol4_4exp_mqd12_mqd12, 14,
                        EExposure_NE, 16, EExposure_SE, 16, EExposure_OFF, 0,
                        0),
  INIT_VHDR_TBL_ELEMENT(ESensorFeature_qdol4_4exp_mqd14_mqd14, 14,
                        EExposure_NE, 16, EExposure_SE, 16, EExposure_OFF, 0,
                        0),
  INIT_VHDR_TBL_ELEMENT(ESensorFeature_lbmf_2exp_se_ne, 14,
                        EExposure_NE, 16, EExposure_SE, 16, EExposure_OFF, 0,
                        0),
  INIT_VHDR_TBL_ELEMENT(ESensorFeature_lbmf_2exp_ne_se, 14,
                        EExposure_NE, 16, EExposure_SE, 16, EExposure_OFF, 0,
                        0),
};

static const std::map<ESensorFeature_T, vhdr_operator_infos>
  vhdr_mapping_tbl_sup_3_exp = {
  // R1
  INIT_VHDR_TBL_ELEMENT(ESensorFeature_rcfg_1exp_ne, 14,
                        EExposure_NE, 12, EExposure_OFF, 0, EExposure_OFF, 0,
                        0),
  INIT_VHDR_TBL_ELEMENT(ESensorFeature_dcg_2exp_dcg12, 14,
                        EExposure_NE, 18, EExposure_OFF, 0, EExposure_OFF, 0,
                        0),
  INIT_VHDR_TBL_ELEMENT(ESensorFeature_dcg_2exp_dcg14, 14,
                        EExposure_NE, 20, EExposure_OFF, 0, EExposure_OFF, 0,
                        0),
  INIT_VHDR_TBL_ELEMENT(ESensorFeature_tcg_3exp_tcg16, 18,
                        EExposure_NE, 20, EExposure_OFF, 0, EExposure_OFF, 0,
                        0),
  INIT_VHDR_TBL_ELEMENT(ESensorFeature_tcg_3exp_tcg18, 18,
                        EExposure_NE, 20, EExposure_OFF, 0, EExposure_OFF, 0,
                        0),
  INIT_VHDR_TBL_ELEMENT(ESensorFeature_fc_2exp_mqd12, 14,
                        EExposure_NE, 18, EExposure_OFF, 0, EExposure_OFF, 0,
                        0),
  INIT_VHDR_TBL_ELEMENT(ESensorFeature_fc_2exp_mqd14, 14,
                        EExposure_NE, 20, EExposure_OFF, 0, EExposure_OFF, 0,
                        0),
  // R1 + R2
  INIT_VHDR_TBL_ELEMENT(ESensorFeature_ms_2exp_se_ne, 14,
                        EExposure_NE, 16, EExposure_SE, 16, EExposure_OFF, 0,
                        0),
  INIT_VHDR_TBL_ELEMENT(ESensorFeature_ms_2exp_ne_se, 14,
                        EExposure_NE, 16, EExposure_SE, 16, EExposure_OFF, 0,
                        0),
  INIT_VHDR_TBL_ELEMENT(ESensorFeature_stg_2exp_ne_se, 14,
                        EExposure_NE, 12, EExposure_SE, 12, EExposure_OFF, 0,
                        0),
  INIT_VHDR_TBL_ELEMENT(ESensorFeature_fmtfc_2exp_ne_se, 14,
                        EExposure_NE, 12, EExposure_SE, 12, EExposure_OFF, 0,
                        0),
  INIT_VHDR_TBL_ELEMENT(ESensorFeature_fc_2exp_quad, 14,
                        EExposure_NE, 12, EExposure_SE, 12, EExposure_OFF, 0,
                        0),
  INIT_VHDR_TBL_ELEMENT(ESensorFeature_dcg_3exp_dcg12_sge, 14,
                        EExposure_NE, 16, EExposure_SE, 14, EExposure_OFF, 0,
                        0),
  INIT_VHDR_TBL_ELEMENT(ESensorFeature_dcg_3exp_dcg14_sge, 14,
                        EExposure_NE, 16, EExposure_SE, 12, EExposure_OFF, 0,
                        0),
  INIT_VHDR_TBL_ELEMENT(ESensorFeature_dcg_2exp_hcg_lcg, 14,
                        EExposure_NE, 12, EExposure_SE, 12, EExposure_OFF, 0,
                        0),
  INIT_VHDR_TBL_ELEMENT(ESensorFeature_qdol4_4exp_mqd12_mqd12, 14,
                        EExposure_NE, 16, EExposure_SE, 16, EExposure_OFF, 0,
                        0),
  INIT_VHDR_TBL_ELEMENT(ESensorFeature_qdol4_4exp_mqd14_mqd14, 14,
                        EExposure_NE, 16, EExposure_SE, 16, EExposure_OFF, 0,
                        0),
  INIT_VHDR_TBL_ELEMENT(ESensorFeature_lbmf_2exp_se_ne, 14,
                        EExposure_NE, 12, EExposure_SE, 12, EExposure_OFF, 0,
                        0),
  INIT_VHDR_TBL_ELEMENT(ESensorFeature_lbmf_2exp_ne_se, 14,
                        EExposure_NE, 12, EExposure_SE, 12, EExposure_OFF, 0,
                        0),
  // R1 + R2 + R3
  INIT_VHDR_TBL_ELEMENT(ESensorFeature_stg_3exp_ne_me_se, 14,
                        EExposure_NE, 12, EExposure_SE, 12, EExposure_ME, 12,
                        1),
  INIT_VHDR_TBL_ELEMENT(ESensorFeature_lbmf_3exp_se_me_ne, 14,
                        EExposure_NE, 12, EExposure_SE, 12, EExposure_ME, 12,
                        1),
  INIT_VHDR_TBL_ELEMENT(ESensorFeature_lbmf_3exp_ne_me_se, 14,
                        EExposure_NE, 12, EExposure_SE, 12, EExposure_ME, 12,
                        1),
  INIT_VHDR_TBL_ELEMENT(ESensorFeature_fmtfc_3exp_ne_me_se, 14,
                        EExposure_NE, 12, EExposure_SE, 12, EExposure_ME, 12,
                        1),
  INIT_VHDR_TBL_ELEMENT(ESensorFeature_fc_3exp_quad, 14,
                        EExposure_NE, 12, EExposure_SE, 12, EExposure_ME, 12,
                        1),
  INIT_VHDR_TBL_ELEMENT(ESensorFeature_dcg_3exp_hcg_lcg_sge, 14,
                        EExposure_NE, 12, EExposure_SE, 12, EExposure_ME, 12,
                        1),
  INIT_VHDR_TBL_ELEMENT(ESensorFeature_tcg_3exp_hcg_mcg_lcg, 14,
                        EExposure_NE, 12, EExposure_SE, 12, EExposure_ME, 12,
                        1),
};

};  // namespace NSIspTuning

#endif  // INCLUDE_MTKCAM_CORE_ISPHAL_MT6989_ISP_TUNING_ISP_TUNING_H_

