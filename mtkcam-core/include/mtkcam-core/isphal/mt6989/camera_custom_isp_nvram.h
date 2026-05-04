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
#ifndef INCLUDE_MTKCAM_CORE_ISPHAL_MT6989_CAMERA_CUSTOM_ISP_NVRAM_H_
#define INCLUDE_MTKCAM_CORE_ISPHAL_MT6989_CAMERA_CUSTOM_ISP_NVRAM_H_

#include <camera_custom_tuning_size.h>
#include <stddef.h>
#include <vector>
#include <map>
#include <string>
#include "MediaTypes.h"
#include "CFG_Camera_File_Max_Size.h"
#include "../../../../hardware/libcamera_3a/libawb_v2_lib/v2_0/include/camera_custom_awb_nvram.h"
#include "tuning_mapping/cam_idx_struct_ext.h"

#ifndef MBOOL
typedef int MBOOL;
#endif
#ifndef int32_t
typedef int int32_t;
#endif

namespace NSIspTuning {

typedef MUINT32 FIELD;

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
// SNR
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

// FaceNR
typedef struct {
  FIELD SNR_SKIN_LINK : 1;    /*  0.. 0, 0x00000001 */
  FIELD rsv_1 : 7;            /*  1.. 7, 0x000000FE */
  FIELD SNR_SKIN_GAIN_HI : 8; /*  8..15, 0x0000FF00 */
  FIELD SNR_SKIN_GAIN_LO : 8; /* 16..23, 0x00FF0000 */
  FIELD rsv_24 : 8;           /* 24..31, 0xFF000000 */
} ISP_SNR_SKIN_CON_T;

typedef union {
  typedef ISP_SNR_SKIN_CON_T reg_t;
  reg_t bits;
  MUINT32 val;
} ISP_NVRAM_SNR_SKIN_CON_T;

typedef struct {
  FIELD SNR_SKIN1_Y_THSL : 8; /*  0.. 7, 0x000000FF */
  FIELD SNR_SKIN1_Y_THH : 8;  /*  8..15, 0x0000FF00 */
  FIELD SNR_SKIN1_Y_THL : 8;  /* 16..23, 0x00FF0000 */
  FIELD rsv_24 : 8;           /* 24..31, 0xFF000000 */
} ISP_SNR_SKIN1_Y_T;

typedef union {
  typedef ISP_SNR_SKIN1_Y_T reg_t;
  reg_t bits;
  MUINT32 val;
} ISP_NVRAM_SNR_SKIN1_Y_T;

typedef struct {
  FIELD SNR_SKIN1_U_THSL : 8; /*  0.. 7, 0x000000FF */
  FIELD SNR_SKIN1_U_THH : 8;  /*  8..15, 0x0000FF00 */
  FIELD SNR_SKIN1_U_THL : 8;  /* 16..23, 0x00FF0000 */
  FIELD rsv_24 : 8;           /* 24..31, 0xFF000000 */
} ISP_SNR_SKIN1_U_T;

typedef union {
  typedef ISP_SNR_SKIN1_U_T reg_t;
  reg_t bits;
  MUINT32 val;
} ISP_NVRAM_SNR_SKIN1_U_T;

typedef struct {
  FIELD SNR_SKIN1_V_THSL : 8; /*  0.. 7, 0x000000FF */
  FIELD SNR_SKIN1_V_THH : 8;  /*  8..15, 0x0000FF00 */
  FIELD SNR_SKIN1_V_THL : 8;  /* 16..23, 0x00FF0000 */
  FIELD rsv_24 : 8;           /* 24..31, 0xFF000000 */
} ISP_SNR_SKIN1_V_T;

typedef union {
  typedef ISP_SNR_SKIN1_V_T reg_t;
  reg_t bits;
  MUINT32 val;
} ISP_NVRAM_SNR_SKIN1_V_T;

typedef struct {
  FIELD SNR_SKIN2_Y_THSL : 8; /*  0.. 7, 0x000000FF */
  FIELD SNR_SKIN2_Y_THH : 8;  /*  8..15, 0x0000FF00 */
  FIELD SNR_SKIN2_Y_THL : 8;  /* 16..23, 0x00FF0000 */
  FIELD rsv_24 : 8;           /* 24..31, 0xFF000000 */
} ISP_SNR_SKIN2_Y_T;

typedef union {
  typedef ISP_SNR_SKIN2_Y_T reg_t;
  reg_t bits;
  MUINT32 val;
} ISP_NVRAM_SNR_SKIN2_Y_T;

typedef struct {
  FIELD SNR_SKIN2_U_THSL : 8; /*  0.. 7, 0x000000FF */
  FIELD SNR_SKIN2_U_THH : 8;  /*  8..15, 0x0000FF00 */
  FIELD SNR_SKIN2_U_THL : 8;  /* 16..23, 0x00FF0000 */
  FIELD rsv_24 : 8;           /* 24..31, 0xFF000000 */
} ISP_SNR_SKIN2_U_T;

typedef union {
  typedef ISP_SNR_SKIN2_U_T reg_t;
  reg_t bits;
  MUINT32 val;
} ISP_NVRAM_SNR_SKIN2_U_T;

typedef struct {
  FIELD SNR_SKIN2_V_THSL : 8; /*  0.. 7, 0x000000FF */
  FIELD SNR_SKIN2_V_THH : 8;  /*  8..15, 0x0000FF00 */
  FIELD SNR_SKIN2_V_THL : 8;  /* 16..23, 0x00FF0000 */
  FIELD rsv_24 : 8;           /* 24..31, 0xFF000000 */
} ISP_SNR_SKIN2_V_T;

typedef union {
  typedef ISP_SNR_SKIN2_V_T reg_t;
  reg_t bits;
  MUINT32 val;
} ISP_NVRAM_SNR_SKIN2_V_T;

typedef struct {
  FIELD SNR_SKIN3_Y_THSL : 8; /*  0.. 7, 0x000000FF */
  FIELD SNR_SKIN3_Y_THH : 8;  /*  8..15, 0x0000FF00 */
  FIELD SNR_SKIN3_Y_THL : 8;  /* 16..23, 0x00FF0000 */
  FIELD rsv_24 : 8;           /* 24..31, 0xFF000000 */
} ISP_SNR_SKIN3_Y_T;

typedef union {
  typedef ISP_SNR_SKIN3_Y_T reg_t;
  reg_t bits;
  MUINT32 val;
} ISP_NVRAM_SNR_SKIN3_Y_T;

typedef struct {
  FIELD SNR_SKIN3_U_THSL : 8; /*  0.. 7, 0x000000FF */
  FIELD SNR_SKIN3_U_THH : 8;  /*  8..15, 0x0000FF00 */
  FIELD SNR_SKIN3_U_THL : 8;  /* 16..23, 0x00FF0000 */
  FIELD rsv_24 : 8;           /* 24..31, 0xFF000000 */
} ISP_SNR_SKIN3_U_T;

typedef union {
  typedef ISP_SNR_SKIN3_U_T reg_t;
  reg_t bits;
  MUINT32 val;
} ISP_NVRAM_SNR_SKIN3_U_T;

typedef struct {
  FIELD SNR_SKIN3_V_THSL : 8; /*  0.. 7, 0x000000FF */
  FIELD SNR_SKIN3_V_THH : 8;  /*  8..15, 0x0000FF00 */
  FIELD SNR_SKIN3_V_THL : 8;  /* 16..23, 0x00FF0000 */
  FIELD rsv_24 : 8;           /* 24..31, 0xFF000000 */
} ISP_SNR_SKIN3_V_T;

typedef union {
  typedef ISP_SNR_SKIN3_V_T reg_t;
  reg_t bits;
  MUINT32 val;
} ISP_NVRAM_SNR_SKIN3_V_T;

typedef union {
  struct {
    ISP_NVRAM_SNR_SKIN_CON_T skin_con;
    ISP_NVRAM_SNR_SKIN1_Y_T skin1_y;
    ISP_NVRAM_SNR_SKIN1_U_T skin1_u;
    ISP_NVRAM_SNR_SKIN1_V_T skin1_v;
    ISP_NVRAM_SNR_SKIN2_Y_T skin2_y;
    ISP_NVRAM_SNR_SKIN2_U_T skin2_u;
    ISP_NVRAM_SNR_SKIN2_V_T skin2_v;
    ISP_NVRAM_SNR_SKIN3_Y_T skin3_y;
    ISP_NVRAM_SNR_SKIN3_U_T skin3_u;
    ISP_NVRAM_SNR_SKIN3_V_T skin3_v;
  };
  enum { COUNT = 10 };
  MUINT32 set[COUNT];
} ISP_NVRAM_SNR_SKIN_T;

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
// CCM
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

typedef struct {
  FIELD CCM_CNV_00 : 13; /*  0..12, 0x00001fff */
  FIELD rsv_13 : 3;      /* 13..15, 0x0000e000 */
  FIELD CCM_CNV_01 : 13; /* 16..28, 0x1fff0000 */
  FIELD rsv_29 : 3;      /* 29..31, 0xe0000000 */
} ISP_CCM_CNV_1_T;

typedef union {
  typedef ISP_CCM_CNV_1_T reg_t;
  reg_t bits;
  MUINT32 val;
} ISP_NVRAM_CCM_CNV_1;

typedef struct {
  FIELD CCM_CNV_02 : 13; /*  0..12, 0x00001fff */
  FIELD rsv_13 : 19;     /* 13..31, 0xffffe000 */
} ISP_CCM_CNV_2_T;

typedef union {
  typedef ISP_CCM_CNV_2_T reg_t;
  reg_t bits;
  MUINT32 val;
} ISP_NVRAM_CCM_CNV_2;

typedef struct {
  FIELD CCM_CNV_10 : 13; /*  0..12, 0x00001fff */
  FIELD rsv_13 : 3;      /* 13..15, 0x0000e000 */
  FIELD CCM_CNV_11 : 13; /* 16..28, 0x1fff0000 */
  FIELD rsv_29 : 3;      /* 29..31, 0xe0000000 */
} ISP_CCM_CNV_3_T;

typedef union {
  typedef ISP_CCM_CNV_3_T reg_t;
  reg_t bits;
  MUINT32 val;
} ISP_NVRAM_CCM_CNV_3;

typedef struct {
  FIELD CCM_CNV_12 : 13; /*  0..12, 0x00001fff */
  FIELD rsv_13 : 19;     /* 13..31, 0xffffe000 */
} ISP_CCM_CNV_4_T;

typedef union {
  typedef ISP_CCM_CNV_4_T reg_t;
  reg_t bits;
  MUINT32 val;
} ISP_NVRAM_CCM_CNV_4;

typedef struct {
  FIELD CCM_CNV_20 : 13; /*  0..12, 0x00001fff */
  FIELD rsv_13 : 3;      /* 13..15, 0x0000e000 */
  FIELD CCM_CNV_21 : 13; /* 16..28, 0x1fff0000 */
  FIELD rsv_29 : 3;      /* 29..31, 0xe0000000 */
} ISP_CCM_CNV_5_T;

typedef union {
  typedef ISP_CCM_CNV_5_T reg_t;
  reg_t bits;
  MUINT32 val;
} ISP_NVRAM_CCM_CNV_5;

typedef struct {
  FIELD CCM_CNV_22 : 13; /*  0..12, 0x00001fff */
  FIELD rsv_13 : 19;     /* 13..31, 0xffffe000 */
} ISP_CCM_CNV_6_T;

typedef union {
  typedef ISP_CCM_CNV_6_T reg_t;
  reg_t bits;
  MUINT32 val;
} ISP_NVRAM_CCM_CNV_6;

typedef union {
  struct {
    ISP_NVRAM_CCM_CNV_1 cnv_1;
    ISP_NVRAM_CCM_CNV_2 cnv_2;
    ISP_NVRAM_CCM_CNV_3 cnv_3;
    ISP_NVRAM_CCM_CNV_4 cnv_4;
    ISP_NVRAM_CCM_CNV_5 cnv_5;
    ISP_NVRAM_CCM_CNV_6 cnv_6;
  };
  enum { COUNT = 6 };
  MUINT32 set[COUNT];
} ISP_NVRAM_CCM_T;

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
// TNCS_TONE
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

enum { BCE_LUT_SIZE = 864 };

};  // namespace NSIspTuning

/*******************************************************************************
* ISP NVRAM parameter
********************************************************************************/
/*
*   CCM NVRAM Param
*/
#define ISP_NVRAM_DYNAMIC_CCM_NUM                       (4)

// FD color param structure
typedef struct {
    MUINT32 u4FD_CM_Enable;
    MUINT32 u4Priority;
    MUINT32 u4Range_W1_Y;
    MUINT32 u4Range_W1_S;
    MUINT32 u4Range_W1_H;
    MUINT32 u4Offset_W1_Y;
    MUINT32 u4Offset_W1_S;
    MUINT32 u4Offset_W1_H;
    MUINT32 u4Range_W2_Y;
    MUINT32 u4Range_W2_S;
    MUINT32 u4Range_W2_H;
    MUINT32 u4Offset_W2_Y;
    MUINT32 u4Offset_W2_S;
    MUINT32 u4Offset_W2_H;
    MUINT32 u4Range_W3_Y;
    MUINT32 u4Range_W3_S;
    MUINT32 u4Range_W3_H;
    MUINT32 u4Offset_W3_Y;
    MUINT32 u4Offset_W3_S;
    MUINT32 u4Offset_W3_H;
    MUINT32 u4Backup_0;
    MUINT32 u4Backup_1;
    MUINT32 u4Backup_2;
    MUINT32 u4Backup_3;
    MUINT32 u4Backup_4;
    MUINT32 u4Backup_5;
    MUINT32 u4Backup_6;
    MUINT32 u4Backup_7;
    MUINT32 u4Backup_8;
    MUINT32 u4Backup_9;
    MUINT32 u4Backup_10;
    MUINT32 u4Backup_11;
    MUINT32 u4Backup_12;
    MUINT32 u4Backup_13;
    MUINT32 u4Backup_14;
    MUINT32 u4Backup_15;
    MUINT32 u4Backup_16;
    MUINT32 u4Backup_17;
    MUINT32 u4Backup_18;
    MUINT32 u4Backup_19;
    MUINT32 u4Backup_20;
    MUINT32 u4Backup_21;
    MUINT32 u4Backup_22;
    MUINT32 u4Backup_23;
} ISP_NVRAM_FD_COLOR_PARAM_T;

typedef struct {
    struct COLOR_T {
        MUINT32 COLOR_Method;
    } COLOR;
    struct CCM_T {
        NSIspTuning::ISP_NVRAM_CCM_T dynamic_CCM[ISP_NVRAM_DYNAMIC_CCM_NUM];
        AWB_GAIN_T dynamic_CCM_AWBGain[ISP_NVRAM_DYNAMIC_CCM_NUM];
    } CCM;
} ISP_NVRAM_COLOR_COMM_T, *PISP_NVRAM_COLOR_COMM_T;

typedef struct {
    ISP_NVRAM_COLOR_COMM_T        COMM;
} ISP_NVRAM_COLOR_TABLE_STRUCT, *PISP_NVRAM_COLOR_TABLE_STRUCT;

typedef struct {
    // y = ax + b
    double a;
    double b;
} CoefLinear_T;

typedef struct {
    CoefLinear_T S;
    CoefLinear_T O;
} DngNoiseProile_T;

typedef struct {
    MINT32 i4RefereceIlluminant1;
    MINT32 i4RefereceIlluminant2;
    DngNoiseProile_T rNoiseProfile[4];
} ISP_NVRAM_DNG_METADATA_T, *PISP_NVRAM_DNG_METADATA_T;

typedef union {
    struct {
        MUINT32                         Version;
        MUINT32                         SensorId;    // ID of sensor module
        ISP_NVRAM_COLOR_TABLE_STRUCT    ISPColorTbl;
        ISP_NVRAM_DNG_METADATA_T        DngMetadata;
    };
} NVRAM_CAMERA_ISP_PARAM_STRUCT, *PNVRAM_CAMERA_ISP_PARAM_STRUCT;

typedef struct ISP_DEBUG_STRUCT {
    MBOOL  bAKS_D1;
    MBOOL  bBPC_BPC_R1;
    MBOOL  bBPC_CT_R1;
    MBOOL  bBPC_PDC_R1;
    MBOOL  bBPC_BPC_R2;
    MBOOL  bBPC_CT_R2;
    MBOOL  bBPC_PDC_R2;
    MBOOL  bBPC_BPC_R3;
    MBOOL  bBPC_CT_R3;
    MBOOL  bBPC_PDC_R3;
    MBOOL  bBPC_BPC_T1;
    MBOOL  bBPC_CT_T1;
    MBOOL  bBPC_PDC_T1;
    MBOOL  bC2G_T1;
    MBOOL  bCAC_R1;
    MBOOL  bCAC_T1;
    MBOOL  bCCM_R1;
    MBOOL  bCCM_R2;
    MBOOL  bCCM_R3;
    MBOOL  bCCM_T1;
    MBOOL  bCNR_CNR_D1;
    MBOOL  bCNR_ABF_D1;
    MBOOL  bBOK_D1;
    MBOOL  bDGN_R1;
    MBOOL  bDGN_T1;
    MBOOL  bDM_R1;
    MBOOL  bDM_T1;
    MBOOL  bDRZ8T_P1A;
    MBOOL  bDRZ8T_P1B;
    MBOOL  bDRZH2N_R1;
    MBOOL  bDRZH2N_D1;
    MBOOL  bDRZH2N_T1;
    MBOOL  bDRZS4N_R1;
    MBOOL  bDRZS4N_R3;
    MBOOL  bDRZS4N_T1;
    MBOOL  bDRZS8T_R1;
    MBOOL  bDRZS8T_R2;
    MBOOL  bDRZS8T_D1;
    MBOOL  bDRZS8T_T1;
    MBOOL  bDRZF2N_T1;
    MBOOL  bEE_D1;
    MBOOL  bFUS_R1;
    MBOOL  bG2C_R1;
    MBOOL  bG2C_R2;
    MBOOL  bG2C_R3;
    MBOOL  bG2C_T1;
    MBOOL  bGGM_R1;
    MBOOL  bGGM_R2;
    MBOOL  bGGM_R3;
    MBOOL  bGGM_T1;
    MBOOL  bHLR_R1;
    MBOOL  bHLR_T1;
    MBOOL  bHPX_D1;
    MBOOL  bHPX_D2;
    MBOOL  bIGGM_T1;
    MBOOL  bLSC_R1;
    MBOOL  bLSC_T1;
    MBOOL  bLTMS_R1;
    MBOOL  bLTMS_T1;
    MBOOL  bLTM_R1;
    MBOOL  bLTM_T1;
    MBOOL  bME_E1;
    MBOOL  bMEMM_E1;
    MBOOL  bWPE_E1A;
    MBOOL  bWPE_E1B;
    MBOOL  bWPE_E1C;
    MBOOL  bNDG_R1;
    MBOOL  bNDG_T1;
    MBOOL  bNDG_D1;
    MBOOL  bNDG_D2;
    MBOOL  bNDG_D3;
    MBOOL  bOBC_R1;
    MBOOL  bOBC_R2;
    MBOOL  bOBC_R3;
    MBOOL  bOBC_R4;
    MBOOL  bOBC_T1;
    MBOOL  bQBPC_R1;
    MBOOL  bQBPC_T1;
    MBOOL  bNBPC_R1;
    MBOOL  bNBPC_T1;
    MBOOL  bHDBPC_R1;
    MBOOL  bHDBPC_T1;
    MBOOL  bHDRM_R1;
    MBOOL  bHDRM_T1;
    MBOOL  bNRM_R1;
    MBOOL  bNRM_T1;
    MBOOL  bQRM_R1;
    MBOOL  bQRM_T1;
    MBOOL  bREC_D1;
    MBOOL  bSNRS_D1;
    MBOOL  bSNR_D1_SKIN_LINK;
    MBOOL  bSNR_D1;
    MBOOL  bSNR_CNT_D1;
    MBOOL  bTCC_P1A;
    MBOOL  bTCC_P1B;
    MBOOL  bTCY_R1;
    MBOOL  bTCY_R2;
    MBOOL  bTCY_D1;
    MBOOL  bTCY_T1;
    MBOOL  bTCY_T2;
    MBOOL  bTCY_T5;
    MBOOL  bTDSHP_TDSHP_P1A;
    MBOOL  bTDSHP_HFG_P1A;
    MBOOL  bTDSHP_TDSHP_P1B;
    MBOOL  bTDSHP_HFG_P1B;
    MBOOL  bTNCS_T1;
    MBOOL  bTNC_D1;
    MBOOL  bTNC_COLOR_D1;
    MBOOL  bTNC_C3D_D1;
    MBOOL  bTNC_LMC_D1;
    MBOOL  bTNC_GTM_D1;
    MBOOL  bTNC_BCE_D1;
    MBOOL  bTNC_LME_D1;
    MBOOL  bTNC_HFE_D1;
    MBOOL  bTNR_D1;
    MBOOL  bTSFS_R1;
    MBOOL  bURZ6T_P1A;
    MBOOL  bURZ6T_P1B;
    MBOOL  bWB_R1;
    MBOOL  bWB_T1;
    MBOOL  bSLK;
    MBOOL  bCGN_R1;
    MBOOL  bCGN_D1;
    MBOOL  bRGBWM_R1;
    MBOOL  bRGBWM_T1;
    MBOOL  bRNR_R1;
    MBOOL  bRNR_R2;
    MBOOL  bRNR_R3;
    MBOOL  bRNR_T1;
    MBOOL  bTCYS_R1;
    MBOOL  bCSMCS_D1;
    MBOOL  bCSMC_D1;
    MBOOL  bTone_Gain;
    MBOOL  bDFE_T1;
    MBOOL  bFM_D1;
    MBOOL  bCBN_R1;
    MBOOL  bFBW_T1;
    MBOOL  bQMLS_R1;
    MBOOL  bQMLS_T1;
    MBOOL  bHDQMLS_R1;
    MBOOL  bHDQMLS_T1;
    MBOOL  bDVS_E1;
    MBOOL  bDVGF_E1;
    MBOOL  bDVP_E1;
} ISP_DEBUG_CONTROL_T;

typedef struct TNC_HISTORY_STRUCT {
    bool isHistoryValid;
    void* hw_reg;
    void* sw_param;
} TNC_HISTORY_T;

typedef struct CAMSYS_HISTORY_STRUCT {
    bool isHistoryValid;
    // Storage for TuningParamDip of each frame
    // You may refer to the size query from queryISPBufferInfo
    int32_t tuning_param_storage[200];
} CAMSYS_HISTORY_T;

typedef struct ICGYRO_HISTORY_STRUCT {
  bool icgyro_valid = false;
  bool icgyro_bypass = false;
} ICGYRO_HISTORY_T;

typedef struct ISP_HISTORY_STRUCT {
    TNC_HISTORY_T tnc_hist;
    CAMSYS_HISTORY_T tuning_param_history;
    ICGYRO_HISTORY_T icgyro_hist;
} ISP_HISTORY_T;

#endif  // INCLUDE_MTKCAM_CORE_ISPHAL_MT6989_CAMERA_CUSTOM_ISP_NVRAM_H_

