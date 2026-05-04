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
#ifndef INCLUDE_MTKCAM_CORE_ISPHAL_MT6878_CAMERA_CUSTOM_NVRAM_H_
#define INCLUDE_MTKCAM_CORE_ISPHAL_MT6878_CAMERA_CUSTOM_NVRAM_H_

#include <stddef.h>
#include <MediaTypes.h>
#include <CFG_Camera_File_Max_Size.h>
#include <camera_custom_ae_nvram.h>
#include <camera_custom_ae_sync_nvram.h>
#include <camera_custom_awb_stat_nvram.h>
#include <camera_custom_isp_nvram.h>
#include <camera_custom_af_nvram.h>
#include <camera_custom_flash_nvram.h>
#include <camera_custom_aibc_nvram.h>
#include <camera_custom_tuning_size.h>
#include <p1ggm_nvram.h>

#include "../../../../hardware/libcamera_3a/libawb_v2_lib/v2_0/include/camera_custom_awb_nvram.h"
#include "../../../../hardware/libcamera_3a/libawbsync_v2_lib/v2_0/include/camera_custom_awb_sync_nvram.h"
#include "../../../../hardware/libcamera_3a/libpd_lib/lib3a.af.assist.db/v2_0/include/camera_custom_pd_nvram.h"
#include "tuning_mapping/cam_idx_struct_ext.h"

#define NVRAM_CAMERA_PARA_FILE_VERSION          1
#define NVRAM_CAMERA_FEATURE_FILE_VERSION          1
#define NVRAM_CAMERA_GEOMETRY_FILE_VERSION          1
#define NVRAM_CAMERA_FOV_FILE_VERSION           1
#ifndef MTK_STEREO_KERNEL_NVRAM_LENGTH
// May defined in algo header
// refer to the same define in MtkStereoKernel.h
#define MTK_STEREO_KERNEL_NVRAM_LENGTH (8400)
#endif

/*******************************************************************************
* ANR table
********************************************************************************/
#define ANR_SUPPORT_CT_NUM              (2)
#define ANR_SUPPORT_ISO_NUM             (6)
#define ANR_HW_TBL_NUM                  (256)

/*******************************************************************************
* 3A
********************************************************************************/

// Camera Scenario
typedef enum {
    CAM_SCENARIO_PREVIEW = 0,  // PREVIEW
    CAM_SCENARIO_VIDEO,        // VIDEO
    CAM_SCENARIO_CAPTURE,      // CAPTURE
    CAM_SCENARIO_CUSTOM1,      // HDR
    CAM_SCENARIO_CUSTOM2,      // AUTO HDR
    CAM_SCENARIO_CUSTOM3,      // VT
    CAM_SCENARIO_CUSTOM4,      // STEREO
    CAM_SCENARIO_NUM
} CAM_SCENARIO_T;

// AE NVRAM Mapping Table by Scenario
static MUINT32 AENVRAMMapping[CAM_SCENARIO_NUM] = {
    static_cast<MUINT32>(CAM_SCENARIO_PREVIEW),   // PREVIEW
    static_cast<MUINT32>(CAM_SCENARIO_VIDEO),     // VIDEO
    static_cast<MUINT32>(CAM_SCENARIO_CAPTURE),   // CAPTURE
    static_cast<MUINT32>(CAM_SCENARIO_CUSTOM1),   // HDR
    static_cast<MUINT32>(CAM_SCENARIO_CUSTOM2),   // AUTO HDR
    static_cast<MUINT32>(CAM_SCENARIO_CUSTOM3),   // VT
    static_cast<MUINT32>(CAM_SCENARIO_CUSTOM4)    // STEREO
};

// ____3A NVRAM____
// typedef unsigned char  UINT8;
// AWB NVRAM Mapping Table by Scenario
static MUINT32 AWBNVRAMMapping[CAM_SCENARIO_NUM] = {
    static_cast<MUINT32>(CAM_SCENARIO_PREVIEW),   // PREVIEW
    static_cast<MUINT32>(CAM_SCENARIO_VIDEO),     // VIDEO
    static_cast<MUINT32>(CAM_SCENARIO_CAPTURE),   // CAPTURE
    static_cast<MUINT32>(CAM_SCENARIO_CUSTOM1),   // HDR
    static_cast<MUINT32>(CAM_SCENARIO_CUSTOM2),   // AUTO HDR
    static_cast<MUINT32>(CAM_SCENARIO_CUSTOM3),   // VT
    static_cast<MUINT32>(CAM_SCENARIO_CUSTOM4)    // STEREO
};

/*******************************************************************************
*
********************************************************************************/
// ____AF NVRAM____
// TO_BE_REPLACED by scenario_num_2
#define AF_CAM_SCENARIO_NUM CAM_SCENARIO_NUM
#define AF_CAM_SCENARIO_NUM_2             (10)

// AF NVRAM Mapping Table by Scenario
static MUINT32 AFNVRAMMapping[AF_CAM_SCENARIO_NUM] = {
    // PREVIEW (binning-size preview)
    static_cast<MUINT32>(CAM_SCENARIO_PREVIEW),
    // VIDEO   (full-size vdo record)
    static_cast<MUINT32>(CAM_SCENARIO_VIDEO),
    // CAPTURE (full-size preview)
    static_cast<MUINT32>(CAM_SCENARIO_CAPTURE),
    // HDR     (N/A)
    static_cast<MUINT32>(CAM_SCENARIO_CUSTOM1),
    // AUTO HDR(N/A)
    static_cast<MUINT32>(CAM_SCENARIO_CUSTOM2),
    // VT      (binning-size vdo record)
    static_cast<MUINT32>(CAM_SCENARIO_CUSTOM3),
    // STEREO  (N/A)
    static_cast<MUINT32>(CAM_SCENARIO_CUSTOM4)
};

typedef struct {
    MUINT8          rFilePath[256];
    af_Nvram      rAFNVRAM;
    PD_NVRAM_T      rPDNVRAM;
} NVRAM_LENS_DATA_PARA_STRUCT, *PNVRAM_LENS_DATA_PARA_STRUCT;

typedef struct {
    UINT32 Version;
    af_FocusRange   rFocusRange;
    NVRAM_LENS_DATA_PARA_STRUCT AF[NVRAM_AF_TBL_NUM];
    UINT8 reserved[MAXIMUM_NVRAM_CAMERA_LENS_FILE_SIZE
                   -sizeof(UINT32)-sizeof(af_FocusRange)
                   -sizeof(NVRAM_LENS_DATA_PARA_STRUCT)*NVRAM_AF_TBL_NUM];
} NVRAM_LENS_PARA_STRUCT, *PNVRAM_LENS_PARA_STRUCT;

typedef union {
    struct {
        MUINT8    LaserOffsetCalEn;
        MUINT16   LaserOffsetCalVal;
        MUINT8    LaserXTalkCalEn;
        MUINT16   LaserXTalkCalVal;

        PD_CALIBRATION_DATA_T rPdCaliData;
    };
    UINT8 Data[MAXIMUM_NVRAM_CAMERA_AF_FILE_SIZE];
} NVRAM_AF_PARA_STRUCT, *PNVRAM_AF_PARA_STRUCT;



typedef struct {
    // data structure version, update once structure been modified.
    UINT32 u4Version;

    // ID of sensor module
    UINT32 SensorId;

    // data content
    AE_NVRAM_T                      AE[NVRAM_AE_TBL_NUM];
    AWB_NVRAM_T                     AWB[NVRAM_AWB_TBL_NUM];
    AIAWB_MA_NVRAM_T                AIAWB_MA[NVRAM_AIAWB_MA_TBL_NUM];
    AIAWB_SA_NVRAM_T                AIAWB_SA[NVRAM_AIAWB_SA_TBL_NUM];
    AESYNC_NVRAM_T                  AESYNC;
    AWBSYNC_NVRAM_T                 AWBSYNC;
    AWB_STAT_NVRAM_T                AWBSTAT;
    P1GGM_NVRAM_T                   P1GGM;
    UINT8 reserved[MAXIMUM_NVRAM_CAMERA_3A_FILE_SIZE
                   -sizeof(UINT32)
                   -sizeof(AE_NVRAM_T)*NVRAM_AE_TBL_NUM
                   -sizeof(AWB_NVRAM_T)*NVRAM_AWB_TBL_NUM
                   -sizeof(AESYNC_NVRAM_T)-sizeof(AWBSYNC_NVRAM_T)
                   -sizeof(AWB_STAT_NVRAM_T)];
} NVRAM_CAMERA_3A_STRUCT, *PNVRAM_CAMERA_3A_STRUCT;



/*******************************************************************************
*
********************************************************************************/
#define CAL_INFO_IN_COMM_LOAD   34

#define CAL_GET_DEFECT_FLAG     0x01
#define CAL_GET_3ANVRAM_FLAG    0x02
#define CAL_GET_SHADING_FLAG    0x04
#define CAL_GET_PARA_FLAG       0x08
#define CAL_DATA_LOAD           0x6C6F6164  // "load"
#define CAL_DATA_UNLOAD         0x00000000
#define CAL_SHADING_TYPE_SENSOR 0x216D746B  // "!mtk"
#define CAL_SHADING_TYPE_ISP    0x3D6D746B  // "=mtk"


/*******************************************************************************
*
********************************************************************************/
typedef enum {
    CAMERA_DATA_TYPE_START = 0,
    CAMERA_NVRAM_DATA_ISP = CAMERA_DATA_TYPE_START,
    CAMERA_NVRAM_DATA_GEOMETRY,
    CAMERA_NVRAM_DATA_FOV,
    CAMERA_NVRAM_DATA_FEATURE,
    CAMERA_NVRAM_VERSION,
    CAMERA_DATA_TYPE_NUM
} CAMERA_DATA_TYPE_ENUM;

typedef struct {
    MUINT32 width;
    MUINT32 height;
    MUINT32 size;
} CAMSV_CUSTOM_BUFFER_INFO;

typedef enum {
    AE_CUSTOM_TRANSFORM_START = 0,
    AE_CUSTOM_TRANSFORM_BINSUM = AE_CUSTOM_TRANSFORM_START,
    AE_CUSTOM_TRANSFORM_ATR,
    AE_CUSTOM_TRANSFORM_BINSUM_AIHDR,
    AE_CUSTOM_TRANSFORM_SENSORLIMIT,  // for stagger
    AE_CUSTOM_TRANSFORM_NUM
} AE_CUSTOM_TRANSFORM_ENUM;


typedef enum {
    GET_CAMERA_DATA_NVRAM,
    GET_CAMERA_DATA_DEFAULT,
    SET_CAMERA_DATA_NVRAM,
} MSDK_CAMERA_NVRAM_DATA_CTRL_CODE_ENUM;

typedef union {
    struct {
        MINT32 ispVer[SENSOR_IDX_MAX];  // main, sub, main2
        MINT32 geometryVer[SENSOR_IDX_MAX];
        MINT32 fovVer[SENSOR_IDX_MAX];
        MINT32 featureVer[SENSOR_IDX_MAX];
    };
    UINT8   Data[MAXIMUM_NVRAM_CAMERA_VERSION_FILE_SIZE];
} NVRAM_CAMERA_VERSION_STRUCT;

// maximum 2048 bytes
typedef struct {
    // MFLL
    // capture frame number, default=6, range=2~8, step=1
    MUINT8  capture_M;
    // blending frame number, default=6, range=2~8, step=1,
    // blend_frame_number< capture_frame_number
    MUINT8  blend_N;

    MUINT32 memc_bad_mv_range;          // default=255
    MUINT32 memc_bad_mv_rate_th;        // default=12707

    // noise level for ME algorithm. The value can equal to
    // ISO speed for IMX519 sensor.
    MUINT32 me_noise_lv;
    MUINT32 conf_noise_lv;  // noise level for ME confidence caculation

    // DSDN related settings
    // The scaling ratio of DSDN (1~16, default 16). dsdn_ratio/16.
    // If dsdn_ratio=16, dsdn is disabled.
    MUINT8 dsdn_ratio;
    MUINT8 memc_dsus_mode;  // The mode of DSDN (called DSUS in ME).

    // AE variation compensation
    // Enable AE variation compensation. 0:disable, 1:enable. default = 1
    MUINT8 aevc_ae_en;
    // Enable AE variation compensation for lcso table.
    // 0:disable, 1:enable. default = 1
    MUINT8 aevc_lcso_en;

    // Post refine
    MUINT8 post_refine_en;  // Enable post refine. default = 1.
    // Enable post refine parameter by me output. default =1.
    // (if post_refine_en=0, don't care this variable)
    MUINT8 post_me_refine_en;

    // Global drop frm
    // parameter for me output index calculation. range=0~256, default = 128;
    MUINT16 post_me_refine_mv_ratio;
    MUINT16 post_me_refine_face_ratio_ThL;  // range: 0 ~ 10000, default = 1000
    MUINT16 post_me_refine_face_ratio_ThH;  // range: 0 ~ 10000, default = 3200
    MUINT16 post_me_refine_full_ratio_ThL;  // range: 0 ~ 10000, default = 1000
    MUINT16 post_me_refine_full_ratio_ThH;  // range: 0 ~ 10000, default = 3200
    // range: 0 ~ 65535, default = {600, 600}
    MUINT16 post_me_refine_edge_ccl_Th[2];
    MUINT8 post_me_refine_edge_cclnum_Th;   // range: 0 ~   255, default = 3
    MUINT16 post_me_refine_edge_FDAreaThL;  // range: 0 ~ 65535, default = 0
    MUINT16 post_me_refine_edge_FDAreaThH;  // range: 0 ~ 65535, default = 16384

    // Local decrease
    // Enable local confidence fallback. 0:disable, 1:enable. default = 0
    MUINT8  lcl_deconf_en;
    // parameter for confidence decrease calculation.
    MUINT32 lcl_deconf_noise_lv;
    // parameter for confidence decrease calculation.
    // range=0~256, default = 256;
    MUINT16 lcl_deconf_bg_bss_ratio;
    // parameter for confidence decrease calculation.
    // range=0~256, default = 243;
    MUINT16 lcl_deconf_fd_bss_ratio;
    // parameter for confidence decrease calculation. default = 0
    MUINT8 lcl_deconf_dltvar_en;

    // reserved space
    // use extension settings of reserved block.
    // disable = 0. default = 0, 1: parameter add to post_refine_int
    MUINT8 ext_setting;

    ///////////////////////////////////////////////////////
    // extension version 1 Start
    // ##### Eye
    MUINT32  Blink_eye_en;
    MUINT32  Blink_eye_ThL;
    MUINT32  Blink_eye_ThH;
    MUINT32  Blink_eye_qstep;
    MUINT32  post_refine_int;
    MUINT32  me_large_mv_thd;
    MUINT32  me_large_mv_SAD_thd;
    MUINT32  me_large_mv_ratio;
    MUINT32  me_large_mv_txtr_en;
    MUINT32  me_large_mv_txtr_wei;
    MUINT32  me_large_mv_txtr_thd;
    // extension version 1 End
    ///////////////////////////////////////////////////////

    // reserved space
    MUINT32 reserved[102];
} NVRAM_CAMERA_FEATURE_MFLL_STRUCT, *PNVRAM_CAMERA_FEATURE_MFLL_STRUCT;

static_assert( sizeof(NVRAM_CAMERA_FEATURE_MFLL_STRUCT) <= 2048,
  "NVRAM_CAMERA_FEATURE_MFLL_STRUCT is greater 2048 bytes, please make sure " \
  "it's smaller 2048 bytes");

#if 0  // debug NVRAM_CAMERA_FEATURE_MFLL_STRUCT structure size usage
template<int s> struct NVRAM_CAMERA_FEATURE_MFLL_STRUCT_SIZE_IS;
NVRAM_CAMERA_FEATURE_MFLL_STRUCT_SIZE_IS
<sizeof(NVRAM_CAMERA_FEATURE_MFLL_STRUCT)> n_______n;
#endif

#define GIS_MAXSUPPORTED_SMODE (20)

typedef struct NVRAM_CAMERA_FEATURE_GIS_STRUCT_t {
    MUINT32 gis_defWidth;
    MUINT32 gis_defHeight;
    MUINT32 gis_defCrop;
    double   gis_defParameter1[6];  // tRS, Bias x, y, z, FL, Toffset,
    double   gis_defParameter2[6];  // tRS, Bias x, y, z, FL, Toffset,
    double   gis_defParameter3[6];  // tRS, Bias x, y, z, FL, Toffset,
    double   gis_deftRS[GIS_MAXSUPPORTED_SMODE];  // tRS by Sensor mode
    double   gis_deftRerserved1[GIS_MAXSUPPORTED_SMODE];  // tRS by Sensor mode
    double   gis_deftRerserved2[GIS_MAXSUPPORTED_SMODE];  // tRS by Sensor mode
} NVRAM_CAMERA_FEATURE_GIS_STRUCT, *PNVRAM_CAMERA_FEATURE_GIS_STRUCT;

struct NR_PARAM {
    MINT32 NR_K;
    MINT32 NR_S;
    MINT32 NR_SD;
    MINT32 NR_BLD_W;
    MINT32 NR_BLD_TH;
    MINT32 NR_SMTH;
    MINT32 NR_NTRL_TH_1_Y;
    MINT32 NR_NTRL_TH_2_Y;
    MINT32 NR_NTRL_TH_1_UV;
    MINT32 NR_NTRL_TH_2_UV;
};

struct HFG_PARAM {
    MINT32 HFG_ENABLE;
    MINT32 HFG_GSD;
    MINT32 HFG_SD0;
    MINT32 HFG_SD1;
    MINT32 HFG_SD2;
    MINT32 HFG_TX_S;
    MINT32 HFG_LCE_LINK_EN;
    MINT32 HFG_LUMA_CPX1;
    MINT32 HFG_LUMA_CPX2;
    MINT32 HFG_LUMA_CPX3;
    MINT32 HFG_LUMA_CPY0;
    MINT32 HFG_LUMA_CPY1;
    MINT32 HFG_LUMA_CPY2;
    MINT32 HFG_LUMA_CPY3;
    MINT32 HFG_LUMA_SP0;
    MINT32 HFG_LUMA_SP1;
    MINT32 HFG_LUMA_SP2;
    MINT32 HFG_LUMA_SP3;
};

struct CCR_PARAM {
    MINT32 CCR_ENABLE;
    MINT32 CCR_CEN_U;
    MINT32 CCR_CEN_V;
    MINT32 CCR_Y_CPX1;
    MINT32 CCR_Y_CPX2;
    MINT32 CCR_Y_CPY1;
    MINT32 CCR_Y_SP1;
    MINT32 CCR_UV_X1;
    MINT32 CCR_UV_X2;
    MINT32 CCR_UV_X3;
    MINT32 CCR_UV_GAIN1;
    MINT32 CCR_UV_GAIN2;
    MINT32 CCR_UV_GAIN_SP1;
    MINT32 CCR_UV_GAIN_SP2;
    MINT32 CCR_Y_CPX3;
    MINT32 CCR_Y_CPY0;
    MINT32 CCR_Y_CPY2;
    MINT32 CCR_Y_SP0;
    MINT32 CCR_Y_SP2;
    MINT32 CCR_UV_GAIN_MODE;
    MINT32 CCR_MODE;
    MINT32 CCR_OR_MODE;
    MINT32 CCR_HUE_X1;
    MINT32 CCR_HUE_X2;
    MINT32 CCR_HUE_X3;
    MINT32 CCR_HUE_X4;
    MINT32 CCR_HUE_SP1;
    MINT32 CCR_HUE_SP2;
    MINT32 CCR_HUE_GAIN1;
    MINT32 CCR_HUE_GAIN2;
};

typedef struct {
    NR_PARAM NR;
    HFG_PARAM HFG;
    CCR_PARAM CCR;
} NVRAM_CAMERA_FEATURE_SWNR_STRUCT;

struct MSNR_CON {
    MINT32 MS_SCALES;
};

struct MSNR_MS_PARAM {
    MINT32 MS_YNR_Y_STD;
    MINT32 MS_YNR_Y_BLD;
    MINT32 MS_YNR_Y_CEN;
    MINT32 MS_YNR_C_STD;
    MINT32 MS_YNR_C_BLD;
    MINT32 MS_YNR_C_L_DIFF;
};

typedef struct {
    MSNR_CON CON;
    MSNR_MS_PARAM MS0;
    MSNR_MS_PARAM MS1;
    MSNR_MS_PARAM MS2;
    MSNR_MS_PARAM MS3;
    MSNR_MS_PARAM MS4;
    MSNR_MS_PARAM MS5;
    MSNR_MS_PARAM MS6;
} NVRAM_CAMERA_FEATURE_MSNR_STRUCT;

typedef struct {
    MINT32 iso_th;
    MINT32 ext_setting;
    MINT32 reserved;
} NVRAM_CAMERA_FEATURE_MSNR_THRES_STRUCT, \
  *PNVRAM_CAMERA_FEATURE_MSNR_THRES_STRUCT;

/*struct AD_NR_PARAM {
    MINT32 AD_YNR_EN;
    MINT32 AD_NR3D_EN;
     // YNR
    MINT32 AD_YNR_STD_RATIO_MAX;
    MINT32 AD_YNR_BLD_OFST_MAX;
    MINT32 AD_YNR_P0;
    MINT32 AD_YNR_P1;
     // NR3D
    MINT32 AD_NR3D_FLT_STR_MAX_ADMAX;
    MINT32 AD_NR3D_Q_NL;
    MINT32 AD_NR3D_Q_SP;
    MINT32 AD_NR3D_P0;
    MINT32 AD_NR3D_P1;
};*/

typedef struct {
    // AD_NR_PARAM AD_NR_TUNING;
    MINT32 AD_YNR_EN;
    MINT32 AD_NR3D_EN;
    // YNR
    MINT32 AD_YNR_STD_RATIO_MAX;
    MINT32 AD_YNR_BLD_OFST_MAX;
    MINT32 AD_YNR_P0;
    MINT32 AD_YNR_P1;
    // NR3D
    MINT32 AD_NR3D_FLT_STR_MAX_ADMAX;
    MINT32 AD_NR3D_Q_NL;
    MINT32 AD_NR3D_Q_SP;
    MINT32 AD_NR3D_P0;
    MINT32 AD_NR3D_P1;
} FEATURE_NVRAM_AD_NR_T, *PFEATURE_NVRAM_AD_NR_T;

// ClearZoom
typedef struct {
    MINT32  ultraResEnable;
    MINT32  IBSE_clip_ratio;
    MINT32  IBSE_clip_thr;
    MINT32  IBSE_gaincontrol_gain;
    MINT32  tapAdaptSlope;
    MINT32  dynIBSE_gain;
    MINT32  signal_enhance_mode;
    MINT32  etc_chroma_en;
    MINT32  etc_switch_max_min_en;
    MINT32  etc_ring_ctrl_en;
    MINT32  etc_sim_prot_en;
    MINT32  etc_sim_prot_blend_mode;
    MINT32  etc_luma_curve_select;
    MINT32  etc_chroma_curve_select;
    MINT32  etc_sim_prot_gaincontrol_zero;
    MINT32  etc_sim_prot_gaincontrol_base;
    MINT32  etc_sim_prot_gaincontrol_thr;
    MINT32  etc_sim_prot_gaincontrol_softcoring_gain;
    MINT32  etc_sim_prot_gaincontrol_softcoring_value;
    MINT32  etc_sim_prot_gaincontrol_gain;
    MINT32  etc_sim_prot_gaincontrol_coring_value;
    MINT32  etc_sim_prot_gaincontrol_limit;
    MINT32  etc_sim_prot_gaincontrol_bound;
    MINT32  etc_sim_prot_gaincontrol_softratio;
    MINT32  etc_blend;
} ISP_NVRAM_CLZ_RSZSWREG, *PISP_NVRAM_CLZ_RSZSWREG;

typedef struct {
    MINT32  IBSE_gaincontrol_coring_value;
    MINT32  IBSE_gaincontrol_coring_thr;
    MINT32  IBSE_gaincontrol_coring_zero;
    MINT32  IBSE_gaincontrol_softlimit_ratio;
    MINT32  IBSE_gaincontrol_bound;
    MINT32  IBSE_gaincontrol_limit;
    MINT32  IBSE_gaincontrol_softcoring_gain;
} ISP_NVRAM_CLZ_RSZHWREG, *PISP_NVRAM_CLZ_RSZHWREG;

typedef struct {
    MINT32  tdshp_en;
    MINT32  tdshp_gain_mid;
    MINT32  tdshp_gain_high;
    MINT32  tdshp_softcoring_gain;

    MINT32  tdshp_coring_thr;
    MINT32  tdshp_coring_zero;
    MINT32  tdshp_gain;
    MINT32  tdshp_limit_ratio;
    MINT32  tdshp_limit;
    MINT32  tdshp_bound;
    MINT32  tdshp_coring_value;

    MINT32  tdshp_clip_en;
    MINT32  tdshp_clip_ratio;
    MINT32  tdshp_clip_thr;

    MINT32  pbc1_gain;
    MINT32  pbc1_lpf_gain;

    MINT32  pbc2_gain;
    MINT32  pbc2_lpf_gain;

    MINT32  pbc3_gain;
    MINT32  pbc3_lpf_gain;

    MINT32  edf_flat_gain;
    MINT32  edf_detail_gain;
    MINT32  edf_edge_gain;
} ISP_NVRAM_CLZ_DSHWREG, *PISP_NVRAM_CLZ_DSHWREG;

typedef struct {
    ISP_NVRAM_CLZ_RSZSWREG  RszEntrySWReg;
    ISP_NVRAM_CLZ_RSZHWREG  RszEntryHWReg;
    ISP_NVRAM_CLZ_DSHWREG  iDSHWRegEntry;
} ISP_NVRAM_CLZ_TUNINGREG_T, *PISP_NVRAM_CLZ_TUNINGREG_T;

typedef struct {
    MINT32  ZOOM[6];
    MINT32  ISO[11];
    MINT32 defaultuptable;
    MINT32 defaultdowntable;
    MINT32 switchratio6tap6ntap;
    MINT32 switchratio6ntapacc;
    ISP_NVRAM_CLZ_TUNINGREG_T   CLZ_TUNING[50];
} ISP_NVRAM_CLEARZOOM_T, *PISP_NVRAM_CLEARZOOM_T;

typedef struct {
    // HFG reg
    MUINT32 HFG_NOISE_GSEED;
    MUINT32 HFG_IMAGE_WD;
    MUINT32 HFG_NOISE_SEED0;
    MUINT32 HFG_NOISE_SEED1;
    MUINT32 HFG_NOISE_SEED2;

    // HFC reg
    MUINT32 HFC_NOISE_STD;
    MUINT32 HFC_SL2_LINK_EN;
    MUINT32 HFC_LUMA_CPX1;
    MUINT32 HFC_LUMA_CPX2;
    MUINT32 HFC_LUMA_CPX3;
    MUINT32 HFC_LUMA_CPY0;
    MUINT32 HFC_LUMA_CPY1;
    MUINT32 HFC_LUMA_CPY2;
    MUINT32 HFC_LUMA_CPY3;
    MUINT32 HFC_LUMA_SP0;
    MUINT32 HFC_LUMA_SP1;
    MUINT32 HFC_LUMA_SP2;
    MUINT32 HFC_LUMA_SP3;
    MUINT32 HFC_SL2_CPX1;
    MUINT32 HFC_SL2_CPX2;
    MUINT32 HFC_SL2_CPX3;
    MUINT32 HFC_SL2_CPY0;
    MUINT32 HFC_SL2_CPY1;
    MUINT32 HFC_SL2_CPY2;
    MUINT32 HFC_SL2_CPY3;
    MUINT32 HFC_SL2_SP0;
    MUINT32 HFC_SL2_SP1;
    MUINT32 HFC_SL2_SP2;
    MUINT32 HFC_SL2_SP3;
} FEATURE_NVRAM_HFG_TUNINGREG_T, *PFEATURE_NVRAM_HFG_TUNINGREG_T;

typedef struct {
    FEATURE_NVRAM_HFG_TUNINGREG_T HFG_TUNINGREG;
} FEATURE_NVRAM_HFG_T, *PFEATURE_NVRAM_HFG_T;

typedef struct {
    MINT32 dsdn_iso_th;
    MINT32 dsdn_dividend;
    MINT32 dsdn_divisor;
    MINT32 dsdn25_scales;
    MINT32 dsdn25_rrz_dividend;
    MINT32 dsdn25_rrz_divisor;
    MINT32 dsdn25_rsv0;
    MINT32 dsdn25_rsv1;
} FEATURE_NVRAM_DSDN_T, *PFEATURE_NVRAM_DSDN_T;

typedef struct {
    MINT32 x;
    MINT32 downscale_thres;
    MINT32 downscale_ratio;
} NVRAM_CAMERA_FEATURE_SWNR_THRES_STRUCT, \
  *PNVRAM_CAMERA_FEATURE_SWNR_THRES_STRUCT;

typedef struct {
    MINT32 iso_th;
    MINT32 ext_setting;
    MINT32 reserved;
} NVRAM_CAMERA_FEATURE_MFNR_THRES_STRUCT, \
  *PNVRAM_CAMERA_FEATURE_MFNR_THRES_STRUCT;

typedef struct {
// AINR
    MUINT32 chi_R;
    MUINT32 chi_GR;
    MUINT32 chi_GB;
    MUINT32 chi_B;
    MUINT32 std_R;
    MUINT32 std_GR;
    MUINT32 std_GB;
    MUINT32 std_B;
    MUINT32 AINR_blend_R;
    MUINT32 AINR_blend_GR;
    MUINT32 AINR_blend_GB;
    MUINT32 AINR_blend_B;
    MUINT32 MIX_blend_Y;
    MUINT32 MIX_blend_UV;
    MUINT32 Lambda;
    // reserved space
    MUINT32 rsv1;
    MUINT32 rsv2;
    MUINT32 rsv3;
    MUINT32 rsv4;
    MUINT32 rsv5;
    MUINT32 rsv6;
    MUINT32 rsv7;
} FEATURE_NVRAM_AINR_T, *PFEATURE_NVRAM_AINR_T;

typedef struct {
    // Gives N, for capturing N frames
    MUINT32 capture_frame_number;

    // The threshold of doing ainr
    MUINT32 ainr_iso_th;

    // iso range for adaptive frame number mechanism
    MUINT32 iso_level1;
    MUINT32 iso_level2;
    MUINT32 iso_level3;
    MUINT32 iso_level4;
    MUINT32 iso_level5;
    MUINT32 iso_level6;
    MUINT32 iso_level7;
    MUINT32 iso_level8;

    // blend frame number
    MUINT32 frame_num1;
    MUINT32 frame_num2;
    MUINT32 frame_num3;
    MUINT32 frame_num4;
    MUINT32 frame_num5;
    MUINT32 frame_num6;
    MUINT32 frame_num7;
    MUINT32 frame_num8;
} NVRAM_CAMERA_FEATURE_AINR_THRES_STRUCT, \
  *PNVRAM_CAMERA_FEATURE_AINR_THRES_STRUCT;

typedef struct {
    char msg_ver[500];
} NVRAM_CAMERA_FEATURE_VERSION_T, *PNVRAM_CAMERA_FEATURE_VERSION_T;

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
// SW_MSF
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

typedef struct {
    FIELD  MSF_ISO                                                 : 16;
    FIELD  MFB_D1A_MSF_FRAME_TOTAL                                 :  4;
    FIELD  MFB_D1A_MSF_SCALE_TOTAL                                 :  4;
    FIELD  MFB_D1A_MSF_FUS_MODE                                    :  1;
    FIELD  rsv_25                                                  :  7;
} ISP_SW_MSF_INFO_T;

typedef union {
    typedef ISP_SW_MSF_INFO_T reg_t;
    reg_t   bits;
    MUINT32 val;
} ISP_NVRAM_SW_MSF_INFO_T;

typedef struct {
    FIELD  MSF_GF_EN                                               :  1;
    FIELD  MSF_DS_EN                                               :  1;
    FIELD  MSF_CM_EN                                               :  1;
    FIELD  MSF_LC_EN                                               :  1;
    FIELD  MSF_SL_EN                                               :  1;
    FIELD  MSF_AB_EN                                               :  1;
    FIELD  MSF_BC_EN                                               :  1;
    FIELD  MSF_BP_EN                                               :  1;
    FIELD  MSF_VB_EN                                               :  1;
    FIELD  MSF_RA_EN                                               :  1;
    FIELD  MSF_NLM_EN                                              :  1;
    FIELD  MSF_NES_EN                                              :  1;
    FIELD  MSF_HFE_EN                                              :  1;
    FIELD  rsv_13                                                  : 19;
} ISP_SW_MSF_FUNC_T;

typedef union {
    typedef ISP_SW_MSF_FUNC_T reg_t;
    reg_t   bits;
    MUINT32 val;
} ISP_NVRAM_SW_MSF_FUNC_T;

typedef struct {
    FIELD  MSF_MS_ROLL_SCALE                                       :  3;
    FIELD  MSF_MS_ROLL_RATIO0                                      : 15;
    FIELD  rsv_18                                                  : 14;
} ISP_SW_MSF_MS1_T;

typedef union {
    typedef ISP_SW_MSF_MS1_T reg_t;
    reg_t   bits;
    MUINT32 val;
} ISP_NVRAM_SW_MSF_MS1_T;

typedef struct {
    FIELD  MSF_MS_ROLL_RATIO1                                      : 15;
    FIELD  MSF_MS_ROLL_RATIO2                                      : 15;
    FIELD  rsv_30                                                  :  2;
} ISP_SW_MSF_MS2_T;

typedef union {
    typedef ISP_SW_MSF_MS2_T reg_t;
    reg_t   bits;
    MUINT32 val;
} ISP_NVRAM_SW_MSF_MS2_T;

typedef struct {
    FIELD  MSF_MS_ROLL_RATIO3                                      : 15;
    FIELD  MSF_MS_ROLL_RATIO4                                      : 15;
    FIELD  rsv_30                                                  :  2;
} ISP_SW_MSF_MS3_T;

typedef union {
    typedef ISP_SW_MSF_MS3_T reg_t;
    reg_t   bits;
    MUINT32 val;
} ISP_NVRAM_SW_MSF_MS3_T;

typedef struct {
    FIELD  MSF_MS_ROLL_RATIO5                                      : 15;
    FIELD  MFB_D1A_MSF_MS_ALPHA_PRECISION                          :  6;
    FIELD  rsv_21                                                  : 11;
} ISP_SW_MSF_MS4_T;

typedef union {
    typedef ISP_SW_MSF_MS4_T reg_t;
    reg_t   bits;
    MUINT32 val;
} ISP_NVRAM_SW_MSF_MS4_T;

typedef struct {
    FIELD  MSF_FD_DEGRA_RATE                                       :  5;
    FIELD  MFB_D1A_MSF_FD_LFA_MODE                                 :  1;
    FIELD  MFB_D1A_MSF_FD_NES_EN                                   :  1;
    FIELD  MFB_D1A_MSF_FD_NES_RATE                                 : 12;
    FIELD  MFB_D1A_MSF_FD_FILTER_KERNEL_C0                         :  7;
    FIELD  rsv_26                                                  :  6;
} ISP_SW_MSF_FD1_T;

typedef union {
    typedef ISP_SW_MSF_FD1_T reg_t;
    reg_t   bits;
    MUINT32 val;
} ISP_NVRAM_SW_MSF_FD1_T;

typedef struct {
    FIELD  MFB_D1A_MSF_FD_FILTER_KERNEL_C1                         :  7;
    FIELD  MFB_D1A_MSF_FD_FILTER_KERNEL_C2                         :  7;
    FIELD  MFB_D1A_MSF_FD_FILTER_KERNEL_C3                         :  7;
    FIELD  MFB_D1A_MSF_FD_FILTER_KERNEL_C4                         :  7;
    FIELD  rsv_28                                                  :  4;
} ISP_SW_MSF_FD2_T;

typedef union {
    typedef ISP_SW_MSF_FD2_T reg_t;
    reg_t   bits;
    MUINT32 val;
} ISP_NVRAM_SW_MSF_FD2_T;

typedef struct {
    FIELD  MFB_D1A_MSF_FD_FILTER_KERNEL_C5                         :  7;
    FIELD  MFB_D1A_MSF_FD_FILTER_NORMALIZE_INV                     :  9;
    FIELD  MSF_MSF_FD_SLOPE0                                       :  6;
    FIELD  MSF_FD_SLOPE1                                           :  6;
    FIELD  rsv_28                                                  :  4;
} ISP_SW_MSF_FD3_T;

typedef union {
    typedef ISP_SW_MSF_FD3_T reg_t;
    reg_t   bits;
    MUINT32 val;
} ISP_NVRAM_SW_MSF_FD3_T;

typedef struct {
    FIELD  MSF_FD_SLOPE2                                           :  6;
    FIELD  MSF_FD_SLOPE3                                           :  6;
    FIELD  MSF_FD_SLOPE4                                           :  6;
    FIELD  MSF_FD_SLOPE5                                           :  6;
    FIELD  MSF_MSF_FD_INTERCEPT0                                   :  8;
} ISP_SW_MSF_FD4_T;

typedef union {
    typedef ISP_SW_MSF_FD4_T reg_t;
    reg_t   bits;
    MUINT32 val;
} ISP_NVRAM_SW_MSF_FD4_T;

typedef struct {
    FIELD  MSF_FD_INTERCEPT1                                       :  8;
    FIELD  MSF_FD_INTERCEPT2                                       :  8;
    FIELD  MSF_FD_INTERCEPT3                                       :  8;
    FIELD  MSF_FD_INTERCEPT4                                       :  8;
} ISP_SW_MSF_FD5_T;

typedef union {
    typedef ISP_SW_MSF_FD5_T reg_t;
    reg_t   bits;
    MUINT32 val;
} ISP_NVRAM_SW_MSF_FD5_T;

typedef struct {
    FIELD  MSF_FD_INTERCEPT5                                       :  8;
    FIELD  MSF_MSF_FD_NES_MAX0                                     : 10;
    FIELD  MSF_FD_NES_MAX1                                         : 10;
    FIELD  rsv_28                                                  :  4;
} ISP_SW_MSF_FD6_T;

typedef union {
    typedef ISP_SW_MSF_FD6_T reg_t;
    reg_t   bits;
    MUINT32 val;
} ISP_NVRAM_SW_MSF_FD6_T;

typedef struct {
    FIELD  MSF_FD_NES_MAX2                                         : 10;
    FIELD  MSF_FD_NES_MAX3                                         : 10;
    FIELD  MSF_FD_NES_MAX4                                         : 10;
    FIELD  rsv_30                                                  :  2;
} ISP_SW_MSF_FD7_T;

typedef union {
    typedef ISP_SW_MSF_FD7_T reg_t;
    reg_t   bits;
    MUINT32 val;
} ISP_NVRAM_SW_MSF_FD7_T;

typedef struct {
    FIELD  MSF_FD_NES_MAX5                                         : 10;
    FIELD  rsv_10                                                  : 22;
} ISP_SW_MSF_FD8_T;

typedef union {
    typedef ISP_SW_MSF_FD8_T reg_t;
    reg_t   bits;
    MUINT32 val;
} ISP_NVRAM_SW_MSF_FD8_T;

typedef struct {
    FIELD  MSF_MSF_GD_SLOPE0                                       :  6;
    FIELD  MSF_GD_SLOPE1                                           :  6;
    FIELD  MSF_GD_SLOPE2                                           :  6;
    FIELD  MSF_GD_SLOPE3                                           :  6;
    FIELD  MSF_GD_SLOPE4                                           :  6;
    FIELD  rsv_30                                                  :  2;
} ISP_SW_MSF_GD1_T;

typedef union {
    typedef ISP_SW_MSF_GD1_T reg_t;
    reg_t   bits;
    MUINT32 val;
} ISP_NVRAM_SW_MSF_GD1_T;

typedef struct {
    FIELD  MSF_GD_SLOPE5                                           :  6;
    FIELD  MSF_MSF_GD_INTERCEPT0                                   :  8;
    FIELD  MSF_GD_INTERCEPT1                                       :  8;
    FIELD  MSF_GD_INTERCEPT2                                       :  8;
    FIELD  rsv_30                                                  :  2;
} ISP_SW_MSF_GD2_T;

typedef union {
    typedef ISP_SW_MSF_GD2_T reg_t;
    reg_t   bits;
    MUINT32 val;
} ISP_NVRAM_SW_MSF_GD2_T;

typedef struct {
    FIELD  MSF_GD_INTERCEPT3                                       :  8;
    FIELD  MSF_GD_INTERCEPT4                                       :  8;
    FIELD  MSF_GD_INTERCEPT5                                       :  8;
    FIELD  MSF_MSF_GD_FILTER_STD0                                  :  8;
} ISP_SW_MSF_GD3_T;

typedef union {
    typedef ISP_SW_MSF_GD3_T reg_t;
    reg_t   bits;
    MUINT32 val;
} ISP_NVRAM_SW_MSF_GD3_T;

typedef struct {
    FIELD  MSF_GD_FILTER_STD1                                      :  8;
    FIELD  MSF_GD_FILTER_STD2                                      :  8;
    FIELD  MSF_GD_FILTER_STD3                                      :  8;
    FIELD  MSF_GD_FILTER_STD4                                      :  8;
} ISP_SW_MSF_GD4_T;

typedef union {
    typedef ISP_SW_MSF_GD4_T reg_t;
    reg_t   bits;
    MUINT32 val;
} ISP_NVRAM_SW_MSF_GD4_T;

typedef struct {
    FIELD  MSF_GD_FILTER_STD5                                      :  8;
    FIELD  MSF_MSF_GD_NES_MAX0                                     : 10;
    FIELD  MSF_GD_NES_MAX1                                         : 10;
    FIELD  rsv_28                                                  :  4;
} ISP_SW_MSF_GD5_T;

typedef union {
    typedef ISP_SW_MSF_GD5_T reg_t;
    reg_t   bits;
    MUINT32 val;
} ISP_NVRAM_SW_MSF_GD5_T;

typedef struct {
    FIELD  MSF_GD_NES_MAX2                                         : 10;
    FIELD  MSF_GD_NES_MAX3                                         : 10;
    FIELD  MSF_GD_NES_MAX4                                         : 10;
    FIELD  rsv_30                                                  :  2;
} ISP_SW_MSF_GD6_T;

typedef union {
    typedef ISP_SW_MSF_GD6_T reg_t;
    reg_t   bits;
    MUINT32 val;
} ISP_NVRAM_SW_MSF_GD6_T;

typedef struct {
    FIELD  MSF_GD_NES_MAX5                                         : 10;
    FIELD  MSF_GD_UV_RATE                                          :  7;
    FIELD  MSF_GD_DEGRA_RATE                                       :  5;
    FIELD  MFB_D1A_MSF_GD_NES_EN                                   :  1;
    FIELD  rsv_23                                                  :  9;
} ISP_SW_MSF_GD7_T;

typedef union {
    typedef ISP_SW_MSF_GD7_T reg_t;
    reg_t   bits;
    MUINT32 val;
} ISP_NVRAM_SW_MSF_GD7_T;

typedef struct {
    FIELD  MFB_D1A_MSF_GD_NES_RATE                                 : 12;
    FIELD  rsv_12                                                  : 20;
} ISP_SW_MSF_GD8_T;

typedef union {
    typedef ISP_SW_MSF_GD8_T reg_t;
    reg_t   bits;
    MUINT32 val;
} ISP_NVRAM_SW_MSF_GD8_T;

typedef struct {
    FIELD  MFB_D1A_MSF_MD_NES_EN                                   :  1;
    FIELD  MFB_D1A_MSF_MD_NES_RATE                                 : 12;
    FIELD  MSF_MSF_MD_SLOPE0                                       :  6;
    FIELD  MSF_MD_SLOPE1                                           :  6;
    FIELD  MSF_MD_SLOPE2                                           :  6;
    FIELD  rsv_31                                                  :  1;
} ISP_SW_MSF_MD1_T;

typedef union {
    typedef ISP_SW_MSF_MD1_T reg_t;
    reg_t   bits;
    MUINT32 val;
} ISP_NVRAM_SW_MSF_MD1_T;

typedef struct {
    FIELD  MSF_MD_SLOPE3                                           :  6;
    FIELD  MSF_MD_SLOPE4                                           :  6;
    FIELD  MSF_MD_SLOPE5                                           :  6;
    FIELD  MSF_MSF_MD_INTERCEPT0                                   :  8;
    FIELD  rsv_26                                                  :  6;
} ISP_SW_MSF_MD2_T;

typedef union {
    typedef ISP_SW_MSF_MD2_T reg_t;
    reg_t   bits;
    MUINT32 val;
} ISP_NVRAM_SW_MSF_MD2_T;

typedef struct {
    FIELD  MSF_MD_INTERCEPT1                                       :  8;
    FIELD  MSF_MD_INTERCEPT2                                       :  8;
    FIELD  MSF_MD_INTERCEPT3                                       :  8;
    FIELD  MSF_MD_INTERCEPT4                                       :  8;
} ISP_SW_MSF_MD3_T;

typedef union {
    typedef ISP_SW_MSF_MD3_T reg_t;
    reg_t   bits;
    MUINT32 val;
} ISP_NVRAM_SW_MSF_MD3_T;

typedef struct {
    FIELD  MSF_MD_INTERCEPT5                                       :  8;
    FIELD  MSF_MSF_MD_FILTER_STD0                                  :  5;
    FIELD  MSF_MD_FILTER_STD1                                      :  5;
    FIELD  MSF_MD_FILTER_STD2                                      :  5;
    FIELD  MSF_MD_FILTER_STD3                                      :  5;
    FIELD  rsv_28                                                  :  4;
} ISP_SW_MSF_MD4_T;

typedef union {
    typedef ISP_SW_MSF_MD4_T reg_t;
    reg_t   bits;
    MUINT32 val;
} ISP_NVRAM_SW_MSF_MD4_T;

typedef struct {
    FIELD  MSF_MD_FILTER_STD4                                      :  5;
    FIELD  MSF_MD_FILTER_STD5                                      :  5;
    FIELD  MSF_MSF_MD_NES_MAX0                                     : 10;
    FIELD  MSF_MD_NES_MAX1                                         : 10;
    FIELD  rsv_30                                                  :  2;
} ISP_SW_MSF_MD5_T;

typedef union {
    typedef ISP_SW_MSF_MD5_T reg_t;
    reg_t   bits;
    MUINT32 val;
} ISP_NVRAM_SW_MSF_MD5_T;

typedef struct {
    FIELD  MSF_MD_NES_MAX2                                         : 10;
    FIELD  MSF_MD_NES_MAX3                                         : 10;
    FIELD  MSF_MD_NES_MAX4                                         : 10;
    FIELD  rsv_30                                                  :  2;
} ISP_SW_MSF_MD6_T;

typedef union {
    typedef ISP_SW_MSF_MD6_T reg_t;
    reg_t   bits;
    MUINT32 val;
} ISP_NVRAM_SW_MSF_MD6_T;

typedef struct {
    FIELD  MSF_MD_DEGRA_RATE                                       :  5;
    FIELD  MSF_MD_UV_RATE                                          :  7;
    FIELD  MSF_MD_NES_MAX5                                         : 10;
    FIELD  MSF_XD_THD0                                             :  8;
    FIELD  rsv_30                                                  :  2;
} ISP_SW_MSF_MD7_T;

typedef union {
    typedef ISP_SW_MSF_MD7_T reg_t;
    reg_t   bits;
    MUINT32 val;
} ISP_NVRAM_SW_MSF_MD7_T;

typedef struct {
    FIELD  MSF_XD_THD1                                             :  8;
    FIELD  MFB_D1A_MSF_XD_MODE                                     :  1;
    FIELD  rsv_9                                                   : 23;
} ISP_SW_MSF_MD8_T;

typedef union {
    typedef ISP_SW_MSF_MD8_T reg_t;
    reg_t   bits;
    MUINT32 val;
} ISP_NVRAM_SW_MSF_MD8_T;

typedef struct {
    FIELD  MSF_MSF_RD_LIMIT_RATE0                                  : 10;
    FIELD  MSF_RD_LIMIT_RATE1                                      : 10;
    FIELD  MSF_RD_LIMIT_RATE2                                      : 10;
    FIELD  rsv_30                                                  :  2;
} ISP_SW_MSF_RD1_T;

typedef union {
    typedef ISP_SW_MSF_RD1_T reg_t;
    reg_t   bits;
    MUINT32 val;
} ISP_NVRAM_SW_MSF_RD1_T;

typedef struct {
    FIELD  MSF_RD_LIMIT_RATE3                                      : 10;
    FIELD  MSF_RD_LIMIT_RATE4                                      : 10;
    FIELD  MSF_RD_LIMIT_RATE5                                      : 10;
    FIELD  rsv_30                                                  :  2;
} ISP_SW_MSF_RD2_T;

typedef union {
    typedef ISP_SW_MSF_RD2_T reg_t;
    reg_t   bits;
    MUINT32 val;
} ISP_NVRAM_SW_MSF_RD2_T;

typedef struct {
    FIELD  MSF_MSF_RD_INTERCEPT0                                   :  8;
    FIELD  MSF_RD_INTERCEPT1                                       :  8;
    FIELD  MSF_RD_INTERCEPT2                                       :  8;
    FIELD  MSF_RD_INTERCEPT3                                       :  8;
} ISP_SW_MSF_RD3_T;

typedef union {
    typedef ISP_SW_MSF_RD3_T reg_t;
    reg_t   bits;
    MUINT32 val;
} ISP_NVRAM_SW_MSF_RD3_T;

typedef struct {
    FIELD  MSF_RD_INTERCEPT4                                       :  8;
    FIELD  MSF_RD_INTERCEPT5                                       :  8;
    FIELD  MSF_MSF_RD_STD_Y0                                       :  8;
    FIELD  MSF_RD_STD_Y1                                           :  8;
} ISP_SW_MSF_RD4_T;

typedef union {
    typedef ISP_SW_MSF_RD4_T reg_t;
    reg_t   bits;
    MUINT32 val;
} ISP_NVRAM_SW_MSF_RD4_T;

typedef struct {
    FIELD  MSF_RD_STD_Y2                                           :  8;
    FIELD  MSF_RD_STD_Y3                                           :  8;
    FIELD  MSF_RD_STD_Y4                                           :  8;
    FIELD  MSF_RD_STD_Y5                                           :  8;
} ISP_SW_MSF_RD5_T;

typedef union {
    typedef ISP_SW_MSF_RD5_T reg_t;
    reg_t   bits;
    MUINT32 val;
} ISP_NVRAM_SW_MSF_RD5_T;

typedef struct {
    FIELD  MSF_MSF_RD_STD_UV0                                      :  8;
    FIELD  MSF_RD_STD_UV1                                          :  8;
    FIELD  MSF_RD_STD_UV2                                          :  8;
    FIELD  MSF_RD_STD_UV3                                          :  8;
} ISP_SW_MSF_RD6_T;

typedef union {
    typedef ISP_SW_MSF_RD6_T reg_t;
    reg_t   bits;
    MUINT32 val;
} ISP_NVRAM_SW_MSF_RD6_T;

typedef struct {
    FIELD  MSF_RD_STD_UV4                                          :  8;
    FIELD  MSF_RD_STD_UV5                                          :  8;
    FIELD  MSF_RD_DEGRA_RATE                                       :  5;
    FIELD  MSF_RD_UV_RATE                                          :  7;
    FIELD  rsv_28                                                  :  4;
} ISP_SW_MSF_RD7_T;

typedef union {
    typedef ISP_SW_MSF_RD7_T reg_t;
    reg_t   bits;
    MUINT32 val;
} ISP_NVRAM_SW_MSF_RD7_T;

typedef struct {
    FIELD  MSF_GF_LUMA_THD0                                        :  8;
    FIELD  MSF_GF_LUMA_THD1                                        :  8;
    FIELD  MSF_GF_EXPN                                             :  8;
    FIELD  MSF_GF_EXP_MAX                                          :  8;
} ISP_SW_MSF_GF1_T;

typedef union {
    typedef ISP_SW_MSF_GF1_T reg_t;
    reg_t   bits;
    MUINT32 val;
} ISP_NVRAM_SW_MSF_GF1_T;

typedef struct {
    FIELD  MSF_GF_EXP_MIN                                          :  8;
    FIELD  MSF_GF_EXP_MIN_SLOPE                                    :  9;
    FIELD  MSF_GF_THD_RATE_MIN                                     :  9;
    FIELD  rsv_26                                                  :  6;
} ISP_SW_MSF_GF2_T;

typedef union {
    typedef ISP_SW_MSF_GF2_T reg_t;
    reg_t   bits;
    MUINT32 val;
} ISP_NVRAM_SW_MSF_GF2_T;

typedef struct {
    FIELD  MSF_GF_ALP_RATE_MIN                                     :  8;
    FIELD  MSF_GF_COEF_A0                                          :  8;
    FIELD  MSF_GF_COEF_A1                                          :  8;
    FIELD  MSF_GF_COEF_A2                                          :  8;
} ISP_SW_MSF_GF3_T;

typedef union {
    typedef ISP_SW_MSF_GF3_T reg_t;
    reg_t   bits;
    MUINT32 val;
} ISP_NVRAM_SW_MSF_GF3_T;

typedef struct {
    FIELD  MSF_GF_COEF_A3                                          :  8;
    FIELD  MSF_GF_COEF_A4                                          :  8;
    FIELD  MSF_GF_COEF_B0                                          :  8;
    FIELD  MSF_GF_COEF_B1                                          :  8;
} ISP_SW_MSF_GF4_T;

typedef union {
    typedef ISP_SW_MSF_GF4_T reg_t;
    reg_t   bits;
    MUINT32 val;
} ISP_NVRAM_SW_MSF_GF4_T;

typedef struct {
    FIELD  MSF_GF_COEF_B2                                          :  8;
    FIELD  MSF_GF_COEF_B3                                          :  8;
    FIELD  MSF_GF_COEF_B4                                          :  8;
    FIELD  MSF_GF_COEF_C0                                          :  8;
} ISP_SW_MSF_GF5_T;

typedef union {
    typedef ISP_SW_MSF_GF5_T reg_t;
    reg_t   bits;
    MUINT32 val;
} ISP_NVRAM_SW_MSF_GF5_T;

typedef struct {
    FIELD  MSF_GF_COEF_C1                                          :  8;
    FIELD  MSF_GF_COEF_C2                                          :  8;
    FIELD  MSF_GF_COEF_C3                                          :  8;
    FIELD  MSF_GF_COEF_C4                                          :  8;
} ISP_SW_MSF_GF6_T;

typedef union {
    typedef ISP_SW_MSF_GF6_T reg_t;
    reg_t   bits;
    MUINT32 val;
} ISP_NVRAM_SW_MSF_GF6_T;

typedef struct {
    FIELD  MSF_BD_THD0_L_Y                                         :  8;
    FIELD  MSF_BD_THD0_H_Y                                         :  8;
    FIELD  MSF_BD_THD1_L_Y                                         :  8;
    FIELD  MSF_BD_THD1_H_Y                                         :  8;
} ISP_SW_MSF_BD7_T;

typedef union {
    typedef ISP_SW_MSF_BD7_T reg_t;
    reg_t   bits;
    MUINT32 val;
} ISP_NVRAM_SW_MSF_BD7_T;

typedef struct {
    FIELD  MSF_BD_THD0_L_UV                                        :  8;
    FIELD  MSF_BD_THD0_H_UV                                        :  8;
    FIELD  MSF_BD_THD1_L_UV                                        :  8;
    FIELD  MSF_BD_THD1_H_UV                                        :  8;
} ISP_SW_MSF_BD8_T;

typedef union {
    typedef ISP_SW_MSF_BD8_T reg_t;
    reg_t   bits;
    MUINT32 val;
} ISP_NVRAM_SW_MSF_BD8_T;

typedef struct {
    FIELD  MSF_AB_THD_MAX                                          :  7;
    FIELD  MSF_AB_GF_MIN                                           :  9;
    FIELD  MSF_AB_NES_EN                                           :  1;
    FIELD  MSF_AB_NES_RATE                                         :  8;
    FIELD  rsv_25                                                  :  7;
} ISP_SW_MSF_AB1_T;

typedef union {
    typedef ISP_SW_MSF_AB1_T reg_t;
    reg_t   bits;
    MUINT32 val;
} ISP_NVRAM_SW_MSF_AB1_T;

typedef struct {
    FIELD  MSF_AB_NES_MAX                                          :  8;
    FIELD  rsv_8                                                   : 24;
} ISP_SW_MSF_AB2_T;

typedef union {
    typedef ISP_SW_MSF_AB2_T reg_t;
    reg_t   bits;
    MUINT32 val;
} ISP_NVRAM_SW_MSF_AB2_T;

typedef struct {
    FIELD  MSF_LC_THD_MAX0                                         :  5;
    FIELD  MSF_LC_THD_MAX1                                         :  5;
    FIELD  MSF_LC_THD_MAX2                                         :  5;
    FIELD  MSF_LC_THD_MAX3                                         :  5;
    FIELD  MSF_LC_THD_MAX4                                         :  5;
    FIELD  MSF_LC_THD_LUM0                                         :  5;
    FIELD  rsv_30                                                  :  2;
} ISP_SW_MSF_LC1_T;

typedef union {
    typedef ISP_SW_MSF_LC1_T reg_t;
    reg_t   bits;
    MUINT32 val;
} ISP_NVRAM_SW_MSF_LC1_T;

typedef struct {
    FIELD  MSF_LC_THD_LUM1                                         :  5;
    FIELD  MSF_LC_THD_LUM2                                         :  5;
    FIELD  MSF_LC_THD_LUM3                                         :  5;
    FIELD  MSF_LC_THD_LUM4                                         :  5;
    FIELD  rsv_20                                                  : 12;
} ISP_SW_MSF_LC2_T;

typedef union {
    typedef ISP_SW_MSF_LC2_T reg_t;
    reg_t   bits;
    MUINT32 val;
} ISP_NVRAM_SW_MSF_LC2_T;

typedef struct {
    FIELD  MSF_SL_THD_MAX0                                         :  5;
    FIELD  MSF_SL_THD_MAX1                                         :  5;
    FIELD  MSF_SL_THD_MAX2                                         :  5;
    FIELD  MSF_SL_THD_MAX3                                         :  5;
    FIELD  MSF_SL_THD_MAX4                                         :  5;
    FIELD  rsv_25                                                  :  7;
} ISP_SW_MSF_SL3_T;

typedef union {
    typedef ISP_SW_MSF_SL3_T reg_t;
    reg_t   bits;
    MUINT32 val;
} ISP_NVRAM_SW_MSF_SL3_T;

typedef struct {
    FIELD  MSF_NES_COUNT_MAX                                       : 16;
    FIELD  MSF_NES_COUNT_MIN                                       :  8;
    FIELD  rsv_24                                                  :  8;
} ISP_SW_MSF_NES1_T;

typedef union {
    typedef ISP_SW_MSF_NES1_T reg_t;
    reg_t   bits;
    MUINT32 val;
} ISP_NVRAM_SW_MSF_NES1_T;

typedef struct {
    FIELD  MSF_NES_STAT_THD                                        : 10;
    FIELD  MSF_NES_SHIFT                                           :  4;
    FIELD  rsv_14                                                  : 18;
} ISP_SW_MSF_NES2_T;

typedef union {
    typedef ISP_SW_MSF_NES2_T reg_t;
    reg_t   bits;
    MUINT32 val;
} ISP_NVRAM_SW_MSF_NES2_T;

typedef struct {
    FIELD  MSF_BP_THD_RATE                                         :  8;
    FIELD  MSF_BP_DIFF_THD0                                        :  7;
    FIELD  MSF_BP_DIFF_THD1                                        :  7;
    FIELD  rsv_22                                                  : 10;
} ISP_SW_MSF_BP_T;

typedef union {
    typedef ISP_SW_MSF_BP_T reg_t;
    reg_t   bits;
    MUINT32 val;
} ISP_NVRAM_SW_MSF_BP_T;

typedef struct {
    FIELD  MSF_VB_RATE_INC                                         :  5;
    FIELD  rsv_5                                                   : 27;
} ISP_SW_MSF_VB_T;

typedef union {
    typedef ISP_SW_MSF_VB_T reg_t;
    reg_t   bits;
    MUINT32 val;
} ISP_NVRAM_SW_MSF_VB_T;

typedef struct {
    FIELD  MSF_NLM_ALPHA_THD                                       :  6;
    FIELD  MSF_NLM_ALPHA_MAX                                       :  9;
    FIELD  MSF_NLM_ES_SCALE                                        :  3;
    FIELD  MSF_NLM_STD_RATE                                        :  8;
    FIELD  rsv_26                                                  :  6;
} ISP_SW_MSF_NLM1_T;

typedef union {
    typedef ISP_SW_MSF_NLM1_T reg_t;
    reg_t   bits;
    MUINT32 val;
} ISP_NVRAM_SW_MSF_NLM1_T;

typedef struct {
    FIELD  MSF_NLM_EDGE_THD                                        :  8;
    FIELD  MSF_NLM_STD_THD0                                        :  8;
    FIELD  MSF_NLM_STD_THD1                                        :  8;
    FIELD  MSF_MSF_NLM_STD_DEF0                                    :  6;
    FIELD  rsv_30                                                  :  2;
} ISP_SW_MSF_NLM2_T;

typedef union {
    typedef ISP_SW_MSF_NLM2_T reg_t;
    reg_t   bits;
    MUINT32 val;
} ISP_NVRAM_SW_MSF_NLM2_T;

typedef struct {
    FIELD  MSF_NLM_STD_DEF1                                        :  6;
    FIELD  MSF_NLM_STD_DEF2                                        :  6;
    FIELD  MSF_NLM_STD_DEF3                                        :  6;
    FIELD  MSF_NLM_STD_DEF4                                        :  6;
    FIELD  MSF_NLM_STD_DEF5                                        :  6;
    FIELD  rsv_30                                                  :  2;
} ISP_SW_MSF_NLM3_T;

typedef union {
    typedef ISP_SW_MSF_NLM3_T reg_t;
    reg_t   bits;
    MUINT32 val;
} ISP_NVRAM_SW_MSF_NLM3_T;

typedef struct {
    FIELD  MSF_ALPHA_MAX_Y                                         : 11;
    FIELD  MSF_ALPHA_MIN_Y                                         : 11;
    FIELD  MSF_ALPHA_RATE_Y0                                       :  6;
    FIELD  rsv_28                                                  :  4;
} ISP_SW_MSF_ALPHA1_T;

typedef union {
    typedef ISP_SW_MSF_ALPHA1_T reg_t;
    reg_t   bits;
    MUINT32 val;
} ISP_NVRAM_SW_MSF_ALPHA1_T;

typedef struct {
    FIELD  MSF_ALPHA_RATE_Y1                                       :  6;
    FIELD  MSF_ALPHA_RATE_Y2                                       :  6;
    FIELD  MSF_ALPHA_RATE_Y3                                       :  6;
    FIELD  MSF_ALPHA_RATE_Y4                                       :  6;
    FIELD  MSF_ALPHA_RATE_Y5                                       :  6;
    FIELD  rsv_30                                                  :  2;
} ISP_SW_MSF_ALPHA2_T;

typedef union {
    typedef ISP_SW_MSF_ALPHA2_T reg_t;
    reg_t   bits;
    MUINT32 val;
} ISP_NVRAM_SW_MSF_ALPHA2_T;

typedef struct {
    FIELD  MSF_ALPHA_MAX_UV                                        : 11;
    FIELD  MSF_ALPHA_MIN_UV                                        : 11;
    FIELD  MSF_ALPHA_RATE_UV0                                      :  6;
    FIELD  rsv_28                                                  :  4;
} ISP_SW_MSF_ALPHA3_T;

typedef union {
    typedef ISP_SW_MSF_ALPHA3_T reg_t;
    reg_t   bits;
    MUINT32 val;
} ISP_NVRAM_SW_MSF_ALPHA3_T;

typedef struct {
    FIELD  MSF_ALPHA_RATE_UV1                                      :  6;
    FIELD  MSF_ALPHA_RATE_UV2                                      :  6;
    FIELD  MSF_ALPHA_RATE_UV3                                      :  6;
    FIELD  MSF_ALPHA_RATE_UV4                                      :  6;
    FIELD  MSF_ALPHA_RATE_UV5                                      :  6;
    FIELD  MFB_D1A_MSF_ALPHA_ONE_EN                                :  1;
    FIELD  rsv_31                                                  :  1;
} ISP_SW_MSF_ALPHA4_T;

typedef union {
    typedef ISP_SW_MSF_ALPHA4_T reg_t;
    reg_t   bits;
    MUINT32 val;
} ISP_NVRAM_SW_MSF_ALPHA4_T;

typedef struct {
    FIELD  MSF_HFE_UV_RATE                                         :  4;
    FIELD  MSF_HFE_EDGE_WT0                                        :  6;
    FIELD  MSF_HFE_EDGE_WT1                                        :  6;
    FIELD  MSF_HFE_EDGE_WT2                                        :  6;
    FIELD  MSF_HFE_EDGE_WT3                                        :  6;
    FIELD  rsv_28                                                  :  4;
} ISP_SW_MSF_HFE1_T;

typedef union {
    typedef ISP_SW_MSF_HFE1_T reg_t;
    reg_t   bits;
    MUINT32 val;
} ISP_NVRAM_SW_MSF_HFE1_T;

typedef struct {
    FIELD  MSF_HFE_EDGE_WT4                                        :  6;
    FIELD  MSF_HFE_NES_EN                                          :  1;
    FIELD  MSF_HFE_NES_RATE                                        :  8;
    FIELD  MSF_MSF_HFE_RATE0                                       :  8;
    FIELD  MSF_MSF_HFE_NES_MAX0                                    :  8;
    FIELD  rsv_31                                                  :  1;
} ISP_SW_MSF_HFE2_T;

typedef union {
    typedef ISP_SW_MSF_HFE2_T reg_t;
    reg_t   bits;
    MUINT32 val;
} ISP_NVRAM_SW_MSF_HFE2_T;

typedef struct {
    FIELD  MSF_MSF_HFE_NES_RANGE0                                  :  8;
    FIELD  MSF_MSF_HFE_NES_THD0                                    :  8;
    FIELD  MSF_HFE_RATE1                                           :  8;
    FIELD  MSF_HFE_NES_MAX1                                        :  8;
} ISP_SW_MSF_HFE3_T;

typedef union {
    typedef ISP_SW_MSF_HFE3_T reg_t;
    reg_t   bits;
    MUINT32 val;
} ISP_NVRAM_SW_MSF_HFE3_T;

typedef struct {
    FIELD  MSF_HFE_NES_RANGE1                                      :  8;
    FIELD  MSF_HFE_NES_THD1                                        :  8;
    FIELD  MSF_HFE_RATE2                                           :  8;
    FIELD  MSF_HFE_NES_MAX2                                        :  8;
} ISP_SW_MSF_HFE4_T;

typedef union {
    typedef ISP_SW_MSF_HFE4_T reg_t;
    reg_t   bits;
    MUINT32 val;
} ISP_NVRAM_SW_MSF_HFE4_T;

typedef struct {
    FIELD  MSF_HFE_NES_RANGE2                                      :  8;
    FIELD  MSF_HFE_NES_THD2                                        :  8;
    FIELD  MSF_HFE_RATE3                                           :  8;
    FIELD  MSF_HFE_NES_MAX3                                        :  8;
} ISP_SW_MSF_HFE5_T;

typedef union {
    typedef ISP_SW_MSF_HFE5_T reg_t;
    reg_t   bits;
    MUINT32 val;
} ISP_NVRAM_SW_MSF_HFE5_T;

typedef struct {
    FIELD  MSF_HFE_NES_RANGE3                                      :  8;
    FIELD  MSF_HFE_NES_THD3                                        :  8;
    FIELD  MSF_HFE_RATE4                                           :  8;
    FIELD  MSF_HFE_NES_MAX4                                        :  8;
} ISP_SW_MSF_HFE6_T;

typedef union {
    typedef ISP_SW_MSF_HFE6_T reg_t;
    reg_t   bits;
    MUINT32 val;
} ISP_NVRAM_SW_MSF_HFE6_T;

typedef struct {
    FIELD  MSF_HFE_NES_RANGE4                                      :  8;
    FIELD  MSF_HFE_NES_THD4                                        :  8;
    FIELD  MSF_HFE_RATE5                                           :  8;
    FIELD  MSF_HFE_NES_MAX5                                        :  8;
} ISP_SW_MSF_HFE7_T;

typedef union {
    typedef ISP_SW_MSF_HFE7_T reg_t;
    reg_t   bits;
    MUINT32 val;
} ISP_NVRAM_SW_MSF_HFE7_T;

typedef struct {
    FIELD  MSF_HFE_NES_RANGE5                                      :  8;
    FIELD  MSF_HFE_NES_THD5                                        :  8;
    FIELD  rsv_16                                                  : 16;
} ISP_SW_MSF_HFE8_T;

typedef union {
    typedef ISP_SW_MSF_HFE8_T reg_t;
    reg_t   bits;
    MUINT32 val;
} ISP_NVRAM_SW_MSF_HFE8_T;

typedef struct {
    FIELD  MSF_CM_ACCU_THD                                         :  8;
    FIELD  rsv_8                                                   : 24;
} ISP_SW_MSF_ACCU_T;

typedef union {
    typedef ISP_SW_MSF_ACCU_T reg_t;
    reg_t   bits;
    MUINT32 val;
} ISP_NVRAM_SW_MSF_ACCU_T;

typedef struct {
    FIELD  MSF_EC_MASK_Y_SIZE                                      :  2;
    FIELD  MSF_EC_MASK_UV_SIZE                                     :  1;
    FIELD  MSF_EC_UV_RATE                                          :  7;
    FIELD  MSF_EC_DOWN_RATE                                        :  5;
    FIELD  MSF_EC_LIMIT_RATE                                       :  6;
    FIELD  MSF_EC_PRE_WEIGHT                                       :  5;
    FIELD  MSF_EC_CUR_WEIGHT                                       :  5;
    FIELD  rsv_31                                                  :  1;
} ISP_SW_MSF_EDGE1_T;

typedef union {
    typedef ISP_SW_MSF_EDGE1_T reg_t;
    reg_t   bits;
    MUINT32 val;
} ISP_NVRAM_SW_MSF_EDGE1_T;

typedef struct {
    FIELD  MSF_ES_MASK_Y_SIZE                                      :  2;
    FIELD  MSF_ES_MASK_UV_SIZE                                     :  1;
    FIELD  MSF_ES_UV_RATE                                          :  7;
    FIELD  MSF_ES_DOWN_RATE                                        :  5;
    FIELD  MSF_ES_LIMIT_RATE                                       :  6;
    FIELD  MSF_ES_PRE_WEIGHT                                       :  5;
    FIELD  MSF_ES_CUR_WEIGHT                                       :  5;
    FIELD  rsv_31                                                  :  1;
} ISP_SW_MSF_EDGE2_T;

typedef union {
    typedef ISP_SW_MSF_EDGE2_T reg_t;
    reg_t   bits;
    MUINT32 val;
} ISP_NVRAM_SW_MSF_EDGE2_T;

typedef struct {
    FIELD  MSF_EE_MASK_Y_SIZE                                      :  2;
    FIELD  MSF_EE_MASK_UV_SIZE                                     :  1;
    FIELD  MSF_EE_UV_RATE                                          :  7;
    FIELD  MSF_EE_DOWN_RATE                                        :  5;
    FIELD  MSF_EE_LIMIT_RATE                                       :  6;
    FIELD  MSF_EE_PRE_WEIGHT                                       :  5;
    FIELD  MSF_EE_CUR_WEIGHT                                       :  5;
    FIELD  rsv_31                                                  :  1;
} ISP_SW_MSF_EDGE3_T;

typedef union {
    typedef ISP_SW_MSF_EDGE3_T reg_t;
    reg_t   bits;
    MUINT32 val;
} ISP_NVRAM_SW_MSF_EDGE3_T;

typedef union {
    struct {
        ISP_NVRAM_SW_MSF_INFO_T                  info;
        ISP_NVRAM_SW_MSF_FUNC_T                  func;
        ISP_NVRAM_SW_MSF_MS1_T                   ms1;
        ISP_NVRAM_SW_MSF_MS2_T                   ms2;
        ISP_NVRAM_SW_MSF_MS3_T                   ms3;
        ISP_NVRAM_SW_MSF_MS4_T                   ms4;
        ISP_NVRAM_SW_MSF_FD1_T                   fd1;
        ISP_NVRAM_SW_MSF_FD2_T                   fd2;
        ISP_NVRAM_SW_MSF_FD3_T                   fd3;
        ISP_NVRAM_SW_MSF_FD4_T                   fd4;
        ISP_NVRAM_SW_MSF_FD5_T                   fd5;
        ISP_NVRAM_SW_MSF_FD6_T                   fd6;
        ISP_NVRAM_SW_MSF_FD7_T                   fd7;
        ISP_NVRAM_SW_MSF_FD8_T                   fd8;
        ISP_NVRAM_SW_MSF_GD1_T                   gd1;
        ISP_NVRAM_SW_MSF_GD2_T                   gd2;
        ISP_NVRAM_SW_MSF_GD3_T                   gd3;
        ISP_NVRAM_SW_MSF_GD4_T                   gd4;
        ISP_NVRAM_SW_MSF_GD5_T                   gd5;
        ISP_NVRAM_SW_MSF_GD6_T                   gd6;
        ISP_NVRAM_SW_MSF_GD7_T                   gd7;
        ISP_NVRAM_SW_MSF_GD8_T                   gd8;
        ISP_NVRAM_SW_MSF_MD1_T                   md1;
        ISP_NVRAM_SW_MSF_MD2_T                   md2;
        ISP_NVRAM_SW_MSF_MD3_T                   md3;
        ISP_NVRAM_SW_MSF_MD4_T                   md4;
        ISP_NVRAM_SW_MSF_MD5_T                   md5;
        ISP_NVRAM_SW_MSF_MD6_T                   md6;
        ISP_NVRAM_SW_MSF_MD7_T                   md7;
        ISP_NVRAM_SW_MSF_MD8_T                   md8;
        ISP_NVRAM_SW_MSF_RD1_T                   rd1;
        ISP_NVRAM_SW_MSF_RD2_T                   rd2;
        ISP_NVRAM_SW_MSF_RD3_T                   rd3;
        ISP_NVRAM_SW_MSF_RD4_T                   rd4;
        ISP_NVRAM_SW_MSF_RD5_T                   rd5;
        ISP_NVRAM_SW_MSF_RD6_T                   rd6;
        ISP_NVRAM_SW_MSF_RD7_T                   rd7;
        ISP_NVRAM_SW_MSF_GF1_T                   gf1;
        ISP_NVRAM_SW_MSF_GF2_T                   gf2;
        ISP_NVRAM_SW_MSF_GF3_T                   gf3;
        ISP_NVRAM_SW_MSF_GF4_T                   gf4;
        ISP_NVRAM_SW_MSF_GF5_T                   gf5;
        ISP_NVRAM_SW_MSF_GF6_T                   gf6;
        ISP_NVRAM_SW_MSF_BD7_T                   bd7;
        ISP_NVRAM_SW_MSF_BD8_T                   bd8;
        ISP_NVRAM_SW_MSF_AB1_T                   ab1;
        ISP_NVRAM_SW_MSF_AB2_T                   ab2;
        ISP_NVRAM_SW_MSF_LC1_T                   lc1;
        ISP_NVRAM_SW_MSF_LC2_T                   lc2;
        ISP_NVRAM_SW_MSF_SL3_T                   sl3;
        ISP_NVRAM_SW_MSF_NES1_T                  nes1;
        ISP_NVRAM_SW_MSF_NES2_T                  nes2;
        ISP_NVRAM_SW_MSF_BP_T                    bp;
        ISP_NVRAM_SW_MSF_VB_T                    vb;
        ISP_NVRAM_SW_MSF_NLM1_T                  nlm1;
        ISP_NVRAM_SW_MSF_NLM2_T                  nlm2;
        ISP_NVRAM_SW_MSF_NLM3_T                  nlm3;
        ISP_NVRAM_SW_MSF_ALPHA1_T                alpha1;
        ISP_NVRAM_SW_MSF_ALPHA2_T                alpha2;
        ISP_NVRAM_SW_MSF_ALPHA3_T                alpha3;
        ISP_NVRAM_SW_MSF_ALPHA4_T                alpha4;
        ISP_NVRAM_SW_MSF_HFE1_T                  hfe1;
        ISP_NVRAM_SW_MSF_HFE2_T                  hfe2;
        ISP_NVRAM_SW_MSF_HFE3_T                  hfe3;
        ISP_NVRAM_SW_MSF_HFE4_T                  hfe4;
        ISP_NVRAM_SW_MSF_HFE5_T                  hfe5;
        ISP_NVRAM_SW_MSF_HFE6_T                  hfe6;
        ISP_NVRAM_SW_MSF_HFE7_T                  hfe7;
        ISP_NVRAM_SW_MSF_HFE8_T                  hfe8;
        ISP_NVRAM_SW_MSF_ACCU_T                  accu;
        ISP_NVRAM_SW_MSF_EDGE1_T                 edge1;
        ISP_NVRAM_SW_MSF_EDGE2_T                 edge2;
        ISP_NVRAM_SW_MSF_EDGE3_T                 edge3;
    };
    enum { COUNT = 73 };
    MUINT32 set[COUNT];
} FEATURE_NVRAM_SW_MSF_T;

typedef struct NVRAM_CAMERA_FEATURE_STRUCT_t {
    NVRAM_CAMERA_FEATURE_GIS_STRUCT         gis;
    NVRAM_CAMERA_FEATURE_VERSION_T          VER_FOR_TUNING;
} NVRAM_CAMERA_FEATURE_STRUCT, *PNVRAM_CAMERA_FEATURE_STRUCT;

typedef union {
    struct {
        MUINT32 StereoData[MTK_STEREO_KERNEL_NVRAM_LENGTH];
        float DepthAfData[(MAXIMUM_NVRAM_CAMERA_GEOMETRY_FILE_SIZE
              -MTK_STEREO_KERNEL_NVRAM_LENGTH*sizeof(MUINT32))/sizeof(float)];
    } StereoNvramData;

    UINT8   Data[MAXIMUM_NVRAM_CAMERA_GEOMETRY_FILE_SIZE];
} NVRAM_CAMERA_GEOMETRY_STRUCT;

typedef struct NVRAM_CAMERA_FOV_STRUCT_t {
    UINT8   Data[MAXIMUM_NVRAM_CAMERA_FOV_FILE_SIZE];
} NVRAM_CAMERA_FOV_STRUCT, *PNVRAM_CAMERA_FOV_STRUCT;

static_assert(
        sizeof(NVRAM_CAMERA_FOV_STRUCT) <= MAXIMUM_NVRAM_CAMERA_FOV_FILE_SIZE,
        "nvram fov size is not enough");

#endif  // INCLUDE_MTKCAM_CORE_ISPHAL_MT6878_CAMERA_CUSTOM_NVRAM_H_

