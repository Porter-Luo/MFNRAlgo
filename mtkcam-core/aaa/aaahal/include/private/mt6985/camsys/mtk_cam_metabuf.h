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

#ifndef AAA_AAAHAL_INCLUDE_PRIVATE_MT6985_CAMSYS_MTK_CAM_METABUF_H_
#define AAA_AAAHAL_INCLUDE_PRIVATE_MT6985_CAMSYS_MTK_CAM_METABUF_H_

#include <stdlib.h>

#include <camsys/mtk_cam_3a_user.h>
#include <camsys/mtk_cam_reg_user.h>



/**
 * Common stuff for all statistics
 */

#define MTK_CAM_UAPI_MAX_CORE_NUM (3)

/**
 * struct mtk_cam_uapi_pipeline_config - pipeline configuration
 *
 * @num_of_core: The number of isp cores
 */
struct mtk_cam_uapi_pipeline_config {
  __u32  num_of_core;
  struct  mtk_cam_uapi_meta_size core_data_size;
  __u32  core_pxl_mode_lg2;
};

/**
 *  A U T O  E X P O S U R E
 */

/* TODO: Need to check the size of MTK_CAM_AE_HIST_MAX_BIN*/
#define MTK_CAM_UAPI_AE_STATS_HIST_MAX_BIN (1024)

/**
 *  A E  A N D   A W B
 */

#define MTK_CAM_UAPI_AAO_BLK_SIZE (32)
#define MTK_CAM_UAPI_AAO_MAX_BLK_X (128)
#define MTK_CAM_UAPI_AAO_MAX_BLK_Y (128)
#define MTK_CAM_UAPI_AAO_MAX_BUF_SIZE (MTK_CAM_UAPI_AAO_BLK_SIZE \
      * MTK_CAM_UAPI_AAO_MAX_BLK_X \
      * MTK_CAM_UAPI_AAO_MAX_BLK_Y)

#define MTK_CAM_UAPI_AHO_BLK_SIZE (3)
#define MTK_CAM_UAPI_AAHO_HIST_SIZE  (6 * 1024 * MTK_CAM_UAPI_AHO_BLK_SIZE \
      + 14 * 256 * MTK_CAM_UAPI_AHO_BLK_SIZE)
#define MTK_CAM_UAPI_AAHO_MAX_BUF_SIZE  (MTK_CAM_UAPI_MAX_CORE_NUM * \
      MTK_CAM_UAPI_AAHO_HIST_SIZE)

/**
 * struct mtk_cam_uapi_ae_awb_stats - statistics of ae and awb
 *
 * @aao_buf:       The buffer for AAHO statistic hardware output.
 *        The maximum size of the buffer is defined with
 *        MTK_CAM_UAPI_AAO_MAX_BUF_SIZE
 * @aaho_buf:      The buffer for AAHO statistic hardware output.
 *        The maximum size of the buffer is defined with
 *        MTK_CAM_UAPI_AAHO_MAX_BUF_SIZE.
 *
 * This is the AE and AWB statistic returned to user. From  our hardware's
 * point of view, we can't separate the AE and AWB output result, so I use
 * a struct to retutn them.
 */
struct mtk_cam_uapi_ae_awb_stats {
  __u32 awb_stat_en_status;
  __u32 awb_qbn_acc;
  __u32 ae_stat_en_status;
  struct mtk_cam_uapi_meta_hw_buf aao_buf;
  struct mtk_cam_uapi_meta_hw_buf aaho_buf;
};

/**
 *  A U T O  F O C U S
 */

#define MTK_CAM_UAPI_AFO_BLK_SIZ    (32)
#define MTK_CAM_UAPI_AFO_MAX_BLK_NUM (128 * 128)
#define MTK_CAM_UAPI_AFO_MAX_BUF_SIZE   (MTK_CAM_UAPI_AFO_BLK_SIZ \
      * MTK_CAM_UAPI_AFO_MAX_BLK_NUM)

/**
 * struct mtk_cam_uapi_af_stats - af statistics
 *
 * @blk_num_x: block number of horizontal direction
 * @blk_num_y: block number of vertical direction
 * @afo_buf:    the buffer for AAHO statistic hardware output. The maximum
 *      size of the buffer is defined with
 *      MTK_CAM_UAPI_AFO_MAX_BUF_SIZE.
 */
struct mtk_cam_uapi_af_stats {
  __u32 blk_num_x;
  __u32 blk_num_y;
  struct mtk_cam_uapi_meta_hw_buf afo_buf;
};

/**
 *  F L I C K E R
 */

/* FLK's hardware output block size: 64 bits */
#define MTK_CAM_UAPI_FLK_BLK_SIZE (8)

/* Maximum block size (each line) of Mediatek flicker statistic */
#define MTK_CAM_UAPI_FLK_MAX_STAT_BLK_NUM (6)

/* Maximum height (in pixel) that driver can support */
#define MTK_CAM_UAPI_FLK_MAX_FRAME_HEIGHT (9000)
#define MTK_CAM_UAPI_FLK_MAX_BUF_SIZE                              \
  (MTK_CAM_UAPI_FLK_BLK_SIZE * MTK_CAM_UAPI_FLK_MAX_STAT_BLK_NUM * \
  MTK_CAM_UAPI_FLK_MAX_FRAME_HEIGHT)

/**
 * struct mtk_cam_uapi_flk_stats
 *
 * @flko_buf: the buffer for FLKO statistic hardware output. The maximum
 *         size of the buffer is defined with MTK_CAM_UAPI_FLK_MAX_BUF_SIZE.
 */
struct mtk_cam_uapi_flk_stats {
  struct mtk_cam_uapi_meta_hw_buf flko_buf;
};

/**
 *  T S F
 */

#define MTK_CAM_UAPI_TSFSO_SIZE (40 * 30 * 3 * 4)

/**
 * struct mtk_cam_uapi_tsf_stats - TSF statistic data
 *
 * @tsfo_buf: The buffer for tsf statistic hardware output. The buffer size
 *        is defined in MTK_CAM_UAPI_TSFSO_SIZE.
 *
 * This output is for Mediatek proprietary algorithm
 */
struct mtk_cam_uapi_tsf_stats {
  struct mtk_cam_uapi_meta_hw_buf tsfo_r1_buf;
  struct mtk_cam_uapi_meta_hw_buf tsfo_r2_buf;
};

/**
 * struct mtk_cam_uapi_pd_stats - statistics of pd
 *
 * @stats_src:     source width and heitgh of the statistics.
 * @stride:     stride value used by
 * @pdo_buf:     The buffer for PD statistic hardware output.
 *
 * This is the PD statistic returned to user.
 */
struct mtk_cam_uapi_pd_stats {
  struct  mtk_cam_uapi_meta_size stats_src;
  __u32  stride;
  struct  mtk_cam_uapi_meta_hw_buf pdo_buf;
};

struct mtk_cam_uapi_timestamp {
  __u64 timestamp_buf[128];
};

/**
 *  T O N E
 */
#define MTK_CAM_UAPI_LTMSO_SIZE (12 * 9 * 19 * 8)
#define MTK_CAM_UAPI_LTMSHO_SIZE (130 * 8)
#define MTK_CAM_UAPI_TCYSO_SIZE (68)

/**
 * struct mtk_cam_uapi_ltm_stats - Tone1 statistic data for
 *            Mediatek proprietary algorithm
 *
 * @ltmso_buf:  The buffer for ltm statistic hardware output. The buffer size
 *    is defined in MTK_CAM_UAPI_LTMSO_SIZE.
 * @ltmsho_buf:  The buffer for ltm statistic hardware output. The buffer size
 *    is defined in MTK_CAM_UAPI_LTMSHO_SIZE.
 * @blk_num_x: block number of horizontal direction
 * @blk_num_y:  block number of vertical direction
 *
 * For Mediatek proprietary algorithm
 */
struct mtk_cam_uapi_ltm_stats {
  struct mtk_cam_uapi_meta_hw_buf ltmso_buf;
  struct mtk_cam_uapi_meta_hw_buf ltmsho_buf;
  __u8  blk_num_x;
  __u8  blk_num_y;
};

/**
 * struct mtk_cam_uapi_tcys_stats - Tone2 statistic data for Mediatek
 *                                  proprietary algorithm
 *
 * @tcyso_buf: The buffer for tcy statistic hardware output. The buffer size
 *           is defined in MTK_CAM_UAPI_TCYSO_SIZE (68)
 */
struct mtk_cam_uapi_tcys_stats {
  struct mtk_cam_uapi_meta_hw_buf tcyso_buf;
};

/**
 * struct mtk_cam_uapi_act_stats - act statistic data for Mediatek
 *                                  proprietary algorithm
 *
 * @actso_buf: The buffer for act statistic hardware output. The buffer size
 *           is defined in MTK_CAM_UAPI_ACTSO_SIZE (768)
 */
#define MTK_CAM_UAPI_ACTSO_SIZE (768)
struct mtk_cam_uapi_act_stats {
  struct mtk_cam_uapi_meta_hw_buf actso_buf;
};

enum mtk_cam_uapi_pmrg_r7_select_control {
  MTK_CAM_UAPI_PMRG_R7_SEL_AFTER_SEP_R2,
  MTK_CAM_UAPI_PMRG_R7_SEL_AFTER_BPC_R1,
  MTK_CAM_UAPI_PMRG_R7_SEL_AFTER_LTM,
  MTK_CAM_UAPI_PMRG_R7_SEL_AFTER_BPS,
  MTK_CAM_UAPI_PMRG_R7_SEL_AFTER_BPC_R2,
  MTK_CAM_UAPI_PMRG_R7_SEL_FULLY_PROCESSED =
    MTK_CAM_UAPI_PMRG_R7_SEL_AFTER_LTM,
};

struct mtk_cam_uapi_pmrg_r7_sel_param {
  __u32 select_control;
};

/**
 *  C O N F I D E N T I A L  P A R T
 */

enum mtk_cam_uapi_drz1n_select_control {
  MTK_CAM_UAPI_DRZH1N_SEL_FROM_DRZ3_4,
  MTK_CAM_UAPI_DRZH1N_SEL_FROM_CCM_R1,
  MTK_CAM_UAPI_DRZH1N_SEL_FROM_CCM_R2
};

enum mtk_cam_uapi_bin_select_control {
  MTK_CAM_UAPI_BIN_SEL_FROM_TG,
  MTK_CAM_UAPI_BIN_SEL_FROM_RAWI_R2,
  MTK_CAM_UAPI_BIN_SEL_FROM_RAWI_R3
};

/* The following sw setting are generated by script */
/*
* struct mtk_cam_uapi_bpc_param_prot - BPC parameters *
*/
#define MTK_CAM_BPCI_TABLE_SIZE (32)
struct mtk_cam_uapi_bpc_param_prot {
  __u32 x_size;
  __u32 y_size;
  __u32 stride;
  __u8 table[MTK_CAM_BPCI_TABLE_SIZE];
};

/*
* struct mtk_cam_uapi_cac_param_prot - CAC parameters *
*/
#define MTK_CAM_CACI_TABLE_SIZE (50000)
struct mtk_cam_uapi_cac_param_prot {
  __u32 x_size;
  __u32 y_size;
  __u32 stride;
  __u8 table[MTK_CAM_CACI_TABLE_SIZE];
};

/*
* struct mtk_cam_uapi_ccm_param_prot - CCM parameters *
*/
struct mtk_cam_uapi_ccm_param_prot {
  __u32 ccm_acc;
  __u32 ccm_cfc_en;
};

/*
* struct mtk_cam_uapi_drzh2n_param_prot - DRZH2N parameters *
*/
struct mtk_cam_uapi_drzh2n_param_prot {
  __u32 drzh2n_hori_tbl_sel;
  __u32 drzh2n_vert_tbl_sel;
};

/*
* struct mtk_cam_uapi_drzs4n_param_prot - DRZS4N parameters *
*/
struct mtk_cam_uapi_drzs4n_param_prot {
  __u32 drzs4n_hori_tbl_sel;
  __u32 drzs4n_vert_tbl_sel;
};

/*
* struct mtk_cam_uapi_drzs8t_param_prot - DRZS8T parameters *
*/
struct mtk_cam_uapi_drzs8t_param_prot {
  __u32 tbl_shift;
  __u32 tbl_min;
};

/*
* struct mtk_cam_uapi_fus_param_prot - FUS parameters *
*/
struct mtk_cam_uapi_fus_param_prot {
  __u32 fus_ref_bit_sft_0;
  __u32 fus_ref_bit_sft_1;
  __u32 fus_ref_bit_sft_2;
  __u32 fus_ref_bit_sft_lst;
};

/*
* struct mtk_cam_uapi_lsc_param_prot - LSC parameters *
*/
#define MTK_CAM_LSCI_TABLE_SIZE (32768)
struct mtk_cam_uapi_lsc_param_prot {
  __u32 x_blk_num;
  __u32 y_blk_num;
  __u32 x_size;
  __u32 y_size;
  __u32 stride;
  __u8 table[MTK_CAM_LSCI_TABLE_SIZE];
};

/*
* struct mtk_cam_uapi_ltms_param_prot - LTMS parameters *
*/
struct mtk_cam_uapi_ltms_param_prot {
  __u32 ltms_gamma_en;
  __u32 ratio_x_start;
  __u32 ratio_y_start;
  __u32 ratio_x_end;
  __u32 ratio_y_end;
};

/*
* struct mtk_cam_uapi_rnr_param_prot - RNR parameters *
*/
struct mtk_cam_uapi_rnr_param_prot {
  __u32 rnr_slk_en;
};

/*
* struct mtk_cam_uapi_wb_param_prot - WB parameters *
*/
#define MTK_CAM_WB_DEBUG_INFO_SIZE (39)
struct mtk_cam_uapi_wb_param_prot {
  __u32 debug_info[MTK_CAM_WB_DEBUG_INFO_SIZE];
};

/*
* struct mtk_cam_uapi_awb_param_prot - AWB parameters *
*/
struct mtk_cam_uapi_awb_param_prot {
  __s32 rot_cos;
  __s32 rot_sin;
};

/*
* struct mtk_cam_uapi_slk_param_prot - SLK parameters *
*/
struct mtk_cam_uapi_slk_param_prot {
  __u32 center_x;
  __u32 center_y;
  __u32 radius_0;
  __u32 radius_1;
  __u32 radius_2;
  __u32 gain0;
  __u32 gain1;
  __u32 gain2;
  __u32 gain3;
  __u32 gain4;
};

/*
* struct mtk_cam_uapi_drzh1n_sel_param_prot - DRZH1N_SEL parameters *
*/
struct mtk_cam_uapi_drzh1n_sel_param_prot {
  __u32 select_control;
};

/*
* struct mtk_cam_uapi_bin_sel_param_prot - BIN_SEL parameters *
*/
struct mtk_cam_uapi_bin_sel_param_prot {
  __u32 select_control;
};

/*
* struct mtk_cam_uapi_yuvo_param_prot - YUVO parameters *
*/
struct mtk_cam_uapi_yuvo_param_prot {
  __u32 drzh2n_fixed_down_ratio;
};

/*
* struct mtk_cam_uapi_vhdr_param_prot - VHDR parameters *
*/
struct mtk_cam_uapi_vhdr_param_prot {
  __u32 operator_bit_r1;
  __u32 operator_bit_r2;
  __u32 operator_bit_r3;
};


/* script generation done */

/**
 *  V 4 L 2  M E T A  B U F F E R  L A Y O U T
 */

/*
 *  struct mtk_cam_uapi_meta_raw_stats_cfg
 *
 *  @ae_awb_enable: To indicate if AE and AWB should be enblaed or not. If
 *        it is 1, it means that we enable the following parts of
 *        hardware:
 *        (1) AE/AWB
 *        (2) aao
 *        (3) aaho
 *  @af_enable:     To indicate if AF should be enabled or not. If it is 1,
 *        it means that the AF and afo is enabled.
 *  @dgn_enable:    To indicate if dgn module should be enabled or not.
 *  @flk_enable:    If it is 1, it means flk and flko is enable. If ie is 0,
 *        both flk and flko is disabled.
 *  @tsf_enable:    If it is 1, it means tsfs and tsfso is enable. If ie is 0,
 *        both tsfs and tsfso is disabled.
 *  @wb_enable:     To indicate if wb module should be enabled or not.
 *  @pde_enable:    To indicate if pde module should be enabled or not.
 *  @ae_param:  AE Statistic window config
 *  @awb_param: AWB statistic configuration control
 *  @dgn_param: DGN settings
 *  @flk_param: Flicker statistic configuration
 *  @tsf_param: tsf statistic configuration
 *  @wb_param:  WB settings
 *  @pde_param: pde settings
 */
struct mtk_cam_uapi_meta_raw_stats_cfg {
  __s8 ae_awb_enable;
  __s8 af_enable;
  __s8 dgn_enable;
  __s8 flk_enable;
  __s8 tsf_enable;
  __s8 wb_enable;
  __s8 pde_enable;

  struct mtk_cam_uapi_ae_param ae_param;
  struct mtk_cam_uapi_awb_param awb_param;
  struct mtk_cam_uapi_af_param af_param;
  struct mtk_cam_uapi_dgn_param dgn_param;
  struct mtk_cam_uapi_flk_param flk_param;
  struct mtk_cam_uapi_tsf_param tsf_param;
  struct mtk_cam_uapi_wb_param wb_param;
  struct mtk_cam_uapi_pde_param pde_param;
  struct mtk_cam_uapi_pmrg_r7_sel_param pmrg_r7_sel_param;

  struct mtk_cam_uapi_prot {
  /**
   * Not open source - Parameters
   */
  /* The following top control are generated by script */
  __u8 dm_tuning_enable;
  __u8 drzh2n_r1_tuning_enable;
  __u8 drzh2n_r2_tuning_enable;
  __u8 drzh2n_r3_tuning_enable;
  __u8 drzh2n_r4_tuning_enable;
  __u8 drzh2n_r5_tuning_enable;
  __u8 drzh2n_r6_tuning_enable;
  __u8 drzh2n_r7_tuning_enable;
  __u8 drzh2n_r8_tuning_enable;
  __u8 drzh2n_r11_tuning_enable;
  __u8 drzh2n_r12_tuning_enable;
  __u8 drzs4n_r1_tuning_enable;
  __u8 drzs4n_r3_tuning_enable;
  __u8 drzs8t_r1_tuning_enable;
  __u8 drzs8t_r2_tuning_enable;
  __u8 ggm_r1_tuning_enable;
  __u8 ggm_r2_tuning_enable;
  __u8 ggm_r3_tuning_enable;
  __u8 qrm_tuning_enable;
  __u8 bpc_r1_enable;
  __u8 bpc_r2_enable;
  __u8 bpc_r3_enable;
  __u8 cac_enable;
  __u8 ccm_r1_enable;
  __u8 ccm_r2_enable;
  __u8 ccm_r3_enable;
  __u8 cgn_enable;
  __u8 fus_enable;
  __u8 g2c_r1_enable;
  __u8 g2c_r2_enable;
  __u8 g2c_r3_enable;
  __u8 hlr_enable;
  __u8 lsc_enable;
  __u8 ltms_enable;
  __u8 ltm_enable;
  __u8 obc_r1_enable;
  __u8 obc_r2_enable;
  __u8 obc_r3_enable;
  __u8 qbpc_enable;
  __u8 rgbwm_enable;
  __u8 rnr_r1_enable;
  __u8 rnr_r2_enable;
  __u8 rnr_r3_enable;
  __u8 tcys_enable;
  __u8 tcy_r1_enable;
  __u8 tcy_r2_enable;


  struct mtk_cam_uapi_bpc_param_prot bpc_param;
  struct mtk_cam_uapi_cac_param_prot cac_param;
  struct mtk_cam_uapi_ccm_param_prot ccm_r1_param;
  struct mtk_cam_uapi_ccm_param_prot ccm_r2_param;
  struct mtk_cam_uapi_ccm_param_prot ccm_r3_param;
  struct mtk_cam_uapi_drzh2n_param_prot drzh2n_r1_param;
  struct mtk_cam_uapi_drzh2n_param_prot drzh2n_r2_param;
  struct mtk_cam_uapi_drzh2n_param_prot drzh2n_r3_param;
  struct mtk_cam_uapi_drzh2n_param_prot drzh2n_r4_param;
  struct mtk_cam_uapi_drzh2n_param_prot drzh2n_r5_param;
  struct mtk_cam_uapi_drzh2n_param_prot drzh2n_r6_param;
  struct mtk_cam_uapi_drzh2n_param_prot drzh2n_r7_param;
  struct mtk_cam_uapi_drzh2n_param_prot drzh2n_r8_param;
  struct mtk_cam_uapi_drzh2n_param_prot drzh2n_r11_param;
  struct mtk_cam_uapi_drzh2n_param_prot drzh2n_r12_param;
  struct mtk_cam_uapi_drzs4n_param_prot drzs4n_r1_param;
  struct mtk_cam_uapi_drzs4n_param_prot drzs4n_r3_param;
  struct mtk_cam_uapi_drzs8t_param_prot drzs8t_r1_param;
  struct mtk_cam_uapi_drzs8t_param_prot drzs8t_r2_param;
  struct mtk_cam_uapi_fus_param_prot fus_param;
  struct mtk_cam_uapi_lsc_param_prot lsc_param;
  struct mtk_cam_uapi_ltms_param_prot ltms_param;
  struct mtk_cam_uapi_rnr_param_prot rnr_r1_param;
  struct mtk_cam_uapi_rnr_param_prot rnr_r2_param;
  struct mtk_cam_uapi_rnr_param_prot rnr_r3_param;
  struct mtk_cam_uapi_wb_param_prot wb_param;
  struct mtk_cam_uapi_awb_param_prot awb_param;
  struct mtk_cam_uapi_slk_param_prot slk_param;
  struct mtk_cam_uapi_drzh1n_sel_param_prot drzh1n_sel_param;
  struct mtk_cam_uapi_bin_sel_param_prot bin_sel_param;
  struct mtk_cam_uapi_yuvo_param_prot yuvo_r2_param;
  struct mtk_cam_uapi_yuvo_param_prot yuvo_r4_param;
  struct mtk_cam_uapi_vhdr_param_prot vhdr_param;

  /**
   * Not open source - direct-written registers
   */
  /* The following module stuctures are generated by script */
  struct mtk_cam_uapi_regmap_raw_bpc bpc_r1;
  struct mtk_cam_uapi_regmap_raw_bpc bpc_r2;
  struct mtk_cam_uapi_regmap_raw_bpc bpc_r3;
  struct mtk_cam_uapi_regmap_raw_cac cac_r1;
  struct mtk_cam_uapi_regmap_raw_ccm ccm_r1;
  struct mtk_cam_uapi_regmap_raw_ccm ccm_r2;
  struct mtk_cam_uapi_regmap_raw_ccm ccm_r3;
  struct mtk_cam_uapi_regmap_raw_cgn cgn_r1;
  struct mtk_cam_uapi_regmap_raw_dm dm_r1;
  struct mtk_cam_uapi_regmap_raw_fus fus_r1;
  struct mtk_cam_uapi_regmap_raw_g2c g2c_r1;
  struct mtk_cam_uapi_regmap_raw_g2c g2c_r2;
  struct mtk_cam_uapi_regmap_raw_g2c g2c_r3;
  struct mtk_cam_uapi_regmap_raw_ggm ggm_r1;
  struct mtk_cam_uapi_regmap_raw_ggm ggm_r2;
  struct mtk_cam_uapi_regmap_raw_ggm ggm_r3;
  struct mtk_cam_uapi_regmap_raw_hlr hlr_r1;
  struct mtk_cam_uapi_regmap_raw_lsc lsc_r1;
  struct mtk_cam_uapi_regmap_raw_ltms ltms_r1;
  struct mtk_cam_uapi_regmap_raw_ltm ltm_r1;
  struct mtk_cam_uapi_regmap_raw_obc obc_r1;
  struct mtk_cam_uapi_regmap_raw_obc obc_r2;
  struct mtk_cam_uapi_regmap_raw_obc obc_r3;
  struct mtk_cam_uapi_regmap_raw_qbpc qbpc_r1;
  struct mtk_cam_uapi_regmap_raw_qrm qrm_r1;
  struct mtk_cam_uapi_regmap_raw_rgbwm rgbwm_r1;
  struct mtk_cam_uapi_regmap_raw_rnr rnr_r1;
  struct mtk_cam_uapi_regmap_raw_rnr rnr_r2;
  struct mtk_cam_uapi_regmap_raw_rnr rnr_r3;
  struct mtk_cam_uapi_regmap_raw_tcys tcys_r1;
  struct mtk_cam_uapi_regmap_raw_tcy tcy_r1;
  struct mtk_cam_uapi_regmap_raw_tcy tcy_r2;
  struct mtk_cam_uapi_regmap_raw_tsfs tsfs_r1;

  /* script generation done */
  } prot;
};

struct mtk_cam_uapi_meta_raw_stats_w_cfg {
  __s8 ae_awb_enable;
  __s8 af_enable;
  __s8 dgn_enable;
  __s8 flk_enable;
  __s8 tsf_enable;

  struct mtk_cam_uapi_ae_param ae_param;
  struct mtk_cam_uapi_awb_param awb_param;
  struct mtk_cam_uapi_af_param af_param;
  struct mtk_cam_uapi_dgn_param dgn_param;
  struct mtk_cam_uapi_flk_param flk_param;
  struct mtk_cam_uapi_tsf_param tsf_param;

  struct mtk_cam_uapi_w_prot {
  /**
   * Not open source - Parameters
   */
  /* The following top control are generated by script */
  __u8 dm_tuning_enable;
  __u8 drzh2n_r8_tuning_enable;
  __u8 drzs4n_r1_tuning_enable;
  __u8 ggm_r2_tuning_enable;
  __u8 bpc_r1_enable;
  __u8 bpc_r2_enable;
  __u8 bpc_r3_enable;
  __u8 ccm_r2_enable;
  __u8 ccm_r3_enable;
  __u8 fus_enable;
  __u8 g2c_r3_enable;
  __u8 hlr_enable;
  __u8 lsc_enable;
  __u8 ltms_enable;
  __u8 ltm_enable;
  __u8 obc_r1_enable;
  __u8 obc_r2_enable;
  __u8 obc_r3_enable;
  __u8 rnr_r1_enable;
  __u8 rnr_r2_enable;
  __u8 rnr_r3_enable;
  __u8 tcys_enable;


  struct mtk_cam_uapi_bpc_param_prot bpc_param;
  struct mtk_cam_uapi_ccm_param_prot ccm_r2_param;
  struct mtk_cam_uapi_ccm_param_prot ccm_r3_param;
  struct mtk_cam_uapi_drzh2n_param_prot drzh2n_r8_param;
  struct mtk_cam_uapi_drzs4n_param_prot drzs4n_r1_param;
  struct mtk_cam_uapi_lsc_param_prot lsc_param;
  struct mtk_cam_uapi_ltms_param_prot ltms_param;
  struct mtk_cam_uapi_rnr_param_prot rnr_r1_param;
  struct mtk_cam_uapi_rnr_param_prot rnr_r2_param;
  struct mtk_cam_uapi_rnr_param_prot rnr_r3_param;
  struct mtk_cam_uapi_awb_param_prot awb_param;
  struct mtk_cam_uapi_slk_param_prot slk_param;
  struct mtk_cam_uapi_fus_param_prot fus_param;

  /**
   * Not open source - direct-written registers
   */
  /* The following module stuctures are generated by script */
  struct mtk_cam_uapi_regmap_raw_bpc bpc_r1;
  struct mtk_cam_uapi_regmap_raw_bpc bpc_r2;
  struct mtk_cam_uapi_regmap_raw_bpc bpc_r3;
  struct mtk_cam_uapi_regmap_raw_ccm ccm_r2;
  struct mtk_cam_uapi_regmap_raw_ccm ccm_r3;
  struct mtk_cam_uapi_regmap_raw_dm dm_r1;
  struct mtk_cam_uapi_regmap_raw_fus fus_r1;
  struct mtk_cam_uapi_regmap_raw_g2c g2c_r3;
  struct mtk_cam_uapi_regmap_raw_ggm ggm_r2;
  struct mtk_cam_uapi_regmap_raw_hlr hlr_r1;
  struct mtk_cam_uapi_regmap_raw_lsc lsc_r1;
  struct mtk_cam_uapi_regmap_raw_ltms ltms_r1;
  struct mtk_cam_uapi_regmap_raw_ltm ltm_r1;
  struct mtk_cam_uapi_regmap_raw_obc obc_r1;
  struct mtk_cam_uapi_regmap_raw_obc obc_r2;
  struct mtk_cam_uapi_regmap_raw_obc obc_r3;
  struct mtk_cam_uapi_regmap_raw_rnr rnr_r1;
  struct mtk_cam_uapi_regmap_raw_rnr rnr_r2;
  struct mtk_cam_uapi_regmap_raw_rnr rnr_r3;
  struct mtk_cam_uapi_regmap_raw_tcys tcys_r1;
  struct mtk_cam_uapi_regmap_raw_tsfs tsfs_r1;

  /* script generation done */
  } prot;
};

struct mtk_cam_uapi_meta_raw_stats_rgbw_cfg {
  struct mtk_cam_uapi_meta_raw_stats_cfg meta;
  struct mtk_cam_uapi_meta_raw_stats_w_cfg meta_w;
};

/**
 * struct mtk_cam_uapi_meta_raw_stats_0 - capture buffer returns from camsys
 *    after the frame is done. The buffer are not be pushed the other
 *    driver such as dip.
 *
 * @ae_awb_stats_enabled: indicate that ae_awb_stats is ready or not in
 *       this buffer
 * @ltm_stats_enabled:    indicate that ltm_stats is ready or not in
 *       this buffer
 * @flk_stats_enabled:    indicate that flk_stats is ready or not in
 *       this buffer
 * @tsf_stats_enabled:    indicate that tsf_stats is ready or not in
 *       this buffer
 * @pde_stats_enabled:    indicate that pde_stats is ready or not in
 *       this buffer
 * @pipeline_config:      the pipeline configuration during processing
 * @pde_stats: the pde module stats
 */
struct mtk_cam_uapi_meta_raw_stats_0 {
  __u8 ae_awb_stats_enabled;
  __u8 ltm_stats_enabled;
  __u8 flk_stats_enabled;
  __u8 tsf_stats_enabled;
  __u8 tcys_stats_enabled;
  __u8 pde_stats_enabled;

  struct mtk_cam_uapi_pipeline_config pipeline_config;

  struct mtk_cam_uapi_ae_awb_stats ae_awb_stats;
  struct mtk_cam_uapi_ltm_stats ltm_stats;
  struct mtk_cam_uapi_flk_stats flk_stats;
  struct mtk_cam_uapi_tsf_stats tsf_stats;
  struct mtk_cam_uapi_tcys_stats tcys_stats;
  struct mtk_cam_uapi_pd_stats pde_stats;
  struct mtk_cam_uapi_ae_awb_stats ae_awb_stats_w;
  struct mtk_cam_uapi_ltm_stats ltm_stats_w;
  struct mtk_cam_uapi_flk_stats flk_stats_w;
  struct mtk_cam_uapi_tsf_stats tsf_stats_w;
  struct mtk_cam_uapi_tcys_stats tcys_stats_w;
  struct mtk_cam_uapi_pd_stats pde_stats_w;
  struct mtk_cam_uapi_timestamp timestamp;
};

/**
 * struct mtk_cam_uapi_meta_raw_stats_1 - statistics before frame done
 *
 * @af_stats_enabled: indicate that lce_stats is ready or not in this buffer
 * @af_stats: AF statistics
 *
 * Any statistic output put in this structure should be careful.
 * The meta buffer needs copying overhead to return the buffer before the
 * all the ISP hardware's processing is finished.
 */
struct mtk_cam_uapi_meta_raw_stats_1 {
  __u8 af_stats_enabled;
  __u8 af_qbn_r6_enabled;
  struct mtk_cam_uapi_af_stats af_stats;
  struct mtk_cam_uapi_af_stats af_stats_w;
};

/**
 * struct mtk_cam_uapi_meta_camsv_stats_0 - capture buffer returns from
 *   camsys's camsv module after the frame is done. The buffer are
 *   not be pushed the other driver such as dip.
 *
 * @pd_stats_enabled:   indicate that pd_stats is ready or not in
 *       this buffer
 */
struct mtk_cam_uapi_meta_camsv_stats_0 {
  __u8   pd_stats_enabled;

  struct mtk_cam_uapi_pd_stats pd_stats;
};

#define MTK_CAM_META_VERSION_MAJOR 1
#define MTK_CAM_META_VERSION_MINOR 5
#define MTK_CAM_META_PLATFORM_NAME "isp7s"
#define MTK_CAM_META_CHIP_NAME "mt6985"

#endif /* AAA_AAAHAL_INCLUDE_PRIVATE_MT6985_CAMSYS_MTK_CAM_METABUF_H_ */
