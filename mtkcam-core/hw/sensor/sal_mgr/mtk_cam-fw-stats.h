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

#ifndef HW_SENSOR_SAL_MGR_MTK_CAM_FW_STATS_H_
#define HW_SENSOR_SAL_MGR_MTK_CAM_FW_STATS_H_

#include "v4l2_test/mtk_cam-fw-stats-regmap.h"

/**
 * Common stuff for all statistics
 */

/**
 * struct mtk_cam_uapi_meta_rect - rect info
 *
 * @left: The X coordinate of the left side of the rectangle
 * @top:  The Y coordinate of the left side of the rectangle
 * @width:  The width of the rectangle
 * @height: The height of the rectangle
 *
 * rect containing the width and height fields.
 *
 */
struct mtk_cam_uapi_meta_rect {
  __s32 left;
  __s32 top;
  __u32 width;
  __u32 height;
};

/**
 * struct mtk_cam_uapi_meta_size - size info
 *
 * @width:  The width of the size
 * @height: The height of the size
 *
 * size containing the width and height fields.
 *
 */
struct mtk_cam_uapi_meta_size {
  __u32 width;
  __u32 height;
};

/**
 *  A U T O  E X P O S U R E
 */

/*
 *  struct mtk_cam_uapi_ae_hist_cfg - histogram info for AE
 *
 *  @hist_en:    enable bit for current histogram, each histogram can
 *      be 0/1 (disabled/enabled) separately
 *  @hist_opt:   color mode config for current histogram (0/1/2/3/4:
 *      R/G/B/RGB mix/Y)
 *  @hist_bin:   bin mode config for current histogram (1/4: 256/1024 bin)
 *  @hist_y_hi:  ROI Y range high bound for current histogram
 *  @hist_y_low: ROI Y range low bound for current histogram
 *  @hist_x_hi:  ROI X range high bound for current histogram
 *  @hist_x_low: ROI X range low bound for current histogram
 */
struct mtk_cam_uapi_ae_hist_cfg {
  __s32 hist_en;
  __u8 hist_opt;
  __u8 hist_bin;
  __u16 hist_y_hi;
  __u16 hist_y_low;
  __u16 hist_x_hi;
  __u16 hist_x_low;
};

/*
 *  struct mtk_cam_uapi_ae_param - parameters for AE configurtion
 *
 *  @pixel_hist_win_cfg_le: window config for le histogram 0~5
 *           separately, uAEHistBin shold be the same
 *           for these 6 histograms
 *  @pixel_hist_win_cfg_se: window config for se histogram 0~5
 *           separately, uAEHistBin shold be the same
 *           for these 6 histograms
 *  @roi_hist_cfg_le : config for roi le histogram 0~3
 *           color mode/enable
 *  @roi_hist_cfg_se : config for roi se histogram 0~3
 *           color mode/enable
 *  @hdr_ratio: in HDR scenario, AE calculated hdr ratio
 *           (LE exp*iso/SE exp*iso*100) for current frame,
 *           default non-HDR scenario ratio=100
 */
struct mtk_cam_uapi_ae_param {
  struct mtk_cam_uapi_ae_hist_cfg pixel_hist_win_cfg_le[6];
  struct mtk_cam_uapi_ae_hist_cfg pixel_hist_win_cfg_se[6];
  struct mtk_cam_uapi_ae_hist_cfg roi_hist_cfg_le[4];
  struct mtk_cam_uapi_ae_hist_cfg roi_hist_cfg_se[4];
  __u8 aai_r1_enable;
  __u8 aai_roi_map[128][128];
  __u16 hdr_ratio; /* base 1 x= 100 */
};

/**
 *  A U T O  W H I T E  B A L A N C E
 */

/* Maximum blocks that Mediatek AWB supports */
#define MTK_CAM_UAPI_AWB_MAX_LIGHT_AREA_NUM 10

/*
 *  struct mtk_cam_uapi_awb_param - parameters for AWB configurtion
 *
 *  @stat_en:                  AWB stat enable
 *  @windownum_x:              Number of horizontal AWB windows
 *  @windownum_y:              Number of vertical AWB windows
 *  @lowthreshold_r:           Low threshold of R
 *  @lowthreshold_g:           Low threshold of G
 *  @lowthreshold_b:           Low threshold of B
 *  @highthreshold_r:          High threshold of R
 *  @highthreshold_g:          High threshold of G
 *  @highthreshold_b:          High threshold of B
 *  @lightsrc_lowthreshold_r:  Low threshold of R for light source estimation
 *  @lightsrc_lowthreshold_g:  Low threshold of G for light source estimation
 *  @lightsrc_lowthreshold_b:  Low threshold of B for light source estimation
 *  @lightsrc_highthreshold_r: High threshold of R for light source estimation
 *  @lightsrc_highthreshold_g: High threshold of G for light source estimation
 *  @lightsrc_highthreshold_b: High threshold of B for light source estimation
 *  @pregainlimit_r:           Maximum limit clipping for R color
 *  @pregainlimit_g:           Maximum limit clipping for G color
 *  @pregainlimit_b:           Maximum limit clipping for B color
 *  @pregain_r:                unit module compensation gain for R color
 *  @pregain_g:                unit module compensation gain for G color
 *  @pregain_b:                unit module compensation gain for B color
 *  @valid_datawidth:          valid bits of statistic data
 *  @hdr_support_en:           support HDR mode
 *  @stat_mode:                Output format select <1>sum mode <0>average mode
 *  @error_ratio:              Programmable error pixel count by AWB window size
 *              (base : 256)
 *  @awbxv_win_r:              light area of right bound, the size is defined in
 *              MTK_CAM_UAPI_AWB_MAX_LIGHT_AREA_NUM
 *  @awbxv_win_l:              light area of left bound the size is defined in
 *              MTK_CAM_UAPI_AWB_MAX_LIGHT_AREA_NUM
 *  @awbxv_win_d:              light area of lower bound the size is defined in
 *              MTK_CAM_UAPI_AWB_MAX_LIGHT_AREA_NUM
 *  @awbxv_win_u:              light area of upper bound the size is defined in
 *              MTK_CAM_UAPI_AWB_MAX_LIGHT_AREA_NUM
 *  @pregain2_r:               white balance gain of R color
 *  @pregain2_g:               white balance gain of G color
 *  @pregain2_b:               white balance gain of B color
 */
struct mtk_cam_uapi_awb_param {
  __u32 stat_en;
  __u32 windownum_x;
  __u32 windownum_y;
  __u32 lowthreshold_r;
  __u32 lowthreshold_g;
  __u32 lowthreshold_b;
  __u32 highthreshold_r;
  __u32 highthreshold_g;
  __u32 highthreshold_b;
  __u32 lightsrc_lowthreshold_r;
  __u32 lightsrc_lowthreshold_g;
  __u32 lightsrc_lowthreshold_b;
  __u32 lightsrc_highthreshold_r;
  __u32 lightsrc_highthreshold_g;
  __u32 lightsrc_highthreshold_b;
  __u32 pregainlimit_r;
  __u32 pregainlimit_g;
  __u32 pregainlimit_b;
  __u32 pregain_r;
  __u32 pregain_g;
  __u32 pregain_b;
  __u32 valid_datawidth;
  __u32 hdr_support_en;
  __u32 stat_mode;
  __u32 format_shift;
  __u32 error_ratio;
  __u32 postgain_r;
  __u32 postgain_g;
  __u32 postgain_b;
  __u32 postgain2_hi_r;
  __u32 postgain2_hi_g;
  __u32 postgain2_hi_b;
  __u32 postgain2_med_r;
  __u32 postgain2_med_g;
  __u32 postgain2_med_b;
  __u32 postgain2_low_r;
  __u32 postgain2_low_g;
  __u32 postgain2_low_b;
  __s32 awbxv_win_r[MTK_CAM_UAPI_AWB_MAX_LIGHT_AREA_NUM];
  __s32 awbxv_win_l[MTK_CAM_UAPI_AWB_MAX_LIGHT_AREA_NUM];
  __s32 awbxv_win_d[MTK_CAM_UAPI_AWB_MAX_LIGHT_AREA_NUM];
  __s32 awbxv_win_u[MTK_CAM_UAPI_AWB_MAX_LIGHT_AREA_NUM];
  __u32 csc_ccm[9];
  __u32 acc;
  __u32 med_region[4];
  __u32 low_region[4];
  __u32 pregain2_r;
  __u32 pregain2_g;
  __u32 pregain2_b;
};

/*
 * struct mtk_cam_uapi_dgn_param
 *
 *  @gain: digital gain to increase image brightness, 1 x= 1024
 */
struct mtk_cam_uapi_dgn_param {
  __u16 gain;
};

/*
 * struct mtk_cam_uapi_wb_param
 *
 *  @gain_r: white balance gain of R channel
 *  @gain_g: white balance gain of G channel
 *  @gain_b: white balance gain of B channel
 */
struct mtk_cam_uapi_wb_param {
  __u32 gain_r;
  __u32 gain_g;
  __u32 gain_b;
  __u32 clip;
};

/**
 *  A U T O  F O C U S
 */

/**
 * struct mtk_cam_uapi_af_param - af statistic parameters
 *  @roi: AF roi rectangle (in pixel) for AF statistic covered, including
 *    x, y, width, height
 *  @th_sat_g:  green channel pixel value saturation threshold (0~255)
 *  @th_h[3]: horizontal AF filters response threshold (0~50) for H0, H1,
 *    and H2
 *  @th_v:  vertical AF filter response threshold (0~50)
 *  @blk_pixel_xnum: horizontal number of pixel per block
 *  @blk_pixel_ynum: vertical number of pixel per block
 *  @fir_type: to select FIR filter by AF target type (0,1,2,3)
 *  @iir_type: to select IIR filter by AF target type (0,1,2,3)
 *  @data_gain[7]: gamma curve gain for AF source data
 */
struct mtk_cam_uapi_af_param {
  struct mtk_cam_uapi_meta_rect roi;
  __u32 th_sat_g;
  __u32 th_h[3];
  __u32 th_v;
  __u32 blk_pixel_xnum;
  __u32 blk_pixel_ynum;
  __u32 fir_type;
  __u32 iir_type;
  __u32 data_gain[7];
};

/*
 *  struct mtk_cam_uapi_flk_param
 *
 *  @input_bit_sel: maximum pixel value of flicker statistic input
 *  @offset_y: initial position for flicker statistic calculation in y direction
 *  @crop_y: number of rows which will be cropped from bottom
 *  @sgg_val[8]: Simple Gain and Gamma for noise reduction, sgg_val[0] is
 *               gain and sgg_val[1] - sgg_val[7] are gamma table
 *  @noise_thr: the noise threshold of pixel value, pixel value lower than
 *              this value is considered as noise
 *  @saturate_thr: the saturation threshold of pixel value, pixel value
 *                 higher than this value is considered as saturated
 */
struct mtk_cam_uapi_flk_param {
  __u32 input_bit_sel;
  __u32 offset_y;
  __u32 crop_y;
  __u32 sgg_val[8];
  __u32 noise_thr;
  __u32 saturate_thr;
};

/*
 * struct mtk_cam_uapi_tsf_param
 *
 *  @horizontal_num: block number of horizontal direction
 *  @vertical_num:   block number of vertical direction
 */
struct mtk_cam_uapi_tsf_param {
  __u32 horizontal_num;
  __u32 vertical_num;
};

/**
 * Common stuff for all statistics
 */

/**
 * struct mtk_cam_uapi_meta_hw_buf - hardware buffer info
 *
 * @offset: offset from the start of the device memory associated to the
 *    v4l2 meta buffer
 * @size: size of the buffer
 *
 * Some part of the meta buffers are read or written by statistic related
 * hardware DMAs. The hardware buffers may have different size among
 * difference pipeline.
 */
struct mtk_cam_uapi_meta_hw_buf {
  __u32 offset;
  __u32 size;
};

#define MTK_CAM_UAPI_MAX_CORE_NUM 2

/**
 * struct mtk_cam_uapi_pipeline_config - pipeline configuration
 *
 * @num_of_core: The number of isp cores
 */
struct mtk_cam_uapi_pipeline_config {
  __u32 num_of_core;
  struct mtk_cam_uapi_meta_size core_data_size;
};

/**
 *  A U T O  E X P O S U R E
 */

/* TODO: Need to check the size of MTK_CAM_AE_HIST_MAX_BIN*/
#define MTK_CAM_UAPI_AE_STATS_HIST_MAX_BIN 1024

/**
 *  A E  A N D   A W B
 */

#define MTK_CAM_UAPI_AAO_BLK_SIZE 32
#define MTK_CAM_UAPI_AAO_MAX_BLK_X 128
#define MTK_CAM_UAPI_AAO_MAX_BLK_Y 128
#define MTK_CAM_UAPI_AAO_MAX_BUF_SIZE                       \
  (MTK_CAM_UAPI_AAO_BLK_SIZE * MTK_CAM_UAPI_AAO_MAX_BLK_X * \
      MTK_CAM_UAPI_AAO_MAX_BLK_Y)

#define MTK_CAM_UAPI_AHO_BLK_SIZE 3
#define MTK_CAM_UAPI_AAHO_HIST_SIZE \
  (6 * 1024 * MTK_CAM_UAPI_AHO_BLK_SIZE + 6 * 256 * MTK_CAM_UAPI_AHO_BLK_SIZE)
#define MTK_CAM_UAPI_AAHO_MAX_BUF_SIZE \
  (MTK_CAM_UAPI_MAX_CORE_NUM * MTK_CAM_UAPI_AAHO_HIST_SIZE)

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
  struct mtk_cam_uapi_meta_hw_buf aao_buf;
  struct mtk_cam_uapi_meta_hw_buf aaho_buf;
};

/**
 *  A U T O  F O C U S
 */

#define MTK_CAM_UAPI_AFO_BLK_SIZ 32
#define MTK_CAM_UAPI_AFO_MAX_BLK_NUM (128 * 128)
#define MTK_CAM_UAPI_AFO_MAX_BUF_SIZE \
  (MTK_CAM_UAPI_AFO_BLK_SIZ * MTK_CAM_UAPI_AFO_MAX_BLK_NUM)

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
#define MTK_CAM_UAPI_FLK_BLK_SIZE 8

/* Maximum block size (each line) of Mediatek flicker statistic */
#define MTK_CAM_UAPI_FLK_MAX_STAT_BLK_NUM 6

/* Maximum height (in pixel) that driver can support */
#define MTK_CAM_UAPI_FLK_MAX_FRAME_HEIGHT 6000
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
 *  T O N E
 */
#define MTK_CAM_UAPI_LTMSO_SIZE ((70 * 12 * 9 + 514) * 4)
#define MTK_CAM_UAPI_TNCSO_SIZE (680 * 510 * 2)
#define MTK_CAM_UAPI_TNCSHO_SIZE (1544)
#define MTK_CAM_UAPI_TNCSBO_SIZE (3888)
#define MTK_CAM_UAPI_TNCSYO_SIZE (68)

/**
 * struct mtk_cam_uapi_ltm_stats - Tone1 statistic data for
 *            Mediatek proprietary algorithm
 *
 * @ltmso_buf:  The buffer for ltm statistic hardware output. The buffer size
 *    is defined in MTK_CAM_UAPI_LTMSO_SIZE.
 * @blk_num_x: block number of horizontal direction
 * @blk_num_y:  block number of vertical direction
 *
 * For Mediatek proprietary algorithm
 */
struct mtk_cam_uapi_ltm_stats {
  struct mtk_cam_uapi_meta_hw_buf ltmso_buf;
  __u8 blk_num_x;
  __u8 blk_num_y;
};

/**
 * struct mtk_cam_uapi_tnc_stats - Tone2 statistic data for
 *                 Mediatek proprietary algorithm
 *
 * @tncso_buf: The buffer for tnc statistic hardware output. The buffer size
 *           is defined in MTK_CAM_UAPI_TNCSO_SIZE (680*510*2)
 */
struct mtk_cam_uapi_tnc_stats {
  struct mtk_cam_uapi_meta_hw_buf tncso_buf;
};

/**
 * struct mtk_cam_uapi_tnch_stats - Tone3 statistic data for Mediatek
 *                                  proprietary algorithm
 *
 * @tncsho_buf: The buffer for tnch statistic hardware output. The buffer size
 *           is defined in MTK_CAM_UAPI_TNCSHO_SIZE (1544)
 */
struct mtk_cam_uapi_tnch_stats {
  struct mtk_cam_uapi_meta_hw_buf tncsho_buf;
};

/**
 * struct mtk_cam_uapi_tncb_stats - Tone4 statistic data for Mediatek
 *                                  proprietary algorithm
 *
 * @tncsbo_buf: The buffer for tncb statistic hardware output. The buffer size
 *           is defined in MTK_CAM_UAPI_TNCSBO_SIZE (3888)
 */
struct mtk_cam_uapi_tncb_stats {
  struct mtk_cam_uapi_meta_hw_buf tncsbo_buf;
};

/**
 * struct mtk_cam_uapi_tncy_stats - Tone3 statistic data for Mediatek
 *                                  proprietary algorithm
 *
 * @tncsyo_buf: The buffer for tncy statistic hardware output. The buffer size
 *           is defined in MTK_CAM_UAPI_TNCSYO_SIZE (68)
 */
struct mtk_cam_uapi_tncy_stats {
  struct mtk_cam_uapi_meta_hw_buf tncsyo_buf;
};

/**
 * struct mtk_cam_uapi_act_stats - act statistic data for Mediatek
 *                                  proprietary algorithm
 *
 * @actso_buf: The buffer for tncy statistic hardware output. The buffer size
 *           is defined in MTK_CAM_UAPI_ACTSO_SIZE (768)
 */
#define MTK_CAM_UAPI_ACTSO_SIZE (768)
struct mtk_cam_uapi_act_stats {
  struct mtk_cam_uapi_meta_hw_buf actso_buf;
};

/**
 *  C O N F I D E N T I A L  P A R T
 */

/*
 * struct mtk_cam_uapi_awb_param_prot - AWB parameters
 *
 * @rot_cos: rotation matrix (cos part)
 * @rot_sin: rotation matrix (sin part)
 *
 */
struct mtk_cam_uapi_awb_param_prot {
  __s32 rot_cos;
  __s32 rot_sin;
};

/**
 *  T U N I N G S
 */

/*
 * struct mtk_cam_uapi_bpc_param_prot - BPC parameters
 *
 */
#define MTK_CAM_BPCI_TABLE_SIZE (32)
struct mtk_cam_uapi_bpc_param_prot {
  __u32 x_size;
  __u32 y_size;
  __u32 stride;

  __u8 table[MTK_CAM_BPCI_TABLE_SIZE];
};

/*
 * struct mtk_cam_uapi_drzs8t_param_prot
 *
 *  @tbl_shift: adjust the computed table
 *  @tbl_min: use to limit the min table
 */
struct mtk_cam_uapi_drzs8t_param_prot {
  __u32 tbl_shift;
  __u32 tbl_min;
};

/*
 * struct mtk_cam_uapi_cac_param_prot - CAC parameters
 *
 */
/* FIXME: the table size of CACI should not be a constant */
#define MTK_CAM_CACI_TABLE_SIZE (50000)
struct mtk_cam_uapi_cac_param_prot {
  __u32 x_size;
  __u32 y_size;
  __u32 stride;
  __u8 table[MTK_CAM_CACI_TABLE_SIZE];
};

/*
 * struct mtk_cam_uapi_lsc_param_prot - LSC parameters
 *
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

/* *
 * struct mtk_cam_uapi_slk_param_prot - slk tuning setting from userspace
 *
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
 * struct mtk_cam_uapi_wb_param_prot - WB parameters
 *
 */
struct mtk_cam_uapi_wb_param_prot {
  __u32 debug_info[39];
};

/* The following sw setting are generated by script */
/*
 * struct mtk_cam_uapi_drzh2n_param_prot - DRZH2N parameters *
 */
struct mtk_cam_uapi_drzh2n_param_prot {
  __u32 drzh2n_vert_tbl_sel; /* 16..19, 0x00000000 */
  __u32 drzh2n_hori_tbl_sel; /*  8..11, 0x00000000 */
};

/*
 * struct mtk_cam_uapi_drzs4n_param_prot - DRZS4N parameters *
 */
struct mtk_cam_uapi_drzs4n_param_prot {
  __u32 drzs4n_vert_tbl_sel; /* 24..27, 0x00000000 */
  __u32 drzs4n_hori_tbl_sel; /* 16..19, 0x00000000 */
};

/*
 * struct mtk_cam_uapi_frz_param_prot - FRZ parameters *
 */
struct mtk_cam_uapi_frz_param_prot {
  __u32 frz_bld_sl;         /* 16..20, 0x00000004 */
  __u32 frz_ind_tbl_sel_en; /*  3.. 3, 0x00000004 */
  __u32 frz_cr_mode;        /*  2.. 2, 0x00000004 */
  /**
   * TBC: Replaced REG_FRZ_SW_CTL, I will remove it if it is not
   * used
   */
  __u8 frz_sw_tbl_min;
  __u8 frz_sw_tbl_min_rb;
  __u8 frz_sw_tbl_shift;
  __u8 frz_sw_tbl_shift_rb;
};

/*
 * struct mtk_cam_uapi_ltms_param_prot - LTMS parameters
 *
 *  @ratio_x_start: adjusted start point of width related to original width
 *  @ratio_y_start: adjusted start point of height related to original height
 *  @ratio_x_end: adjusted end point of width related to original width
 *  @ratio_y_end: adjusted end point of height related to original height
 */
struct mtk_cam_uapi_ltms_param_prot {
  __u32 ratio_x_start;
  __u32 ratio_y_start;
  __u32 ratio_x_end;
  __u32 ratio_y_end;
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
 *  @ae_param:  AE Statistic window config
 *  @awb_param: AWB statistic configuration control
 *  @dgn_param: DGN settings
 *  @flk_param: Flicker statistic configuration
 *  @tsf_param: tsf statistic configuration
 *  @wb_param:  WB settings
 */
struct mtk_cam_uapi_meta_raw_stats_cfg {
  __s8 ae_awb_enable;
  __s8 af_enable;
  __s8 dgn_enable;
  __s8 flk_enable;
  __s8 tsf_enable;
  __s8 wb_enable;

  struct mtk_cam_uapi_ae_param ae_param;
  struct mtk_cam_uapi_awb_param awb_param;
  struct mtk_cam_uapi_af_param af_param;
  struct mtk_cam_uapi_dgn_param dgn_param;
  struct mtk_cam_uapi_flk_param flk_param;
  struct mtk_cam_uapi_tsf_param tsf_param;
  struct mtk_cam_uapi_wb_param wb_param;

  struct mtk_cam_uapi_prot {
    /**
     * Not open source - Parameters
     */
    /* The following top control are generated by script */
    __u8 acts_r1_enable;
    __u8 bpc_r1_enable;
    __u8 bpc_r2_enable;
    __u8 bpc_r3_enable;
    __u8 cac_enable;
    __u8 ccm_r1_enable;
    __u8 ccm_r2_enable;
    __u8 ccm_r3_enable;
    __u8 dm_tuning_enable;
    __u8 drzh2n_r1_tuning_enable;
    __u8 drzh2n_r2_tuning_enable;
    __u8 drzh2n_r3_tuning_enable;
    __u8 drzh2n_r4_tuning_enable;
    __u8 drzh2n_r5_tuning_enable;
    __u8 drzh2n_r6_tuning_enable;
    __u8 drzh2n_r7_tuning_enable;
    __u8 drzh2n_r8_tuning_enable;
    __u8 drzs4n_r1_tuning_enable;
    __u8 drzs4n_r2_tuning_enable;
    __u8 drzs4n_r3_tuning_enable;
    __u8 drzs8t_r1_tuning_enable;
    __u8 drzs8t_r2_tuning_enable;
    __u8 fus_enable;
    __u8 g2c_r1_enable;
    __u8 g2c_r2_enable;
    __u8 g2c_r3_enable;
    __u8 ggm_r1_tuning_enable;
    __u8 ggm_r2_tuning_enable;
    __u8 ggm_r3_tuning_enable;
    __u8 hlr_enable;
    __u8 lsc_enable;
    __u8 ltms_enable;
    __u8 ltm_enable;
    __u8 obc_r1_enable;
    __u8 obc_r2_enable;
    __u8 obc_r3_enable;
    __u8 tcy_r1_enable;
    __u8 tcy_r2_enable;
    __u8 tncs_r1_enable;

    /* script generation done */
    struct mtk_cam_uapi_awb_param_prot awb_param;
    struct mtk_cam_uapi_bpc_param_prot bpc_param;
    struct mtk_cam_uapi_cac_param_prot cac_param;          /* 0x16032100 */
    struct mtk_cam_uapi_drzh2n_param_prot drzh2n_r1_param; /* 0x160525c0 */
    struct mtk_cam_uapi_drzh2n_param_prot drzh2n_r2_param; /* 0x16052640 */
    struct mtk_cam_uapi_drzh2n_param_prot drzh2n_r3_param; /* 0x160526c0 */
    struct mtk_cam_uapi_drzh2n_param_prot drzh2n_r4_param; /* 0x16052740 */
    struct mtk_cam_uapi_drzh2n_param_prot drzh2n_r5_param; /* 0x160527c0 */
    struct mtk_cam_uapi_drzh2n_param_prot drzh2n_r6_param; /* 0x16052840 */
    struct mtk_cam_uapi_drzh2n_param_prot drzh2n_r7_param; /* 0x160528c0 */
    struct mtk_cam_uapi_drzh2n_param_prot drzh2n_r8_param; /* 0x16050ac0 */
    struct mtk_cam_uapi_drzs4n_param_prot drzs4n_r1_param; /* 0x16050a40 */
    struct mtk_cam_uapi_drzs4n_param_prot drzs4n_r2_param; /* 0x16050a80 */
    struct mtk_cam_uapi_drzs4n_param_prot drzs4n_r3_param; /* 0x160534c0 */
    struct mtk_cam_uapi_drzs8t_param_prot drzs8t_r1_param; /* 0x16052540 */
    struct mtk_cam_uapi_drzs8t_param_prot drzs8t_r2_param; /* 0x16052580 */
    struct mtk_cam_uapi_lsc_param_prot lsc_param;          /* 0x16032180 */
    struct mtk_cam_uapi_slk_param_prot slk_param;
    struct mtk_cam_uapi_wb_param_prot wb_param;
    struct mtk_cam_uapi_ltms_param_prot ltms_param;
    /**
     * Not open source - direct-written registers
     */
    /* The following module stuctures are generated by script */
    struct mtk_cam_uapi_regmap_raw_bpc bpc_r1;   /* 0x16031040 */
    struct mtk_cam_uapi_regmap_raw_bpc bpc_r2;   /* 0x16031300 */
    struct mtk_cam_uapi_regmap_raw_bpc bpc_r3;   /* 0x160315c0 */
    struct mtk_cam_uapi_regmap_raw_cac cac_r1;   /* 0x16032100 */
    struct mtk_cam_uapi_regmap_raw_ccm ccm_r1;   /* 0x16052000 */
    struct mtk_cam_uapi_regmap_raw_ccm ccm_r2;   /* 0x16050500 */
    struct mtk_cam_uapi_regmap_raw_ccm ccm_r3;   /* 0x16051000 */
    struct mtk_cam_uapi_regmap_raw_dm dm_r1;     /* 0x16050400 */
    struct mtk_cam_uapi_regmap_raw_fus fus_r1;   /* 0x16032000 */
    struct mtk_cam_uapi_regmap_raw_g2c g2c_r1;   /* 0x160524c0 */
    struct mtk_cam_uapi_regmap_raw_g2c g2c_r2;   /* 0x160515c0 */
    struct mtk_cam_uapi_regmap_raw_g2c g2c_r3;   /* 0x160509c0 */
    struct mtk_cam_uapi_regmap_raw_ggm ggm_r1;   /* 0x16052080 */
    struct mtk_cam_uapi_regmap_raw_ggm ggm_r2;   /* 0x16050580 */
    struct mtk_cam_uapi_regmap_raw_ggm ggm_r3;   /* 0x16051180 */
    struct mtk_cam_uapi_regmap_raw_hlr hlr_r1;   /* 0x16032280 */
    struct mtk_cam_uapi_regmap_raw_lsc lsc_r1;   /* 0x16032180 */
    struct mtk_cam_uapi_regmap_raw_ltms ltms_r1; /* 0x16032500 */
    struct mtk_cam_uapi_regmap_raw_ltm ltm_r1;   /* 0x16032300 */
    struct mtk_cam_uapi_regmap_raw_obc obc_r1;   /* 0x16031140 */
    struct mtk_cam_uapi_regmap_raw_obc obc_r2;   /* 0x16031400 */
    struct mtk_cam_uapi_regmap_raw_obc obc_r3;   /* 0x160316c0 */
    struct mtk_cam_uapi_regmap_raw_tsfs tsfs_r1; /* 0x16032ac4 */
    struct mtk_cam_uapi_regmap_raw_tcy tcy_r1;   /* 0x16053600 */
    struct mtk_cam_uapi_regmap_raw_tcy tcy_r2;   /* 0x160536c0 */
                                                 /* script generation done */
  } prot;
};

/**
 * struct mtk_cam_uapi_meta_raw_stats_0 - capture buffer returns from camsys
 *    after the frame is done. The buffer are not be pushed the other
 *    driver such as dip.
 *
 * @ae_awb_stats_enabled: indicate that ae_awb_stats is ready or not in
 *       this buffer
 * @ltm_stats_enabled:   indicate that ltm_stats is ready or not in
 *       this buffer
 * @flk_stats_enabled:   indicate that flk_stats is ready or not in
 *       this buffer
 * @tsf_stats_enabled:   indicate that tsf_stats is ready or not in
 *       this buffer
 * @pipeline_config:     the pipeline configuration during processing
 *
 */
struct mtk_cam_uapi_meta_raw_stats_0 {
  __u8 ae_awb_stats_enabled;
  __u8 ltm_stats_enabled;
  __u8 flk_stats_enabled;
  __u8 tsf_stats_enabled;
  __u8 tncy_stats_enabled;

  struct mtk_cam_uapi_pipeline_config pipeline_config;

  struct mtk_cam_uapi_ae_awb_stats ae_awb_stats;
  struct mtk_cam_uapi_ltm_stats ltm_stats;
  struct mtk_cam_uapi_flk_stats flk_stats;
  struct mtk_cam_uapi_tsf_stats tsf_stats;
  struct mtk_cam_uapi_tncy_stats tncy_stats;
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
  struct mtk_cam_uapi_af_stats af_stats;
};

/**
 * struct mtk_cam_uapi_meta_raw_stats_2 - shared statistics buffer
 *
 * @act_stats_enabled:  indicate that act_stats is ready or not in this
 * buffer
 * @act_stats:  act statistics
 *
 * The statistic output in this structure may be pushed to the other
 * driver such as dip.
 *
 */
struct mtk_cam_uapi_meta_raw_stats_2 {
  __u8 act_stats_enabled;

  struct mtk_cam_uapi_act_stats act_stats;
};

/**
 * struct mtk_cam_uapi_pd_stats - statistics of pd
 *
 * @stats_src:     source width and heitgh of the statistics.
 * @stride:	   stride value used by
 * @pdo_buf:	   The buffer for PD statistic hardware output.
 *
 * This is the PD statistic returned to user.
 */
struct mtk_cam_uapi_pd_stats {
  struct mtk_cam_uapi_meta_size stats_src;
  __u32 stride;
  struct mtk_cam_uapi_meta_hw_buf pdo_buf;
};

/**
 * struct mtk_cam_uapi_meta_camsv_stats_0 - capture buffer returns from
 *	 camsys's camsv module after the frame is done. The buffer are
 *	 not be pushed the other driver such as dip.
 *
 * @pd_stats_enabled:	 indicate that pd_stats is ready or not in
 *			 this buffer
 */
struct mtk_cam_uapi_meta_camsv_stats_0 {
  __u8 pd_stats_enabled;

  struct mtk_cam_uapi_pd_stats pd_stats;
};


#define MTK_CAM_META_VERSION_MAJOR 2
#define MTK_CAM_META_VERSION_MINOR 8
#define MTK_CAM_META_PLATFORM_NAME "isp70"
#define MTK_CAM_META_CHIP_NAME "mt8195"

#endif  // HW_SENSOR_SAL_MGR_MTK_CAM_FW_STATS_H_

