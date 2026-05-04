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

#ifndef AAA_AAAHAL_INCLUDE_PRIVATE_MT6897_CAMSYS_MTK_CAM_3A_USER_H_
#define AAA_AAAHAL_INCLUDE_PRIVATE_MT6897_CAMSYS_MTK_CAM_3A_USER_H_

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

#define MTK_CAM_UAPI_ROI_MAP_BLK_NUM (128*128)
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
 *           default non-HDR scenario ratio=1000
 */
struct mtk_cam_uapi_ae_param {
  struct mtk_cam_uapi_ae_hist_cfg pixel_hist_win_cfg_le[4];
  struct mtk_cam_uapi_ae_hist_cfg pixel_hist_win_cfg_se[4];
  struct mtk_cam_uapi_ae_hist_cfg roi_hist_cfg_le[2];
  struct mtk_cam_uapi_ae_hist_cfg roi_hist_cfg_se[2];
  __u8  aai_r1_enable;
  __u8  aai_roi_map[MTK_CAM_UAPI_ROI_MAP_BLK_NUM];
  __u32 hdr_ratio; /* base 1 x= 1000 */
  __u32 act_win_x_start;
  __u32 act_win_x_end;
  __u32 act_win_y_start;
  __u32 act_win_y_end;
  __u8 se_precision_mode;
};

/**
 *  A U T O  W H I T E  B A L A N C E
 */

/* Maximum blocks that Mediatek AWB supports */
#define MTK_CAM_UAPI_AWB_MAX_LIGHT_AREA_NUM (10)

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
 *  @nonlinear_valid_datawidth:AWB max data width for nonlinear stat. (average)
 *  @linear_valid_datawidth:   AWB max data width for nonlinear stat. (sum)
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
  __u32 nonlinear_valid_datawidth;
  __u32 linear_valid_datawidth;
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
  __u32 gain;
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
  __u32 low_bit_lowpower_en;
  __u32 blf_r_lvl;
  __u32 blf_d_lvl;
};

enum mtk_cam_uapi_flk_hdr_path_control {
  MTKCAM_UAPI_FKLO_HDR_1ST_FRAME = 0,
  MTKCAM_UAPI_FKLO_HDR_2ND_FRAME,
  MTKCAM_UAPI_FKLO_HDR_3RD_FRAME,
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
 *  @hdr_flk_src: flk source tap point selection
 */
struct mtk_cam_uapi_flk_param {
  __u32 input_bit_sel;
  __u32 offset_y;
  __u32 crop_y;
  __u32 sgg_val[8];
  __u32 noise_thr;
  __u32 saturate_thr;
  __u32 hdr_flk_src;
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

/*
 * struct mtk_cam_uapi_pde_param
 *
 * @pdi_max_size: the max required memory size for pd table
 * @pdo_max_size: the max required memory size for pd point output
 * @pdo_x_size: the pd points out x size
 * @pdo_y_size: the pd points out y size
 * @pd_table_offset: the offset of pd table in the meta_cfg
 */
struct mtk_cam_uapi_pde_param {
  __u32 pdi_max_size;
  __u32 pdo_max_size;
  __u32 pdo_data_size;
  __u32 pdo_line_num;
  __u32 pd_table_offset;
};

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

/**
 * struct mtk_cam_uapi_pdp_stats - statistics of pd
 *
 * @stats_src:     source width and heitgh of the statistics.
 * @stride:     stride value used by
 * @pdo_buf:     The buffer for PD statistic hardware output.
 *
 * This is the PD statistic returned to user.
 */
struct mtk_cam_uapi_pdp_stats {
  struct  mtk_cam_uapi_meta_size stats_src;
  __u32   stride;
  struct  mtk_cam_uapi_meta_hw_buf pdo_buf;
};

/**
 * struct mtk_cam_uapi_cpi_stats - statistics of pd
 *
 * @stats_src:     source width and heitgh of the statistics.
 * @stride:     stride value used by
 * @pdo_buf:     The buffer for PD statistic hardware output.
 *
 * This is the PD statistic returned to user.
 */
struct mtk_cam_uapi_cpi_stats {
  struct  mtk_cam_uapi_meta_size stats_src;
  __u32   stride;
  struct  mtk_cam_uapi_meta_hw_buf cpio_buf;
};

/*
 * struct mtk_cam_uapi_mqe_param
 *
 * @mqe_mode:
 */
struct mtk_cam_uapi_mqe_param {
  __u32 mqe_mode;
};

/*
 * struct mtk_cam_uapi_mobc_param
 *
 *
 */
struct mtk_cam_uapi_mobc_param {
  __u32 mobc_offst0;
  __u32 mobc_offst1;
  __u32 mobc_offst2;
  __u32 mobc_offst3;
  __u32 mobc_gain0;
  __u32 mobc_gain1;
  __u32 mobc_gain2;
  __u32 mobc_gain3;
};

/*
 * struct mtk_cam_uapi_sgg_param
 *
 *
 */
struct mtk_cam_uapi_sgg_param {
  __u32 sgg_pgn;
  __u32 sgg_gmrc_1;
  __u32 sgg_gmrc_2;
};

/*
 * struct mtk_cam_uapi_mbn_param
 *
 *
 */
struct mtk_cam_uapi_mbn_param {
  __u32 mbn_hei;
  __u32 mbn_pow;
  __u32 mbn_dir;
  __u32 mbn_spar_hei;
  __u32 mbn_spar_pow;
  __u32 mbn_spar_fac;
  __u32 mbn_spar_con1;
  __u32 mbn_spar_con0;
};

/*
 * struct mtk_cam_uapi_cpi_param
 *
 *
 */
struct mtk_cam_uapi_cpi_param {
  __u32 cpi_th;
  __u32 cpi_pow;
  __u32 cpi_dir;
  __u32 cpi_spar_hei;
  __u32 cpi_spar_pow;
  __u32 cpi_spar_fac;
  __u32 cpi_spar_con1;
  __u32 cpi_spar_con0;
};

/*
 * struct mtk_cam_uapi_crop_param
 *
 *
 */
struct mtk_cam_uapi_crop_param {
  __u32 crop_x_start;
  __u32 crop_x_end;
  __u32 crop_y_start;
  __u32 crop_y_end;
};

/*
 * struct mtk_cam_uapi_plsc_param
 *
 *
 */
struct mtk_cam_uapi_plsc_param {
  __u32 plsc_cfg[47];
};

/*
 * struct mtk_cam_uapi_lm_param
 *
 *
 */
struct mtk_cam_uapi_lm_param {
  __u32 lm_mode_ctrl;
};

/*
 * struct mtk_cam_uapi_img_sel_param
 *
 *
 */
struct mtk_cam_uapi_img_sel_param {
  __u32 img_sel;
  __u32 imgo_sel;
};

/*
 *  struct mtk_cam_uapi_meta_mraw_stats_cfg
 *
 */
struct mtk_cam_uapi_meta_mraw_stats_cfg {
  __s8 mqe_enable;
  __s8 mobc_enable;
  __s8 plsc_enable;
  __s8 lm_enable;
  __s8 dbg_enable;

  struct mtk_cam_uapi_crop_param crop_param;
  struct mtk_cam_uapi_mqe_param mqe_param;
  struct mtk_cam_uapi_mobc_param mobc_param;
  struct mtk_cam_uapi_sgg_param sgg_param;
  struct mtk_cam_uapi_mbn_param mbn_param;
  struct mtk_cam_uapi_cpi_param cpi_param;
  struct mtk_cam_uapi_plsc_param plsc_param;
  struct mtk_cam_uapi_lm_param lm_param;
  struct mtk_cam_uapi_img_sel_param img_sel_param;
};

/**
 * struct mtk_cam_uapi_meta_mraw_stats_0 - capture buffer returns from
 *   camsys's mraw module after the frame is done. The buffer are
 *   not be pushed the other driver such as dip.
 *
 * @stats_enabled:   indicate that stats is ready or not in
 *       this buffer
 */
struct mtk_cam_uapi_meta_mraw_stats_0 {
  __u8   pdp_0_stats_enabled;
  __u8   pdp_1_stats_enabled;
  __u8   cpi_stats_enabled;

  struct mtk_cam_uapi_pdp_stats pdp_0_stats;
  struct mtk_cam_uapi_pdp_stats pdp_1_stats;
  struct mtk_cam_uapi_cpi_stats cpi_stats;
};

/**
 * This regmap is for the following version
 *
 * MTK_CAM_META_VERSION_MAJOR: 1
 * MTK_CAM_META_VERSION_MINOR: 6
 * MTK_CAM_META_PLATFORM_NAME: isp7sp
 * MTK_CAM_META_CHIP_NAME: mt6897
 */

#endif  // AAA_AAAHAL_INCLUDE_PRIVATE_MT6897_CAMSYS_MTK_CAM_3A_USER_H_
