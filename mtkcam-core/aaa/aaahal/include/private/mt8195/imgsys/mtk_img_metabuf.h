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

#ifndef AAA_AAAHAL_INCLUDE_PRIVATE_MT8195_IMGSYS_MTK_IMG_METABUF_H_
#define AAA_AAAHAL_INCLUDE_PRIVATE_MT8195_IMGSYS_MTK_IMG_METABUF_H_

#include <imgsys/mtk_img_3a_user.h>
#include <imgsys/mtk_img_reg_user.h>

/**
 * Common structure used in statistic meta buffers
 */

/**
 * struct mtk_img_uapi_meta_hw_buf
 *
 * @offset: buffer's start offset from the meta buffer's start
 * @size: The size of the buffer
 *
 * Some meta buffer may be written by hardware
 * and is variable size. We use the strcut to descibes the sub-bufs which are
 * written by statistic hardwares.
 */
struct mtk_img_uapi_meta_hw_buf {
    __u32 offset;
    __u32 size;
};

/**
 * struct mtk_img_uapi_tnc_stats - Tone2 statistic data for
 *                 Mediatek proprietary algorithm
 *
 * @tncso_buf: The buffer for tnc statistic hardware output. The buffer size
 *           is defined in MTK_IMG_UAPI_TNCSO_SIZE (680*510*2)
 */
#define MTK_IMG_UAPI_TNCSO_SIZE (680*510*2)
struct mtk_img_uapi_tnc_stats {
    struct mtk_img_uapi_meta_hw_buf tncso_buf;
};

/**
 * struct mtk_img_uapi_tnch_stats - Tone3 statistic data for Mediatek
 *                                  proprietary algorithm
 *
 * @tncsho_buf: The buffer for tnch statistic hardware output. The buffer size
 *           is defined in MTK_IMG_UAPI_TNCSHO_SIZE (1544)
 */
#define MTK_IMG_UAPI_TNCSHO_SIZE (1544)
struct mtk_img_uapi_tnch_stats {
    struct mtk_img_uapi_meta_hw_buf tncsho_buf;
};

/**
 * struct mtk_img_uapi_tncb_stats - Tone3 statistic data for Mediatek
 *                                  proprietary algorithm
 *
 * @tncsbo_buf: The buffer for tncb statistic hardware output. The buffer size
 *           is defined in MTK_IMG_UAPI_TNCSBO_SIZE (3888)
 */
#define MTK_IMG_UAPI_TNCSBO_SIZE (3888)
struct mtk_img_uapi_tncb_stats {
    struct mtk_img_uapi_meta_hw_buf tncsbo_buf;
};

/**
 * struct mtk_img_uapi_tncy_stats - Tone3 statistic data for Mediatek
 *                                  proprietary algorithm
 *
 * @tncsyo_buf: The buffer for tncy statistic hardware output. The buffer size
 *           is defined in MTK_IMG_UAPI_TNCSYO_SIZE (68)
 */
#define MTK_IMG_UAPI_TNCSYO_SIZE (68)
struct mtk_img_uapi_tncy_stats {
    struct mtk_img_uapi_meta_hw_buf tncsyo_buf;
};

/**
 * struct mtk_img_uapi_me_frame_status -
 *
 * @me_fst_buf: The buffer for me frame status statistic hardware output. The buffer size
 *           is defined in MTK_IMG_UAPI_ME_FST_SIZE (448)
 */
#define MTK_IMG_UAPI_ME_FST_SIZE (448)
struct mtk_img_uapi_me_frame_status {
    struct mtk_img_uapi_meta_hw_buf me_fst_buf;
};

/**
 * struct mtk_img_uapi_feature_match_blocks -
 *
 * @me_fmb_buf: The buffer for me feature match blocks statistic hardware output. The buffer size
 *           is defined in MTK_IMG_UAPI_ME_FMB_SIZE (3888)
 */
#define MTK_IMG_UAPI_ME_FMB_SIZE (3888)
#define MTK_IMG_UAPI_ME_FMB_L0_SIZE MTK_IMG_UAPI_ME_FMB_SIZE
#define MTK_IMG_UAPI_ME_FMB_L1_SIZE MTK_IMG_UAPI_ME_FMB_SIZE
struct mtk_img_uapi_me_feature_match_blocks {
    struct mtk_img_uapi_meta_hw_buf me_fmb_buf;
};

/**
 * struct mtk_img_uapi_me_local_motion_info -
 *
 * @me_lmi_buf: The buffer for me feature match blocks statistic hardware output. The buffer size
 *           is defined in MTK_IMG_UAPI_ME_LMI_SIZE (31104)
 */
#define MTK_IMG_UAPI_ME_LMI_SIZE (31104)
struct mtk_img_uapi_me_local_motion_info {
    struct mtk_img_uapi_meta_hw_buf me_lmi_buf;
};

/*
 * Mediatek camera bpc tuning setting from userspace
 * All the member of this structure are confidential
 */
#define MTK_IMG_BPCI_TABLE_SIZE (32)
struct mtk_img_uapi_bpc_param_prot {
    __u32 x_size;
    __u32 y_size;
    __u32 stride;

    __u8  table[MTK_IMG_BPCI_TABLE_SIZE];
};

/*
 * struct mtk_img_uapi_cac_param_prot - CAC parameters
 *
 */
/* FIXME: the table size of CACI should not be a constant */
#define MTK_IMG_CACI_TABLE_SIZE (50000)
struct mtk_img_uapi_cac_param_prot {
    __u32 x_size;
    __u32 y_size;
    __u32 stride;
    __u8  table[MTK_IMG_CACI_TABLE_SIZE];
};

/*
 * Mediatek camera lsc tuning setting from userspace
 * All the member of this structure are confidential
 */
#define MTK_IMG_LSCI_TABLE_SIZE (32768)
struct mtk_img_uapi_lsc_param_prot {
    __u32 x_blk_num;
    __u32 y_blk_num;
    __u32 x_size;
    __u32 y_size;
    __u32 stride;
    __u8  table[MTK_IMG_LSCI_TABLE_SIZE];
};

/*
 * Mediatek camera slk tuning setting from userspace
 * All the member of this structure are confidential
 *
 */
struct mtk_img_uapi_slk_param_prot {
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
 * Mediatek camera lsc tuning setting from userspace
 * All the member of this structure are confidential
 */
struct mtk_img_uapi_wb_param_prot {
  __u32 debug_info[39];
};

/*
 * struct mtk_img_uapi_camsys_drzs8t_crop_param_prot
 *
 *  @input_width: input image width
 *  @input_height: input image height
 *  @output_width: output image width
 *  @output_height: output image height
 *  @start_ofst_x: crop start offset X
 *  @start_ofst_y: crop start offset Y
 */
struct mtk_img_uapi_camsys_drzs8t_crop_param_prot {
    __u8 is_enable;
    __u32 input_width;
    __u32 input_height;
    __u32 output_width;
    __u32 output_height;
    __u32 start_ofst_x;
    __u32 start_ofst_y;
};

/*
 * struct mtk_img_uapi_wraping_param_prot
 *
 */
struct mtk_img_uapi_wraping_param_prot {
    __u8 CRT_EN;
    __u32 CRT_IN_WD;
    __u32 CRT_IN_HT;
    __u32 CRT_CROP_WD;
    __u32 CRT_CROP_HT;
    __u32 CRT_POINT_X0;
    __u32 CRT_POINT_Y0;
    __u32 CRT_POINT_X1;
    __u32 CRT_POINT_Y1;
    __u32 CRT_POINT_X2;
    __u32 CRT_POINT_Y2;
    __u32 CRT_POINT_X3;
    __u32 CRT_POINT_Y3;
};

/*
 * struct mtk_img_uapi_pq_serial_num_param_prot
 *
 *  @serial_num_p1a: indicate serial num of P1A tuning
 *  @serial_num_p1b: indicate serial num of P1B tuning
 */
struct mtk_img_uapi_pq_serial_num_param_prot {
    __u32 serial_num_p1a;
    __u32 serial_num_p1b;
};

/*
 * struct mtk_img_uapi_drzs8t_param_prot
 *
 *  @tbl_shift: adjust the computed table
 *  @tbl_min: use to limit the min table
 */
struct mtk_img_uapi_drzs8t_param_prot {
    __u32 tbl_shift;
    __u32 tbl_min;
};

/*
 * Mediatek camera tnr tuning setting from userspace
 * All the member of this structure are confidential
 */
struct mtk_img_uapi_tnr_param_prot {
    __u32 ink_mode_enable;
    __u32 mcnr_me_srch_rng_v;
    __u32 mcnr_me_srch_rng_h;
    __u32 me_srch_rng_zoom_crop_en;
};

/* The following sw setting are generated by script */
/*
 * struct mtk_img_uapi_cnr_param_prot - CNR parameters *
 */
struct mtk_img_uapi_cnr_param_prot {
  __u32 cnr_cnr_slk_link;                               /*  7.. 7, 0x00000000 */
  __u32 cnr_cnr_ver_c_ref_y;                            /*  6.. 6, 0x00000000 */
  __u32 cnr_cnr_scale_mode;                             /*  5.. 5, 0x00000000 */
  __u32 cnr_video_mode;                                 /*  4.. 4, 0x00000000 */
  __u32 cnr_lbit_mode;                                  /*  3.. 3, 0x00000000 */
  __u32 cnr_mode;                                       /*  2.. 2, 0x00000000 */
  __u32 cnr_spk_en;                                     /*  1.. 1, 0x00000000 */
  __u32 cnr_cnr_enc;                                    /*  0.. 0, 0x00000000 */
};

/*
 * struct mtk_img_uapi_drzh2n_param_prot - DRZH2N parameters *
 */
struct mtk_img_uapi_drzh2n_param_prot {
  __u32 drzh2n_vert_tbl_sel;                            /* 16..19, 0x00000000 */
  __u32 drzh2n_hori_tbl_sel;                            /*  8..11, 0x00000000 */
};

/*
 * struct mtk_img_uapi_me_param_prot - ME parameters *
 */
struct mtk_img_uapi_me_param_prot {
  __u32 me_mode;
  __u32 me_slk_en;                                      /*  0.. 0, 0x00000000 */
  __u32 me_fnl_mv_flt_en;                               /*  1.. 1, 0x00000000 */
};

/*
 * struct mtk_img_uapi_rec_param_prot - REC parameters *
 */
struct mtk_img_uapi_rec_param_prot {
  __u32 rec_mode;                                       /*  0.. 0, 0x00000000 */
};

/*
 * struct mtk_img_uapi_rzh4n6t_param_prot - RZH4N6T parameters *
 */
struct mtk_img_uapi_rzh4n6t_param_prot {
  __u32 rzh4n6t_rsz_c42_interp_en;                      /* 26..26, 0x00000004 */
  __u32 rzh4n6t_rsz_c42_odd2even_mode;                  /* 12..12, 0x00000008 */
  __u32 rzh4n6t_rsz_power_saving;                       /*  9.. 9, 0x00000008 */
  __u32 rzh4n6t_rsz_tap_adapt_en;                       /*  7.. 7, 0x00000008 */
  __u32 rzh4n6t_rsz_ibse_ylevel_en;                     /*  6.. 6, 0x00000008 */
  __u32 rzh4n6t_rsz_ibse_clip_en;                       /*  5.. 5, 0x00000008 */
  __u32 rzh4n6t_rsz_ibse_en;                            /*  4.. 4, 0x00000008 */
  __u32 rzh4n6t_rsz_demo_en;                            /*  0.. 0, 0x00000008 */
  __u32 rzh4n6t_rsz_signal_enhance_mode;                /* 30..31, 0x0000022C */
  __u32 rzh4n6t_rsz_etc_chroma_en;                      /* 29..29, 0x0000022C */
  __u32 rzh4n6t_rsz_etc_switch_max_min_en;              /* 28..28, 0x0000022C */
  __u32 rzh4n6t_rsz_etc_ring_ctrl_en;                   /* 27..27, 0x0000022C */
  __u32 rzh4n6t_rsz_etc_sim_prot_en;                    /* 26..26, 0x0000022C */
  __u32 rzh4n6t_rsz_etc_sim_prot_blend_mode;            /* 24..25, 0x0000022C */
  __u32 rzh4n6t_rsz_etc_luma_curve_select;              /* 20..22, 0x0000022C */
  __u32 rzh4n6t_rsz_etc_chroma_curve_select;            /* 16..18, 0x0000022C */
  __u32 rzh4n6t_itune_default_up_table;
  __u32 rzh4n6t_itune_default_down_table;
  __u32 rzh4n6t_itune_switch_ratio_6_4n;
  __u32 rzh4n6t_itune_switch_ratio_4n_n;
};

/*
 * struct mtk_img_uapi_snr_param_prot - SNR parameters *
 */
#define APLHA_MAP_SIZE (320*320)
struct mtk_img_uapi_snr_param_prot {
  __u32 snr_tbl_prc;                                    /* 27..27, 0x00000400 */
  __u32 snr_table_en;                                   /* 26..26, 0x00000400 */
  __u32 snr_tbl_base_std;                               /* 16..25, 0x00000400 */
  __u32 snr_y_pflt_idx;                                 /* 13..14, 0x00000400 */
  __u32 snr_tnr_mode;                                   /* 12..12, 0x00000400 */
  __u32 snr_slk_link;                                   /* 11..11, 0x00000400 */
  __u32 snr_tnr_link;                                   /* 10..10, 0x00000400 */
  __u32 snr_y_l3_off;                                   /*  9.. 9, 0x00000400 */
  __u32 snr_c_flt_idx;                                  /*  8.. 8, 0x00000400 */
  __u32 snr_y_flt3_idx;                                 /*  5.. 7, 0x00000400 */
  __u32 snr_y_flt2_idx;                                 /*  3.. 4, 0x00000400 */
  __u32 snr_y_flt1_idx;                                 /*  2.. 2, 0x00000400 */
  __u32 snr_eny;                                        /*  1.. 1, 0x00000400 */
  __u32 snr_enc;                                        /*  0.. 0, 0x00000400 */
  __u32 snri_x_size;
  __u32 snri_y_size;
  __u32 snri_stride;
  __u32 static_format;
  __u8 snri_alpha_map[APLHA_MAP_SIZE];
};

/*
 * struct mtk_img_uapi_tdshp_param_prot - TDSHP parameters *
 */
struct mtk_img_uapi_tdshp_param_prot {
  __u32 tdshp_demo_en;                                  /*  4.. 4, 0x00000110 */
  __u32 tdshp_relay_mode;                               /*  0.. 0, 0x00000110 */
};

/*
 * struct mtk_img_uapi_tncs_param_prot - TNCS parameters *
 */
struct mtk_img_uapi_tncs_param_prot {
  __u32 tncs_ggm_lnr;                                   /*  0.. 0, 0x00000454 */
  __u32 tncs_ggm_end_var;                               /*  1..10, 0x00000454 */
  __u32 tncs_itune_gtms_crop_en;
  __u32 tncs_itune_gtms_crop_int_xstart;
  __u32 tncs_itune_gtms_crop_sub_xstart;
  __u32 tncs_itune_gtms_crop_int_ystart;
  __u32 tncs_itune_gtms_crop_sub_ystart;
  __u32 tncs_itune_gtms_crop_wd;
  __u32 tncs_itune_gtms_crop_ht;
  __u32 tncs_itune_gtms_slm_crop_en;
  __u32 tncs_itune_gtms_slm_crop_int_xstart;
  __u32 tncs_itune_gtms_slm_crop_sub_xstart;
  __u32 tncs_itune_gtms_slm_crop_int_ystart;
  __u32 tncs_itune_gtms_slm_crop_sub_ystart;
  __u32 tncs_itune_gtms_slm_crop_wd;
  __u32 tncs_itune_gtms_slm_crop_ht;
};

/*
 * struct mtk_img_uapi_tnc_param_prot - TNC parameters *
 */
struct mtk_img_uapi_tnc_param_prot {
  __u32 tnc_lmc_ink_ch;                                 /* 12..13, 0x00000C00 */
  __u32 tnc_lmc_ink_delta_mode;                         /*  9.. 9, 0x00000C00 */
  __u32 tnc_lmc_w3_ink_en;                              /*  8.. 8, 0x00000C00 */
  __u32 tnc_lmc_w3_wgt_en;                              /*  7.. 7, 0x00000C00 */
  __u32 tnc_lmc_w3_en;                                  /*  6.. 6, 0x00000C00 */
  __u32 tnc_lmc_w2_ink_en;                              /*  5.. 5, 0x00000C00 */
  __u32 tnc_lmc_w2_wgt_en;                              /*  4.. 4, 0x00000C00 */
  __u32 tnc_lmc_w2_en;                                  /*  3.. 3, 0x00000C00 */
  __u32 tnc_lmc_w1_ink_en;                              /*  2.. 2, 0x00000C00 */
  __u32 tnc_lmc_w1_wgt_en;                              /*  1.. 1, 0x00000C00 */
  __u32 tnc_lmc_w1_en;                                  /*  0.. 0, 0x00000C00 */
  __u32 tnc_lsp_sat_src;                                /* 23..23, 0x00000D00 */
  __u32 tnc_lsp_ink_en;                                 /* 22..22, 0x00000D00 */
  __u32 tnc_lsp_sat_limit;                              /* 21..21, 0x00000D00 */
  __u32 tnc_lsp_en;                                     /* 20..20, 0x00000D00 */
  __u32 tnc_s_g_y_en;                                   /* 15..15, 0x00000D00 */
  __u32 tnc_seq_sel;                                    /* 13..13, 0x00000D00 */
  __u32 tnc_wide_gamut_en;                              /*  8.. 8, 0x00000D00 */
  __u32 tnc_all_bypass;                                 /*  7.. 7, 0x00000D00 */
  __u32 tnc_heng_bypass;                                /*  4.. 4, 0x00000D00 */
  __u32 tnc_seng_bypass;                                /*  3.. 3, 0x00000D00 */
  __u32 tnc_yeng_bypass;                                /*  2.. 2, 0x00000D00 */
  __u32 tnc_p2c_bypass;                                 /*  1.. 1, 0x00000D00 */
  __u32 tnc_c2p_bypass;                                 /*  0.. 0, 0x00000D00 */
  __u32 tnc_disp_color_start;                           /*  0.. 0, 0x00000E10 */
  __u32 tnc_cm_w3_ink_en;                               /*  9.. 9, 0x00000EB4 */
  __u32 tnc_cm_w3_wgt_en;                               /*  8.. 8, 0x00000EB4 */
  __u32 tnc_cm_w3_en;                                   /*  7.. 7, 0x00000EB4 */
  __u32 tnc_cm_w2_ink_en;                               /*  6.. 6, 0x00000EB4 */
  __u32 tnc_cm_w2_wgt_en;                               /*  5.. 5, 0x00000EB4 */
  __u32 tnc_cm_w2_en;                                   /*  4.. 4, 0x00000EB4 */
  __u32 tnc_cm_w1_ink_en;                               /*  3.. 3, 0x00000EB4 */
  __u32 tnc_cm_w1_wgt_en;                               /*  2.. 2, 0x00000EB4 */
  __u32 tnc_cm_w1_en;                                   /*  1.. 1, 0x00000EB4 */
  __u32 tnc_cm_bypass;                                  /*  0.. 0, 0x00000EB4 */
};

/* script generation done */

/*
 * Mediatek all camera isp setting
 *  struct mtk_img_uapi_meta_raw_stats_cfg
 *  @meta_size:     To indicate size of metadata buffer.
 *  @wb_enable:     To indicate if wb module should be enabled or not.
 *  @dgn_enable:    To indicate if dgn module should be enabled or not.
 *  @mtk_img_uapi_sensor_param: sensor config of p1 stat
 *  @mtk_img_uapi_crop_param:
 *  @mtk_img_uapi_dgn_param: DGN settings
 *  @mtk_img_uapi_wb_param: WB settings
 */
struct mtk_img_uapi_meta_raw_stats_cfg {
    __u32 meta_size;
    __u8 wb_enable;
    __u8 dgn_enable;

    struct mtk_img_uapi_sensor_param   sensor_param;
    struct mtk_img_uapi_dgn_param      dgn_param;
    struct mtk_img_uapi_wb_param       wb_param;

    struct {
      /**
       * Not open source - Parameters
       */
      /* The following top control are generated by script */
      __u8 dm_t1_tuning_enable;
      __u8 drzh2n_t1_tuning_enable;
      __u8 drzh2n_t2_tuning_enable;
      __u8 drzh2n_t3_tuning_enable;
      __u8 drzh2n_t4_tuning_enable;
      __u8 drzh2n_t5_tuning_enable;
      __u8 drzh2n_t6_tuning_enable;
      __u8 drzh2n_d1_tuning_enable;
      __u8 drzs8t_d1_tuning_enable;
      __u8 ggm_t1_tuning_enable;
      __u8 qrm_t1_tuning_enable;
      __u8 rec_d1_tuning_enable;
      __u8 rzh4n6t_p1a_tuning_enable;
      __u8 rzh4n6t_p1b_tuning_enable;
      __u8 tncs_t1_tuning_enable;
      // Tile Raw
      __u8 traw_tuning_enable;
      __u8 bpc_t1_enable;
      __u8 c2g_t1_enable;
      __u8 cac_t1_enable;
      __u8 ccm_t1_enable;
      __u8 g2cx_t1_enable;
      __u8 hlr_t1_enable;
      __u8 iggm_t1_enable;
      __u8 lsc_t1_enable;
      __u8 ltm_t1_enable;
      __u8 obc_t1_enable;
      __u8 qbpc_t1_enable;
      __u8 tcy_t1_enable;
      // Dip Raw
      __u8 dip_tuning_enable;
      __u8 aks_d1_enable;
      __u8 cnr_d1_enable;
      __u8 ee_d1_enable;
      __u8 hpx_d1_enable;
      __u8 hpx_d2_enable;
      __u8 ndg_d1_enable;
      __u8 snrs_d1_enable;
      __u8 snr_d1_enable;
      __u8 tcy_d1_enable;
      __u8 tcy_d2_enable;
      __u8 tnc_d1_enable;
      __u8 tnr_d1_enable;
      // PQ-Dip
      __u8 pq_dip_tuning_enable;
      __u8 tdshp_p1a_enable;
      __u8 tdshp_p1b_enable;
      __u8 me_e1_enable;

      struct mtk_img_uapi_drzh2n_param_prot drzh2n_t1_param;    /* 0x1502b000 */
      struct mtk_img_uapi_drzh2n_param_prot drzh2n_t2_param;    /* 0x1502b080 */
      struct mtk_img_uapi_drzh2n_param_prot drzh2n_t3_param;    /* 0x1502b200 */
      struct mtk_img_uapi_drzh2n_param_prot drzh2n_t4_param;    /* 0x1502b280 */
      struct mtk_img_uapi_drzh2n_param_prot drzh2n_t5_param;    /* 0x1502b300 */
      struct mtk_img_uapi_drzh2n_param_prot drzh2n_t6_param;    /* 0x1502b380 */
      struct mtk_img_uapi_tncs_param_prot tncs_t1_param;        /* 0x1502a8c0 */
      struct mtk_img_uapi_cnr_param_prot cnr_d1_param;          /* 0x15109800 */
      struct mtk_img_uapi_drzh2n_param_prot drzh2n_d1_param;    /* 0x1510a6c0 */
      struct mtk_img_uapi_rec_param_prot rec_d1_param;          /* 0x15108580 */
      struct mtk_img_uapi_snr_param_prot snr_d1_param;          /* 0x15109000 */
      struct mtk_img_uapi_tnc_param_prot tnc_d1_param;          /* 0x15105000 */
      struct mtk_img_uapi_rzh4n6t_param_prot rzh4n6t_p1a_param; /* 0x15143000 */
      struct mtk_img_uapi_rzh4n6t_param_prot rzh4n6t_p1b_param; /* 0x15153000 */
      struct mtk_img_uapi_tdshp_param_prot tdshp_p1a_param;     /* 0x15144000 */
      struct mtk_img_uapi_tdshp_param_prot tdshp_p1b_param;     /* 0x15154000 */
      struct mtk_img_uapi_me_param_prot me_e1_param;            /* 0x15320000 */
      /* script generation done */

      struct mtk_img_uapi_tnr_param_prot tnr_param;
      struct mtk_img_uapi_bpc_param_prot bpc_param;
      struct mtk_img_uapi_lsc_param_prot lsc_param;
      struct mtk_img_uapi_slk_param_prot slk_param;
      struct mtk_img_uapi_cac_param_prot cac_param;
      struct mtk_img_uapi_camsys_drzs8t_crop_param_prot drzs8t_crop_param;
      struct mtk_img_uapi_wraping_param_prot wraping_param;
      struct mtk_img_uapi_drzs8t_param_prot drzs8t_d1_param;
      struct mtk_img_uapi_pq_serial_num_param_prot pq_serial_num_param;
      struct mtk_img_uapi_wb_param_prot wb_param;

      /* Not open source, direct-written register maps */
      /* The following module stuctures are generated by script */
      // Tile Raw
      struct mtk_img_uapi_regmap_raw_bpc bpc_t1;               /* 0x150281c0 */
      struct mtk_img_uapi_regmap_raw_c2g c2g_t1;               /* 0x150290c0 */
      struct mtk_img_uapi_regmap_raw_cac cac_t1;               /* 0x15028340 */
      struct mtk_img_uapi_regmap_raw_ccm ccm_t1;               /* 0x15029a00 */
      struct mtk_img_uapi_regmap_raw_dgn dgn_t1;               /* 0x150283c0 */
      struct mtk_img_uapi_regmap_raw_dm dm_t1;                 /* 0x15029000 */
      struct mtk_img_uapi_regmap_raw_drzh2n drzh2n_t1;         /* 0x1502b000 */
      struct mtk_img_uapi_regmap_raw_drzh2n drzh2n_t2;         /* 0x1502b080 */
      struct mtk_img_uapi_regmap_raw_drzh2n drzh2n_t3;         /* 0x1502b200 */
      struct mtk_img_uapi_regmap_raw_drzh2n drzh2n_t4;         /* 0x1502b280 */
      struct mtk_img_uapi_regmap_raw_drzh2n drzh2n_t5;         /* 0x1502b300 */
      struct mtk_img_uapi_regmap_raw_drzh2n drzh2n_t6;         /* 0x1502b380 */
      struct mtk_img_uapi_regmap_raw_g2cx g2cx_t1;             /* 0x1502a440 */
      struct mtk_img_uapi_regmap_raw_ggm ggm_t1;               /* 0x1502a000 */
      struct mtk_img_uapi_regmap_raw_hlr hlr_t1;               /* 0x15028780 */
      struct mtk_img_uapi_regmap_raw_iggm iggm_t1;             /* 0x15029100 */
      struct mtk_img_uapi_regmap_raw_lsc lsc_t1;               /* 0x15028680 */
      struct mtk_img_uapi_regmap_raw_ltm ltm_t1;               /* 0x15022000 */
      struct mtk_img_uapi_regmap_raw_obc obc_t1;               /* 0x150282c0 */
      struct mtk_img_uapi_regmap_raw_qbpc qbpc_t1;             /* 0x150280c0 */
      struct mtk_img_uapi_regmap_raw_qrm qrm_t1;               /* 0x15028140 */
      struct mtk_img_uapi_regmap_raw_tcy tcy_t1;               /* 0x1502b580 */
      struct mtk_img_uapi_regmap_raw_tncs tncs_t1;             /* 0x1502a8c0 */
      struct mtk_img_uapi_regmap_raw_wb wb_t1;                 /* 0x150286c0 */
      // Dip Raw
      struct mtk_img_uapi_regmap_raw_aks aks_d1;               /* 0x151097c0 */
      struct mtk_img_uapi_regmap_raw_cnr cnr_d1;               /* 0x15109800 */
      struct mtk_img_uapi_regmap_raw_drzh2n drzh2n_d1;         /* 0x1510a6c0 */
      struct mtk_img_uapi_regmap_raw_drzs8t drzs8t_d1;         /* 0x1510a740 */
      struct mtk_img_uapi_regmap_raw_ee ee_d1;                 /* 0x15109680 */
      struct mtk_img_uapi_regmap_raw_ndg ndg_d1;               /* 0x151099c0 */
      struct mtk_img_uapi_regmap_raw_rec rec_d1;               /* 0x15108580 */
      struct mtk_img_uapi_regmap_raw_snrs snrs_d1;             /* 0x15104000 */
      struct mtk_img_uapi_regmap_raw_snr snr_d1;               /* 0x15109000 */
      struct mtk_img_uapi_regmap_raw_tcy tcy_d1;               /* 0x1510a780 */
      struct mtk_img_uapi_regmap_raw_tcy tcy_d2;               /* 0x1510a840 */
      struct mtk_img_uapi_regmap_raw_tnc tnc_d1;               /* 0x15105000 */
      struct mtk_img_uapi_regmap_raw_tnr tnr_d1;               /* 0x15103000 */
      // PQ-Dip
      struct mtk_img_uapi_regmap_raw_rzh4n6t rzh4n6t_p1a;      /* 0x15143000 */
      struct mtk_img_uapi_regmap_raw_rzh4n6t rzh4n6t_p1b;      /* 0x15153000 */
      struct mtk_img_uapi_regmap_raw_tdshp tdshp_p1a;          /* 0x15144000 */
      struct mtk_img_uapi_regmap_raw_tdshp tdshp_p1b;          /* 0x15154000 */
      struct mtk_img_uapi_regmap_raw_me me_e1;                 /* 0x15320000 */
        /* script generation done */
    } prot;
};

/*
 **
 * struct mtk_img_uapi_meta_raw_stats_0 - shared statistics buffer
 *
 * @tnc_stats_available:  indicate that tnc_stats is ready or not in this buffer
 * @tnch_stats_available: indicate that the tnch_stats is ready or not in this
 *      buffer
 * @tncb_stats_available: indicate that the tncb_stats is ready or not in this
 *      buffer
 * @tncy_stats_available: indicate that the tncy_stats is ready or not in this
 *      buffer
 * @me_frame_status_available: indicate that the me_frame_status is ready or
 *      not in this buffer
 * @me_feature_match_blocks_available: indicate that the me_feature_match_blocks
 *      is ready or not in this buffer
 * @me_local_motion_info_available: indicate that the me_local_motion_info is
 *      ready or not in this buffer
 * @tnc_stats:  tnc statistics
 * @tnch_stats: tnch statistics
 * @tncb_stats: tncb statistics
 * @tncy_stats: tncy statistics
 * @me_frame_status:  me fst statistics
 * @me_feature_match_blocks: me fmb statistics
 * @me_local_motion_info: me lmi statistics
 *
 * The statistic output in this structure may be pushed to the other
 * driver such as dip.
 */
struct mtk_img_uapi_meta_raw_stats_0 {
    __u8 tnc_stats_available;
    __u8 tnch_stats_available;
    __u8 tncb_stats_available;
    __u8 tncy_stats_available;
    __u8 me_frame_status_available;
    __u8 me_feature_match_blocks_l0_available;
    __u8 me_feature_match_blocks_l1_available;
    __u8 me_local_motion_info_available;

    struct mtk_img_uapi_tnc_stats  tnc_stats;
    struct mtk_img_uapi_tnch_stats tnch_stats;
    struct mtk_img_uapi_tncb_stats tncb_stats;
    struct mtk_img_uapi_tncy_stats tncy_stats;
    struct mtk_img_uapi_me_frame_status  me_frame_status;
    struct mtk_img_uapi_me_feature_match_blocks me_feature_match_blocks_l0;
    struct mtk_img_uapi_me_feature_match_blocks me_feature_match_blocks_l1;
    struct mtk_img_uapi_me_local_motion_info me_local_motion_info;

    __u8  bces_blk_num_x;
    __u8  bces_blk_num_y;
    __u32  gtms_slm_drzs1n_out_wd;
    __u32  gtms_slm_drzs1n_out_ht;
};

#endif  // AAA_AAAHAL_INCLUDE_PRIVATE_MT8195_IMGSYS_MTK_IMG_METABUF_H_

