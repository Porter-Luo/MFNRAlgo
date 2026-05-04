/* Copyright Statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein
 * is confidential and proprietary to MediaTek Inc. and/or its licensors.
 * Without the prior written permission of MediaTek inc. and/or its licensors,
 * any reproduction, modification, use or disclosure of MediaTek Software,
 * and information contained herein, in whole or in part, shall be strictly
 * prohibited.
 */
/* MediaTek Inc. (C) 2020. All rights reserved.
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
 * THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO. RECEIVER EXPRESSLY
 * ACKNOWLEDGES THAT IT IS RECEIVER'S SOLE RESPONSIBILITY TO OBTAIN FROM ANY
 * THIRD PARTY ALL PROPER LICENSES CONTAINED IN MEDIATEK SOFTWARE. MEDIATEK
 * SHALL ALSO NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE RELEASES MADE TO
 * RECEIVER'S SPECIFICATION OR TO CONFORM TO A PARTICULAR STANDARD OR OPEN
 * FORUM. RECEIVER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND
 * CUMULATIVE LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER
 * WILL BE, AT MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT
 * ISSUE, OR REFUND ANY SOFTWARE LICENSE FEES OR SERVICE CHARGE PAID BY RECEIVER
 * TO MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 * The following software/firmware and/or related documentation ("MediaTek
 * Software") have been modified by MediaTek Inc. All revisions are subject to
 * any receiver's applicable license agreements with MediaTek Inc.
 */
/********************************************************************************************
 *     LEGAL DISCLAIMER
 *
 *     (Header of MediaTek Software/Firmware Release or Documentation)
 *
 *     BY OPENING OR USING THIS FILE, BUYER HEREBY UNEQUIVOCALLY ACKNOWLEDGES
AND AGREES
 *     THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK SOFTWARE")
RECEIVED
 *     FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO BUYER ON AN
"AS-IS" BASIS
 *     ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL WARRANTIES, EXPRESS OR
IMPLIED,
 *     INCLUDING BUT NOT LIMITED TO THE IMPLIED WARRANTIES OF MERCHANTABILITY,
FITNESS FOR
 *     A PARTICULAR PURPOSE OR NONINFRINGEMENT. NEITHER DOES MEDIATEK PROVIDE
ANY WARRANTY
 *     WHATSOEVER WITH RESPECT TO THE SOFTWARE OF ANY THIRD PARTY WHICH MAY BE
USED BY,
 *     INCORPORATED IN, OR SUPPLIED WITH THE MEDIATEK SOFTWARE, AND BUYER AGREES
TO LOOK
 *     ONLY TO SUCH THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO.
MEDIATEK SHALL ALSO
 *     NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE RELEASES MADE TO BUYER'S
SPECIFICATION
 *     OR TO CONFORM TO A PARTICULAR STANDARD OR OPEN FORUM.
 *
 *     BUYER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND CUMULATIVE
LIABILITY WITH
 *     RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER WILL BE, AT
MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT ISSUE, OR
REFUND ANY SOFTWARE LICENSE
 *     FEES OR SERVICE CHARGE PAID BY BUYER TO MEDIATEK FOR SUCH MEDIATEK
SOFTWARE AT ISSUE.
 *
 *     THE TRANSACTION CONTEMPLATED HEREUNDER SHALL BE CONSTRUED IN ACCORDANCE
WITH THE LAWS
 *     OF THE STATE OF CALIFORNIA, USA, EXCLUDING ITS CONFLICT OF LAWS
PRINCIPLES.
 ************************************************************************************************/
#ifndef AAA_COMMON_INCLUDE_AWB_MGR_PUBLIC_IF_H_
#define AAA_COMMON_INCLUDE_AWB_MGR_PUBLIC_IF_H_

#include <../../libcamera_3a/libawb_v2_lib/v2_0/include/dbg_awb_param.h>

#include <mgr_3a_adapter/MgrOutputCtrl.h>
#include <camsys/mtk_cam_3a_user.h>
#include <vector>
#include <array>
#include <string>

#define MAX_OFFLINE_AWB_INFO_SIZE   (2100)

//--- AWB ---//
struct awb_static_info {};
struct awb_pre_config_info_t {
  int32_t window_num_x;
  int32_t window_num_y;
};
struct awb_gain_t {
  int32_t i4R;  // R gain
  int32_t i4G;  // G gain
  int32_t i4B;  // B gain
};
struct awb_ccm_t {
  bool    enable;
  bool    cfc_valid;
  int32_t ccm[9];
  int32_t cfc_hr;
  int32_t cfc_lr;
  int32_t cfc_hg;
  int32_t cfc_lg;
  int32_t cfc_hb;
  int32_t cfc_lb;
};
struct awb_isp_info_t {
  int32_t cct;                // CCT
  awb_gain_t awbgain_nopref;  // AWB gain without preference
  int32_t sat_ratio;          // add for ISP 6.0
  // for ISP tuning
  awb_gain_t current_awbgain;  // Current AWB gain
  int32_t fluorescent_index;   // Fluorescent index
  // for ResultPool
  awb_gain_t pregain1;  // AA pregain1
  int32_t csc_ccm[9];   // AA CCM
  // for paramctrl_per_frame
  awb_gain_t rpg;    // RPG
  awb_gain_t pgn;    // PGN
  int32_t awb_lock;  // CCM
  // for AI3A
  int32_t debug_info[39];
  // for RGBW
  int32_t debug_info_w[39];
  // for Customized
  awb_ccm_t custom_ccm;
};
struct awb_stat_info_t {
  // for AE
  int32_t stat_enable;
  int32_t windowsize_x;
  int32_t windowsize_y;
  int32_t lowthreshold_r;   // Error pixel low threshold of R (8-bit)
  int32_t lowthreshold_g;   // Error pixel low threshold of G (8-bit)
  int32_t lowthreshold_b;   // Error pixel lowthreshold of B (8-bit)
  int32_t highthreshold_r;  // Error pixel high threshold of R (8-bit)
  int32_t highthreshold_g;  // Error pixel high threshold of G (8-bit)
  int32_t highthreshold_b;  // Error pixel high threshold of B (8-bit)
  // output format select 1: Linear mode, 0: non-linear mode
  int32_t linear_output_en;
  // for flash
  awb_gain_t postgain;
  // for Sync
  int32_t blocknum_x;
  int32_t blockbum_y;
  int32_t pitch_x;
  int32_t pitch_y;
  int32_t size_x;
  int32_t size_y;
  int32_t origin_x;
  int32_t origin_y;
  // for AI info
  int32_t aao_stride;
  int32_t crop_x;       // AAO config origin X
  int32_t crop_y;       // AAO config origin Y
  int32_t crop_width;   // AAO width
  int32_t crop_height;  // AAO height
  int32_t aisa_enable;
  int32_t aima_enable;
};
typedef enum {
    AWB_LIGHT_STROBE_ = 0,   // Strobe
    AWB_LIGHT_T_,            // Tungsten
    AWB_LIGHT_WF_,           // Warm fluorescent
    AWB_LIGHT_F_,            // Fluorescent (TL84)
    AWB_LIGHT_CWF_,          // CWF
    AWB_LIGHT_DAYLIGHT_,     // Daylight
    AWB_LIGHT_SHADE_,        // Shade
    AWB_LIGHT_DF_,           // Daylight fluorescent
    AWB_LIGHT_SRC_NUM_       // Light source number
} awb_light_t;
struct awb_light_probability_t{
    int32_t p0[AWB_LIGHT_SRC_NUM_]; /*!< Probability 0 */
    int32_t p1[AWB_LIGHT_SRC_NUM_]; /*!< Probability 1 */
    int32_t p2[AWB_LIGHT_SRC_NUM_]; /*!< Probability 2 */
    int32_t p[AWB_LIGHT_SRC_NUM_]; /*!< Probability P0 x P1 x P2 & Normalized */
    int32_t p3[AWB_LIGHT_SRC_NUM_]; /*!< Probability 3 - FacePredictor */
    int32_t final_gain_prob[AWB_LIGHT_SRC_NUM_];   /*!< Final Probability */
    int32_t faceast_gain_prob[AWB_LIGHT_SRC_NUM_]; /*!< Probability of Face */
};

struct db_param {
  int32_t eAction;
  int32_t eProject;
  int32_t eSensorMode;
  int32_t eCustom;
  int32_t eApp;
  int32_t eCameraModule;
  int32_t eSensorFeature;
  int32_t eCustomFeature;
  int32_t eCustomFeature2;
  int32_t eFeature;
};

struct offline_awb_info_t {
  int8_t data[MAX_OFFLINE_AWB_INFO_SIZE];  /* create a buffer around 2K */
  // for stt
  int32_t stt_cfg_offset;
};
struct offline_awb_in_t {
  // statistics Buffer
  void *stat;
  int32_t stat_size;

  // Offline AWB info
  offline_awb_info_t *p_offline_info;

  // BSS AWB EXIF
  AWB_DEBUG_INFO_T *p_dbg_info;
  AWB_DEBUG_DATA_T *p_dbg_data;

  // Offline AWB info
  const char *db_path;
  db_param db_key;
};

struct offline_awb_out_t {
  // Offline AWB result
  awb_gain_t bss_awbgain;
  int32_t bss_debug_info[39];
};
struct awb_output_info {
  awb_isp_info_t awb_isp_info;
  uint32_t awb_state;
  float color_correct_gain[4];
  int32_t scale_unit;
  int32_t mwb_max;
  int32_t mwb_min;
  uint32_t light_source;
  mtk_cam_uapi_awb_param awb_stat_config;
  mtk_cam_uapi_awb_param awb_stat_config_w;
  mtk_cam_uapi_wb_param isp_awb_setting;
  mtk_cam_uapi_wb_param isp_awb_setting_w;
  // prop
  int32_t rot_setting[2];
  int32_t debug_info[39];
  int32_t debug_info_w[39];
  AWB_DEBUG_INFO_T exif_debug_info;
  AWB_DEBUG_DATA_T exif_debug_data;
  uint8_t awb_enable;
  uint8_t wb_enable;
  bool awb_stable;
  // asd info
  int32_t awb_rgain_x128;     /*!<  AWB Rgain */
  int32_t awb_bgain_x128;     /*!<  AWB Bgain */
  int32_t awb_rgain_d65_x128; /*!<  AWB Rgain (D65; golden sample) */
  int32_t awb_bgain_d65_x128; /*!<  AWB Bgain (D65; golden sample) */
  int32_t awb_rgain_cwf_x128; /*!<  AWB Rgain (CWF; golden sample) */
  int32_t awb_bgain_cwf_x128; /*!<  AWB Bgain (CWF; golden sample) */
  // std exif
  int32_t std_exif_awb_mode;
  int32_t std_exif_light_source;
  // AA config
  int32_t aao_stride;
  // Multi-exp setting by NVRAM
  int32_t hdr_wb_method;
  // Cache
  int32_t cache_enable;
  int32_t cache_hit;
  // stt num / req num
  int32_t req_num_awb_main;
  int32_t req_num_aisa_info;
  int32_t req_num_aima_info;
  int32_t req_num_aifa_info;
  int32_t req_num_fd_info;
  int32_t stt_num_awb;
  int32_t stt_num_aifa;
  int32_t stt_num_fdmap;
  // Face Relighting Info
  awb_gain_t full_awbgain;
  awb_gain_t pref_awbgain;
  awb_gain_t nopref_awbgain;
  awb_light_probability_t awb_prob;
  // AIAWB NDD Dump
  void* ga_buf;        // ga output
  int32_t ga_bufsize;  // ga output size
  // Offline AWB
  offline_awb_info_t offline_wb;

  // Custom output, defined in custom_awb_param_if.h
  void* awb_output_info_custom = nullptr;  // awb_output_info_custom_t
};

struct awb_output_ctrl : public MgrOutputCtrl<awb_output_info,
                                              AAA_OUTPUT_CTRL_SIZE> {
  virtual std::string GetModuleName() const { return "AWB"; }
};

#endif  // AAA_COMMON_INCLUDE_AWB_MGR_PUBLIC_IF_H_
