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

#ifndef AAA_AAAHAL_INCLUDE_PRIVATE_MT6878_UTILS_METABUF_UTILS_H_
#define AAA_AAAHAL_INCLUDE_PRIVATE_MT6878_UTILS_METABUF_UTILS_H_

#include <imgsys/mtk_img_metabuf.h>
#include <camsys/mtk_cam_metabuf.h>
#include <Log_util.h>

#include <stdio.h>
#include <string>

#define META_SNPRINTF(buf, size, ...)                             \
{                                                                 \
    if (snprintf(buf, size, ##__VA_ARGS__) >= sizeof(buf)) {      \
        HAL_LLE1("snprintf fail");                                \
    }                                                             \
}

#define GET_TOP_CTRL_SIZE(META_STRUCT, STRART_MEMBER, END_MEMBER) \
offsetof(META_STRUCT, END_MEMBER) + sizeof(META_STRUCT::END_MEMBER) - \
    offsetof(META_STRUCT, STRART_MEMBER)

class metabuf_utils {
 public:
    static std::string get_top_control_log(
        const mtk_cam_uapi_meta_raw_stats_cfg* meta) {
        char buff[1024];
        META_SNPRINTF(
                 buff, sizeof(buff),
                 "EN: aa(%d), af(%d), "
                 "dgn(%d, %d), flk(%d), tsf(%d), wb(%d, %d, %d, %d), "
                 "pde(%d), cbn(%d), lsc(%d), hlr(%d), ltm(%d), ltms(%d), "
                 "dm(%d), bpc(r1:%d/r2:%d), obc(r1:%d/r2:%d), "
                 "ccm(r1:%d/r3:%d), ggm(r1:%d/r3:%d), "
                 "g2c(r1:%d/r2:%d), tcy(r1:%d/r2:%d), tcys(%d), "
                 "fus(r1:%d), drzh2n(%d, %d, %d, %d), "
                 "drzs4n(%d), drzs8t(%d), cgn(%d), ndg(%d)",
                 meta->ae_awb_enable, meta->af_enable, meta->dgn_enable,
                 meta->dgn_param.gain, meta->flk_enable, meta->tsf_enable,
                 meta->wb_enable, meta->wb_param.gain_r, meta->wb_param.gain_g,
                 meta->wb_param.gain_b, meta->pde_enable,
                 meta->prot.cbn_tuning_enable, meta->prot.lsc_enable,
                 meta->prot.hlr_enable, meta->prot.ltm_enable,
                 meta->prot.ltms_enable, meta->prot.dm_tuning_enable,
                 meta->prot.bpc_r1_enable, meta->prot.bpc_r2_enable,
                 meta->prot.obc_r1_enable, meta->prot.obc_r2_enable,
                 meta->prot.ccm_r1_enable, meta->prot.ccm_r3_enable,
                 meta->prot.ggm_r1_tuning_enable,
                 meta->prot.ggm_r3_tuning_enable,
                 meta->prot.g2c_r1_enable, meta->prot.g2c_r2_enable,
                 meta->prot.tcy_r1_enable, meta->prot.tcy_r2_enable,
                 meta->prot.tcys_enable, meta->prot.fus_enable,
                 meta->prot.drzh2n_r1_tuning_enable,
                 meta->prot.drzh2n_r2_tuning_enable,
                 meta->prot.drzh2n_r4_tuning_enable,
                 meta->prot.drzh2n_r5_tuning_enable,
                 meta->prot.drzs4n_r3_tuning_enable,
                 meta->prot.drzs8t_r1_tuning_enable,
                 meta->prot.cgn_enable, meta->prot.ndg_enable);
        return buff;
    }

    static std::string get_top_control_log(
        const mtk_img_uapi_meta_raw_stats_cfg* meta) {
        char buff[2048];
        char buff_traw[512];
        char buff_dip[512];
        char buff_pq_dip[512];
        char buff_rest[512];

        if (meta->prot.traw_tuning_enable) {
            META_SNPRINTF(
                     buff_traw, sizeof(buff_traw),
                     "[traw %d], "
                     "dgn(%d, %d), wb(%d, %d, %d, %d), "
                     "dm(%d), rzh2n(%d, %d, %d, %d, %d, %d), "
                     "ggm(%d), bpc(%d), c2g(%d), ccm(%d), hlr(%d), "
                     "iggm(%d), lsc(%d), ltm(%d), obc(%d), tcy(%d), tncs(%d), "
                     "rgbbin(%d), g2c(%d), dfe(%d), ndg(%d)",
                     meta->prot.traw_tuning_enable, meta->dgn_enable,
                     meta->dgn_param.gain, meta->wb_enable,
                     meta->wb_param.gain_r, meta->wb_param.gain_g,
                     meta->wb_param.gain_b, meta->prot.dm_t1_tuning_enable,
                     meta->prot.drzh2n_t1_tuning_enable,
                     meta->prot.drzh2n_t2_tuning_enable,
                     meta->prot.drzh2n_t3_tuning_enable,
                     meta->prot.drzh2n_t4_tuning_enable,
                     meta->prot.drzh2n_t5_tuning_enable,
                     meta->prot.drzh2n_t6_tuning_enable,
                     meta->prot.ggm_t1_tuning_enable,
                     meta->prot.bpc_t1_enable, meta->prot.c2g_t1_enable,
                     meta->prot.ccm_t1_enable, meta->prot.hlr_t1_enable,
                     meta->prot.iggm_t1_tuning_enable, meta->prot.lsc_t1_enable,
                     meta->prot.ltm_t1_enable, meta->prot.obc_t1_enable,
                     meta->prot.tcy_t1_enable,
                     meta->prot.tncs_t1_tuning_enable,
                     meta->prot.rgbbin_t1_tuning_enable,
                     meta->prot.g2c_t1_enable,
                     meta->prot.dfe_t1_tuning_enable,
                     meta->prot.ndg_t1_enable);
        } else {
            META_SNPRINTF(buff_traw, sizeof(buff_traw), "[traw %d], ",
                     meta->prot.traw_tuning_enable);
        }

        if (meta->prot.dip_tuning_enable) {
            META_SNPRINTF(
                     buff_dip, sizeof(buff_dip),
                     "[dip %d], "
                     "rzh2n(%d, %d), drzs8t(%d), rec(%d), "
                     "cnr(%d), ee(%d), ndg(%d, %d, %d), "
                     "snrs(%d), snr(%d), tcy(%d), tnc(%d), tnr(%d), "
                     "hpx(%d, %d), rgbbin(%d), cgn(%d), "
                     "csmc(%d), fm(%d)",
                     meta->prot.dip_tuning_enable,
                     meta->prot.drzh2n_d1_tuning_enable,
                     meta->prot.drzh2n_d2_tuning_enable,
                     meta->prot.drzs8t_d1_tuning_enable,
                     meta->prot.rec_d1_tuning_enable,
                     meta->prot.cnr_d1_enable, meta->prot.ee_d1_enable,
                     meta->prot.ndg_d1_enable, meta->prot.ndg_d2_enable,
                     meta->prot.ndg_d3_enable, meta->prot.snrs_d1_enable,
                     meta->prot.snr_d1_enable, meta->prot.tcy_d1_enable,
                     meta->prot.tnc_d1_enable, meta->prot.tnr_d1_enable,
                     meta->prot.hpx_d1_enable, meta->prot.hpx_d2_enable,
                     meta->prot.rgbbin_d1_tuning_enable,
                     meta->prot.cgn_d1_enable, meta->prot.csmc_d1_enable,
                     meta->prot.fm_d1_tuning_enable);
        } else {
            META_SNPRINTF(
                     buff_dip, sizeof(buff_dip), "[dip %d], ",
                     meta->prot.dip_tuning_enable);
        }

        if (meta->prot.pq_dip_tuning_enable) {
            META_SNPRINTF(
                     buff_pq_dip, sizeof(buff_pq_dip),
                     "[pq-dip %d], tcc(%d, %d), "
                     "drz8t(%d, %d), urz6t(%d, %d)",
                     meta->prot.pq_dip_tuning_enable,
                     meta->prot.tcc_p1a_enable, meta->prot.tcc_p1b_enable,
                     meta->prot.drz8t_p1a_tuning_enable,
                     meta->prot.drz8t_p1b_tuning_enable,
                     meta->prot.urz6t_p1a_tuning_enable,
                     meta->prot.urz6t_p1b_tuning_enable);
        } else {
            META_SNPRINTF(
                     buff_pq_dip, sizeof(buff_pq_dip), "[pq-dip %d]",
                     meta->prot.pq_dip_tuning_enable);
        }

        META_SNPRINTF(
                 buff_rest, sizeof(buff_rest),
                 "[me %d], "
                 "[wpe (%d, %d)]",
                 meta->prot.me_e1_enable,
                 meta->prot.wpe_e1a_enable,
                 meta->prot.wpe_e1b_enable);

        strncat(buff, buff_traw, sizeof(buff_traw));
        strncat(buff, buff_dip, sizeof(buff_dip));
        strncat(buff, buff_pq_dip, sizeof(buff_pq_dip));
        strncat(buff, buff_rest, sizeof(buff_rest));

        return buff;
    }

    static void reset_top_control(mtk_cam_uapi_meta_raw_stats_cfg* meta) {
        unsigned int non_conf_enable_size =
            GET_TOP_CTRL_SIZE(mtk_cam_uapi_meta_raw_stats_cfg,
                              ae_awb_enable,
                              pde_enable);

        unsigned int conf_enable_size =
            GET_TOP_CTRL_SIZE(mtk_cam_uapi_meta_raw_stats_cfg,
                              prot.cbn_tuning_enable,
                              prot.tcy_r2_enable);

        memset(meta, 0, non_conf_enable_size);
        memset(&(meta->prot), 0, conf_enable_size);
    }

    static void reset_top_control(mtk_img_uapi_meta_raw_stats_cfg* meta) {
        unsigned int non_conf_enable_size =
            GET_TOP_CTRL_SIZE(mtk_img_uapi_meta_raw_stats_cfg,
                              wb_enable,
                              dgn_enable);

        unsigned int conf_enable_size =
            GET_TOP_CTRL_SIZE(mtk_img_uapi_meta_raw_stats_cfg,
                              prot.rgbbin_t1_tuning_enable,
                              prot.wpe_e1b_enable);

        memset(&(meta->wb_enable), 0, non_conf_enable_size);
        memset(&(meta->prot), 0, conf_enable_size);
    }
};


#endif  // AAA_AAAHAL_INCLUDE_PRIVATE_MT6878_UTILS_METABUF_UTILS_H_
