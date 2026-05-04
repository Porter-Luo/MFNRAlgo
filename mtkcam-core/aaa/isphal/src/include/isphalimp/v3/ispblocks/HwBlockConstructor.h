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

#ifndef AAA_ISPHAL_SRC_INCLUDE_ISPHALIMP_V3_ISPBLOCKS_HWBLOCKCONSTRUCTOR_H_
#define AAA_ISPHAL_SRC_INCLUDE_ISPHALIMP_V3_ISPBLOCKS_HWBLOCKCONSTRUCTOR_H_

#include <ispblocks/HwBlockTypeHelper.h>  // HwBlockTypeHelper
// meta buffer p1 & p2
#include <camsys/mtk_cam_metabuf.h>
#include <imgsys/mtk_img_metabuf.h>

namespace mtk {
namespace isphal {
namespace v1_0 {

// BPC
struct cam_bpc_r1;
struct cam_bpc_r2;
struct cam_bpc_r3;
struct cam_bpc_r1w;
struct cam_bpc_r2w;
struct cam_bpc_r3w;
struct img_bpc_t1;
/* declare normal BPC implementations */
enum { kSubModuleBPC, kSubModuleCT, kSubModulePDC, kSubModuleCntBPC };
#if EN_BPC_R1
MTK_ISPHAL_DECLARE_HWBLOCK_V4(cam_bpc_r1,
                              kSubModuleCntBPC,
                              struct mtk_cam_uapi_meta_raw_stats_cfg,
                              offsetof(mtk_cam_uapi_meta_raw_stats_cfg,
                                prot.bpc_r1),
                              sizeof(mtk_cam_uapi_regmap_raw_bpc),
                              mtk_cam_uapi_regmap_raw_bpc,
                              0,
                              0,
                              v1::dummy_reg);
#endif
#if EN_BPC_R1W
MTK_ISPHAL_DECLARE_HWBLOCK_V4(cam_bpc_r1w,
                              kSubModuleCntBPC,
                              struct mtk_cam_uapi_meta_raw_stats_w_cfg,
                              offsetof(mtk_cam_uapi_meta_raw_stats_w_cfg,
                                prot.bpc_r1),
                              sizeof(mtk_cam_uapi_regmap_raw_bpc),
                              mtk_cam_uapi_regmap_raw_bpc,
                              0,
                              0,
                              v1::dummy_reg);
#endif
#if EN_BPC_R2
MTK_ISPHAL_DECLARE_HWBLOCK_V4(cam_bpc_r2,
                              kSubModuleCntBPC,
                              struct mtk_cam_uapi_meta_raw_stats_cfg,
                              offsetof(mtk_cam_uapi_meta_raw_stats_cfg,
                                prot.bpc_r2),
                              sizeof(mtk_cam_uapi_regmap_raw_bpc),
                              mtk_cam_uapi_regmap_raw_bpc,
                              0,
                              0,
                              v1::dummy_reg);
#endif
#if EN_BPC_R2W
MTK_ISPHAL_DECLARE_HWBLOCK_V4(cam_bpc_r2w,
                              kSubModuleCntBPC,
                              struct mtk_cam_uapi_meta_raw_stats_w_cfg,
                              offsetof(mtk_cam_uapi_meta_raw_stats_w_cfg,
                                prot.bpc_r2),
                              sizeof(mtk_cam_uapi_regmap_raw_bpc),
                              mtk_cam_uapi_regmap_raw_bpc,
                              0,
                              0,
                              v1::dummy_reg);
#endif
#if EN_BPC_R3
MTK_ISPHAL_DECLARE_HWBLOCK_V4(cam_bpc_r3,
                              kSubModuleCntBPC,
                              struct mtk_cam_uapi_meta_raw_stats_cfg,
                              offsetof(mtk_cam_uapi_meta_raw_stats_cfg,
                                prot.bpc_r3),
                              sizeof(mtk_cam_uapi_regmap_raw_bpc),
                              mtk_cam_uapi_regmap_raw_bpc,
                              0,
                              0,
                              v1::dummy_reg);
#endif
#if EN_BPC_R3W
MTK_ISPHAL_DECLARE_HWBLOCK_V4(cam_bpc_r3w,
                              kSubModuleCntBPC,
                              struct mtk_cam_uapi_meta_raw_stats_w_cfg,
                              offsetof(mtk_cam_uapi_meta_raw_stats_w_cfg,
                                prot.bpc_r3),
                              sizeof(mtk_cam_uapi_regmap_raw_bpc),
                              mtk_cam_uapi_regmap_raw_bpc,
                              0,
                              0,
                              v1::dummy_reg);
#endif
#if EN_BPC_T1
MTK_ISPHAL_DECLARE_HWBLOCK_V4(img_bpc_t1,
                              kSubModuleCntBPC,
                              struct mtk_img_uapi_meta_raw_stats_cfg,
                              offsetof(mtk_img_uapi_meta_raw_stats_cfg,
                                prot.bpc_t1),
                              sizeof(mtk_img_uapi_regmap_raw_bpc),
                              mtk_img_uapi_regmap_raw_bpc,
                              0,
                              0,
                              v1::dummy_reg);
#endif

// AKS
/* register fields for independent but same modules */
struct img_aks_d1;
enum { kSubModuleAKS, kSubModuleCntAKS };
/* declare normal AKS implementations */
#if EN_AKS_D1
MTK_ISPHAL_DECLARE_HWBLOCK_V4(img_aks_d1,
                              kSubModuleCntAKS,
                              struct mtk_img_uapi_meta_raw_stats_cfg,
                              offsetof(mtk_img_uapi_meta_raw_stats_cfg,
                                prot.aks_d1),
                              sizeof(mtk_img_uapi_regmap_raw_aks),
                              mtk_img_uapi_regmap_raw_aks,
                              0,
                              0,
                              v1::dummy_reg);
#endif

// C2G
/* register fields for independent but same modules */
struct img_c2g_t1;
enum { kSubModuleC2G, kSubModuleCntC2G };
/* declare normal C2G implementations */
#if EN_C2G_T1
MTK_ISPHAL_DECLARE_HWBLOCK_V4(img_c2g_t1,
                              kSubModuleCntC2G,
                              struct mtk_img_uapi_meta_raw_stats_cfg,
                              offsetof(mtk_img_uapi_meta_raw_stats_cfg,
                                prot.c2g_t1),
                              sizeof(mtk_img_uapi_regmap_raw_c2g),
                              mtk_img_uapi_regmap_raw_c2g,
                              0,
                              0,
                              v1::dummy_reg);
#endif

// DGN
/* register fields for independent but same modules */
struct cam_dgn_r1;
struct cam_dgn_r1w;
struct img_dgn_t1;
enum { kSubModuleDGN, kSubModuleCntDGN };
/* declare normal DGN implementations */
#if EN_DGN_R1
MTK_ISPHAL_DECLARE_HWBLOCK_V4(cam_dgn_r1,
                              kSubModuleCntDGN,
                              struct mtk_cam_uapi_meta_raw_stats_cfg,
                              0,
                              0,
                              v1::dummy_reg,
                              offsetof(mtk_cam_uapi_meta_raw_stats_cfg,
                                dgn_param),
                              sizeof(mtk_cam_uapi_dgn_param),
                              mtk_cam_uapi_dgn_param);
#endif
#if EN_DGN_R1W
MTK_ISPHAL_DECLARE_HWBLOCK_V4(cam_dgn_r1w,
                              kSubModuleCntDGN,
                              struct mtk_cam_uapi_meta_raw_stats_w_cfg,
                              0,
                              0,
                              v1::dummy_reg,
                              offsetof(mtk_cam_uapi_meta_raw_stats_w_cfg,
                                dgn_param),
                              sizeof(mtk_cam_uapi_dgn_param),
                              mtk_cam_uapi_dgn_param);
#endif
#if EN_DGN_T1
MTK_ISPHAL_DECLARE_HWBLOCK_V4(img_dgn_t1,
                              kSubModuleCntDGN,
                              struct mtk_img_uapi_meta_raw_stats_cfg,
                              offsetof(mtk_img_uapi_meta_raw_stats_cfg,
                                prot.dgn_t1),
                              sizeof(mtk_img_uapi_regmap_raw_dgn),
                              mtk_img_uapi_regmap_raw_dgn,
                              offsetof(mtk_img_uapi_meta_raw_stats_cfg,
                                dgn_param),
                              sizeof(mtk_img_uapi_dgn_param),
                              mtk_img_uapi_dgn_param);
#endif

// CAC
/* register fields for independent but same modules */
struct cam_cac_r1;
struct img_cac_t1;
enum { kSubModuleCAC, kSubModuleCntCAC };
/* declare normal CAC implementations */
#if EN_CAC_R1
MTK_ISPHAL_DECLARE_HWBLOCK_V4(cam_cac_r1,
                              kSubModuleCntCAC,
                              struct mtk_cam_uapi_meta_raw_stats_cfg,
                              offsetof(mtk_cam_uapi_meta_raw_stats_cfg,
                                prot.cac_r1),
                              sizeof(mtk_cam_uapi_regmap_raw_cac),
                              mtk_cam_uapi_regmap_raw_cac,
                              offsetof(mtk_cam_uapi_meta_raw_stats_cfg,
                                prot.cac_param),
                              sizeof(mtk_cam_uapi_cac_param_prot),
                              mtk_cam_uapi_cac_param_prot);
#endif
#if EN_CAC_T1
MTK_ISPHAL_DECLARE_HWBLOCK_V4(img_cac_t1,
                              kSubModuleCntCAC,
                              struct mtk_img_uapi_meta_raw_stats_cfg,
                              offsetof(mtk_img_uapi_meta_raw_stats_cfg,
                                prot.cac_t1),
                              sizeof(mtk_img_uapi_regmap_raw_cac),
                              mtk_img_uapi_regmap_raw_cac,
                              offsetof(mtk_img_uapi_meta_raw_stats_cfg,
                                prot.cac_param),
                              sizeof(mtk_img_uapi_cac_param_prot),
                              mtk_img_uapi_cac_param_prot);
#endif

// CCM
/* register fields for independent but same modules */
struct cam_ccm_r1;
struct cam_ccm_r2;
struct cam_ccm_r3;
struct cam_ccm_r3w;
struct img_ccm_t1;
enum { kSubModuleCCM, kSubModuleCntCCM };
/* declare normal CCM implementations */
#if EN_CCM_R1
MTK_ISPHAL_DECLARE_HWBLOCK_V4(cam_ccm_r1,
                              kSubModuleCntCCM,
                              struct mtk_cam_uapi_meta_raw_stats_cfg,
                              offsetof(mtk_cam_uapi_meta_raw_stats_cfg,
                                       prot.ccm_r1),
                              sizeof(mtk_cam_uapi_regmap_raw_ccm),
                              mtk_cam_uapi_regmap_raw_ccm,
                              offsetof(mtk_cam_uapi_meta_raw_stats_cfg,
                                       prot.ccm_r1_param),
                              sizeof(mtk_cam_uapi_ccm_param_prot),
                              mtk_cam_uapi_ccm_param_prot);
#endif
#if EN_CCM_R2
MTK_ISPHAL_DECLARE_HWBLOCK_V4(cam_ccm_r2,
                              kSubModuleCntCCM,
                              struct mtk_cam_uapi_meta_raw_stats_cfg,
                              offsetof(mtk_cam_uapi_meta_raw_stats_cfg,
                                       prot.ccm_r2),
                              sizeof(mtk_cam_uapi_regmap_raw_ccm),
                              mtk_cam_uapi_regmap_raw_ccm,
                              offsetof(mtk_cam_uapi_meta_raw_stats_cfg,
                                       prot.ccm_r2_param),
                              sizeof(mtk_cam_uapi_ccm_param_prot),
                              mtk_cam_uapi_ccm_param_prot);
#endif
#if EN_CCM_R3
MTK_ISPHAL_DECLARE_HWBLOCK_V4(cam_ccm_r3,
                              kSubModuleCntCCM,
                              struct mtk_cam_uapi_meta_raw_stats_cfg,
                              offsetof(mtk_cam_uapi_meta_raw_stats_cfg,
                                       prot.ccm_r3),
                              sizeof(mtk_cam_uapi_regmap_raw_ccm),
                              mtk_cam_uapi_regmap_raw_ccm,
                              offsetof(mtk_cam_uapi_meta_raw_stats_cfg,
                                       prot.ccm_r3_param),
                              sizeof(mtk_cam_uapi_ccm_param_prot),
                              mtk_cam_uapi_ccm_param_prot);
#endif
#if EN_CCM_R3W
MTK_ISPHAL_DECLARE_HWBLOCK_V4(cam_ccm_r3w,
                              kSubModuleCntCCM,
                              struct mtk_cam_uapi_meta_raw_stats_w_cfg,
                              offsetof(mtk_cam_uapi_meta_raw_stats_w_cfg,
                                       prot.ccm_r3),
                              sizeof(mtk_cam_uapi_regmap_raw_ccm),
                              mtk_cam_uapi_regmap_raw_ccm,
                              offsetof(mtk_cam_uapi_meta_raw_stats_w_cfg,
                                       prot.ccm_r3_param),
                              sizeof(mtk_cam_uapi_ccm_param_prot),
                              mtk_cam_uapi_ccm_param_prot);
#endif
#if EN_CCM_T1
MTK_ISPHAL_DECLARE_HWBLOCK_V4(img_ccm_t1,
                              kSubModuleCntCCM,
                              struct mtk_img_uapi_meta_raw_stats_cfg,
                              offsetof(mtk_img_uapi_meta_raw_stats_cfg,
                                       prot.ccm_t1),
                              sizeof(mtk_img_uapi_regmap_raw_ccm),
                              mtk_img_uapi_regmap_raw_ccm,
                              offsetof(mtk_img_uapi_meta_raw_stats_cfg,
                                       prot.ccm_t1_param),
                              sizeof(mtk_cam_uapi_ccm_param_prot),
                              mtk_cam_uapi_ccm_param_prot);
#endif

// CNR
/* register fields for independent but same modules */
struct img_cnr_d1;
enum { kSubModuleCNR, kSubModuleABF, kSubModuleBOK, kSubModuleCntCNR };
/* declare normal CNR implementations */
#if EN_CNR_D1
MTK_ISPHAL_DECLARE_HWBLOCK_V4(img_cnr_d1,
                              kSubModuleCntCNR,
                              struct mtk_img_uapi_meta_raw_stats_cfg,
                              offsetof(mtk_img_uapi_meta_raw_stats_cfg,
                                prot.cnr_d1),
                              sizeof(mtk_img_uapi_regmap_raw_cnr),
                              mtk_img_uapi_regmap_raw_cnr,
                              offsetof(mtk_img_uapi_meta_raw_stats_cfg,
                                prot.cnr_d1_param),
                              sizeof(mtk_img_uapi_cnr_param_prot),
                              mtk_img_uapi_cnr_param_prot);
#endif

// CSMC
/* register fields for independent but same modules */
struct img_csmc_d1;
enum { kSubModuleCSMC, kSubModuleCntCSMC };
/* declare normal CNR implementations */
#if EN_CSMC_D1
MTK_ISPHAL_DECLARE_HWBLOCK_V4(img_csmc_d1,
                              kSubModuleCntCSMC,
                              struct mtk_img_uapi_meta_raw_stats_cfg,
                              offsetof(mtk_img_uapi_meta_raw_stats_cfg,
                                prot.csmc_d1),
                              sizeof(mtk_img_uapi_regmap_raw_csmc),
                              mtk_img_uapi_regmap_raw_csmc,
                              0,
                              0,
                              v1::dummy_reg);
#endif

// CSMCS
/* register fields for independent but same modules */
struct img_csmcs_d1;
enum { kSubModuleCSMCS, kSubModuleCntCSMCS };
/* declare normal CNR implementations */
#if EN_CSMCS_D1
MTK_ISPHAL_DECLARE_HWBLOCK_V4(img_csmcs_d1,
                              kSubModuleCntCSMCS,
                              struct mtk_img_uapi_meta_raw_stats_cfg,
                              offsetof(mtk_img_uapi_meta_raw_stats_cfg,
                                prot.csmcs_d1),
                              sizeof(mtk_img_uapi_regmap_raw_csmcs),
                              mtk_img_uapi_regmap_raw_csmcs,
                              0,
                              0,
                              v1::dummy_reg);
#endif

// DM
/* register fields for independent but same modules */
struct cam_dm_r1;
struct cam_dm_r1w;
struct img_dm_t1;
enum { kSubModuleDM, kSubModuleCntDM };
/* declare normal DM implementations */
#if EN_DM_R1
MTK_ISPHAL_DECLARE_HWBLOCK_V4(cam_dm_r1,
                              kSubModuleCntDM,
                              struct mtk_cam_uapi_meta_raw_stats_cfg,
                              offsetof(mtk_cam_uapi_meta_raw_stats_cfg,
                                prot.dm_r1),
                              sizeof(mtk_cam_uapi_regmap_raw_dm),
                              mtk_cam_uapi_regmap_raw_dm,
                              0,
                              0,
                              v1::dummy_reg);
#endif
#if EN_DM_T1
MTK_ISPHAL_DECLARE_HWBLOCK_V4(img_dm_t1,
                              kSubModuleCntDM,
                              struct mtk_img_uapi_meta_raw_stats_cfg,
                              offsetof(mtk_img_uapi_meta_raw_stats_cfg,
                                prot.dm_t1),
                              sizeof(mtk_img_uapi_regmap_raw_dm),
                              mtk_img_uapi_regmap_raw_dm,
                              0,
                              0,
                              v1::dummy_reg);
#endif
#if EN_DM_R1W
MTK_ISPHAL_DECLARE_HWBLOCK_V4(cam_dm_r1w,
                              kSubModuleCntDM,
                              struct mtk_cam_uapi_meta_raw_stats_w_cfg,
                              offsetof(mtk_cam_uapi_meta_raw_stats_w_cfg,
                                prot.dm_r1),
                              sizeof(mtk_cam_uapi_regmap_raw_dm),
                              mtk_cam_uapi_regmap_raw_dm,
                              0,
                              0,
                              v1::dummy_reg);
#endif


// DRZ8T
/* register fields for independent but same modules */
struct img_drz8t_p1a;
struct img_drz8t_p1b;
enum { kSubModuleDRZ8T, kSubModuleCntDRZ8T };
/* declare normal DRZ8T implementations */
#if EN_DRZ8T_P1A
MTK_ISPHAL_DECLARE_HWBLOCK_V4(img_drz8t_p1a,
                              kSubModuleCntDRZ8T,
                              struct mtk_img_uapi_meta_raw_stats_cfg,
                              offsetof(mtk_img_uapi_meta_raw_stats_cfg,
                                prot.drz8t_p1a),
                              sizeof(mtk_img_uapi_regmap_raw_drz8t),
                              mtk_img_uapi_regmap_raw_drz8t,
                              offsetof(mtk_img_uapi_meta_raw_stats_cfg,
                                prot.drz8t_p1a_param),
                              sizeof(mtk_img_uapi_drz8t_param_prot),
                              mtk_img_uapi_drz8t_param_prot);
#endif
#if EN_DRZ8T_P1B
MTK_ISPHAL_DECLARE_HWBLOCK_V4(img_drz8t_p1b,
                              kSubModuleCntDRZ8T,
                              struct mtk_img_uapi_meta_raw_stats_cfg,
                              offsetof(mtk_img_uapi_meta_raw_stats_cfg,
                                prot.drz8t_p1b),
                              sizeof(mtk_img_uapi_regmap_raw_drz8t),
                              mtk_img_uapi_regmap_raw_drz8t,
                              offsetof(mtk_img_uapi_meta_raw_stats_cfg,
                                prot.drz8t_p1b_param),
                              sizeof(mtk_img_uapi_drz8t_param_prot),
                              mtk_img_uapi_drz8t_param_prot);
#endif


// DRZF2N
/* register fields for independent but same modules */
struct img_drzf2n_t1;
enum { kSubModuleDRZF2N, kSubModuleCntDRZF2N };
/* declare normal DRZF2N implementations */
#if EN_DRZF2N_T1
MTK_ISPHAL_DECLARE_HWBLOCK_V4(img_drzf2n_t1,
                              kSubModuleCntDRZF2N,
                              struct mtk_img_uapi_meta_raw_stats_cfg,
                              offsetof(mtk_img_uapi_meta_raw_stats_cfg,
                                prot.drzf2n_t1),
                              sizeof(mtk_img_uapi_regmap_raw_drzf2n),
                              mtk_img_uapi_regmap_raw_drzf2n,
                              offsetof(mtk_img_uapi_meta_raw_stats_cfg,
                                prot.drzf2n_t1_param),
                              sizeof(mtk_img_uapi_drzf2n_param_prot),
                              mtk_img_uapi_drzf2n_param_prot);
#endif


// DRZH2N
/* register fields for independent but same modules */
struct cam_drzh2n_r1;
struct cam_drzh2n_r2;
struct cam_drzh2n_r3;
struct cam_drzh2n_r4;
struct cam_drzh2n_r5;
struct cam_drzh2n_r6;
struct cam_drzh2n_r7;
struct cam_drzh2n_r8;
struct cam_drzh2n_r11;
struct cam_drzh2n_r12;
struct img_drzh2n_d1;
struct img_drzh2n_d2;
struct img_drzh2n_t1;
struct img_drzh2n_t2;
struct img_drzh2n_t3;
struct img_drzh2n_t4;
struct img_drzh2n_t5;
struct img_drzh2n_t6;
struct img_drzh2n_t7;
struct img_drzh2n_t8;
struct img_drzh2n_t9;
enum { kSubModuleDRZH2N, kSubModuleCntDRZH2N };
/* declare normal DRZH2N implementations */
#if EN_DRZH2N_R1
MTK_ISPHAL_DECLARE_HWBLOCK_V4(cam_drzh2n_r1,
                              kSubModuleCntDRZH2N,
                              struct mtk_cam_uapi_meta_raw_stats_cfg,
                              0,
                              0,
                              v1::dummy_reg,
                              offsetof(mtk_cam_uapi_meta_raw_stats_cfg,
                                prot.drzh2n_r1_param),
                              sizeof(mtk_cam_uapi_drzh2n_param_prot),
                              mtk_cam_uapi_drzh2n_param_prot);
#endif
#if EN_DRZH2N_R2
MTK_ISPHAL_DECLARE_HWBLOCK_V4(cam_drzh2n_r2,
                              kSubModuleCntDRZH2N,
                              struct mtk_cam_uapi_meta_raw_stats_cfg,
                              0,
                              0,
                              v1::dummy_reg,
                              offsetof(mtk_cam_uapi_meta_raw_stats_cfg,
                                prot.drzh2n_r2_param),
                              sizeof(mtk_cam_uapi_drzh2n_param_prot),
                              mtk_cam_uapi_drzh2n_param_prot);
#endif
#if EN_DRZH2N_R3
MTK_ISPHAL_DECLARE_HWBLOCK_V4(cam_drzh2n_r3,
                              kSubModuleCntDRZH2N,
                              struct mtk_cam_uapi_meta_raw_stats_cfg,
                              0,
                              0,
                              v1::dummy_reg,
                              offsetof(mtk_cam_uapi_meta_raw_stats_cfg,
                                prot.drzh2n_r3_param),
                              sizeof(mtk_cam_uapi_drzh2n_param_prot),
                              mtk_cam_uapi_drzh2n_param_prot);
#endif
#if EN_DRZH2N_R4
MTK_ISPHAL_DECLARE_HWBLOCK_V4(cam_drzh2n_r4,
                              kSubModuleCntDRZH2N,
                              struct mtk_cam_uapi_meta_raw_stats_cfg,
                              0,
                              0,
                              v1::dummy_reg,
                              offsetof(mtk_cam_uapi_meta_raw_stats_cfg,
                                prot.drzh2n_r4_param),
                              sizeof(mtk_cam_uapi_drzh2n_param_prot),
                              mtk_cam_uapi_drzh2n_param_prot);
#endif
#if EN_DRZH2N_R5
MTK_ISPHAL_DECLARE_HWBLOCK_V4(cam_drzh2n_r5,
                              kSubModuleCntDRZH2N,
                              struct mtk_cam_uapi_meta_raw_stats_cfg,
                              0,
                              0,
                              v1::dummy_reg,
                              offsetof(mtk_cam_uapi_meta_raw_stats_cfg,
                                prot.drzh2n_r5_param),
                              sizeof(mtk_cam_uapi_drzh2n_param_prot),
                              mtk_cam_uapi_drzh2n_param_prot);
#endif
#if EN_DRZH2N_R6
MTK_ISPHAL_DECLARE_HWBLOCK_V4(cam_drzh2n_r6,
                              kSubModuleCntDRZH2N,
                              struct mtk_cam_uapi_meta_raw_stats_cfg,
                              0,
                              0,
                              v1::dummy_reg,
                              offsetof(mtk_cam_uapi_meta_raw_stats_cfg,
                                prot.drzh2n_r6_param),
                              sizeof(mtk_cam_uapi_drzh2n_param_prot),
                              mtk_cam_uapi_drzh2n_param_prot);
#endif
#if EN_DRZH2N_R7
MTK_ISPHAL_DECLARE_HWBLOCK_V4(cam_drzh2n_r7,
                              kSubModuleCntDRZH2N,
                              struct mtk_cam_uapi_meta_raw_stats_cfg,
                              0,
                              0,
                              v1::dummy_reg,
                              offsetof(mtk_cam_uapi_meta_raw_stats_cfg,
                                prot.drzh2n_r7_param),
                              sizeof(mtk_cam_uapi_drzh2n_param_prot),
                              mtk_cam_uapi_drzh2n_param_prot);
#endif
#if EN_DRZH2N_R8
MTK_ISPHAL_DECLARE_HWBLOCK_V4(cam_drzh2n_r8,
                              kSubModuleCntDRZH2N,
                              struct mtk_cam_uapi_meta_raw_stats_cfg,
                              0,
                              0,
                              v1::dummy_reg,
                              offsetof(mtk_cam_uapi_meta_raw_stats_cfg,
                                prot.drzh2n_r8_param),
                              sizeof(mtk_cam_uapi_drzh2n_param_prot),
                              mtk_cam_uapi_drzh2n_param_prot);
#endif
#if EN_DRZH2N_R11
MTK_ISPHAL_DECLARE_HWBLOCK_V4(cam_drzh2n_r11,
                              kSubModuleCntDRZH2N,
                              struct mtk_cam_uapi_meta_raw_stats_cfg,
                              0,
                              0,
                              v1::dummy_reg,
                              offsetof(mtk_cam_uapi_meta_raw_stats_cfg,
                                prot.drzh2n_r11_param),
                              sizeof(mtk_cam_uapi_drzh2n_param_prot),
                              mtk_cam_uapi_drzh2n_param_prot);
#endif
#if EN_DRZH2N_R12
MTK_ISPHAL_DECLARE_HWBLOCK_V4(cam_drzh2n_r12,
                              kSubModuleCntDRZH2N,
                              struct mtk_cam_uapi_meta_raw_stats_cfg,
                              0,
                              0,
                              v1::dummy_reg,
                              offsetof(mtk_cam_uapi_meta_raw_stats_cfg,
                                prot.drzh2n_r12_param),
                              sizeof(mtk_cam_uapi_drzh2n_param_prot),
                              mtk_cam_uapi_drzh2n_param_prot);
#endif
#if EN_DRZH2N_D1
MTK_ISPHAL_DECLARE_HWBLOCK_V4(img_drzh2n_d1,
                              kSubModuleCntDRZH2N,
                              struct mtk_img_uapi_meta_raw_stats_cfg,
                              offsetof(mtk_img_uapi_meta_raw_stats_cfg,
                                prot.drzh2n_d1),
                              sizeof(mtk_img_uapi_regmap_raw_drzh2n),
                              mtk_img_uapi_regmap_raw_drzh2n,
                              offsetof(mtk_img_uapi_meta_raw_stats_cfg,
                                prot.drzh2n_d1_param),
                              sizeof(mtk_img_uapi_drzh2n_param_prot),
                              mtk_img_uapi_drzh2n_param_prot);
#endif
#if EN_DRZH2N_D2
MTK_ISPHAL_DECLARE_HWBLOCK_V4(img_drzh2n_d2,
                              kSubModuleCntDRZH2N,
                              struct mtk_img_uapi_meta_raw_stats_cfg,
                              offsetof(mtk_img_uapi_meta_raw_stats_cfg,
                                prot.drzh2n_d2),
                              sizeof(mtk_img_uapi_regmap_raw_drzh2n),
                              mtk_img_uapi_regmap_raw_drzh2n,
                              offsetof(mtk_img_uapi_meta_raw_stats_cfg,
                                prot.drzh2n_d2_param),
                              sizeof(mtk_img_uapi_drzh2n_param_prot),
                              mtk_img_uapi_drzh2n_param_prot);
#endif
#if EN_DRZH2N_T1
MTK_ISPHAL_DECLARE_HWBLOCK_V4(img_drzh2n_t1,
                              kSubModuleCntDRZH2N,
                              struct mtk_img_uapi_meta_raw_stats_cfg,
                              offsetof(mtk_img_uapi_meta_raw_stats_cfg,
                                prot.drzh2n_t1),
                              sizeof(mtk_img_uapi_regmap_raw_drzh2n),
                              mtk_img_uapi_regmap_raw_drzh2n,
                              offsetof(mtk_img_uapi_meta_raw_stats_cfg,
                                prot.drzh2n_t1_param),
                              sizeof(mtk_img_uapi_drzh2n_param_prot),
                              mtk_img_uapi_drzh2n_param_prot);
#endif
#if EN_DRZH2N_T2
MTK_ISPHAL_DECLARE_HWBLOCK_V4(img_drzh2n_t2,
                              kSubModuleCntDRZH2N,
                              struct mtk_img_uapi_meta_raw_stats_cfg,
                              offsetof(mtk_img_uapi_meta_raw_stats_cfg,
                                prot.drzh2n_t2),
                              sizeof(mtk_img_uapi_regmap_raw_drzh2n),
                              mtk_img_uapi_regmap_raw_drzh2n,
                              offsetof(mtk_img_uapi_meta_raw_stats_cfg,
                                prot.drzh2n_t2_param),
                              sizeof(mtk_img_uapi_drzh2n_param_prot),
                              mtk_img_uapi_drzh2n_param_prot);
#endif
#if EN_DRZH2N_T3
MTK_ISPHAL_DECLARE_HWBLOCK_V4(img_drzh2n_t3,
                              kSubModuleCntDRZH2N,
                              struct mtk_img_uapi_meta_raw_stats_cfg,
                              offsetof(mtk_img_uapi_meta_raw_stats_cfg,
                                prot.drzh2n_t3),
                              sizeof(mtk_img_uapi_regmap_raw_drzh2n),
                              mtk_img_uapi_regmap_raw_drzh2n,
                              offsetof(mtk_img_uapi_meta_raw_stats_cfg,
                                prot.drzh2n_t3_param),
                              sizeof(mtk_img_uapi_drzh2n_param_prot),
                              mtk_img_uapi_drzh2n_param_prot);
#endif
#if EN_DRZH2N_T4
MTK_ISPHAL_DECLARE_HWBLOCK_V4(img_drzh2n_t4,
                              kSubModuleCntDRZH2N,
                              struct mtk_img_uapi_meta_raw_stats_cfg,
                              offsetof(mtk_img_uapi_meta_raw_stats_cfg,
                                prot.drzh2n_t4),
                              sizeof(mtk_img_uapi_regmap_raw_drzh2n),
                              mtk_img_uapi_regmap_raw_drzh2n,
                              offsetof(mtk_img_uapi_meta_raw_stats_cfg,
                                prot.drzh2n_t4_param),
                              sizeof(mtk_img_uapi_drzh2n_param_prot),
                              mtk_img_uapi_drzh2n_param_prot);
#endif
#if EN_DRZH2N_T5
MTK_ISPHAL_DECLARE_HWBLOCK_V4(img_drzh2n_t5,
                              kSubModuleCntDRZH2N,
                              struct mtk_img_uapi_meta_raw_stats_cfg,
                              offsetof(mtk_img_uapi_meta_raw_stats_cfg,
                                prot.drzh2n_t5),
                              sizeof(mtk_img_uapi_regmap_raw_drzh2n),
                              mtk_img_uapi_regmap_raw_drzh2n,
                              offsetof(mtk_img_uapi_meta_raw_stats_cfg,
                                prot.drzh2n_t5_param),
                              sizeof(mtk_img_uapi_drzh2n_param_prot),
                              mtk_img_uapi_drzh2n_param_prot);
#endif
#if EN_DRZH2N_T6
MTK_ISPHAL_DECLARE_HWBLOCK_V4(img_drzh2n_t6,
                              kSubModuleCntDRZH2N,
                              struct mtk_img_uapi_meta_raw_stats_cfg,
                              offsetof(mtk_img_uapi_meta_raw_stats_cfg,
                                prot.drzh2n_t6),
                              sizeof(mtk_img_uapi_regmap_raw_drzh2n),
                              mtk_img_uapi_regmap_raw_drzh2n,
                              offsetof(mtk_img_uapi_meta_raw_stats_cfg,
                                prot.drzh2n_t6_param),
                              sizeof(mtk_img_uapi_drzh2n_param_prot),
                              mtk_img_uapi_drzh2n_param_prot);
#endif
#if EN_DRZH2N_T7
MTK_ISPHAL_DECLARE_HWBLOCK_V4(img_drzh2n_t7,
                              kSubModuleCntDRZH2N,
                              struct mtk_img_uapi_meta_raw_stats_cfg,
                              offsetof(mtk_img_uapi_meta_raw_stats_cfg,
                                prot.drzh2n_t7),
                              sizeof(mtk_img_uapi_regmap_raw_drzh2n),
                              mtk_img_uapi_regmap_raw_drzh2n,
                              offsetof(mtk_img_uapi_meta_raw_stats_cfg,
                                prot.drzh2n_t7_param),
                              sizeof(mtk_img_uapi_drzh2n_param_prot),
                              mtk_img_uapi_drzh2n_param_prot);
#endif
#if EN_DRZH2N_T8
MTK_ISPHAL_DECLARE_HWBLOCK_V4(img_drzh2n_t8,
                              kSubModuleCntDRZH2N,
                              struct mtk_img_uapi_meta_raw_stats_cfg,
                              offsetof(mtk_img_uapi_meta_raw_stats_cfg,
                                prot.drzh2n_t8),
                              sizeof(mtk_img_uapi_regmap_raw_drzh2n),
                              mtk_img_uapi_regmap_raw_drzh2n,
                              offsetof(mtk_img_uapi_meta_raw_stats_cfg,
                                prot.drzh2n_t8_param),
                              sizeof(mtk_img_uapi_drzh2n_param_prot),
                              mtk_img_uapi_drzh2n_param_prot);
#endif
#if EN_DRZH2N_T9
MTK_ISPHAL_DECLARE_HWBLOCK_V4(img_drzh2n_t9,
                              kSubModuleCntDRZH2N,
                              struct mtk_img_uapi_meta_raw_stats_cfg,
                              offsetof(mtk_img_uapi_meta_raw_stats_cfg,
                                prot.drzh2n_t9),
                              sizeof(mtk_img_uapi_regmap_raw_drzh2n),
                              mtk_img_uapi_regmap_raw_drzh2n,
                              offsetof(mtk_img_uapi_meta_raw_stats_cfg,
                                prot.drzh2n_t9_param),
                              sizeof(mtk_img_uapi_drzh2n_param_prot),
                              mtk_img_uapi_drzh2n_param_prot);
#endif

// DRZS4N
/* register fields for independent but same modules */
struct cam_drzs4n_r1;
struct cam_drzs4n_r3;
struct img_drzs4n_t1;
enum { kSubModuleDRZS4N, kSubModuleCntDRZS4N };
/* declare normal DRZS4N implementations */
#if EN_DRZS4N_R1
MTK_ISPHAL_DECLARE_HWBLOCK_V4(cam_drzs4n_r1,
                              kSubModuleCntDRZS4N,
                              struct mtk_cam_uapi_meta_raw_stats_cfg,
                              0,
                              0,
                              v1::dummy_reg,
                              offsetof(mtk_cam_uapi_meta_raw_stats_cfg,
                                prot.drzs4n_r1_param),
                              sizeof(mtk_cam_uapi_drzs4n_param_prot),
                              mtk_cam_uapi_drzs4n_param_prot);
#endif
#if EN_DRZS4N_R3
MTK_ISPHAL_DECLARE_HWBLOCK_V4(cam_drzs4n_r3,
                              kSubModuleCntDRZS4N,
                              struct mtk_cam_uapi_meta_raw_stats_cfg,
                              0,
                              0,
                              v1::dummy_reg,
                              offsetof(mtk_cam_uapi_meta_raw_stats_cfg,
                                prot.drzs4n_r3_param),
                              sizeof(mtk_cam_uapi_drzs4n_param_prot),
                              mtk_cam_uapi_drzs4n_param_prot);
#endif
#if EN_DRZS4N_T1
MTK_ISPHAL_DECLARE_HWBLOCK_V4(img_drzs4n_t1,
                              kSubModuleCntDRZS4N,
                              struct mtk_img_uapi_meta_raw_stats_cfg,
                              offsetof(mtk_img_uapi_meta_raw_stats_cfg,
                                prot.drzs4n_t1),
                              sizeof(mtk_img_uapi_regmap_raw_drzs4n),
                              mtk_img_uapi_regmap_raw_drzs4n,
                              offsetof(mtk_img_uapi_meta_raw_stats_cfg,
                                prot.drzs4n_t1_param),
                              sizeof(mtk_img_uapi_drzs4n_param_prot),
                              mtk_img_uapi_drzs4n_param_prot);
#endif

// DRZS8T
/* register fields for independent but same modules */
struct cam_drzs8t_r1;
struct cam_drzs8t_r2;
struct img_drzs8t_t1;
struct img_drzs8t_d1;
enum { kSubModuleDRZS8T, kSubModuleCntDRZS8T };
/* declare normal DRZS8T implementations */
#if EN_DRZS8T_R1
MTK_ISPHAL_DECLARE_HWBLOCK_V4(cam_drzs8t_r1,
                              kSubModuleCntDRZS8T,
                              struct mtk_cam_uapi_meta_raw_stats_cfg,
                              0,
                              0,
                              v1::dummy_reg,
                              offsetof(mtk_cam_uapi_meta_raw_stats_cfg,
                                prot.drzs8t_r1_param),
                              sizeof(mtk_cam_uapi_drzs8t_param_prot),
                              mtk_cam_uapi_drzs8t_param_prot);
#endif
#if EN_DRZS8T_R2
MTK_ISPHAL_DECLARE_HWBLOCK_V4(cam_drzs8t_r2,
                              kSubModuleCntDRZS8T,
                              struct mtk_cam_uapi_meta_raw_stats_cfg,
                              0,
                              0,
                              v1::dummy_reg,
                              offsetof(mtk_cam_uapi_meta_raw_stats_cfg,
                                prot.drzs8t_r2_param),
                              sizeof(mtk_cam_uapi_drzs8t_param_prot),
                              mtk_cam_uapi_drzs8t_param_prot);
#endif
#if EN_DRZS8T_T1
MTK_ISPHAL_DECLARE_HWBLOCK_V4(img_drzs8t_t1,
                              kSubModuleCntDRZS8T,
                              struct mtk_img_uapi_meta_raw_stats_cfg,
                              offsetof(mtk_img_uapi_meta_raw_stats_cfg,
                                prot.drzs8t_t1),
                              sizeof(mtk_img_uapi_regmap_raw_drzs8t),
                              mtk_img_uapi_regmap_raw_drzs8t,
                              offsetof(mtk_img_uapi_meta_raw_stats_cfg,
                                prot.drzs8t_t1_param),
                              sizeof(mtk_img_uapi_drzs8t_param_prot),
                              mtk_img_uapi_drzs8t_param_prot);
#endif
#if EN_DRZS8T_D1
MTK_ISPHAL_DECLARE_HWBLOCK_V4(img_drzs8t_d1,
                              kSubModuleCntDRZS8T,
                              struct mtk_img_uapi_meta_raw_stats_cfg,
                              offsetof(mtk_img_uapi_meta_raw_stats_cfg,
                                prot.drzs8t_d1),
                              sizeof(mtk_img_uapi_regmap_raw_drzs8t),
                              mtk_img_uapi_regmap_raw_drzs8t,
                              offsetof(mtk_img_uapi_meta_raw_stats_cfg,
                                prot.drzs8t_d1_param),
                              sizeof(mtk_img_uapi_drzs8t_param_prot),
                              mtk_img_uapi_drzs8t_param_prot);
#endif

// EE
/* register fields for independent but same modules */
struct img_ee_d1;
enum { kSubModuleEE, kSubModuleCntEE };
/* declare normal EE implementations */
#if EN_EE_D1
MTK_ISPHAL_DECLARE_HWBLOCK_V4(img_ee_d1,
                              kSubModuleCntEE,
                              struct mtk_img_uapi_meta_raw_stats_cfg,
                              offsetof(mtk_img_uapi_meta_raw_stats_cfg,
                                prot.ee_d1),
                              sizeof(mtk_img_uapi_regmap_raw_ee),
                              mtk_img_uapi_regmap_raw_ee,
                              0,
                              0,
                              v1::dummy_reg);
#endif

// FUS
/* register fields for independent but same modules */
struct cam_fus_r1;
struct cam_fus_r1w;
enum { kSubModuleFUS, kSubModuleCntFUS };
/* declare normal FUS implementations */
#if EN_FUS_R1
MTK_ISPHAL_DECLARE_HWBLOCK_V4(cam_fus_r1,
                              kSubModuleCntFUS,
                              struct mtk_cam_uapi_meta_raw_stats_cfg,
                              offsetof(mtk_cam_uapi_meta_raw_stats_cfg,
                                prot.fus_r1),
                              sizeof(mtk_cam_uapi_regmap_raw_fus),
                              mtk_cam_uapi_regmap_raw_fus,
                              offsetof(mtk_cam_uapi_meta_raw_stats_cfg,
                                prot.fus_param),
                              sizeof(mtk_cam_uapi_fus_param_prot),
                              mtk_cam_uapi_fus_param_prot);
#endif
#if EN_FUS_R1W
MTK_ISPHAL_DECLARE_HWBLOCK_V4(cam_fus_r1w,
                              kSubModuleCntFUS,
                              struct mtk_cam_uapi_meta_raw_stats_w_cfg,
                              offsetof(mtk_cam_uapi_meta_raw_stats_w_cfg,
                                prot.fus_r1),
                              sizeof(mtk_cam_uapi_regmap_raw_fus),
                              mtk_cam_uapi_regmap_raw_fus,
                              offsetof(mtk_cam_uapi_meta_raw_stats_w_cfg,
                                prot.fus_param),
                              sizeof(mtk_cam_uapi_fus_param_prot),
                              mtk_cam_uapi_fus_param_prot);
#endif

// G2C
/* register fields for independent but same modules */
struct cam_g2c_r1;
struct cam_g2c_r2;
struct cam_g2c_r3;
struct img_g2c_t1;
enum { kSubModuleG2C, kSubModuleCntG2C };
/* declare normal G2C implementations */
#if EN_G2C_R1
MTK_ISPHAL_DECLARE_HWBLOCK_V4(cam_g2c_r1,
                              kSubModuleCntG2C,
                              struct mtk_cam_uapi_meta_raw_stats_cfg,
                              offsetof(mtk_cam_uapi_meta_raw_stats_cfg,
                                prot.g2c_r1),
                              sizeof(mtk_cam_uapi_regmap_raw_g2c),
                              mtk_cam_uapi_regmap_raw_g2c,
                              0,
                              0,
                              v1::dummy_reg);
#endif
#if EN_G2C_R2
MTK_ISPHAL_DECLARE_HWBLOCK_V4(cam_g2c_r2,
                              kSubModuleCntG2C,
                              struct mtk_cam_uapi_meta_raw_stats_cfg,
                              offsetof(mtk_cam_uapi_meta_raw_stats_cfg,
                                prot.g2c_r2),
                              sizeof(mtk_cam_uapi_regmap_raw_g2c),
                              mtk_cam_uapi_regmap_raw_g2c,
                              0,
                              0,
                              v1::dummy_reg);
#endif
#if EN_G2C_R3
MTK_ISPHAL_DECLARE_HWBLOCK_V4(cam_g2c_r3,
                              kSubModuleCntG2C,
                              struct mtk_cam_uapi_meta_raw_stats_cfg,
                              offsetof(mtk_cam_uapi_meta_raw_stats_cfg,
                                prot.g2c_r3),
                              sizeof(mtk_cam_uapi_regmap_raw_g2c),
                              mtk_cam_uapi_regmap_raw_g2c,
                              0,
                              0,
                              v1::dummy_reg);
#endif
#if EN_G2C_T1
MTK_ISPHAL_DECLARE_HWBLOCK_V4(img_g2c_t1,
                              kSubModuleCntG2C,
                              struct mtk_img_uapi_meta_raw_stats_cfg,
                              offsetof(mtk_img_uapi_meta_raw_stats_cfg,
                                prot.g2c_t1),
                              sizeof(mtk_img_uapi_regmap_raw_g2c),
                              mtk_img_uapi_regmap_raw_g2c,
                              0,
                              0,
                              v1::dummy_reg);
#endif

// GGM
/* register fields for independent but same modules */
struct cam_ggm_r1;
struct cam_ggm_r2;
struct cam_ggm_r3;
struct img_ggm_t1;
enum { kSubModuleGGM, kSubModuleCntGGM };
/* declare normal GGM implementations */
#if EN_GGM_R1
MTK_ISPHAL_DECLARE_HWBLOCK_V4(cam_ggm_r1,
                              kSubModuleCntGGM,
                              struct mtk_cam_uapi_meta_raw_stats_cfg,
                              offsetof(mtk_cam_uapi_meta_raw_stats_cfg,
                                       prot.ggm_r1),
                              sizeof(mtk_cam_uapi_regmap_raw_ggm),
                              mtk_cam_uapi_regmap_raw_ggm,
                              0,
                              0,
                              v1::dummy_reg);
#endif
#if EN_GGM_R2
MTK_ISPHAL_DECLARE_HWBLOCK_V4(cam_ggm_r2,
                              kSubModuleCntGGM,
                              struct mtk_cam_uapi_meta_raw_stats_cfg,
                              offsetof(mtk_cam_uapi_meta_raw_stats_cfg,
                                       prot.ggm_r2),
                              sizeof(mtk_cam_uapi_regmap_raw_ggm),
                              mtk_cam_uapi_regmap_raw_ggm,
                              0,
                              0,
                              v1::dummy_reg);
#endif
#if EN_GGM_R3
MTK_ISPHAL_DECLARE_HWBLOCK_V4(cam_ggm_r3,
                              kSubModuleCntGGM,
                              struct mtk_cam_uapi_meta_raw_stats_cfg,
                              offsetof(mtk_cam_uapi_meta_raw_stats_cfg,
                                       prot.ggm_r3),
                              sizeof(mtk_cam_uapi_regmap_raw_ggm),
                              mtk_cam_uapi_regmap_raw_ggm,
                              0,
                              0,
                              v1::dummy_reg);
#endif
#if EN_GGM_T1
MTK_ISPHAL_DECLARE_HWBLOCK_V4(img_ggm_t1,
                              kSubModuleCntGGM,
                              struct mtk_img_uapi_meta_raw_stats_cfg,
                              offsetof(mtk_img_uapi_meta_raw_stats_cfg,
                                       prot.ggm_t1),
                              sizeof(mtk_img_uapi_regmap_raw_ggm),
                              mtk_img_uapi_regmap_raw_ggm,
                              0,
                              0,
                              v1::dummy_reg);
#endif

// HLR
/* register fields for independent but same modules */
struct cam_hlr_r1;
struct cam_hlr_r1w;
struct img_hlr_t1;
enum { kSubModuleHLR, kSubModuleCntHLR };
/* declare normal HLR implementations */
#if EN_HLR_R1
MTK_ISPHAL_DECLARE_HWBLOCK_V4(cam_hlr_r1,
                              kSubModuleCntHLR,
                              struct mtk_cam_uapi_meta_raw_stats_cfg,
                              offsetof(mtk_cam_uapi_meta_raw_stats_cfg,
                                prot.hlr_r1),
                              sizeof(mtk_cam_uapi_regmap_raw_hlr),
                              mtk_cam_uapi_regmap_raw_hlr,
                              0,
                              0,
                              v1::dummy_reg);
#endif
#if EN_HLR_R1W
MTK_ISPHAL_DECLARE_HWBLOCK_V4(cam_hlr_r1w,
                              kSubModuleCntHLR,
                              struct mtk_cam_uapi_meta_raw_stats_w_cfg,
                              offsetof(mtk_cam_uapi_meta_raw_stats_w_cfg,
                                prot.hlr_r1),
                              sizeof(mtk_cam_uapi_regmap_raw_hlr),
                              mtk_cam_uapi_regmap_raw_hlr,
                              0,
                              0,
                              v1::dummy_reg);
#endif
#if EN_HLR_T1
MTK_ISPHAL_DECLARE_HWBLOCK_V4(img_hlr_t1,
                              kSubModuleCntHLR,
                              struct mtk_img_uapi_meta_raw_stats_cfg,
                              offsetof(mtk_img_uapi_meta_raw_stats_cfg,
                                prot.hlr_t1),
                              sizeof(mtk_img_uapi_regmap_raw_hlr),
                              mtk_img_uapi_regmap_raw_hlr,
                              0,
                              0,
                              v1::dummy_reg);
#endif

// RNR
/* register fields for independent but same modules */
struct cam_rnr_r1;
struct cam_rnr_r2;
struct cam_rnr_r3;
struct cam_rnr_r1w;
struct cam_rnr_r2w;
struct cam_rnr_r3w;
struct img_rnr_t1;
enum { kSubModuleRNR, kSubModuleCntRNR };
/* declare normal RNR implementations */
#if EN_RNR_R1
MTK_ISPHAL_DECLARE_HWBLOCK_V4(cam_rnr_r1,
                              kSubModuleCntRNR,
                              struct mtk_cam_uapi_meta_raw_stats_cfg,
                              offsetof(mtk_cam_uapi_meta_raw_stats_cfg,
                                       prot.rnr_r1),
                              sizeof(mtk_cam_uapi_regmap_raw_rnr),
                              mtk_cam_uapi_regmap_raw_rnr,
                              offsetof(mtk_cam_uapi_meta_raw_stats_cfg,
                                prot.rnr_r1_param),
                              sizeof(mtk_cam_uapi_rnr_param_prot),
                              mtk_cam_uapi_rnr_param_prot);
#endif
#if EN_RNR_R1W
MTK_ISPHAL_DECLARE_HWBLOCK_V4(cam_rnr_r1w,
                              kSubModuleCntRNR,
                              struct mtk_cam_uapi_meta_raw_stats_w_cfg,
                              offsetof(mtk_cam_uapi_meta_raw_stats_w_cfg,
                                       prot.rnr_r1),
                              sizeof(mtk_cam_uapi_regmap_raw_rnr),
                              mtk_cam_uapi_regmap_raw_rnr,
                              offsetof(mtk_cam_uapi_meta_raw_stats_w_cfg,
                                prot.rnr_r1_param),
                              sizeof(mtk_cam_uapi_rnr_param_prot),
                              mtk_cam_uapi_rnr_param_prot);
#endif
#if EN_RNR_R2
MTK_ISPHAL_DECLARE_HWBLOCK_V4(cam_rnr_r2,
                              kSubModuleCntRNR,
                              struct mtk_cam_uapi_meta_raw_stats_cfg,
                              offsetof(mtk_cam_uapi_meta_raw_stats_cfg,
                                       prot.rnr_r2),
                              sizeof(mtk_cam_uapi_regmap_raw_rnr),
                              mtk_cam_uapi_regmap_raw_rnr,
                              offsetof(mtk_cam_uapi_meta_raw_stats_cfg,
                                prot.rnr_r2_param),
                              sizeof(mtk_cam_uapi_rnr_param_prot),
                              mtk_cam_uapi_rnr_param_prot);
#endif
#if EN_RNR_R2W
MTK_ISPHAL_DECLARE_HWBLOCK_V4(cam_rnr_r2w,
                              kSubModuleCntRNR,
                              struct mtk_cam_uapi_meta_raw_stats_w_cfg,
                              offsetof(mtk_cam_uapi_meta_raw_stats_w_cfg,
                                       prot.rnr_r2),
                              sizeof(mtk_cam_uapi_regmap_raw_rnr),
                              mtk_cam_uapi_regmap_raw_rnr,
                              offsetof(mtk_cam_uapi_meta_raw_stats_w_cfg,
                                prot.rnr_r2_param),
                              sizeof(mtk_cam_uapi_rnr_param_prot),
                              mtk_cam_uapi_rnr_param_prot);
#endif
#if EN_RNR_R3
MTK_ISPHAL_DECLARE_HWBLOCK_V4(cam_rnr_r3,
                              kSubModuleCntRNR,
                              struct mtk_cam_uapi_meta_raw_stats_cfg,
                              offsetof(mtk_cam_uapi_meta_raw_stats_cfg,
                                       prot.rnr_r3),
                              sizeof(mtk_cam_uapi_regmap_raw_rnr),
                              mtk_cam_uapi_regmap_raw_rnr,
                              offsetof(mtk_cam_uapi_meta_raw_stats_cfg,
                                prot.rnr_r3_param),
                              sizeof(mtk_cam_uapi_rnr_param_prot),
                              mtk_cam_uapi_rnr_param_prot);
#endif
#if EN_RNR_R3W
MTK_ISPHAL_DECLARE_HWBLOCK_V4(cam_rnr_r3w,
                              kSubModuleCntRNR,
                              struct mtk_cam_uapi_meta_raw_stats_w_cfg,
                              offsetof(mtk_cam_uapi_meta_raw_stats_w_cfg,
                                       prot.rnr_r3),
                              sizeof(mtk_cam_uapi_regmap_raw_rnr),
                              mtk_cam_uapi_regmap_raw_rnr,
                              offsetof(mtk_cam_uapi_meta_raw_stats_w_cfg,
                                prot.rnr_r3_param),
                              sizeof(mtk_cam_uapi_rnr_param_prot),
                              mtk_cam_uapi_rnr_param_prot);
#endif
#if EN_RNR_T1
MTK_ISPHAL_DECLARE_HWBLOCK_V4(img_rnr_t1,
                              kSubModuleCntRNR,
                              struct mtk_img_uapi_meta_raw_stats_cfg,
                              offsetof(mtk_img_uapi_meta_raw_stats_cfg,
                                       prot.rnr_t1),
                              sizeof(mtk_img_uapi_regmap_raw_rnr),
                              mtk_img_uapi_regmap_raw_rnr,
                              offsetof(mtk_img_uapi_meta_raw_stats_cfg,
                                prot.rnr_t1_param),
                              sizeof(mtk_img_uapi_rnr_param_prot),
                              mtk_img_uapi_rnr_param_prot);
#endif

// RGBWM
/* register fields for independent but same modules */
struct cam_rgbwm_r1;
struct img_rgbwm_t1;
enum { kSubModuleRGBWM, kSubModuleCntRGBWM };
/* declare normal RGBWM implementations */
#if EN_RGBWM_R1
MTK_ISPHAL_DECLARE_HWBLOCK_V4(cam_rgbwm_r1,
                              kSubModuleCntRGBWM,
                              struct mtk_cam_uapi_meta_raw_stats_cfg,
                              offsetof(mtk_cam_uapi_meta_raw_stats_cfg,
                                prot.rgbwm_r1),
                              sizeof(mtk_cam_uapi_regmap_raw_rgbwm),
                              mtk_cam_uapi_regmap_raw_rgbwm,
                              0,
                              0,
                              v1::dummy_reg);
#endif
#if EN_RGBWM_T1
MTK_ISPHAL_DECLARE_HWBLOCK_V4(img_rgbwm_t1,
                              kSubModuleCntRGBWM,
                              struct mtk_img_uapi_meta_raw_stats_cfg,
                              offsetof(mtk_img_uapi_meta_raw_stats_cfg,
                                prot.rgbwm_t1),
                              sizeof(mtk_img_uapi_regmap_raw_rgbwm),
                              mtk_img_uapi_regmap_raw_rgbwm,
                              0,
                              0,
                              v1::dummy_reg);
#endif

// HPX
/* register fields for independent but same modules */
struct img_hpx_d1;
struct img_hpx_d2;
enum { kSubModuleHPX, kSubModuleCntHPX };
/* declare normal HPX implementations */
#if EN_HPX_D1
MTK_ISPHAL_DECLARE_HWBLOCK_V4(img_hpx_d1,
                              kSubModuleCntHPX,
                              struct mtk_img_uapi_meta_raw_stats_cfg,
                              0,
                              0,
                              v1::dummy_reg,
                              0,
                              0,
                              v1::dummy_reg);
#endif
#if EN_HPX_D2
MTK_ISPHAL_DECLARE_HWBLOCK_V4(img_hpx_d2,
                              kSubModuleCntHPX,
                              struct mtk_img_uapi_meta_raw_stats_cfg,
                              0,
                              0,
                              v1::dummy_reg,
                              0,
                              0,
                              v1::dummy_reg);
#endif

// IGGM
/* register fields for independent but same modules */
struct img_iggm_t1;
enum { kSubModuleIGGM, kSubModuleCntIGGM };
/* declare normal IGGM implementations */
#if EN_IGGM_T1
MTK_ISPHAL_DECLARE_HWBLOCK_V4(img_iggm_t1,
                              kSubModuleCntIGGM,
                              struct mtk_img_uapi_meta_raw_stats_cfg,
                              offsetof(mtk_img_uapi_meta_raw_stats_cfg,
                                prot.iggm_t1),
                              sizeof(mtk_img_uapi_regmap_raw_iggm),
                              mtk_img_uapi_regmap_raw_iggm,
                              0,
                              0,
                              v1::dummy_reg);
#endif

// LSC
/* register fields for independent but same modules */
struct cam_lsc_r1;
struct cam_lsc_r1w;
struct img_lsc_t1;
enum { kSubModuleLSC, kSubModuleCntLSC };
/* declare normal LSC implementations */
#if EN_LSC_R1
MTK_ISPHAL_DECLARE_HWBLOCK_V4(cam_lsc_r1,
                              kSubModuleCntLSC,
                              struct mtk_cam_uapi_meta_raw_stats_cfg,
                              offsetof(mtk_cam_uapi_meta_raw_stats_cfg,
                                prot.lsc_r1),
                              sizeof(mtk_cam_uapi_regmap_raw_lsc),
                              mtk_cam_uapi_regmap_raw_lsc,
                              offsetof(mtk_cam_uapi_meta_raw_stats_cfg,
                                prot.lsc_param),
                              sizeof(mtk_cam_uapi_lsc_param_prot),
                              mtk_cam_uapi_lsc_param_prot);
#endif
#if EN_LSC_R1W
MTK_ISPHAL_DECLARE_HWBLOCK_V4(cam_lsc_r1w,
                              kSubModuleCntLSC,
                              struct mtk_cam_uapi_meta_raw_stats_w_cfg,
                              offsetof(mtk_cam_uapi_meta_raw_stats_w_cfg,
                                prot.lsc_r1),
                              sizeof(mtk_cam_uapi_regmap_raw_lsc),
                              mtk_cam_uapi_regmap_raw_lsc,
                              offsetof(mtk_cam_uapi_meta_raw_stats_w_cfg,
                                prot.lsc_param),
                              sizeof(mtk_cam_uapi_lsc_param_prot),
                              mtk_cam_uapi_lsc_param_prot);
#endif
#if EN_LSC_T1
MTK_ISPHAL_DECLARE_HWBLOCK_V4(img_lsc_t1,
                              kSubModuleCntLSC,
                              struct mtk_img_uapi_meta_raw_stats_cfg,
                              offsetof(mtk_img_uapi_meta_raw_stats_cfg,
                                prot.lsc_t1),
                              sizeof(mtk_img_uapi_regmap_raw_lsc),
                              mtk_img_uapi_regmap_raw_lsc,
                              offsetof(mtk_img_uapi_meta_raw_stats_cfg,
                                prot.lsc_param),
                              sizeof(mtk_img_uapi_lsc_param_prot),
                              mtk_img_uapi_lsc_param_prot);
#endif

// LTM
/* register fields for independent but same modules */
struct cam_ltm_r1;
struct cam_ltm_r1w;
struct img_ltm_t1;
enum { kSubModuleLTM, kSubModuleCntLTM };
/* declare normal LTM implementations */
#if EN_LTM_R1
MTK_ISPHAL_DECLARE_HWBLOCK_V4(cam_ltm_r1,
                              kSubModuleCntLTM,
                              struct mtk_cam_uapi_meta_raw_stats_cfg,
                              offsetof(mtk_cam_uapi_meta_raw_stats_cfg,
                                prot.ltm_r1),
                              sizeof(mtk_cam_uapi_regmap_raw_ltm),
                              mtk_cam_uapi_regmap_raw_ltm,
                              0,
                              0,
                              v1::dummy_reg);
#endif
#if EN_LTM_R1W
MTK_ISPHAL_DECLARE_HWBLOCK_V4(cam_ltm_r1w,
                              kSubModuleCntLTM,
                              struct mtk_cam_uapi_meta_raw_stats_w_cfg,
                              offsetof(mtk_cam_uapi_meta_raw_stats_w_cfg,
                                prot.ltm_r1),
                              sizeof(mtk_cam_uapi_regmap_raw_ltm),
                              mtk_cam_uapi_regmap_raw_ltm,
                              0,
                              0,
                              v1::dummy_reg);
#endif
#if EN_LTM_T1
MTK_ISPHAL_DECLARE_HWBLOCK_V4(img_ltm_t1,
                              kSubModuleCntLTM,
                              struct mtk_img_uapi_meta_raw_stats_cfg,
                              offsetof(mtk_img_uapi_meta_raw_stats_cfg,
                                prot.ltm_t1),
                              sizeof(mtk_img_uapi_regmap_raw_ltm),
                              mtk_img_uapi_regmap_raw_ltm,
                              0,
                              0,
                              v1::dummy_reg);
#endif

// LTMS
/* register fields for independent but same modules */
struct cam_ltms_r1;
struct cam_ltms_r1w;
struct img_ltms_t1;
enum { kSubModuleLTMS, kSubModuleCntLTMS };
/* declare normal LTMS implementations */
#if EN_LTMS_R1
MTK_ISPHAL_DECLARE_HWBLOCK_V4(cam_ltms_r1,
                              kSubModuleCntLTMS,
                              struct mtk_cam_uapi_meta_raw_stats_cfg,
                              offsetof(mtk_cam_uapi_meta_raw_stats_cfg,
                                prot.ltms_r1),
                              sizeof(mtk_cam_uapi_regmap_raw_ltms),
                              mtk_cam_uapi_regmap_raw_ltms,
                              offsetof(mtk_cam_uapi_meta_raw_stats_cfg,
                                prot.ltms_param),
                              sizeof(mtk_cam_uapi_ltms_param_prot),
                              mtk_cam_uapi_ltms_param_prot);
#endif
#if EN_LTMS_R1W
MTK_ISPHAL_DECLARE_HWBLOCK_V4(cam_ltms_r1w,
                              kSubModuleCntLTMS,
                              struct mtk_cam_uapi_meta_raw_stats_w_cfg,
                              offsetof(mtk_cam_uapi_meta_raw_stats_w_cfg,
                                prot.ltms_r1),
                              sizeof(mtk_cam_uapi_regmap_raw_ltms),
                              mtk_cam_uapi_regmap_raw_ltms,
                              offsetof(mtk_cam_uapi_meta_raw_stats_w_cfg,
                                prot.ltms_param),
                              sizeof(mtk_cam_uapi_ltms_param_prot),
                              mtk_cam_uapi_ltms_param_prot);
#endif
#if EN_LTMS_T1
MTK_ISPHAL_DECLARE_HWBLOCK_V4(img_ltms_t1,
                              kSubModuleCntLTMS,
                              struct mtk_img_uapi_meta_raw_stats_cfg,
                              offsetof(mtk_img_uapi_meta_raw_stats_cfg,
                                prot.ltms_t1),
                              sizeof(mtk_img_uapi_regmap_raw_ltms),
                              mtk_img_uapi_regmap_raw_ltms,
                              offsetof(mtk_img_uapi_meta_raw_stats_cfg,
                                prot.ltms_t1_param),
                              sizeof(mtk_img_uapi_ltms_param_prot),
                              mtk_img_uapi_ltms_param_prot);
#endif

// ME
/* register fields for independent but same modules */
struct img_me_e1;
enum { kSubModuleME, kSubModuleCntME };
/* declare normal ME implementations */
#if EN_ME_E1
MTK_ISPHAL_DECLARE_HWBLOCK_V4(img_me_e1,
                              kSubModuleCntME,
                              struct mtk_img_uapi_meta_raw_stats_cfg,
                              offsetof(mtk_img_uapi_meta_raw_stats_cfg,
                                prot.me_e1),
                              sizeof(mtk_img_uapi_regmap_raw_me),
                              mtk_img_uapi_regmap_raw_me,
                              offsetof(mtk_img_uapi_meta_raw_stats_cfg,
                                prot.me_e1_param),
                              sizeof(mtk_img_uapi_me_param_prot),
                              mtk_img_uapi_me_param_prot);
#endif

// MM
/* register fields for independent but same modules */
struct img_mm_e1;
enum { kSubModuleMM, kSubModuleCntMM };
/* declare normal ME implementations */
#if EN_MM_E1
MTK_ISPHAL_DECLARE_HWBLOCK_V4(img_mm_e1,
                              kSubModuleCntMM,
                              struct mtk_img_uapi_meta_raw_stats_cfg,
                              offsetof(mtk_img_uapi_meta_raw_stats_cfg,
                                prot.memm_e1),
                              sizeof(mtk_img_uapi_regmap_raw_memm),
                              mtk_img_uapi_regmap_raw_memm,
                              offsetof(mtk_img_uapi_meta_raw_stats_cfg,
                                prot.memm_e1_param),
                              sizeof(mtk_img_uapi_memm_param_prot),
                              mtk_img_uapi_memm_param_prot);
#endif

// MSYUV
/* register fields for independent but same modules */
struct img_msyuv_d1;
enum { kSubModuleMSYUV, kSubModuleCntMSYUV };
/* declare normal MSYUV implementations */
#if EN_MSYUV
MTK_ISPHAL_DECLARE_HWBLOCK_V4_WITH_EXIF(img_msyuv_d1,
                              kSubModuleCntMSYUV,
                              struct mtk_img_uapi_meta_raw_stats_cfg,
                              0,
                              0,
                              v1::dummy_reg,
                              0,
                              0,
                              v1::dummy_reg,
                              NSIspExifDebug::SW_MSYUV_START,
                              NSIspExifDebug::SW_MSYUV_END -
                              NSIspExifDebug::SW_MSYUV_START-1);
#endif

// NDG
/* register fields for independent but same modules */
struct img_ndg_d1;
struct img_ndg_d2;
struct img_ndg_d3;
enum { kSubModuleNDG, kSubModuleCntNDG };
/* declare normal NDG implementations */
#if EN_NDG_D1
MTK_ISPHAL_DECLARE_HWBLOCK_V4(img_ndg_d1,
                              kSubModuleCntNDG,
                              struct mtk_img_uapi_meta_raw_stats_cfg,
                              offsetof(mtk_img_uapi_meta_raw_stats_cfg,
                                prot.ndg_d1),
                              sizeof(mtk_img_uapi_regmap_raw_ndg),
                              mtk_img_uapi_regmap_raw_ndg,
                              0,
                              0,
                              v1::dummy_reg);
#endif
#if EN_NDG_D2
MTK_ISPHAL_DECLARE_HWBLOCK_V4(img_ndg_d2,
                              kSubModuleCntNDG,
                              struct mtk_img_uapi_meta_raw_stats_cfg,
                              offsetof(mtk_img_uapi_meta_raw_stats_cfg,
                                prot.ndg_d2),
                              sizeof(mtk_img_uapi_regmap_raw_ndg),
                              mtk_img_uapi_regmap_raw_ndg,
                              0,
                              0,
                              v1::dummy_reg);
#endif
#if EN_NDG_D3
MTK_ISPHAL_DECLARE_HWBLOCK_V4(img_ndg_d3,
                              kSubModuleCntNDG,
                              struct mtk_img_uapi_meta_raw_stats_cfg,
                              offsetof(mtk_img_uapi_meta_raw_stats_cfg,
                                prot.ndg_d3),
                              sizeof(mtk_img_uapi_regmap_raw_ndg),
                              mtk_img_uapi_regmap_raw_ndg,
                              0,
                              0,
                              v1::dummy_reg);
#endif

// OBC
/* register fields for independent but same modules */
struct cam_obc_r1;
struct cam_obc_r2;
struct cam_obc_r3;
struct cam_obc_r1w;
struct cam_obc_r2w;
struct cam_obc_r3w;
struct img_obc_t1;
enum { kSubModuleCntOBC_GRAY, kSubModuleCntOBC_OFST, kSubModuleCntOBC };
/* declare normal OBC implementations */
#if EN_OBC_R1
MTK_ISPHAL_DECLARE_HWBLOCK_V4(cam_obc_r1,
                              kSubModuleCntOBC,
                              struct mtk_cam_uapi_meta_raw_stats_cfg,
                              offsetof(mtk_cam_uapi_meta_raw_stats_cfg,
                                       prot.obc_r1),
                              sizeof(mtk_cam_uapi_regmap_raw_obc),
                              mtk_cam_uapi_regmap_raw_obc,
                              0,
                              0,
                              v1::dummy_reg);
#endif
#if EN_OBC_R1W
MTK_ISPHAL_DECLARE_HWBLOCK_V4(cam_obc_r1w,
                              kSubModuleCntOBC,
                              struct mtk_cam_uapi_meta_raw_stats_w_cfg,
                              offsetof(mtk_cam_uapi_meta_raw_stats_w_cfg,
                                       prot.obc_r1),
                              sizeof(mtk_cam_uapi_regmap_raw_obc),
                              mtk_cam_uapi_regmap_raw_obc,
                              0,
                              0,
                              v1::dummy_reg);
#endif
#if EN_OBC_R2
MTK_ISPHAL_DECLARE_HWBLOCK_V4(cam_obc_r2,
                              kSubModuleCntOBC,
                              struct mtk_cam_uapi_meta_raw_stats_cfg,
                              offsetof(mtk_cam_uapi_meta_raw_stats_cfg,
                                       prot.obc_r2),
                              sizeof(mtk_cam_uapi_regmap_raw_obc),
                              mtk_cam_uapi_regmap_raw_obc,
                              0,
                              0,
                              v1::dummy_reg);
#endif
#if EN_OBC_R2W
MTK_ISPHAL_DECLARE_HWBLOCK_V4(cam_obc_r2w,
                              kSubModuleCntOBC,
                              struct mtk_cam_uapi_meta_raw_stats_w_cfg,
                              offsetof(mtk_cam_uapi_meta_raw_stats_w_cfg,
                                       prot.obc_r2),
                              sizeof(mtk_cam_uapi_regmap_raw_obc),
                              mtk_cam_uapi_regmap_raw_obc,
                              0,
                              0,
                              v1::dummy_reg);
#endif
#if EN_OBC_R3
MTK_ISPHAL_DECLARE_HWBLOCK_V4(cam_obc_r3,
                              kSubModuleCntOBC,
                              struct mtk_cam_uapi_meta_raw_stats_cfg,
                              offsetof(mtk_cam_uapi_meta_raw_stats_cfg,
                                       prot.obc_r3),
                              sizeof(mtk_cam_uapi_regmap_raw_obc),
                              mtk_cam_uapi_regmap_raw_obc,
                              0,
                              0,
                              v1::dummy_reg);
#endif
#if EN_OBC_R3W
MTK_ISPHAL_DECLARE_HWBLOCK_V4(cam_obc_r3w,
                              kSubModuleCntOBC,
                              struct mtk_cam_uapi_meta_raw_stats_w_cfg,
                              offsetof(mtk_cam_uapi_meta_raw_stats_w_cfg,
                                       prot.obc_r3),
                              sizeof(mtk_cam_uapi_regmap_raw_obc),
                              mtk_cam_uapi_regmap_raw_obc,
                              0,
                              0,
                              v1::dummy_reg);
#endif
#if EN_OBC_T1
MTK_ISPHAL_DECLARE_HWBLOCK_V4(img_obc_t1,
                              kSubModuleCntOBC,
                              struct mtk_img_uapi_meta_raw_stats_cfg,
                              offsetof(mtk_img_uapi_meta_raw_stats_cfg,
                                       prot.obc_t1),
                              sizeof(mtk_img_uapi_regmap_raw_obc),
                              mtk_img_uapi_regmap_raw_obc,
                              0,
                              0,
                              v1::dummy_reg);
#endif

// OBCSYNC
/* register fields for independent but same modules */
struct cam_obcsync;
struct img_obcsync;
struct cam_obcsyncw;
enum { kSubModuleOBCSYNC, kSubModuleCntOBCSYNC };
/* declare normal OBCSYNC implementations */
#if EN_OBCSYNC
MTK_ISPHAL_DECLARE_HWBLOCK_V4(cam_obcsync,
                              kSubModuleCntOBCSYNC,
                              struct mtk_cam_uapi_meta_raw_stats_cfg,
                              0,
                              0,
                              v1::dummy_reg,
                              0,
                              0,
                              v1::dummy_reg);
MTK_ISPHAL_DECLARE_HWBLOCK_V4(img_obcsync,
                              kSubModuleCntOBCSYNC,
                              struct mtk_img_uapi_meta_raw_stats_cfg,
                              0,
                              0,
                              v1::dummy_reg,
                              0,
                              0,
                              v1::dummy_reg);
#endif
#if EN_OBCSYNCW
MTK_ISPHAL_DECLARE_HWBLOCK_V4(cam_obcsyncw,
                              kSubModuleCntOBCSYNC,
                              struct mtk_cam_uapi_meta_raw_stats_cfg,
                              0,
                              0,
                              v1::dummy_reg,
                              0,
                              0,
                              v1::dummy_reg);
#endif

// QBPC
/* register fields for independent but same modules */
struct cam_qbpc_r1;
struct img_qbpc_t1;
enum { kSubModuleQBPC, kSubModuleCntQBPC };
/* declare normal QBPC implementations */
#if EN_QBPC_R1
MTK_ISPHAL_DECLARE_HWBLOCK_V4(cam_qbpc_r1,
                              kSubModuleCntQBPC,
                              struct mtk_cam_uapi_meta_raw_stats_cfg,
                              offsetof(mtk_cam_uapi_meta_raw_stats_cfg,
                                prot.qbpc_r1),
                              sizeof(mtk_cam_uapi_regmap_raw_qbpc),
                              mtk_cam_uapi_regmap_raw_qbpc,
                              0,
                              0,
                              v1::dummy_reg);
#endif
#if EN_QBPC_T1
MTK_ISPHAL_DECLARE_HWBLOCK_V4(img_qbpc_t1,
                              kSubModuleCntQBPC,
                              struct mtk_img_uapi_meta_raw_stats_cfg,
                              offsetof(mtk_img_uapi_meta_raw_stats_cfg,
                                prot.qbpc_t1),
                              sizeof(mtk_img_uapi_regmap_raw_qbpc),
                              mtk_img_uapi_regmap_raw_qbpc,
                              0,
                              0,
                              v1::dummy_reg);
#endif

// QRM
/* register fields for independent but same modules */
struct cam_qrm_r1;
struct img_qrm_t1;
enum { kSubModuleQRM, kSubModuleCntQRM };
/* declare normal QRM implementations */
#if EN_QRM_R1
MTK_ISPHAL_DECLARE_HWBLOCK_V4(cam_qrm_r1,
                              kSubModuleCntQRM,
                              struct mtk_cam_uapi_meta_raw_stats_cfg,
                              offsetof(mtk_cam_uapi_meta_raw_stats_cfg,
                                prot.qrm_r1),
                              sizeof(mtk_cam_uapi_regmap_raw_qrm),
                              mtk_cam_uapi_regmap_raw_qrm,
                              0,
                              0,
                              v1::dummy_reg);
#endif
#if EN_QRM_T1
MTK_ISPHAL_DECLARE_HWBLOCK_V4(img_qrm_t1,
                              kSubModuleCntQRM,
                              struct mtk_img_uapi_meta_raw_stats_cfg,
                              offsetof(mtk_img_uapi_meta_raw_stats_cfg,
                                prot.qrm_t1),
                              sizeof(mtk_img_uapi_regmap_raw_qrm),
                              mtk_img_uapi_regmap_raw_qrm,
                              0,
                              0,
                              v1::dummy_reg);
#endif

// REC
/* register fields for independent but same modules */
struct img_rec_d1;
enum { kSubModuleREC, kSubModuleCntREC };
/* declare normal REC implementations */
#if EN_REC_D1
MTK_ISPHAL_DECLARE_HWBLOCK_V4(img_rec_d1,
                              kSubModuleCntREC,
                              struct mtk_img_uapi_meta_raw_stats_cfg,
                              offsetof(mtk_img_uapi_meta_raw_stats_cfg,
                                prot.rec_d1),
                              sizeof(mtk_img_uapi_regmap_raw_rec),
                              mtk_img_uapi_regmap_raw_rec,
                              0,
                              0,
                              v1::dummy_reg);
#endif

// SLK
/* register fields for independent but same modules */
struct cam_slk_r1;
struct cam_slk_r1w;
struct img_slk_t1;
struct img_slk_d1;
struct img_slk_p1;
struct img_slk_e1;
enum { kSubModuleSLK, kSubModuleCntSLK };
/* declare normal SLK implementations */
#if EN_SLK_R1
MTK_ISPHAL_DECLARE_HWBLOCK_V4(cam_slk_r1,
                              kSubModuleCntSLK,
                              struct mtk_cam_uapi_meta_raw_stats_cfg,
                              0,
                              0,
                              v1::dummy_reg,
                              offsetof(mtk_cam_uapi_meta_raw_stats_cfg,
                                prot.slk_param),
                              sizeof(mtk_cam_uapi_slk_param_prot),
                              mtk_cam_uapi_slk_param_prot);
#endif
#if EN_SLK_R1W
MTK_ISPHAL_DECLARE_HWBLOCK_V4(cam_slk_r1w,
                              kSubModuleCntSLK,
                              struct mtk_cam_uapi_meta_raw_stats_cfg,
                              0,
                              0,
                              v1::dummy_reg,
                              offsetof(mtk_cam_uapi_meta_raw_stats_w_cfg,
                                prot.slk_param),
                              sizeof(mtk_cam_uapi_slk_param_prot),
                              mtk_cam_uapi_slk_param_prot);
#endif
#if EN_SLK_T1
MTK_ISPHAL_DECLARE_HWBLOCK_V4(img_slk_t1,
                              kSubModuleCntSLK,
                              struct mtk_img_uapi_meta_raw_stats_cfg,
                              0,
                              0,
                              v1::dummy_reg,
                              offsetof(mtk_img_uapi_meta_raw_stats_cfg,
                                prot.slk_param),
                              sizeof(mtk_img_uapi_slk_param_prot),
                              mtk_img_uapi_slk_param_prot);
#endif
#if EN_SLK_D1
MTK_ISPHAL_DECLARE_HWBLOCK_V4(img_slk_d1,
                              kSubModuleCntSLK,
                              struct mtk_img_uapi_meta_raw_stats_cfg,
                              0,
                              0,
                              v1::dummy_reg,
                              offsetof(mtk_img_uapi_meta_raw_stats_cfg,
                                prot.slk_param),
                              sizeof(mtk_img_uapi_slk_param_prot),
                              mtk_img_uapi_slk_param_prot);
#endif
#if EN_SLK_P1
MTK_ISPHAL_DECLARE_HWBLOCK_V4(img_slk_p1,
                              kSubModuleCntSLK,
                              struct mtk_img_uapi_meta_raw_stats_cfg,
                              0,
                              0,
                              v1::dummy_reg,
                              offsetof(mtk_img_uapi_meta_raw_stats_cfg,
                                prot.slk_param),
                              sizeof(mtk_img_uapi_slk_param_prot),
                              mtk_img_uapi_slk_param_prot);
#endif
#if EN_SLK_E1
MTK_ISPHAL_DECLARE_HWBLOCK_V4(img_slk_e1,
                              kSubModuleCntSLK,
                              struct mtk_img_uapi_meta_raw_stats_cfg,
                              0,
                              0,
                              v1::dummy_reg,
                              offsetof(mtk_img_uapi_meta_raw_stats_cfg,
                                prot.slk_param),
                              sizeof(mtk_img_uapi_slk_param_prot),
                              mtk_img_uapi_slk_param_prot);
#endif

// SNR
/* register fields for independent but same modules */
struct img_snr_d1;
enum { kSubModuleSNR,
       kSubModuleCNT,
       kSubModuleSNRSkinlink,
       kSubModuleSNRTBL,
       kSubModuleCntSNR };
/* declare normal SNR implementations */
#if EN_SNR_D1
MTK_ISPHAL_DECLARE_HWBLOCK_V4(img_snr_d1,
                              kSubModuleCntSNR,
                              struct mtk_img_uapi_meta_raw_stats_cfg,
                              offsetof(mtk_img_uapi_meta_raw_stats_cfg,
                                prot.snr_d1),
                              sizeof(mtk_img_uapi_regmap_raw_snr),
                              mtk_img_uapi_regmap_raw_snr,
                              offsetof(mtk_img_uapi_meta_raw_stats_cfg,
                                prot.snr_d1_param),
                              sizeof(mtk_img_uapi_snr_param_prot),
                              mtk_img_uapi_snr_param_prot);
#endif

// SNRS
/* register fields for independent but same modules */
struct img_snrs_d1;
enum { kSubModuleSNRS, kSubModuleCntSNRS };
/* declare normal SNRS implementations */
#if EN_SNRS_D1
MTK_ISPHAL_DECLARE_HWBLOCK_V4(img_snrs_d1,
                              kSubModuleCntSNRS,
                              struct mtk_img_uapi_meta_raw_stats_cfg,
                              offsetof(mtk_img_uapi_meta_raw_stats_cfg,
                                prot.snrs_d1),
                              sizeof(mtk_img_uapi_regmap_raw_snrs),
                              mtk_img_uapi_regmap_raw_snrs,
                              0,
                              0,
                              v1::dummy_reg);
#endif

// TCC
/* register fields for independent but same modules */
struct img_tcc_p1a;
struct img_tcc_p1b;
enum { kSubModuleTCC, kSubModuleCntTCC };
/* declare normal TCC implementations */
#if EN_TCC_P1A
MTK_ISPHAL_DECLARE_HWBLOCK_V4(img_tcc_p1a,
                              kSubModuleCntTCC,
                              struct mtk_img_uapi_meta_raw_stats_cfg,
                              offsetof(mtk_img_uapi_meta_raw_stats_cfg,
                                prot.tcc_p1a),
                              sizeof(mtk_img_uapi_regmap_raw_tcc),
                              mtk_img_uapi_regmap_raw_tcc,
                              0,
                              0,
                              v1::dummy_reg);
#endif
#if EN_TCC_P1B
MTK_ISPHAL_DECLARE_HWBLOCK_V4(img_tcc_p1b,
                              kSubModuleCntTCC,
                              struct mtk_img_uapi_meta_raw_stats_cfg,
                              offsetof(mtk_img_uapi_meta_raw_stats_cfg,
                                prot.tcc_p1b),
                              sizeof(mtk_img_uapi_regmap_raw_tcc),
                              mtk_img_uapi_regmap_raw_tcc,
                              0,
                              0,
                              v1::dummy_reg);
#endif

// TCY
/* register fields for independent but same modules */
struct cam_tcy_r1;
struct cam_tcy_r2;
struct img_tcy_d1;
struct img_tcy_t1;
struct img_tcy_t2;
struct img_tcy_t5;
enum { kSubModuleTCY, kSubModuleCntTCY };
/* declare normal TCY implementations */
#if EN_TCY_R1
MTK_ISPHAL_DECLARE_HWBLOCK_V4(cam_tcy_r1,
                              kSubModuleCntTCY,
                              struct mtk_cam_uapi_meta_raw_stats_cfg,
                              offsetof(mtk_cam_uapi_meta_raw_stats_cfg,
                                prot.tcy_r1),
                              sizeof(mtk_cam_uapi_regmap_raw_tcy),
                              mtk_cam_uapi_regmap_raw_tcy,
                              0,
                              0,
                              v1::dummy_reg);
#endif
#if EN_TCY_R2
MTK_ISPHAL_DECLARE_HWBLOCK_V4(cam_tcy_r2,
                              kSubModuleCntTCY,
                              struct mtk_cam_uapi_meta_raw_stats_cfg,
                              offsetof(mtk_cam_uapi_meta_raw_stats_cfg,
                                prot.tcy_r2),
                              sizeof(mtk_cam_uapi_regmap_raw_tcy),
                              mtk_cam_uapi_regmap_raw_tcy,
                              0,
                              0,
                              v1::dummy_reg);
#endif
#if EN_TCY_D1
MTK_ISPHAL_DECLARE_HWBLOCK_V4(img_tcy_d1,
                              kSubModuleCntTCY,
                              struct mtk_img_uapi_meta_raw_stats_cfg,
                              offsetof(mtk_img_uapi_meta_raw_stats_cfg,
                                prot.tcy_d1),
                              sizeof(mtk_img_uapi_regmap_raw_tcy),
                              mtk_img_uapi_regmap_raw_tcy,
                              0,
                              0,
                              v1::dummy_reg);
#endif
#if EN_TCY_T1
MTK_ISPHAL_DECLARE_HWBLOCK_V4(img_tcy_t1,
                              kSubModuleCntTCY,
                              struct mtk_img_uapi_meta_raw_stats_cfg,
                              offsetof(mtk_img_uapi_meta_raw_stats_cfg,
                                prot.tcy_t1),
                              sizeof(mtk_img_uapi_regmap_raw_tcy),
                              mtk_img_uapi_regmap_raw_tcy,
                              0,
                              0,
                              v1::dummy_reg);
#endif
#if EN_TCY_T2
MTK_ISPHAL_DECLARE_HWBLOCK_V4(img_tcy_t2,
                              kSubModuleCntTCY,
                              struct mtk_img_uapi_meta_raw_stats_cfg,
                              offsetof(mtk_img_uapi_meta_raw_stats_cfg,
                                prot.tcy_t2),
                              sizeof(mtk_img_uapi_regmap_raw_tcy),
                              mtk_img_uapi_regmap_raw_tcy,
                              0,
                              0,
                              v1::dummy_reg);
#endif
#if EN_TCY_T5
MTK_ISPHAL_DECLARE_HWBLOCK_V4(img_tcy_t5,
                              kSubModuleCntTCY,
                              struct mtk_img_uapi_meta_raw_stats_cfg,
                              offsetof(mtk_img_uapi_meta_raw_stats_cfg,
                                prot.tcy_t5),
                              sizeof(mtk_img_uapi_regmap_raw_tcy),
                              mtk_img_uapi_regmap_raw_tcy,
                              0,
                              0,
                              v1::dummy_reg);
#endif

// CGN
/* register fields for independent but same modules */
struct cam_cgn_r1;
struct img_cgn_d1;
enum { kSubModuleCGN, kSubModuleCntCGN };
/* declare normal CGN implementations */
#if EN_CGN_R1
MTK_ISPHAL_DECLARE_HWBLOCK_V4(cam_cgn_r1,
                              kSubModuleCntCGN,
                              struct mtk_cam_uapi_meta_raw_stats_cfg,
                              offsetof(mtk_cam_uapi_meta_raw_stats_cfg,
                                prot.cgn_r1),
                              sizeof(mtk_cam_uapi_regmap_raw_cgn),
                              mtk_cam_uapi_regmap_raw_cgn,
                              0,
                              0,
                              v1::dummy_reg);
#endif
#if EN_CGN_D1
MTK_ISPHAL_DECLARE_HWBLOCK_V4(img_cgn_d1,
                              kSubModuleCntCGN,
                              struct mtk_img_uapi_meta_raw_stats_cfg,
                              offsetof(mtk_img_uapi_meta_raw_stats_cfg,
                                prot.cgn_d1),
                              sizeof(mtk_img_uapi_regmap_raw_cgn),
                              mtk_img_uapi_regmap_raw_cgn,
                              0,
                              0,
                              v1::dummy_reg);
#endif

// TDSHP
/* register fields for independent but same modules */
struct img_tdshp_p1a;
struct img_tdshp_p1b;
enum { kSubModuleTDSHP, kSubModuleHFG, kSubModuleCntTDSHP };
/* declare normal TDSHP implementations */
#if EN_TDSHP_P1A
MTK_ISPHAL_DECLARE_HWBLOCK_V4(img_tdshp_p1a,
                              kSubModuleCntTDSHP,
                              struct mtk_img_uapi_meta_raw_stats_cfg,
                              offsetof(mtk_img_uapi_meta_raw_stats_cfg,
                                prot.tdshp_p1a),
                              sizeof(mtk_img_uapi_regmap_raw_tdshp),
                              mtk_img_uapi_regmap_raw_tdshp,
                              offsetof(mtk_img_uapi_meta_raw_stats_cfg,
                                prot.tdshp_p1a_param),
                              sizeof(mtk_img_uapi_tdshp_param_prot),
                              mtk_img_uapi_tdshp_param_prot);
#endif
#if EN_TDSHP_P1B
MTK_ISPHAL_DECLARE_HWBLOCK_V4(img_tdshp_p1b,
                              kSubModuleCntTDSHP,
                              struct mtk_img_uapi_meta_raw_stats_cfg,
                              offsetof(mtk_img_uapi_meta_raw_stats_cfg,
                                prot.tdshp_p1b),
                              sizeof(mtk_img_uapi_regmap_raw_tdshp),
                              mtk_img_uapi_regmap_raw_tdshp,
                              offsetof(mtk_img_uapi_meta_raw_stats_cfg,
                                prot.tdshp_p1b_param),
                              sizeof(mtk_img_uapi_tdshp_param_prot),
                              mtk_img_uapi_tdshp_param_prot);
#endif

// TNC
/* register fields for independent but same modules */
struct img_tnc_d1;
enum {
  // color 2.0
  kSubModuleTNC_C3D,
  // tone
  kSubModuleTNC_HFE,
  kSubModuleTNC_HFR,
  kSubModuleTNC_BCE,
  kSubModuleTNC_GTM,
  kSubModuleTNC_LME,
  kSubModuleCntTNC
};
/* declare normal TNC implementations */
#if EN_TNC_D1
MTK_ISPHAL_DECLARE_HWBLOCK_V4(img_tnc_d1,
                              kSubModuleCntTNC,
                              struct mtk_img_uapi_meta_raw_stats_cfg,
                              offsetof(mtk_img_uapi_meta_raw_stats_cfg,
                                       prot.tnc_d1),
                              sizeof(mtk_img_uapi_regmap_raw_tnc),
                              mtk_img_uapi_regmap_raw_tnc,
                              offsetof(mtk_img_uapi_meta_raw_stats_cfg,
                                       prot.tnc_d1_param),
                              sizeof(mtk_img_uapi_tnc_param_prot),
                              mtk_img_uapi_tnc_param_prot);
#endif

// TCYS
/* register fields for independent but same modules */
struct cam_tcys_r1;
struct cam_tcys_r1w;
enum { kSubModuleTCYS, kSubModuleCntTCYS };
/* declare normal TCYS implementations */
#if EN_TCYS_R1
MTK_ISPHAL_DECLARE_HWBLOCK_V4(cam_tcys_r1,
                              kSubModuleCntTCYS,
                              struct mtk_cam_uapi_meta_raw_stats_cfg,
                              offsetof(mtk_cam_uapi_meta_raw_stats_cfg,
                                prot.tcys_r1),
                              sizeof(mtk_cam_uapi_regmap_raw_tcys),
                              mtk_cam_uapi_regmap_raw_tcys,
                              0,
                              0,
                              v1::dummy_reg);
#endif
#if EN_TCYS_R1W
MTK_ISPHAL_DECLARE_HWBLOCK_V4(cam_tcys_r1w,
                              kSubModuleCntTCYS,
                              struct mtk_cam_uapi_meta_raw_stats_w_cfg,
                              offsetof(mtk_cam_uapi_meta_raw_stats_w_cfg,
                                prot.tcys_r1),
                              sizeof(mtk_cam_uapi_regmap_raw_tcys),
                              mtk_cam_uapi_regmap_raw_tcys,
                              0,
                              0,
                              v1::dummy_reg);
#endif

// TNCS
/* register fields for independent but same modules */
struct img_tncs_t1;
enum { kSubModuleTNCS, kSubModuleCntTNCS };
/* declare normal TNCS implementations */
#if EN_TNCS_T1
MTK_ISPHAL_DECLARE_HWBLOCK_V4(img_tncs_t1,
                              kSubModuleCntTNCS,
                              struct mtk_img_uapi_meta_raw_stats_cfg,
                              offsetof(mtk_img_uapi_meta_raw_stats_cfg,
                                prot.tncs_t1),
                              sizeof(mtk_img_uapi_regmap_raw_tncs),
                              mtk_img_uapi_regmap_raw_tncs,
                              offsetof(mtk_img_uapi_meta_raw_stats_cfg,
                                prot.tncs_t1_param),
                              sizeof(mtk_img_uapi_tncs_param_prot),
                              mtk_img_uapi_tncs_param_prot);
#endif

// TNR
/* register fields for independent but same modules */
struct img_tnr_d1;
enum { kSubModuleTNR, kSubModuleCntTNR };
/* declare normal TNR implementations */
#if EN_TNR_D1
MTK_ISPHAL_DECLARE_HWBLOCK_V4(img_tnr_d1,
                              kSubModuleCntTNR,
                              struct mtk_img_uapi_meta_raw_stats_cfg,
                              offsetof(mtk_img_uapi_meta_raw_stats_cfg,
                                       prot.tnr_d1),
                              sizeof(mtk_img_uapi_regmap_raw_tnr),
                              mtk_img_uapi_regmap_raw_tnr,
                              offsetof(mtk_img_uapi_meta_raw_stats_cfg,
                                       prot.tnr_param),
                              sizeof(mtk_img_uapi_tnr_param_prot),
                              mtk_img_uapi_tnr_param_prot);
#endif

// TSFS
/* register fields for independent but same modules */
struct cam_tsfs_r1;
enum { kSubModuleTSFS, kSubModuleCntTSFS };
/* declare normal TSFS implementations */
#if EN_TSFS_R1
MTK_ISPHAL_DECLARE_HWBLOCK_V4(cam_tsfs_r1,
                              kSubModuleCntTSFS,
                              struct mtk_cam_uapi_meta_raw_stats_cfg,
                              0,
                              0,
                              v1::dummy_reg,
                              0,
                              0,
                              v1::dummy_reg);
#endif

// URZ6T
/* register fields for independent but same modules */
struct img_urz6t_p1a;
struct img_urz6t_p1b;
enum { kSubModuleURZ6T, kSubModuleCntURZ6T };
/* declare normal URZ6T implementations */
#if EN_URZ6T_P1A
MTK_ISPHAL_DECLARE_HWBLOCK_V4(img_urz6t_p1a,
                              kSubModuleCntURZ6T,
                              struct mtk_img_uapi_meta_raw_stats_cfg,
                              offsetof(mtk_img_uapi_meta_raw_stats_cfg,
                                prot.urz6t_p1a),
                              sizeof(mtk_img_uapi_regmap_raw_urz6t),
                              mtk_img_uapi_regmap_raw_urz6t,
                              offsetof(mtk_img_uapi_meta_raw_stats_cfg,
                                prot.urz6t_p1a_param),
                              sizeof(mtk_img_uapi_urz6t_param_prot),
                              mtk_img_uapi_urz6t_param_prot);
#endif
#if EN_URZ6T_P1B
MTK_ISPHAL_DECLARE_HWBLOCK_V4(img_urz6t_p1b,
                              kSubModuleCntURZ6T,
                              struct mtk_img_uapi_meta_raw_stats_cfg,
                              offsetof(mtk_img_uapi_meta_raw_stats_cfg,
                                prot.urz6t_p1b),
                              sizeof(mtk_img_uapi_regmap_raw_urz6t),
                              mtk_img_uapi_regmap_raw_urz6t,
                             offsetof(mtk_img_uapi_meta_raw_stats_cfg,
                                prot.urz6t_p1b_param),
                              sizeof(mtk_img_uapi_urz6t_param_prot),
                              mtk_img_uapi_urz6t_param_prot);
#endif

// WB
/* register fields for independent but same modules */
struct cam_wb_r1;
struct img_wb_t1;
enum { kSubModuleWB, kSubModuleCntWB };
/* declare normal WB implementations */
#if EN_WB_R1
MTK_ISPHAL_DECLARE_HWBLOCK_V4(cam_wb_r1,
                              kSubModuleCntWB,
                              struct mtk_cam_uapi_meta_raw_stats_cfg,
                              offsetof(mtk_cam_uapi_meta_raw_stats_cfg,
                                wb_param),
                              sizeof(mtk_cam_uapi_wb_param),
                              mtk_cam_uapi_wb_param,
                              offsetof(mtk_cam_uapi_meta_raw_stats_cfg,
                                prot.wb_param),
                              sizeof(mtk_cam_uapi_wb_param_prot),
                              mtk_cam_uapi_wb_param_prot);
#endif
#if EN_WB_T1
MTK_ISPHAL_DECLARE_HWBLOCK_V4(img_wb_t1,
                              kSubModuleCntWB,
                              struct mtk_img_uapi_meta_raw_stats_cfg,
                              offsetof(mtk_img_uapi_meta_raw_stats_cfg,
                                wb_param),
                              sizeof(mtk_img_uapi_wb_param),
                              mtk_img_uapi_wb_param,
                              offsetof(mtk_img_uapi_meta_raw_stats_cfg,
                                prot.wb_param),
                              sizeof(mtk_img_uapi_wb_param_prot),
                              mtk_img_uapi_wb_param_prot);
#endif

// WPE
/* register fields for independent but same modules */
struct img_wpe_e1a;
struct img_wpe_e1b;
struct img_wpe_e1c;
enum { kSubModuleWPE, kSubModuleCntWPE };
/* declare normal WPE implementations */
#if EN_WPE_E1A
MTK_ISPHAL_DECLARE_HWBLOCK_V4(img_wpe_e1a,
                              kSubModuleCntWPE,
                              struct mtk_img_uapi_meta_raw_stats_cfg,
                              offsetof(mtk_img_uapi_meta_raw_stats_cfg,
                                       prot.wpe_e1a),
                              sizeof(mtk_img_uapi_regmap_raw_wpe),
                              mtk_img_uapi_regmap_raw_wpe,
                              0,
                              0,
                              v1::dummy_reg);
#endif
#if EN_WPE_E1B
MTK_ISPHAL_DECLARE_HWBLOCK_V4(img_wpe_e1b,
                              kSubModuleCntWPE,
                              struct mtk_img_uapi_meta_raw_stats_cfg,
                              offsetof(mtk_img_uapi_meta_raw_stats_cfg,
                                       prot.wpe_e1b),
                              sizeof(mtk_img_uapi_regmap_raw_wpe),
                              mtk_img_uapi_regmap_raw_wpe,
                              0,
                              0,
                              v1::dummy_reg);
#endif
#if EN_WPE_E1C
MTK_ISPHAL_DECLARE_HWBLOCK_V4(img_wpe_e1c,
                              kSubModuleCntWPE,
                              struct mtk_img_uapi_meta_raw_stats_cfg,
                              offsetof(mtk_img_uapi_meta_raw_stats_cfg,
                                       prot.wpe_e1c),
                              sizeof(mtk_img_uapi_regmap_raw_wpe),
                              mtk_img_uapi_regmap_raw_wpe,
                              0,
                              0,
                              v1::dummy_reg);
#endif
// Face
struct img_face;
enum { kSubModuleFace, kSubModuleCntFace };
MTK_ISPHAL_DECLARE_HWBLOCK_V4(img_face,
                              kSubModuleCntFace,
                              struct mtk_img_uapi_meta_raw_stats_cfg,
                              0,
                              0,
                              v1::dummy_reg,
                              0,
                              0,
                              v1::dummy_reg);
};  // namespace v1_0
};  // namespace isphal
};  // namespace mtk

#endif  // AAA_ISPHAL_SRC_INCLUDE_ISPHALIMP_V3_ISPBLOCKS_HWBLOCKCONSTRUCTOR_H_
