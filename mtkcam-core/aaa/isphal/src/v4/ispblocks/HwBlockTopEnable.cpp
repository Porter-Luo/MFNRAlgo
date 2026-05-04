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

#define LOG_TAG "HwBlockTopEnable"
#include <HwBlock.h>
#include <ispblocks/HwBlockAKS.h>
#include <ispblocks/HwBlockBPC.h>
#include <ispblocks/HwBlockC2G.h>
#include <ispblocks/HwBlockCAC.h>
#include <ispblocks/HwBlockCCM.h>
#include <ispblocks/HwBlockCNR.h>
#include <ispblocks/HwBlockCSMC.h>
#include <ispblocks/HwBlockCSMCS.h>
#include <ispblocks/HwBlockDGN.h>
#include <ispblocks/HwBlockDM.h>
#include <ispblocks/HwBlockRNR.h>
#include <ispblocks/HwBlockRGBWM.h>
#include <ispblocks/HwBlockDRZF2N.h>
#include <ispblocks/HwBlockDRZH2N.h>
#include <ispblocks/HwBlockDRZS4N.h>
#include <ispblocks/HwBlockDRZS8T.h>
#include <ispblocks/HwBlockDRZ8T.h>
#include <ispblocks/HwBlockTCC.h>
#include <ispblocks/HwBlockURZ6T.h>
#include <ispblocks/HwBlockEE.h>
#include <ispblocks/HwBlockFUS.h>
#include <ispblocks/HwBlockG2C.h>
#include <ispblocks/HwBlockGGM.h>
#include <ispblocks/HwBlockHLR.h>
#include <ispblocks/HwBlockHPX.h>
#include <ispblocks/HwBlockIGGM.h>
#include <ispblocks/HwBlockLSC.h>
#include <ispblocks/HwBlockLTM.h>
#include <ispblocks/HwBlockLTMS.h>
#include <ispblocks/HwBlockNDG.h>
#include <ispblocks/HwBlockOBC.h>
#include <ispblocks/HwBlockOBCSYNC.h>
#include <ispblocks/HwBlockQBPC.h>
#include <ispblocks/HwBlockHDBPC.h>
#include <ispblocks/HwBlockNBPC.h>
#include <ispblocks/HwBlockQRM.h>
#include <ispblocks/HwBlockREC.h>
#include <ispblocks/HwBlockSNR.h>
#include <ispblocks/HwBlockSNRS.h>
#include <ispblocks/HwBlockTCY.h>
#include <ispblocks/HwBlockCGN.h>
#include <ispblocks/HwBlockTDSHP.h>
#include <ispblocks/HwBlockTNC.h>
#include <ispblocks/HwBlockTNCS.h>
#include <ispblocks/HwBlockTCYS.h>
#include <ispblocks/HwBlockTNR.h>
#include <ispblocks/HwBlockWB.h>
#include <ispblocks/HwBlockWPE.h>
#include <ispblocks/HwBlockME.h>
#include <ispblocks/HwBlockMM.h>
#include <ispblocks/HwBlockMSYUV.h>
#include <ispblocks/HwBlockSLK.h>

/*
 * This implementation was a static polymorphism for ISP HAL v1.0 HwBlock's
 * setTopEnable.
 */
namespace mtk {
namespace isphal {
namespace v1 {
//
// AKS
//
#if EN_AKS_D1
template <>
void v1_0::HwBlockTypeHelper<v1_0::img_aks_d1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.aks_d1_enable = enable;
}
#endif

//
// BPC
//
#if EN_BPC_R1
template <>
void v1_0::HwBlockTypeHelper<v1_0::cam_bpc_r1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_cam_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.bpc_r1_enable = enable;
}
#endif

#if EN_BPC_R1W
template <>
void v1_0::HwBlockTypeHelper<v1_0::cam_bpc_r1w>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_cam_uapi_meta_raw_stats_w_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.bpc_r1_enable = enable;
}
#endif

#if EN_BPC_R2
template <>
void v1_0::HwBlockTypeHelper<v1_0::cam_bpc_r2>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_cam_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.bpc_r2_enable = enable;
}
#endif

#if EN_BPC_R2W
template <>
void v1_0::HwBlockTypeHelper<v1_0::cam_bpc_r2w>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_cam_uapi_meta_raw_stats_w_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.bpc_r2_enable = enable;
}
#endif

#if EN_BPC_R3
template <>
void v1_0::HwBlockTypeHelper<v1_0::cam_bpc_r3>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_cam_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.bpc_r3_enable = enable;
}
#endif

#if EN_BPC_R3W
template <>
void v1_0::HwBlockTypeHelper<v1_0::cam_bpc_r3w>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_cam_uapi_meta_raw_stats_w_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.bpc_r3_enable = enable;
}
#endif

#if EN_BPC_T1
template <>
void v1_0::HwBlockTypeHelper<v1_0::img_bpc_t1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.bpc_t1_enable = enable;
}
#endif

//
// C2G
//
#if EN_C2G_T1
template <>
void v1_0::HwBlockTypeHelper<v1_0::img_c2g_t1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.c2g_t1_enable = enable;
}
#endif

//
// CAC
//
#if EN_CAC_R1
template <>
void v1_0::HwBlockTypeHelper<v1_0::cam_cac_r1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_cam_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.cac_enable = enable;
}
#endif
#if EN_CAC_T1
template <>
void v1_0::HwBlockTypeHelper<v1_0::img_cac_t1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.cac_t1_enable = enable;
}
#endif

//
// CCM
//
#if EN_CCM_R1
template <>
void v1_0::HwBlockTypeHelper<v1_0::cam_ccm_r1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_cam_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.ccm_r1_enable = enable;
}
#endif

#if EN_CCM_R2
template <>
void v1_0::HwBlockTypeHelper<v1_0::cam_ccm_r2>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_cam_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.ccm_r2_enable = enable;
}
#endif

#if EN_CCM_R3
template <>
void v1_0::HwBlockTypeHelper<v1_0::cam_ccm_r3>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_cam_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.ccm_r3_enable = enable;
}
#endif

#if EN_CCM_R3W
template <>
void v1_0::HwBlockTypeHelper<v1_0::cam_ccm_r3w>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_cam_uapi_meta_raw_stats_w_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.ccm_r3_enable = enable;
}
#endif

#if EN_CCM_T1
template <>
void v1_0::HwBlockTypeHelper<v1_0::img_ccm_t1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.ccm_t1_enable = enable;
}
#endif

//
// CNR
//
#if EN_CNR_D1
template <>
void v1_0::HwBlockTypeHelper<v1_0::img_cnr_d1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.cnr_d1_enable = enable;
}
#endif

//
// BOK
//
#if EN_BOK_D1
template <>
void v1_0::HwBlockTypeHelper<v1_0::img_bok_d1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.bok_d1_enable = enable;
}
#endif

#if EN_DVGF_E1
template <>
void v1_0::HwBlockTypeHelper<v1_0::img_dvgf_e1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.dvgf_e1_enable = enable;
}
#endif

#if EN_DVP_E1
template <>
void v1_0::HwBlockTypeHelper<v1_0::img_dvp_e1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.dvp_e1_enable = enable;
}
#endif

#if EN_DVS_E1
template <>
void v1_0::HwBlockTypeHelper<v1_0::img_dvs_e1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.dvs_e1_enable = enable;
}
#endif

//
// CSMC
//
#if EN_CSMC_D1
template <>
void v1_0::HwBlockTypeHelper<v1_0::img_csmc_d1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.csmc_d1_enable = enable;
}
#endif

//
// CSMCS
//
#if EN_CSMCS_D1
template <>
void v1_0::HwBlockTypeHelper<v1_0::img_csmcs_d1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.csmcs_d1_enable = enable;
}
#endif

//
// DGN
//
#if EN_DGN_R1
template <>
void v1_0::HwBlockTypeHelper<v1_0::cam_dgn_r1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_cam_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->dgn_enable = enable;
}
#endif

#if EN_DGN_R1W
template <>
void v1_0::HwBlockTypeHelper<v1_0::cam_dgn_r1w>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_cam_uapi_meta_raw_stats_w_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->dgn_enable = enable;
}
#endif

#if EN_DGN_T1
template <>
void v1_0::HwBlockTypeHelper<v1_0::img_dgn_t1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->dgn_enable = enable;
}
#endif

//
// DM
//
#if EN_DM_R1
template <>
void v1_0::HwBlockTypeHelper<v1_0::cam_dm_r1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_cam_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.dm_tuning_enable = enable;
}
#endif

#if EN_DM_R1W
template <>
void v1_0::HwBlockTypeHelper<v1_0::cam_dm_r1w>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_cam_uapi_meta_raw_stats_w_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.dm_tuning_enable = enable;
}
#endif

#if EN_DM_T1
template <>
void v1_0::HwBlockTypeHelper<v1_0::img_dm_t1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.dm_t1_tuning_enable = enable;
}
#endif

//
// EE
//
#if EN_EE_D1
template <>
void v1_0::HwBlockTypeHelper<v1_0::img_ee_d1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.ee_d1_enable = enable;
}
#endif


//
// FUS
//
#if EN_FUS_R1
template <>
void v1_0::HwBlockTypeHelper<v1_0::cam_fus_r1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_cam_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.fus_enable = enable;
}
#endif

#if EN_FUS_R1W
template <>
void v1_0::HwBlockTypeHelper<v1_0::cam_fus_r1w>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_cam_uapi_meta_raw_stats_w_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.fus_enable = enable;
}
#endif

//
// G2C
//
#if EN_G2C_R1
template <>
void v1_0::HwBlockTypeHelper<v1_0::cam_g2c_r1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_cam_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.g2c_r1_enable = enable;
}
#endif

#if EN_G2C_R2
template <>
void v1_0::HwBlockTypeHelper<v1_0::cam_g2c_r2>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_cam_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.g2c_r2_enable = enable;
}
#endif

#if EN_G2C_R3
template <>
void v1_0::HwBlockTypeHelper<v1_0::cam_g2c_r3>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_cam_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.g2c_r3_enable = enable;
}
#endif

#if EN_G2C_T1
template <>
void v1_0::HwBlockTypeHelper<v1_0::img_g2c_t1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.g2c_t1_enable = enable;
}
#endif

//
// GGM
//
#if EN_GGM_R1
template <>
void v1_0::HwBlockTypeHelper<v1_0::cam_ggm_r1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_cam_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.ggm_r1_tuning_enable = enable;
}
#endif

#if EN_GGM_R2
template <>
void v1_0::HwBlockTypeHelper<v1_0::cam_ggm_r2>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_cam_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.ggm_r2_tuning_enable = enable;
}
#endif

#if EN_GGM_R3
template <>
void v1_0::HwBlockTypeHelper<v1_0::cam_ggm_r3>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_cam_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.ggm_r3_tuning_enable = enable;
}
#endif

#if EN_GGM_T1
template <>
void v1_0::HwBlockTypeHelper<v1_0::img_ggm_t1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.ggm_t1_tuning_enable = enable;
}
#endif

//
// HLR
//
#if EN_HLR_R1
template <>
void v1_0::HwBlockTypeHelper<v1_0::cam_hlr_r1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_cam_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.hlr_enable = enable;
}
#endif

#if EN_HLR_R1W
template <>
void v1_0::HwBlockTypeHelper<v1_0::cam_hlr_r1w>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_cam_uapi_meta_raw_stats_w_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.hlr_enable = enable;
}
#endif

#if EN_HLR_T1
template <>
void v1_0::HwBlockTypeHelper<v1_0::img_hlr_t1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.hlr_t1_enable = enable;
}
#endif

//
// RNR
//
#if EN_RNR_R1
template <>
void v1_0::HwBlockTypeHelper<v1_0::cam_rnr_r1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_cam_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.bwrnr_r1_enable = enable;
}
#endif

#if EN_RNR_R1W
template <>
void v1_0::HwBlockTypeHelper<v1_0::cam_rnr_r1w>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_cam_uapi_meta_raw_stats_w_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.bwrnr_r1_enable = enable;
}
#endif

#if EN_RNR_R2
template <>
void v1_0::HwBlockTypeHelper<v1_0::cam_rnr_r2>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_cam_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.rnr_enable = enable;
}
#endif

#if EN_RNR_R2W
template <>
void v1_0::HwBlockTypeHelper<v1_0::cam_rnr_r2w>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_cam_uapi_meta_raw_stats_w_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.rnr_enable = enable;
}
#endif

#if EN_RNR_R3
template <>
void v1_0::HwBlockTypeHelper<v1_0::cam_rnr_r3>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_cam_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.bwrnr_r2_enable = enable;
}
#endif

#if EN_RNR_R3W
template <>
void v1_0::HwBlockTypeHelper<v1_0::cam_rnr_r3w>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_cam_uapi_meta_raw_stats_w_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.bwrnr_r2_enable = enable;
}
#endif

#if EN_RNR_T1
template <>
void v1_0::HwBlockTypeHelper<v1_0::img_rnr_t1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.rnr_t1_enable = enable;
}
#endif

//
// RGBWM
//
#if EN_RGBWM_R1
template <>
void v1_0::HwBlockTypeHelper<v1_0::cam_rgbwm_r1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_cam_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.rgbwm_enable = enable;
}
#endif

#if EN_RGBWM_T1
template <>
void v1_0::HwBlockTypeHelper<v1_0::img_rgbwm_t1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.rgbwm_t1_enable = enable;
}
#endif

//
// IGGM
//
#if EN_IGGM_T1
template <>
void v1_0::HwBlockTypeHelper<v1_0::img_iggm_t1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.iggm_t1_tuning_enable = enable;
}
#endif

//
// LSC
//
#if EN_LSC_R1
template <>
void v1_0::HwBlockTypeHelper<v1_0::cam_lsc_r1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_cam_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.lsc_enable = enable;
}
#endif

#if EN_LSC_R1W
template <>
void v1_0::HwBlockTypeHelper<v1_0::cam_lsc_r1w>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_cam_uapi_meta_raw_stats_w_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.lsc_enable = enable;
}
#endif

#if EN_LSC_T1
template <>
void v1_0::HwBlockTypeHelper<v1_0::img_lsc_t1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.lsc_t1_enable = enable;
}
#endif

//
// LTM
//
#if EN_LTM_R1
template <>
void v1_0::HwBlockTypeHelper<v1_0::cam_ltm_r1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_cam_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.ltm_enable = enable;
}
#endif

#if EN_LTM_R1W
template <>
void v1_0::HwBlockTypeHelper<v1_0::cam_ltm_r1w>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_cam_uapi_meta_raw_stats_w_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.ltm_enable = enable;
}
#endif

#if EN_LTM_T1
template <>
void v1_0::HwBlockTypeHelper<v1_0::img_ltm_t1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.ltm_t1_enable = enable;
}
#endif

//
// LTMS
//
#if EN_LTMS_R1
template <>
void v1_0::HwBlockTypeHelper<v1_0::cam_ltms_r1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_cam_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.ltms_enable = enable;
}
#endif

#if EN_LTMS_R1W
template <>
void v1_0::HwBlockTypeHelper<v1_0::cam_ltms_r1w>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_cam_uapi_meta_raw_stats_w_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.ltms_enable = enable;
}
#endif

#if EN_LTMS_T1
template <>
void v1_0::HwBlockTypeHelper<v1_0::img_ltms_t1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.ltms_t1_enable = enable;
}
#endif

//
// NDG
//
#if EN_NDG_R1
template <>
void v1_0::HwBlockTypeHelper<v1_0::cam_ndg_r1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_cam_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.ndg_enable = enable;
}
#endif

#if EN_NDG_R1W
template <>
void v1_0::HwBlockTypeHelper<v1_0::cam_ndg_r1w>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_cam_uapi_meta_raw_stats_w_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.ndg_enable = enable;
}
#endif

#if EN_NDG_T1
template <>
void v1_0::HwBlockTypeHelper<v1_0::img_ndg_t1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.ndg_t1_enable = enable;
}
#endif

#if EN_NDG_D1
template <>
void v1_0::HwBlockTypeHelper<v1_0::img_ndg_d1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.ndg_d1_enable = enable;
}
#endif

#if EN_NDG_D2
template <>
void v1_0::HwBlockTypeHelper<v1_0::img_ndg_d2>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.ndg_d2_enable = enable;
}
#endif

#if EN_NDG_D3
template <>
void v1_0::HwBlockTypeHelper<v1_0::img_ndg_d3>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.ndg_d3_enable = enable;
}
#endif

//
// OBC
//
#if EN_OBC_R1
template <>
void v1_0::HwBlockTypeHelper<v1_0::cam_obc_r1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_cam_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.obc_r1_enable = enable;
}
#endif

#if EN_OBC_R2
template <>
void v1_0::HwBlockTypeHelper<v1_0::cam_obc_r2>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_cam_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.obc_r2_enable = enable;
}
#endif

#if EN_OBC_R3
template <>
void v1_0::HwBlockTypeHelper<v1_0::cam_obc_r3>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_cam_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.obc_r3_enable = enable;
}
#endif

#if EN_OBC_R1W
template <>
void v1_0::HwBlockTypeHelper<v1_0::cam_obc_r1w>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_cam_uapi_meta_raw_stats_w_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.obc_r1_enable = enable;
}
#endif

#if EN_OBC_R2W
template <>
void v1_0::HwBlockTypeHelper<v1_0::cam_obc_r2w>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_cam_uapi_meta_raw_stats_w_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.obc_r2_enable = enable;
}
#endif

#if EN_OBC_R3W
template <>
void v1_0::HwBlockTypeHelper<v1_0::cam_obc_r3w>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_cam_uapi_meta_raw_stats_w_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.obc_r3_enable = enable;
}
#endif

#if EN_OBC_T1
template <>
void v1_0::HwBlockTypeHelper<v1_0::img_obc_t1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.obc_t1_enable = enable;
}
#endif

//
// WB
//
#if EN_WB_R1
template <>
void v1_0::HwBlockTypeHelper<v1_0::cam_wb_r1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_cam_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->wb_enable = enable;
}
#endif

#if EN_WB_T1
template <>
void v1_0::HwBlockTypeHelper<v1_0::img_wb_t1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->wb_enable = enable;
}
#endif

//
// WPE
//
#if EN_WPE_E1A
template <>
void v1_0::HwBlockTypeHelper<v1_0::img_wpe_e1a>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.wpe_e1a_enable = enable;
}
#endif

#if EN_WPE_E1B
template <>
void v1_0::HwBlockTypeHelper<v1_0::img_wpe_e1b>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.wpe_e1b_enable = enable;
}
#endif

#if EN_WPE_E1C
template <>
void v1_0::HwBlockTypeHelper<v1_0::img_wpe_e1c>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.wpe_e1c_enable = enable;
}
#endif

//
// DRZF2N
//
#if EN_DRZF2N_T1
template <>
void v1_0::HwBlockTypeHelper<v1_0::img_drzf2n_t1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.drzf2n_t1_tuning_enable = enable;
}
#endif

//
// DRZH2N
//
template <>
void v1_0::HwBlockTypeHelper<v1_0::cam_drzh2n>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_cam_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  (void)(enable);
#if EN_DRZH2N_R1
  buf->prot.drzh2n_r1_tuning_enable = enable;
#endif
#if EN_DRZH2N_R2
  buf->prot.drzh2n_r2_tuning_enable = enable;
#endif
#if EN_DRZH2N_R3
  buf->prot.drzh2n_r3_tuning_enable = enable;
#endif
#if EN_DRZH2N_R4
  buf->prot.drzh2n_r4_tuning_enable = enable;
#endif
#if EN_DRZH2N_R5
  buf->prot.drzh2n_r5_tuning_enable = enable;
#endif
#if EN_DRZH2N_R6
  buf->prot.drzh2n_r6_tuning_enable = enable;
#endif
#if EN_DRZH2N_R7
  buf->prot.drzh2n_r7_tuning_enable = enable;
#endif
#if EN_DRZH2N_R8
  buf->prot.drzh2n_r8_tuning_enable = enable;
#endif
#if EN_DRZH2N_O1
  buf->prot.drzh2n_o1_tuning_enable = enable;
#endif
#if EN_DRZH2N_O2
  buf->prot.drzh2n_o2_tuning_enable = enable;
#endif
#if EN_DRZH2N_O3
  buf->prot.drzh2n_o3_tuning_enable = enable;
#endif
#if EN_DRZH2N_O4
  buf->prot.drzh2n_o4_tuning_enable = enable;
#endif
#if EN_DRZH2N_O5
  buf->prot.drzh2n_o5_tuning_enable = enable;
#endif
#if EN_DRZH2N_O6
  buf->prot.drzh2n_o6_tuning_enable = enable;
#endif
}

template <>
void v1_0::HwBlockTypeHelper<v1_0::img_drzh2n_traw>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  (void)(enable);
#if EN_DRZH2N_T1
  buf->prot.drzh2n_t1_tuning_enable = enable;
#endif
#if EN_DRZH2N_T2
  buf->prot.drzh2n_t2_tuning_enable = enable;
#endif
#if EN_DRZH2N_T3
  buf->prot.drzh2n_t3_tuning_enable = enable;
#endif
#if EN_DRZH2N_T4
  buf->prot.drzh2n_t4_tuning_enable = enable;
#endif
#if EN_DRZH2N_T5
  buf->prot.drzh2n_t5_tuning_enable = enable;
#endif
#if EN_DRZH2N_T6
  buf->prot.drzh2n_t6_tuning_enable = enable;
#endif
#if EN_DRZH2N_T7
  buf->prot.drzh2n_t7_tuning_enable = enable;
#endif
#if EN_DRZH2N_T8
  buf->prot.drzh2n_t8_tuning_enable = enable;
#endif
#if EN_DRZH2N_T9
  buf->prot.drzh2n_t9_tuning_enable = enable;
#endif
}

template <>
void v1_0::HwBlockTypeHelper<v1_0::img_drzh2n_dip>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  (void)(enable);
#if EN_DRZH2N_D1
  buf->prot.drzh2n_d1_tuning_enable = enable;
#endif
#if EN_DRZH2N_D2
  buf->prot.drzh2n_d2_tuning_enable = enable;
#endif
}

//
// DRZS4N
//
#if EN_DRZS4N_R1
template <>
void v1_0::HwBlockTypeHelper<v1_0::cam_drzs4n_r1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_cam_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.drzs4n_r1_tuning_enable = enable;
}
#endif

#if EN_DRZS4N_R3
template <>
void v1_0::HwBlockTypeHelper<v1_0::cam_drzs4n_r3>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_cam_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.drzs4n_r3_tuning_enable = enable;
}
#endif

#if EN_DRZS4N_T1
template <>
void v1_0::HwBlockTypeHelper<v1_0::img_drzs4n_t1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.drzs4n_t1_tuning_enable = enable;
}
#endif

//
// DRZS8T
//
#if EN_DRZS8T_R1
template <>
void v1_0::HwBlockTypeHelper<v1_0::cam_drzs8t_r1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_cam_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.drzs8t_r1_tuning_enable = enable;
}
#endif

#if EN_DRZS8T_R2
template <>
void v1_0::HwBlockTypeHelper<v1_0::cam_drzs8t_r2>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_cam_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.drzs8t_r2_tuning_enable = enable;
}
#endif

#if EN_DRZS8T_T1
template <>
void v1_0::HwBlockTypeHelper<v1_0::img_drzs8t_t1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.drzs8t_t1_tuning_enable = enable;
}
#endif

#if EN_DRZS8T_D1
template <>
void v1_0::HwBlockTypeHelper<v1_0::img_drzs8t_d1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.drzs8t_d1_tuning_enable = enable;
}
#endif

//
// HPX
//
#if EN_HPX_D1
template <>
void v1_0::HwBlockTypeHelper<v1_0::img_hpx_d1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.hpx_d1_enable = enable;
}
#endif

#if EN_HPX_D2
template <>
void v1_0::HwBlockTypeHelper<v1_0::img_hpx_d2>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.hpx_d2_enable = enable;
}
#endif
//
// QBPC
//
#if EN_QBPC_T1
template <>
void v1_0::HwBlockTypeHelper<v1_0::img_qbpc_t1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.qbpc_t1_enable = enable;
}
#endif
//
// QBPC
//
#if EN_QBPC_R1
template <>
void v1_0::HwBlockTypeHelper<v1_0::cam_qbpc_r1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_cam_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.qbpc_enable = enable;
}
#endif
//
// HDBPC
//
#if EN_HDBPC_T1
template <>
void v1_0::HwBlockTypeHelper<v1_0::img_hdbpc_t1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.hdbpc_t1_enable = enable;
}
#endif
//
// HDBPC
//
#if EN_HDBPC_R1
template <>
void v1_0::HwBlockTypeHelper<v1_0::cam_hdbpc_r1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_cam_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.hdbpc_enable = enable;
}
#endif
//
// NBPC
//
#if EN_NBPC_T1
template <>
void v1_0::HwBlockTypeHelper<v1_0::img_nbpc_t1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.nbpc_t1_enable = enable;
}
#endif
//
// QBPC
//
#if EN_NBPC_R1
template <>
void v1_0::HwBlockTypeHelper<v1_0::cam_nbpc_r1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_cam_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.nbpc_enable = enable;
}
#endif

#if EN_HDRM_R1
//
// HDRM
//
template <>
void v1_0::HwBlockTypeHelper<v1_0::cam_hdrm_r1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_cam_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.hdrm_enable = enable;
}
#endif

#if EN_HDRM_T1
//
// HDRM
//
template <>
void v1_0::HwBlockTypeHelper<v1_0::img_hdrm_t1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.hdrm_t1_enable = enable;
}
#endif

#if EN_NRM_R1
//
// NRM
//
template <>
void v1_0::HwBlockTypeHelper<v1_0::cam_nrm_r1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_cam_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.nrm_enable = enable;
}
#endif

#if EN_NRM_T1
//
// NRM
//
template <>
void v1_0::HwBlockTypeHelper<v1_0::img_nrm_t1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.nrm_t1_enable = enable;
}
#endif

#if EN_QRM_R1
//
// QRM
//
template <>
void v1_0::HwBlockTypeHelper<v1_0::cam_qrm_r1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_cam_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.qrm_tuning_enable = enable;
}
#endif
#if EN_QRM_T1
template <>
void v1_0::HwBlockTypeHelper<v1_0::img_qrm_t1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.qrm_t1_tuning_enable = enable;
}
#endif
// REC
//
#if EN_REC_D1
template <>
void v1_0::HwBlockTypeHelper<v1_0::img_rec_d1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.rec_d1_tuning_enable = enable;
}
#endif

//
// SNR
//
#if EN_SNR_D1
template <>
void v1_0::HwBlockTypeHelper<v1_0::img_snr_d1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.snr_d1_enable = enable;
}
#endif

//
// SNRS
//
#if EN_SNRS_D1
template <>
void v1_0::HwBlockTypeHelper<v1_0::img_snrs_d1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.snrs_d1_enable = enable;
}
#endif

//
// TCY
//
#if EN_TCY_R1
template <>
void v1_0::HwBlockTypeHelper<v1_0::cam_tcy_r1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_cam_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.tcy_r1_enable = enable;
}
#endif

#if EN_TCY_R2
template <>
void v1_0::HwBlockTypeHelper<v1_0::cam_tcy_r2>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_cam_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.tcy_r2_enable = enable;
}
#endif

#if EN_TCY_T1
template <>
void v1_0::HwBlockTypeHelper<v1_0::img_tcy_t1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.tcy_t1_enable = enable;
}
#endif

#if EN_TCY_T2
template <>
void v1_0::HwBlockTypeHelper<v1_0::img_tcy_t2>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.tcy_t2_enable = enable;
}
#endif

#if EN_TCY_T5
template <>
void v1_0::HwBlockTypeHelper<v1_0::img_tcy_t5>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.tcy_t5_enable = enable;
}
#endif

#if EN_TCY_D1
template <>
void v1_0::HwBlockTypeHelper<v1_0::img_tcy_d1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.tcy_d1_enable = enable;
}
#endif

//
// CGN
//
#if EN_CGN_R1
template <>
void v1_0::HwBlockTypeHelper<v1_0::cam_cgn_r1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_cam_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.cgn_enable = enable;
}
#endif

#if EN_CGN_D1
template <>
void v1_0::HwBlockTypeHelper<v1_0::img_cgn_d1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.cgn_d1_enable = enable;
}
#endif

//
// TDSHP
//
#if EN_TDSHP_P1A
template <>
void v1_0::HwBlockTypeHelper<v1_0::img_tdshp_p1a>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.tdshp_p1a_enable = enable;
}
#endif

#if EN_TDSHP_P1B
template <>
void v1_0::HwBlockTypeHelper<v1_0::img_tdshp_p1b>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.tdshp_p1b_enable = enable;
}
#endif

//
// TNC
//
#if EN_TNC_D1
template <>
void v1_0::HwBlockTypeHelper<v1_0::img_tnc_d1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.tnc_d1_enable = enable;
}
#endif

//
// TNCS
//
#if EN_TNCS_T1
template <>
void v1_0::HwBlockTypeHelper<v1_0::img_tncs_t1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.tncs_t1_tuning_enable = enable;
}
#endif

//
// TCYS
//
#if EN_TCYS_R1
template <>
void v1_0::HwBlockTypeHelper<v1_0::cam_tcys_r1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_cam_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.tcys_enable = enable;
}
#endif
#if EN_TCYS_R1W
template <>
void v1_0::HwBlockTypeHelper<v1_0::cam_tcys_r1w>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_cam_uapi_meta_raw_stats_w_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.tcys_enable = enable;
}
#endif

//
// TNR
//
#if EN_TNR_D1
template <>
void v1_0::HwBlockTypeHelper<v1_0::img_tnr_d1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.tnr_d1_enable = enable;
}
#endif

//
// ME
//
#if EN_ME_E1
template <>
void v1_0::HwBlockTypeHelper<v1_0::img_me_e1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.me_e1_enable = enable;
}
#endif

//
// ME (FWMM)
//
#if EN_MM_E1
template <>
void v1_0::HwBlockTypeHelper<v1_0::img_mm_e1>::BaseClass::setTopEnable(
    bool /* enable */,
    TuningBuffer* /* tbuf */) {}
#endif

//
// TCC
//
#if EN_TCC_P1A
template <>
void v1_0::HwBlockTypeHelper<v1_0::img_tcc_p1a>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.tcc_p1a_enable = enable;
}
#endif

//
// TCC
//
#if EN_TCC_P1B
template <>
void v1_0::HwBlockTypeHelper<v1_0::img_tcc_p1b>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.tcc_p1b_enable = enable;
}
#endif

//
// DRZ8T
//
#if EN_DRZ8T_P1A
template <>
void v1_0::HwBlockTypeHelper<v1_0::img_drz8t_p1a>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.drz8t_p1a_tuning_enable = enable;
}
#endif

//
// DRZ8T
//
#if EN_DRZ8T_P1B
template <>
void v1_0::HwBlockTypeHelper<v1_0::img_drz8t_p1b>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.drz8t_p1b_tuning_enable = enable;
}
#endif

//
// URZ6T
//
#if EN_URZ6T_P1A
template <>
void v1_0::HwBlockTypeHelper<v1_0::img_urz6t_p1a>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.urz6t_p1a_tuning_enable = enable;
}
#endif

//
// URZ6T
//
#if EN_URZ6T_P1B
template <>
void v1_0::HwBlockTypeHelper<v1_0::img_urz6t_p1b>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.urz6t_p1b_tuning_enable = enable;
}
#endif

//
// SLK
//
#if EN_SLK_R1
template <>
void v1_0::HwBlockTypeHelper<v1_0::cam_slk_r1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_cam_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  // DM
  bool bSLK_disable_DM_r1 =
      mtk::isphal::GET_PROP("vendor.debug.slk.dm_r1.disable", 0);
  (void)(enable);
#if EN_DM_R1
  buf->prot.dm_r1.DM_SL_CTL.bits.DM_SL_EN &= enable && !bSLK_disable_DM_r1;
#endif
}
#endif

#if EN_SLK_R1W
template <>
void v1_0::HwBlockTypeHelper<v1_0::cam_slk_r1w>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_cam_uapi_meta_raw_stats_w_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  // DM
  bool bSLK_disable_DM_r1 =
      mtk::isphal::GET_PROP("vendor.debug.slk.dm_r1.disable", 0);
  (void)(enable);
#if EN_DM_R1
  buf->prot.dm_r1.DM_SL_CTL.bits.DM_SL_EN &= enable && !bSLK_disable_DM_r1;
#endif
}
#endif

#if EN_SLK_T1
template <>
void v1_0::HwBlockTypeHelper<v1_0::img_slk_t1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  // DM
  bool bSLK_disable_DM_t1 =
      mtk::isphal::GET_PROP("vendor.debug.slk.dm_t1.disable", 0);
  (void)(enable);
#if EN_DM_T1
  buf->prot.dm_t1.DM_SL_CTL.bits.DM_SL_EN &= enable && !bSLK_disable_DM_t1;
#endif
}
#endif

#if EN_SLK_D1
template <>
void v1_0::HwBlockTypeHelper<v1_0::img_slk_d1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  bool bSLK_disable_CNR_d1 =
      mtk::isphal::GET_PROP("vendor.debug.slk.cnr_d1.disable", 0);
  bool bSLK_disable_EE_d1 =
      mtk::isphal::GET_PROP("vendor.debug.slk.ee_d1.disable", 0);
  bool bSLK_disable_SNR_d1 =
      mtk::isphal::GET_PROP("vendor.debug.slk.snr_d1.disable", 0);
  bool bSLK_disable_SNRS_d1 =
      mtk::isphal::GET_PROP("vendor.debug.slk.snrs_d1.disable", 0);
  bool bSLK_disable_TNR_d1 =
      mtk::isphal::GET_PROP("vendor.debug.slk.tnr_d1.disable", 0);

  auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  (void)(enable);
  // CNR
#if EN_CNR_D1
  buf->prot.cnr_d1.CNR_CNR_CTRL.bits.CNR_CNR_SLK_LINK &=
      enable && !bSLK_disable_CNR_d1;
#endif
  // EE
#if EN_EE_D1
  buf->prot.ee_d1.EE_LUMA_SLNK_CTRL.bits.EE_GLUT_LINK_EN &=
      enable && !bSLK_disable_EE_d1;
  buf->prot.ee_d1.EE_CE_SL_CTRL.bits.EE_CE_SLMOD_EN &=
      enable && !bSLK_disable_EE_d1;
#endif
  // SNR
#if EN_SNR_D1
  buf->prot.snr_d1.SNR_CON1.bits.SNR_SLK_LINK &= enable && !bSLK_disable_SNR_d1;
  buf->prot.snr_d1.SNR_CNT_CON.bits.SNR_CNT_SLK_LINK &=
      enable && !bSLK_disable_SNR_d1;
#endif
  // SNRS
#if EN_SNRS_D1
  buf->prot.snrs_d1.SNRS_CON1.bits.SNRS_SLK_LINK &=
      enable && !bSLK_disable_SNRS_d1;
#endif
  // TNR
#if EN_TNR_D1
  buf->prot.tnr_d1.TNR_TEMPORAL.bits.TNR_SLK_EN &=
      enable && !bSLK_disable_TNR_d1;
#endif
}
#endif

#if EN_SLK_P1
template <>
void v1_0::HwBlockTypeHelper<v1_0::img_slk_p1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  bool bSLK_disable_TDSHP_p1a =
      mtk::isphal::GET_PROP("vendor.debug.slk.tdshp_p1a.disable", 0);
  bool bSLK_disable_TDSHP_p1b =
      mtk::isphal::GET_PROP("vendor.debug.slk.tdshp_p1b.disable", 0);
  auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  (void)(enable);
  // TDSHP
#if EN_TDSHP_P1A
  buf->prot.tdshp_p1a.TDSHP_TDSHP_HFC_SLK_0.bits.TDSHP_HFC_SLK_LINK_EN &=
      enable && !bSLK_disable_TDSHP_p1a;
#endif
#if EN_TDSHP_P1B
  buf->prot.tdshp_p1b.TDSHP_TDSHP_HFC_SLK_0.bits.TDSHP_HFC_SLK_LINK_EN &=
      enable && !bSLK_disable_TDSHP_p1b;
#endif
}
#endif

#if EN_SLK_E1
template <>
void v1_0::HwBlockTypeHelper<v1_0::img_slk_e1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  bool bSLK_disable_ME_e1 =
      mtk::isphal::GET_PROP("vendor.debug.slk.me_e1.disable", 0);
  auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  (void)(enable);
  // ME
#if EN_ME_E1
  buf->prot.me_e1.ME_TOP.bits.ME_SLK_EN &= enable && !bSLK_disable_ME_e1;
#endif
}
#endif

  // FM
#if EN_FM_D1
template <>
void v1_0::HwBlockTypeHelper<v1_0::img_fm_d1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.fm_d1_tuning_enable = enable;
}
#endif

//
// DFE
//
#if EN_DFE_T1
template <>
void v1_0::HwBlockTypeHelper<v1_0::img_dfe_t1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.dfe_t1_tuning_enable = enable;
}
#endif

//
// CBN
//
#if EN_CBN_R1
template<>
void v1_0::HwBlockTypeHelper<v1_0::cam_cbn_r1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_cam_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.cbn_tuning_enable = enable;
}
#endif

//
// FBW
//
#if EN_FBW_T1
template <>
void v1_0::HwBlockTypeHelper<v1_0::img_fbw_t1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.fbw_t1_enable = enable;
}
#endif

//
// QMLS
//
#if EN_QMLS_R1
template <>
void v1_0::HwBlockTypeHelper<v1_0::cam_qmls_r1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_cam_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.qmls_enable = enable;
}
#endif

#if EN_QMLS_T1
template <>
void v1_0::HwBlockTypeHelper<v1_0::img_qmls_t1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.qmls_t1_enable = enable;
}
#endif

//
// HDQMLS
//
#if EN_HDQMLS_R1
template <>
void v1_0::HwBlockTypeHelper<v1_0::cam_hdqmls_r1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_cam_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.hdqmls_enable = enable;
}
#endif

#if EN_HDQMLS_T1
template <>
void v1_0::HwBlockTypeHelper<v1_0::img_hdqmls_t1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.hdqmls_t1_enable = enable;
}
#endif

//
// MSYUV
//
#if EN_MSYUV
template <>
void v1_0::HwBlockTypeHelper<v1_0::img_msyuv_d1>::BaseClass::setTopEnable(
    bool /* enable */,
    TuningBuffer* /* tbuf */) {
}
#endif

//
// OBCSYNC
//
#if EN_OBCSYNC
template <>
void v1_0::HwBlockTypeHelper<v1_0::cam_obcsync>::BaseClass::setTopEnable(
    bool /* enable */,
    TuningBuffer* /* tbuf */) {
}
template <>
void v1_0::HwBlockTypeHelper<v1_0::img_obcsync>::BaseClass::setTopEnable(
    bool /* enable */,
    TuningBuffer* /* tbuf */) {
}
#endif
#if EN_OBCSYNCW
template <>
void v1_0::HwBlockTypeHelper<v1_0::cam_obcsyncw>::BaseClass::setTopEnable(
    bool /* enable */,
    TuningBuffer* /* tbuf*/ ) {
}
#endif

//
// FACE
//
template <>
void v1_0::HwBlockTypeHelper<v1_0::img_face>::BaseClass::setTopEnable(
    bool /* enable */,
    TuningBuffer* /* tbuf */) {
}

//
// ToneGain
//
#if EN_TONE_GAIN
template <>
void v1_0::HwBlockTypeHelper<v1_0::img_tonegain>::BaseClass::setTopEnable(
    bool /* enable */,
    TuningBuffer* /* tbuf */) {
}
#endif

//
// QueryIdx
//
template <>
void v1_0::HwBlockTypeHelper<v1_0::img_queryidx>::BaseClass::setTopEnable(
    bool /* enable */,
    TuningBuffer* /* tbuf */) {
}
};  // namespace v1
};  // namespace isphal
};  // namespace mtk
