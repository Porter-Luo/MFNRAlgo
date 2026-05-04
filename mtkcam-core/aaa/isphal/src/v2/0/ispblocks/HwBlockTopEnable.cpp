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

#include <HwBlock.h>
#include <ispblocks/HwBlockACTS.h>
#include <ispblocks/HwBlockAKS.h>
#include <ispblocks/HwBlockBPC.h>
#include <ispblocks/HwBlockC2G.h>
#include <ispblocks/HwBlockCAC.h>
#include <ispblocks/HwBlockCCM.h>
#include <ispblocks/HwBlockCNR.h>
#include <ispblocks/HwBlockDGN.h>
#include <ispblocks/HwBlockDM.h>
#include <ispblocks/HwBlockDRZH2N.h>
#include <ispblocks/HwBlockDRZS4N.h>
#include <ispblocks/HwBlockDRZS8T.h>
#if !defined(ISP_HAL_MT6983) && !defined(ISP_HAL_MT6879) && \
    !defined(ISP_HAL_MT6895)
#include <ispblocks/HwBlockRZH4N6T.h>
#else
#include <ispblocks/HwBlockDRZ8T.h>
#include <ispblocks/HwBlockTCC.h>
#include <ispblocks/HwBlockURZ6T.h>
#endif
#include <ispblocks/HwBlockEE.h>
#ifndef ISP_HAL_MT6879
#include <ispblocks/HwBlockFRZ.h>
#endif
#include <ispblocks/HwBlockFUS.h>
#include <ispblocks/HwBlockG2C.h>
#include <ispblocks/HwBlockG2CX.h>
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
#if SUPPORT_QuadBayer == 1
#include <ispblocks/HwBlockQBPC.h>
#include <ispblocks/HwBlockQRM.h>
#endif
#include <ispblocks/HwBlockREC.h>
#include <ispblocks/HwBlockSNR.h>
#include <ispblocks/HwBlockSNRS.h>
#include <ispblocks/HwBlockTCY.h>
#include <ispblocks/HwBlockTDSHP.h>
#include <ispblocks/HwBlockTNC.h>
#include <ispblocks/HwBlockTNCS.h>
#if defined(ISP_HAL_MT6983) || defined(ISP_HAL_MT6879) || \
    defined(ISP_HAL_MT6895)
#include <ispblocks/HwBlockTNCSC.h>
#endif
#include <ispblocks/HwBlockTNR.h>
#include <ispblocks/HwBlockTSFS.h>
#include <ispblocks/HwBlockWB.h>
#if defined(ISP_HAL_MT6983) || defined(ISP_HAL_MT6879) || \
    defined(ISP_HAL_MT6895)
#include <ispblocks/HwBlockWPE.h>
#endif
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
template <>
void v1_0::HwBlockTypeHelper<v1_0::img_aks_d1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.aks_d1_enable = enable;
}

//
// BPC
//
template <>
void v1_0::HwBlockTypeHelper<v1_0::cam_bpc_r1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_cam_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.bpc_r1_enable = enable;
}

template <>
void v1_0::HwBlockTypeHelper<v1_0::cam_bpc_r2>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_cam_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.bpc_r2_enable = enable;
}

#ifndef ISP_HAL_MT6879
template <>
void v1_0::HwBlockTypeHelper<v1_0::cam_bpc_r3>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_cam_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.bpc_r3_enable = enable;
}
#endif

#ifndef TRAW_WO_RAW_MOD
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
template <>
void v1_0::HwBlockTypeHelper<v1_0::img_c2g_t1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.c2g_t1_enable = enable;
}

//
// CAC
//
#if SUPPORT_CAC == 1  // for no cac
template <>
void v1_0::HwBlockTypeHelper<v1_0::cam_cac_r1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_cam_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.cac_enable = enable;
}
#ifndef TRAW_WO_RAW_MOD
template <>
void v1_0::HwBlockTypeHelper<v1_0::img_cac_t1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.cac_t1_enable = enable;
}
#endif
#endif

//
// CCM
//
template <>
void v1_0::HwBlockTypeHelper<v1_0::cam_ccm_r1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_cam_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.ccm_r1_enable = enable;
}

template <>
void v1_0::HwBlockTypeHelper<v1_0::cam_ccm_r2>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_cam_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.ccm_r2_enable = enable;
}

template <>
void v1_0::HwBlockTypeHelper<v1_0::cam_ccm_r3>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_cam_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.ccm_r3_enable = enable;
}

template <>
void v1_0::HwBlockTypeHelper<v1_0::img_ccm_t1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.ccm_t1_enable = enable;
}

//
// CNR
//
template <>
void v1_0::HwBlockTypeHelper<v1_0::img_cnr_d1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.cnr_d1_enable = enable;
}

//
// DGN
//
template <>
void v1_0::HwBlockTypeHelper<v1_0::cam_dgn_r1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_cam_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->dgn_enable = enable;
}

#ifndef TRAW_WO_RAW_MOD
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
template <>
void v1_0::HwBlockTypeHelper<v1_0::cam_dm_r1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_cam_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.dm_tuning_enable = enable;
}

template <>
void v1_0::HwBlockTypeHelper<v1_0::img_dm_t1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.dm_t1_tuning_enable = enable;
}

//
// EE
//
template <>
void v1_0::HwBlockTypeHelper<v1_0::img_ee_d1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.ee_d1_enable = enable;
}

//
// FRZ
//
#ifndef ISP_HAL_MT6879
template <>
void v1_0::HwBlockTypeHelper<v1_0::cam_frz_r1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_cam_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  // buf->prot.frz_tuning_enable = enable;
}
#endif

//
// FUS
//
template <>
void v1_0::HwBlockTypeHelper<v1_0::cam_fus_r1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_cam_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.fus_enable = enable;
}

//
// G2C
//
template <>
void v1_0::HwBlockTypeHelper<v1_0::cam_g2c_r1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_cam_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.g2c_r1_enable = enable;
}

template <>
void v1_0::HwBlockTypeHelper<v1_0::cam_g2c_r2>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_cam_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.g2c_r2_enable = enable;
}

template <>
void v1_0::HwBlockTypeHelper<v1_0::cam_g2c_r3>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_cam_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.g2c_r3_enable = enable;
}

//
// G2CX
//
template <>
void v1_0::HwBlockTypeHelper<v1_0::img_g2cx_t1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.g2cx_t1_enable = enable;
}

//
// GGM
//
template <>
void v1_0::HwBlockTypeHelper<v1_0::cam_ggm_r1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_cam_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.ggm_r1_tuning_enable = enable;
}

template <>
void v1_0::HwBlockTypeHelper<v1_0::cam_ggm_r2>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_cam_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.ggm_r2_tuning_enable = enable;
}

template <>
void v1_0::HwBlockTypeHelper<v1_0::cam_ggm_r3>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_cam_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.ggm_r3_tuning_enable = enable;
}

template <>
void v1_0::HwBlockTypeHelper<v1_0::img_ggm_t1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.ggm_t1_tuning_enable = enable;
}

//
// HLR
//
template <>
void v1_0::HwBlockTypeHelper<v1_0::cam_hlr_r1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_cam_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.hlr_enable = enable;
}

#ifndef TRAW_WO_RAW_MOD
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
// IGGM
//
template <>
void v1_0::HwBlockTypeHelper<v1_0::img_iggm_t1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.iggm_t1_enable = enable;
}

//
// LSC
//
template <>
void v1_0::HwBlockTypeHelper<v1_0::cam_lsc_r1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_cam_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.lsc_enable = enable;
}

#ifndef TRAW_WO_RAW_MOD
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
template <>
void v1_0::HwBlockTypeHelper<v1_0::cam_ltm_r1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_cam_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.ltm_enable = enable;
}

#ifndef TRAW_WO_RAW_MOD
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
template <>
void v1_0::HwBlockTypeHelper<v1_0::cam_ltms_r1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_cam_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.ltms_enable = enable;
}

//
// NDG
//
template <>
void v1_0::HwBlockTypeHelper<v1_0::img_ndg_d1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.ndg_d1_enable = enable;
}

//
// OBC
//
template <>
void v1_0::HwBlockTypeHelper<v1_0::cam_obc_r1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_cam_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.obc_r1_enable = enable;
}

template <>
void v1_0::HwBlockTypeHelper<v1_0::cam_obc_r2>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_cam_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.obc_r2_enable = enable;
}

#ifndef ISP_HAL_MT6879
template <>
void v1_0::HwBlockTypeHelper<v1_0::cam_obc_r3>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_cam_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.obc_r3_enable = enable;
}
#endif

#ifndef TRAW_WO_RAW_MOD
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
template <>
void v1_0::HwBlockTypeHelper<v1_0::cam_wb_r1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_cam_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->wb_enable = enable;
}

#ifndef TRAW_WO_RAW_MOD
template <>
void v1_0::HwBlockTypeHelper<v1_0::img_wb_t1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->wb_enable = enable;
}
#endif

#if defined(ISP_HAL_MT6983) || defined(ISP_HAL_MT6879) || \
    defined(ISP_HAL_MT6895)
//
// WPE
//
template <>
void v1_0::HwBlockTypeHelper<v1_0::img_wpe_e1a>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.wpe_e1a_enable = enable;
}

template <>
void v1_0::HwBlockTypeHelper<v1_0::img_wpe_e1b>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.wpe_e1b_enable = enable;
}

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
// ACTS
//
template <>
void v1_0::HwBlockTypeHelper<v1_0::cam_acts_r1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {}

//
// DRZH2N
//
template <>
void v1_0::HwBlockTypeHelper<v1_0::cam_drzh2n_r1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_cam_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.drzh2n_r1_tuning_enable = enable;
}

template <>
void v1_0::HwBlockTypeHelper<v1_0::cam_drzh2n_r2>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_cam_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.drzh2n_r2_tuning_enable = enable;
}

template <>
void v1_0::HwBlockTypeHelper<v1_0::cam_drzh2n_r3>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_cam_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.drzh2n_r3_tuning_enable = enable;
}

template <>
void v1_0::HwBlockTypeHelper<v1_0::cam_drzh2n_r4>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_cam_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.drzh2n_r4_tuning_enable = enable;
}

template <>
void v1_0::HwBlockTypeHelper<v1_0::cam_drzh2n_r5>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_cam_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.drzh2n_r5_tuning_enable = enable;
}

template <>
void v1_0::HwBlockTypeHelper<v1_0::cam_drzh2n_r6>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_cam_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.drzh2n_r6_tuning_enable = enable;
}

template <>
void v1_0::HwBlockTypeHelper<v1_0::cam_drzh2n_r7>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_cam_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.drzh2n_r7_tuning_enable = enable;
}

template <>
void v1_0::HwBlockTypeHelper<v1_0::cam_drzh2n_r8>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_cam_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.drzh2n_r8_tuning_enable = enable;
}

template <>
void v1_0::HwBlockTypeHelper<v1_0::img_drzh2n_d1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.drzh2n_d1_tuning_enable = enable;
}

template <>
void v1_0::HwBlockTypeHelper<v1_0::img_drzh2n_t1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.drzh2n_t1_tuning_enable = enable;
}

template <>
void v1_0::HwBlockTypeHelper<v1_0::img_drzh2n_t2>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.drzh2n_t2_tuning_enable = enable;
}

template <>
void v1_0::HwBlockTypeHelper<v1_0::img_drzh2n_t3>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.drzh2n_t3_tuning_enable = enable;
}

template <>
void v1_0::HwBlockTypeHelper<v1_0::img_drzh2n_t4>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.drzh2n_t4_tuning_enable = enable;
}

template <>
void v1_0::HwBlockTypeHelper<v1_0::img_drzh2n_t5>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.drzh2n_t5_tuning_enable = enable;
}

template <>
void v1_0::HwBlockTypeHelper<v1_0::img_drzh2n_t6>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.drzh2n_t6_tuning_enable = enable;
}

#if defined(ISP_HAL_MT6983) || defined(ISP_HAL_MT6879) || \
    defined(ISP_HAL_MT6895)
#if SUPPORT_XTRAW == 1
template <>
void v1_0::HwBlockTypeHelper<v1_0::img_drzh2n_t7>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.drzh2n_t7_tuning_enable = enable;
}

template <>
void v1_0::HwBlockTypeHelper<v1_0::img_drzh2n_t8>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.drzh2n_t8_tuning_enable = enable;
}

template <>
void v1_0::HwBlockTypeHelper<v1_0::img_drzh2n_t9>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.drzh2n_t9_tuning_enable = enable;
}
#endif
#endif

//
// DRZS4N
//
template <>
void v1_0::HwBlockTypeHelper<v1_0::cam_drzs4n_r1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_cam_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.drzs4n_r1_tuning_enable = enable;
}

template <>
void v1_0::HwBlockTypeHelper<v1_0::cam_drzs4n_r2>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_cam_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.drzs4n_r2_tuning_enable = enable;
}

template <>
void v1_0::HwBlockTypeHelper<v1_0::cam_drzs4n_r3>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_cam_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.drzs4n_r3_tuning_enable = enable;
}

#if defined(ISP_HAL_MT6983) || defined(ISP_HAL_MT6879) || \
    defined(ISP_HAL_MT6895)
#if SUPPORT_XTRAW == 1
template <>
void v1_0::HwBlockTypeHelper<v1_0::img_drzs4n_t1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.drzs4n_t1_tuning_enable = enable;
}
#endif
#endif

//
// DRZS8T
//
template <>
void v1_0::HwBlockTypeHelper<v1_0::cam_drzs8t_r1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_cam_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.drzs8t_r1_tuning_enable = enable;
}

template <>
void v1_0::HwBlockTypeHelper<v1_0::cam_drzs8t_r2>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_cam_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.drzs8t_r2_tuning_enable = enable;
}

template <>
void v1_0::HwBlockTypeHelper<v1_0::img_drzs8t_d1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.drzs8t_d1_tuning_enable = enable;
}

#if defined(ISP_HAL_MT6983) || defined(ISP_HAL_MT6879) || \
    defined(ISP_HAL_MT6895)
#if SUPPORT_XTRAW == 1
template <>
void v1_0::HwBlockTypeHelper<v1_0::img_drzs8t_t1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.drzs8t_t1_tuning_enable = enable;
}
#endif
#endif

//
// HPX
//
template <>
void v1_0::HwBlockTypeHelper<v1_0::img_hpx_d1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.hpx_d1_enable = enable;
}

template <>
void v1_0::HwBlockTypeHelper<v1_0::img_hpx_d2>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.hpx_d2_enable = enable;
}
#if SUPPORT_QuadBayer == 1
//
// QBPC
//
template <>
void v1_0::HwBlockTypeHelper<v1_0::img_qbpc_t1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.qbpc_t1_enable = enable;
}
#if defined(ISP_HAL_MT6983) || defined(ISP_HAL_MT6895)
//
// QBPC
//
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
template <>
void v1_0::HwBlockTypeHelper<v1_0::img_rec_d1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.rec_d1_tuning_enable = enable;
}

//
// DRZS8T
//
#if !defined(ISP_HAL_MT6983) && !defined(ISP_HAL_MT6879) && \
    !defined(ISP_HAL_MT6895)  // for no rzh4n6t
template <>
void v1_0::HwBlockTypeHelper<v1_0::img_rzh4n6t_p1a>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.rzh4n6t_p1a_tuning_enable = enable;
}

template <>
void v1_0::HwBlockTypeHelper<v1_0::img_rzh4n6t_p1b>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.rzh4n6t_p1b_tuning_enable = enable;
}
#endif

//
// SNR
//
template <>
void v1_0::HwBlockTypeHelper<v1_0::img_snr_d1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.snr_d1_enable = enable;
}

//
// SNRS
//
template <>
void v1_0::HwBlockTypeHelper<v1_0::img_snrs_d1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.snrs_d1_enable = enable;
}

//
// TCY
//
template <>
void v1_0::HwBlockTypeHelper<v1_0::cam_tcy_r1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_cam_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.tcy_r1_enable = enable;
}

template <>
void v1_0::HwBlockTypeHelper<v1_0::cam_tcy_r2>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_cam_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.tcy_r2_enable = enable;
#if defined(ISP_HAL_MT8195)
  buf->prot.tncs_r1_enable = true;  // always enable for me algo
#endif
}

template <>
void v1_0::HwBlockTypeHelper<v1_0::img_tcy_d1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.tcy_d1_enable = enable;
}

template <>
void v1_0::HwBlockTypeHelper<v1_0::img_tcy_d2>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.tcy_d2_enable = enable;
}

template <>
void v1_0::HwBlockTypeHelper<v1_0::img_tcy_t1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.tcy_t1_enable = enable;
}

#if defined(ISP_HAL_MT6983) || defined(ISP_HAL_MT6879) || \
    defined(ISP_HAL_MT6895)
template <>
void v1_0::HwBlockTypeHelper<v1_0::cam_tcy_r3>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_cam_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.tcy_r3_enable = enable;
}

#if SUPPORT_XTRAW == 1
template <>
void v1_0::HwBlockTypeHelper<v1_0::img_tcy_t2>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.tcy_t2_enable = enable;
}

template <>
void v1_0::HwBlockTypeHelper<v1_0::img_tcy_t3>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.tcy_t3_enable = enable;
}

template <>
void v1_0::HwBlockTypeHelper<v1_0::img_tcy_t4>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.tcy_t4_enable = enable;
}
#endif
#endif

//
// TDSHP
//
template <>
void v1_0::HwBlockTypeHelper<v1_0::img_tdshp_p1a>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.tdshp_p1a_enable = enable;
}

template <>
void v1_0::HwBlockTypeHelper<v1_0::img_tdshp_p1b>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.tdshp_p1b_enable = enable;
}

//
// TNC
//
template <>
void v1_0::HwBlockTypeHelper<v1_0::img_tnc_d1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.tnc_d1_enable = enable;
}

//
// TNCS
//

template <>
void v1_0::HwBlockTypeHelper<v1_0::img_tncs_t1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.tncs_t1_tuning_enable = enable;
}
#if defined(ISP_HAL_MT6983) || defined(ISP_HAL_MT6879) || \
    defined(ISP_HAL_MT6895)
template <>
void v1_0::HwBlockTypeHelper<v1_0::cam_tncs_r1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_cam_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.tncs_r1_enable = enable;
}
template <>
void v1_0::HwBlockTypeHelper<v1_0::img_tncs_d1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.tncs_d1_tuning_enable = enable;
}
#endif

//
// TNCSC
//

#if defined(ISP_HAL_MT6983) || defined(ISP_HAL_MT6879) || \
    defined(ISP_HAL_MT6895)
template <>
void v1_0::HwBlockTypeHelper<v1_0::img_tncsc_d1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.tncsc_d1_enable = enable;
}
#endif

//
// TNR
//
template <>
void v1_0::HwBlockTypeHelper<v1_0::img_tnr_d1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.tnr_d1_enable = enable;
}

//
// ME
//
template <>
void v1_0::HwBlockTypeHelper<v1_0::img_me_e1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.me_e1_enable = enable;
}

//
// ME (FWMM)
//
template <>
void v1_0::HwBlockTypeHelper<v1_0::img_mm_e1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {}

//
// TSFS
//
template <>
void v1_0::HwBlockTypeHelper<v1_0::cam_tsfs_r1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_cam_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  // buf->prot.tsfs_r1_enable = enable;
}

#if defined(ISP_HAL_MT6983) || defined(ISP_HAL_MT6879) || \
    defined(ISP_HAL_MT6895)
//
// TCC
//
template <>
void v1_0::HwBlockTypeHelper<v1_0::img_tcc_p1a>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.tcc_p1a_enable = enable;
}

//
// TCC
//
template <>
void v1_0::HwBlockTypeHelper<v1_0::img_tcc_p1b>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.tcc_p1b_enable = enable;
}

//
// DRZ8T
//
template <>
void v1_0::HwBlockTypeHelper<v1_0::img_drz8t_p1a>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.drz8t_p1a_tuning_enable = enable;
}

//
// DRZ8T
//
template <>
void v1_0::HwBlockTypeHelper<v1_0::img_drz8t_p1b>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.drz8t_p1b_tuning_enable = enable;
}

//
// URZ6T
//
template <>
void v1_0::HwBlockTypeHelper<v1_0::img_urz6t_p1a>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.urz6t_p1a_tuning_enable = enable;
}

//
// URZ6T
//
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
template <>
void v1_0::HwBlockTypeHelper<v1_0::cam_slk_r1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  auto buf = reinterpret_cast<mtk_cam_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  // DM
  bool bSLK_disable_DM_r1 =
      mtk::isphal::GET_PROP("vendor.debug.slk.dm_r1.disable", 0);
  buf->prot.dm_r1.DM_SL_CTL.bits.DM_SL_EN &= enable && !bSLK_disable_DM_r1;
}

template <>
void v1_0::HwBlockTypeHelper<v1_0::img_slk_d1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
  bool bSLK_disable_CNR_d1 =
      mtk::isphal::GET_PROP("vendor.debug.slk.cnr_d1.disable", 0);
  bool bSLK_disable_DM_d1 =
      mtk::isphal::GET_PROP("vendor.debug.slk.dm_d1.disable", 0);
  bool bSLK_disable_EE_d1 =
      mtk::isphal::GET_PROP("vendor.debug.slk.ee_d1.disable", 0);
  bool bSLK_disable_ME_e1 =
      mtk::isphal::GET_PROP("vendor.debug.slk.me_e1.disable", 0);
  bool bSLK_disable_SNR_d1 =
      mtk::isphal::GET_PROP("vendor.debug.slk.snr_d1.disable", 0);
  bool bSLK_disable_SNRS_d1 =
      mtk::isphal::GET_PROP("vendor.debug.slk.snrs_d1.disable", 0);
  bool bSLK_disable_TNR_d1 =
      mtk::isphal::GET_PROP("vendor.debug.slk.tnr_d1.disable", 0);
  bool bSLK_disable_TDSHP_p1a =
      mtk::isphal::GET_PROP("vendor.debug.slk.tdshp_p1a.disable", 0);
  bool bSLK_disable_TDSHP_p1b =
      mtk::isphal::GET_PROP("vendor.debug.slk.tdshp_p1b.disable", 0);

  auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  // CNR
  buf->prot.cnr_d1.CNR_CNR_CTRL.bits.CNR_CNR_SLK_LINK &=
      enable && !bSLK_disable_CNR_d1;
  buf->prot.cnr_d1_param.cnr_cnr_slk_link &= enable && !bSLK_disable_CNR_d1;
  buf->prot.cnr_d1.CNR_CCR_CON.bits.CNR_CCR_SLK_LINK &=
      enable && !bSLK_disable_CNR_d1;
  // DM
  buf->prot.dm_t1.DM_SL_CTL.bits.DM_SL_EN &= enable && !bSLK_disable_DM_d1;
  // EE
  buf->prot.ee_d1.EE_LUMA_SLNK_CTRL.bits.EE_GLUT_LINK_EN &=
      enable && !bSLK_disable_EE_d1;
  buf->prot.ee_d1.EE_CE_SL_CTRL.bits.EE_CE_SLMOD_EN &=
      enable && !bSLK_disable_EE_d1;
  // ME
  buf->prot.me_e1.ME_TOP.bits.ME_SLK_EN &= enable && !bSLK_disable_ME_e1;
  buf->prot.me_e1_param.me_slk_en &= enable && !bSLK_disable_ME_e1;
  // SNR
  buf->prot.snr_d1.SNR_CON1.bits.SNR_SLK_LINK &= enable && !bSLK_disable_SNR_d1;
  buf->prot.snr_d1_param.snr_slk_link &= enable && !bSLK_disable_SNR_d1;
  // SNRS
  buf->prot.snrs_d1.SNRS_CON1.bits.SNRS_SLK_LINK &=
      enable && !bSLK_disable_SNRS_d1;
  // TDSHP
  buf->prot.tdshp_p1a.TDSHP_TDSHP_HFC_SLK_0.bits.TDSHP_HFC_SLK_LINK_EN &=
      enable && !bSLK_disable_TDSHP_p1a;
  buf->prot.tdshp_p1b.TDSHP_TDSHP_HFC_SLK_0.bits.TDSHP_HFC_SLK_LINK_EN &=
      enable && !bSLK_disable_TDSHP_p1b;
  // TNR
  buf->prot.tnr_d1.TNR_TEMPORAL.bits.TNR_SLK_EN &=
      enable && !bSLK_disable_TNR_d1;
}

//
// MSYUV
//
template <>
void v1_0::HwBlockTypeHelper<v1_0::img_msyuv_d1>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
}

//
// OBCSYNC
//
template <>
void v1_0::HwBlockTypeHelper<v1_0::cam_obcsync>::BaseClass::setTopEnable(
    bool enable,
    TuningBuffer* tbuf) {
}


};  // namespace v1
};  // namespace isphal
};  // namespace mtk
