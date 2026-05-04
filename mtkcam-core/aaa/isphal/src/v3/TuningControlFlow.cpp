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

// Utils
#define LOG_TAG "halisp-TuningControlFlow"
#include <isphal/utils/PropertyStrings.h>
#include <isphalimp/utils/Log.h>
#include <isphalimp/utils/Properties.h>  // mtk::isphal::GET_PROP
#include <Log_util.h>

// For systrace
#include <aaa_trace.h>
#include <mtkcam-interfaces/utils/std/Trace.h>

// Tuning flow controls
#include <TopCtrlMgr.h>
#include <TuningCacheMgr.h>
#include <TuningControlFlow.h>
#include <ispblocks/HwBlocks.h>
#include <tuning/TuningDataProvider.h>
#include <ITuningDataProvider.h>
#include <private/aaa_utils.h>
// nvram
#include <camera_custom_isp_nvram.h>
#include <nvbuf_util.h>

// Dynamic Algo Manager
#include <ccm_mgr/ccm_mgr.h>
#include <fus_mgr/fus_mgr.h>
#include <ggm_mgr/ggm_mgr.h>
#include <gma_mgr/gma_mgr.h>
#include <hlr_mgr/hlr_mgr.h>
#include <isplsc_mgr/isplsc_mgr.h>
#include <ispltm_mgr/ispltm_mgr.h>
#include <ispme_tcy_mgr/ispme_tcy_mgr.h>
#include <me_mgr/me_mgr.h>
#include <mm_mgr/mm_mgr.h>
#include <msyuv_mgr/msyuv_mgr.h>
#include <tnc_mgr/tnc_mgr.h>
#include <tnr_mgr/tnr_mgr.h>
#include <rnr_mgr/rnr_mgr.h>
#include <ai_color_mgr/ai_color_mgr.h>
#include <face_mgr/face_mgr.h>
#include <cac_mgr/cac_mgr.h>

// C++ std
#include <errno.h>  // EINVAL
#include <array>    // std::array
#include <cassert>  // assert
#include <memory>
#include <string>
#include <tuple>  // for std: tuple
#include <unordered_map>
#include <utility>  // for std: pair
#include <vector>

static bool s_bTraceEnable = false;

#define TUNING_TRACE_BEGIN(...)            \
  do {                                  \
    if (s_bTraceEnable) {               \
      CAM_TRACE_FMT_BEGIN(__VA_ARGS__); \
    }                                   \
  } while (0)
#define TUNING_TRACE_END()    \
  do {                     \
    if (s_bTraceEnable) {  \
      CAM_TRACE_FMT_END(); \
    }                      \
  } while (0)


namespace mtk {
namespace isphal {
namespace v1 {

#define TUNING_CF_PER (0x1 << 0)

#define ISP_PIPE_ELEMENT(V, T, N, B)                                          \
  std::make_tuple(std::shared_ptr<mtk::isphal::v1::IspBlock>(                 \
                      std::make_shared<mtk::isphal::V::T<mtk::isphal::V::N>>( \
                          mtk::isphal::v1::constructHwBlock(                  \
                              {sensor_idx, user_id, logEN, #N,                \
                               getIndexOfHwBlock(#N), IspTuningCustom}))),    \
                  #N, B)

std::shared_ptr<v1::TuningControlFlow> TuningControlFlow::createInstance(
    mtk::isphal::v1_0::IspInitControl initCtrl,
    v1_0::IspPipe pipe) {
  return std::make_shared<TuningControlFlow>(initCtrl, pipe);
}

// keep mapping of int32 and string
static std::mutex g_index_lock;
static uint32_t g_hwblock_group_count;
static std::unordered_map<std::string, uint32_t> g_hwblock_map;

static std::atomic<uint32_t> g_debug_flag;
static int adb_flag;
static uint32_t getIndexOfHwBlock(std::string block_name) {
  std::lock_guard<std::mutex> lock(g_index_lock);

  if (g_hwblock_map[block_name] == 0) {
    g_hwblock_group_count++;

    g_hwblock_map[block_name] = g_hwblock_group_count;

    return g_hwblock_group_count;
  } else {
    return g_hwblock_map[block_name];
  }
}

uint32_t TuningControlFlow::getTotalModuleCount() {
  return g_hwblock_group_count;
}

int updateIspFeatureTopControls(size_t sensor_idx,
                                uint64_t user_id,
                                v1_0::IspPipe pipe,
                                mtk::isphal::v1_0::IspBlockControl* ctrl,
                                TopCtrlMgr* topctrlmgr);

void updateIspControlsByMetaModuleControl(
    size_t sensor_idx,
    size_t sensor_dev,
    mtk::isphal::v1_0::IspBlockControl* ctrl);

int updateIspDebugControls(size_t sensor_idx,
                           size_t sensor_dev,
                           mtk::isphal::v1_0::IspBlockControl* ctrl);

int32_t TuningControlFlow::prepareTopControl(
    size_t sensor_idx,
    size_t sensor_dev,
    uint64_t user_id,
    v1_0::IspPipe pipe,
    mtk::isphal::v1_0::IspBlockControl* ctrl,
    TopCtrlMgr* topctrlmgr) {
  int32_t result = 0;

  result = updateIspFeatureTopControls(
    sensor_idx, user_id, pipe, ctrl, topctrlmgr);
  if (result != 0) {
    HAL_LLE1("update ISP feature top ctrl failed, err=%#x", result);
    assert(0);
  }

  if (adb_flag) {
    result = updateIspDebugControls(sensor_idx, sensor_dev, ctrl);
    if (result != 0) {
      HAL_LLE1("update ISP debug ctrl failed, err=%#x", result);
      assert(0);
    }
  }

  // metadata top control for custom (overWrite setProp command)
  updateIspControlsByMetaModuleControl(sensor_idx, sensor_dev, ctrl);

  return 0;
}

// ISP pipeline: PASS1
std::vector<PipeElement> createIspPipe_Pass1(
    uint32_t sensor_idx,
    uint64_t user_id,
    uint32_t logEN,
    std::shared_ptr<NSIspTuning::IspTuningCustom> IspTuningCustom) {
  std::vector<PipeElement> pipe = {
    // WB for p1 reprocess flow
#if EN_WB_R1
    ISP_PIPE_ELEMENT(v1_0, HwBlockWB, cam_wb_r1, kBatchUnSupport),
#endif
    // OBC
#if EN_OBC_R1
    ISP_PIPE_ELEMENT(v1_0, HwBlockOBC, cam_obc_r1, kBatchUnSupport),
#endif
#if EN_OBC_R2
    ISP_PIPE_ELEMENT(v1_0, HwBlockOBC, cam_obc_r2, kBatchUnSupport),
#endif
#if EN_OBC_R3
    ISP_PIPE_ELEMENT(v1_0, HwBlockOBC, cam_obc_r3, kBatchUnSupport),
#endif
#if EN_OBCSYNC
    ISP_PIPE_ELEMENT(v1_0, HwBlockOBCSYNC, cam_obcsync, kBatchUnSupport),
#endif
    // RNR
#if EN_RNR_R1
    ISP_PIPE_ELEMENT(v1_0, HwBlockRNR, cam_rnr_r1, kBatchUnSupport),
#endif
#if EN_RNR_R2
    ISP_PIPE_ELEMENT(v1_0, HwBlockRNR, cam_rnr_r2, kBatchUnSupport),
#endif
#if EN_RNR_R3
    ISP_PIPE_ELEMENT(v1_0, HwBlockRNR, cam_rnr_r3, kBatchUnSupport),
#endif
    // FUS
    // FUS should be after OBC and RNR
#if EN_FUS_R1
    ISP_PIPE_ELEMENT(v1_0, HwBlockFUS, cam_fus_r1, kBatchUnSupport),
#endif
    // DGN
    // DGN Should be after OBC
#if EN_DGN_R1
    ISP_PIPE_ELEMENT(v1_0, HwBlockDGN, cam_dgn_r1, kBatchUnSupport),
#endif
    // BPC
#if EN_BPC_R1
    ISP_PIPE_ELEMENT(v1_0, HwBlockBPC, cam_bpc_r1, kBatchUnSupport),
#endif
#if EN_BPC_R2
    ISP_PIPE_ELEMENT(v1_0, HwBlockBPC, cam_bpc_r2, kBatchUnSupport),
#endif
#if EN_BPC_R3
    ISP_PIPE_ELEMENT(v1_0, HwBlockBPC, cam_bpc_r3, kBatchUnSupport),
#endif
    // RGBWM
#if EN_RGBWM_R1
    ISP_PIPE_ELEMENT(v1_0, HwBlockRGBWM, cam_rgbwm_r1, kBatchUnSupport),
#endif
  // CAC
#if EN_CAC_R1
    ISP_PIPE_ELEMENT(v1_0, HwBlockCAC, cam_cac_r1, kBatchUnSupport),
#endif
    // CCM
#if EN_CCM_R1
    ISP_PIPE_ELEMENT(v1_0, HwBlockCCM, cam_ccm_r1, kBatchUnSupport),
#endif
#if EN_CCM_R2
    ISP_PIPE_ELEMENT(v1_0, HwBlockCCM, cam_ccm_r2, kBatchUnSupport),
#endif
#if EN_CCM_R3
    ISP_PIPE_ELEMENT(v1_0, HwBlockCCM, cam_ccm_r3, kBatchUnSupport),
#endif
    // DM
#if EN_DM_R1
    ISP_PIPE_ELEMENT(v1_0, HwBlockDM, cam_dm_r1, kBatchUnSupport),
#endif
    // QBPC
#if EN_QBPC_R1
    ISP_PIPE_ELEMENT(v1_0, HwBlockQBPC, cam_qbpc_r1, kBatchUnSupport),
#endif
#if EN_QRM_R1
    ISP_PIPE_ELEMENT(v1_0, HwBlockQRM, cam_qrm_r1, kBatchUnSupport),
#endif
    // G2C
#if EN_G2C_R1
    ISP_PIPE_ELEMENT(v1_0, HwBlockG2C, cam_g2c_r1, kBatchUnSupport),
#endif
#if EN_G2C_R2
    ISP_PIPE_ELEMENT(v1_0, HwBlockG2C, cam_g2c_r2, kBatchUnSupport),
#endif
#if EN_G2C_R3
    ISP_PIPE_ELEMENT(v1_0, HwBlockG2C, cam_g2c_r3, kBatchUnSupport),
#endif
    // GGM
#if EN_GGM_R1
    ISP_PIPE_ELEMENT(v1_0, HwBlockGGM, cam_ggm_r1, kBatchUnSupport),
#endif
#if EN_GGM_R2
    ISP_PIPE_ELEMENT(v1_0, HwBlockGGM, cam_ggm_r2, kBatchUnSupport),
#endif
#if EN_GGM_R3
    ISP_PIPE_ELEMENT(v1_0, HwBlockGGM, cam_ggm_r3, kBatchUnSupport),
#endif
    // HLR
#if EN_HLR_R1
    ISP_PIPE_ELEMENT(v1_0, HwBlockHLR, cam_hlr_r1, kBatchUnSupport),
#endif
    // LTM
#if EN_LTM_R1
    ISP_PIPE_ELEMENT(v1_0, HwBlockLTM, cam_ltm_r1, kBatchUnSupport),
#endif
    // LTMS
#if EN_LTMS_R1
    ISP_PIPE_ELEMENT(v1_0, HwBlockLTMS, cam_ltms_r1, kBatchUnSupport),
#endif
// RRZ: DRZH2N
#if EN_DRZH2N_R1
    ISP_PIPE_ELEMENT(v1_0, HwBlockDRZH2N, cam_drzh2n_r1, kBatchUnSupport),
#endif
#if EN_DRZH2N_R2
    ISP_PIPE_ELEMENT(v1_0, HwBlockDRZH2N, cam_drzh2n_r2, kBatchUnSupport),
#endif
#if EN_DRZH2N_R3
    ISP_PIPE_ELEMENT(v1_0, HwBlockDRZH2N, cam_drzh2n_r3, kBatchUnSupport),
#endif
#if EN_DRZH2N_R4
    ISP_PIPE_ELEMENT(v1_0, HwBlockDRZH2N, cam_drzh2n_r4, kBatchUnSupport),
#endif
#if EN_DRZH2N_R5
    ISP_PIPE_ELEMENT(v1_0, HwBlockDRZH2N, cam_drzh2n_r5, kBatchUnSupport),
#endif
#if EN_DRZH2N_R6
    ISP_PIPE_ELEMENT(v1_0, HwBlockDRZH2N, cam_drzh2n_r6, kBatchUnSupport),
#endif
#if EN_DRZH2N_R7
    ISP_PIPE_ELEMENT(v1_0, HwBlockDRZH2N, cam_drzh2n_r7, kBatchUnSupport),
#endif
#if EN_DRZH2N_R8
    ISP_PIPE_ELEMENT(v1_0, HwBlockDRZH2N, cam_drzh2n_r8, kBatchUnSupport),
#endif
#if EN_DRZH2N_R11
    ISP_PIPE_ELEMENT(v1_0, HwBlockDRZH2N, cam_drzh2n_r11, kBatchUnSupport),
#endif
#if EN_DRZH2N_R12
    ISP_PIPE_ELEMENT(v1_0, HwBlockDRZH2N, cam_drzh2n_r12, kBatchUnSupport),
#endif
    // RRZ: DRZH4N
#if EN_DRZS4N_R1
    ISP_PIPE_ELEMENT(v1_0, HwBlockDRZS4N, cam_drzs4n_r1, kBatchUnSupport),
#endif
#if EN_DRZS4N_R3
    ISP_PIPE_ELEMENT(v1_0, HwBlockDRZS4N, cam_drzs4n_r3, kBatchUnSupport),
#endif
    // RRZ: DRZS8T
#if EN_DRZS8T_R1
    ISP_PIPE_ELEMENT(v1_0, HwBlockDRZS8T, cam_drzs8t_r1, kBatchUnSupport),
#endif
#if EN_DRZS8T_R2
    ISP_PIPE_ELEMENT(v1_0, HwBlockDRZS8T, cam_drzs8t_r2, kBatchUnSupport),
#endif
    // TCY
#if EN_TCY_R1
    ISP_PIPE_ELEMENT(v1_0, HwBlockTCY, cam_tcy_r1, kBatchUnSupport),
#endif
#if EN_TCY_R2
    ISP_PIPE_ELEMENT(v1_0, HwBlockTCY, cam_tcy_r2, kBatchUnSupport),
#endif
    // CGN
#if EN_CGN_R1
    ISP_PIPE_ELEMENT(v1_0, HwBlockCGN, cam_cgn_r1, kBatchUnSupport),
#endif
    // TCYS
#if EN_TCYS_R1
    ISP_PIPE_ELEMENT(v1_0, HwBlockTCYS, cam_tcys_r1, kBatchUnSupport),
#endif
    // SLK
#if EN_SLK_R1
    ISP_PIPE_ELEMENT(v1_0, HwBlockSLK, cam_slk_r1, kBatchUnSupport),
#endif

    // LSC
#if EN_LSC_R1
    ISP_PIPE_ELEMENT(v1_0, HwBlockLSC, cam_lsc_r1, kBatchUnSupport),
#endif
  };
  return pipe;
}

// ISP pipeline: PASS1
std::vector<PipeElement> createIspPipe_Pass1WPath(
    uint32_t sensor_idx,
    uint64_t user_id,
    uint32_t logEN,
    std::shared_ptr<NSIspTuning::IspTuningCustom> IspTuningCustom) {
  std::vector<PipeElement> pipe = {
    // OBC
#if EN_OBC_R1W
    ISP_PIPE_ELEMENT(v1_0, HwBlockOBC, cam_obc_r1w, kBatchUnSupport),
#endif
#if EN_OBC_R2W
    ISP_PIPE_ELEMENT(v1_0, HwBlockOBC, cam_obc_r2w, kBatchUnSupport),
#endif
#if EN_OBC_R3W
    ISP_PIPE_ELEMENT(v1_0, HwBlockOBC, cam_obc_r3w, kBatchUnSupport),
#endif
#if EN_OBCSYNC
    ISP_PIPE_ELEMENT(v1_0, HwBlockOBCSYNC, cam_obcsync, kBatchUnSupport),
#endif
    // RNR
#if EN_RNR_R1W
    ISP_PIPE_ELEMENT(v1_0, HwBlockRNR, cam_rnr_r1w, kBatchUnSupport),
#endif
#if EN_RNR_R2W
    ISP_PIPE_ELEMENT(v1_0, HwBlockRNR, cam_rnr_r2w, kBatchUnSupport),
#endif
#if EN_RNR_R3W
    ISP_PIPE_ELEMENT(v1_0, HwBlockRNR, cam_rnr_r3w, kBatchUnSupport),
#endif
    // FUS
    // FUS should be after OBC and RNR
#if EN_FUS_R1W
    ISP_PIPE_ELEMENT(v1_0, HwBlockFUS, cam_fus_r1w, kBatchUnSupport),
#endif
#if EN_DGN_R1W
    ISP_PIPE_ELEMENT(v1_0, HwBlockDGN, cam_dgn_r1w, kBatchUnSupport),
#endif
    // BPC
#if EN_BPC_R1W
    ISP_PIPE_ELEMENT(v1_0, HwBlockBPC, cam_bpc_r1w, kBatchUnSupport),
#endif
#if EN_BPC_R2W
    ISP_PIPE_ELEMENT(v1_0, HwBlockBPC, cam_bpc_r2w, kBatchUnSupport),
#endif
#if EN_BPC_R3W
    ISP_PIPE_ELEMENT(v1_0, HwBlockBPC, cam_bpc_r3w, kBatchUnSupport),
#endif
    // CCM
#if EN_CCM_R3W
    ISP_PIPE_ELEMENT(v1_0, HwBlockCCM, cam_ccm_r3w, kBatchUnSupport),
#endif
    // DM
#if EN_DM_R1W
    ISP_PIPE_ELEMENT(v1_0, HwBlockDM, cam_dm_r1w, kBatchUnSupport),
#endif
    // HLR
#if EN_HLR_R1W
    ISP_PIPE_ELEMENT(v1_0, HwBlockHLR, cam_hlr_r1w, kBatchUnSupport),
#endif
    // LTM
#if EN_LTM_R1W
    ISP_PIPE_ELEMENT(v1_0, HwBlockLTM, cam_ltm_r1w, kBatchUnSupport),
#endif
    // LTMS
#if EN_LTMS_R1W
    ISP_PIPE_ELEMENT(v1_0, HwBlockLTMS, cam_ltms_r1w, kBatchUnSupport),
#endif
    // TCYS
#if EN_TCYS_R1W
    ISP_PIPE_ELEMENT(v1_0, HwBlockTCYS, cam_tcys_r1w, kBatchUnSupport),
#endif
    // SLK
#if EN_SLK_R1W
    ISP_PIPE_ELEMENT(v1_0, HwBlockSLK, cam_slk_r1w, kBatchUnSupport),
#endif
    // LSC
#if EN_LSC_R1W
    ISP_PIPE_ELEMENT(v1_0, HwBlockLSC, cam_lsc_r1w, kBatchUnSupport),
#endif
  };
  return pipe;
}

// ISP pipeline: TRAW
std::vector<PipeElement> createIspPipe_Traw(
    uint32_t sensor_idx,
    uint64_t user_id,
    uint32_t logEN,
    std::shared_ptr<NSIspTuning::IspTuningCustom> IspTuningCustom) {
  std::vector<PipeElement> pipe = {
  /********
   ** TRAW
   ********/
    // Face
    ISP_PIPE_ELEMENT(v1_0, SwBlockFace, img_face, kBatchUnSupport),
    // OBC
#if EN_OBC_T1
    ISP_PIPE_ELEMENT(v1_0, HwBlockOBC, img_obc_t1, kBatchUnSupport),
#endif
#if EN_OBCSYNC
    ISP_PIPE_ELEMENT(v1_0, HwBlockOBCSYNC, img_obcsync, kBatchUnSupport),
#endif
    // BPC
#if EN_BPC_T1
    ISP_PIPE_ELEMENT(v1_0, HwBlockBPC, img_bpc_t1, kBatchUnSupport),
#endif
    // RNR
#if EN_RNR_T1
    ISP_PIPE_ELEMENT(v1_0, HwBlockRNR, img_rnr_t1, kBatchUnSupport),
#endif
    // RGBWM
#if EN_RGBWM_T1
    ISP_PIPE_ELEMENT(v1_0, HwBlockRGBWM, img_rgbwm_t1, kBatchUnSupport),
#endif
  // CAC
#if EN_CAC_T1
    ISP_PIPE_ELEMENT(v1_0, HwBlockCAC, img_cac_t1, kBatchUnSupport),
#endif
    // CCM
#if EN_CCM_T1
    ISP_PIPE_ELEMENT(v1_0, HwBlockCCM, img_ccm_t1, kBatchUnSupport),
#endif
    // TNCS
#if EN_TNCS_T1
    ISP_PIPE_ELEMENT(v1_0, HwBlockTNCS, img_tncs_t1, kBatchUnSupport),
#endif
#if EN_DGN_T1
    // DGN
    ISP_PIPE_ELEMENT(v1_0, HwBlockDGN, img_dgn_t1, kBatchUnSupport),
#endif
    // DM
#if EN_DM_T1
    ISP_PIPE_ELEMENT(v1_0, HwBlockDM, img_dm_t1, kBatchUnSupport),
#endif
    // C2G
#if EN_C2G_T1
    ISP_PIPE_ELEMENT(v1_0, HwBlockC2G, img_c2g_t1, kBatchUnSupport),
#endif
    // GGM
#if EN_GGM_T1
    ISP_PIPE_ELEMENT(v1_0, HwBlockGGM, img_ggm_t1, kBatchUnSupport),
#endif
    // G2C
#if EN_G2C_T1
    ISP_PIPE_ELEMENT(v1_0, HwBlockG2C, img_g2c_t1, kBatchUnSupport),
#endif
#if EN_HLR_T1
    // HLR
    ISP_PIPE_ELEMENT(v1_0, HwBlockHLR, img_hlr_t1, kBatchUnSupport),
#endif
    // IGGM
#if EN_IGGM_T1
    ISP_PIPE_ELEMENT(v1_0, HwBlockIGGM, img_iggm_t1, kBatchUnSupport),
#endif
    // LSC
#if EN_LSC_T1
    ISP_PIPE_ELEMENT(v1_0, HwBlockLSC, img_lsc_t1, kBatchUnSupport),
#endif
    // LTMS
#if EN_LTMS_T1
    ISP_PIPE_ELEMENT(v1_0, HwBlockLTMS, img_ltms_t1, kBatchUnSupport),
#endif
    // LTM
#if EN_LTM_T1
    ISP_PIPE_ELEMENT(v1_0, HwBlockLTM, img_ltm_t1, kBatchUnSupport),
#endif
    // WB
#if EN_WB_T1
    ISP_PIPE_ELEMENT(v1_0, HwBlockWB, img_wb_t1, kBatchUnSupport),
#endif
    // QBPC
#if EN_QBPC_T1
    ISP_PIPE_ELEMENT(v1_0, HwBlockQBPC, img_qbpc_t1, kBatchUnSupport),
#endif
    // QRM
#if EN_QRM_T1
    ISP_PIPE_ELEMENT(v1_0, HwBlockQRM, img_qrm_t1, kBatchUnSupport),
#endif
    // TCY
#if EN_TCY_T1
    ISP_PIPE_ELEMENT(v1_0, HwBlockTCY, img_tcy_t1, kBatchUnSupport),
#endif
#if EN_TCY_T2
    ISP_PIPE_ELEMENT(v1_0, HwBlockTCY, img_tcy_t2, kBatchUnSupport),
#endif
#if EN_TCY_T5
    ISP_PIPE_ELEMENT(v1_0, HwBlockTCY, img_tcy_t5, kBatchUnSupport),
#endif
        // Resizer: DRZH2N
#if EN_DRZH2N_T1
    ISP_PIPE_ELEMENT(v1_0, HwBlockDRZH2N, img_drzh2n_t1, kBatchUnSupport),
#endif
#if EN_DRZH2N_T2
    ISP_PIPE_ELEMENT(v1_0, HwBlockDRZH2N, img_drzh2n_t2, kBatchUnSupport),
#endif
#if EN_DRZH2N_T3
    ISP_PIPE_ELEMENT(v1_0, HwBlockDRZH2N, img_drzh2n_t3, kBatchUnSupport),
#endif
#if EN_DRZH2N_T4
    ISP_PIPE_ELEMENT(v1_0, HwBlockDRZH2N, img_drzh2n_t4, kBatchUnSupport),
#endif
#if EN_DRZH2N_T5
    ISP_PIPE_ELEMENT(v1_0, HwBlockDRZH2N, img_drzh2n_t5, kBatchUnSupport),
#endif
#if EN_DRZH2N_T6
    ISP_PIPE_ELEMENT(v1_0, HwBlockDRZH2N, img_drzh2n_t6, kBatchUnSupport),
#endif
#if EN_DRZH2N_T7
    ISP_PIPE_ELEMENT(v1_0, HwBlockDRZH2N, img_drzh2n_t7, kBatchUnSupport),
#endif
#if EN_DRZH2N_T8
    ISP_PIPE_ELEMENT(v1_0, HwBlockDRZH2N, img_drzh2n_t8, kBatchUnSupport),
#endif
#if EN_DRZH2N_T9
    ISP_PIPE_ELEMENT(v1_0, HwBlockDRZH2N, img_drzh2n_t9, kBatchUnSupport),
#endif
#if EN_DRZS4N_T1
    ISP_PIPE_ELEMENT(v1_0, HwBlockDRZS4N, img_drzs4n_t1, kBatchUnSupport),
#endif
#if EN_DRZS8T_T1
    ISP_PIPE_ELEMENT(v1_0, HwBlockDRZS8T, img_drzs8t_t1, kBatchUnSupport),
#endif
#if EN_DRZF2N_T1
    ISP_PIPE_ELEMENT(v1_0, HwBlockDRZF2N, img_drzf2n_t1, kBatchUnSupport),
#endif
    // SLK
#if EN_SLK_T1
    ISP_PIPE_ELEMENT(v1_0, HwBlockSLK, img_slk_t1, kBatchUnSupport),
#endif
  };
  return pipe;
}

// ISP pipeline: DIP
std::vector<PipeElement> createIspPipe_Dip(
    uint32_t sensor_idx,
    uint64_t user_id,
    uint32_t logEN,
    std::shared_ptr<NSIspTuning::IspTuningCustom> IspTuningCustom) {
  std::vector<PipeElement> pipe = {
    /********
     ** DIP
     ********/
    // Face
    ISP_PIPE_ELEMENT(v1_0, SwBlockFace, img_face, kBatchUnSupport),
    // AKS
#if EN_AKS_D1
    ISP_PIPE_ELEMENT(v1_0, HwBlockAKS, img_aks_d1, kBatchUnSupport),
#endif
    // EE
#if EN_EE_D1
    ISP_PIPE_ELEMENT(v1_0, HwBlockEE, img_ee_d1, kBatchUnSupport),
#endif
    // TNC
#if EN_TNC_D1
    ISP_PIPE_ELEMENT(v1_0, HwBlockTNC, img_tnc_d1, kBatchUnSupport),
#endif
    // NDG
#if EN_NDG_D1
    ISP_PIPE_ELEMENT(v1_0, HwBlockNDG, img_ndg_d1, kBatchUnSupport),
#endif
#if EN_NDG_D2
    ISP_PIPE_ELEMENT(v1_0, HwBlockNDG, img_ndg_d2, kBatchUnSupport),
#endif
#if EN_NDG_D3
    ISP_PIPE_ELEMENT(v1_0, HwBlockNDG, img_ndg_d3, kBatchUnSupport),
#endif
    // HPX
#if EN_HPX_D1
    ISP_PIPE_ELEMENT(v1_0, HwBlockHPX, img_hpx_d1, kBatchUnSupport),
#endif
#if EN_HPX_D2
    ISP_PIPE_ELEMENT(v1_0, HwBlockHPX, img_hpx_d2, kBatchUnSupport),
#endif
    // TNR
#if EN_TNR_D1
    ISP_PIPE_ELEMENT(v1_0, HwBlockTNR, img_tnr_d1, kBatchSwSupport),
#endif
    // REC
#if EN_REC_D1
    ISP_PIPE_ELEMENT(v1_0, HwBlockREC, img_rec_d1, kBatchUnSupport),
#endif
    // SNRS
#if EN_SNRS_D1
    ISP_PIPE_ELEMENT(v1_0, HwBlockSNRS, img_snrs_d1, kBatchUnSupport),
#endif
    // CNR
#if EN_CNR_D1
    ISP_PIPE_ELEMENT(v1_0, HwBlockCNR, img_cnr_d1, kBatchUnSupport),
#endif
    // SNR
#if EN_SNR_D1
    ISP_PIPE_ELEMENT(v1_0, HwBlockSNR, img_snr_d1, kBatchUnSupport),
#endif
    // TCY
#if EN_TCY_D1
    ISP_PIPE_ELEMENT(v1_0, HwBlockTCY, img_tcy_d1, kBatchUnSupport),
#endif
    // CGN
#if EN_CGN_D1
    ISP_PIPE_ELEMENT(v1_0, HwBlockCGN, img_cgn_d1, kBatchUnSupport),
#endif
    // Resizer: DRZH2N
#if EN_DRZH2N_D1
    ISP_PIPE_ELEMENT(v1_0, HwBlockDRZH2N, img_drzh2n_d1, kBatchUnSupport),
#endif
#if EN_DRZH2N_D2
    ISP_PIPE_ELEMENT(v1_0, HwBlockDRZH2N, img_drzh2n_d2, kBatchUnSupport),
#endif
#if EN_DRZS8T_D1
    ISP_PIPE_ELEMENT(v1_0, HwBlockDRZS8T, img_drzs8t_d1, kBatchUnSupport),
#endif
    // SLK
#if EN_SLK_D1
    ISP_PIPE_ELEMENT(v1_0, HwBlockSLK, img_slk_d1, kBatchUnSupport),
#endif
    // MSYUV
#if EN_MSYUV
    ISP_PIPE_ELEMENT(v1_0, HwBlockMSYUV, img_msyuv_d1, kBatchUnSupport),
#endif
    // CSMC
#if EN_CSMC_D1
    ISP_PIPE_ELEMENT(v1_0, HwBlockCSMC, img_csmc_d1, kBatchUnSupport),
#endif
    // CSMCS
#if EN_CSMCS_D1
    ISP_PIPE_ELEMENT(v1_0, HwBlockCSMCS, img_csmcs_d1, kBatchUnSupport),
#endif
  };
  return pipe;
}

// ISP pipeline: PQDIP
std::vector<PipeElement> createIspPipe_PqDip(
    uint32_t sensor_idx,
    uint64_t user_id,
    uint32_t logEN,
    std::shared_ptr<NSIspTuning::IspTuningCustom> IspTuningCustom) {
  std::vector<PipeElement> pipe = {
  /********
   ** PQ-DIP
   ********/
    // Face
    ISP_PIPE_ELEMENT(v1_0, SwBlockFace, img_face, kBatchUnSupport),
  // Resizer: RZH4N6T
#if EN_DRZ8T_P1A
    ISP_PIPE_ELEMENT(v1_0, HwBlockDRZ8T, img_drz8t_p1a, kBatchUnSupport),
#endif
#if EN_DRZ8T_P1B
    ISP_PIPE_ELEMENT(v1_0, HwBlockDRZ8T, img_drz8t_p1b, kBatchUnSupport),
#endif
#if EN_URZ6T_P1A
    ISP_PIPE_ELEMENT(v1_0, HwBlockURZ6T, img_urz6t_p1a, kBatchUnSupport),
#endif
#if EN_URZ6T_P1B
    ISP_PIPE_ELEMENT(v1_0, HwBlockURZ6T, img_urz6t_p1b, kBatchUnSupport),
#endif
#if EN_TCC_P1A
    ISP_PIPE_ELEMENT(v1_0, HwBlockTCC, img_tcc_p1a, kBatchUnSupport),
#endif
#if EN_TCC_P1B
    ISP_PIPE_ELEMENT(v1_0, HwBlockTCC, img_tcc_p1b, kBatchUnSupport),
#endif
    // TDSHP
#if EN_TDSHP_P1A
    ISP_PIPE_ELEMENT(v1_0, HwBlockTDSHP, img_tdshp_p1a, kBatchUnSupport),
#endif
#if EN_TDSHP_P1B
    ISP_PIPE_ELEMENT(v1_0, HwBlockTDSHP, img_tdshp_p1b, kBatchUnSupport),
#endif
    // SLK
#if EN_SLK_P1
    ISP_PIPE_ELEMENT(v1_0, HwBlockSLK, img_slk_p1, kBatchUnSupport),
#endif
  };
  return pipe;
}

// ISP pipeline: ME
std::vector<PipeElement> createIspPipe_Me(
    uint32_t sensor_idx,
    uint64_t user_id,
    uint32_t logEN,
    std::shared_ptr<NSIspTuning::IspTuningCustom> IspTuningCustom) {
  std::vector<PipeElement> pipe = {
    // Face
    ISP_PIPE_ELEMENT(v1_0, SwBlockFace, img_face, kBatchUnSupport),
      // ME
#if EN_MM_E1
      ISP_PIPE_ELEMENT(v1_0, HwBlockMM, img_mm_e1, kBatchUnSupport),
#endif
#if EN_ME_E1
      ISP_PIPE_ELEMENT(v1_0, HwBlockME, img_me_e1, kBatchUnSupport),
#endif
      // SLK
#if EN_SLK_E1
      ISP_PIPE_ELEMENT(v1_0, HwBlockSLK, img_slk_e1, kBatchUnSupport),
#endif
  };
  return pipe;
}

// ISP pipeline: WPE
std::vector<PipeElement> createIspPipe_Wpe(
    uint32_t sensor_idx,
    uint64_t user_id,
    uint32_t logEN,
    std::shared_ptr<NSIspTuning::IspTuningCustom> IspTuningCustom) {
  std::vector<PipeElement> pipe = {
    // Face
    ISP_PIPE_ELEMENT(v1_0, SwBlockFace, img_face, kBatchUnSupport),
    // WPE
#if EN_WPE_E1A
    ISP_PIPE_ELEMENT(v1_0, HwBlockWPE, img_wpe_e1a, kBatchUnSupport),
#endif
#if EN_WPE_E1B
    ISP_PIPE_ELEMENT(v1_0, HwBlockWPE, img_wpe_e1b, kBatchUnSupport),
#endif
#if EN_WPE_E1C
    ISP_PIPE_ELEMENT(v1_0, HwBlockWPE, img_wpe_e1c, kBatchUnSupport),
#endif
  };
  return pipe;
}

// ISP pipeline: MRAW
std::vector<PipeElement> createIspPipe_Mraw(uint32_t sensor_idx,
                                            uint64_t user_id,
                                            uint32_t logEN) {
  std::vector<PipeElement> pipe = {
      // ISP_PIPE_ELEMENT(v1_0, HwBlockMOBC, mraw_mobc, kBatchUnSupport)
  };
  return pipe;
}

// create Dynamic mgrs
bool TuningControlFlow::createDynamicMgrs() {
  std::shared_ptr<CcmMgr> pCcmMgr = nullptr;
  std::shared_ptr<GmaMgr> pGmaMgr = nullptr;
  std::shared_ptr<GgmMgr> pGgmMgr = nullptr;
  std::shared_ptr<TnrMgr> pTnrMgr = nullptr;
  std::shared_ptr<MeMgr> pMeMgr = nullptr;
  std::shared_ptr<MmMgr> pMmMgr = nullptr;
  std::shared_ptr<TncMgr> pTncMgr = nullptr;
  std::shared_ptr<FusMgr> pFusMgr = nullptr;
  std::shared_ptr<MsyuvMgr> pMsyuvMgr = nullptr;
  std::shared_ptr<HlrMgr> pHlrMgr = nullptr;
  std::shared_ptr<IspLscMgr> pIspLscMgr = nullptr;
  std::shared_ptr<IspLtmMgr> pIspLtmMgr = nullptr;
  std::shared_ptr<IspMeTcyMgr> pIspMeTcyMgr = nullptr;
  std::shared_ptr<RnrMgr> pRnrMgr = nullptr;
  std::shared_ptr<AiColorMgr> pAiColorMgr = nullptr;
  std::shared_ptr<FaceMgr> pFaceMgr = nullptr;
  std::shared_ptr<CacMgr> pCacMgr = nullptr;

  {
    CAM_TRACE_NAME("TuningControlFlow_createDynamicMgrs");
    switch (m_pipe) {
      case v1_0::kIspPipe_Pass1:
        pCcmMgr = CcmMgr::createInstance(m_sensor_index, m_user_id,
                                         m_ispTuningCustom.get());
        pGmaMgr = GmaMgr::createInstance(m_sensor_index, m_user_id);
        pGgmMgr = GgmMgr::createInstance(m_sensor_index, m_user_id);
        pFusMgr = FusMgr::createInstance(m_sensor_index);
        pHlrMgr = HlrMgr::createInstance(m_sensor_index, m_user_id);
        pIspLscMgr = IspLscMgr::createInstance(m_sensor_index, m_user_id);
        pIspLtmMgr = IspLtmMgr::createInstance(m_sensor_index, m_user_id);
        pIspMeTcyMgr = IspMeTcyMgr::createInstance(m_sensor_index, m_user_id);
        pRnrMgr = RnrMgr::createInstance(m_sensor_index, m_user_id);
        pCacMgr = CacMgr::createInstance(m_sensor_index, m_user_id);
        break;
      case v1_0::kIspPipe_Traw:
        pCcmMgr = CcmMgr::createInstance(m_sensor_index, m_user_id,
                                         m_ispTuningCustom.get());
        pGmaMgr = GmaMgr::createInstance(m_sensor_index, m_user_id);
        pGgmMgr = GgmMgr::createInstance(m_sensor_index, m_user_id);
        pTncMgr = TncMgr::createInstance(m_sensor_index, m_user_id,
                                         m_ispTuningCustom);
        pHlrMgr = HlrMgr::createInstance(m_sensor_index, m_user_id);
        pIspLscMgr = IspLscMgr::createInstance(m_sensor_index, m_user_id);
        pIspLtmMgr = IspLtmMgr::createInstance(m_sensor_index, m_user_id);
        pIspMeTcyMgr = IspMeTcyMgr::createInstance(m_sensor_index, m_user_id);
        pRnrMgr = RnrMgr::createInstance(m_sensor_index, m_user_id);
        pFaceMgr = FaceMgr::createInstance(m_sensor_index, m_user_id);
        pCacMgr = CacMgr::createInstance(m_sensor_index, m_user_id);
        break;
      case v1_0::kIspPipe_Dip:
        pTnrMgr = TnrMgr::createInstance(m_sensor_index, m_user_id);
        pTncMgr = TncMgr::createInstance(m_sensor_index, m_user_id,
                                         m_ispTuningCustom);
        pMsyuvMgr = MsyuvMgr::createInstance(m_sensor_index, m_user_id);
        pIspMeTcyMgr = IspMeTcyMgr::createInstance(m_sensor_index, m_user_id);
        pAiColorMgr = AiColorMgr::createInstance(m_sensor_index, m_user_id);
        pFaceMgr = FaceMgr::createInstance(m_sensor_index, m_user_id);
        break;
      case v1_0::kIspPipe_PqDip:
      case v1_0::kIspPipe_Wpe:
        // for tone gain
        pTncMgr = TncMgr::createInstance(m_sensor_index, m_user_id,
                                         m_ispTuningCustom);
        pFaceMgr = FaceMgr::createInstance(m_sensor_index, m_user_id);
      case v1_0::kIspPipe_Me:
        pMeMgr = MeMgr::createInstance(m_sensor_index);
        pMmMgr = MmMgr::createInstance(m_sensor_index, m_user_id);
        pTncMgr = TncMgr::createInstance(m_sensor_index, m_user_id,
                                         m_ispTuningCustom);
        pFaceMgr = FaceMgr::createInstance(m_sensor_index, m_user_id);
        break;
      default:
        break;
    }
  }

  // Add instance to reference table
  {
    // lock hashing table
    std::lock_guard<std::mutex> lock(m_holder_lock);

    m_mgrs_holder.instance_ccm = pCcmMgr;
    m_mgrs_holder.instance_gma = pGmaMgr;
    m_mgrs_holder.instance_ggm = pGgmMgr;
    m_mgrs_holder.instance_tnr = pTnrMgr;
    m_mgrs_holder.instance_me = pMeMgr;
    m_mgrs_holder.instance_mm = pMmMgr;
    m_mgrs_holder.instance_tnc = pTncMgr;
    m_mgrs_holder.instance_fus = pFusMgr;
    m_mgrs_holder.instance_msyuv = pMsyuvMgr;
    m_mgrs_holder.instance_hlr = pHlrMgr;
    m_mgrs_holder.instance_lsc = pIspLscMgr;
    m_mgrs_holder.instance_ltm = pIspLtmMgr;
    m_mgrs_holder.instance_metcy = pIspMeTcyMgr;
    m_mgrs_holder.instance_rnr = pRnrMgr;
    m_mgrs_holder.instance_aicolor = pAiColorMgr;
    m_mgrs_holder.instance_face = pFaceMgr;
    m_mgrs_holder.instance_cac = pCacMgr;
  }

  HAL_LLSUD0("m_pipe %d addr %p, ccm %p, gma %p, ggm %p, tnr %p, "
             "me %p, mm %p, tnc %p, fus %p, msyuv %p, hlr %p, "
             "isplsc %p, ispltm %p, ispmetcy %p, aicolor %p, face %p",
             m_pipe, this, pCcmMgr.get(), pGmaMgr.get(), pGgmMgr.get(),
             pTnrMgr.get(), pMeMgr.get(), pMmMgr.get(), pTncMgr.get(),
             pFusMgr.get(), pMsyuvMgr.get(), pHlrMgr.get(),
             pIspLscMgr.get(), pIspLtmMgr.get(), pIspMeTcyMgr.get(),
             pAiColorMgr.get(), pFaceMgr.get());

  return true;
}

TuningControlFlow::TuningControlFlow(
        mtk::isphal::v1_0::IspInitControl initCtrl,
        v1_0::IspPipe pipe)
    : m_sensor_index(initCtrl.sensor_idx),
      m_sensor_dev(initCtrl.sensor_dev),
      m_user_id(initCtrl.user_id),
      m_pipe(pipe),
      m_stage() {
  CAM_TRACE_NAME("TuningControlFlow_Constructor");
  int32_t sensorId = NS3Av3::mapSensorIdxToSensorId(m_sensor_index);
  m_ispTuningCustom = std::shared_ptr<NSIspTuning::IspTuningCustom>(
      NSIspTuning::IspTuningCustom::createInstance(m_sensor_dev, sensorId,
      m_sensor_index),
      [](NSIspTuning::IspTuningCustom* p) { p->destroyInstance(); });

  HAL_LLSUD0("pipe %d, m_ispTuningCustom %p, idx %lu",
             pipe, m_ispTuningCustom.get(), initCtrl.sensor_idx);

  bool b_valid = false;
  g_debug_flag =
    mtk::isphal::GET_PROP("vendor.isphal.tuningcf.debug.enable", 0);
  m_verify_mode =
    mtk::isphal::GET_PROP("vendor.isphal.tuningcf.verify.mode", 0);
  int32_t logEN = mtk::isphal::GET_PROP("vendor.isphal.hwblock.debug.enable",
                                        0);  // 1: enable, 0: disable
  adb_flag = mtk::isphal::CHECK_PROP_EN();

  s_bTraceEnable =
      mtk::isphal::FORCE_GET_PROP("vendor.debug.tuningcf.trace", 0);

  switch (pipe) {
    case v1_0::kIspPipe_Pass1:
      m_ispblocks = createIspPipe_Pass1(initCtrl.sensor_idx, initCtrl.user_id,
                                        logEN, m_ispTuningCustom);
      m_stage = NSIspTuning::IDXCACHE_STAGE_P1;
      b_valid = true;
      break;
    case v1_0::kIspPipe_Traw:
      HAL_LLSUD0("TRAW dev id %zu", initCtrl.sensor_dev);
      m_ispblocks =
          createIspPipe_Traw(initCtrl.sensor_idx, initCtrl.user_id,
            logEN, m_ispTuningCustom);
      m_stage = NSIspTuning::IDXCACHE_STAGE_P2;
      b_valid = true;
      break;
    case v1_0::kIspPipe_Dip:
      HAL_LLSUD0("DIP dev id %zu", initCtrl.sensor_dev);
      m_ispblocks =
          createIspPipe_Dip(initCtrl.sensor_idx, initCtrl.user_id,
            logEN, m_ispTuningCustom);
      m_stage = NSIspTuning::IDXCACHE_STAGE_P2;
      b_valid = true;
      break;
    case v1_0::kIspPipe_PqDip:
      HAL_LLSUD0("PQ-DIP dev id %zu", initCtrl.sensor_dev);
      m_ispblocks = createIspPipe_PqDip(initCtrl.sensor_idx, initCtrl.user_id,
                                        logEN, m_ispTuningCustom);
      m_stage = NSIspTuning::IDXCACHE_STAGE_P2;
      b_valid = true;
      break;
    case v1_0::kIspPipe_Me:
      HAL_LLSUD0("ME dev id %zu", initCtrl.sensor_dev);
      m_ispblocks =
          createIspPipe_Me(initCtrl.sensor_idx, initCtrl.user_id,
            logEN, m_ispTuningCustom);
      m_stage = NSIspTuning::IDXCACHE_STAGE_P2;
      b_valid = true;
      break;
    case v1_0::kIspPipe_Wpe:
      HAL_LLSUD0("WPE dev id %zu", initCtrl.sensor_dev);
      m_ispblocks =
          createIspPipe_Wpe(initCtrl.sensor_idx, initCtrl.user_id,
            logEN, m_ispTuningCustom);
      m_stage = NSIspTuning::IDXCACHE_STAGE_P2;
      b_valid = true;
      break;
    case v1_0::kIspPipe_Pass1WPath:
      m_ispblocks =
          createIspPipe_Pass1WPath(initCtrl.sensor_idx, initCtrl.user_id,
            logEN, m_ispTuningCustom);
      m_stage = NSIspTuning::IDXCACHE_STAGE_P1;
      b_valid = true;
      break;
    default:
      break;
  }

  if (false == b_valid) {
    HAL_LLSUE0("construct pipe fail %d", b_valid);
    return;
  }

  for (auto& block : m_ispblocks) {
    m_map_ispblocks[std::get<kTupleIdxName>(block)] =
        std::get<kTupleIdxElement>(block);
  }

  // init dynamic mgrs here
  if (!createDynamicMgrs())
    return;

  m_tuning_provider = mtk::isphal::v1::ITuningDataProvider::createInstance(
      initCtrl.sensor_idx, initCtrl.sensor_dev, initCtrl.user_id);

  m_tuning_provider.get()->revise_ISO_env_with_minISO(initCtrl.i4min_iso);

  if (!m_ispTuningCustom || !m_tuning_provider) {
    HAL_LLSUE0("m_tuning_provider %p, tuning data incomplete",
               m_tuning_provider.get());
    assert(0);
  }
}

TuningControlFlow::~TuningControlFlow() {
  // lock to hashing table
  std::lock_guard<std::mutex> lock(m_holder_lock);

  // clear reference count of mgrs for this instance
  m_mgrs_holder.instance_ccm = nullptr;
  m_mgrs_holder.instance_gma = nullptr;
  m_mgrs_holder.instance_ggm = nullptr;
  m_mgrs_holder.instance_tnr = nullptr;
  m_mgrs_holder.instance_me = nullptr;
  m_mgrs_holder.instance_mm = nullptr;
  m_mgrs_holder.instance_tnc = nullptr;
  m_mgrs_holder.instance_fus = nullptr;
  m_mgrs_holder.instance_msyuv = nullptr;
  m_mgrs_holder.instance_hlr = nullptr;
  m_mgrs_holder.instance_lsc = nullptr;
  m_mgrs_holder.instance_ltm = nullptr;
  m_mgrs_holder.instance_metcy = nullptr;

  m_tuning_provider = nullptr;

  HAL_LLSUD0("destory dev %zu, pipe %d, addr %p", m_sensor_dev, m_pipe, this);
}

int TuningControlFlow::config(const mtk::isphal::v1_0::IspBlockConfig& cfg) {
  int result = 0;
  for (auto& el : m_ispblocks) {
    result |= std::get<kTupleIdxElement>(el)->config(cfg);
  }
  return result;
}

int TuningControlFlow::getSubModuleNumList(std::vector<uint32_t>& list) {
  for (auto& el : m_ispblocks) {
    std::get<kTupleIdxElement>(el)->getSubModuleNum(list);
  }
  return 0;
}

bool TuningControlFlow::fillImgsysMetaBuffer4CommonInfo(
    mtk::isphal::TuningBuffer* tbuf,
    mtk::isphal::v1_0::IspBlockControl* ctrl) {
  uint32_t disableTraw = mtk::isphal::GET_PROP("vendor.isp.traw.disable",
                                               0);  // 0: enable, 1: disable

  uint32_t disableDip = mtk::isphal::GET_PROP("vendor.isp.dip.disable",
                                              0);  // 0: enable, 1: disable

  uint32_t disablePqdip = mtk::isphal::GET_PROP("vendor.isp.pqdip.disable",
                                                0);  // 0: enable, 1: disable

  uint32_t disableMe = mtk::isphal::GET_PROP("vendor.isp.me.disable",
                                             0);  // 0: enable, 1: disable

  auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
      reinterpret_cast<uint32_t*>(tbuf->getData()));
  buf->prot.traw_tuning_enable =
      (ctrl->function_control.test(F_TOP_DB_MODULE_DMN_TRAW) && !disableTraw);
  buf->prot.dip_tuning_enable =
      (ctrl->function_control.test(F_TOP_DB_MODULE_DMN_DIP) && !disableDip);
  buf->prot.pq_dip_tuning_enable =
      (ctrl->function_control.test(F_TOP_DB_MODULE_DMN_PQDIP) && !disablePqdip);
  buf->prot.me_e1_enable =
      (ctrl->function_control.test(F_TOP_DB_MODULE_ME) && !disableMe);

  HAL_LLSUD2_IF(g_debug_flag & TUNING_CF_PER,
                "start of perframe, update mode(%d), "
                "top (traw, dip, pqdip, me) = (%d, %d, %d, %d)",
                ctrl->base_imgsys->tuing_update_mode,
                buf->prot.traw_tuning_enable, buf->prot.dip_tuning_enable,
                buf->prot.pq_dip_tuning_enable, buf->prot.me_e1_enable);

  // Struct check
  static_assert((sizeof(struct mtk_img_uapi_warping_param_prot) ==
                 sizeof(struct mtk::isphal::WarpingParam)),
                "invalid structure size wrapping param");

  // update Wrapping info for imgsys
  memcpy(&buf->prot.warping_param, &ctrl->base_imgsys->rWarpingInfo,
         sizeof(struct mtk_img_uapi_warping_param_prot));

  return true;
}

int TuningControlFlow::updateDBKey(size_t sensor_idx,
                                   size_t sensor_dev,
                                   uint64_t user_id,
                                   mtk::isphal::v1_0::IspBlockControl* ctrl) {
  if (!ctrl->hadUpdateConfig) {
    auto pTuningProvider =
      mtk::isphal::v1::ITuningDataProvider::createInstance(
        sensor_idx, sensor_dev, user_id, 0);

    // Config ATMS
    pTuningProvider->updateConfig(*ctrl,
      (NSIspTuning::IDXCACHE_STAGE)ctrl->i4CtrlStage);

    ctrl->hadUpdateConfig = true;
  }
  return 0;
}

bool TuningControlFlow::rgbw_w_path(mtk::isphal::v1_0::IspBlockControl* ctrl) {
  HAL_LLD2_IF(g_debug_flag & TUNING_CF_PER,
              "feature(%d), stage(%s), ReqID(%lu), rgbwMode(%d), RGBWM_TOP(%d)",
              ctrl->base_imgsys->rMapping_Info.eFeature,
              Stage_str[ctrl->base_imgsys->rMapping_Info.eStage].c_str(),
              ctrl->base->u8Id, ctrl->base_imgsys->RgbwModeInfo.rgbwMode,
              ctrl->function_control.test(F_TOP_DB_MODULE_RGBWM_T1));
  if (ctrl->base_imgsys->RgbwModeInfo.rgbwMode &&
      !ctrl->function_control.test(F_TOP_DB_MODULE_RGBWM_T1)) {
    return true;
  }
  return false;
}

int TuningControlFlow::perframe(mtk::isphal::TuningBuffer* tbuf,
                                mtk::isphal::v1_0::IspBlockControl* ctrl) {
  int result = 0;

  auto tuning_cache_mgr =
    TuningCacheMgr::getInstance(m_sensor_index, m_user_id);

  // start to processing pipe
  switch (m_stage) {
    /**
     * Config P1 ISP blocks.
     */
    case NSIspTuning::IDXCACHE_STAGE_P1:
      HAL_LLSUD2_IF(g_debug_flag & TUNING_CF_PER,
                    "start of perframe, keep(%d), "
                    "module index count %d",
                    ctrl->base->keep_tuning,
                    g_hwblock_group_count);

      if (!ctrl->base->keep_tuning) {
        ctrl->base->ggm_info.ggm_source = -1;
        for (auto& el : m_ispblocks) {
          result |= std::get<kTupleIdxElement>(el)->decision(tbuf, ctrl);
        }

        TUNING_TRACE_BEGIN("GETP1INDEX");

        m_tuning_provider.get()->queryTuningIdxAllModuleCamSys(
            g_hwblock_group_count, ctrl, m_stage);

        TUNING_TRACE_END();

        TUNING_TRACE_BEGIN("GETP1ALGORESULT");

        TUNING_TRACE_BEGIN("search_cache");

        if (ctrl->cache_keys.size() != 0) {
          HAL_LLSUD2_IF(g_debug_flag & TUNING_CF_PER,
                        "cache_keys.size(%zu) is not 0, clear it",
                        ctrl->cache_keys.size());
          ctrl->cache_keys.clear();
        }
        for (auto& el : m_ispblocks) {
          bool module_enable = std::get<kTupleIdxElement>(el)->isEnable(ctrl);
          result |= std::get<kTupleIdxElement>(el)->prepareCacheKey(
              module_enable, ctrl, m_stage);
        }
        tuning_cache_mgr->searchCacheForRead(
            ctrl->cache_keys, &(ctrl->system_info), &(ctrl->cache_info));

        TUNING_TRACE_END();

        for (auto& el : m_ispblocks) {
          if (std::get<kTupleIdxElement>(el)->isEnable(ctrl)) {
            if (m_verify_mode ||
                std::get<kTupleIdxElement>(el)->readCache(tbuf, ctrl) ==
                false) {  // cache miss
              TUNING_TRACE_BEGIN("getNvram");
              result |= std::get<kTupleIdxElement>(el)->getNvram(
                  tbuf,
                  reinterpret_cast<mtk::isphal::v1::ITuningDataProvider*>(
                      m_tuning_provider.get()),
                  ctrl);
              TUNING_TRACE_END();
            }
          }
        }
        m_tuning_provider.get()->write_scenario_recorder(ctrl, m_stage);
        TUNING_TRACE_END();

      } else {
        // keep tuning for p1
        HAL_LLSUD2_IF(g_debug_flag & TUNING_CF_PER, "decision +");

        result |= m_map_ispblocks["cam_lsc_r1"]->decision(tbuf, ctrl);
        result |= m_map_ispblocks["cam_lsc_r1"]->getNvram(
            tbuf,
            reinterpret_cast<mtk::isphal::v1::ITuningDataProvider*>(
                m_tuning_provider.get()),
            ctrl);
        result |= m_map_ispblocks["cam_ltm_r1"]->decision(tbuf, ctrl);
        result |= m_map_ispblocks["cam_hlr_r1"]->decision(tbuf, ctrl);

        HAL_LLSUD2_IF(g_debug_flag & TUNING_CF_PER,
                      "decision, ret(%d) -", result);
      }

      // Apply apply all tuning data to buffer
      TUNING_TRACE_BEGIN("applyToHwP1");

      for (auto& el : m_ispblocks) {
        result |= std::get<kTupleIdxElement>(el)->apply(tbuf, ctrl);
      }

      if (m_verify_mode) {
        for (auto& el : m_ispblocks) {
          auto _hwblock_instance = std::get<kTupleIdxElement>(el);

          bool _cache_hit =
            _hwblock_instance->isCacheHitAndValid(ctrl->cache_info);

          if (_cache_hit) {
            bool verify_ret =
              _hwblock_instance->verifyWithCache(tbuf, ctrl);

            HAL_LLSUD1("%s cache hit, verify result (%d)",
                       std::get<kTupleIdxName>(el).c_str(), verify_ret);
          }
        }
      }

      TUNING_TRACE_END();

      // IdxMgr::createInstance(static_cast<NSIspTuning::ESensorDev_T>(m_i4SensorDev))->setMappingInfo(static_cast<NSIspTuning::ESensorDev_T>(m_i4SensorDev),
      // , tuning_param.magic_num);
      break;

    /**
     * Config P2 ISP blocks.
     */
    case NSIspTuning::IDXCACHE_STAGE_P2: {
      {
        CAM_ULOG_TAGLIFE_CUSTGUARD(NSCam::Utils::ULog::MOD_HALISP_REQUEST,
                                   "perframe Preprocess", 2000, 2000,
                                   "HalISP");
        fillImgsysMetaBuffer4CommonInfo(tbuf, ctrl);

        for (auto& el : m_ispblocks) {
          result |= std::get<kTupleIdxElement>(el)->decision(tbuf, ctrl);
        }

        TUNING_TRACE_BEGIN("GETP2INDEX");

        m_tuning_provider.get()->queryTuningIdxAllModuleImgSys(
            g_hwblock_group_count, ctrl, m_stage);

        TUNING_TRACE_END();
      }
      TUNING_TRACE_BEGIN("GETP2ALGORESULT");

      if (ctrl->cache_keys.size() != 0) {
        HAL_LLSUD2_IF(g_debug_flag & TUNING_CF_PER,
                      "cache_keys.size(%zu) is not 0, clear it",
                      ctrl->cache_keys.size());
        ctrl->cache_keys.clear();
      }
      for (auto& el : m_ispblocks) {
        bool module_enable = std::get<kTupleIdxElement>(el)->isEnable(ctrl);
        result |= std::get<kTupleIdxElement>(el)->prepareCacheKey(
            module_enable, ctrl, m_stage);
      }

      tuning_cache_mgr->searchCacheForRead(
          ctrl->cache_keys, &(ctrl->system_info), &(ctrl->cache_info));

      for (auto& el : m_ispblocks) {
        if (std::get<kTupleIdxElement>(el)->isEnable(ctrl)) {
          if (m_verify_mode ||
              std::get<kTupleIdxElement>(el)->readCache(tbuf, ctrl) ==
              false) {  // cache miss
            result |= std::get<kTupleIdxElement>(el)->getNvram(
                tbuf,
                reinterpret_cast<mtk::isphal::v1::ITuningDataProvider*>(
                    m_tuning_provider.get()),
                ctrl);
          }
        }
      }
      m_tuning_provider.get()->write_scenario_recorder(ctrl, m_stage);
      TUNING_TRACE_END();
      {
        CAM_ULOG_TAGLIFE_CUSTGUARD(NSCam::Utils::ULog::MOD_HALISP_REQUEST,
                                   "perframe apply", 2000, 2000,
                                   "HalISP");
        if (ctrl->base_imgsys->tuing_update_mode ==
            v1_0::kTuningUpdModeIdenditySetting) {
          // Set identity setting hint to dip driver
          /*
          mtk_img_input_meta_0_t* meta_buf =
              reinterpret_cast<mtk_img_input_meta_0_t* >(
              (intptr_t)(tbuf->getData()));

          meta_buf->dip_reg.DIPCTL_D1A_DIPCTL_RGB_EN2.Bits.DIPCTL_SW_P2_IDENDITY_EN
          = true;

          // Set identity setting for C2G D1, IGGM D1, GGM D3, G2C D1
          m_map_ispblocks["dip_c2g_a"]->sendcmd(v1_0::kCmdSetMtkIdentity,
                                        reinterpret_cast<intptr_t>(tbuf), NULL,
                                        tbuf->getCount(), 0);
          m_map_ispblocks["dip_iggm_a"]->sendcmd(v1_0::kCmdSetMtkIdentity,
                                        reinterpret_cast<intptr_t>(tbuf), NULL,
                                        tbuf->getCount(), 0);
          m_map_ispblocks["dip_g2c_a"]->sendcmd(v1_0::kCmdSetMtkIdentity,
                                        reinterpret_cast<intptr_t>(tbuf), NULL,
                                        tbuf->getCount(), 0);
          m_map_ispblocks["dip_ggm3_a"]->sendcmd(v1_0::kCmdSetMtkIdentity,
                                        reinterpret_cast<intptr_t>(tbuf), NULL,
                                        tbuf->getCount(), 0);
          */
          HAL_LLSUE1("kTuningUpdModeIdenditySetting not ready !");
        } else if (ctrl->base_imgsys->tuing_update_mode !=
                   v1_0::kTuningUpdModeAllKeep) {
          for (auto& el : m_ispblocks) {
            if (std::get<kTupleIdxElement>(el)->isEnable(ctrl)) {
              result |= std::get<kTupleIdxElement>(el)->apply(tbuf, ctrl);
            }
          }

          if (m_verify_mode) {
            for (auto& el : m_ispblocks) {
              auto _hwblock_instance = std::get<kTupleIdxElement>(el);

              if (_hwblock_instance->isEnable(ctrl)) {
                bool _cache_hit =
                  _hwblock_instance->isCacheHitAndValid(ctrl->cache_info);

                if (_cache_hit) {
                  bool verify_ret =
                    _hwblock_instance->verifyWithCache(tbuf, ctrl);

                  HAL_LLSUD1("%s cache hit, verify result (%d)",
                             std::get<kTupleIdxName>(el).c_str(), verify_ret);
                }
              }
            }
          }

          /*
          if (ctrl->multi_frame_config.scaleIndex > 0) {
            // Set identity setting hint to dip driver
            mtk_img_input_meta_0_t* meta_buf =
                reinterpret_cast<mtk_img_input_meta_0_t* >(
                (intptr_t)(tbuf->getData()));

            meta_buf->dip_reg.DIPCTL_D1A_DIPCTL_RGB_EN2.Bits.DIPCTL_SW_P2_IDENDITY_EN
          = true;

            // Set identity setting for C2G D1, IGGM D1, GGM D3, G2C D1
            m_map_ispblocks["dip_c2g_a"]->sendcmd(v1_0::kCmdSetMtkIdentity,
                                          reinterpret_cast<intptr_t>(tbuf),
          NULL, tbuf->getCount(), 0);
            m_map_ispblocks["dip_iggm_a"]->sendcmd(v1_0::kCmdSetMtkIdentity,
                                          reinterpret_cast<intptr_t>(tbuf),
          NULL, tbuf->getCount(), 0);
            m_map_ispblocks["dip_g2c_a"]->sendcmd(v1_0::kCmdSetMtkIdentity,
                                          reinterpret_cast<intptr_t>(tbuf),
          NULL, tbuf->getCount(), 0);
            m_map_ispblocks["dip_ggm3_a"]->sendcmd(v1_0::kCmdSetMtkIdentity,
                                          reinterpret_cast<intptr_t>(tbuf),
          NULL, tbuf->getCount(), 0);
            }*/
        } else {
          // all keep for isp tuning reg
          HAL_LLSUD1("Fix tuning buf u1P2TuningUpdate=2, "
                     "and skip apply tuning P2");
        }
      }
      // OperMode
      if (ctrl->base->oper_mode == EOperMpde_Factory) {
        m_map_ispblocks["dip_bpc_a"]->sendcmd(v1_0::kCmdGetFactoryModeParam,
                                              reinterpret_cast<intptr_t>(tbuf),
                                              NULL, tbuf->getCount(), 0);
        m_map_ispblocks["dip_ynr_a"]->sendcmd(v1_0::kCmdGetFactoryModeParam,
                                              reinterpret_cast<intptr_t>(tbuf),
                                              NULL, tbuf->getCount(), 0);
        m_map_ispblocks["dip_lsc_a"]->sendcmd(v1_0::kCmdGetFactoryModeParam,
                                              reinterpret_cast<intptr_t>(tbuf),
                                              NULL, tbuf->getCount(), 0);
      }
      break;
    }
    default:

      HAL_LLSUE1("undefine pipe blocks");
      break;
  }

  HAL_LLSUD2_IF(g_debug_flag & TUNING_CF_PER,
                "end of perframe, ret(%d)", result);

  return result;
}

bool TuningControlFlow::processToneGain(
    std::vector<mtk::isphal::TuningBuffer>& tbuf_list,
    std::vector<mtk::isphal::v1_0::IspBlockControl*>& ctrl_list) {
  bool ret = false;
  int32_t batch_index = 0;
  uint32_t batch_size = tbuf_list.size();
  uint32_t tone_gain_active_idx = -1;

  for (batch_index = batch_size - 1; batch_index >= 0; batch_index--) {
    if ((m_map_ispblocks["img_tnc_d1"] != nullptr) &&
        m_map_ispblocks["img_tnc_d1"]->isEnable(ctrl_list[batch_index]) &&
        tone_gain_active_idx == -1) {
      tone_gain_active_idx = batch_index;
      HAL_LLSUD2_IF(g_debug_flag & TUNING_CF_PER,
        "Tone mgr is enable in stage (%d)",
        static_cast<int>(
              ctrl_list[batch_index]->base_imgsys->rMapping_Info.eStage));
      break;
    }
  }

  // generate tone gain
  if (tone_gain_active_idx != -1) {
    // query index for tnc
    HAL_LLSUD2_IF(g_debug_flag & TUNING_CF_PER,
                  "Query index for tone in command (%d)",
                  tone_gain_active_idx);

    m_tuning_provider.get()->queryTuningIdxAllModuleImgSys(
        g_hwblock_group_count, ctrl_list[tone_gain_active_idx], m_stage);

    HAL_LLSUD2_IF(g_debug_flag & TUNING_CF_PER, "Start to tone calculation");
    // re-calculate fd for tnc
    if ((m_map_ispblocks["img_face"] != nullptr) &&
        m_map_ispblocks["img_face"]->isEnable(
          ctrl_list[tone_gain_active_idx])) {
      m_map_ispblocks["img_face"]->getNvram(&tbuf_list[tone_gain_active_idx],
        reinterpret_cast<mtk::isphal::v1::ITuningDataProvider*>(
          m_tuning_provider.get()), ctrl_list[tone_gain_active_idx]);
    }
    // calculate tone gain
    m_map_ispblocks["img_tnc_d1"]->getNvram(
        &tbuf_list[tone_gain_active_idx],
        reinterpret_cast<mtk::isphal::v1::ITuningDataProvider*>(
            m_tuning_provider.get()),
        ctrl_list[tone_gain_active_idx]);

    HAL_LLSUD2_IF(g_debug_flag & TUNING_CF_PER,
                  "Update tone gain for all module, and config all");
    for (batch_index = 0; batch_index < batch_size; batch_index++) {
      m_tuning_provider.get()->updateConfig(*ctrl_list[batch_index], m_stage);
    }

    ret = true;
  }

  return ret;
}

int TuningControlFlow::batchframe(
    std::vector<mtk::isphal::TuningBuffer>& tbuf_list,
    std::vector<mtk::isphal::v1_0::IspBlockControl*>& ctrl_list) {
  int result = 0;
  auto tuning_cache_mgr =
    TuningCacheMgr::getInstance(m_sensor_index, m_user_id);

  if (tbuf_list.size() != ctrl_list.size()) {
    HAL_LLSUE1("bad batch args %zu, %zu", tbuf_list.size(), ctrl_list.size());
    return -1;
  }

  int batch_size = tbuf_list.size();

  uint32_t batch_idx = 0;

  // start to processing pipe
  switch (m_stage) {
    /**
     * Config P1 ISP blocks.
     */
    case NSIspTuning::IDXCACHE_STAGE_P1:
      HAL_LLSUE1("batchframe is not support to camsys");
      result = -2;
      break;
    /**
     * Config P2 ISP blocks.
     */
    case NSIspTuning::IDXCACHE_STAGE_P2: {
      uint32_t batch_index = 0;
      {
        CAM_ULOG_TAGLIFE_CUSTGUARD(NSCam::Utils::ULog::MOD_HALISP_REQUEST,
                                   "batchframe Preprocess", 2000, 2000,
                                   "HalISP");
        // common meta buffer fill
        for (; batch_index < batch_size; batch_index++) {
          fillImgsysMetaBuffer4CommonInfo(&tbuf_list[batch_index],
                                          ctrl_list[batch_index]);
        }

        // decision for hwblock
        for (auto& el : m_ispblocks) {
          if (std::get<kTupleIdxBatchType>(el) == kBatchUnSupport) {
            for (batch_index = 0; batch_index < batch_size; batch_index++) {
              result |= std::get<kTupleIdxElement>(el)->decision(
                  &tbuf_list[batch_index], ctrl_list[batch_index]);
            }
          } else {  // support batch
            result |= std::get<kTupleIdxElement>(el)->decisionMulti(tbuf_list,
                                                                    ctrl_list);
          }
        }

        if (processToneGain(tbuf_list, ctrl_list)) {
          HAL_LLSUD2_IF(g_debug_flag & TUNING_CF_PER, "Tone gain is active !");
        }

        // query all index for atms query
        TUNING_TRACE_BEGIN("GETP2INDEX");

        for (batch_index = 0; batch_index < batch_size; batch_index++) {
          m_tuning_provider.get()->queryTuningIdxAllModuleImgSys(
              g_hwblock_group_count, ctrl_list[batch_index], m_stage);
        }

        TUNING_TRACE_END();
      }
      TUNING_TRACE_BEGIN("GETP2ALGORESULT");

      // Cache unsupport yet
      TUNING_TRACE_BEGIN("search_cache");
      for (batch_index = 0; batch_index < batch_size; batch_index++) {
        if (ctrl_list[batch_index]->cache_keys.size() != 0) {
          HAL_LLSUD2_IF(g_debug_flag & TUNING_CF_PER,
              "batch_index(%d) cache_keys.size(%zu) is not 0, clear it",
              batch_index, ctrl_list[batch_index]->cache_keys.size());
          ctrl_list[batch_index]->cache_keys.clear();
        }
        for (auto& el : m_ispblocks) {
          bool module_enable =
              std::get<kTupleIdxElement>(el)->isEnable(ctrl_list[batch_index]);
          result |= std::get<kTupleIdxElement>(el)->prepareCacheKey(
              module_enable, ctrl_list[batch_index], m_stage);
        }
      }

      for (batch_index = 0; batch_index < batch_size; batch_index++) {
        tuning_cache_mgr->searchCacheForRead(
            ctrl_list[batch_index]->cache_keys,
            &(ctrl_list[batch_index]->system_info),
            &(ctrl_list[batch_index]->cache_info));
      }
      TUNING_TRACE_END();

      // GetNvram from from hwblock
      for (auto& el : m_ispblocks) {
        if (s_bTraceEnable) {
          std::string getNvramTrace = "get_Nvram_" +
            std::get<kTupleIdxName>(el);
          TUNING_TRACE_BEGIN("%s", getNvramTrace.c_str());
        }
        if (std::get<kTupleIdxBatchType>(el) == kBatchUnSupport) {
          for (batch_index = 0; batch_index < batch_size; batch_index++) {
            // skip getNvram if module is disable
            if (std::get<kTupleIdxElement>(el)->isEnable(
                    ctrl_list[batch_index])) {
              // if cache miss
              if (m_verify_mode ||
                  std::get<kTupleIdxElement>(el)->readCache(
                      &tbuf_list[batch_index], ctrl_list[batch_index]) ==
                  false) {
                result |= std::get<kTupleIdxElement>(el)->getNvram(
                    &tbuf_list[batch_index],
                    reinterpret_cast<mtk::isphal::v1::ITuningDataProvider*>(
                        m_tuning_provider.get()),
                    ctrl_list[batch_index]);
              }
            }  // end of module disable
          }
        } else {  // support batch
          bool cache_hit = true;

          if (!m_verify_mode) {
            for (batch_index = 0;
                 batch_index < batch_size; batch_index++) {
              // if cache miss
              cache_hit &= std::get<kTupleIdxElement>(el)->readCache(
                  &tbuf_list[batch_index], ctrl_list[batch_index]);
            }
          } else {
            cache_hit = false;
          }

          if (!cache_hit)
            result |= std::get<kTupleIdxElement>(el)->getNvramMulti(
                tbuf_list,
                reinterpret_cast<mtk::isphal::v1::ITuningDataProvider*>(
                    m_tuning_provider.get()),
                ctrl_list);
        }
        TUNING_TRACE_END();
      }
      for (batch_index = 0; batch_index < batch_size; batch_index++) {
        m_tuning_provider.get()->write_scenario_recorder(
          ctrl_list[batch_index], m_stage);
      }
      TUNING_TRACE_END();

      {
        CAM_ULOG_TAGLIFE_CUSTGUARD(NSCam::Utils::ULog::MOD_HALISP_REQUEST,
                                   "batchframe apply", 2000, 2000,
                                   "HalISP");
        // Apply hwblock to meta buffer
        uint32_t apply_count = 0;
        for (batch_index = 0; batch_index < batch_size; batch_index++) {
          if (ctrl_list[batch_index]->base_imgsys->tuing_update_mode ==
              v1_0::kTuningUpdModeIdenditySetting) {
            // Set identity setting hint to dip driver
            HAL_LLSUE1("kTuningUpdModeIdenditySetting not ready !");
          } else if (ctrl_list[batch_index]->base_imgsys->tuing_update_mode !=
                     v1_0::kTuningUpdModeAllKeep) {
            for (auto& el : m_ispblocks) {
              if (std::get<kTupleIdxBatchType>(el) == kBatchUnSupport) {
                if (std::get<kTupleIdxElement>(el)->isEnable(
                        ctrl_list[batch_index])) {
                  result |= std::get<kTupleIdxElement>(el)->apply(
                      &tbuf_list[batch_index], ctrl_list[batch_index]);
                }
              }
            }
            apply_count++;
          } else {
            // all keep for isp tuning reg
            HAL_LLSUD1("Fix tuning buf u1P2TuningUpdate=2, "
                       "and skip apply tuning P2");
          }
        }

        if (apply_count == batch_size) {
          for (auto& el : m_ispblocks) {
            // batch is support
            if (std::get<kTupleIdxBatchType>(el) != kBatchUnSupport)
              result |= std::get<kTupleIdxElement>(el)->applyMulti(tbuf_list,
                                                                   ctrl_list);
          }
        }

        if (m_verify_mode) {
          for (batch_index = 0; batch_index < batch_size ; batch_index++) {
            for (auto& el : m_ispblocks) {
              auto _hwblock_instance = std::get<kTupleIdxElement>(el);
              if (_hwblock_instance->isEnable(ctrl_list[batch_index])) {
                bool _cache_hit =
                  _hwblock_instance->isCacheHitAndValid(
                    ctrl_list[batch_index]->cache_info);

                if (_cache_hit) {
                  int verify_ret = _hwblock_instance->verifyWithCache(
                    &tbuf_list[batch_index], ctrl_list[batch_index]);

                  HAL_LLSUD1("%s cache hit, verify result (%d)",
                             std::get<kTupleIdxName>(el).c_str(), verify_ret);
                }
              }
            }
          }
        }
      }
      result = 0;
      break;
    }
    default:
      HAL_LLSUE1("undefine pipe blocks");
      result = -3;
      break;
  }

  return result;
}

int TuningControlFlow::dumpPipeNDD(mtk::isphal::TuningBuffer* tbuf,
                                   mtk::isphal::v1_0::IspBlockControl* ctrl) {
  int result = 0;
  switch (m_stage) {
    /**
     * Config P1 ISP blocks.
     */
    case NSIspTuning::IDXCACHE_STAGE_P1: {
      for (auto& el : m_ispblocks) {
        std::get<kTupleIdxElement>(el)->dumpTuningBuf(tbuf, ctrl);
      }
      break;
    }
    case NSIspTuning::IDXCACHE_STAGE_P2: {
      HAL_LLSUE1("unsupport for p2 modules");
      result = -3;
      break;
    }
    default:
      HAL_LLSUE1("undefine pipe blocks");
      result = -3;
      break;
  }

  return result;
}

int updateIspFeatureTopControls(size_t sensor_idx,
                                uint64_t user_id,
                                v1_0::IspPipe pipe,
                                mtk::isphal::v1_0::IspBlockControl* ctrl,
                                TopCtrlMgr* topctrlmgr) {
  if (!topctrlmgr) {
    HAL_LLE1("[%s] top_control_mgr is null", __FUNCTION__);
    assert(0);
    return -1;
  }

  auto _ispFeatureTopCtrlArrayDB = reinterpret_cast<NSIspTuning::top_ctrl_db*>(
      topctrlmgr->getControl());

  if (!_ispFeatureTopCtrlArrayDB) {
    HAL_LLE1("_ispFeatureTopCtrlArrayDB is null");
    assert(0);
    return -1;
  }

  NSIspTuning::CAM_IDX_QRY_COMB_ISP7& rMapping_Info =
      (pipe == v1_0::kIspPipe_Pass1)
          ? ctrl->base->rMapping_Info
          : ctrl->base_imgsys->rMapping_Info;

  const size_t idx_db = topctrlmgr->getIndex(&rMapping_Info);

  ctrl->function_control = _ispFeatureTopCtrlArrayDB[idx_db];

  NSIspTuning::EAction_T action =
      (pipe == v1_0::kIspPipe_Pass1)
          ? ctrl->base->rMapping_Info.eAction
          : ctrl->base_imgsys->rMapping_Info.eAction;

  if ((g_debug_flag & TUNING_CF_PER) || ctrl->base->sr_para.enable) {
    bool atms_sceanrio_recorder_enable =
      ctrl->base->sr_para.enable &&
      (action == EAction_Capture ||
      ctrl->base->streamNddEnable);
    char top_result[2048] = {};
    size_t len = 0;
    top_control_dimension tuning_mapping(rMapping_Info);

    len += snprintf(top_result + len, sizeof(top_result) - len,
      "%s idx: %lu,",
      tuning_mapping.to_string(rMapping_Info.eFeature).c_str(),
      idx_db);

    for (int module = 0; module < F_TOP_DB_MODULE_NUM; module++) {
      if (module < F_TOP_DB_MODULE_NUM &&
        ctrl->function_control.test(module))
        len += snprintf(top_result + len, sizeof(top_result) - len,
        " %s:(%d)",
        strTopcontrol[module],
        ctrl->function_control.test(module));
    }

    HAL_LLD2_IF(g_debug_flag & TUNING_CF_PER,
                "%s", top_result);

    if (atms_sceanrio_recorder_enable) {
      auto _sr_para = ctrl->base->sr_para;
      _sr_para.decision_param.decisionType =
          NSCam::TuningUtils::scenariorecorder::DECISION_TOP_CONTROL;
      if (len > 0) {
        NSCam::TuningUtils::scenariorecorder::IScenarioRecorder::getInstance()
            ->submitDecisionRecord(_sr_para.pHalMeta, _sr_para.decision_param,
                                   top_result);
      }
    }
  }

  return 0;
}

int updateIspDebugControls(size_t sensor_idx,
                           size_t sensor_dev,
                           mtk::isphal::v1_0::IspBlockControl* ctrl) {
  // obc
  ctrl->debug_ctl_disable.bOBC_R1 = mtk::isphal::GET_PROP(
      "vendor.isp.obc_r1.disable", 0);  // 0: enable, 1: disable
  ctrl->debug_ctl_disable.bOBC_R2 = mtk::isphal::GET_PROP(
      "vendor.isp.obc_r2.disable", 0);  // 0: enable, 1: disable
  ctrl->debug_ctl_disable.bOBC_R3 = mtk::isphal::GET_PROP(
      "vendor.isp.obc_r3.disable", 0);  // 0: enable, 1: disable

  ctrl->debug_ctl_disable.bOBC_T1 = mtk::isphal::GET_PROP(
      "vendor.isp.obc_t1.disable", 0);  // 0: enable, 1: disable

  // rnr
  ctrl->debug_ctl_disable.bRNR_R1 = mtk::isphal::GET_PROP(
      "vendor.isp.rnr_r1.disable", 0);  // 0: enable, 1: disable
  ctrl->debug_ctl_disable.bRNR_R2 = mtk::isphal::GET_PROP(
      "vendor.isp.rnr_r2.disable", 0);  // 0: enable, 1: disable
  ctrl->debug_ctl_disable.bRNR_R3 = mtk::isphal::GET_PROP(
      "vendor.isp.rnr_r3.disable", 0);  // 0: enable, 1: disable

  ctrl->debug_ctl_disable.bRNR_T1 = mtk::isphal::GET_PROP(
      "vendor.isp.rnr_t1.disable", 0);  // 0: enable, 1: disable

  // rgbwm
  ctrl->debug_ctl_disable.bRGBWM_R1 = mtk::isphal::GET_PROP(
      "vendor.isp.rgbwm_r1.disable", 0);  // 0: enable, 1: disable
  // rgbwm
  ctrl->debug_ctl_disable.bRGBWM_T1 = mtk::isphal::GET_PROP(
      "vendor.isp.rgbwm_t1.disable", 0);  // 0: enable, 1: disable

  // mtk::isphal::GET_PROP("vendor.isp.mobc_r2.disable",
  // &ctrl->debug_ctl_disable.bMOBC_R2, 0); // 0: enable, 1: disable

  ctrl->debug_ctl_disable.bBPC_BPC_R1 = mtk::isphal::GET_PROP(
      "vendor.isp.bpc_r1.disable", 0);  // 0: enable, 1: disable
  ctrl->debug_ctl_disable.bBPC_CT_R1 = mtk::isphal::GET_PROP(
      "vendor.isp.ct_r1.disable", 0);  // 0: enable, 1: disable
  ctrl->debug_ctl_disable.bBPC_PDC_R1 = mtk::isphal::GET_PROP(
      "vendor.isp.pdc_r1.disable", 0);  // 0: enable, 1: disable

  ctrl->debug_ctl_disable.bBPC_BPC_R2 = mtk::isphal::GET_PROP(
      "vendor.isp.bpc_r2.disable", 0);  // 0: enable, 1: disable
  ctrl->debug_ctl_disable.bBPC_CT_R2 = mtk::isphal::GET_PROP(
      "vendor.isp.ct_r2.disable", 0);  // 0: enable, 1: disable
  ctrl->debug_ctl_disable.bBPC_PDC_R2 = mtk::isphal::GET_PROP(
      "vendor.isp.pdc_r2.disable", 0);  // 0: enable, 1: disable

  ctrl->debug_ctl_disable.bBPC_BPC_R3 = mtk::isphal::GET_PROP(
      "vendor.isp.bpc_r3.disable", 0);  // 0: enable, 1: disable
  ctrl->debug_ctl_disable.bBPC_CT_R3 = mtk::isphal::GET_PROP(
      "vendor.isp.ct_r3.disable", 0);  // 0: enable, 1: disable
  ctrl->debug_ctl_disable.bBPC_PDC_R3 = mtk::isphal::GET_PROP(
      "vendor.isp.pdc_r3.disable", 0);  // 0: enable, 1: disable

  ctrl->debug_ctl_disable.bQRM_R1     = mtk::isphal::GET_PROP(
      "vendor.isp.qrm_r1.disable", 0);  // 0: enable, 1: disable
  ctrl->debug_ctl_disable.bQBPC_R1    = mtk::isphal::GET_PROP(
      "vendor.isp.qbpc_r1.disable", 0);  // 0: enable, 1: disable

  ctrl->debug_ctl_disable.bQRM_T1     = mtk::isphal::GET_PROP(
      "vendor.isp.qrm_t1.disable", 0);  // 0: enable, 1: disable
  ctrl->debug_ctl_disable.bQBPC_T1    = mtk::isphal::GET_PROP(
      "vendor.isp.qbpc_t1.disable", 0);  // 0: enable, 1: disable

  ctrl->debug_ctl_disable.bBPC_BPC_T1 = mtk::isphal::GET_PROP(
      "vendor.isp.bpc_t1.disable", 0);  // 0: enable, 1: disable
  ctrl->debug_ctl_disable.bBPC_CT_T1 = mtk::isphal::GET_PROP(
      "vendor.isp.ct_t1.disable", 0);  // 0: enable, 1: disable
  ctrl->debug_ctl_disable.bBPC_PDC_T1 = mtk::isphal::GET_PROP(
      "vendor.isp.pdc_t1.disable", 0);  // 0: enable, 1: disable

  // FUS
  ctrl->debug_ctl_disable.bFUS_R1 = mtk::isphal::GET_PROP(
      "vendor.isp.fus_r1.disable", 0);  // 0: enable, 1: disable

  ctrl->debug_ctl_disable.bDGN_R1 = mtk::isphal::GET_PROP(
      "vendor.isp.dgn_r1.disable", 0);  // 0: enable, 1: disable
  ctrl->debug_ctl_disable.bDGN_T1 = mtk::isphal::GET_PROP(
      "vendor.isp.dgn_t1.disable", 0);  // 0: enable, 1: disable

  ctrl->debug_ctl_disable.bLSC_R1 = mtk::isphal::GET_PROP(
      "vendor.isp.lsc_r1.disable", 0);  // 0: enable, 1: disable
  ctrl->debug_ctl_disable.bLSC_T1 = mtk::isphal::GET_PROP(
      "vendor.isp.lsc_t1.disable", 0);  // 0: enable, 1: disable

  ctrl->debug_ctl_disable.bCAC_R1 = mtk::isphal::GET_PROP(
      "vendor.isp.cac_r1.disable", 0);  // 0: enable, 1: disable
  ctrl->debug_ctl_disable.bCAC_T1 = mtk::isphal::GET_PROP(
      "vendor.isp.cac_t1.disable", 0);  // 0: enable, 1: disable

  ctrl->debug_ctl_disable.bWB_R1 = mtk::isphal::GET_PROP(
      "vendor.isp.wb_r1.disable", 0);  // 0: enable, 1: disable
  ctrl->debug_ctl_disable.bWB_T1 = mtk::isphal::GET_PROP(
      "vendor.isp.wb_t1.disable", 0);  // 0: enable, 1: disable

  ctrl->debug_ctl_disable.bHLR_R1 = mtk::isphal::GET_PROP(
      "vendor.isp.hlr_r1.disable", 0);  // 0: enable, 1: disable
  ctrl->debug_ctl_disable.bHLR_T1 = mtk::isphal::GET_PROP(
      "vendor.isp.hlr_t1.disable", 0);  // 0: enable, 1: disable

  ctrl->debug_ctl_disable.bLTM_R1 = mtk::isphal::GET_PROP(
      "vendor.isp.ltm_r1.disable", 0);  // 0: enable, 1: disable
  ctrl->debug_ctl_disable.bLTM_T1 = mtk::isphal::GET_PROP(
      "vendor.isp.ltm_t1.disable", 0);  // 0: enable, 1: disable

  ctrl->debug_ctl_disable.bLTMS_R1 = mtk::isphal::GET_PROP(
      "vendor.isp.ltms_r1.disable", 0);  // 0: enable, 1: disable

  ctrl->debug_ctl_disable.bLTMS_T1 = mtk::isphal::GET_PROP(
      "vendor.isp.ltms_t1.disable", 0);  // 0: enable, 1: disable

  ctrl->debug_ctl_disable.bDM_R1 = mtk::isphal::GET_PROP(
      "vendor.isp.dm_r1.disable", 0);  // 0: enable, 1: disable
  ctrl->debug_ctl_disable.bDM_T1 = mtk::isphal::GET_PROP(
      "vendor.isp.dm_t1.disable", 0);  // 0: enable, 1: disable

  ctrl->debug_ctl_disable.bCCM_R1 = mtk::isphal::GET_PROP(
      "vendor.isp.ccm_r1.disable", 0);  // 0: enable, 1: disable
  ctrl->debug_ctl_disable.bCCM_R2 = mtk::isphal::GET_PROP(
      "vendor.isp.ccm_r2.disable", 0);  // 0: enable, 1: disable
  ctrl->debug_ctl_disable.bCCM_R3 = mtk::isphal::GET_PROP(
      "vendor.isp.ccm_r3.disable", 0);  // 0: enable, 1: disable

  ctrl->debug_ctl_disable.bCCM_T1 = mtk::isphal::GET_PROP(
      "vendor.isp.ccm_t1.disable", 0);  // 0: enable, 1: disable

  ctrl->debug_ctl_disable.bGGM_R1 = mtk::isphal::GET_PROP(
      "vendor.isp.ggm_r1.disable", 0);  // 0: enable, 1: disable
  ctrl->debug_ctl_disable.bGGM_R2 = mtk::isphal::GET_PROP(
      "vendor.isp.ggm_r2.disable", 0);  // 0: enable, 1: disable
  ctrl->debug_ctl_disable.bGGM_R3 = mtk::isphal::GET_PROP(
      "vendor.isp.ggm_r3.disable", 0);  // 0: enable, 1: disable

  ctrl->debug_ctl_disable.bGGM_T1 = mtk::isphal::GET_PROP(
      "vendor.isp.ggm_t1.disable", 0);  // 0: enable, 1: disable

  ctrl->debug_ctl_disable.bIGGM_T1 = mtk::isphal::GET_PROP(
      "vendor.isp.iggm_t1.disable", 0);  // 0: enable, 1: disable

  ctrl->debug_ctl_disable.bG2C_R1 = mtk::isphal::GET_PROP(
      "vendor.isp.g2c_r1.disable", 0);  // 0: enable, 1: disable
  ctrl->debug_ctl_disable.bG2C_R2 = mtk::isphal::GET_PROP(
      "vendor.isp.g2c_r2.disable", 0);  // 0: enable, 1: disable
  ctrl->debug_ctl_disable.bG2C_R3 = mtk::isphal::GET_PROP(
      "vendor.isp.g2c_r3.disable", 0);  // 0: enable, 1: disable

  ctrl->debug_ctl_disable.bG2C_T1 = mtk::isphal::GET_PROP(
      "vendor.isp.g2c_t1.disable", 0);  // 0: enable, 1: disable

  ctrl->debug_ctl_disable.bC2G_T1 = mtk::isphal::GET_PROP(
      "vendor.isp.c2g_t1.disable", 0);  // 0: enable, 1: disable

  ctrl->debug_ctl_disable.bNDG_D1 = mtk::isphal::GET_PROP(
      "vendor.isp.ndg_d1.disable", 0);  // 0: enable, 1: disable
  ctrl->debug_ctl_disable.bNDG_D2 = mtk::isphal::GET_PROP(
      "vendor.isp.ndg_d2.disable", 0);  // 0: enable, 1: disable
  ctrl->debug_ctl_disable.bNDG_D3 = mtk::isphal::GET_PROP(
      "vendor.isp.ndg_d3.disable", 0);  // 0: enable, 1: disable

  ctrl->debug_ctl_disable.bTCYS_R1 = mtk::isphal::GET_PROP(
      "vendor.isp.tcys_r1.disable", 0);  // 0: enable, 1: disable

  ctrl->debug_ctl_disable.bTNC_D1 = mtk::isphal::GET_PROP(
      "vendor.isp.tnc_d1.disable", 0);  // 0: enable, 1: disable

  ctrl->debug_ctl_disable.bTNC_C3D_D1 = mtk::isphal::GET_PROP(
      "vendor.isp.c3d_d1.disable", 0);  // 0: enable, 1: disable

  ctrl->debug_ctl_disable.bTNC_LMC_D1 = mtk::isphal::GET_PROP(
      "vendor.isp.lmc_d1.disable", 0);  // 0: enable, 1: disable

  ctrl->debug_ctl_disable.bTNC_COLOR_D1 = mtk::isphal::GET_PROP(
      "vendor.isp.color_d1.disable", 0);  // 0: enable, 1: disable

  ctrl->debug_ctl_disable.bTNC_GTM_D1 = mtk::isphal::GET_PROP(
      "vendor.isp.gtm_d1.disable", 0);  // 0: enable, 1: disable

  ctrl->debug_ctl_disable.bTNC_BCE_D1 = mtk::isphal::GET_PROP(
      "vendor.isp.bce_d1.disable", 0);  // 0: enable, 1: disable

  ctrl->debug_ctl_disable.bTNC_LME_D1 = mtk::isphal::GET_PROP(
      "vendor.isp.lme_d1.disable", 0);  // 0: enable, 1: disable

  ctrl->debug_ctl_disable.bTNC_HFE_D1 = mtk::isphal::GET_PROP(
      "vendor.isp.hfe_d1.disable", 0);  // 0: enable, 1: disable

  ctrl->debug_ctl_disable.bTNCS_T1 = mtk::isphal::GET_PROP(
      "vendor.isp.tncs_t1.disable", 0);  // 0: enable, 1: disable

  ctrl->debug_ctl_disable.bCSMC_D1 = mtk::isphal::GET_PROP(
      "vendor.isp.csmc_d1.disable", 0);  // 0: enable, 1: disable
  ctrl->debug_ctl_disable.bCSMCS_D1 = mtk::isphal::GET_PROP(
      "vendor.isp.csmcs_d1.disable", 0);  // 0: enable, 1: disable

  ctrl->debug_ctl_disable.bEE_D1 = mtk::isphal::GET_PROP(
      "vendor.isp.ee_d1.disable", 0);  // 0: enable, 1: disable

  ctrl->debug_ctl_disable.bCNR_CNR_D1 = mtk::isphal::GET_PROP(
      "vendor.isp.cnr_d1.disable", 0);  // 0: enable, 1: disable

  ctrl->debug_ctl_disable.bCNR_ABF_D1 = mtk::isphal::GET_PROP(
      "vendor.isp.abf_d1.disable", 0);  // 0: enable, 1: disable

  ctrl->debug_ctl_disable.bAKS_D1 = mtk::isphal::GET_PROP(
      "vendor.isp.aks_d1.disable", 0);  // 0: enable, 1: disable

  ctrl->debug_ctl_disable.bTNR_D1 = mtk::isphal::GET_PROP(
      "vendor.isp.tnr_d1.disable", 0);  // 0: enable, 1: disable

  ctrl->debug_ctl_disable.bREC_D1 = mtk::isphal::GET_PROP(
      "vendor.isp.rec_d1.disable", 0);  // 0: enable, 1: disable

  ctrl->debug_ctl_disable.bHPX_D1 = mtk::isphal::GET_PROP(
      "vendor.isp.hpx_d1.disable", 0);  // 0: enable, 1: disable

  ctrl->debug_ctl_disable.bHPX_D2 = mtk::isphal::GET_PROP(
      "vendor.isp.hpx_d2.disable", 0);  // 0: enable, 1: disable

  // tdshp
  ctrl->debug_ctl_disable.bTDSHP_TDSHP_P1A = mtk::isphal::GET_PROP(
      "vendor.isp.tdshp_p1a.disable", 0);  // 0: enable, 1: disable
  // tdshp
  ctrl->debug_ctl_disable.bTDSHP_TDSHP_P1B = mtk::isphal::GET_PROP(
      "vendor.isp.tdshp_p1b.disable", 0);  // 0: enable, 1: disable

  // hfg
  ctrl->debug_ctl_disable.bTDSHP_HFG_P1A = mtk::isphal::GET_PROP(
      "vendor.isp.hfg_p1a.disable", 0);  // 0: enable, 1: disable
  // tdshp
  ctrl->debug_ctl_disable.bTDSHP_HFG_P1B = mtk::isphal::GET_PROP(
      "vendor.isp.hfg_p1b.disable", 0);  // 0: enable, 1: disable

  // tcy
  ctrl->debug_ctl_disable.bTCY_R1 = mtk::isphal::GET_PROP(
      "vendor.isp.tcy_r1.disable", 0);  // 0: enable, 1: disable

  // tcy
  ctrl->debug_ctl_disable.bTCY_R2 = mtk::isphal::GET_PROP(
      "vendor.isp.tcy_r2.disable", 0);  // 0: enable, 1: disable

  // tcy
  ctrl->debug_ctl_disable.bTCY_T1 = mtk::isphal::GET_PROP(
      "vendor.isp.tcy_t1.disable", 0);  // 0: enable, 1: disable

  // tcy
  ctrl->debug_ctl_disable.bTCY_T2 = mtk::isphal::GET_PROP(
      "vendor.isp.tcy_t2.disable", 0);  // 0: enable, 1: disable

  // tcy
  ctrl->debug_ctl_disable.bTCY_T5 = mtk::isphal::GET_PROP(
      "vendor.isp.tcy_t5.disable", 0);  // 0: enable, 1: disable

  // tcy
  ctrl->debug_ctl_disable.bTCY_D1 = mtk::isphal::GET_PROP(
      "vendor.isp.tcy_d1.disable", 0);  // 0: enable, 1: disable

  // cgn
  ctrl->debug_ctl_disable.bCGN_R1 = mtk::isphal::GET_PROP(
      "vendor.isp.cgn_r1.disable", 0);  // 0: enable, 1: disable

  // cgn
  ctrl->debug_ctl_disable.bCGN_D1 = mtk::isphal::GET_PROP(
      "vendor.isp.cgn_d1.disable", 0);  // 0: enable, 1: disable

  // me
  ctrl->debug_ctl_disable.bME_E1 = mtk::isphal::GET_PROP(
      "vendor.isp.me_e1.disable", 0);  // 0: enable, 1: disable
  // mm
  ctrl->debug_ctl_disable.bMEMM_E1 = mtk::isphal::GET_PROP(
      "vendor.isp.mm_e1.disable", 0);  // 0: enable, 1: disable

  // SLK
  ctrl->debug_ctl_disable.bSLK = mtk::isphal::GET_PROP(
      "vendor.isp.slk.disable", 0);  // 0: enable, 1: disable

  // SNR
  ctrl->debug_ctl_disable.bSNR_D1 = mtk::isphal::GET_PROP(
      "vendor.isp.snr_d1.disable", 0);  // 0: enable, 1: disable

  // CNT
  ctrl->debug_ctl_disable.bSNR_CNT_D1 = mtk::isphal::GET_PROP(
      "vendor.isp.cnt_d1.disable", 0);  // 0: enable, 1: disable

  // SNRS
  ctrl->debug_ctl_disable.bSNRS_D1 = mtk::isphal::GET_PROP(
      "vendor.isp.snrs_d1.disable", 0);  // 0: enable, 1: disable
  // DRZH2N
  ctrl->debug_ctl_disable.bDRZH2N_R1 = mtk::isphal::GET_PROP(
      "vendor.isp.drzh2n_r1.disable", 0);  // 0: enable, 1: disable

  // DRZH2N
  ctrl->debug_ctl_disable.bDRZH2N_R2 = mtk::isphal::GET_PROP(
      "vendor.isp.drzh2n_r2.disable", 0);  // 0: enable, 1: disable

  // DRZH2N
  ctrl->debug_ctl_disable.bDRZH2N_R3 = mtk::isphal::GET_PROP(
      "vendor.isp.drzh2n_r3.disable", 0);  // 0: enable, 1: disable

  // DRZH2N
  ctrl->debug_ctl_disable.bDRZH2N_R4 = mtk::isphal::GET_PROP(
      "vendor.isp.drzh2n_r4.disable", 0);  // 0: enable, 1: disable

  // DRZH2N
  ctrl->debug_ctl_disable.bDRZH2N_R5 = mtk::isphal::GET_PROP(
      "vendor.isp.drzh2n_r5.disable", 0);  // 0: enable, 1: disable

  // DRZH2N
  ctrl->debug_ctl_disable.bDRZH2N_R6 = mtk::isphal::GET_PROP(
      "vendor.isp.drzh2n_r6.disable", 0);  // 0: enable, 1: disable

  // DRZH2N
  ctrl->debug_ctl_disable.bDRZH2N_R7 = mtk::isphal::GET_PROP(
      "vendor.isp.drzh2n_r7.disable", 0);  // 0: enable, 1: disable

  // DRZH2N
  ctrl->debug_ctl_disable.bDRZH2N_R8 = mtk::isphal::GET_PROP(
      "vendor.isp.drzh2n_r8.disable", 0);  // 0: enable, 1: disable

  // DRZH2N
  ctrl->debug_ctl_disable.bDRZH2N_D1 = mtk::isphal::GET_PROP(
      "vendor.isp.drzh2n_d1.disable", 0);  // 0: enable, 1: disable

  // DRZH2N
  ctrl->debug_ctl_disable.bDRZH2N_T1 = mtk::isphal::GET_PROP(
      "vendor.isp.drzh2n_t1.disable", 0);  // 0: enable, 1: disable

  // DRZH2N
  ctrl->debug_ctl_disable.bDRZH2N_T2 = mtk::isphal::GET_PROP(
      "vendor.isp.drzh2n_t2.disable", 0);  // 0: enable, 1: disable

  // DRZH2N
  ctrl->debug_ctl_disable.bDRZH2N_T3 = mtk::isphal::GET_PROP(
      "vendor.isp.drzh2n_t3.disable", 0);  // 0: enable, 1: disable

  // DRZH2N
  ctrl->debug_ctl_disable.bDRZH2N_T4 = mtk::isphal::GET_PROP(
      "vendor.isp.drzh2n_t4.disable", 0);  // 0: enable, 1: disable

  // DRZH2N
  ctrl->debug_ctl_disable.bDRZH2N_T5 = mtk::isphal::GET_PROP(
      "vendor.isp.drzh2n_t5.disable", 0);  // 0: enable, 1: disable

  // DRZH2N
  ctrl->debug_ctl_disable.bDRZH2N_T6 = mtk::isphal::GET_PROP(
      "vendor.isp.drzh2n_t6.disable", 0);  // 0: enable, 1: disable

  // DRZS4N
  ctrl->debug_ctl_disable.bDRZS4N_R1 = mtk::isphal::GET_PROP(
      "vendor.isp.drzs4n_r1.disable", 0);  // 0: enable, 1: disable

  // DRZS4N
  ctrl->debug_ctl_disable.bDRZS4N_R3 = mtk::isphal::GET_PROP(
      "vendor.isp.drzs4n_r3.disable", 0);  // 0: enable, 1: disable

  // DRZS8T
  ctrl->debug_ctl_disable.bDRZS8T_R1 = mtk::isphal::GET_PROP(
      "vendor.isp.drzs8t_r1.disable", 0);  // 0: enable, 1: disable

  // DRZS8T
  ctrl->debug_ctl_disable.bDRZS8T_R2 = mtk::isphal::GET_PROP(
      "vendor.isp.drzs8t_r2.disable", 0);  // 0: enable, 1: disable

  // DRZS8T
  ctrl->debug_ctl_disable.bDRZS8T_D1 = mtk::isphal::GET_PROP(
      "vendor.isp.drzs8t_d1.disable", 0);  // 0: enable, 1: disable

  // QBPC
  ctrl->debug_ctl_disable.bQBPC_R1 = mtk::isphal::GET_PROP(
      "vendor.isp.qbpc_r1.disable", 0);  // 0: enable, 1: disable

  // DRZH2N
  ctrl->debug_ctl_disable.bDRZH2N_T7 = mtk::isphal::GET_PROP(
      "vendor.isp.drzh2n_t7.disable", 0);  // 0: enable, 1: disable

  // DRZH2N
  ctrl->debug_ctl_disable.bDRZH2N_T8 = mtk::isphal::GET_PROP(
      "vendor.isp.drzh2n_t8.disable", 0);  // 0: enable, 1: disable

  // DRZH2N
  ctrl->debug_ctl_disable.bDRZH2N_T9 = mtk::isphal::GET_PROP(
      "vendor.isp.drzh2n_t9.disable", 0);  // 0: enable, 1: disable
  // DRZS4N
  ctrl->debug_ctl_disable.bDRZS4N_T1 = mtk::isphal::GET_PROP(
      "vendor.isp.drzs4n_t1.disable", 0);  // 0: enable, 1: disable

  // DRZS8T
  ctrl->debug_ctl_disable.bDRZS8T_T1 = mtk::isphal::GET_PROP(
      "vendor.isp.drzs8t_t1.disable", 0);  // 0: enable, 1: disable

  // TCC
  ctrl->debug_ctl_disable.bTCC_P1A = mtk::isphal::GET_PROP(
      "vendor.isp.tcc_p1a.disable", 0);  // 0: enable, 1: disable

  // TCC
  ctrl->debug_ctl_disable.bTCC_P1B = mtk::isphal::GET_PROP(
      "vendor.isp.tcc_p1b.disable", 0);  // 0: enable, 1: disable

  // DRZ8T
  ctrl->debug_ctl_disable.bDRZ8T_P1A = mtk::isphal::GET_PROP(
      "vendor.isp.drz8t_p1a.disable", 0);  // 0: enable, 1: disable

  // WPE
  ctrl->debug_ctl_disable.bWPE_E1A = mtk::isphal::GET_PROP(
      "vendor.isp.wpe_e1a.disable", 0);  // 0: enable, 1: disable
  ctrl->debug_ctl_disable.bWPE_E1B = mtk::isphal::GET_PROP(
      "vendor.isp.wpe_e1b.disable", 0);  // 0: enable, 1: disable
  ctrl->debug_ctl_disable.bWPE_E1C = mtk::isphal::GET_PROP(
      "vendor.isp.wpe_e1c.disable", 0);  // 0: enable, 1: disable

  // DRZ8T
  ctrl->debug_ctl_disable.bDRZ8T_P1B = mtk::isphal::GET_PROP(
      "vendor.isp.drz8t_p1b.disable", 0);  // 0: enable, 1: disable

  // URZ6T
  ctrl->debug_ctl_disable.bURZ6T_P1A = mtk::isphal::GET_PROP(
      "vendor.isp.urz6t_p1a.disable", 0);  // 0: enable, 1: disable

  // URZ6T
  ctrl->debug_ctl_disable.bURZ6T_P1B = mtk::isphal::GET_PROP(
      "vendor.isp.urz6t_p1b.disable", 0);  // 0: enable, 1: disable

  return 0;
}

bool TuningControlFlow::getDisableCtrl(
  mtk::isphal::v1_0::IspBlockControl& rCamInfo, eISP_MOUDLE_CONTORL module) {
  // get the disable top control in pointer rCamInfo.pModulesCtrl
  // stage : 0/P1, 1/P2
  const int *pCtrl = reinterpret_cast<const int*>(rCamInfo.pModulesCtrl);

  if (pCtrl) {
    HAL_LLD2_IF(false,
      "Module Ctrl debug: pCtrl(%p) module(%d) pCtrl[module](%d)",
      pCtrl, module, pCtrl[module]);
    return pCtrl[module];
  } else {
    HAL_LLD2_IF(false, "Module Ctrl debug: pModulesCtrl is null");
  }

  return MFALSE;
}

void updateIspControlsByMetaModuleControl(
    size_t sensor_idx,
    size_t sensor_dev,
    mtk::isphal::v1_0::IspBlockControl* ctrl) {
  int stage = ctrl->i4CtrlStage;
  int adb_enable = mtk::isphal::GET_PROP("vendor.isp.module_ctrl.enable",
                                         1);  // 1: enable, 0: disable

  const int* pCtrl = reinterpret_cast<const int*>(ctrl->pModulesCtrl);
  bool enable = (adb_enable && pCtrl);

  if (enable) {
    if (stage == static_cast<int>(IDXCACHE_STAGE_P1)) {  // P1
      ctrl->debug_ctl_disable.bOBC_R1 |=
        TuningControlFlow::getDisableCtrl(*ctrl, M_OBC);
      ctrl->debug_ctl_disable.bOBC_R2 |=
        TuningControlFlow::getDisableCtrl(*ctrl, M_OBC);
      ctrl->debug_ctl_disable.bOBC_R3 |=
        TuningControlFlow::getDisableCtrl(*ctrl, M_OBC);
      ctrl->debug_ctl_disable.bBPC_BPC_R1 |=
        TuningControlFlow::getDisableCtrl(*ctrl, M_BPC);
      ctrl->debug_ctl_disable.bBPC_BPC_R2 |=
        TuningControlFlow::getDisableCtrl(*ctrl, M_BPC);
      ctrl->debug_ctl_disable.bBPC_BPC_R3 |=
        TuningControlFlow::getDisableCtrl(*ctrl, M_BPC);
      ctrl->debug_ctl_disable.bRNR_R1 |=
        TuningControlFlow::getDisableCtrl(*ctrl, M_RNR);
      ctrl->debug_ctl_disable.bRNR_R2 |=
        TuningControlFlow::getDisableCtrl(*ctrl, M_RNR);
      ctrl->debug_ctl_disable.bRNR_R3 |=
        TuningControlFlow::getDisableCtrl(*ctrl, M_RNR);
      ctrl->debug_ctl_disable.bRGBWM_R1 |=
        TuningControlFlow::getDisableCtrl(*ctrl, M_RGBWM);
      ctrl->debug_ctl_disable.bBPC_CT_R1 |=
        TuningControlFlow::getDisableCtrl(*ctrl, M_CT);
      ctrl->debug_ctl_disable.bBPC_CT_R2 |=
        TuningControlFlow::getDisableCtrl(*ctrl, M_CT);
      ctrl->debug_ctl_disable.bBPC_CT_R3 |=
        TuningControlFlow::getDisableCtrl(*ctrl, M_CT);
      ctrl->debug_ctl_disable.bBPC_PDC_R1 |=
        TuningControlFlow::getDisableCtrl(*ctrl, M_PDC);
      ctrl->debug_ctl_disable.bBPC_PDC_R2 |=
        TuningControlFlow::getDisableCtrl(*ctrl, M_PDC);
      ctrl->debug_ctl_disable.bBPC_PDC_R3 |=
        TuningControlFlow::getDisableCtrl(*ctrl, M_PDC);
      ctrl->debug_ctl_disable.bFUS_R1 |=
        TuningControlFlow::getDisableCtrl(*ctrl, M_FUS);
      ctrl->debug_ctl_disable.bDGN_R1 |=
        TuningControlFlow::getDisableCtrl(*ctrl, M_DGN);
      ctrl->debug_ctl_disable.bLSC_R1 |=
        TuningControlFlow::getDisableCtrl(*ctrl, M_LSC);
      ctrl->debug_ctl_disable.bCAC_R1 |=
        TuningControlFlow::getDisableCtrl(*ctrl, M_CAC);
      ctrl->debug_ctl_disable.bWB_R1 |=
        TuningControlFlow::getDisableCtrl(*ctrl, M_WB);
      ctrl->debug_ctl_disable.bHLR_R1 |=
        TuningControlFlow::getDisableCtrl(*ctrl, M_HLR);
      ctrl->debug_ctl_disable.bLTM_R1 |=
        TuningControlFlow::getDisableCtrl(*ctrl, M_LTM);
      ctrl->debug_ctl_disable.bLTMS_R1 |=
        TuningControlFlow::getDisableCtrl(*ctrl, M_LTMS);
      ctrl->debug_ctl_disable.bDM_R1 |=
        TuningControlFlow::getDisableCtrl(*ctrl, M_DM);
      ctrl->debug_ctl_disable.bCCM_R1 |=
        TuningControlFlow::getDisableCtrl(*ctrl, M_CCM);
      ctrl->debug_ctl_disable.bCCM_R2 |=
        TuningControlFlow::getDisableCtrl(*ctrl, M_CCM);
      ctrl->debug_ctl_disable.bCCM_R3 |=
        TuningControlFlow::getDisableCtrl(*ctrl, M_CCM);
      ctrl->debug_ctl_disable.bGGM_R1 |=
        TuningControlFlow::getDisableCtrl(*ctrl, M_GGM);
      ctrl->debug_ctl_disable.bGGM_R2 |=
        TuningControlFlow::getDisableCtrl(*ctrl, M_GGM);
      ctrl->debug_ctl_disable.bGGM_R3 |=
        TuningControlFlow::getDisableCtrl(*ctrl, M_GGM);
      ctrl->debug_ctl_disable.bG2C_R1 |=
        TuningControlFlow::getDisableCtrl(*ctrl, M_G2C);
      ctrl->debug_ctl_disable.bG2C_R2 |=
        TuningControlFlow::getDisableCtrl(*ctrl, M_G2C);
      ctrl->debug_ctl_disable.bG2C_R3 |=
        TuningControlFlow::getDisableCtrl(*ctrl, M_G2C);
      ctrl->debug_ctl_disable.bTCYS_R1 |=
        TuningControlFlow::getDisableCtrl(*ctrl, M_TCYS);

      ctrl->debug_ctl_disable.bTCY_R1 |=
        TuningControlFlow::getDisableCtrl(*ctrl, M_TCY);
      ctrl->debug_ctl_disable.bTCY_R2 |=
        TuningControlFlow::getDisableCtrl(*ctrl, M_TCY);
      ctrl->debug_ctl_disable.bCGN_R1 |=
        TuningControlFlow::getDisableCtrl(*ctrl, M_CGN);
      ctrl->debug_ctl_disable.bSLK |=
        TuningControlFlow::getDisableCtrl(*ctrl, M_SLK);
      ctrl->debug_ctl_disable.bDRZH2N_R1 |=
        TuningControlFlow::getDisableCtrl(*ctrl, M_DRZH2N);
      ctrl->debug_ctl_disable.bDRZH2N_R2 |=
        TuningControlFlow::getDisableCtrl(*ctrl, M_DRZH2N);
      ctrl->debug_ctl_disable.bDRZH2N_R3 |=
        TuningControlFlow::getDisableCtrl(*ctrl, M_DRZH2N);
      ctrl->debug_ctl_disable.bDRZH2N_R4 |=
        TuningControlFlow::getDisableCtrl(*ctrl, M_DRZH2N);
      ctrl->debug_ctl_disable.bDRZH2N_R5 |=
        TuningControlFlow::getDisableCtrl(*ctrl, M_DRZH2N);
      ctrl->debug_ctl_disable.bDRZH2N_R6 |=
        TuningControlFlow::getDisableCtrl(*ctrl, M_DRZH2N);
      ctrl->debug_ctl_disable.bDRZH2N_R7 |=
        TuningControlFlow::getDisableCtrl(*ctrl, M_DRZH2N);
      ctrl->debug_ctl_disable.bDRZH2N_R8 |=
        TuningControlFlow::getDisableCtrl(*ctrl, M_DRZH2N);
      ctrl->debug_ctl_disable.bDRZS4N_R1 |=
        TuningControlFlow::getDisableCtrl(*ctrl, M_DRZS4N);
      ctrl->debug_ctl_disable.bDRZS4N_R3 |=
        TuningControlFlow::getDisableCtrl(*ctrl, M_DRZS4N);

      ctrl->debug_ctl_disable.bDRZS8T_R1 |=
        TuningControlFlow::getDisableCtrl(*ctrl, M_DRZS8T);
      ctrl->debug_ctl_disable.bDRZS8T_R2 |=
        TuningControlFlow::getDisableCtrl(*ctrl, M_DRZS8T);
      ctrl->debug_ctl_disable.bQBPC_R1 |=
        TuningControlFlow::getDisableCtrl(*ctrl, M_QBPC);
    } else if (stage == static_cast<int>(IDXCACHE_STAGE_P2)) {  // P2
      ctrl->debug_ctl_disable.bOBC_T1 |=
        TuningControlFlow::getDisableCtrl(*ctrl, M_OBC);
      ctrl->debug_ctl_disable.bBPC_BPC_T1 |=
        TuningControlFlow::getDisableCtrl(*ctrl, M_BPC);
      ctrl->debug_ctl_disable.bBPC_CT_T1 |=
        TuningControlFlow::getDisableCtrl(*ctrl, M_CT);
      ctrl->debug_ctl_disable.bBPC_PDC_T1 |=
        TuningControlFlow::getDisableCtrl(*ctrl, M_PDC);
      ctrl->debug_ctl_disable.bRNR_T1 |=
        TuningControlFlow::getDisableCtrl(*ctrl, M_RNR);
      ctrl->debug_ctl_disable.bRGBWM_T1 |=
        TuningControlFlow::getDisableCtrl(*ctrl, M_RGBWM);
      ctrl->debug_ctl_disable.bDGN_T1 |=
        TuningControlFlow::getDisableCtrl(*ctrl, M_DGN);
      ctrl->debug_ctl_disable.bLSC_T1 |=
        TuningControlFlow::getDisableCtrl(*ctrl, M_LSC);
      ctrl->debug_ctl_disable.bCAC_T1 |=
        TuningControlFlow::getDisableCtrl(*ctrl, M_CAC);
      ctrl->debug_ctl_disable.bWB_T1 |=
        TuningControlFlow::getDisableCtrl(*ctrl, M_WB);
      ctrl->debug_ctl_disable.bHLR_T1 |=
        TuningControlFlow::getDisableCtrl(*ctrl, M_HLR);
      ctrl->debug_ctl_disable.bLTM_T1 |=
        TuningControlFlow::getDisableCtrl(*ctrl, M_LTM);
      ctrl->debug_ctl_disable.bDM_T1 |=
        TuningControlFlow::getDisableCtrl(*ctrl, M_DM);
      ctrl->debug_ctl_disable.bCCM_T1 |=
        TuningControlFlow::getDisableCtrl(*ctrl, M_CCM);
      ctrl->debug_ctl_disable.bGGM_T1 |=
        TuningControlFlow::getDisableCtrl(*ctrl, M_GGM);
      ctrl->debug_ctl_disable.bIGGM_T1 |=
        TuningControlFlow::getDisableCtrl(*ctrl, M_GGM);
      ctrl->debug_ctl_disable.bC2G_T1 |=
        TuningControlFlow::getDisableCtrl(*ctrl, M_C2G);
      ctrl->debug_ctl_disable.bNDG_D1 |=
        TuningControlFlow::getDisableCtrl(*ctrl, M_NDG);

      ctrl->debug_ctl_disable.bTNC_D1 |=
        TuningControlFlow::getDisableCtrl(*ctrl, M_TNC);
      ctrl->debug_ctl_disable.bTNC_C3D_D1 |=
        TuningControlFlow::getDisableCtrl(*ctrl, M_C3D);
      ctrl->debug_ctl_disable.bTNC_LMC_D1 |=
        TuningControlFlow::getDisableCtrl(*ctrl, M_LMC);
      ctrl->debug_ctl_disable.bTNC_COLOR_D1 |=
        TuningControlFlow::getDisableCtrl(*ctrl, M_COLOR);
      ctrl->debug_ctl_disable.bTNCS_T1 |=
        TuningControlFlow::getDisableCtrl(*ctrl, M_TNCS);

      ctrl->debug_ctl_disable.bEE_D1 |=
        TuningControlFlow::getDisableCtrl(*ctrl, M_EE);
      ctrl->debug_ctl_disable.bCNR_CNR_D1 |=
        TuningControlFlow::getDisableCtrl(*ctrl, M_CNR);
      ctrl->debug_ctl_disable.bCNR_ABF_D1 |=
        TuningControlFlow::getDisableCtrl(*ctrl, M_ABF);
      ctrl->debug_ctl_disable.bAKS_D1 |=
        TuningControlFlow::getDisableCtrl(*ctrl, M_AKS);
      ctrl->debug_ctl_disable.bTNR_D1 |=
        TuningControlFlow::getDisableCtrl(*ctrl, M_TNR);
      ctrl->debug_ctl_disable.bREC_D1 |=
        TuningControlFlow::getDisableCtrl(*ctrl, M_REC);
      ctrl->debug_ctl_disable.bHPX_D1 |=
        TuningControlFlow::getDisableCtrl(*ctrl, M_HPX);
      ctrl->debug_ctl_disable.bHPX_D2 |=
        TuningControlFlow::getDisableCtrl(*ctrl, M_HPX);
      ctrl->debug_ctl_disable.bTDSHP_TDSHP_P1A |=
        TuningControlFlow::getDisableCtrl(*ctrl, M_TDSHP);
      ctrl->debug_ctl_disable.bTDSHP_TDSHP_P1B |=
        TuningControlFlow::getDisableCtrl(*ctrl, M_TDSHP);
      ctrl->debug_ctl_disable.bTDSHP_HFG_P1A |=
        TuningControlFlow::getDisableCtrl(*ctrl, M_HFG);
      ctrl->debug_ctl_disable.bTDSHP_HFG_P1B |=
        TuningControlFlow::getDisableCtrl(*ctrl, M_HFG);

      ctrl->debug_ctl_disable.bTCY_T1 |=
        TuningControlFlow::getDisableCtrl(*ctrl, M_TCY);
      ctrl->debug_ctl_disable.bTCY_T2 |=
        TuningControlFlow::getDisableCtrl(*ctrl, M_TCY);
      ctrl->debug_ctl_disable.bTCY_T5 |=
        TuningControlFlow::getDisableCtrl(*ctrl, M_TCY);
      ctrl->debug_ctl_disable.bTCY_D1 |=
        TuningControlFlow::getDisableCtrl(*ctrl, M_TCY);
      ctrl->debug_ctl_disable.bCGN_D1 |=
        TuningControlFlow::getDisableCtrl(*ctrl, M_CGN);
      ctrl->debug_ctl_disable.bME_E1 |=
        TuningControlFlow::getDisableCtrl(*ctrl, M_ME);
      ctrl->debug_ctl_disable.bMEMM_E1 |=
        TuningControlFlow::getDisableCtrl(*ctrl, M_MM);
      ctrl->debug_ctl_disable.bSLK |=
        TuningControlFlow::getDisableCtrl(*ctrl, M_SLK);
      ctrl->debug_ctl_disable.bSNR_D1 |=
        TuningControlFlow::getDisableCtrl(*ctrl, M_SNR);
      ctrl->debug_ctl_disable.bSNR_CNT_D1 |=
        TuningControlFlow::getDisableCtrl(*ctrl, M_CNT);
      ctrl->debug_ctl_disable.bSNRS_D1 |=
        TuningControlFlow::getDisableCtrl(*ctrl, M_SNRS);
      ctrl->debug_ctl_disable.bDRZH2N_D1 |=
        TuningControlFlow::getDisableCtrl(*ctrl, M_DRZH2N);
      ctrl->debug_ctl_disable.bDRZH2N_T1 |=
        TuningControlFlow::getDisableCtrl(*ctrl, M_DRZH2N);
      ctrl->debug_ctl_disable.bDRZH2N_T2 |=
        TuningControlFlow::getDisableCtrl(*ctrl, M_DRZH2N);
      ctrl->debug_ctl_disable.bDRZH2N_T3 |=
        TuningControlFlow::getDisableCtrl(*ctrl, M_DRZH2N);
      ctrl->debug_ctl_disable.bDRZH2N_T4 |=
        TuningControlFlow::getDisableCtrl(*ctrl, M_DRZH2N);
      ctrl->debug_ctl_disable.bDRZH2N_T5 |=
        TuningControlFlow::getDisableCtrl(*ctrl, M_DRZH2N);
      ctrl->debug_ctl_disable.bDRZH2N_T6 |=
        TuningControlFlow::getDisableCtrl(*ctrl, M_DRZH2N);
      ctrl->debug_ctl_disable.bDRZS8T_D1 |=
        TuningControlFlow::getDisableCtrl(*ctrl, M_DRZS8T);
      ctrl->debug_ctl_disable.bDRZH2N_T7 |=
        TuningControlFlow::getDisableCtrl(*ctrl, M_DRZH2N);
      ctrl->debug_ctl_disable.bDRZH2N_T8 |=
        TuningControlFlow::getDisableCtrl(*ctrl, M_DRZH2N);
      ctrl->debug_ctl_disable.bDRZH2N_T9 |=
        TuningControlFlow::getDisableCtrl(*ctrl, M_DRZH2N);
      ctrl->debug_ctl_disable.bDRZS4N_T1 |=
        TuningControlFlow::getDisableCtrl(*ctrl, M_DRZS4N);
      ctrl->debug_ctl_disable.bDRZS8T_T1 |=
        TuningControlFlow::getDisableCtrl(*ctrl, M_DRZS8T);
      ctrl->debug_ctl_disable.bTCC_P1A |=
        TuningControlFlow::getDisableCtrl(*ctrl, M_TCC);
      ctrl->debug_ctl_disable.bTCC_P1B |=
        TuningControlFlow::getDisableCtrl(*ctrl, M_TCC);
      ctrl->debug_ctl_disable.bDRZ8T_P1A |=
        TuningControlFlow::getDisableCtrl(*ctrl, M_DRZ8T);
      ctrl->debug_ctl_disable.bDRZ8T_P1B |=
        TuningControlFlow::getDisableCtrl(*ctrl, M_DRZ8T);
      ctrl->debug_ctl_disable.bURZ6T_P1A |=
        TuningControlFlow::getDisableCtrl(*ctrl, M_URZ6T);
      ctrl->debug_ctl_disable.bURZ6T_P1B |=
        TuningControlFlow::getDisableCtrl(*ctrl, M_URZ6T);
    }
  } else {
    HAL_LLD2_IF(g_debug_flag,
                "module control doesn't enable, "
                "adb_enable(%d), pCtrl(%p), enable(%d)",
                adb_enable, pCtrl, enable);
  }

  return;
}

int TuningControlFlow::sendIspCtrl(v1_0::kISPCtrl_HalIsp_T eISPCtrl,
                                   intptr_t iArg1,
                                   uint32_t sizeArg1,
                                   intptr_t iArg2,
                                   uint32_t sizeArg2) {
  switch (eISPCtrl) {
    case v1_0::kISPCtrl_HalIsp_GetP2TuningInfo:
      // TODO(Michael) : please implement the content
      break;

    case v1_0::kISPCtrl_HalIsp_GetLCEGain:
      if (iArg1 != NULL && m_mgrs_holder.instance_tnc.get() != nullptr) {
        *reinterpret_cast<int32_t*>(iArg1) =
          m_mgrs_holder.instance_tnc.get()->getLatest_GtmCurrGain();
      } else {
        HAL_LLSUE1("input NULL pointer");
      }
      break;

    case v1_0::kISPCtrl_HalIsp_GetCustomTncGain:
      if (iArg1 != NULL && m_mgrs_holder.instance_tnc.get() != nullptr) {
        *reinterpret_cast<tnc2_main_out_cust_gain*>(iArg1) =
          m_mgrs_holder.instance_tnc.get()->getLatest_CustTncGain();
      } else {
        HAL_LLSUE1("input NULL pointer");
      }
      break;

    case v1_0::kISPCtrl_HalIsp_GetAINRParam:
      if (iArg1 != NULL && iArg2 != NULL) {
        m_tuning_provider.get()->sendcmd(
            ITuningDataProvider::
                kTuningProviderCmd_getNvram_Feature_interpolation,
            iArg1, sizeArg1, iArg2, sizeArg2);
      } else {
        HAL_LLSUE1("input NULL pointer");
      }
      break;

      case v1_0::kISPCtrl_HalIsp_GetAOVTuning:
      if (iArg1 != NULL && iArg2 != NULL) {
        m_tuning_provider.get()->sendcmd(
            ITuningDataProvider::
                kTuningProviderCmd_get_AOV_tuning,
            iArg1, sizeArg1, iArg2, sizeArg2);
      } else {
        HAL_LLSUE1("input NULL pointer");
      }
      break;
    case v1_0::kISPCtrl_HalIsp_GetAOVTuningSize:
      if (iArg1 != NULL) {
        m_tuning_provider.get()->sendcmd(
            ITuningDataProvider::
                kTuningProviderCmd_get_AOV_tuning_size,
            iArg1, sizeArg1, iArg2, sizeArg2);
      } else {
        HAL_LLSUE1("input NULL pointer");
      }
      break;

      /*
          case v1_0::kISPCtrl_HalIsp_GetMsfTuning_With_Luma:
            if (iArg1 != NULL && iArg2 != NULL) {
              v1_0::MSF_Luma_Calculator param;
              param.pMfbBuf = iArg1;
              param.luma = *(reinterpret_cast<uint32_t*>(iArg2));
              m_map_ispblocks["mfb_mfb"]->sendcmd(
                  v1_0::kCmdGetMSFTuningWithLuma,
                  reinterpret_cast<intptr_t>(m_tuning_provider.get()),
                  reinterpret_cast<intptr_t>(&param));
            } else {
              HAL_LLSUE1("input NULL pointer");
            }
            break;

          case v1_0::kISPCtrl_HalIsp_GetMaxRrzRatio:
             m_map_ispblocks["cam_rrz_r1"]->sendcmd(
                 v1_0::kCmdGetMaxRrzRatio, iArg1, iArg2);
             break;
          */

    default:

      HAL_LLSUD1("Unsupport Command(%d)", eISPCtrl);
      return -ENOTSUP;
  }
  return 0;
}

int TuningControlFlow::setEnableMask() {
  // TODO(MTK): Yang implement this function
  return 0;
}

};  // namespace v1
};  // namespace isphal
};  // namespace mtk
