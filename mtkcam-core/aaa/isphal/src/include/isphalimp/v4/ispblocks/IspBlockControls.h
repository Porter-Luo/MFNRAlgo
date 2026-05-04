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

#ifndef AAA_ISPHAL_SRC_INCLUDE_ISPHALIMP_V4_ISPBLOCKS_ISPBLOCKCONTROLS_H_
#define AAA_ISPHAL_SRC_INCLUDE_ISPHALIMP_V4_ISPBLOCKS_ISPBLOCKCONTROLS_H_

#include <isphal/IspControls.h>               // IspPerframeControl
#include <isphal/utils/Size.h>                // Size
#include <mtkcam-interfaces/isphal/Buffer.h>  // mtk::isphal::Buffer
#include <TuningCacheMgr_platform.h>

#include <tuning_mapping/cam_idx_struct_top_ctrl.h>
#include <tuning_mapping/cam_idx_struct_sw_top_ctrl.h>

// meta buffer
#include <camsys/mtk_cam_metabuf.h>
#include <imgsys/mtk_img_metabuf.h>

// custom
#include <camera_custom_isp_nvram.h>

#include <bitset>         // std::bitset
#include <cstdint>        // uint32_t
#include <memory>         // std::shared_ptr
#include <string>         // std::string
#include <unordered_map>  // std::unordered_map
#include <map>
#include <vector>         // std::vector
#include <deque>
#include <utility>        // std::pair

// drzh2n read data
#include "BasicModule/auto/isp/isp_db_Type.h"

namespace mtk {
namespace isphal {
namespace v1_0 {

/**
 * ISP functions.
 *  @note: this enumeration might be confidential, and maybe remove for
 *      open platform projects.
 *  @todo: TODO: need to separate the public (open to world-wide) and
 *  private (MTK) headers
 */
enum IspFunction {
  kIspFuncOBC = 0,
  kIspFuncLSC,
  kIspFuncBPC,
  kIspFuncCT,
  kIspFuncPDC,
  kIspFuncDGN,  // 5
  kIspFuncWB,
  kIspFuncHLR,
  kIspFuncLTM,
  kIspFuncSLK,
  kIspFuncDM,  // 10
  kIspFuncLDNR,
  kIspFuncFLC,
  kIspFuncCCM,
  kIspFuncGGM,
  kIspFuncYNR,  // 15
  kIspFuncLCE,
  kIspFuncDCE,
  kIspFuncEE,
  kIspFuncCNR,
  kIspFuncCCR,  // 20
  kIspFuncABF,
  kIspFuncBOK,
  kIspFuncCOLOR,
  kIspFuncMIX,
  kIspFuncMFB,  // 25
  kIspFuncLPCNR,
  kIspFuncYNR_LINK,
  kIspFuncAKS,
  kIspFuncFUS,
  kIspFuncNDG,  // 30
  kIspFuncG2C,
  kIspFuncC2G,
  kIspFuncG2CX,
  kIspFuncACTS,
  kIspFuncCAC,
  kIspFuncDRZH2N,
  kIspFuncDRZS4N,
  kIspFuncDRZS8T,
  kIspFuncHPX,
  kIspFuncQBPC,
  kIspFuncQRM,
  kIspFuncREC,
  kIspFuncRZH1N2T,
  kIspFuncRZH4N6T,
  kIspFuncSNR,
  kIspFuncSNRS,
  kIspFuncTCY,
  kIspFuncTDSHP,
  kIspFuncHFG,
  kIspFuncTNC,
  kIspFuncTNCS,
  kIspFuncTNR,
  kIspFuncURZC2T,
  kIspFuncURZS2T,
  kIspFuncLTMS,
  kIspFuncIGGM,
  kIspFuncFRZ,
  kIspFuncME,
  kIspFuncMM,
  kIspFuncTSFS,
  kIspFuncMSYUV,
  // indicates to the count
  kIspFuncCount
};

/*
 * Since usually bitmask of ISP function was declared by a 64 bits integer,
 * the count of ISP function must be smaller 64, otherwise, some implementation
 * may be necessary to be re-implemented.
 */
static_assert(kIspFuncCount < 64, "kIspFuncCount must be smaller than 64");

enum IspBlockCmd {
  kCmdUndefined = 0,
  kCmdSetMtkAeInfo,
  kCmdSetMtkIdentity,
  kCmdGetFactoryModeParam,
  kCmdGetMSFTuningWithLuma,
  kCmdGetMaxRrzRatio,
  kCmdMaximum,
};

/**
 * Config control to ISP blocks.
 */
struct IspBlockConfig : v1_0::IspConfigContrl {
} MTK_ISPHAL_ALIGN_DEFAULT;

struct TemporalSmoothInfo {
  bool is_valid = false;
  uint8_t* p_last_shading_table = nullptr;
  uint8_t* p_last_tsfso = nullptr;
  int32_t last_frame_num = 0;
  float mv_sum_x = 0;
  float mv_sum_y = 0;
};

struct ltm_meta_info {
  enum { COUNT = 27, COUNT_CURVE = 1728, COUNT_CLP = 108 };
  // bayer
  uint32_t p1_ltm_data[COUNT];
  uint32_t p1_ltm_curve[COUNT_CURVE];
  uint32_t p1_ltm_clp[COUNT_CLP];
  uint32_t p2_ltm_data[COUNT];
  uint32_t p2_ltm_curve[COUNT_CURVE];
  uint32_t p2_ltm_clp[COUNT_CLP];
};

/**
 * Per-frame control to ISP blocks, inherits to the public struct
 * 'IspPerframeControl'.
 */
struct IspBlockControl {
  v1_0::IspPerframeControl* base;
  v1_0::IspImgSysControl*   base_imgsys;
  const v1_0::IspReadOnlyControl* base_3a;
  const uint8_t* base_shading_table;
  const uint8_t* base_shading_table_w;
  const uint8_t* base_tsfso;
  const uint8_t* base_ltm_data;
  uint32_t ltm_data_size;
  bool ltm_data_valid;
  const uint8_t* base_ltm_data_w;
  uint32_t ltm_data_size_w;
  bool ltm_data_valid_w;

  bool hadUpdateConfig;
  int i4CtrlStage;  // 0:P1 - 1:P2
  const uint8_t* pModulesCtrl;

  // port set to halispadapter
  std::map<uint32_t, uint8_t*> base_port_select_info;

  // port id to depth
  std::unordered_map<uint32_t, size_t> bitdepth_map;

  // debug top for isp modules
  ISP_DEBUG_CONTROL_T debug_ctl_disable;

  // old bProfileRequest
  std::bitset<F_TOP_DB_MODULE_NUM> function_control;

  // VHDR (HwBlockOBC's offset RGB)
  struct VHDR_SETTING {
    struct {
      struct {
        int32_t r : 22;
        int32_t gr : 22;
        int32_t gb : 22;
        int32_t b : 22;
        int32_t avg : 22;
        int32_t avg_with_bit : 22;
        float max_ofst;
      } ofst;

      int32_t min_hw_obc_gain;
      int64_t OBC_OFST_OP_R;
      int64_t OBC_OFST_OP_GR;
      int64_t OBC_OFST_OP_GB;
      int64_t OBC_OFST_OP_B;
      uint32_t OBC_BLD_MXRT;
      uint32_t OBC_BLD_LOW;
      uint32_t OBC_BLD_SLP;
      int32_t bit_diff;
      uint32_t sw_gray_sync;
      uint32_t dyn_obc_en;
      int64_t fw_max_ofst_r;
      int64_t fw_max_ofst_gr;
      int64_t fw_max_ofst_gb;
      int64_t fw_max_ofst_b;
      bool is_valid;
    } hwblock_obc_info;
    vhdr_operator_info operator_info;
    bool is_valid;
    uint32_t rnrNoiseRatioEst;
  } vhdr_instance_info[4];

  // CRM bit mapping info of VHDR
  uint32_t crm_operator_bit;

  // E_R mapping info of VHDR
  uint32_t er_mapping;

  // for TuningDataProvider::queryTuningIdxAllModule()
  std::vector<bool> module_enable;
  TUNING_CACHE_KEY_ARRAY cache_keys;

  // Top control on/off status for all hwblock
  // module index -> submodule index -> on/off
  std::vector<std::vector<bool>> module_disable;


  // nvram group enum for each module
  std::vector<uint32_t> module_nvram_group;

#define ALL_RESULT_MAX_COUNT (IDXCACHE_VALTYPE_NUM)

  // cache info
  TUNING_CACHE_SYSTEM_INFO_T system_info;
  TUNING_CACHE_OUT_T cache_info;
  std::shared_ptr<AllModuleQueryResult> all_result[ALL_RESULT_MAX_COUNT];
  bool all_result_status[ALL_RESULT_MAX_COUNT];

  // buffers
  Buffer bpc_table;

  struct {
    Buffer eis_wpe_map_x;
    Buffer eis_wpe_map_y;
    Buffer eis_wpe_map_x_p;
    Buffer eis_wpe_map_y_p;
    Buffer icgyro_mv;
    Buffer icgyro_fst;
    Buffer icgyro_mmg_fst;
    Buffer icgyro_mil;
  } ic_gyro_info;

  // ME buffer
  Buffer me0_fst;
  Buffer me0_fmb;
  Buffer me1_fst;
  void* in_hwme_mode0_reg;
  uint32_t* in_fw_me_fst;
  int32_t* in_memm_mmg_fst;
  uint32_t* in_wpe_bw_info;
  Buffer in_gyro_mv;
  Buffer in_eis_mv;
  uint32_t* out_fw_me_fst;
  uint32_t* out_memm_mmg_fst;
  void* out_fw_mm_mil;
  Buffer warp_map_x;
  Buffer warp_map_y;

  // TNCS Statictis Buffer
  struct {
    Buffer buf_tncso;
    Buffer buf_tncsbo;
    Buffer buf_tncsho;
    Buffer buf_tncsyo;
    mtk::isphal::Size bces_block_num;
    mtk::isphal::Size tncso_size;
  } tnc_static_info;

  struct {
    bool valid;
    Buffer tnc_f1_reg;
    Buffer tnc_f1_param;
  } tnc_f0_f1_sync_info;

  mtk::isphal::Buffer buf_isp_history;

  // AI color buffer
  AiCaptureInfo* in_ai_capture_info;
  AiStreamingInfo* in_ai_streaming_info;
  uint8_t* out_csmci;

  struct {
    bool valid;
    Buffer in_csmcso;
  } csmc_stat_capture_info, csmc_stat_streaming_info;

  /**
   *PQ info.
   */
  struct {
    struct {
      uint32_t ratio;
      uint32_t serial_id;
      bool active_tcc;
      bool is_valid;
    } port_info[2];
  } all_pq_info;

  /**
   *WPE info.
   */
  struct {
    struct {
      bool is_motion;
      bool is_valid;
    } port_info[3];
  } all_wpe_info;


  // Lsc RA value
  uint32_t lsc_ra;

  bool snr_cache_read;

  // msyuv
  void* msyuv_ee_preg;
  void* msyuv_cnr_preg;
  void* msyuv_snr_preg;
  void* msyuv_snrs_preg;

  // ggm db pointer
  void* ggm_db;

  // cct
  bool bDynamicCCM;
  bool ccm_interpolation;

  // tnr need gtm curve
  bool isTnrNeedGtm;

  // ISP EXIF SW TAG Pointer
  void* pIspSwTags;
  void* pIspSwTagsWpath;

  // Shading Debug Info
  void* pShadingDbgInfo;

  // AI Tsf Input
  void* pAiTsfInput;

  // AI Tsf Input
  int32_t tsfs_bit_depth;

  // bit info for AINR or customer's flow
  struct {
    bool enable;
    uint8_t hlr_bit;
    uint8_t ltm_bit;
  } bit_info;

  int c3d_tbl_custom_enable;
  uint32_t ccm_aac;

  struct {
    bool valid;
    uint32_t* setting;
  } user_ccm;

  std::vector<std::pair<mcam::Dataspace,  mtk::isphal::ImageDomain>>
    in_color_space;
  std::vector<std::pair<mcam::Dataspace,  mtk::isphal::ImageDomain>>
    out_color_space;
  kISPErr_T ret_err_color_space = kISPErr_NoErr;

  // User Setting of LTM (eg: AI-HDR)
  // struct is mtk::isphal::UserSettingLtm*
  void* userSettingLtm;
  void* userSettingTnc;
  void* userSettingAwb;

  // metabuffer address
  uint8_t* meta_va;
  uint32_t meta_size;

  void init(IspPerframeControl* ispPerframeControl,
            IspImgSysControl* ispImgsysControl,
            const IspReadOnlyControl* ispReadOnlyControl,
            const uint8_t* modulesCtrl,
            uint8_t* tuningbuf_va = nullptr,
            uint32_t tuningbuf_size = 0) {
    base = ispPerframeControl;
    base_imgsys = ispImgsysControl;
    base_3a = ispReadOnlyControl;
    base_shading_table = nullptr;
    base_shading_table_w = nullptr;
    base_tsfso = nullptr;
    base_ltm_data = nullptr;
    ltm_data_size = 0;
    ltm_data_valid = true;
    base_ltm_data_w = nullptr;
    ltm_data_size_w = 0;
    ltm_data_valid_w = true;
    base_port_select_info.clear();
    hadUpdateConfig = false;
    i4CtrlStage = 0;
    pModulesCtrl = modulesCtrl;

    bitdepth_map.clear();
    in_color_space.clear();
    out_color_space.clear();
    ret_err_color_space = kISPErr_NoErr;

    bDynamicCCM = true;
    ccm_interpolation = true;
    isTnrNeedGtm = false,
    lsc_ra = 32;
    snr_cache_read = false;
    crm_operator_bit = 0;
    er_mapping = 0;

    ggm_db = nullptr;
    pIspSwTags = nullptr;
    pIspSwTagsWpath = nullptr;
    pShadingDbgInfo = nullptr;
    pAiTsfInput     = nullptr;
    msyuv_ee_preg   = nullptr;
    msyuv_cnr_preg  = nullptr;
    msyuv_snr_preg  = nullptr;
    msyuv_snrs_preg = nullptr;
    in_hwme_mode0_reg   = nullptr;
    in_fw_me_fst        = nullptr;
    in_memm_mmg_fst    = nullptr;
    in_wpe_bw_info      = nullptr;
    out_fw_me_fst       = nullptr;
    out_fw_mm_mil       = nullptr;
    out_memm_mmg_fst   = nullptr;
    in_ai_capture_info = nullptr;
    in_ai_streaming_info = nullptr;
    out_csmci           = nullptr;
    userSettingLtm      = nullptr;
    userSettingTnc      = nullptr;
    userSettingAwb      = nullptr;
    meta_va = tuningbuf_va;
    meta_size = tuningbuf_size;
    warp_map_x.reset();
    warp_map_y.reset();
    for (auto& it : vhdr_instance_info) {
      it.is_valid = false;
      it.hwblock_obc_info.is_valid = false;
      it.rnrNoiseRatioEst = 512;
    }
    all_pq_info.port_info[0].is_valid = false;
    all_pq_info.port_info[1].is_valid = false;
    csmc_stat_streaming_info.valid = false;
    csmc_stat_capture_info.valid = false;
    all_wpe_info.port_info[0].is_valid = false;
    all_wpe_info.port_info[1].is_valid = false;
    all_wpe_info.port_info[2].is_valid = false;
    tnc_f0_f1_sync_info.valid = false;
    me0_fst.reset();
    me0_fmb.reset();
    me1_fst.reset();
    ic_gyro_info.eis_wpe_map_x.reset();
    ic_gyro_info.eis_wpe_map_y.reset();
    ic_gyro_info.eis_wpe_map_x_p.reset();
    ic_gyro_info.eis_wpe_map_y_p.reset();
    ic_gyro_info.icgyro_mv.reset();
    ic_gyro_info.icgyro_fst.reset();
    ic_gyro_info.icgyro_mmg_fst.reset();
    ic_gyro_info.icgyro_mil.reset();

    memset(&tnc_static_info, 0, sizeof(tnc_static_info));
    debug_ctl_disable = {};
    cache_keys.cache_key_size = 0;
    memset(&all_result_status, 0, sizeof(all_result_status));
    for (int i = 0; i < ALL_RESULT_MAX_COUNT; ++i) {
      all_result[i] = nullptr;
    }
    bit_info = {};
    user_ccm.valid = false;
    tsfs_bit_depth = -1;
    c3d_tbl_custom_enable = 0;
  }

  void resizeArr4Module(uint32_t module_num,
                        std::vector<uint32_t>& sub_module_num_list) {
    module_disable.resize(module_num + 2);
    for (int i = 0 ; i < (module_num + 2) ; i++) {
      module_disable[i].resize(sub_module_num_list[i]);
    }
    module_nvram_group.resize(module_num + 2);
  }
} MTK_ISPHAL_ALIGN_DEFAULT;

};      // namespace v1_0
};      // namespace isphal
};      // namespace mtk
#endif  // AAA_ISPHAL_SRC_INCLUDE_ISPHALIMP_V4_ISPBLOCKS_ISPBLOCKCONTROLS_H_
