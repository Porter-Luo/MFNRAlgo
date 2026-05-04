/********************************************************************************************
 *     Copyright [2020] <MediaTek>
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

#define LOG_TAG "tuning_cache_mgr"

// utils
#include <aaa_types.h>
#include <isphal/utils/InstanceTemplate.h>
#include <isphalimp/utils/Log.h>         // MTKISPHAL_LOG
#include <isphalimp/utils/Properties.h>  // mtk::isphal::GET_PROP
#include <Log_util.h>

#include <TuningCacheMgr.h>
#include <aaa_trace.h>
#include <mtkcam-interfaces/hw/sensor/IHalSensor.h>
#include <mtkcam-interfaces/utils/std/Log.h>
#include <mtkcam-interfaces/utils/std/Trace.h>
#include <mtkcam-interfaces/utils/std/ULog.h>
#include <private/aaa_utils.h>
#include <array>
#include <memory>
#include <vector>

/*
struct ModuleInfo{
    int module;
    int dataSize;
    int dataDepth;
    int ruleGroup;
    std::vector<int> moduleDependency;
};
*/

#define TUNING_CACHE_REGISTER_BEGIN() {
#define TUNING_CACHE_REGISTER_TUING_CACHE_MODULE_RULE_GROUP_DEPTH( \
    MODULE_ID, RULEGROUP, DEPTH)                                   \
  m_module_info[MODULE_ID].module = MODULE_ID;                     \
  m_module_info[MODULE_ID].ruleGroup = RULEGROUP;                  \
  m_module_info[MODULE_ID].dataDepth = DEPTH;

#define TUNING_CACHE_REGISTER_TUING_CACHE_MODULE_RULE_DEPENDENCY(MODULE_ID,  \
                                                                 DEPENDENCY) \
  m_module_info[MODULE_ID].moduleDependency.push_back(DEPENDENCY);

#define TUNING_CACHE_REGISTER_END() }

void TuningCacheMgr::eNumMapping() {
  HAL_LLSD1("");
  module_enum_map["cam_acts_r1"] = kTuningCache_Module_cam_acts_r1;
  module_enum_map["img_aks_d1"] = kTuningCache_Module_img_aks_d1;
  module_enum_map["cam_bpc_r1"] = kTuningCache_Module_cam_bpc_r1;
  module_enum_map["cam_bpc_r2"] = kTuningCache_Module_cam_bpc_r2;
  module_enum_map["cam_bpc_r3"] = kTuningCache_Module_cam_bpc_r3;
  module_enum_map["img_bpc_t1"] = kTuningCache_Module_img_bpc_t1;
  module_enum_map["img_c2g_t1"] = kTuningCache_Module_img_c2g_t1;
  module_enum_map["cam_cac_r1"] = kTuningCache_Module_cam_cac_r1;
  module_enum_map["cam_ccm_r1"] = kTuningCache_Module_cam_ccm_r1;
  module_enum_map["cam_ccm_r2"] = kTuningCache_Module_cam_ccm_r2;
  module_enum_map["cam_ccm_r3"] = kTuningCache_Module_cam_ccm_r3;
  module_enum_map["img_ccm_t1"] = kTuningCache_Module_img_ccm_t1;
  module_enum_map["img_cnr_d1"] = kTuningCache_Module_img_cnr_d1;
  module_enum_map["cam_dgn_r1"] = kTuningCache_Module_cam_dgn_r1;
  module_enum_map["img_dgn_t1"] = kTuningCache_Module_img_dgn_t1;
  module_enum_map["cam_dm_r1"] = kTuningCache_Module_cam_dm_r1;
  module_enum_map["img_dm_t1"] = kTuningCache_Module_img_dm_t1;
  module_enum_map["cam_drzh2n_r1"] = kTuningCache_Module_cam_drzh2n_r1;
  module_enum_map["cam_drzh2n_r2"] = kTuningCache_Module_cam_drzh2n_r2;
  module_enum_map["cam_drzh2n_r3"] = kTuningCache_Module_cam_drzh2n_r3;
  module_enum_map["cam_drzh2n_r4"] = kTuningCache_Module_cam_drzh2n_r4;
  module_enum_map["cam_drzh2n_r5"] = kTuningCache_Module_cam_drzh2n_r5;
  module_enum_map["cam_drzh2n_r6"] = kTuningCache_Module_cam_drzh2n_r6;
  module_enum_map["cam_drzh2n_r7"] = kTuningCache_Module_cam_drzh2n_r7;
  module_enum_map["cam_drzh2n_r8"] = kTuningCache_Module_cam_drzh2n_r8;
  module_enum_map["img_drzh2n_d1"] = kTuningCache_Module_img_drzh2n_d1;
  module_enum_map["img_drzh2n_t1"] = kTuningCache_Module_img_drzh2n_t1;
  module_enum_map["img_drzh2n_t2"] = kTuningCache_Module_img_drzh2n_t2;
  module_enum_map["img_drzh2n_t3"] = kTuningCache_Module_img_drzh2n_t3;
  module_enum_map["img_drzh2n_t4"] = kTuningCache_Module_img_drzh2n_t4;
  module_enum_map["img_drzh2n_t5"] = kTuningCache_Module_img_drzh2n_t5;
  module_enum_map["img_drzh2n_t6"] = kTuningCache_Module_img_drzh2n_t6;
  module_enum_map["cam_drzh2n_r11"] = kTuningCache_Module_cam_drzh2n_r11;
  module_enum_map["cam_drzh2n_r12"] = kTuningCache_Module_cam_drzh2n_r12;
  module_enum_map["img_drzh2n_d2"] = kTuningCache_Module_img_drzh2n_d2;
  module_enum_map["img_drzh2n_t7"] = kTuningCache_Module_img_drzh2n_t7;
  module_enum_map["img_drzh2n_t8"] = kTuningCache_Module_img_drzh2n_t8;
  module_enum_map["img_drzh2n_t9"] = kTuningCache_Module_img_drzh2n_t9;
  module_enum_map["cam_drzs4n_r1"] = kTuningCache_Module_cam_drzs4n_r1;
  module_enum_map["cam_drzs4n_r2"] = kTuningCache_Module_cam_drzs4n_r2;
  module_enum_map["cam_drzs4n_r3"] = kTuningCache_Module_cam_drzs4n_r3;
  module_enum_map["cam_drzs8t_r1"] = kTuningCache_Module_cam_drzs8t_r1;
  module_enum_map["cam_drzs8t_r2"] = kTuningCache_Module_cam_drzs8t_r2;
  module_enum_map["img_drzs8t_d1"] = kTuningCache_Module_img_drzs8t_d1;
  module_enum_map["img_ee_d1"] = kTuningCache_Module_img_ee_d1;
  module_enum_map["cam_frz_r1"] = kTuningCache_Module_cam_frz_r1;
  module_enum_map["cam_fus_r1"] = kTuningCache_Module_cam_fus_r1;
  module_enum_map["cam_g2c_r1"] = kTuningCache_Module_cam_g2c_r1;
  module_enum_map["cam_g2c_r2"] = kTuningCache_Module_cam_g2c_r2;
  module_enum_map["cam_g2c_r3"] = kTuningCache_Module_cam_g2c_r3;
  module_enum_map["img_g2cx_t1"] = kTuningCache_Module_img_g2cx_t1;
  module_enum_map["cam_ggm_r1"] = kTuningCache_Module_cam_ggm_r1;
  module_enum_map["cam_ggm_r2"] = kTuningCache_Module_cam_ggm_r2;
  module_enum_map["cam_ggm_r3"] = kTuningCache_Module_cam_ggm_r3;
  module_enum_map["img_ggm_t1"] = kTuningCache_Module_img_ggm_t1;
  module_enum_map["cam_hlr_r1"] = kTuningCache_Module_cam_hlr_r1;
  module_enum_map["img_hlr_t1"] = kTuningCache_Module_img_hlr_t1;
  module_enum_map["img_hpx_d1"] = kTuningCache_Module_img_hpx_d1;
  module_enum_map["img_hpx_d2"] = kTuningCache_Module_img_hpx_d2;
  module_enum_map["img_iggm_t1"] = kTuningCache_Module_img_iggm_t1;
  module_enum_map["img_lsc_t1"] = kTuningCache_Module_img_lsc_t1;
  module_enum_map["cam_ltm_r1"] = kTuningCache_Module_cam_ltm_r1;
  module_enum_map["img_ltm_t1"] = kTuningCache_Module_img_ltm_t1;
  module_enum_map["cam_ltms_r1"] = kTuningCache_Module_cam_ltms_r1;
  module_enum_map["img_me_e1"] = kTuningCache_Module_img_me_e1;
  module_enum_map["img_mm_e1"] = kTuningCache_Module_img_mm_e1;
  module_enum_map["img_msyuv_d1"] = kTuningCache_Module_img_msyuv_d1;
  module_enum_map["img_ndg_d1"] = kTuningCache_Module_img_ndg_d1;
  module_enum_map["cam_obc_r1"] = kTuningCache_Module_cam_obc_r1;
  module_enum_map["cam_obc_r2"] = kTuningCache_Module_cam_obc_r2;
  module_enum_map["cam_obc_r3"] = kTuningCache_Module_cam_obc_r3;
  module_enum_map["img_obc_t1"] = kTuningCache_Module_img_obc_t1;
  module_enum_map["img_qbpc_t1"] = kTuningCache_Module_img_qbpc_t1;
  module_enum_map["img_qrm_t1"] = kTuningCache_Module_img_qrm_t1;
  module_enum_map["img_rec_d1"] = kTuningCache_Module_img_rec_d1;
  module_enum_map["img_rzh4n6t_p1a"] = kTuningCache_Module_img_rzh4n6t_p1a;
  module_enum_map["img_rzh4n6t_p1b"] = kTuningCache_Module_img_rzh4n6t_p1b;
  module_enum_map["cam_slk_r1"] = kTuningCache_Module_cam_slk_r1;
  module_enum_map["img_slk_d1"] = kTuningCache_Module_img_slk_d1;
  module_enum_map["img_snr_d1"] = kTuningCache_Module_img_snr_d1;
  module_enum_map["img_snrs_d1"] = kTuningCache_Module_img_snrs_d1;
  module_enum_map["cam_tcy_r1"] = kTuningCache_Module_cam_tcy_r1;
  module_enum_map["cam_tcy_r2"] = kTuningCache_Module_cam_tcy_r2;
  module_enum_map["img_tcy_d1"] = kTuningCache_Module_img_tcy_d1;
  module_enum_map["img_tcy_d2"] = kTuningCache_Module_img_tcy_d2;
  module_enum_map["img_tcy_t1"] = kTuningCache_Module_img_tcy_t1;
  module_enum_map["img_tdshp_p1a"] = kTuningCache_Module_img_tdshp_p1a;
  module_enum_map["img_tdshp_p1b"] = kTuningCache_Module_img_tdshp_p1b;
  module_enum_map["img_tnc_d1"] = kTuningCache_Module_img_tnc_d1;
  module_enum_map["img_tncs_t1"] = kTuningCache_Module_img_tncs_t1;
  module_enum_map["img_tnr_d1"] = kTuningCache_Module_img_tnr_d1;
  module_enum_map["cam_tsfs_r1"] = kTuningCache_Module_cam_tsfs_r1;
  module_enum_map["cam_wb_r1"] = kTuningCache_Module_cam_wb_r1;
  module_enum_map["img_wb_t1"] = kTuningCache_Module_img_wb_t1;
  module_enum_map["img_drz8t_p1a"] = kTuningCache_Module_img_drz8t_p1a;
  module_enum_map["img_drz8t_p1b"] = kTuningCache_Module_img_drz8t_p1b;
  module_enum_map["img_drzf2n_t1"] = kTuningCache_Module_img_drzf2n_t1;
  module_enum_map["img_drzs8t_t1"] = kTuningCache_Module_img_drzs8t_t1;
  return;
}

bool TuningCacheMgr::module_info() {
  HAL_LLSD1("");

  checkFunc[kTuningCache_Rule_ALWAYS_CACHE] =
      std::bind(&TuningCacheMgr::checkRuleAlwaysCache,
        this, std::placeholders::_1,
                std::placeholders::_2);

  checkFunc[kTuningCache_Rule_ISO_1] =
      std::bind(&TuningCacheMgr::checkRuleISO, this, std::placeholders::_1,
                std::placeholders::_2);

  checkFunc[kTuningCache_Rule_ISO_2] =
      std::bind(&TuningCacheMgr::checkRuleISO2, this, std::placeholders::_1,
                std::placeholders::_2);

  checkFunc[kTuningCache_Rule_ISO_2_Scale] =
      std::bind(&TuningCacheMgr::checkRuleISO2_Scale, this,
                std::placeholders::_1, std::placeholders::_2);

  checkFunc[kTuningCache_Rule_CT_LV] =
      std::bind(&TuningCacheMgr::checkRuleCTLV, this, std::placeholders::_1,
                std::placeholders::_2);

  checkFunc[kTuningCache_Rule_FaceNR] =
    std::bind(&TuningCacheMgr::checkRuleFaceNR, this, std::placeholders::_1,
              std::placeholders::_2);

  TUNING_CACHE_REGISTER_BEGIN()

  int test = 0;
  test = mtk::isphal::GET_PROP("vendor.isp.cache.debug.aks",
                               1);  // 0: enable, 1: disable
  if (test) {
    TUNING_CACHE_REGISTER_TUING_CACHE_MODULE_RULE_GROUP_DEPTH(
        kTuningCache_Module_img_aks_d1, kTuningCache_Rule_ISO_2_Scale,
      m_module_depth)
  }
  test = mtk::isphal::GET_PROP("vendor.isp.cache.debug.bpc",
                               0);  // 0: enable, 1: disable
  if (test) {
    TUNING_CACHE_REGISTER_TUING_CACHE_MODULE_RULE_GROUP_DEPTH(
        kTuningCache_Module_cam_bpc_r1, kTuningCache_Rule_ISO_1, m_module_depth)
    TUNING_CACHE_REGISTER_TUING_CACHE_MODULE_RULE_GROUP_DEPTH(
        kTuningCache_Module_cam_bpc_r2, kTuningCache_Rule_ISO_1, m_module_depth)
    TUNING_CACHE_REGISTER_TUING_CACHE_MODULE_RULE_GROUP_DEPTH(
        kTuningCache_Module_cam_bpc_r3, kTuningCache_Rule_ISO_1, m_module_depth)
    TUNING_CACHE_REGISTER_TUING_CACHE_MODULE_RULE_GROUP_DEPTH(
        kTuningCache_Module_img_bpc_t1, kTuningCache_Rule_ISO_1, m_module_depth)
  }
  test = mtk::isphal::GET_PROP("vendor.isp.cache.debug.ccm",
                               0);  // 0: enable, 1: disable
  if (test) {
    TUNING_CACHE_REGISTER_TUING_CACHE_MODULE_RULE_GROUP_DEPTH(
        kTuningCache_Module_cam_ccm_r1, kTuningCache_Rule_CT_LV, m_module_depth)
    TUNING_CACHE_REGISTER_TUING_CACHE_MODULE_RULE_GROUP_DEPTH(
        kTuningCache_Module_cam_ccm_r2, kTuningCache_Rule_CT_LV, m_module_depth)
    TUNING_CACHE_REGISTER_TUING_CACHE_MODULE_RULE_GROUP_DEPTH(
        kTuningCache_Module_cam_ccm_r3, kTuningCache_Rule_CT_LV, m_module_depth)
    TUNING_CACHE_REGISTER_TUING_CACHE_MODULE_RULE_GROUP_DEPTH(
        kTuningCache_Module_img_ccm_t1, kTuningCache_Rule_CT_LV, m_module_depth)
  }

  test = mtk::isphal::GET_PROP("vendor.isp.cache.debug.c3d",
                               1);  // 0: enable, 1: disable
  if (test) {
    TUNING_CACHE_REGISTER_TUING_CACHE_MODULE_RULE_GROUP_DEPTH(
        kTuningCache_Module_tnc_c3d, kTuningCache_Rule_CT_LV, 10)
  }

  test = mtk::isphal::GET_PROP("vendor.isp.cache.debug.cnr",
                               1);  // 0: enable, 1: disable
  if (test) {
    TUNING_CACHE_REGISTER_TUING_CACHE_MODULE_RULE_GROUP_DEPTH(
        kTuningCache_Module_img_cnr_d1, kTuningCache_Rule_ISO_2_Scale,
        m_module_depth)
  }
  test = mtk::isphal::GET_PROP("vendor.isp.cache.debug.dm",
                               0);  // 0: enable, 1: disable
  if (test) {
    TUNING_CACHE_REGISTER_TUING_CACHE_MODULE_RULE_GROUP_DEPTH(
        kTuningCache_Module_cam_dm_r1, kTuningCache_Rule_ISO_1, m_module_depth)
    TUNING_CACHE_REGISTER_TUING_CACHE_MODULE_RULE_GROUP_DEPTH(
        kTuningCache_Module_img_dm_t1, kTuningCache_Rule_ISO_1, m_module_depth)
  }

  test = mtk::isphal::GET_PROP("vendor.isp.cache.debug.ee",
                               1);  // 0: enable, 1: disable
  if (test) {
    TUNING_CACHE_REGISTER_TUING_CACHE_MODULE_RULE_GROUP_DEPTH(
        kTuningCache_Module_img_ee_d1, kTuningCache_Rule_ISO_2_Scale,
      m_module_depth)
  }
  test = mtk::isphal::GET_PROP("vendor.isp.cache.debug.frz",
                               1);  // 0: enable, 1: disable
  if (test) {
    TUNING_CACHE_REGISTER_TUING_CACHE_MODULE_RULE_GROUP_DEPTH(
        kTuningCache_Module_cam_frz_r1, kTuningCache_Rule_ISO_1, m_module_depth)
  }
  test = mtk::isphal::GET_PROP("vendor.isp.cache.debug.msyuv",
                               1);  // 0: enable, 1: disable
  if (test) {
    TUNING_CACHE_REGISTER_TUING_CACHE_MODULE_RULE_GROUP_DEPTH(
        kTuningCache_Module_img_msyuv_d1, kTuningCache_Rule_ISO_2_Scale,
      m_module_depth)
    TUNING_CACHE_REGISTER_TUING_CACHE_MODULE_RULE_DEPENDENCY(
        kTuningCache_Module_img_msyuv_d1, kTuningCache_Module_img_snr_d1)
    TUNING_CACHE_REGISTER_TUING_CACHE_MODULE_RULE_DEPENDENCY(
        kTuningCache_Module_img_msyuv_d1, kTuningCache_Module_img_snrs_d1)
    TUNING_CACHE_REGISTER_TUING_CACHE_MODULE_RULE_DEPENDENCY(
        kTuningCache_Module_img_msyuv_d1, kTuningCache_Module_img_aks_d1)
    TUNING_CACHE_REGISTER_TUING_CACHE_MODULE_RULE_DEPENDENCY(
        kTuningCache_Module_img_msyuv_d1, kTuningCache_Module_img_ee_d1)
    TUNING_CACHE_REGISTER_TUING_CACHE_MODULE_RULE_DEPENDENCY(
        kTuningCache_Module_img_msyuv_d1, kTuningCache_Module_img_cnr_d1)
  }
  test = mtk::isphal::GET_PROP("vendor.isp.cache.debug.snr",
                               1);  // 0: enable, 1: disable
  if (test) {
    TUNING_CACHE_REGISTER_TUING_CACHE_MODULE_RULE_GROUP_DEPTH(
        kTuningCache_Module_img_snr_d1, kTuningCache_Rule_ISO_2_Scale,
      m_module_depth)
  }
  test = mtk::isphal::GET_PROP("vendor.isp.cache.debug.snrs",
                               1);  // 0: enable, 1: disable
  if (test) {
    TUNING_CACHE_REGISTER_TUING_CACHE_MODULE_RULE_GROUP_DEPTH(
        kTuningCache_Module_img_snrs_d1, kTuningCache_Rule_ISO_2_Scale,
      m_module_depth)
  }

  test = mtk::isphal::GET_PROP("vendor.isp.cache.debug.tnr",
                               1);  // 0: enable, 1: disable
  if (test) {
    TUNING_CACHE_REGISTER_TUING_CACHE_MODULE_RULE_GROUP_DEPTH(
        kTuningCache_Module_tnr_smooth_result, kTuningCache_Rule_ISO_2,
      m_module_depth)
  }

  test = mtk::isphal::GET_PROP("vendor.isp.cache.debug.fwsnr",
                               0);  // 0: enable, 1: disable
  if (test) {
    TUNING_CACHE_REGISTER_TUING_CACHE_MODULE_RULE_GROUP_DEPTH(
      kTuningCache_Module_tnc_c3d, kTuningCache_Rule_FaceNR,
      m_module_depth)
  }
  test = mtk::isphal::GET_PROP("vendor.isp.cache.debug.drz",
                              0);  // 0: enable, 1: disable
  if (test) {
    TUNING_CACHE_REGISTER_TUING_CACHE_MODULE_RULE_GROUP_DEPTH(
      kTuningCache_Module_cam_drzh2n_r1, kTuningCache_Rule_ALWAYS_CACHE,
      2)
    TUNING_CACHE_REGISTER_TUING_CACHE_MODULE_RULE_GROUP_DEPTH(
      kTuningCache_Module_cam_drzh2n_r2, kTuningCache_Rule_ALWAYS_CACHE,
      2)
    TUNING_CACHE_REGISTER_TUING_CACHE_MODULE_RULE_GROUP_DEPTH(
      kTuningCache_Module_cam_drzh2n_r3, kTuningCache_Rule_ALWAYS_CACHE,
      2)
    TUNING_CACHE_REGISTER_TUING_CACHE_MODULE_RULE_GROUP_DEPTH(
      kTuningCache_Module_cam_drzh2n_r4, kTuningCache_Rule_ALWAYS_CACHE,
      2)
    TUNING_CACHE_REGISTER_TUING_CACHE_MODULE_RULE_GROUP_DEPTH(
      kTuningCache_Module_cam_drzh2n_r5, kTuningCache_Rule_ALWAYS_CACHE,
      2)
    TUNING_CACHE_REGISTER_TUING_CACHE_MODULE_RULE_GROUP_DEPTH(
      kTuningCache_Module_cam_drzh2n_r6, kTuningCache_Rule_ALWAYS_CACHE,
      2)
    TUNING_CACHE_REGISTER_TUING_CACHE_MODULE_RULE_GROUP_DEPTH(
      kTuningCache_Module_cam_drzh2n_r7, kTuningCache_Rule_ALWAYS_CACHE,
      2)
    TUNING_CACHE_REGISTER_TUING_CACHE_MODULE_RULE_GROUP_DEPTH(
      kTuningCache_Module_cam_drzh2n_r8, kTuningCache_Rule_ALWAYS_CACHE,
      2)
    TUNING_CACHE_REGISTER_TUING_CACHE_MODULE_RULE_GROUP_DEPTH(
      kTuningCache_Module_img_drzh2n_d1, kTuningCache_Rule_ALWAYS_CACHE,
      2)
    TUNING_CACHE_REGISTER_TUING_CACHE_MODULE_RULE_GROUP_DEPTH(
      kTuningCache_Module_img_drzh2n_t1, kTuningCache_Rule_ALWAYS_CACHE,
      2)
    TUNING_CACHE_REGISTER_TUING_CACHE_MODULE_RULE_GROUP_DEPTH(
      kTuningCache_Module_img_drzh2n_t2, kTuningCache_Rule_ALWAYS_CACHE,
      2)
    TUNING_CACHE_REGISTER_TUING_CACHE_MODULE_RULE_GROUP_DEPTH(
      kTuningCache_Module_img_drzh2n_t3, kTuningCache_Rule_ALWAYS_CACHE,
      2)
    TUNING_CACHE_REGISTER_TUING_CACHE_MODULE_RULE_GROUP_DEPTH(
      kTuningCache_Module_img_drzh2n_t4, kTuningCache_Rule_ALWAYS_CACHE,
      2)
    TUNING_CACHE_REGISTER_TUING_CACHE_MODULE_RULE_GROUP_DEPTH(
      kTuningCache_Module_img_drzh2n_t5, kTuningCache_Rule_ALWAYS_CACHE,
      2)
    TUNING_CACHE_REGISTER_TUING_CACHE_MODULE_RULE_GROUP_DEPTH(
      kTuningCache_Module_img_drzh2n_t6, kTuningCache_Rule_ALWAYS_CACHE,
      2)

    TUNING_CACHE_REGISTER_TUING_CACHE_MODULE_RULE_GROUP_DEPTH(
      kTuningCache_Module_cam_drzh2n_r11, kTuningCache_Rule_ALWAYS_CACHE,
      2)
    TUNING_CACHE_REGISTER_TUING_CACHE_MODULE_RULE_GROUP_DEPTH(
      kTuningCache_Module_cam_drzh2n_r12, kTuningCache_Rule_ALWAYS_CACHE,
      2)
    TUNING_CACHE_REGISTER_TUING_CACHE_MODULE_RULE_GROUP_DEPTH(
      kTuningCache_Module_img_drzh2n_d2, kTuningCache_Rule_ALWAYS_CACHE,
      2)
    TUNING_CACHE_REGISTER_TUING_CACHE_MODULE_RULE_GROUP_DEPTH(
      kTuningCache_Module_img_drzh2n_t7, kTuningCache_Rule_ALWAYS_CACHE,
      2)
    TUNING_CACHE_REGISTER_TUING_CACHE_MODULE_RULE_GROUP_DEPTH(
      kTuningCache_Module_img_drzh2n_t8, kTuningCache_Rule_ALWAYS_CACHE,
      2)
    TUNING_CACHE_REGISTER_TUING_CACHE_MODULE_RULE_GROUP_DEPTH(
      kTuningCache_Module_img_drzh2n_t9, kTuningCache_Rule_ALWAYS_CACHE,
      2)
  }

  TUNING_CACHE_REGISTER_END()

  return true;
}

bool TuningCacheMgr::checkRuleAlwaysCache(
  TUNING_CACHE_SYSTEM_INFO_T& /*sys_info_cache*/,
  TUNING_CACHE_SYSTEM_INFO_T& /*sys_info*/) {
    return true;
}

bool TuningCacheMgr::checkRuleISO(TUNING_CACHE_SYSTEM_INFO_T& sys_info_cache,
                                  TUNING_CACHE_SYSTEM_INFO_T& sys_info) {
  HAL_LLSD2_IF(m_i4Debug, "sys_info.iso(%d) sys_info_cache(%d)",
               sys_info.iso, sys_info_cache.iso);

  int diff_iso = abs(sys_info.iso - sys_info_cache.iso);

  if ((100 * diff_iso < sys_info_cache.iso) && (diff_iso < 10)) {
    return true;
  } else {
    return false;
  }
}

bool TuningCacheMgr::checkRuleISO2(TUNING_CACHE_SYSTEM_INFO_T& sys_info_cache,
                                   TUNING_CACHE_SYSTEM_INFO_T& sys_info) {
  MTKISPHAL_LOGD_IF(m_i4Debug,
    "[%s] sys_info.iso(%d) sys_info_cache(%d) m_iso_perthousand(%d), zoom(%d)",
    __FUNCTION__, sys_info.iso, sys_info_cache.iso, m_iso_perthousand,
    sys_info.zoomx100);

  if (sys_info.zoomx100 != sys_info_cache.zoomx100)
      return false;

  int diff_iso = abs(sys_info.iso - sys_info_cache.iso);

  if ((1000 * diff_iso < m_iso_perthousand * sys_info_cache.iso) &&
      (diff_iso < 40)) {
    return true;
  } else {
    return false;
  }
}

bool TuningCacheMgr::checkRuleISO2_Scale(
    TUNING_CACHE_SYSTEM_INFO_T& sys_info_cache,
    TUNING_CACHE_SYSTEM_INFO_T& sys_info) {
  MTKISPHAL_LOGD_IF(m_i4Debug,
    "[%s] iso(%d) iso_cache(%d), ds(%d), ds_cache(%d), "
    "mode(%d), mode_cache(%d), m_iso_perthousand(%d) zoom(%d)",
    __FUNCTION__, sys_info.iso, sys_info_cache.iso,
    sys_info.ds_mode, sys_info_cache.ds_mode,
    sys_info.msyuv_mode, sys_info_cache.msyuv_mode, m_iso_perthousand,
    sys_info.zoomx100);

  if ((sys_info.ds_mode != sys_info_cache.ds_mode) ||
    (sys_info.msyuv_mode != sys_info_cache.msyuv_mode) ||
    (sys_info.scaleIndex != sys_info_cache.scaleIndex) ||
    (sys_info.zoomx100 != sys_info_cache.zoomx100))
    return false;

  int diff_iso = abs(sys_info.iso - sys_info_cache.iso);

  if ((1000 * diff_iso < m_iso_perthousand * sys_info.iso) &&
      (diff_iso < 40)) {
    return true;
  } else {
    return false;
  }
}

bool TuningCacheMgr::checkRuleCTLV(TUNING_CACHE_SYSTEM_INFO_T& sys_info_cache,
                                   TUNING_CACHE_SYSTEM_INFO_T& sys_info) {
  HAL_LLSD2_IF(m_i4Debug,
               "sys.ct(%d) cache.ct(%d) sys.lv(%d) cache.lv(%d)",
               sys_info.ct, sys_info_cache.ct, sys_info.lv,
               sys_info_cache.lv);

  if ((abs(sys_info.ct - sys_info_cache.ct) > 100) ||
      (abs(sys_info.lv - sys_info_cache.lv) > 5))
    return false;
  else
    return true;
}

bool TuningCacheMgr::checkRuleFaceNR(
    TUNING_CACHE_SYSTEM_INFO_T& /* sys_info_cache */,
    TUNING_CACHE_SYSTEM_INFO_T& /* sys_info */) {
  return false;
}

