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
/* MediaTek Inc. (C) 2010. All rights reserved.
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
#define LOG_TAG "tnc_mgr"

#ifndef ENABLE_MY_LOG
#define ENABLE_MY_LOG (1)
#endif

#include <tnc_mgr/tnc_mgr.h>
#include <tnc_interpreter.h>

// utils
#include <aaa_types.h>
#include <aaahal/source/Hal3A/utils/property_utils.h>
#include <assert.h>
#include <isphalimp/utils/Log.h>         // MTKISPHAL_LOG
#include <Log_util.h>
#include <isphalimp/utils/Properties.h>  // mtk::isphal::GET_PROP
#include <isphalimp/utils/ExifSwTag.h>   // mtk::isphal::setExifSwTag
#include <algo_aosp_util.h>  // algo aosp utils

// CAT Log
#include <mtkcam-interfaces/utils/cat/CamAutoTestLogger.h>
#include <mtkcam-interfaces/isphal/IspTuningMeta.h>  // UserSettingTnc
#include <mtkcam-interfaces/def/common.h>
#include <isp_tuning/ver1/isp_tuning_custom.h>
#include <isphal/utils/InstanceTemplate.h>
#include <math.h>

// custom
#include <camera_custom_nvram.h>
#include <isp_tuning.h>
#include <isp_tuning_custom.h>
#include <camera_custom_fisheye.h>

// For systrace
#include <aaa_trace.h>
#include <mtkcam-interfaces/utils/std/Trace.h>

#include <memory>
#include <utility>
#include <unordered_map>

#include "BasicModule/db_Type.h"
#include "SQLiteModule/sqlitemod_Function.h"
#include "mtkcam-impl/utils/std/TracePlatform.h"  // CAM_TRACE_NAME

#define pack_unit(unit, item, var) { \
    unit.header = item; \
    unit.size = sizeof(var); \
    unit.ptr = &var; \
    count++; \
}

struct TNC_VLD {
  std::mutex valid_lock;
  bool algoValid;
};

#define MY_INST std::weak_ptr<TncMgr>
typedef std::pair<size_t, uint64_t> myIns;
struct my_hash {
    std::size_t operator() (const myIns &ins) const {
        return ins.first ^ ins.second;
    }
};
static std::unordered_map<myIns, MY_INST, my_hash> gMultitonTncMgr;
static std::unordered_map<myIns, TNC_VLD, my_hash> gAlgoValid;

static std::mutex g_multiton_lock;
static std::mutex g_valid_lock;

namespace NSIspTuning {

std::shared_ptr<TncMgr>
TncMgr::createInstance(
  uint32_t const sensor_idx, uint64_t const user_id,
  std::shared_ptr<NSIspTuning::IspTuningCustom> isp_tuning_custom) {
  std::lock_guard<std::mutex> lock(g_multiton_lock);

  std::shared_ptr<TncMgr> rSingleton =
    gMultitonTncMgr[std::make_pair(sensor_idx, user_id)].lock();

  if (rSingleton.get() == nullptr) {
    rSingleton = std::make_shared<TncMgr>(
      sensor_idx, user_id, isp_tuning_custom);

    gMultitonTncMgr[std::make_pair(sensor_idx, user_id)] = rSingleton;

    HAL_LLD0("allocate instance for idx %u, user id %llu, addr (%p)",
             sensor_idx, user_id, rSingleton.get());
  }

  return rSingleton;
}

std::shared_ptr<TncMgr>
TncMgr::getInstance(uint32_t const sensor_idx, uint64_t const user_id) {
  std::lock_guard<std::mutex> lock(g_multiton_lock);

  std::shared_ptr<TncMgr> rSingleton =
    gMultitonTncMgr[std::make_pair(sensor_idx, user_id)].lock();

  if (rSingleton.get() != nullptr) {
    return rSingleton;
  } else {
    HAL_LLE0("You must create instance before get !!! (%u, %llu)",
             sensor_idx, user_id);

    return nullptr;
  }
}

TncMgr::TncMgr(uint32_t const sensor_idx,
               uint64_t const user_id,
               std::shared_ptr<NSIspTuning::IspTuningCustom> isp_tuning_custom)
    : m_sensor_index(sensor_idx),
      m_user_id(user_id),
      m_log_en(0),
      // tone
      m_tnc_out{0},
      m_tnc_cust_gain{0},
      // tone gain
      m_tnc_out_gain{0},
      m_tone_gain{0},
      // customize
      m_fisheye_support(false),
      m_debugfish_en(false),
      m_ispTuningCustom(isp_tuning_custom),
      // color
      mColorVer(0),
      m_bSmoothColor_FirstTimeBoot(true),
      m_Color_Prv_Swreg{} {
  CAM_TRACE_NAME("TncMgr_Constructor");
  m_log_en = mtk::isphal::GET_PROP("vendor.debug.dynamic_tnc.log", 0);

  static_assert(sizeof(tnc2_ctrl_out_gain::gtm_curve_y) ==
    sizeof(mtk::isphal::v1_0::IspPerframeControl::_tnc_info::gtm_curve),
    "struct not sync: gtm_curve_y(Algo) v.s. gtm_curve(Ctrl)");

  static_assert(sizeof(tnc2_main_out_cust_gain) ==
    sizeof(mtk::isphal::v1_0::custom_tnc_gain),
    "struct not sync: cust_gain(Algo) v.s. custom_tnc_gain(Ctrl)");

  static_assert(sizeof(mtk_img_uapi_regmap_raw_tnc) ==
                sizeof(TNC_HISTORY_T::hw_reg),
                "struct not sync: mtk_img_uapi_regmap_raw_tnc"
                " v.s. TNC_HISTORY_T::hw_reg");

  static_assert(sizeof(mtk_img_uapi_tnc_param_prot) ==
                sizeof(TNC_HISTORY_T::sw_param),
                "struct not sync: mtk_img_uapi_tnc_param_prot"
                " v.s. TNC_HISTORY_T::sw_param");

#ifdef FISHEYE_SUPPORT
  m_fisheye_support = MTRUE;
#endif
  m_debugfish_en = get_fisheye_enable();

  // tnc init
  struct tnc2_init_in_common tnc_init_common = {0};
  struct tnc2_init_in_db tnc_init_db = {0};
  struct tnc2_init_in_fp tnc_init_fp = {0};
  tnc_init_common.platform = "v3";
  tnc_init_common.chip_id = PLATFORM_NUM;
  const char *db_path = IspTuningCustom::GET_CAMERA_DB_PATH();
  tnc_init_db.map_path = sqlitemod::getDBPathFromInstall(db_path);
  tnc_init_db.param_path =
    sqlitemod::getDBPathFromInstall<db_kIdx_tone>(db_path);
  tnc_init_fp.print = &algo_log_print;
  tnc_init_fp.print_logi = &algo_logi_print;
  tnc_init_fp.get_prop = &GET_PROP_AOSP;
  tnc_init_fp.set_prop = &SET_PROP_AOSP;

  uint32_t count = 0;
  struct tnc2_para_group group_in = {0};
  struct tnc2_para_unit unit_in[3] = {0};
  pack_unit(unit_in[count], TNC2_INIT_IN_COMMON, tnc_init_common);
  pack_unit(unit_in[count], TNC2_INIT_IN_DB, tnc_init_db);
  pack_unit(unit_in[count], TNC2_INIT_IN_FP, tnc_init_fp);
  group_in.count = count;
  group_in.group = unit_in;

  HAL_LLSUD0("tnc ctor: isp_ver(%s) chip(%d) db_path(%s, %s)",
             tnc_init_common.platform, tnc_init_common.chip_id,
             tnc_init_db.map_path, tnc_init_db.param_path);
  {
    CAM_ULOG_TAGLIFE_CUSTGUARD(NSCam::Utils::ULog::MOD_HALISP_REQUEST,
                               "tnc2_init", 1000, 5000,
                               "HalISP_tnc2_init");
    tnc2_init(m_sensor_index, m_user_id,
              &group_in, sizeof(group_in), nullptr, 0);
  }
}

TncMgr::~TncMgr() {
  HAL_LLSUD0("tnc dtor");
  CAM_ULOG_TAGLIFE_CUSTGUARD(NSCam::Utils::ULog::MOD_HALISP_REQUEST,
                             "tnc2_delete", 1000, 5000,
                             "HalISP_tnc2_delete");
  tnc2_delete(m_sensor_index, m_user_id,
              nullptr, 0, nullptr, 0);
}


//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

void TncMgr::fwAlgoCalculate_TNCS(mtk::isphal::v1_0::IspBlockControl* pCtrl,
                                   bool bRGBbin,
                                   mtk_img_uapi_regmap_raw_tncs* pTNCS_Reg,
                                   mtk_img_uapi_tncs_param_prot* pTNCS_Param) {
  {
    struct tnc2_ctrl_in_num tnc_req_num = {0};
    tnc_req_num.mw_req_num = pCtrl->base->u8Id;
    uint32_t count = 0;
    struct tnc2_para_group group_in = {0};
    struct tnc2_para_unit unit_in[1] = {0};
    pack_unit(unit_in[count], TNC2_CTRL_IN_NUM, tnc_req_num);
    group_in.count = count;
    group_in.group = unit_in;
    {
      CAM_ULOG_TAGLIFE_CUSTGUARD(NSCam::Utils::ULog::MOD_HALISP_REQUEST,
                                 "tnc2_ctrl_SET_NUM_TNCS", 1000, 2000,
                                 "HalISP_tnc2_ctrl_SET_NUM_TNCS");
      tnc2_ctrl(TNC2_CTRL_SET_NUM_TNCS, m_sensor_index, m_user_id,
                &group_in, sizeof(group_in), nullptr, 0);
    }
  }

  check_tncs_mw_info(pCtrl);
  set_tncs_db_key(pCtrl);

  struct tnc2_tncs_main_in_common tncs_in_common = {0};
  struct tnc2_tncs_main_in_ae tncs_in_ae = {0};
  struct tnc2_tncs_main_in_fd tncs_in_fd = {0};
  struct tnc2_tncs_main_in_crop tncs_in_crop = {0};
  struct tnc2_tncs_main_out tncs_out = {0};

  tncs_in_common.mock_mode_enable = pCtrl->base_imgsys->mock_imgsys;
  tncs_in_common.tncs_rgbbin_enable = bRGBbin;
  tncs_in_ae.ae_magic_num = pCtrl->base->ae_info.isp_data.u4MagicNumber;
  tncs_in_ae.ae_request_num = pCtrl->base->ae_info.isp_data.u4RequestNum;
  tncs_in_ae.lv = pCtrl->base->ae_info.isp_data.i4RealLightValue_x10;
  tncs_in_ae.iso =
    pCtrl->base->isp_iso_info[mtk::isphal::v1_0::kAfterFUS].isp_iso_value;
  set_tncs_fd_info(tncs_in_fd, pCtrl);
  tncs_in_crop.tnc_width_f0 =
    pCtrl->base_imgsys->tnc_target_info.f0_size.width();
  tncs_in_crop.tnc_height_f0 =
    pCtrl->base_imgsys->tnc_target_info.f0_size.height();
  tncs_in_crop.tnc_width_f1 =
    (pCtrl->base_imgsys->tnc_target_info.f1_valid) ?
      pCtrl->base_imgsys->tnc_target_info.f1_size.width() :
        pCtrl->base_imgsys->tnc_target_info.f0_size.width();
  tncs_in_crop.tnc_height_f1 =
    (pCtrl->base_imgsys->tnc_target_info.f1_valid) ?
      pCtrl->base_imgsys->tnc_target_info.f1_size.height() :
        pCtrl->base_imgsys->tnc_target_info.f0_size.height();
  tncs_in_crop.tncs_width =
    pCtrl->base_imgsys->rCropRzInfo.imgsys_in_size.width();
  tncs_in_crop.tncs_height =
    pCtrl->base_imgsys->rCropRzInfo.imgsys_in_size.height();
  tncs_in_crop.tg_width = pCtrl->base->rCropRzInfo.sTGout.width();
  tncs_in_crop.tg_height = pCtrl->base->rCropRzInfo.sTGout.height();

  // MTK_ISP_P2_TNCS_CROP_INFO
  if (pCtrl->base_imgsys->tncs_roi.valid) {
    tncs_in_crop.crop_window_x_width =
      (pCtrl->base_imgsys->tncs_roi.tncs_in_cropinfo.size()).width();
    tncs_in_crop.crop_window_y_height =
      (pCtrl->base_imgsys->tncs_roi.tncs_in_cropinfo.size()).height();
    tncs_in_crop.crop_window_x_start =
      (pCtrl->base_imgsys->tncs_roi.tncs_in_cropinfo.pos()).x();
    tncs_in_crop.crop_window_y_start =
      (pCtrl->base_imgsys->tncs_roi.tncs_in_cropinfo.pos()).y();
  }

  if (m_fisheye_support || m_debugfish_en) {
    m_ispTuningCustom->getFisheyeROI(
                          tncs_in_crop.custom_window_x_width,
                          tncs_in_crop.custom_window_y_height,
                          tncs_in_crop.custom_window_x_start,
                          tncs_in_crop.custom_window_y_start,
                          eFisheye_ROI_for_TR_TNCS);
    HAL_LLSUD2_IF(m_log_en, "TNCS Custom ROI (for fisheye): "
                  "OFST(%d, %d), Size(%d, %d)",
                  tncs_in_crop.custom_window_x_start,
                  tncs_in_crop.custom_window_y_start,
                  tncs_in_crop.custom_window_x_width,
                  tncs_in_crop.custom_window_y_height);
  }

  HAL_LLSUD2_IF(m_log_en ||
    (pCtrl->base_imgsys->rMapping_Info_with_sys_info.mapping_info.eAction ==
       EAction_Capture),
    "[ALG_IN][TNCS][Frame:%lu] ae_req(%d) ae_magic(%d)"
    " lv(%d) iso(%d) tnc_f0(%d, %d) tnc_f1(%d, %d)"
    " tncs(%d, %d) tg(%d, %d) tncs_crop(%d, %d, %d, %d)"
    " rgbbin(%d) platform(%s)",
    pCtrl->base->u8Id,
    tncs_in_ae.ae_request_num, tncs_in_ae.ae_magic_num,
    tncs_in_ae.lv, tncs_in_ae.iso,
    tncs_in_crop.tnc_width_f0, tncs_in_crop.tnc_height_f0,
    tncs_in_crop.tnc_width_f1, tncs_in_crop.tnc_height_f1,
    tncs_in_crop.tncs_width, tncs_in_crop.tncs_height,
    tncs_in_crop.tg_width, tncs_in_crop.tg_height,
    tncs_in_crop.crop_window_x_start, tncs_in_crop.crop_window_y_start,
    tncs_in_crop.crop_window_x_width, tncs_in_crop.crop_window_y_height,
    tncs_in_common.tncs_rgbbin_enable, "v3");

  uint32_t count = 0;
  struct tnc2_para_group group_in = {0};
  struct tnc2_para_unit unit_in[4] = {0};
  pack_unit(unit_in[count], TNC2_TNCS_MAIN_IN_COMMON, tncs_in_common);
  pack_unit(unit_in[count], TNC2_TNCS_MAIN_IN_AE, tncs_in_ae);
  pack_unit(unit_in[count], TNC2_TNCS_MAIN_IN_FD, tncs_in_fd);
  pack_unit(unit_in[count], TNC2_TNCS_MAIN_IN_CROP, tncs_in_crop);
  group_in.count = count;
  group_in.group = unit_in;

  count = 0;
  struct tnc2_para_group group_out = {0};
  struct tnc2_para_unit unit_out[1] = {0};
  pack_unit(unit_out[count], TNC2_TNCS_MAIN_OUT_REG, tncs_out);
  group_out.count = count;
  group_out.group = unit_out;

  {
    CAM_ULOG_TAGLIFE_CUSTGUARD(NSCam::Utils::ULog::MOD_HALISP_REQUEST,
                               "tnc2_tncs_main", 1000, 2000,
                               "HalISP_tnc2_tncs_main");
    tnc2_tncs_main(m_sensor_index, m_user_id,
                   &group_in, sizeof(group_in),
                   &group_out, sizeof(group_out));
  }

  // translate algo output to HW register
  {
    CAM_ULOG_TAGLIFE_CUSTGUARD(NSCam::Utils::ULog::MOD_HALISP_REQUEST,
                               "pack_tncs2reg", 1000, 2000,
                               "HalISP_pack_tncs2reg");
    mtk::isphal::v1_0::pack_tncs2reg(&tncs_out, pTNCS_Reg, pTNCS_Param);
  }
}


void TncMgr::fwAlgoCalculate_TNC(mtk::isphal::v1_0::IspBlockControl* pCtrl,
                                 mtk_img_uapi_regmap_raw_tnc* pTNC_Reg) {
  {
    struct tnc2_ctrl_in_num tnc_req_num = {0};
    tnc_req_num.mw_req_num = pCtrl->base->u8Id;
    uint32_t count = 0;
    struct tnc2_para_group group_in = {0};
    struct tnc2_para_unit unit_in[1] = {0};
    pack_unit(unit_in[count], TNC2_CTRL_IN_NUM, tnc_req_num);
    group_in.count = count;
    group_in.group = unit_in;
    {
      CAM_ULOG_TAGLIFE_CUSTGUARD(NSCam::Utils::ULog::MOD_HALISP_REQUEST,
                                 "tnc2_ctrl_SET_NUM", 1000, 2000,
                                 "HalISP_tnc2_ctrl_SET_NUM");
      tnc2_ctrl(TNC2_CTRL_SET_NUM, m_sensor_index, m_user_id,
                &group_in, sizeof(group_in), nullptr, 0);
    }
  }

  check_tnc_mw_info(pCtrl);
  set_tnc_db_key(pCtrl);

  struct tnc2_main_in_common tnc_in_common = {0};
  struct tnc2_main_in_ae tnc_in_ae = {0};
  struct tnc2_main_in_fd tnc_in_fd = {0};
  struct tnc2_main_in_crop tnc_in_crop = {0};
  struct tnc2_main_in_stat tnc_in_stat = {0};
  struct tnc2_main_in_pipe tnc_in_pipe = {0};
  struct tnc2_main_in_lut tnc_in_lut = {0};
  tnc_in_common.mock_mode_enable = pCtrl->base_imgsys->mock_imgsys;
  tnc_in_common.gma_type = pCtrl->base->ggm_info.gma_type;
  tnc_in_common.tnc_frame_no = !pCtrl->base_imgsys->tnc_one_shot;
  tnc_in_common.mw_req_num = pCtrl->base->u8Id;
  tnc_in_common.is_capture =
    (pCtrl->base_imgsys->rMapping_Info.eAction == EAction_Capture);
  tnc_in_common.is_one_shot = pCtrl->base->is_APP_manual;

  set_tnc_ae_info(tnc_in_ae, pCtrl);
  set_tnc_fd_info(tnc_in_fd, pCtrl);
  // P2_In = Warpping_Out @ F0 Stage
  int* warpX = reinterpret_cast<int*>(pCtrl->warp_map_x.getVa());
  int* warpY = reinterpret_cast<int*>(pCtrl->warp_map_y.getVa());
  bool flagwarp = (warpX && warpY)  ? true: false;
  tnc_in_crop.tnc_width =
        (pCtrl->base_imgsys->rMapping_Info.eAction == EAction_Capture) ?
        // Capture Case.
        pCtrl->base_imgsys->rCropRzInfo.imgsys_in_size.width():
        // Other Case. Use F0 Size in IDI Stage
        ((flagwarp == true) ?
          // inline warping
          pCtrl->base_imgsys->rWarpingInfo.CRT_CROP_WD:
          // non in line, Before warping Size = F0 P2 in Size
          pCtrl->base_imgsys->rCropRzInfo.rP1_OutSize.width());
  tnc_in_crop.tnc_height =
        (pCtrl->base_imgsys->rMapping_Info.eAction == EAction_Capture) ?
        // Capture Case.
        pCtrl->base_imgsys->rCropRzInfo.imgsys_in_size.height():
        // Other Case. Use F0 Size in IDI Stage
        ((flagwarp == true) ?
          // inline warping
          pCtrl->base_imgsys->rWarpingInfo.CRT_CROP_HT:
          // non in line, Before warping Size = F0 P2 in Size
          pCtrl->base_imgsys->rCropRzInfo.rP1_OutSize.height());

  // hack tnc_width & tnc_height if AI-COLOR is on
  if (pCtrl->base_imgsys->tnc_target_info.f0_valid) {
    tnc_in_crop.tnc_width =
      pCtrl->base_imgsys->tnc_target_info.f0_size.width();
    tnc_in_crop.tnc_height =
      pCtrl->base_imgsys->tnc_target_info.f0_size.height();
  }

  // MTK_ISP_P2_TNC_CROP_INFO
  if (pCtrl->base_imgsys->tnc_roi.valid) {
    tnc_in_crop.crop_window_x_width =
      (pCtrl->base_imgsys->tnc_roi.tnc_in_cropinfo.size()).width();
    tnc_in_crop.crop_window_y_height =
      (pCtrl->base_imgsys->tnc_roi.tnc_in_cropinfo.size()).height();
    tnc_in_crop.crop_window_x_start =
      (pCtrl->base_imgsys->tnc_roi.tnc_in_cropinfo.pos()).x();
    tnc_in_crop.crop_window_y_start =
      (pCtrl->base_imgsys->tnc_roi.tnc_in_cropinfo.pos()).y();
  }

  if (m_fisheye_support || m_debugfish_en) {
    m_ispTuningCustom->getFisheyeROI(
                          tnc_in_crop.custom_window_x_width,
                          tnc_in_crop.custom_window_y_height,
                          tnc_in_crop.custom_window_x_start,
                          tnc_in_crop.custom_window_y_start,
                          eFisheye_ROI_for_P2_TNC);
    HAL_LLSUD2_IF(m_log_en, "TNC Custom ROI (for fisheye): "
                  "OFST(%d, %d), Size(%d, %d)",
                  tnc_in_crop.custom_window_x_start,
                  tnc_in_crop.custom_window_y_start,
                  tnc_in_crop.custom_window_x_width,
                  tnc_in_crop.custom_window_y_height);
  }

  tnc_in_stat.tncsho =
    reinterpret_cast<uint8_t*>(pCtrl->tnc_static_info.buf_tncsho.getVa());
  tnc_in_stat.tncso =
    reinterpret_cast<uint16_t*>(pCtrl->tnc_static_info.buf_tncso.getVa());
  tnc_in_stat.tncsbo =
    reinterpret_cast<int32_t*>(pCtrl->tnc_static_info.buf_tncsbo.getVa());
  tnc_in_stat.tncsyo =
    reinterpret_cast<uint8_t*>(pCtrl->tnc_static_info.buf_tncsyo.getVa());
  tnc_in_stat.slm_wd = pCtrl->tnc_static_info.tncso_size.width();
  tnc_in_stat.slm_ht = pCtrl->tnc_static_info.tncso_size.height();
  tnc_in_stat.bce_x_blk_num = pCtrl->tnc_static_info.bces_block_num.width();
  tnc_in_stat.bce_y_blk_num = pCtrl->tnc_static_info.bces_block_num.height();
  tnc_in_pipe.pipe = pCtrl->base->ae_info.pipe_info.data();
  tnc_in_pipe.pipe_size = sizeof(pCtrl->base->ae_info.pipe_info);
  memcpy(tnc_in_lut.TGGM_LUT, pTNC_Reg->TNC_TGGM_LUT,
         sizeof(tnc_in_lut.TGGM_LUT));
  tnc_in_lut.CCM_LUT[0][0] = pCtrl->base->ccm_info.matrix.element[0];
  tnc_in_lut.CCM_LUT[0][1] = pCtrl->base->ccm_info.matrix.element[1];
  tnc_in_lut.CCM_LUT[0][2] = pCtrl->base->ccm_info.matrix.element[2];
  tnc_in_lut.CCM_LUT[1][0] = pCtrl->base->ccm_info.matrix.element[3];
  tnc_in_lut.CCM_LUT[1][1] = pCtrl->base->ccm_info.matrix.element[4];
  tnc_in_lut.CCM_LUT[1][2] = pCtrl->base->ccm_info.matrix.element[5];
  tnc_in_lut.CCM_LUT[2][0] = pCtrl->base->ccm_info.matrix.element[6];
  tnc_in_lut.CCM_LUT[2][1] = pCtrl->base->ccm_info.matrix.element[7];
  tnc_in_lut.CCM_LUT[2][2] = pCtrl->base->ccm_info.matrix.element[8];

  HAL_LLSUD2_IF(m_log_en,
    "[ALG_IN][TNC][Frame:%lu] stage(%d/%s) action(%d) warp(%d) mock_mode(%d)"
    " gma_type(%d) tnc_frame_no(%d) mw_req_num(%lu) is_cap(%d)"
    " is_oneshot(%d) tnc_in(%d, %d)"
    " tnc_roi(%d, %d, %d, %d) tncso(%p) tncsbo(%p) tncsho(%p) tncsyo(%p)"
    " slm(%d, %d) blk_num(%d, %d) pipe(%p, %d)"
    " CCM(%d/%d/%d %d/%d/%d %d/%d/%d)",
    pCtrl->base->u8Id, pCtrl->base_imgsys->rMapping_Info.eStage,
    Stage_str[pCtrl->base_imgsys->rMapping_Info.eStage].c_str(),
    pCtrl->base_imgsys->rMapping_Info.eAction, flagwarp,
    tnc_in_common.mock_mode_enable, tnc_in_common.gma_type,
    tnc_in_common.tnc_frame_no, tnc_in_common.mw_req_num,
    tnc_in_common.is_capture, tnc_in_common.is_one_shot,
    tnc_in_crop.tnc_width, tnc_in_crop.tnc_height,
    tnc_in_crop.crop_window_x_start, tnc_in_crop.crop_window_y_start,
    tnc_in_crop.crop_window_x_width, tnc_in_crop.crop_window_y_height,
    tnc_in_stat.tncso, tnc_in_stat.tncsbo, tnc_in_stat.tncsho,
    tnc_in_stat.tncsyo, tnc_in_stat.slm_wd, tnc_in_stat.slm_ht,
    tnc_in_stat.bce_x_blk_num, tnc_in_stat.bce_y_blk_num,
    tnc_in_pipe.pipe, tnc_in_pipe.pipe_size, tnc_in_lut.CCM_LUT[0][0],
    tnc_in_lut.CCM_LUT[0][1], tnc_in_lut.CCM_LUT[0][2],
    tnc_in_lut.CCM_LUT[1][0], tnc_in_lut.CCM_LUT[1][1],
    tnc_in_lut.CCM_LUT[1][2], tnc_in_lut.CCM_LUT[2][0],
    tnc_in_lut.CCM_LUT[2][1], tnc_in_lut.CCM_LUT[2][2]);

  // VSDOF sync info
  if (pCtrl->base->vsdof_enable) {
    struct tnc2_ctrl_in_sync tnc_sync = {0};
    tnc_sync.is_slave = pCtrl->base->rP1SyncInfo.slave_p1;
    tnc_sync.master_cam_id = pCtrl->base->rP1SyncInfo.master_sensor_idx;
    tnc_sync.master_user_id = m_user_id;

    uint32_t count = 0;
    struct tnc2_para_group group_in = {0};
    struct tnc2_para_unit unit_in[1] = {0};
    pack_unit(unit_in[count], TNC2_CTRL_IN_SYNC, tnc_sync);
    group_in.count = count;
    group_in.group = unit_in;

    {
      CAM_ULOG_TAGLIFE_CUSTGUARD(NSCam::Utils::ULog::MOD_HALISP_REQUEST,
                                 "tnc2_ctrl_SET_SYNC", 1000, 2000,
                                 "HalISP_tnc2_ctrl_SET_SYNC");
      tnc2_ctrl(TNC2_CTRL_SET_SYNC, m_sensor_index, m_user_id,
                &group_in, sizeof(group_in), nullptr, 0);
    }

    HAL_LLSUD2_IF(m_log_en,
      "[ALG_IN][TNC][Frame:%lu][VSDOF] vsdof(%d) slave(%d) master(%d)",
      pCtrl->base->u8Id, pCtrl->base->vsdof_enable,
      pCtrl->base->rP1SyncInfo.slave_p1,
      pCtrl->base->rP1SyncInfo.master_sensor_idx);
  }

  // MSTM (AI-Shutter 2.0) info
  if (pCtrl->userSettingTnc) {
    mtk::isphal::UserSettingTnc* pUserTnc =
      reinterpret_cast<mtk::isphal::UserSettingTnc*>(
      pCtrl->userSettingTnc);

    uint32_t count = 0;
    struct tnc2_para_group group_in = {0};
    struct tnc2_para_unit unit_in[1] = {0};
    {
      unit_in[count].header = TNC2_CTRL_OUT_MSTM;
      unit_in[count].size = pUserTnc->aishutter2_info_size;
      unit_in[count].ptr = pUserTnc->aishutter2_info;
      count++;
    }
    group_in.count = count;
    group_in.group = unit_in;

    {
      CAM_ULOG_TAGLIFE_CUSTGUARD(NSCam::Utils::ULog::MOD_HALISP_REQUEST,
                                 "tnc2_ctrl_GET_MSTM", 1000, 2000,
                                 "HalISP_tnc2_ctrl_GET_MSTM");
      tnc2_ctrl(TNC2_CTRL_GET_MSTM, m_sensor_index, m_user_id,
                nullptr, 0, &group_in, sizeof(group_in));
    }

    HAL_LLSUD2_IF(m_log_en,
      "[ALG_IN][TNC][Frame:%lu][MSTM] userSettingTnc(%p, %d)",
      pCtrl->base->u8Id, pUserTnc->aishutter2_info,
      pUserTnc->aishutter2_info_size);
  }

  {
    uint32_t count = 0;
    struct tnc2_para_group group_in = {0};
    struct tnc2_para_unit unit_in[7] = {0};
    pack_unit(unit_in[count], TNC2_MAIN_IN_COMMON, tnc_in_common);
    pack_unit(unit_in[count], TNC2_MAIN_IN_AE, tnc_in_ae);
    pack_unit(unit_in[count], TNC2_MAIN_IN_FD, tnc_in_fd);
    pack_unit(unit_in[count], TNC2_MAIN_IN_CROP, tnc_in_crop);
    pack_unit(unit_in[count], TNC2_MAIN_IN_STAT, tnc_in_stat);
    pack_unit(unit_in[count], TNC2_MAIN_IN_PIPE, tnc_in_pipe);
    pack_unit(unit_in[count], TNC2_MAIN_IN_LUT, tnc_in_lut);
    group_in.count = count;
    group_in.group = unit_in;

    count = 0;
    struct tnc2_para_group group_out = {0};
    struct tnc2_para_unit unit_out[2] = {0};
    pack_unit(unit_out[count], TNC2_MAIN_OUT_REG, m_tnc_out);
    pack_unit(unit_out[count], TNC2_MAIN_OUT_CUST_GAIN, m_tnc_cust_gain);
    group_out.count = count;
    group_out.group = unit_out;

    {
      CAM_ULOG_TAGLIFE_CUSTGUARD(NSCam::Utils::ULog::MOD_HALISP_REQUEST,
                                 "tnc2_main", 1000, 2000,
                                 "HalISP_tnc2_main");
      tnc2_main(m_sensor_index, m_user_id,
                &group_in, sizeof(group_in),
                &group_out, sizeof(group_out));
    }
    {
      CAM_ULOG_TAGLIFE_CUSTGUARD(NSCam::Utils::ULog::MOD_HALISP_REQUEST,
                                "pack_tnc2reg", 1000, 2000,
                                "HalISP_pack_tnc2reg");
      mtk::isphal::v1_0::pack_tnc2reg(&m_tnc_out, pTNC_Reg);
    }

    HAL_LLSUD2_IF(m_log_en,
      "[ALG_OUT][TNC][Frame:%lu][MAIN] cust_gain(mid:%d, dark:%d)",
      pCtrl->base->u8Id, m_tnc_cust_gain.mid_gain_lnr,
      m_tnc_cust_gain.dark_gain_lnr);
  }

  // tonegain
  {
    m_tnc_out_gain = {0};
    uint32_t count = 0;
    struct tnc2_para_group group_out = {0};
    struct tnc2_para_unit unit_out[1] = {0};
    pack_unit(unit_out[count], TNC2_CTRL_OUT_GAIN, m_tnc_out_gain);
    group_out.count = count;
    group_out.group = unit_out;

    {
      CAM_ULOG_TAGLIFE_CUSTGUARD(NSCam::Utils::ULog::MOD_HALISP_REQUEST,
                                 "tnc2_ctrl_GET_GAIN", 1000, 2000,
                                 "HalISP_tnc2_ctrl_GET_GAIN");
      tnc2_ctrl(TNC2_CTRL_GET_GAIN, m_sensor_index, m_user_id,
                nullptr, 0, &group_out, sizeof(group_out));
    }

    HAL_LLSUD2_IF(m_log_en,
      "[ALG_IN][TONEGAIN][Frame:%lu] hist_size(%d) gma_size(%d) curve_size(%d)",
      pCtrl->base->u8Id, m_tnc_out_gain.hist_size,
      m_tnc_out_gain.gma_size, m_tnc_out_gain.curve_size);

    {
      CAM_ULOG_TAGLIFE_CUSTGUARD(NSCam::Utils::ULog::MOD_HALISP_REQUEST,
                                 "Smooth_TONEGAIN", 1000, 2000,
                                 "HalISP_Smooth_TONEGAIN");
      Smooth_TONEGAIN(reinterpret_cast<void*>(&m_tnc_out_gain), m_tone_gain);
    }
  }

  // exif
  void* p_exif =
    GET_SW_TAG_POINTER(TNC, sizeof(tnc2_ctrl_out_exif), pCtrl->pIspSwTags);
  if (p_exif) {
    auto pAlgoExif = reinterpret_cast<tnc2_ctrl_out_exif*>(p_exif);
    uint32_t count = 0;
    struct tnc2_para_group group_out = {0};
    struct tnc2_para_unit unit_out[1] = {0};
    {
      unit_out[count].header = TNC2_CTRL_OUT_EXIF;
      unit_out[count].size = sizeof(tnc2_ctrl_out_exif);
      unit_out[count].ptr = pAlgoExif;
      count++;
    }
    group_out.count = count;
    group_out.group = unit_out;

    {
      CAM_ULOG_TAGLIFE_CUSTGUARD(NSCam::Utils::ULog::MOD_HALISP_REQUEST,
                                 "tnc2_ctrl_GET_EXIF", 1000, 2000,
                                 "HalISP_tnc2_ctrl_GET_EXIF");
      tnc2_ctrl(TNC2_CTRL_GET_EXIF, m_sensor_index, m_user_id,
                nullptr, 0, &group_out, sizeof(group_out));
    }
  }

  // NDD dump
  // dump tncs
  dumpTNC_Statistic((uint32_t)eModule::kTNCSO_T1, pCtrl);
  dumpTNC_Statistic((uint32_t)eModule::kTNCSBO_T1, pCtrl);
  dumpTNC_Statistic((uint32_t)eModule::kTNCSHO_T1, pCtrl);
  dumpTNC_Statistic((uint32_t)eModule::kTNCSYO_T1, pCtrl);
  // dump Algo Data
  dumpTNC_Statistic((uint32_t)eModule::kTNC_OUT, pCtrl);
}

void TncMgr::getGTM_Curve(int32_t* pGTM_Curve) {
    memcpy(pGTM_Curve, m_tnc_out_gain.gtm_curve_y,
           sizeof(tnc2_ctrl_out_gain::gtm_curve_y));
}

void TncMgr::fwAlgoCalculateCOLOR(
    mtk::isphal::v1_0::IspBlockControl* pCtrl,
    uint32_t u4TNC_C3D_EN,    // C3D enable
    ISP_COLOW_FW_FUNCTION_DB_PARAM_T& color_hw_param,
    mtk_img_uapi_regmap_raw_tnc* p_reg) {
    // SmoothCOLOR output: write to TNC HW
  Color_Info ColorInfo = {};
  mtk::isphal::CAMERA_TUNING_FD_INFO_T _fd_info = {};
  memcpy(static_cast<void*>(&_fd_info), &pCtrl->base_imgsys->rFdInfo_p2Domain,
         sizeof(mtk::isphal::CAMERA_TUNING_FD_INFO_T));

  ColorInfo.RealLV = pCtrl->base->ae_info.isp_data.i4RealLightValue_x10;
  ColorInfo.AWB_NoPrefGain[0] = pCtrl->base->awb_info.awbgain_nopref.i4R;
  ColorInfo.AWB_NoPrefGain[1] = pCtrl->base->awb_info.awbgain_nopref.i4G;
  ColorInfo.AWB_NoPrefGain[2] = pCtrl->base->awb_info.awbgain_nopref.i4B;
  ColorInfo.NoPrefCCT = pCtrl->base->awb_info.cct;
  ColorInfo.stat_ratio = pCtrl->base->awb_info.sat_ratio;
  ColorInfo.u4TNC_C3D_EN = u4TNC_C3D_EN;
  ColorInfo.u4frameid = static_cast<uint32_t>(pCtrl->base->u8Id);

  void* p_exif =
      GET_SW_TAG_POINTER(COLOR, sizeof(COLOR_EXIF_INFO), pCtrl->pIspSwTags);

  COLOR_EXIF_INFO* pAlgoExif = reinterpret_cast<COLOR_EXIF_INFO*>(p_exif);

  CAT_LOGD("[CAT][ISP] Color_ReqID:%lu NEED_EXIF:%d",
           pCtrl->base->u8Id,
           pAlgoExif ? 1 : 0);

  uint32_t colorUUIdx = pCtrl->all_result[IDXCACHE_VALTYPE_UPPERLV_UPPERCT]->
                               idxBase[EModuleDB_COLOR];
  uint32_t colorLUIdx = pCtrl->all_result[IDXCACHE_VALTYPE_LOWERLV_UPPERCT]->
                               idxBase[EModuleDB_COLOR];
  uint32_t colorULIdx = pCtrl->all_result[IDXCACHE_VALTYPE_UPPERLV_LOWERCT]->
                               idxBase[EModuleDB_COLOR];
  uint32_t colorLLIdx = pCtrl->all_result[IDXCACHE_VALTYPE_LOWERLV_LOWERCT]->
                               idxBase[EModuleDB_COLOR];
  uint32_t colorParamIdx = pCtrl->all_result[IDXCACHE_VALTYPE_CURRENT]->
                                  idxBase[EModuleDB_COLOR_PARAM];
  HAL_LLSUD2_IF(m_log_en,
             "colorUUIdx(%d), colorLUIdx(%d), colorULIdx(%d), colorLLIdx(%d), "
             "colorParamIdx(%d)",
             colorUUIdx, colorLUIdx, colorULIdx, colorLLIdx, colorParamIdx);

  ISP_COLOW_FW_INPUT_STRUCT input = {
    .IsCapture = pCtrl->base_imgsys->is_capture,
    .u4UpperCT = color_hw_param.u4UpperCT,
    .u4LowerCT = color_hw_param.u4LowerCT,
    .i4UpperLV = color_hw_param.i4UpperLV,
    .i4LowerLV = color_hw_param.i4LowerLV,
    .IDX_COLOR_UP_LV_UP_CT_DB = colorUUIdx,
    .IDX_COLOR_LO_LV_UP_CT_DB = colorLUIdx,
    .IDX_COLOR_UP_LV_LO_CT_DB = colorULIdx,
    .IDX_COLOR_LO_LV_LO_CT_DB = colorLLIdx,
    .IDX_COLOR_PARAM_DB = colorParamIdx,
    .rColorInfo = ColorInfo,
    .rFdInfo = _fd_info,
    .rNVRAM_COLORS_LV_Lo_CT_Lo = color_hw_param.PARAM_LL,
    .rNVRAM_COLORS_LV_Lo_CT_Up = color_hw_param.PARAM_LU,
    .rNVRAM_COLORS_LV_Up_CT_Lo = color_hw_param.PARAM_UL,
    .rNVRAM_COLORS_LV_Up_CT_Up = color_hw_param.PARAM_UU,
    .Para_Color =
      reinterpret_cast<const isp_colorparam_Param*>(color_hw_param.Para_Color),
  };

  ISP_COLOW_FW_INOUT_STRUCT inout = {
    .pTNC_Prv = &m_SmoothColor_Prv_Reg,
    .pSWreg_Prv = &m_Color_Prv_Swreg,
    .rFirstTimeBoot = m_bSmoothColor_FirstTimeBoot,
  };

  ISP_COLOW_FW_OUTPUT_STRUCT output = {
    .pTNC = p_reg,
    .pExif_info = pAlgoExif,
  };

  SmoothCOLOR_DB_2MODE(input, inout, output);

  return;
}

void TncMgr::dumpTNC_Statistic(uint32_t u4dump_module,
                                mtk::isphal::v1_0::IspBlockControl* pCtrl) {
  INdd* ndd = INdd::getInstance();

  if (ndd && ndd->is_enable_ndd()) {
    NSCam::TuningUtils::NddData sNDD_TNC =
      pCtrl->base_imgsys->rNdd_info.ndd_data;

    // get common info
    NSCam::TuningUtils::eModule e_dump_module =
        (NSCam::TuningUtils::eModule)u4dump_module;

    size_t size = 0;
    void* pstart  = nullptr;

    switch (e_dump_module) {
      case eModule::kTNCSO_T1:
        size = pCtrl->tnc_static_info.buf_tncso.getBufferSize();
        pstart =
            reinterpret_cast<void*>(pCtrl->tnc_static_info.buf_tncso.getVa());
        sNDD_TNC.width = pCtrl->tnc_static_info.tncso_size.width();
        sNDD_TNC.height = pCtrl->tnc_static_info.tncso_size.height();
        sNDD_TNC.signedness = 0;
        sNDD_TNC.bitResultion = 12;
        break;
      case eModule::kTNCSBO_T1:
        size = pCtrl->tnc_static_info.buf_tncsbo.getBufferSize();
        pstart =
            reinterpret_cast<void*>(pCtrl->tnc_static_info.buf_tncsbo.getVa());
        sNDD_TNC.width = pCtrl->tnc_static_info.bces_block_num.width();
        sNDD_TNC.height = pCtrl->tnc_static_info.bces_block_num.height();
        break;
      case eModule::kTNCSHO_T1:
        size = pCtrl->tnc_static_info.buf_tncsho.getBufferSize();
        pstart =
            reinterpret_cast<void*>(pCtrl->tnc_static_info.buf_tncsho.getVa());
        sNDD_TNC.width = size/4;
        sNDD_TNC.height = 1;
        break;
      case eModule::kTNCSYO_T1:
        size = pCtrl->tnc_static_info.buf_tncsyo.getBufferSize();
        pstart =
            reinterpret_cast<void*>(pCtrl->tnc_static_info.buf_tncsyo.getVa());
        sNDD_TNC.width = size/4;
        sNDD_TNC.height = 1;
        break;
      case eModule::kTNC_OUT: {
        uint32_t count = 0;
        struct tnc2_ctrl_out_dump tnc_dump = {0};
        struct tnc2_para_group group_out = {0};
        struct tnc2_para_unit unit_out[1] = {0};
        pack_unit(unit_out[count], TNC2_CTRL_OUT_DUMP, tnc_dump);
        group_out.count = count;
        group_out.group = unit_out;
        {
          CAM_ULOG_TAGLIFE_CUSTGUARD(NSCam::Utils::ULog::MOD_HALISP_REQUEST,
                                     "tnc2_ctrl_GET_DUMP", 1000, 2000,
                                     "HalISP_tnc2_ctrl_GET_DUMP");
          tnc2_ctrl(TNC2_CTRL_GET_DUMP, m_sensor_index, m_user_id,
                    nullptr, 0, &group_out, sizeof(group_out));
          HAL_LLSUD2_IF(m_log_en,
            "[ALG_OUT][TNC_DUMP][Frame:%lu] size(%d) buf_ptr(%p)",
            pCtrl->base->u8Id,
            tnc_dump.size, tnc_dump.buf_ptr);
        }
        size = tnc_dump.size;
        pstart = tnc_dump.buf_ptr;
        sNDD_TNC.width = tnc_dump.size;
        sNDD_TNC.height = 1;
      }
      default:
        break;
    }

    if (pstart) {
      ndd->submit_request(pCtrl->base_imgsys->rNdd_info.ndd_category,
                          e_dump_module, sNDD_TNC, pstart, size);
    }
  }
}

void TncMgr::set_tncs_db_key(mtk::isphal::v1_0::IspBlockControl* pCtrl) {
  struct tnc2_ctrl_in_db_key tnc_db_key = {0};
  CAM_IDX_QRY_COMB_ISP7& db_key = pCtrl->base_imgsys->rMapping_Info;
  tnc_db_key.db_action = db_key.eAction;
  tnc_db_key.db_app = db_key.eApp;
  tnc_db_key.db_custom = db_key.eCustom;
  tnc_db_key.db_customFeature = db_key.eCustomFeature;
  tnc_db_key.db_customFeature2 = db_key.eCustomFeature2;
  tnc_db_key.db_feature = db_key.eFeature;
  tnc_db_key.db_flash = db_key.eFlash;
  tnc_db_key.db_flashDevice = 0;
  tnc_db_key.db_project = db_key.eProject;
  tnc_db_key.db_sensor = pCtrl->base->i4_sensor_id;
  tnc_db_key.db_sensorFeature = db_key.eSensorFeature;
  tnc_db_key.db_sensorMode = db_key.eSensorMode;
  tnc_db_key.db_YUVSize = db_key.eYUVSize;
  tnc_db_key.db_zoom = db_key.eZoom[0];
  tnc_db_key.db_standard = db_key.eStandard;
  tnc_db_key.db_stage = db_key.eStage;
  tnc_db_key.db_cameraModule = db_key.eCameraModule;
  tnc_db_key.db_fps = pCtrl->base->frame_rate;

  HAL_LLSUD2_IF(m_log_en,
    "[ALG_IN][TNCS_DB_KEY][Frame:%lu] action(%d) app(%d) custom(%d)"
    " customFeature(%d) customFeature2(%d) feature(%d) flash(%d)"
    " flashDevice(%d) project(%d) sensor(%d) sensorFeature(%d)"
    " sensorMode(%d) YUVSize(%d) zoom(%d) standard(%d) stage(%d)"
    " cameraModule(%d) fps(%d)", pCtrl->base->u8Id,
    tnc_db_key.db_action, tnc_db_key.db_app, tnc_db_key.db_custom,
    tnc_db_key.db_customFeature, tnc_db_key.db_customFeature2,
    tnc_db_key.db_feature, tnc_db_key.db_flash, tnc_db_key.db_flashDevice,
    tnc_db_key.db_project, tnc_db_key.db_sensor, tnc_db_key.db_sensorFeature,
    tnc_db_key.db_sensorMode, tnc_db_key.db_YUVSize, tnc_db_key.db_zoom,
    tnc_db_key.db_standard, tnc_db_key.db_stage, tnc_db_key.db_cameraModule,
    tnc_db_key.db_fps);

  uint32_t count = 0;
  struct tnc2_para_group group_in = {0};
  struct tnc2_para_unit unit_in[1] = {0};
  pack_unit(unit_in[count], TNC2_CTRL_IN_DB, tnc_db_key);
  group_in.count = count;
  group_in.group = unit_in;
  {
    CAM_ULOG_TAGLIFE_CUSTGUARD(NSCam::Utils::ULog::MOD_HALISP_REQUEST,
                               "tnc2_ctrl_QUERY_DB_TNCS", 1000, 2000,
                               "HalISP_tnc2_ctrl_QUERY_DB_TNCS");
    tnc2_ctrl(TNC2_CTRL_QUERY_DB_TNCS, m_sensor_index, m_user_id,
              &group_in, sizeof(group_in), nullptr, 0);
  }
}

void TncMgr::set_tncs_fd_info(tnc2_tncs_main_in_fd& fd_info,
                              mtk::isphal::v1_0::IspBlockControl* pCtrl) {
  mtk::isphal::CAMERA_TUNING_FD_INFO_T& rFDIfno =
    pCtrl->base_imgsys->rFdInfo_p2Domain;
  mtk::isphal::v1_0::IspPerframeControl::_ggm_info& ggm_info =
    pCtrl->base->ggm_info;
  if ((rFDIfno.FaceNum != 0) && (rFDIfno.bISPRecalculation == false)) {
     HAL_LLSUE1("rFdInfo_p2Domain unvalid cause Size Error");
  }

  int faceNUM = rFDIfno.FaceNum;
  if (faceNUM > 9) faceNUM = 9;

  fd_info.face_num = faceNUM;
  fd_info.fd_magic_num = rFDIfno.FD_magicNo;

  memcpy(fd_info.tcy_y_curve, rFDIfno.tcy_y_curve,
         sizeof(fd_info.tcy_y_curve));
  memcpy(fd_info.ggm_r1, ggm_info.ggm_lut,
         sizeof(fd_info.ggm_r1));

  for (int i = 0; i < faceNUM; i++) {
    // YUV STS, 5 elements for each face
    memcpy(fd_info.face_yuv[i], rFDIfno.YUVsts[i], 5 * sizeof(int32_t));
    // face Rectangle (smooth)
    fd_info.i4_left[i] = rFDIfno.rect[i][0];  // X, left
    fd_info.i4_top[i] =  rFDIfno.rect[i][1];  // Y, Top
    fd_info.i4_right[i] = rFDIfno.rect[i][2];  // X, Right
    fd_info.i4_bottom[i] = rFDIfno.rect[i][3];  // Y, Bottom
    // Landmark CN
    fd_info.i4_landmark_cv[i] = rFDIfno.Landmark_CV[i];
  }

  HAL_LLSUD2_IF(m_log_en,
    "[ALG_IN][TNCS_FD][Frame:%lu] face_num(%d) fd_magic_num(%d)",
    pCtrl->base->u8Id,
    fd_info.face_num, fd_info.fd_magic_num);
  if (m_log_en) {
    for (int i = 0; i < faceNUM; i++) {
      HAL_LLSUD2_IF(m_log_en,
        "[ALG_IN][TNCS_FD][Frame:%lu] face_id(%d)"
        " smooth: left(%d) top(%d) right(%d) bottom(%d)"
        " landmark_cv(%d) face_yuv(%d/%d/%d/%d/%d)",
        pCtrl->base->u8Id, i,
        fd_info.i4_left[i], fd_info.i4_top[i],
        fd_info.i4_right[i], fd_info.i4_bottom[i],
        fd_info.i4_landmark_cv[i], fd_info.face_yuv[i][0],
        fd_info.face_yuv[i][1], fd_info.face_yuv[i][2],
        fd_info.face_yuv[i][3], fd_info.face_yuv[i][4]);
    }
  }
}

void TncMgr::set_tnc_db_key(mtk::isphal::v1_0::IspBlockControl* pCtrl) {
  struct tnc2_ctrl_in_db_key tnc_db_key = {0};
  CAM_IDX_QRY_COMB_ISP7& db_key = pCtrl->base_imgsys->rMapping_Info;
  tnc_db_key.db_action = db_key.eAction;
  tnc_db_key.db_app = db_key.eApp;
  tnc_db_key.db_custom = db_key.eCustom;
  tnc_db_key.db_customFeature = db_key.eCustomFeature;
  tnc_db_key.db_customFeature2 = db_key.eCustomFeature2;
  tnc_db_key.db_feature = db_key.eFeature;
  tnc_db_key.db_flash = db_key.eFlash;
  tnc_db_key.db_flashDevice = 0;
  tnc_db_key.db_project = db_key.eProject;
  tnc_db_key.db_sensor = pCtrl->base->i4_sensor_id;
  tnc_db_key.db_sensorFeature = db_key.eSensorFeature;
  tnc_db_key.db_sensorMode = db_key.eSensorMode;
  tnc_db_key.db_YUVSize = db_key.eYUVSize;
  tnc_db_key.db_zoom = db_key.eZoom[0];
  tnc_db_key.db_standard = db_key.eStandard;
  tnc_db_key.db_stage = db_key.eStage;
  tnc_db_key.db_cameraModule = db_key.eCameraModule;
  tnc_db_key.db_fps = pCtrl->base->frame_rate;

  HAL_LLSUD2_IF(m_log_en,
    "[ALG_IN][TNC_DB_KEY][Frame:%lu] action(%d) app(%d) custom(%d)"
    " customFeature(%d) customFeature2(%d) feature(%d) flash(%d)"
    " flashDevice(%d) project(%d) sensor(%d) sensorFeature(%d)"
    " sensorMode(%d) YUVSize(%d) zoom(%d) standard(%d) stage(%d)"
    " cameraModule(%d) fps(%d)", pCtrl->base->u8Id,
    tnc_db_key.db_action, tnc_db_key.db_app, tnc_db_key.db_custom,
    tnc_db_key.db_customFeature, tnc_db_key.db_customFeature2,
    tnc_db_key.db_feature, tnc_db_key.db_flash, tnc_db_key.db_flashDevice,
    tnc_db_key.db_project, tnc_db_key.db_sensor, tnc_db_key.db_sensorFeature,
    tnc_db_key.db_sensorMode, tnc_db_key.db_YUVSize, tnc_db_key.db_zoom,
    tnc_db_key.db_standard, tnc_db_key.db_stage, tnc_db_key.db_cameraModule,
    tnc_db_key.db_fps);

  uint32_t count = 0;
  struct tnc2_para_group group_in = {0};
  struct tnc2_para_unit unit_in[1] = {0};
  pack_unit(unit_in[count], TNC2_CTRL_IN_DB, tnc_db_key);
  group_in.count = count;
  group_in.group = unit_in;
  {
    CAM_ULOG_TAGLIFE_CUSTGUARD(NSCam::Utils::ULog::MOD_HALISP_REQUEST,
                               "tnc2_ctrl_QUERY_DB", 1000, 2000,
                               "HalISP_tnc2_ctrl_QUERY_DB");
    tnc2_ctrl(TNC2_CTRL_QUERY_DB, m_sensor_index, m_user_id,
              &group_in, sizeof(group_in), nullptr, 0);
  }
}

void TncMgr::set_tnc_ae_info(tnc2_main_in_ae& ae_info,
                             mtk::isphal::v1_0::IspBlockControl* pCtrl) {
  ae_isp_info_t& ae_isp_info = pCtrl->base->ae_info;
  ae_info.ae_magic_num = ae_isp_info.isp_data.u4MagicNumber;
  ae_info.ae_request_num = ae_isp_info.isp_data.u4RequestNum;
  ae_info.lv = ae_isp_info.isp_data.i4RealLightValue_x10;
  ae_info.iso =
    pCtrl->base->isp_iso_info[mtk::isphal::v1_0::kAfterFUS].isp_iso_value;
  ae_info.u4FaceAEStable = ae_isp_info.isp_data.u4FaceAEStable;
  ae_info.u4MeterFDTarget = ae_isp_info.isp_data.u4MeterFDTarget;
  ae_info.u4MeterFDLinkTarget = ae_isp_info.isp_data.u4MeterFDLinkTarget;
  ae_info.bFaceAELCELinkEnable = ae_isp_info.isp_data.u4MeterFDLinkTarget;
  ae_info.face_max_gain = ae_isp_info.isp_data.u4MaxGain;
  ae_info.bEnableFaceAE = ae_isp_info.isp_data.bEnableFaceAE;
  ae_info.u4FaceState = ae_isp_info.isp_data.uFaceState;
  ae_info.u4FaceRobustCnt = ae_isp_info.isp_data.u4FaceRobustCnt;
  ae_info.u4FaceRobustTrustCnt = ae_isp_info.isp_data.u4FaceRobustTrustCnt;
  ae_info.u4FD_Lock_MaxCnt = ae_isp_info.isp_data.u4FD_Lock_MaxCnt;
  ae_info.u4FDDropTempSmooth = ae_isp_info.isp_data.u4FDDropTempSmoothCnt;
  ae_info.u4OTFaceCnt = ae_isp_info.isp_data.u4OTFaceTrustCnt;
  ae_info.bOTFaceTimeOutLockAE = ae_isp_info.isp_data.bOTFaceTimeOutLockAE;
  ae_info.u4FaceRobustStable = ae_isp_info.isp_data.u4FaceRobustStable;
  ae_info.ae_touch_enable = ae_isp_info.isp_data.bAETouchEnable;
  ae_info.ae_stable = ae_isp_info.isp_data.bAEStable;
  ae_info.bIsPlineMaxIndex = ae_isp_info.isp_data.i4AEReachBound;
  ae_info.ae_ev_diff_x1000 = ae_isp_info.isp_data.i4AEEV_Diff_x1000;
  ae_info.face_num = ae_isp_info.isp_data.u4FaceNum;
  ae_info.ae_subsample_enable = ae_isp_info.isp_data.bAESubsample_en;
  ae_info.u4AEFinerEVIdxBase = 1;
  ae_info.ae_cache_hit_enable = ae_isp_info.isp_data.i4AECacheHit_en;
  ae_info.is_ae_lock = ae_isp_info.isp_data.bAELock;
  ae_info.ae_ev_comp_x1000 = ae_isp_info.isp_data.i4AEComp;
  ae_info.ae_face_y = ae_isp_info.isp_data.i4Crnt_FDY;
  ae_info.ae_manual = ae_isp_info.isp_data.bManualAE;
  memcpy(ae_info.ae_face_v, ae_isp_info.isp_data.u4AE_Face_v,
         sizeof(ae_info.ae_face_v));
  memcpy(ae_info.ae_face_h_v, ae_isp_info.isp_data.u4AE_Face_H_v,
         sizeof(ae_info.ae_face_h_v));
  memcpy(ae_info.ae_face_l_v, ae_isp_info.isp_data.u4AE_Face_L_v,
         sizeof(ae_info.ae_face_l_v));

  // gyro (from ltm, already times 100)
  memcpy(ae_info.gyro_acc, pCtrl->base->ltm_info.gyro_acc,
          sizeof(ae_info.gyro_acc));
  memcpy(ae_info.gyro_rot, pCtrl->base->ltm_info.gyro_rot,
          sizeof(ae_info.gyro_rot));
  HAL_LLSUD2_IF(m_log_en,
    "[ALG_IN][GYRO][Frame:%lu] source: acc(%d/%d/%d) rot(%d/%d/%d)"
    " ==> acc(%d/%d/%d) rot(%d/%d/%d)", pCtrl->base->u8Id,
    pCtrl->base->ltm_info.gyro_acc[0], pCtrl->base->ltm_info.gyro_acc[1],
    pCtrl->base->ltm_info.gyro_acc[2], pCtrl->base->ltm_info.gyro_rot[0],
    pCtrl->base->ltm_info.gyro_rot[1], pCtrl->base->ltm_info.gyro_rot[2],
    ae_info.gyro_acc[0], ae_info.gyro_acc[1], ae_info.gyro_acc[2],
    ae_info.gyro_rot[0], ae_info.gyro_rot[1], ae_info.gyro_rot[2]);

  // ae_exposure_setting_table
  ae_info.ae_exp_setting_tbl_cnt = ae_isp_info.exp_table.cnt;
  for (int i = 0; i < AE_EXP_MODE_MAX_T; i++) {
    ae_exposure_setting& table = ae_isp_info.exp_table.table[i];
    ae_info.ae_exp_setting_tbl_mode[i] = table.mode;
    ae_info.ae_exp_setting_tbl_ev[i] = table.ev;
    ae_info.ae_exp_setting_tbl_exposure_ns[i] = table.exposure_ns;
    ae_info.ae_exp_setting_tbl_exposure_line[i] = table.exposure_line;
    ae_info.ae_exp_setting_tbl_afe_gain[i] = table.afe_gain;
    ae_info.ae_exp_setting_tbl_isp_gain[i] = table.isp_gain;
    ae_info.ae_exp_setting_tbl_iris[i] = table.iris;
    ae_info.ae_exp_setting_tbl_iso[i] = table.iso;
    ae_info.ae_exp_setting_tbl_iso_base[i] = table.iso_base;
  }

  // ae_calculation_setting_table
  ae_info.ae_calc_setting_tbl_cnt = ae_isp_info.calc_table.cnt;
  ae_info.ae_calc_setting_tbl_full_ratio = ae_isp_info.calc_table.full_ratio;
  for (int i = 0; i < AE_EXP_MODE_MAX_T; i++) {
    ae_calculation_setting& table = ae_isp_info.calc_table.table[i];
    ae_info.ae_calc_setting_tbl_mode[i] = table.mode;
    ae_info.ae_calc_setting_tbl_ratio[i] = table.ratio;
    ae_info.ae_calc_setting_tbl_dcg_gain[i] = table.dcg_gain;
  }

  HAL_LLSUD2_IF(m_log_en,
    "[ALG_IN][TNC_AE][Frame:%lu] ae_req(%d) ae_magic(%d)"
    " lv(%d) iso(%d) ev_comp(%d) manualAE(%d)",
    pCtrl->base->u8Id,
    ae_info.ae_request_num, ae_info.ae_magic_num,
    ae_info.lv, ae_info.iso, ae_info.ae_ev_comp_x1000, ae_info.ae_manual);
}

void TncMgr::set_tnc_fd_info(tnc2_main_in_fd& fd_info,
                             mtk::isphal::v1_0::IspBlockControl* pCtrl) {
  mtk::isphal::CAMERA_TUNING_FD_INFO_T& rFDIfno =
    pCtrl->base_imgsys->rFdInfo_p2Domain;
  if ((rFDIfno.FaceNum != 0) && (rFDIfno.bISPRecalculation == false)) {
     HAL_LLSUE1("rFdInfo_p2Domain unvalid cause Size Error");
  }

  int faceNUM = rFDIfno.FaceNum;
  if (faceNUM > 9) faceNUM = 9;

  fd_info.face_num = faceNUM;
  fd_info.fd_magic_num = rFDIfno.FD_magicNo;

  // tranform fd info to F0 base
  bool is_aicolor = (pCtrl->in_ai_capture_info != nullptr);
  int ratio_to_f0 = (is_aicolor) ?
    ((pCtrl->base_imgsys->tnc_target_info.f0_size.width()) /
     (pCtrl->base_imgsys->rCropRzInfo.imgsys_in_size.width()))
    : 1;

  for (int i = 0; i < faceNUM; i++) {
    // YUV STS, 5 elements for each face
    memcpy(fd_info.face_yuv[i], rFDIfno.YUVsts[i], 5 * sizeof(int32_t));
    // face Rectangle (smooth)
    fd_info.i4_left[i] = (is_aicolor) ?
      rFDIfno.rect[i][0] * ratio_to_f0 : rFDIfno.rect[i][0];  // X, left
    fd_info.i4_top[i] =  (is_aicolor) ?
      rFDIfno.rect[i][1] * ratio_to_f0 : rFDIfno.rect[i][1];  // Y, Top
    fd_info.i4_right[i] = (is_aicolor) ?
      rFDIfno.rect[i][2] * ratio_to_f0 : rFDIfno.rect[i][2];  // X, Right
    fd_info.i4_bottom[i] = (is_aicolor) ?
      rFDIfno.rect[i][3] * ratio_to_f0 : rFDIfno.rect[i][3];  // Y, Bottom

    // face Rectangle (non-smooth)
    fd_info.i4_left_non_smooth[i] = (is_aicolor) ?
      rFDIfno.rect_origin[i][0]
      * ratio_to_f0 : rFDIfno.rect_origin[i][0];  // X, left
    fd_info.i4_top_non_smooth[i] =  (is_aicolor) ?
      rFDIfno.rect_origin[i][1]
      * ratio_to_f0 : rFDIfno.rect_origin[i][1];  // Y, Top
    fd_info.i4_right_non_smooth[i] = (is_aicolor) ?
      rFDIfno.rect_origin[i][2]
      * ratio_to_f0 : rFDIfno.rect_origin[i][2];  // X, Right
    fd_info.i4_bottom_non_smooth[i] = (is_aicolor) ?
      rFDIfno.rect_origin[i][3]
      * ratio_to_f0 : rFDIfno.rect_origin[i][3];  // Y, Bottom

    // Landmark CN
    fd_info.i4_landmark_cv[i] = rFDIfno.Landmark_CV[i];
  }

  HAL_LLSUD2_IF(m_log_en, "[ALG_IN][TNC_FD][Frame:%lu] "
    "ai_color(%d) ratio_to_f0(%d) face_num(%d) fd_magic_num(%d)",
    pCtrl->base->u8Id, is_aicolor, ratio_to_f0,
    fd_info.face_num, fd_info.fd_magic_num);
  if (m_log_en) {
    for (int i = 0; i < faceNUM; i++) {
      HAL_LLSUD2_IF(m_log_en,
        "[ALG_IN][TNC_FD][Frame:%lu] face_id(%d)"
        " smooth: left(%d) top(%d) right(%d) bottom(%d)"
        " landmark_cv(%d) face_yuv(%d/%d/%d/%d/%d)",
        pCtrl->base->u8Id, i,
        fd_info.i4_left[i], fd_info.i4_top[i],
        fd_info.i4_right[i], fd_info.i4_bottom[i],
        fd_info.i4_landmark_cv[i], fd_info.face_yuv[i][0],
        fd_info.face_yuv[i][1], fd_info.face_yuv[i][2],
        fd_info.face_yuv[i][3], fd_info.face_yuv[i][4]);
    }
  }
}

void TncMgr::check_tncs_mw_info(mtk::isphal::v1_0::IspBlockControl* pCtrl) {
  HAL_LLSUD2_IF(m_log_en,
    "[MW_INFO][TNCS][Frame:%lu] feature(%d/%s) stage(%d/%s) action(%d)"
    " f0_target_size(valid:%d, w:%lu, h:%lu)"
    " f1_target_size(valid:%d, w:%lu, h:%lu)"
    " tncs_roi(valid:%d, x:%d, y:%d, w:%lu, h:%lu)",
    pCtrl->base->u8Id, pCtrl->base_imgsys->rMapping_Info.eFeature,
    Feature_str[pCtrl->base_imgsys->rMapping_Info.eFeature].c_str(),
    pCtrl->base_imgsys->rMapping_Info.eStage,
    Stage_str[pCtrl->base_imgsys->rMapping_Info.eStage].c_str(),
    pCtrl->base_imgsys->rMapping_Info.eAction,
    pCtrl->base_imgsys->tnc_target_info.f0_valid,
    pCtrl->base_imgsys->tnc_target_info.f0_size.width(),
    pCtrl->base_imgsys->tnc_target_info.f0_size.height(),
    pCtrl->base_imgsys->tnc_target_info.f1_valid,
    pCtrl->base_imgsys->tnc_target_info.f1_size.width(),
    pCtrl->base_imgsys->tnc_target_info.f1_size.height(),
    pCtrl->base_imgsys->tncs_roi.valid,
    pCtrl->base_imgsys->tncs_roi.tncs_in_cropinfo.pos().x(),
    pCtrl->base_imgsys->tncs_roi.tncs_in_cropinfo.pos().y(),
    pCtrl->base_imgsys->tncs_roi.tncs_in_cropinfo.size().width(),
    pCtrl->base_imgsys->tncs_roi.tncs_in_cropinfo.size().height());

  if (!pCtrl->base_imgsys->tncs_roi.valid) {
    HAL_LLSUE1("[req:%lu][f:%d(%s)][s:%d(%s)] Enable TNCS "
      "but MW not set tag(MTK_ISP_P2_TNCS_CROP_INFO)",
      pCtrl->base->u8Id,
      pCtrl->base_imgsys->rMapping_Info.eFeature,
      Feature_str[pCtrl->base_imgsys->rMapping_Info.eFeature].c_str(),
      pCtrl->base_imgsys->rMapping_Info.eStage,
      Stage_str[pCtrl->base_imgsys->rMapping_Info.eStage].c_str());
  }

  if (!pCtrl->base_imgsys->tnc_target_info.f0_valid) {
    HAL_LLSUE1("[req:%lu][f:%d(%s)][s:%d(%s)] Enable TNCS "
      "but MW not set tag(MTK_ISP_P2_TNC_TARGET_SIZE[0])",
      pCtrl->base->u8Id,
      pCtrl->base_imgsys->rMapping_Info.eFeature,
      Feature_str[pCtrl->base_imgsys->rMapping_Info.eFeature].c_str(),
      pCtrl->base_imgsys->rMapping_Info.eStage,
      Stage_str[pCtrl->base_imgsys->rMapping_Info.eStage].c_str());
  }
}

void TncMgr::check_tnc_mw_info(mtk::isphal::v1_0::IspBlockControl* pCtrl) {
  HAL_LLSUD2_IF(m_log_en,
    "[MW_INFO][TNC][Frame:%lu] feature(%d/%s) stage(%d/%s) action(%d)"
    " f0_target_size(valid:%d, w:%lu, h:%lu)"
    " f1_target_size(valid:%d, w:%lu, h:%lu)"
    " tnc_roi(valid:%d, x:%d, y:%d, w:%lu, h:%lu)",
    pCtrl->base->u8Id, pCtrl->base_imgsys->rMapping_Info.eFeature,
    Feature_str[pCtrl->base_imgsys->rMapping_Info.eFeature].c_str(),
    pCtrl->base_imgsys->rMapping_Info.eStage,
    Stage_str[pCtrl->base_imgsys->rMapping_Info.eStage].c_str(),
    pCtrl->base_imgsys->rMapping_Info.eAction,
    pCtrl->base_imgsys->tnc_target_info.f0_valid,
    pCtrl->base_imgsys->tnc_target_info.f0_size.width(),
    pCtrl->base_imgsys->tnc_target_info.f0_size.height(),
    pCtrl->base_imgsys->tnc_target_info.f1_valid,
    pCtrl->base_imgsys->tnc_target_info.f1_size.width(),
    pCtrl->base_imgsys->tnc_target_info.f1_size.height(),
    pCtrl->base_imgsys->tnc_roi.valid,
    pCtrl->base_imgsys->tnc_roi.tnc_in_cropinfo.pos().x(),
    pCtrl->base_imgsys->tnc_roi.tnc_in_cropinfo.pos().y(),
    pCtrl->base_imgsys->tnc_roi.tnc_in_cropinfo.size().width(),
    pCtrl->base_imgsys->tnc_roi.tnc_in_cropinfo.size().height());

  if (!pCtrl->base_imgsys->tnc_roi.valid) {
    HAL_LLSUE1("[req:%lu][f:%d(%s)][s:%d(%s)] Enable TNC "
      "but MW not set tag(MTK_ISP_P2_TNC_CROP_INFO)",
      pCtrl->base->u8Id,
      pCtrl->base_imgsys->rMapping_Info.eFeature,
      Feature_str[pCtrl->base_imgsys->rMapping_Info.eFeature].c_str(),
      pCtrl->base_imgsys->rMapping_Info.eStage,
      Stage_str[pCtrl->base_imgsys->rMapping_Info.eStage].c_str());
  }
}

}  // namespace NSIspTuning
