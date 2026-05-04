/* Copyright Statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein
 * is confidential and proprietary to MediaTek Inc. and/or its licensors.
 * Without the prior written permission of MediaTek inc. and/or its licensors,
 * any reproduction, modification, use or disclosure of MediaTek Software,
 * and information contained herein, in whole or in part, shall be strictly prohibited.
 *
 * MediaTek Inc. (C) 2010. All rights reserved.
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
 * THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO. RECEIVER EXPRESSLY ACKNOWLEDGES
 * THAT IT IS RECEIVER'S SOLE RESPONSIBILITY TO OBTAIN FROM ANY THIRD PARTY ALL PROPER LICENSES
 * CONTAINED IN MEDIATEK SOFTWARE. MEDIATEK SHALL ALSO NOT BE RESPONSIBLE FOR ANY MEDIATEK
 * SOFTWARE RELEASES MADE TO RECEIVER'S SPECIFICATION OR TO CONFORM TO A PARTICULAR
 * STANDARD OR OPEN FORUM. RECEIVER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND
 * CUMULATIVE LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER WILL BE,
 * AT MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT ISSUE,
 * OR REFUND ANY SOFTWARE LICENSE FEES OR SERVICE CHARGE PAID BY RECEIVER TO
 * MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 * The following software/firmware and/or related documentation ("MediaTek Software")
 * have been modified by MediaTek Inc. All revisions are subject to any receiver's
 * applicable license agreements with MediaTek Inc.
 */

/********************************************************************************************
 *     LEGAL DISCLAIMER
 *
 *     (Header of MediaTek Software/Firmware Release or Documentation)
 *
 *     BY OPENING OR USING THIS FILE, BUYER HEREBY UNEQUIVOCALLY ACKNOWLEDGES AND AGREES
 *     THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK SOFTWARE") RECEIVED
 *     FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO BUYER ON AN "AS-IS" BASIS
 *     ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL WARRANTIES, EXPRESS OR IMPLIED,
 *     INCLUDING BUT NOT LIMITED TO THE IMPLIED WARRANTIES OF MERCHANTABILITY, FITNESS FOR
 *     A PARTICULAR PURPOSE OR NONINFRINGEMENT. NEITHER DOES MEDIATEK PROVIDE ANY WARRANTY
 *     WHATSOEVER WITH RESPECT TO THE SOFTWARE OF ANY THIRD PARTY WHICH MAY BE USED BY,
 *     INCORPORATED IN, OR SUPPLIED WITH THE MEDIATEK SOFTWARE, AND BUYER AGREES TO LOOK
 *     ONLY TO SUCH THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO. MEDIATEK SHALL ALSO
 *     NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE RELEASES MADE TO BUYER'S SPECIFICATION
 *     OR TO CONFORM TO A PARTICULAR STANDARD OR OPEN FORUM.
 *
 *     BUYER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND CUMULATIVE LIABILITY WITH
 *     RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER WILL BE, AT MEDIATEK'S OPTION,
 *     TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT ISSUE, OR REFUND ANY SOFTWARE LICENSE
 *     FEES OR SERVICE CHARGE PAID BY BUYER TO MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 *     THE TRANSACTION CONTEMPLATED HEREUNDER SHALL BE CONSTRUED IN ACCORDANCE WITH THE LAWS
 *     OF THE STATE OF CALIFORNIA, USA, EXCLUDING ITS CONFLICT OF LAWS PRINCIPLES.
 ************************************************************************************************/
#include <ispblocks/HwBlockSNR.h>
#include <isphalimp/utils/Properties.h>  // mtk::isphal::GET_PROP

#include <mtkcam-interfaces/isphal/Predefines.h>  // ISP_HAL_CC_UNLIKELY, ISP_HAL_CC_LIKELY
#include <isphal/utils/PropertyStrings.h>
#include <isp_interpolation/facenr_interpolation.h>

#define LOG_TAG "HwBlockSNR"
#include <isphalimp/utils/Log.h>  // MTKISPHAL_LOGE
#include <isphalimp/utils/ExifSwTag.h>   // mtk::isphal::setExifSwTag

#include <mtkcam-interfaces/utils/ndd/INdd.h>
#include <mtkcam-interfaces/utils/cat/CamAutoTestLogger.h>
#include <MappinginfoConverter/MappinginfoConverter.h>

// For systrace
#include <aaa_trace.h>
#include <mtkcam-interfaces/utils/std/Trace.h>

#include <errno.h>  // EINVAL, ENOTSUP
#include <string>
#include <memory>

using NSCam::TuningUtils::INdd;
using NSCam::TuningUtils::NddCommon;
using NSCam::TuningUtils::NddData;


/*
 * struct mtk_img_uapi_snr_param_prot - SNR parameters *

#define APLHA_MAP_SIZE (320*320)
struct mtk_img_uapi_snr_param_prot {
  __u32 snr_tbl_prc;
  __u32 snr_table_en;
  __u32 snr_tbl_base_std;
  __u32 snr_y_pflt_idx;
  __u32 snr_tnr_mode;
  __u32 snr_slk_link;
  __u32 snr_tnr_link;
  __u32 snr_y_l3_off;
  __u32 snr_c_flt_idx;
  __u32 snr_y_flt3_idx;
  __u32 snr_y_flt2_idx;
  __u32 snr_y_flt1_idx;
  __u32 snr_eny;
  __u32 snr_enc;
  __u32 snri_x_size;
  __u32 snri_y_size;
  __u32 snri_stride;
  __u32 static_format;
  __u8 snri_alpha_map[APLHA_MAP_SIZE];
};
*/

namespace mtk {
namespace isphal {
namespace v1_0 {

template <class T>
HwBlockSNR<T>::HwBlockSNR(
  const struct mtk::isphal::v1::constructHwBlock &config)
  : BaseClass(config, getSubGroupId()) {
    BaseClass::addRefine(BaseClass::getIspTuningCustom()->refine_SNR);
    m_cache_enum = kTuningCache_Module_img_snr_d1;
    m_cache_enum_sw_snr = kTuningCache_Module_img_snr_d1;
}

template <class T>
bool HwBlockSNR<T>::isEnable(const mtk::isphal::v1_0::IspBlockControl* ctrl,
                        int sub_module_idx) const {
  return BaseClass::isEnable(ctrl, kSubModuleSNR);
}


template <class T>
int HwBlockSNR<T>::decision(TuningBuffer* tuning_buf,
                            v1_0::IspBlockControl* ctrl) {
  bool debug_flag = BaseClass::getDebugFlag();
  std::string myName = BaseClass::getBlockName();
  uint32_t myNameIdx = BaseClass::getBlockNameIdx();

  MTKISPHAL_LOGD_IF(debug_flag & MTK_ISP_PERFRAME_LOG, "[%s] %s", __FUNCTION__,
                    myName.c_str());

  // decide stage
  constexpr const NSIspTuning::IDXCACHE_STAGE e_stage =
    isBelongedToPass1() ? NSIspTuning::IDXCACHE_STAGE_P1
                        : NSIspTuning::IDXCACHE_STAGE_P2;
  // assign msyuv reg
  RegType* p_regs = BaseClass::getRegisters(tuning_buf);
  ctrl->msyuv_snr_preg = p_regs;

  // decide sub group ID
  constexpr const GroupType::SubGroupId sub_gid = getSubGroupId();

  if (e_stage == NSIspTuning::IDXCACHE_STAGE_P2) {
      const bool is_enable_profile =
        ctrl->function_control.test(F_TOP_DB_MODULE_SNR_D1);
      bool nr_mode_disable_control =
      (ctrl->base_imgsys->nr_mode == kNoiseReductionModeOff);

      // SNR D1
      if (ctrl->debug_ctl_disable.bSNR_D1 || (!is_enable_profile) ||
        nr_mode_disable_control) {
        BaseClass::setEnable(ctrl, false, kSubModuleSNR);
        BaseClass::setEnable(ctrl, false);
      } else {
        BaseClass::setEnable(ctrl, true, kSubModuleSNR);
        BaseClass::setEnable(ctrl, true);
      }

      ctrl->module_nvram_group[myNameIdx] = EModuleDB_SNR;

      IMG_TOP_CONTROL_LOG("SNR_D1",
          "adb disable(%d) top(%d) base->nr_mode(%d) nr_disable(%d)",
          ctrl->debug_ctl_disable.bSNR_D1,
          is_enable_profile,
          nr_mode_disable_control,
          ctrl->base_imgsys->nr_mode);
  }

  if (BaseClass::isEnable(ctrl, kSubModuleSNR)) {
      const bool is_enable_profile =
        ctrl->function_control.test(F_TOP_DB_MODULE_SNR_SKIN_D1A);

      float fRzRto = 0;
      bool size_check_pass =
        (ctrl->base_imgsys->rCropRzInfo.imgsys_in_size.height() != 0) &&
        (ctrl->base_imgsys->rCropRzInfo.imgsys_in_size.width() != 0);

      if (size_check_pass) {
         fRzRto = static_cast<float>(
            ctrl->base_imgsys->rCropRzInfo.imgsys_in_size.height()) /
            static_cast<float>(
              ctrl->base_imgsys->rCropRzInfo.imgsys_in_size.width());
      }

      if (ctrl->debug_ctl_disable.bSNR_D1_SKIN_LINK ||
        (!is_enable_profile) ||
        !size_check_pass)
        BaseClass::setEnable(ctrl, false, kSubModuleSNRSkinlink);
      else
        BaseClass::setEnable(ctrl, true, kSubModuleSNRSkinlink);

      IMG_TOP_CONTROL_LOG_SUBMODULE(
          "SNR_D1 SKIN", kSubModuleSNRSkinlink,
          "top(%d) size_check_pass(%d) fRzRto(%f)",
          is_enable_profile,
          size_check_pass,
          fRzRto);
  }

  return 0;
}

template <class T>
bool HwBlockSNR<T>::readCache(TuningBuffer* tuning_buf,
                                  v1_0::IspBlockControl* ctrl) {
  AAA_TRACE_D("readCache_SNR");

  if (isCacheEnable(ctrl, m_cache_enum)) {
    RegType* p_regs = BaseClass::getRegisters(tuning_buf);
    ParamType* p_param = BaseClass::getParam(tuning_buf);
    void* addr = ctrl->cache_info.cache_buffer_for_read[m_cache_enum];
    memcpy(static_cast<void*>(p_regs), addr, sizeof(RegType));
    memcpy(static_cast<void*>(p_param),
           static_cast<char*>(addr) + sizeof(RegType),
           sizeof(ParamType));
  }

  AAA_TRACE_END_D;

  // always return false
  return false;
}

template<class T>
bool HwBlockSNR<T>::isCacheEnable(v1_0::IspBlockControl* ctrl, int cache_num) {
  if (cache_num) {
    void* addr = ctrl->cache_info.cache_buffer_for_read[cache_num];
    bool cache_hit = ctrl->cache_info.modules_for_read.test(cache_num);

    if (cache_hit && (addr != NULL))
      return true;
    else
      return false;
  }

  return false;
}

template<class T>
int HwBlockSNR<T>::getNvram(TuningBuffer* tuning_buf,
                            v1::ITuningDataProvider* provider,
                            v1_0::IspBlockControl* ctrl)  {
  AAA_TRACE_D("HwBlockSNR_getNvram");

  bool debug_flag = BaseClass::getDebugFlag();
  std::string myName = BaseClass::getBlockName();

  MTKISPHAL_LOGD_IF(debug_flag & MTK_ISP_PERFRAME_LOG, "[%s] %s", __FUNCTION__,
                    myName.c_str());

  const auto ver = provider->getVersion();
  if (v1::ITuningDataProvider::V0 != ver) {
    MTKISPHAL_LOGE("TuningDataProvider version is unexpected (v1.%d)", ver);
    return -ENOTSUP;
  }
  // decide stage
  constexpr const NSIspTuning::IDXCACHE_STAGE e_stage =
      isBelongedToPass1() ? NSIspTuning::IDXCACHE_STAGE_P1
                          : NSIspTuning::IDXCACHE_STAGE_P2;

  // decide sub group ID
  constexpr const GroupType::SubGroupId sub_gid = getSubGroupId();
  // assign to the internal storage
  RegType* p_regs = BaseClass::getRegisters(tuning_buf);
  ParamType* p_param = BaseClass::getParam(tuning_buf);
  // cast to version based tuning data provider
  auto _provider = static_cast<TuningProviderType*>(provider);

  int ret_snr = 0, ret_snr_tbl = 0, ret_snr_skin_link = 0;

  // get Nvram SNR
  if (BaseClass::isEnable(ctrl, kSubModuleSNR) &&
    !isCacheEnable(ctrl, m_cache_enum)) {
    MTKISPHAL_LOGD_IF(debug_flag & MTK_ISP_PERFRAME_LOG,
      "[%s] SNR use DB", __FUNCTION__);
    {
      DBType db_data = {};
      auto err = _provider->readData<GroupType, DBType>(
        &db_data, e_stage, sub_gid, ctrl);
      ret_snr = storeToLocal(tuning_buf, &db_data, ctrl, kSubModuleSNR);
    }

    {
      // fetch NVRAM data
      DBType_TBL db_data = {};
      auto err = _provider->readData<GroupType_TBL, DBType_TBL>(
        &db_data, e_stage, sub_gid, ctrl);
      ret_snr_tbl = storeToLocal(tuning_buf, &db_data, ctrl, kSubModuleCntSNR);
    }
  }


  if (BaseClass::isEnable(ctrl, kSubModuleSNR) &&
    BaseClass::isEnable(ctrl, kSubModuleSNRSkinlink)) {
      float fRzRto = 0;
      DBType_SKIN_LINK db_data = {};
      auto err = _provider->readData<IspGroupType_SNR_SKIN_LINK,
        DBType_SKIN_LINK>(&db_data, e_stage, sub_gid, ctrl);

      fRzRto =
        static_cast<float>(
            ctrl->base_imgsys->rCropRzInfo.imgsys_in_size.height()) /
          static_cast<float>(
            ctrl->base_imgsys->rCropRzInfo.imgsys_in_size.width());

      p_param->snri_x_size = 320;
      p_param->snri_y_size = round(fRzRto*320);
      if (p_param->snri_y_size & 1)
        p_param->snri_y_size++;
      p_param->snri_stride = 320;

      int is_curver_changed = 1;  // ggm cmp

      ISP_NVRAM_SNR_SKIN_T skin_out;

      mtk::isphal::v1_0::IspBlockControl const& _ctrl =
        *ctrl;

      void* p_exif =
        GET_SW_TAG_POINTER(SNR_FD, sizeof(FaceNR_EXIF_INFO), ctrl->pIspSwTags);

      FaceNR_EXIF_INFO* pAlgoExif = reinterpret_cast<FaceNR_EXIF_INFO*>(p_exif);

      uint32_t fd_rec[3][4] = {0};
      for (int i = 0; i < _ctrl.base->rFdInfo.FaceNum; i++) {
        if (i < 3) {
          for (int j = 0; j < 4; j++) {
            fd_rec[i][j] = _ctrl.base->rFdInfo.rect[i][j];
          }
        }
      }
      auto converter = MappinginfoConverter::createInstance();
      CAT_LOGD("[CAT][ISP_FD] eStage:%d eStageStr:%s rrz_in_w:%d rrz_in_h:%d "
        "FaceNum:%d F0_Rec_x0:%d F0_Rec_y0:%d F0_Rec_x1:%d F0_Rec_y1:%d "
        "F1_Rec_x0:%d F1_Rec_y0:%d F1_Rec_x1:%d F1_Rec_y1:%d "
        "F2_Rec_x0:%d F2_Rec_y0:%d F2_Rec_x1:%d F2_Rec_y1:%d ",
        _ctrl.base_imgsys->rMapping_Info.eStage,
        converter->factorToString(NSIspTuning::EDim_Stage,
                                  _ctrl.base_imgsys->rMapping_Info.eStage),
        _ctrl.base_imgsys->rCropRzInfo.imgsys_in_size.width(),
        _ctrl.base_imgsys->rCropRzInfo.imgsys_in_size.height(),
        _ctrl.base->rFdInfo.FaceNum,
        fd_rec[0][0], fd_rec[0][1], fd_rec[0][2], fd_rec[0][3],
        fd_rec[1][0], fd_rec[1][1], fd_rec[1][2], fd_rec[1][3],
        fd_rec[2][0], fd_rec[2][1], fd_rec[2][2], fd_rec[2][3]);

      if (_ctrl.base_imgsys->rFdInfo_p2Domain.bISPRecalculation == false) {
         MTKISPHAL_LOGE("rFdInfo_p2Domain unvalid cause Size Error");
      }

      fwAlgoCalculate_FaceNR(_ctrl,
             db_data,    // SW param input
             reinterpret_cast<isp_snrtbl_Param&>(p_regs->SNR_TBL[0]),
             skin_out,   // output
             p_param->snri_x_size,
             p_param->snri_y_size,
             p_param->snri_alpha_map,  // int* snri_alpha_map,
             !is_curver_changed,
             pAlgoExif);

      ret_snr_skin_link  =
        storeToLocal(tuning_buf, &skin_out, ctrl, kSubModuleSNRSkinlink);
  }

  AAA_TRACE_END_D;

  if ((ret_snr != -1) && (ret_snr_tbl != -1) && (ret_snr_tbl != -1))
    return 0;
  else
    return -1;
}

template <class T>
int HwBlockSNR<T>::storeToLocal(TuningBuffer* tuning_buf,
                                const void* db_data,
                                const v1_0::IspBlockControl* /* ctrl */,
                                int sub_module_idx) {
  if (db_data == nullptr)
    return -1;

  RegType* p_regs = BaseClass::getRegisters(tuning_buf);

  if (sub_module_idx == kSubModuleSNR) {
    const DBType* _db_data = static_cast<const DBType*>(db_data);

    SET_REG_FROM_DB_PTR(SNR_CON1, _db_data, SNR_ENC);
    SET_REG_FROM_DB_PTR(SNR_CON1, _db_data, SNR_ENY);
    SET_REG_FROM_DB_PTR(SNR_CON1, _db_data, SNR_Y_FLT1_IDX);
    SET_REG_FROM_DB_PTR(SNR_CON1, _db_data, SNR_Y_FLT2_IDX);
    SET_REG_FROM_DB_PTR(SNR_CON1, _db_data, SNR_Y_FLT3_IDX);
    SET_REG_FROM_DB_PTR(SNR_CON1, _db_data, SNR_C_FLT_IDX);
    SET_REG_FROM_DB_PTR(SNR_CON1, _db_data, SNR_Y_L3_OFF);
    SET_REG_FROM_DB_PTR(SNR_CON1, _db_data, SNR_TNR_LINK);
    SET_REG_FROM_DB_PTR(SNR_CON1, _db_data, SNR_SLK_LINK);
    SET_REG_FROM_DB_PTR(SNR_CON1, _db_data, SNR_TNR_MODE);
    SET_REG_FROM_DB_PTR(SNR_CON1, _db_data, SNR_Y_PFLT_IDX);
    SET_REG_FROM_DB_PTR(SNR_CON1, _db_data, SNR_TBL_BASE_STD);
    SET_REG_FROM_DB_PTR(SNR_CON1, _db_data, SNR_TABLE_EN);
    SET_REG_FROM_DB_PTR(SNR_CON1, _db_data, SNR_TBL_PRC);
    SET_REG_FROM_DB_PTR(SNR_CON1, _db_data, SNR_TILE_EDGE);
    SET_REG_FROM_DB_PTR(SNR_SM_EDGE, _db_data, SNR_Y_SM_EDGE);
    SET_REG_FROM_DB_PTR(SNR_SM_EDGE, _db_data, SNR_C_SM_EDGE);
    SET_REG_FROM_DB_PTR(SNR_SM_EDGE, _db_data, SNR_C_SM_EDGE_STR);
    SET_REG_FROM_DB_PTR(SNR_SM_EDGE, _db_data, SNR_Y_SM_EDGE_TH);
    SET_REG_FROM_DB_PTR(SNR_SM_EDGE, _db_data, SNR_Y_SM_EDGE_SL);
    SET_REG_FROM_DB_PTR(SNR_SM_EDGE, _db_data, SNR_Y_SM_EDGE_STR);
    SET_REG_FROM_DB_PTR(SNR_YNLM, _db_data, SNR_Y_NLM_ACT_SL);
    SET_REG_FROM_DB_PTR(SNR_YNLM, _db_data, SNR_Y_NLM_ACT_TH);
    SET_REG_FROM_DB_PTR(SNR_YNLM, _db_data, SNR_Y_NLM_EDGE_SL);
    SET_REG_FROM_DB_PTR(SNR_YNLM, _db_data, SNR_Y_NLM_EDGE_TH);
    SET_REG_FROM_DB_PTR(SNR_YIMP, _db_data, SNR_Y_IM_TH);
    SET_REG_FROM_DB_PTR(SNR_YIMP, _db_data, SNR_Y_IM_ACT_TH);
    SET_REG_FROM_DB_PTR(SNR_YIMP, _db_data, SNR_Y_IM_DECT_LV);
    SET_REG_FROM_DB_PTR(SNR_YAD1, _db_data, SNR_CEN_GAIN_LO_TH);
    SET_REG_FROM_DB_PTR(SNR_YAD1, _db_data, SNR_CEN_GAIN_HI_TH);
    SET_REG_FROM_DB_PTR(SNR_YAD1, _db_data, SNR_CEN_GAIN_LO_TH_LPF);
    SET_REG_FROM_DB_PTR(SNR_YAD1, _db_data, SNR_CEN_GAIN_HI_TH_LPF);
    SET_REG_FROM_DB_PTR(SNR_YAD2, _db_data, SNR_Y_VERT_ACT_TH);
    SET_REG_FROM_DB_PTR(SNR_YAD2, _db_data, SNR_Y_SLOPE_MODE);
    SET_REG_FROM_DB_PTR(SNR_YAD2, _db_data, SNR_Y_VERT_SIGMA);
    SET_REG_FROM_DB_PTR(SNR_YAD2, _db_data, SNR_Y_SLOPE_V_TH);
    SET_REG_FROM_DB_PTR(SNR_YAD2, _db_data, SNR_Y_SLOPE_H_TH);
    SET_REG_FROM_DB_PTR(SNR_IPC_VAR, _db_data, SNR_IPC_VAR_SL);
    SET_REG_FROM_DB_PTR(SNR_IPC_VAR, _db_data, SNR_IPC_VAR_TH1);
    SET_REG_FROM_DB_PTR(SNR_IPC_VAR, _db_data, SNR_IPC_VAR_TH0);
    SET_REG_FROM_DB_PTR(SNR_IPC_EDGE, _db_data, SNR_IPC_EDGE_SL);
    SET_REG_FROM_DB_PTR(SNR_IPC_EDGE, _db_data, SNR_IPC_EDGE_TH1);
    SET_REG_FROM_DB_PTR(SNR_IPC_EDGE, _db_data, SNR_IPC_EDGE_TH0);
    SET_REG_FROM_DB_PTR(SNR_Y4LUT1, _db_data, SNR_Y_CPX1);
    SET_REG_FROM_DB_PTR(SNR_Y4LUT1, _db_data, SNR_Y_CPX2);
    SET_REG_FROM_DB_PTR(SNR_Y4LUT1, _db_data, SNR_Y_CPX3);
    SET_REG_FROM_DB_PTR(SNR_Y4LUT1, _db_data, SNR_Y_CPX4);
    SET_REG_FROM_DB_PTR(SNR_Y4LUT2, _db_data, SNR_Y_CPX5);
    SET_REG_FROM_DB_PTR(SNR_Y4LUT2, _db_data, SNR_Y_CPX6);
    SET_REG_FROM_DB_PTR(SNR_Y4LUT2, _db_data, SNR_Y_CPX7);
    SET_REG_FROM_DB_PTR(SNR_Y4LUT2, _db_data, SNR_Y_CPX8);
    SET_REG_FROM_DB_PTR(SNR_Y4LUT3, _db_data, SNR_Y_SCALE_CPY0);
    SET_REG_FROM_DB_PTR(SNR_Y4LUT3, _db_data, SNR_Y_SCALE_CPY1);
    SET_REG_FROM_DB_PTR(SNR_Y4LUT3, _db_data, SNR_Y_SCALE_CPY2);
    SET_REG_FROM_DB_PTR(SNR_Y4LUT3, _db_data, SNR_Y_SCALE_CPY3);
    SET_REG_FROM_DB_PTR(SNR_Y4LUT4, _db_data, SNR_Y_SCALE_CPY4);
    SET_REG_FROM_DB_PTR(SNR_Y4LUT4, _db_data, SNR_Y_SCALE_CPY5);
    SET_REG_FROM_DB_PTR(SNR_Y4LUT4, _db_data, SNR_Y_SCALE_CPY6);
    SET_REG_FROM_DB_PTR(SNR_Y4LUT4, _db_data, SNR_Y_SCALE_CPY7);
    SET_REG_FROM_DB_PTR(SNR_Y4LUT5, _db_data, SNR_Y_SCALE_CPY8);
    SET_REG_FROM_DB_PTR(SNR_Y4LUT5, _db_data, SNR_Y_SCALE_SP0);
    SET_REG_FROM_DB_PTR(SNR_Y4LUT5, _db_data, SNR_Y_SCALE_SP1);
    SET_REG_FROM_DB_PTR(SNR_Y4LUT5, _db_data, SNR_Y_SCALE_SP2);
    SET_REG_FROM_DB_PTR(SNR_Y4LUT6, _db_data, SNR_Y_SCALE_SP3);
    SET_REG_FROM_DB_PTR(SNR_Y4LUT6, _db_data, SNR_Y_SCALE_SP4);
    SET_REG_FROM_DB_PTR(SNR_Y4LUT6, _db_data, SNR_Y_SCALE_SP5);
    SET_REG_FROM_DB_PTR(SNR_Y4LUT6, _db_data, SNR_Y_SCALE_SP6);
    SET_REG_FROM_DB_PTR(SNR_Y4LUT7, _db_data, SNR_Y_SCALE_SP7);
    SET_REG_FROM_DB_PTR(SNR_Y4LUT7, _db_data, SNR_Y_SCALE_SP8);
    SET_REG_FROM_DB_PTR(SNR_SLK1, _db_data, SNR_SLK_X1);
    SET_REG_FROM_DB_PTR(SNR_SLK1, _db_data, SNR_SLK_X2);
    SET_REG_FROM_DB_PTR(SNR_SLK1, _db_data, SNR_SLK_X3);
    SET_REG_FROM_DB_PTR(SNR_SLK2, _db_data, SNR_SLK_GAIN0);
    SET_REG_FROM_DB_PTR(SNR_SLK2, _db_data, SNR_SLK_GAIN1);
    SET_REG_FROM_DB_PTR(SNR_SLK2, _db_data, SNR_SLK_GAIN2);
    SET_REG_FROM_DB_PTR(SNR_SLK2, _db_data, SNR_SLK_GAIN3);
    SET_REG_FROM_DB_PTR(SNR_SLK3, _db_data, SNR_SLK_SP0);
    SET_REG_FROM_DB_PTR(SNR_SLK3, _db_data, SNR_SLK_SP1);
    SET_REG_FROM_DB_PTR(SNR_SLK3, _db_data, SNR_SLK_SP2);
    SET_REG_FROM_DB_PTR(SNR_SLK3, _db_data, SNR_SLK_SP3);
    SET_REG_FROM_DB_PTR(SNR_SLK4, _db_data, SNR_SLK_C_GAIN);
    SET_REG_FROM_DB_PTR(SNR_STD1, _db_data, SNR_STD_ADAPTIVE_L3);
    SET_REG_FROM_DB_PTR(SNR_STD1, _db_data, SNR_STD_ADAPTIVE_L2);
    SET_REG_FROM_DB_PTR(SNR_STD1, _db_data, SNR_STD_ADAPTIVE_L1);
    SET_REG_FROM_DB_PTR(SNR_STD1, _db_data, SNR_STD_ADAPTIVE_L0);
    SET_REG_FROM_DB_PTR(SNR_STD2, _db_data, SNR_ACT_TO_STD_RATIO);
    SET_REG_FROM_DB_PTR(SNR_STD2, _db_data, SNR_STD_TO_ACT_RATIO);
    SET_REG_FROM_DB_PTR(SNR_ACT1, _db_data, SNR_ACT_DIF_HI_TH);
    SET_REG_FROM_DB_PTR(SNR_ACT1, _db_data, SNR_ACT_DIF_GAIN);
    SET_REG_FROM_DB_PTR(SNR_ACT1, _db_data, SNR_ACT_DIF_LO_TH);
    SET_REG_FROM_DB_PTR(SNR_ACT2, _db_data, SNR_Y_ACT_CEN_OFT);
    SET_REG_FROM_DB_PTR(SNR_ACT2, _db_data, SNR_Y_ACT_CEN_GAIN);
    SET_REG_FROM_DB_PTR(SNR_ACT2, _db_data, SNR_Y_ACT_CEN_TH);
    SET_REG_FROM_DB_PTR(SNR_STDCON1, _db_data, SNR_Y_L1_STD);
    SET_REG_FROM_DB_PTR(SNR_STDCON1, _db_data, SNR_Y_L0_STD);
    SET_REG_FROM_DB_PTR(SNR_STDCON2, _db_data, SNR_Y_L3_STD);
    SET_REG_FROM_DB_PTR(SNR_STDCON2, _db_data, SNR_Y_L2_STD);
    SET_REG_FROM_DB_PTR(SNR_STDCON3, _db_data, SNR_C_REF_Y_STD);
    SET_REG_FROM_DB_PTR(SNR_STDCON3, _db_data, SNR_C_STD);
    SET_REG_FROM_DB_PTR(SNR_STDCON4, _db_data, SNR_FLT_RNG_ACC);
    SET_REG_FROM_DB_PTR(SNR_STDCON4, _db_data, SNR_C_STD_V_GAIN);
    SET_REG_FROM_DB_PTR(SNR_STDCON4, _db_data, SNR_Y_STD_V_GAIN);
    SET_REG_FROM_DB_PTR(SNR_STDCON4, _db_data, SNR_C_REF_Y_EDGE_STD);
    SET_REG_FROM_DB_PTR(SNR_STDCON5, _db_data, SNR_FLT_RNG2);
    SET_REG_FROM_DB_PTR(SNR_STDCON5, _db_data, SNR_FLT_RNG1);
    SET_REG_FROM_DB_PTR(SNR_STDCON6, _db_data, SNR_FLT_RNG4);
    SET_REG_FROM_DB_PTR(SNR_STDCON6, _db_data, SNR_FLT_RNG3);
    SET_REG_FROM_DB_PTR(SNR_CATH, _db_data, SNR_C_ALPHA_TH4);
    SET_REG_FROM_DB_PTR(SNR_CATH, _db_data, SNR_C_ALPHA_TH3);
    SET_REG_FROM_DB_PTR(SNR_CATH, _db_data, SNR_C_ALPHA_TH2);
    SET_REG_FROM_DB_PTR(SNR_CATH, _db_data, SNR_C_ALPHA_TH1);
    SET_REG_FROM_DB_PTR(SNR_YLVL0, _db_data, SNR_Y_L1_RNG_RAT_TH);
    SET_REG_FROM_DB_PTR(SNR_YLVL0, _db_data, SNR_Y_L2_RNG_RAT_TH);
    SET_REG_FROM_DB_PTR(SNR_YLVL0, _db_data, SNR_Y_L3_RNG_RAT_TH);
    SET_REG_FROM_DB_PTR(SNR_YLVL0, _db_data, SNR_Y_L1_RNG_RAT_SL);
    SET_REG_FROM_DB_PTR(SNR_YLVL0, _db_data, SNR_Y_L2_RNG_RAT_SL);
    SET_REG_FROM_DB_PTR(SNR_YLVL0, _db_data, SNR_Y_L3_RNG_RAT_SL);
    SET_REG_FROM_DB_PTR(SNR_YLVL1, _db_data, SNR_Y_L0_HF_W);
    SET_REG_FROM_DB_PTR(SNR_YLVL1, _db_data, SNR_Y_L1_HF_W);
    SET_REG_FROM_DB_PTR(SNR_YLVL1, _db_data, SNR_Y_L2_HF_W);
    SET_REG_FROM_DB_PTR(SNR_YLVL1, _db_data, SNR_Y_L3_HF_W);
    SET_REG_FROM_DB_PTR(SNR_HF_COR, _db_data, SNR_Y_HF_CORE_TH);
    SET_REG_FROM_DB_PTR(SNR_HF_COR, _db_data, SNR_Y_HF_CORE_SL);
    SET_REG_FROM_DB_PTR(SNR_HF_COR, _db_data, SNR_Y_HF_CLIP);
    SET_REG_FROM_DB_PTR(SNR_HF_COR, _db_data, SNR_Y_HF_BAL_MODE);
    SET_REG_FROM_DB_PTR(SNR_HF_COR, _db_data, SNR_Y_HF_BAL_STR);
    SET_REG_FROM_DB_PTR(SNR_HF_ACT4, _db_data, SNR_Y_HF_ACT_SP3);
    SET_REG_FROM_DB_PTR(SNR_HF_ACT4, _db_data, SNR_Y_HF_ACT_SP4);
    SET_REG_FROM_DB_PTR(SNR_HF_ACT3, _db_data, SNR_Y_HF_ACT_Y4);
    SET_REG_FROM_DB_PTR(SNR_HF_ACT3, _db_data, SNR_Y_HF_ACT_SP0);
    SET_REG_FROM_DB_PTR(SNR_HF_ACT3, _db_data, SNR_Y_HF_ACT_SP1);
    SET_REG_FROM_DB_PTR(SNR_HF_ACT3, _db_data, SNR_Y_HF_ACT_SP2);
    SET_REG_FROM_DB_PTR(SNR_HF_ACT2, _db_data, SNR_Y_HF_ACT_Y0);
    SET_REG_FROM_DB_PTR(SNR_HF_ACT2, _db_data, SNR_Y_HF_ACT_Y1);
    SET_REG_FROM_DB_PTR(SNR_HF_ACT2, _db_data, SNR_Y_HF_ACT_Y2);
    SET_REG_FROM_DB_PTR(SNR_HF_ACT2, _db_data, SNR_Y_HF_ACT_Y3);
    SET_REG_FROM_DB_PTR(SNR_HF_ACT1, _db_data, SNR_Y_HF_ACT_X1);
    SET_REG_FROM_DB_PTR(SNR_HF_ACT1, _db_data, SNR_Y_HF_ACT_X2);
    SET_REG_FROM_DB_PTR(SNR_HF_ACT1, _db_data, SNR_Y_HF_ACT_X3);
    SET_REG_FROM_DB_PTR(SNR_HF_ACT1, _db_data, SNR_Y_HF_ACT_X4);
    SET_REG_FROM_DB_PTR(SNR_HF_LUMA4, _db_data, SNR_Y_HF_LUMA_SP3);
    SET_REG_FROM_DB_PTR(SNR_HF_LUMA4, _db_data, SNR_Y_HF_LUMA_SP4);
    SET_REG_FROM_DB_PTR(SNR_HF_LUMA3, _db_data, SNR_Y_HF_LUMA_Y4);
    SET_REG_FROM_DB_PTR(SNR_HF_LUMA3, _db_data, SNR_Y_HF_LUMA_SP0);
    SET_REG_FROM_DB_PTR(SNR_HF_LUMA3, _db_data, SNR_Y_HF_LUMA_SP1);
    SET_REG_FROM_DB_PTR(SNR_HF_LUMA3, _db_data, SNR_Y_HF_LUMA_SP2);
    SET_REG_FROM_DB_PTR(SNR_HF_LUMA2, _db_data, SNR_Y_HF_LUMA_Y0);
    SET_REG_FROM_DB_PTR(SNR_HF_LUMA2, _db_data, SNR_Y_HF_LUMA_Y1);
    SET_REG_FROM_DB_PTR(SNR_HF_LUMA2, _db_data, SNR_Y_HF_LUMA_Y2);
    SET_REG_FROM_DB_PTR(SNR_HF_LUMA2, _db_data, SNR_Y_HF_LUMA_Y3);
    SET_REG_FROM_DB_PTR(SNR_HF_LUMA1, _db_data, SNR_Y_HF_LUMA_X1);
    SET_REG_FROM_DB_PTR(SNR_HF_LUMA1, _db_data, SNR_Y_HF_LUMA_X2);
    SET_REG_FROM_DB_PTR(SNR_HF_LUMA1, _db_data, SNR_Y_HF_LUMA_X3);
    SET_REG_FROM_DB_PTR(SNR_HF_LUMA1, _db_data, SNR_Y_HF_LUMA_X4);
    SET_REG_FROM_DB_PTR(SNR_ACTC, _db_data, SNR_RSV);
    SET_REG_FROM_DB_PTR(SNR_ACTC, _db_data, SNR_C_BLD);
  } else if (sub_module_idx == kSubModuleCntSNR) {
    const DBType_TBL* _db_data = static_cast<const DBType_TBL*>(db_data);
    memcpy(&(p_regs->SNR_TBL[0]), _db_data->SNR_LUT, sizeof(p_regs->SNR_TBL));
  } else if (sub_module_idx == kSubModuleSNRSkinlink) {
    const ISP_NVRAM_SNR_SKIN_T* skin_out =
      static_cast<const ISP_NVRAM_SNR_SKIN_T*>(db_data);
    p_regs->SNR_SKIN_CON.val  =  skin_out->skin_con.val;
    p_regs->SNR_SKIN1_Y.val   =  skin_out->skin1_y.val;
    p_regs->SNR_SKIN1_U.val   =  skin_out->skin1_u.val;
    p_regs->SNR_SKIN1_V.val   =  skin_out->skin1_v.val;

    p_regs->SNR_SKIN2_Y.val   =  skin_out->skin2_y.val;
    p_regs->SNR_SKIN2_U.val   =  skin_out->skin2_u.val;
    p_regs->SNR_SKIN2_V.val   =  skin_out->skin2_v.val;

    p_regs->SNR_SKIN3_Y.val   =  skin_out->skin3_y.val;
    p_regs->SNR_SKIN3_U.val   =  skin_out->skin3_u.val;
    p_regs->SNR_SKIN3_V.val   =  skin_out->skin3_v.val;
  }

  return 0;
}

template<class T>
int HwBlockSNR<T>::apply(TuningBuffer* tuning_buf,
                                  v1_0::IspBlockControl* ctrl) {
  bool debug_flag = BaseClass::getDebugFlag();
  std::string myName = BaseClass::getBlockName();
  MTKISPHAL_LOGD_IF(debug_flag & MTK_ISP_PERFRAME_LOG, "[%s] %s", __FUNCTION__,
                    myName.c_str());

  RegType* p_regs = BaseClass::getRegisters(tuning_buf);
  ParamType* p_param = BaseClass::getParam(tuning_buf);

    /*
     * struct mtk_img_uapi_snr_param_prot - SNR parameters *

#define APLHA_MAP_SIZE (320*320)
    struct mtk_img_uapi_snr_param_prot {
      __u32 snr_tbl_prc;
      __u32 snr_table_en;
      __u32 snr_tbl_base_std;
      __u32 snr_y_pflt_idx;
      __u32 snr_tnr_mode;
      __u32 snr_slk_link;
      __u32 snr_tnr_link;
      __u32 snr_y_l3_off;
      __u32 snr_c_flt_idx;
      __u32 snr_y_flt3_idx;
      __u32 snr_y_flt2_idx;
      __u32 snr_y_flt1_idx;
      __u32 snr_eny;
      __u32 snr_enc;
      __u32 snri_x_size;
      __u32 snri_y_size;
      __u32 snri_stride;
      __u32 static_format;
      __u8 snri_alpha_map[APLHA_MAP_SIZE];
    };   */


  // check if the function is customized enable or disable
  const bool is_enable = isEnable(ctrl);

  float fRzRto = 0;
  auto buf = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
  reinterpret_cast<uint32_t*>(tuning_buf->getData()));

  if (is_enable && BaseClass::isEnable(ctrl, kSubModuleSNRSkinlink) &&
    (!ctrl->cnr_bok_enable)) {
       fRzRto =
         static_cast<float>(
             ctrl->base_imgsys->rCropRzInfo.imgsys_in_size.height()) /
           static_cast<float>(
             ctrl->base_imgsys->rCropRzInfo.imgsys_in_size.width());

       p_param->snri_x_size = 320;
       p_param->snri_y_size = round(fRzRto*320);
       if (p_param->snri_y_size & 1)
         p_param->snri_y_size++;
       p_param->snri_stride = 320;
    } else {
      p_regs->SNR_SKIN_CON.bits.SNR_SKIN_LINK = 0;
      p_param->snri_x_size = 0;
      p_param->snri_y_size = 0;
      p_param->snri_stride = 0;
  }


  if (is_enable) {
    p_param->snr_enc = p_regs->SNR_CON1.bits.SNR_ENC;
    p_param->snr_eny = p_regs->SNR_CON1.bits.SNR_ENY;
    p_param->snr_y_flt1_idx = p_regs->SNR_CON1.bits.SNR_Y_FLT1_IDX;
    p_param->snr_y_flt2_idx = p_regs->SNR_CON1.bits.SNR_Y_FLT2_IDX;
    p_param->snr_y_flt3_idx = p_regs->SNR_CON1.bits.SNR_Y_FLT3_IDX;
    p_param->snr_c_flt_idx = p_regs->SNR_CON1.bits.SNR_C_FLT_IDX;
    p_param->snr_y_l3_off = p_regs->SNR_CON1.bits.SNR_Y_L3_OFF;
    p_param->snr_tnr_link = p_regs->SNR_CON1.bits.SNR_TNR_LINK;
    p_param->snr_slk_link = p_regs->SNR_CON1.bits.SNR_SLK_LINK;
    p_param->snr_tnr_mode = p_regs->SNR_CON1.bits.SNR_TNR_MODE;
    p_param->snr_y_pflt_idx = p_regs->SNR_CON1.bits.SNR_Y_PFLT_IDX;
    p_param->snr_tbl_base_std = p_regs->SNR_CON1.bits.SNR_TBL_BASE_STD;
    p_param->snr_table_en = p_regs->SNR_CON1.bits.SNR_TABLE_EN;
    p_param->snr_tbl_prc = p_regs->SNR_CON1.bits.SNR_TBL_PRC;
  }


  INdd* ndd = INdd::getInstance();

  void* ptr = NULL;
  /*if (is_enable) {
    ptr = &(p_regs->SNR_TBL[0]);
    if (ptr) {
        ctrl->base_imgsys->rNdd_info.ndd_data.stage =
          ctrl->base_imgsys->rMapping_Info.eStage;
        ndd->submit_request(
            ctrl->base_imgsys->rNdd_info.ndd_category,
            eModule::kSNR_TBL_INTP,
            ctrl->base_imgsys->rNdd_info.ndd_data,
            ptr, sizeof(int)*256);
    }
  }*/
  if (p_regs->SNR_SKIN_CON.bits.SNR_SKIN_LINK &&
      ndd && ndd->is_enable_ndd()) {
      ptr = &(ctrl->base_imgsys->rFdInfo_p2Domain);
      if (ptr) {
        ndd->submit_request(
            ctrl->base_imgsys->rNdd_info.ndd_category,
            eModule::kSNR_FACE_INFO,
            ctrl->base_imgsys->rNdd_info.ndd_data, ptr,
            sizeof(CAMERA_TUNING_FD_INFO_T));
      }
      NddData ndd_data_dmgi;
      memcpy(&ndd_data_dmgi,
        &(ctrl->base_imgsys->rNdd_info.ndd_data), sizeof(NddData));
      ndd_data_dmgi.pixelWidth =
      ndd_data_dmgi.pixelHeight =
      ndd_data_dmgi.byteWidth = 320;

      ndd_data_dmgi.width = 320;
      ndd_data_dmgi.height = p_param->snri_y_size;
      ndd_data_dmgi.bitResultion = 8;
      ndd_data_dmgi.signedness = 0;
      ndd_data_dmgi.stage =
        ctrl->base_imgsys->rMapping_Info.eStage;
      // dump dmgi  buffer
      ndd->submit_request(
        ctrl->base_imgsys->rNdd_info.ndd_category,
        eModule::kDMGI,
        ndd_data_dmgi, &(p_param->snri_alpha_map),
        APLHA_MAP_SIZE*sizeof(UINT8));
  }
  // set enable
  BaseClass::setTopEnable(is_enable, tuning_buf);

  return BaseClass::apply(tuning_buf, ctrl);
}


// realize implementations
template class HwBlockSNR<img_snr_d1>;



};  // namespace v1_0
};  // namespace isphal
};  // namespace mtk
