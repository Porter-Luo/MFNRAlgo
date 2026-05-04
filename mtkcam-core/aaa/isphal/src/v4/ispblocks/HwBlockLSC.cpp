/* Copyright Statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein
 * is confidential and proprietary to MediaTek Inc. and/or its licensors.
 * Without the prior written permission of MediaTek inc. and/or its licensors,
 * any reproduction, modification, use or disclosure of MediaTek Software,
 * and information contained herein, in whole or in part, shall be strictly
 * prohibited.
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
 *AND AGREES THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK
 *SOFTWARE") RECEIVED FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO
 *BUYER ON AN "AS-IS" BASIS ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL
 *WARRANTIES, EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE IMPLIED
 *WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE OR
 *NONINFRINGEMENT. NEITHER DOES MEDIATEK PROVIDE ANY WARRANTY WHATSOEVER WITH
 *RESPECT TO THE SOFTWARE OF ANY THIRD PARTY WHICH MAY BE USED BY, INCORPORATED
 *IN, OR SUPPLIED WITH THE MEDIATEK SOFTWARE, AND BUYER AGREES TO LOOK ONLY TO
 *SUCH THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO. MEDIATEK SHALL ALSO
 *     NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE RELEASES MADE TO BUYER'S
 *SPECIFICATION OR TO CONFORM TO A PARTICULAR STANDARD OR OPEN FORUM.
 *
 *     BUYER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND CUMULATIVE
 *LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER WILL BE, AT
 *MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT ISSUE, OR
 *REFUND ANY SOFTWARE LICENSE FEES OR SERVICE CHARGE PAID BY BUYER TO MEDIATEK
 *FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 *     THE TRANSACTION CONTEMPLATED HEREUNDER SHALL BE CONSTRUED IN ACCORDANCE
 *WITH THE LAWS OF THE STATE OF CALIFORNIA, USA, EXCLUDING ITS CONFLICT OF LAWS
 *PRINCIPLES.
 ************************************************************************************************/
#define LOG_TAG "HwBlockLSC"
#include <ispblocks/HwBlockLSC.h>

#include <ispblocks/HwBlockLSCDefault.h>
#include <isplsc_mgr/isplsc_mgr.h>

#include <TransformTableUtil.h>
#include <lsc/ILscTable.h>
#include <ILscMgr.h>

#include <isphalimp/utils/Properties.h>  // mtk::isphal::GET_PROP

#include <isphal/utils/PropertyStrings.h>
#include <mtkcam-interfaces/isphal/Predefines.h>  // ISP_HAL_CC_UNLIKELY, ISP_HAL_CC_LIKELY

#include <isphalimp/utils/ExifSwTag.h>
#include <mtkcam-interfaces/utils/ndd/INdd.h>

#include <isphalimp/utils/HalIspUtil.h>
#include <isphalimp/utils/Log.h>  // MTKISPHAL_LOGE

#include <errno.h>  // EINVAL, ENOTSUP
#include <memory>
#include <string>
#include <vector>

#include "include/LscMgrApiStruct.h"
#include <MTKTsfs.h>

namespace mtk {
namespace isphal {
namespace v1_0 {

template <class T>
HwBlockLSC<T>::HwBlockLSC(
    const struct mtk::isphal::v1::constructHwBlock& config)
    : BaseClass(config, getSubGroupId()), m_lockLsc(false) {
  m_lsc_asst = ILscMgrAsst::CreateInstance(LOG_TAG);
  m_tsf_mv_en =
      property_get_int32("vendor.debug.tsf_mv_en", 1);
  m_draw_tsf_mv_en =
      property_get_int32("vendor.debug.cam.drawid.tsf_mv_en", 0);
  HAL_LLI1("m_tsf_mv_en(%d) m_draw_tsf_mv_en(%d)",
      m_tsf_mv_en, m_draw_tsf_mv_en);

  m_tsf_util = TsfTPSM::GetInstance(BaseClass::getSensorIdx());
}

template <class T>
HwBlockLSC<T>::~HwBlockLSC() {
  m_tsf_util->Reset();
}

template <class T>
int HwBlockLSC<T>::decision(TuningBuffer* tuning_buf,
                            v1_0::IspBlockControl* ctrl) {
  bool debug_flag = BaseClass::getDebugFlag();

  HAL_LLD2_IF(debug_flag & MTK_ISP_PERFRAME_LOG, "%s",
              BaseClass::getBlockName().c_str());

  // decide stage
  constexpr const NSIspTuning::IDXCACHE_STAGE e_stage =
      isBelongedToPass1() ? NSIspTuning::IDXCACHE_STAGE_P1
                          : NSIspTuning::IDXCACHE_STAGE_P2;

  // decide sub group ID
  constexpr const GroupType::SubGroupId sub_gid = getSubGroupId();

  int ispFunctionLSC = F_TOP_DB_MODULE_LSC_R1;
  if (e_stage == NSIspTuning::IDXCACHE_STAGE_P1) {
    ispFunctionLSC = F_TOP_DB_MODULE_LSC_R1;
  } else if (e_stage == NSIspTuning::IDXCACHE_STAGE_P2) {
    ispFunctionLSC = F_TOP_DB_MODULE_LSC_T1;
  }

  const bool is_enable_profile = ctrl->function_control.test(ispFunctionLSC);

  // decistion p1 LSC
  if (e_stage == NSIspTuning::IDXCACHE_STAGE_P1) {
    if (sub_gid == GroupType::SubGroupId_R1) {
      // LSC R1

      const bool is_enable_dbg = ctrl->debug_ctl_disable.bLSC_R1;

      if (ctrl->base->is_camsys_reprocess == false) {
        const bool is_eanble_by_3a = ctrl->base_3a->lsc_info.lscOnOff;

        if (is_enable_dbg || !is_enable_profile || !is_eanble_by_3a)
          BaseClass::setEnable(ctrl, false);
        else
          BaseClass::setEnable(ctrl, true);

        CAM_TOP_CONTROL_LOG_V4(
            "LSC_R1", "adb(%d) profile(%d) 3a_shading_enable(%d)",
            !is_enable_dbg, is_enable_profile, is_eanble_by_3a);
      } else {
        const bool p1_shading_enable = ctrl->base->shd_info.p1_shading_enable;

        if (is_enable_dbg || !is_enable_profile || !p1_shading_enable)
          BaseClass::setEnable(ctrl, false);
        else
          BaseClass::setEnable(ctrl, true);
        IMG_TOP_CONTROL_LOG_V4(
            "LSC_R1", "adb(%d) profile(%d) p1_shading_enable(%d)",
            !is_enable_dbg, is_enable_profile, p1_shading_enable);
      }
    }
  }

  // decistion p2 LSC
  if (e_stage == NSIspTuning::IDXCACHE_STAGE_P2) {
    if (sub_gid == GroupType::SubGroupId_T1) {
      // LSC T1

      const bool is_enable_dbg = ctrl->debug_ctl_disable.bLSC_T1;
      const bool p1_shading_enable = ctrl->base->shd_info.p1_shading_enable;
      const bool shading_table_valid = ctrl->base->shd_info.data_valid;

      if (is_enable_dbg || !is_enable_profile || !p1_shading_enable ||
          !shading_table_valid)
        BaseClass::setEnable(ctrl, false);
      else
        BaseClass::setEnable(ctrl, true);
      IMG_TOP_CONTROL_LOG_V4(
          "LSC_T1",
          "adb(%d) profile(%d) p1_shading_enable(%d) shading_table_valid(%d)",
          !is_enable_dbg, is_enable_profile, p1_shading_enable,
          shading_table_valid);
      if (BaseClass::isEnable(ctrl)) {
        auto regout = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
            tuning_buf->getData());
        HALISP_ASSERT(
            (regout->lsc_param.lsci_buf.offset +
             regout->lsc_param.lsci_buf.size) <= ctrl->meta_size,
            "Metabuffer size(%d) is not enough, lsc offset/size(%d)/%d)",
            ctrl->meta_size, regout->lsc_param.lsci_buf.offset,
            regout->lsc_param.lsci_buf.size);
      }
    }

    ctrl->base->shd_info.p2_shading_enable = BaseClass::isEnable(ctrl);
  }

  return 0;
}

template <class T>
int HwBlockLSC<T>::getNvram(TuningBuffer* tuning_buf,
                            v1::ITuningDataProvider* provider,
                            v1_0::IspBlockControl* ctrl) {
  bool debug_flag = BaseClass::getDebugFlag();
  int isp_perframe_log = (debug_flag & MTK_ISP_PERFRAME_LOG);

  HAL_LLD2_IF(isp_perframe_log, "%s", BaseClass::getBlockName().c_str());

  // decide stage
  constexpr const NSIspTuning::IDXCACHE_STAGE e_stage =
      isBelongedToPass1() ? NSIspTuning::IDXCACHE_STAGE_P1
                          : NSIspTuning::IDXCACHE_STAGE_P2;

  // decide sub group ID
  constexpr const GroupType::SubGroupId sub_gid = getSubGroupId();

  // get Nvram LSC
  if (BaseClass::isEnable(ctrl) ||
      ((e_stage == IDXCACHE_STAGE_P2) && (ctrl->base_imgsys->forceCalLsc))) {
    // cast to version based tuning data provider
    auto _provider = static_cast<TuningProviderType*>(provider);
    RegType* p_regs = BaseClass::getRegisters(tuning_buf, ctrl);
    ParamType* p_param = BaseClass::getParam(tuning_buf, ctrl);

    auto pTable = (e_stage == NSIspTuning::IDXCACHE_STAGE_P1)
                      ? reinterpret_cast<mtk_cam_uapi_meta_raw_stats_cfg*>(
                            tuning_buf->getData())
                            ->prot.lsc_param.table
                      : reinterpret_cast<uint8_t*>(ctrl->meta_va) +
                            reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
                                tuning_buf->getData())
                                ->lsc_param.lsci_buf.offset;

    auto pIspLscMgr = IspLscMgr::getInstance(BaseClass::getSensorIdx(),
                                             BaseClass::getUserId());
    auto& rMappingInfo =
        (e_stage == NSIspTuning::IDXCACHE_STAGE_P1)
            ? ctrl->base->rMapping_Info_with_sys_info.mapping_info
            : ctrl->base_imgsys->rMapping_Info_with_sys_info.mapping_info;

    // fetch DB data
    DBType db_data_lv = {};
    auto err = _provider->readData<GroupType, DBType>(&db_data_lv, e_stage,
                                                      sub_gid, ctrl);

    DBType db_data_iso = {};
    err = _provider->readData<IspGroupType_LSC_ISOBASE, DBType>(
        &db_data_iso, e_stage, sub_gid, ctrl);

    isp_lscen_Param lscEn = {};
    _provider->readData<IspGroupType_LSC_ENRESERVE,
                        IspGroupType_LSC_ENRESERVE::DBType>(
        &lscEn, rMappingInfo, e_stage);

    lscEn.LSC_EN_TBL[LSC_EN_REV_VRA] = mtk::isphal::GET_PROP(
        "vendor.debug.VRA.enable", lscEn.LSC_EN_TBL[LSC_EN_REV_VRA]);

    CAMERA_MODE cameraMode = (rMappingInfo.eAction == EAction_Capture)
                                 ? CamMode_Capture
                                 : CamMode_Streaming;
    uint8_t normalizedAVGY =
        static_cast<uint8_t>(ctrl->base->ae_info.isp_data.u4AvgY / 16);
    DYNAMIC_KEY_GROUP group_idx =
        ctrl->all_result[IDXCACHE_VALTYPE_UPPERLV]->group_idx[EModuleDB_FW_RA];
    FW_RA_INPUT_INFO_T fwra_input = {
        ctrl->base->ae_info.isp_data.bAELock,
        rMappingInfo.eFlash,
        0,
        rMappingInfo.eSensorMode,
        (IMGSENSOR_SENSOR_IDX)BaseClass::getSensorIdx(),
        0,
        cameraMode,
        ctrl->base_3a->lsc_info.tsfOnOff,
        rMappingInfo.eLV[group_idx.lvGroup],
        db_data_lv,
        db_data_iso,
        lscEn,
        normalizedAVGY};

    HAL_LLD2_IF(isp_perframe_log,
                "stage(%d), bAELock(%d), eFlash(%d), eSensorMode(%d), "
                "sensor_dev(%d), camera_mode(%d), tsf_en(%d), eLV(%d),"
                "avgyvalue(%d)",
                e_stage, fwra_input.AE_force_lock, fwra_input.is_flash,
                fwra_input.SensorMode, fwra_input.sensor_dev,
                fwra_input.camera_mode, fwra_input.tsf_en,
                fwra_input.ATMs_index, fwra_input.AVGY);
    {
      ISPHAL_CAM_ULOG_TAGLIFE_CUSTGUARD(NSCam::Utils::ULog::MOD_HALISP_REQUEST,
                                        "fwAlgocalculateRA", 1000, 2000,
                                        "HalISP_LSC", IS_BUILD_USER);

      isp_fwra_out raOutput =
          pIspLscMgr->fwAlgocalculateRA(fwra_input, ctrl, e_stage);
      ctrl->lsc_ra = raOutput.sw_ra_val;
      p_regs->LSC_RATIO.bits.LSC_RA00 = raOutput.hw_ra_val;
    }

    HW_DBType hw_lsc_db = {};
    err = _provider->readData<IspGroupType_LSC, HW_DBType>(&hw_lsc_db, e_stage,
                                                           sub_gid, ctrl);
    const HW_DBType* _db_data = static_cast<const HW_DBType*>(&hw_lsc_db);
    SET_REG_FROM_DB_PTR(LSC_DITHER, _db_data, LSC_DITHER_STR);
    SET_REG_FROM_DB_PTR(LSC_DITHER, _db_data, LSC_DITHER_EN);

    // TODO(MTK): enable temporal smooth by tuning
    if (m_tsf_mv_en) {
      // P2 Streaming: Integrate mv for next temporal smooth
      if (e_stage == NSIspTuning::IDXCACHE_STAGE_P1) {
         TsfTPSM::GyroMVInput gyro_mv_input = {
           .is_valid = ctrl->base->isGyroMvValid,
           .mv_w = ctrl->base->mvWidth,
           .mv_h = ctrl->base->mvHeight,
           .img_w = ctrl->base->mvImgWidth,
           .img_h = ctrl->base->mvImgHeight,
           .va = reinterpret_cast<uint32_t*>(
                ctrl->base->sensor_gyro_status.getVa())
         };
         m_tsf_util->IntegrateGyroMV(gyro_mv_input);

         if (m_draw_tsf_mv_en) {
           m_tsf_util->GetNmlMvSum(ctrl->base->tsf_mv_sum_x,
                                 ctrl->base->tsf_mv_sum_y);
         }
      }
    }

    // reproduce p1 setting for reprocessing flow
    if (e_stage == NSIspTuning::IDXCACHE_STAGE_P1) {
      if (ctrl->base->is_camsys_reprocess == true) {
        ILscTable::Config rCfg;

        uint8_t* shading_table = const_cast<uint8_t*>(ctrl->base_shading_table);

        ::memcpy(&rCfg, shading_table, sizeof(ILscTable::Config));

        unsigned int u4XNum = rCfg.rCfgBlk.i4BlkX;
        unsigned int u4YNum = rCfg.rCfgBlk.i4BlkY;

        // sw_param
        p_param->x_blk_num = u4XNum;
        p_param->y_blk_num = u4YNum;
        p_param->x_size = u4XNum * 4 * 4 * 8;
        p_param->y_size = u4YNum;
        p_param->stride = u4XNum * 4 * 4 * 8;

        ::memcpy(pTable,
                 reinterpret_cast<uint32_t*>(shading_table +
                                             sizeof(ILscTable::Config) +
                                             sizeof(ILscTable::RsvdData)),
                 MTK_CAM_LSCI_TABLE_SIZE);
      }
      if (!ctrl->base->mock_camsys) {
        if (lscEn.LSC_EN_TBL[LSC_EN_REV_VRA]) {
          isp_tsfplus_Param tsfExtendPara = {};
          _provider->readData<IspGroupType_LSC_TSFEXTBL,
                              IspGroupType_LSC_TSFEXTBL::DBType>(
              &tsfExtendPara, rMappingInfo, e_stage);
          isp_lscpara_Param lscPara = {};
          _provider->readData<IspGroupType_LSC_PARARESERVE,
                              IspGroupType_LSC_PARARESERVE::DBType>(
              &lscPara, rMappingInfo, e_stage);
          isp_tsfparatbl_Param tsfPara = {};
          _provider
              ->readData<IspGroupType_TSF_PARA, IspGroupType_TSF_PARA::DBType>(
                  &tsfPara, rMappingInfo, e_stage);
          {
            ISPHAL_CAM_ULOG_TAGLIFE_CUSTGUARD(
                NSCam::Utils::ULog::MOD_HALISP_REQUEST, "fwAlgocalculateLSC",
                1000, 2000, "HalISP_LSC", IS_BUILD_USER);
            CALC_ISP_SHADING_TABLE_INPUT_T input = {ctrl,
                                                    tsfExtendPara,
                                                    lscEn,
                                                    lscPara,
                                                    tsfPara,
                                                    pTable,
                                                    p_param->x_blk_num,
                                                    p_param->y_blk_num,
                                                    e_stage,
                                                    0,
                                                    nullptr,
                                                    {},
                                                    nullptr};

            HAL_LLD2_IF(
                isp_perframe_log,
                "stage(%d), TSF_PARA_EX[0~5](%d)(%d)(%d)(%d)(%d)(%d)", e_stage,
                tsfExtendPara.TSF_PARA_EX[0], tsfExtendPara.TSF_PARA_EX[1],
                tsfExtendPara.TSF_PARA_EX[2], tsfExtendPara.TSF_PARA_EX[3],
                tsfExtendPara.TSF_PARA_EX[4], tsfExtendPara.TSF_PARA_EX[5]);
            m_lockLsc =
                mtk::isphal::GET_PROP("vendor.debug.lsc_mgr.lock", m_lockLsc);
            if (m_lockLsc) {
              HAL_LLD1("Lock Lsc, fix table");
            } else {
              pIspLscMgr->updateTable(input);
            }
          }
        }
      }
      dumpTuningBuf(tuning_buf, ctrl);
    }

    /*******************************************************************
     *  Tsf P2 - Start
     *******************************************************************/
    if (e_stage == NSIspTuning::IDXCACHE_STAGE_P2) {
      if (!ctrl->base_imgsys->mock_imgsys) {
        /*+++++++++++++++++++ Read DB +++++++++++++++++*/
        isp_tsfplus_Param tsfExtendPara = {};
        _provider->readData<IspGroupType_LSC_TSFEXTBL,
                            IspGroupType_LSC_TSFEXTBL::DBType>(
            &tsfExtendPara, rMappingInfo, e_stage);
        isp_lscpara_Param lscPara = {};
        _provider->readData<IspGroupType_LSC_PARARESERVE,
                            IspGroupType_LSC_PARARESERVE::DBType>(
            &lscPara, rMappingInfo, e_stage);
        isp_tsfparatbl_Param tsfPara = {};
        _provider
            ->readData<IspGroupType_TSF_PARA, IspGroupType_TSF_PARA::DBType>(
                &tsfPara, rMappingInfo, e_stage);

        {
          ISPHAL_CAM_ULOG_TAGLIFE_CUSTGUARD(
              NSCam::Utils::ULog::MOD_HALISP_REQUEST, "fwAlgocalculateLSC",
              1000, 4000, "HalISP_LSC", IS_BUILD_USER);
          m_lockLsc = mtk::isphal::GET_PROP(
              "vendor.debug.lsc_mgr.lock", m_lockLsc);
          SW_TOP_CONTROL_DATA_FW_TSF topControlTSF = {};
          _provider->readDataForFeature(
              reinterpret_cast<void*>(&topControlTSF),
              sizeof(SW_TOP_CONTROL_DATA_FW_TSF),
              NSIspTuning::F_SW_TOP_DB_MODULE_fw_tsf,
              ctrl->base_imgsys->rMapping_Info_with_sys_info.mapping_info);
          HAL_LLD2_IF(
              debug_flag & MTK_ISP_PERFRAME_LOG, "F_SW_TOP_DB_num(%d), val(%d)",
              NSIspTuning::F_SW_TOP_DB_MODULE_fw_tsf,
              topControlTSF.FW_TSF_CORE);

          bool wPathLsc = ctrl->base_imgsys->RgbwModeInfo.rgbwMode &&
                          ctrl->base_imgsys->RgbwModeInfo.fgWpath;
          uint8_t* tsfso_r1 = nullptr;
          uint8_t* tsf_prior2_gain = nullptr;
          TemporalSmoothInfo temp_smooth_info = {};

          if (!m_lockLsc && ctrl->base_3a->lsc_info.tsfOnOff &&
              !wPathLsc && topControlTSF.FW_TSF_CORE && ctrl->base_imgsys->
              rMapping_Info_with_sys_info.mapping_info.eAction ==
                                                   EAction_Capture) {
            tsfso_r1 = m_tsfso_r1.data();
            tsf_prior2_gain = m_tsf_prior2_gain.data();

            SepTsfsoInOut in_out = {
              .log_en = static_cast<bool>(isp_perframe_log),
              .p_tsfso_buf = reinterpret_cast<
                    const uint8_t*>(ctrl->base_tsfso),
              .out_tsfso_r1.ptr = m_tsfso_r1.data(),
              .out_tsfso_r1.size = TSFSO_R1_SIZE,
              .out_tsfso_r2.ptr = m_tsfso_r2.data(),
              .out_tsfso_r2.size = TSFSO_R2_SIZE
            };
            m_lsc_asst->SeparateTsfso(in_out);

            // SW TSFS
            auto p_ai_cap_tsf = reinterpret_cast<
                const isphal::AiCaptureTsfInfo*>(ctrl->pAiTsfInput);
            TSFS_EXIF_DATA* p_tsfs_exif = nullptr;
            if (p_ai_cap_tsf) {
              if (p_ai_cap_tsf->pTsfsExifData) {
                // Exif from SW TSFS algo
                p_tsfs_exif = reinterpret_cast<TSFS_EXIF_DATA*>(
                    GET_SW_TAG_POINTER(TSFS,
                                       sizeof(TSFS_EXIF_DATA),
                                       ctrl->pIspSwTags));
                if (p_tsfs_exif) {
                  TSFS_EXIF_DATA* pTsfsExifData =
                      reinterpret_cast<TSFS_EXIF_DATA*>(
                      p_ai_cap_tsf->pTsfsExifData);
                  void* dst =
                      memcpy(p_tsfs_exif,
                             pTsfsExifData, sizeof(TSFS_EXIF_DATA));
                }
              }
            }

            uint32_t bit_depth = ctrl->tsfs_bit_depth > 0 ?
                                 ctrl->tsfs_bit_depth : TSFS_BIT_DEPTH;

            /*+++++++++++++++++++ Re-calculate TSF +++++++++++++++++*/
            LSC_ONESHOT_INFO_T oneShotInfo = {
                .mapping_info = ctrl->base_imgsys->
                    rMapping_Info_with_sys_info.mapping_info,
                .bitDepth = bit_depth,
                .fgfdEnable = ctrl->base->fgFDEnable,
                .m_faceNum = static_cast<uint32_t>(ctrl->base->rFdInfo.FaceNum),
                .pfaces = nullptr,
                .m_faceRect = {},
                .out_tsfso_r1 = in_out.out_tsfso_r1,
                .out_tsfso_r2 = in_out.out_tsfso_r2,
                .rTsf3AInfo = {}};
            memcpy(oneShotInfo.m_faceRect, ctrl->base->rFdInfo.rect,
                   sizeof(oneShotInfo.m_faceRect));
            oneShotInfo.rTsf3AInfo.m_u4CCT = ctrl->base->awb_info.cct;
            oneShotInfo.rTsf3AInfo.m_i4LV =
                ctrl->base->ae_info.isp_data.i4RealLightValue_x10;
            oneShotInfo.rTsf3AInfo.m_RGAIN = ctrl->base->awb_info.pgn.i4R;
            oneShotInfo.rTsf3AInfo.m_BGAIN = ctrl->base->awb_info.pgn.i4B;
            oneShotInfo.rTsf3AInfo.m_GGAIN = ctrl->base->awb_info.pgn.i4G;
            oneShotInfo.rTsf3AInfo.m_isAeLock =
                ctrl->base->ae_info.isp_data.bAELock;
            oneShotInfo.rTsf3AInfo.m_isAwbLock = ctrl->base->awb_info.awb_lock;
            oneShotInfo.rTsf3AInfo.m_orient =
                ctrl->base_3a->lsc_info.orientation;

            auto pLsc = ILscMgr::createInstance(BaseClass::getSensorIdx(),
                                                isphal::kLSC_AICAPTURE);
            uint8_t* shading_table = const_cast<uint8_t*>(
                ctrl->base_shading_table + sizeof(ILscTable::Config) +
                sizeof(ILscTable::RsvdData));
            HAL_LLD1("one shot lsc table input(%d)(%d)(%d)(%d)(%d), "
                     "bitDepth(%u) pAiTsfs(%p) pTsfsExif(%p)",
                     shading_table[0], shading_table[1], shading_table[2],
                     shading_table[3], shading_table[4],
                     bit_depth, p_ai_cap_tsf, p_tsfs_exif);
            bool ret = pLsc->oneShotLsc(oneShotInfo,
                             tsf_prior2_gain,
                             reinterpret_cast<uint32_t*>(shading_table),
                             ctrl->pShadingDbgInfo);
            HAL_LLD1("one shot lsc table result(%d)(%d)(%d)(%d)(%d) ret(%d)",
                     shading_table[0], shading_table[1], shading_table[2],
                     shading_table[3], shading_table[4], ret);

            /*+++++++++++++++++++ P2 Temporal Smooth Info +++++++++++++++++*/
            // TODO(MTK): enable temporal smooth by tuning
            if (m_tsf_mv_en) {
              // P2 Capture: Gat last capture info to do temporal smooth
              temp_smooth_info = m_tsf_util->GetTempSmoothInfoAndReset();

              // P2 Capture: Set current capture info for next temporal smooth
              TsfTPSM::CapInfoInput cap_info_in = {
                .p_shading_table = pTable,
                .p_tsfso = in_out.out_tsfso_r1.ptr,
                .tsfso_size = in_out.out_tsfso_r1.size,
                .frame_num = (int32_t)ctrl->base->u8Id,
              };
              m_tsf_util->SetCapInfo(cap_info_in);
            }
          }
          /*---------------------- P2 Capture End ----------------------*/

          CALC_ISP_SHADING_TABLE_INPUT_T input = {ctrl,
                                                  tsfExtendPara,
                                                  lscEn,
                                                  lscPara,
                                                  tsfPara,
                                                  pTable,
                                                  p_param->x_blk_num,
                                                  p_param->y_blk_num,
                                                  e_stage,
                                                  topControlTSF.FW_TSF,
                                                  tsfso_r1,
                                                  temp_smooth_info,
                                                  tsf_prior2_gain};
          HAL_LLD2_IF(
              isp_perframe_log,
              "stage(%d), TSF_PARA_EX[0~5](%d)(%d)(%d)(%d)(%d)(%d)", e_stage,
              tsfExtendPara.TSF_PARA_EX[0], tsfExtendPara.TSF_PARA_EX[1],
              tsfExtendPara.TSF_PARA_EX[2], tsfExtendPara.TSF_PARA_EX[3],
              tsfExtendPara.TSF_PARA_EX[4], tsfExtendPara.TSF_PARA_EX[5]);

          /*+++++++++++++++++++ Re-calculate TSF(Plus) +++++++++++++++++*/
          if (m_lockLsc) {
            HAL_LLD1("Lock Lsc, fix table");
          } else {
            pIspLscMgr->updateTable(input);
          }
        }

        /*+++++++++++++++++++ Prepare param for metabuffer +++++++++++++++++*/
        ILscTable::Config rCfg;
        uint8_t* shading_table = const_cast<uint8_t*>(ctrl->base_shading_table);

        ::memcpy(&rCfg, shading_table, sizeof(ILscTable::Config));

        unsigned int u4XNum = rCfg.rCfgBlk.i4BlkX;
        unsigned int u4YNum = rCfg.rCfgBlk.i4BlkY;

        // sw_param
        p_param->x_blk_num = u4XNum;
        p_param->y_blk_num = u4YNum;
        p_param->x_size = u4XNum * 4 * 4 * 8;
        p_param->y_size = u4YNum;
        p_param->stride = u4XNum * 4 * 4 * 8;
        if (m_lockLsc) {
          ::memcpy(pTable,
                   reinterpret_cast<uint32_t*>(shading_table +
                                               sizeof(ILscTable::Config) +
                                               sizeof(ILscTable::RsvdData)),
                   MTK_CAM_LSCI_TABLE_SIZE);
        }
        dumpTuningBuf(tuning_buf, ctrl);
      } else {
        // sw_param
        p_param->x_blk_num = 16;
        p_param->y_blk_num = 16;
        p_param->x_size = 16 * 4 * 4 * 8;
        p_param->y_size = 16;
        p_param->stride = 16 * 4 * 4 * 8;
        ::memcpy(pTable, default_lsci_table, MTK_CAM_LSCI_TABLE_SIZE);
      }
    }
    /*******************************************************************
     *  Tsf P2 - End
     *******************************************************************/

    __u8* tuning_lsci_table = pTable;
    HAL_LLD2_IF(isp_perframe_log,
                "HWRA: LSC_RA00(%d), SWRA: lsc_ra(%d), "
                "x_blk_num(%d), y_blk_num(%d), "
                "tuning_lsci_table[0](%x), tuning_lsci_table[1](%x), "
                "tuning_lsci_table[2](%x), tuning_lsci_table[3](%x), "
                "tuning_lsci_table[4](%x)",
                p_regs->LSC_RATIO.bits.LSC_RA00, ctrl->lsc_ra,
                p_param->x_blk_num, p_param->y_blk_num,
                *(tuning_lsci_table + 0), *(tuning_lsci_table + 1),
                *(tuning_lsci_table + 2), *(tuning_lsci_table + 3),
                *(tuning_lsci_table + 4));
  }

  return 0;
}

template <class T>
int HwBlockLSC<T>::dumpTuningBuf(TuningBuffer* tuning_buf,
                                 v1_0::IspBlockControl* ctrl) {
  bool debug_flag = BaseClass::getDebugFlag();
  // decide stage
  constexpr const NSIspTuning::IDXCACHE_STAGE e_stage =
      isBelongedToPass1() ? NSIspTuning::IDXCACHE_STAGE_P1
                          : NSIspTuning::IDXCACHE_STAGE_P2;

  // decide sub group ID
  constexpr const GroupType::SubGroupId sub_gid = getSubGroupId();

  RegType* p_regs = BaseClass::getRegisters(tuning_buf, ctrl);
  ParamType* p_param = BaseClass::getParam(tuning_buf, ctrl);
  auto pTable = (e_stage == NSIspTuning::IDXCACHE_STAGE_P1)
                    ? reinterpret_cast<mtk_cam_uapi_meta_raw_stats_cfg*>(
                          tuning_buf->getData())
                          ->prot.lsc_param.table
                    : reinterpret_cast<uint8_t*>(ctrl->meta_va) +
                          reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
                              tuning_buf->getData())
                              ->lsc_param.lsci_buf.offset;
  INdd* ndd = INdd::getInstance();
#if 0  // TODO(MTK): re-enable when p1 use dynamic meta
  if (e_stage == NSIspTuning::IDXCACHE_STAGE_P1) {
    if (ndd && ndd->is_enable_ndd()) {
      // dump lsc buffer
      NSCam::TuningUtils::eModule e_dump_module =
          NSCam::TuningUtils::eModule::kLSC;
      int dumpSize = sizeof(ILscTable::Config) + sizeof(ILscTable::RsvdData) +
                     MTK_IMG_LSCI_TABLE_SIZE;

      vector<uint8_t> nddTbl;
      nddTbl.resize(dumpSize);
      ILscTable::Config cfg =
          makeConfig(ctrl->base->rCropRzInfo.sTGout.width(),
                     ctrl->base->rCropRzInfo.sTGout.height(),
                     p_param->x_blk_num + 1, p_param->y_blk_num + 1);
      ILscTable::RsvdData rsv(ctrl->lsc_ra);
      ::memcpy(nddTbl.data(), &cfg, sizeof(ILscTable::Config));
      ::memcpy(nddTbl.data() + sizeof(ILscTable::Config), &rsv,
               sizeof(ILscTable::RsvdData));
      ::memcpy(nddTbl.data() + sizeof(ILscTable::Config) +
                   sizeof(ILscTable::RsvdData),
               pTable, MTK_IMG_LSCI_TABLE_SIZE);
      ndd->submit_request(ctrl->base->rNdd_info.ndd_category, e_dump_module,
                          ctrl->base->rNdd_info.ndd_data, nddTbl.data(),
                          dumpSize);
    }
  }
#endif
  if (e_stage == NSIspTuning::IDXCACHE_STAGE_P2 &&
      sub_gid == GroupType::SubGroupId_T1) {
    auto odt =
        NSCam::TuningUtils::IOdtUtils::getInstance(BaseClass::getSensorIdx());
    if (odt && odt->is_enable()) {
      // input
      int32_t stage =
          ctrl->base_imgsys->rMapping_Info_with_sys_info.mapping_info.eStage;
      int32_t layer = ctrl->base_imgsys->rNdd_info.ndd_data.layer;
      uint32_t action =
          ctrl->base_imgsys->rMapping_Info_with_sys_info.mapping_info.eAction;
      const uint32_t index = ctrl->base->multi_frame_bss_index;
      // output
      NSCam::TuningUtils::mtk_tuning_cfg_info lsciFileCfg = {};

      NSCam::TuningUtils::eModule e_dump_module = eModule::kLSC;
      lsciFileCfg =
          odt->get_cfg_info(e_dump_module, stage, index, layer, action);
      HAL_LLD2_IF(debug_flag & MTK_ISP_PERFRAME_LOG,
                  "lsci ODT: size(%d), ptr(%p)", MTK_IMG_LSCI_TABLE_SIZE,
                  pTable);
      mtk::isphal::readODT(lsciFileCfg, MTK_IMG_LSCI_TABLE_SIZE,
                           static_cast<void*>(pTable),
                           offsetof(ILscTable::lscDumpFormat, table));
    }
    if (ndd && ndd->is_enable_ndd()) {
      uint8_t* shading_table = const_cast<uint8_t*>(ctrl->base_shading_table);
      ILscTable::Config cfg =
          makeConfig(ctrl->base_imgsys->rCropRzInfo.imgsys_in_size.width(),
                     ctrl->base_imgsys->rCropRzInfo.imgsys_in_size.height(),
                     p_param->x_blk_num + 1, p_param->y_blk_num + 1);
      ::memcpy(shading_table, &cfg, sizeof(ILscTable::Config));
      // dump lsc buffer
      NSCam::TuningUtils::eModule e_dump_module =
          NSCam::TuningUtils::eModule::kLSC;
      int dumpSize = sizeof(ILscTable::Config) + sizeof(ILscTable::RsvdData) +
                     MTK_IMG_LSCI_TABLE_SIZE;
      ::memcpy(shading_table + sizeof(ILscTable::Config) +
                   sizeof(ILscTable::RsvdData),  // mtk_dip_uapi_lsc_param_prot
               pTable, MTK_IMG_LSCI_TABLE_SIZE);
      ndd->submit_request(ctrl->base_imgsys->rNdd_info.ndd_category,
                          e_dump_module, ctrl->base_imgsys->rNdd_info.ndd_data,
                          shading_table, dumpSize);

      // dump lsc input
      dumpSize = MTK_IMG_LSCI_TABLE_SIZE;
      e_dump_module = NSCam::TuningUtils::eModule::kLSC_IN;
      ndd->submit_request(ctrl->base_imgsys->rNdd_info.ndd_category,
                          e_dump_module, ctrl->base_imgsys->rNdd_info.ndd_data,
                          ctrl->base_shading_table + sizeof(ILscTable::Config) +
                              sizeof(ILscTable::RsvdData),
                          dumpSize);

      // dump tsfso
      dumpSize = MTK_CAM_UAPI_TSFSO_SIZE;
      e_dump_module = NSCam::TuningUtils::eModule::kTSFSO_R1;
      ndd->submit_request(ctrl->base_imgsys->rNdd_info.ndd_category,
                          e_dump_module, ctrl->base_imgsys->rNdd_info.ndd_data,
                          ctrl->base_tsfso, dumpSize);
    }
  }

  return 0;
}

template <class T>
int HwBlockLSC<T>::apply(TuningBuffer* tuning_buf,
                         v1_0::IspBlockControl* ctrl) {
  bool debug_flag = BaseClass::getDebugFlag();

  HAL_LLD2_IF(debug_flag & MTK_ISP_PERFRAME_LOG, "%s",
              BaseClass::getBlockName().c_str());

  RegType* p_regs = BaseClass::getRegisters(tuning_buf, ctrl);
  ParamType* p_param = BaseClass::getParam(tuning_buf, ctrl);

  // check if the function is customized enable or disable
  const bool is_enable = BaseClass::isEnable(ctrl);

  // set enable
  BaseClass::setTopEnable(is_enable, tuning_buf);

  return BaseClass::apply(tuning_buf, ctrl);
}

// realize implementations
#if EN_LSC_R1
template class HwBlockLSC<cam_lsc_r1>;
#endif
#if EN_LSC_R1W
template class HwBlockLSC<cam_lsc_r1w>;
#endif
#if EN_LSC_T1
template class HwBlockLSC<img_lsc_t1>;
#endif
};  // namespace v1_0
};  // namespace isphal
};  // namespace mtk
