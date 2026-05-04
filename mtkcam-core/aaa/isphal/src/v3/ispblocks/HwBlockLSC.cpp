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
#include <ispblocks/HwBlockLSC.h>

#include <ispblocks/HwBlockLSCDefault.h>
#include <isplsc_mgr/isplsc_mgr.h>

#include <TransformTableUtil.h>
#include <lsc/ILscTable.h>

#include <isphalimp/utils/Properties.h>  // mtk::isphal::GET_PROP

#include <isphal/utils/PropertyStrings.h>
#include <mtkcam-interfaces/isphal/Predefines.h>  // ISP_HAL_CC_UNLIKELY, ISP_HAL_CC_LIKELY

#include <isphalimp/utils/ExifSwTag.h>
#include <mtkcam-interfaces/utils/ndd/INdd.h>

#define LOG_TAG "HwBlockLSC"
#include <isphalimp/utils/Log.h>  // MTKISPHAL_LOGE

#include <errno.h>  // EINVAL, ENOTSUP
#include <memory>
#include <string>
#include <vector>

#include "include/LscMgrApiStruct.h"

namespace mtk {
namespace isphal {
namespace v1_0 {

template <class T>
HwBlockLSC<T>::HwBlockLSC(
    const struct mtk::isphal::v1::constructHwBlock& config)
    : BaseClass(config, getSubGroupId()), m_lockLsc(false) {}

template <class T>
int HwBlockLSC<T>::decision(TuningBuffer* tuning_buf,
                            v1_0::IspBlockControl* ctrl) {
  bool debug_flag = BaseClass::getDebugFlag();
  const std::string& myName = BaseClass::getBlockName();

  HAL_LLD2_IF(debug_flag & MTK_ISP_PERFRAME_LOG, "%s", myName.c_str());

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

        CAM_TOP_CONTROL_LOG("LSC_R1",
                            "adb(%d) profile(%d) 3a_shading_enable(%d)",
                            !is_enable_dbg, is_enable_profile, is_eanble_by_3a);
      } else {
        const bool p1_shading_enable = ctrl->base->shd_info.p1_shading_enable;

        if (is_enable_dbg || !is_enable_profile || !p1_shading_enable)
          BaseClass::setEnable(ctrl, false);
        else
          BaseClass::setEnable(ctrl, true);
        IMG_TOP_CONTROL_LOG(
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
      IMG_TOP_CONTROL_LOG(
          "LSC_T1",
          "adb(%d) profile(%d) p1_shading_enable(%d) shading_table_valid(%d)",
          !is_enable_dbg, is_enable_profile, p1_shading_enable,
          shading_table_valid);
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
  const std::string& myName = BaseClass::getBlockName();
  int isp_perframe_log = (debug_flag & MTK_ISP_PERFRAME_LOG);

  HAL_LLD2_IF(isp_perframe_log, "%s", myName.c_str());

  const auto ver = provider->getVersion();
  if (v1::ITuningDataProvider::V0 != ver) {
    HAL_LLE1("TuningDataProvider version is unexpected (v1.%d)", ver);
    return -ENOTSUP;
  }
  // decide stage
  constexpr const NSIspTuning::IDXCACHE_STAGE e_stage =
      isBelongedToPass1() ? NSIspTuning::IDXCACHE_STAGE_P1
                          : NSIspTuning::IDXCACHE_STAGE_P2;

  // decide sub group ID
  constexpr const GroupType::SubGroupId sub_gid = getSubGroupId();

  // get Nvram LSC
  if (BaseClass::isEnable(ctrl)) {
    // cast to version based tuning data provider
    auto _provider = static_cast<TuningProviderType*>(provider);
    RegType* p_regs = BaseClass::getRegisters(tuning_buf);
    ParamType* p_param = BaseClass::getParam(tuning_buf);

    auto pIspLscMgr = IspLscMgr::getInstance(BaseClass::getSensorIdx(),
                                             BaseClass::getUserId());
    auto& rMappingInfo = (e_stage == NSIspTuning::IDXCACHE_STAGE_P1)
                             ? ctrl->base->rMapping_Info
                             : ctrl->base_imgsys->rMapping_Info;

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

    isp_lscpara_Param lscPara = {};
    _provider->readData<IspGroupType_LSC_PARARESERVE,
                        IspGroupType_LSC_PARARESERVE::DBType>(
        &lscPara, rMappingInfo, e_stage);

    isp_tsfparatbl_Param tsfPara = {};
    _provider->readData<IspGroupType_TSF_PARA, IspGroupType_TSF_PARA::DBType>(
        &tsfPara, rMappingInfo, e_stage);

    CAMERA_MODE cameraMode = (rMappingInfo.eAction == EAction_Capture) ?
                                 CamMode_Capture :
                                 CamMode_Streaming;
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
      CAM_ULOG_TAGLIFE_CUSTGUARD(NSCam::Utils::ULog::MOD_HALISP_REQUEST,
                                 "fwAlgocalculateRA", 1000, 2000,
                                 "HalISP_LSC");

      isp_fwra_out raOutput =
          pIspLscMgr->fwAlgocalculateRA(fwra_input, ctrl, e_stage);
      ctrl->lsc_ra = raOutput.sw_ra_val;
      p_regs->LSC_RATIO.bits.LSC_RA00 = raOutput.hw_ra_val;
    }

    isp_tsfparaextbl_Param tsfExtendPara = {};
    _provider->readData<IspGroupType_LSC_TSFEXTBL,
                        IspGroupType_LSC_TSFEXTBL::DBType>(
        &tsfExtendPara, rMappingInfo, e_stage);

    // reproduce p1 setting for reprocessing flow
    if (e_stage == NSIspTuning::IDXCACHE_STAGE_P1 &&
        ctrl->base->is_camsys_reprocess == true) {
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

      ::memcpy(p_param->table,
               reinterpret_cast<uint32_t*>(shading_table +
                                           sizeof(ILscTable::Config) +
                                           sizeof(ILscTable::RsvdData)),
               MTK_CAM_LSCI_TABLE_SIZE);
    }

    if (!ctrl->base_imgsys->mock_imgsys && !ctrl->base->mock_camsys) {
      {
        CAM_ULOG_TAGLIFE_CUSTGUARD(NSCam::Utils::ULog::MOD_HALISP_REQUEST,
                                   "fwAlgocalculateLSC", 1000, 2000,
                                   "HalISP_LSC");
        SW_TOP_CONTROL_DATA_FW_TSF topControlTSF = {};
        if (e_stage == NSIspTuning::IDXCACHE_STAGE_P2 &&
            sub_gid == GroupType::SubGroupId_T1) {
          _provider->readDataForFeature(reinterpret_cast<void*>(&topControlTSF),
                                        sizeof(SW_TOP_CONTROL_DATA_FW_TSF),
                                        NSIspTuning::F_SW_TOP_DB_MODULE_fw_tsf,
                                        ctrl->base_imgsys->rMapping_Info);
          HAL_LLD2_IF(
              debug_flag & MTK_ISP_PERFRAME_LOG, "F_SW_TOP_DB_num(%d), val(%d)",
              NSIspTuning::F_SW_TOP_DB_MODULE_fw_tsf, topControlTSF.FW_TSF);
        }
        CALC_ISP_SHADING_TABLE_INPUT_T input = {ctrl,
                                                tsfExtendPara,
                                                lscEn,
                                                lscPara,
                                                tsfPara,
                                                p_param->table,
                                                p_param->x_blk_num,
                                                p_param->y_blk_num,
                                                e_stage,
                                                topControlTSF.FW_TSF};

        HAL_LLD2_IF(isp_perframe_log,
                    "stage(%d), TSF_PARA_EX[0~5](%d)(%d)(%d)(%d)(%d)(%d)",
                    e_stage, tsfExtendPara.TSF_PARA_EX[0],
                    tsfExtendPara.TSF_PARA_EX[1], tsfExtendPara.TSF_PARA_EX[2],
                    tsfExtendPara.TSF_PARA_EX[3], tsfExtendPara.TSF_PARA_EX[4],
                    tsfExtendPara.TSF_PARA_EX[5]);
        m_lockLsc =
            mtk::isphal::GET_PROP("vendor.debug.lsc_mgr.lock", m_lockLsc);
        if (m_lockLsc) {
          HAL_LLD1("Lock Lsc, fix table");
        } else {
          pIspLscMgr->updateTable(input);
        }
      }
    }

    if (e_stage == NSIspTuning::IDXCACHE_STAGE_P1) {
      dumpTuningBuf(tuning_buf, ctrl);
    }

    // Capture LSC
    if (e_stage == NSIspTuning::IDXCACHE_STAGE_P2 &&
        sub_gid == GroupType::SubGroupId_T1) {
      if (ctrl->base_imgsys->mock_imgsys) {
        // sw_param
        p_param->x_blk_num = 16;
        p_param->y_blk_num = 16;
        p_param->x_size = 16 * 4 * 4 * 8;
        p_param->y_size = 16;
        p_param->stride = 16 * 4 * 4 * 8;
        ::memcpy(p_param->table, default_lsci_table, MTK_CAM_LSCI_TABLE_SIZE);
      } else {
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
          ::memcpy(p_param->table,
                   reinterpret_cast<uint32_t*>(shading_table +
                                               sizeof(ILscTable::Config) +
                                               sizeof(ILscTable::RsvdData)),
                   MTK_CAM_LSCI_TABLE_SIZE);
        }
        dumpTuningBuf(tuning_buf, ctrl);
      }
    }
    __u8* tuning_lsci_table = p_param->table;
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
  // decide stage
  constexpr const NSIspTuning::IDXCACHE_STAGE e_stage =
      isBelongedToPass1() ? NSIspTuning::IDXCACHE_STAGE_P1
                          : NSIspTuning::IDXCACHE_STAGE_P2;

  // decide sub group ID
  constexpr const GroupType::SubGroupId sub_gid = getSubGroupId();

  RegType* p_regs = BaseClass::getRegisters(tuning_buf);
  ParamType* p_param = BaseClass::getParam(tuning_buf);

  INdd* ndd = INdd::getInstance();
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
               p_param->table, MTK_IMG_LSCI_TABLE_SIZE);
      ndd->submit_request(ctrl->base->rNdd_info.ndd_category, e_dump_module,
                          ctrl->base->rNdd_info.ndd_data, nddTbl.data(),
                          dumpSize);
    }
  }
  if (e_stage == NSIspTuning::IDXCACHE_STAGE_P2 &&
      sub_gid == GroupType::SubGroupId_T1) {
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
               p_param->table, MTK_IMG_LSCI_TABLE_SIZE);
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
      dumpSize = TSFSO_R1_SIZE;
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
  const std::string& myName = BaseClass::getBlockName();

  HAL_LLD2_IF(debug_flag & MTK_ISP_PERFRAME_LOG, "%s", myName.c_str());

  RegType* p_regs = BaseClass::getRegisters(tuning_buf);
  ParamType* p_param = BaseClass::getParam(tuning_buf);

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
