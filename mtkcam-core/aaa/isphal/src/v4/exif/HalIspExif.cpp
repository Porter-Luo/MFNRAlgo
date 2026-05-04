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

#define LOG_TAG "halisp-EXIF"

// Utils
#include <isphal/utils/PropertyStrings.h>
#include <isphalimp/utils/Log.h>
#include <isphalimp/utils/Properties.h>  // mtk::isphal::GET_PROP

// Tuning flow controls
#include <module_control.h>
#include <exif/HalIspExif.h>
#include <ispblocks/HwBlocks.h>
#include <tuning/TuningDataProvider.h>

// nvram
#include <camera_custom_isp_nvram.h>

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

// #define offsetof(TYPE, MEMBER) ((size_t) &((TYPE *)0)->MEMBER)
// #define _A_P1(reg)\
//   ((MUINT32)offsetof(cam_reg_t, reg))
// #define _A_P2(reg)\
//   ((MUINT32)offsetof(dip_a_reg_t, reg))
#define ISP_DEBUG_TAG_SIZE (MUINT32) NSIspExifDebug::TagID_Total_Num

#define SET_FACE_IDX_WITH_IMGSYSINFO(TAG, MEMBER) \
  setIspIdx(rTags, NSIspExifDebug::TAG, imgSysInfo->base->rFdInfo.MEMBER);

namespace mtk {
namespace isphal {
namespace v1 {

void HalIspExif::setIspIdx(NSIspExifDebug::IspDebugTag* rTags,
                           int index,
                           int value) {
  if (index >= 0 && index < ISP_DEBUG_TAG_SIZE)
    rTags[index].u4Val = value;
}

bool HalIspExif::getP1ExifSizeInfo(MUINT32& /* u4RegCount */,
                                   MUINT32& /* u4StartRegCount */) {
  //     MUINT32 u4RegCnt_start = (_A_P1(CAMCTL_R1_CAMCTL_EN_CTL) / 4);
  //     MUINT32 u4RegCnt_end = (_A_P1(LSCI_R1_LSCI_CON4) / 4);

  //     u4RegCount = u4RegCnt_end - u4RegCnt_start + 1;
  //     u4StartRegCount = u4RegCnt_start;
  return MTRUE;
}

bool HalIspExif::getP2ExifSizeInfo(MUINT32& /* u4RegCount */,
                                   MUINT32& /* u4StartRegCount */) {
  //     MUINT32 u4RegCnt_start = (_A_P2(DIPCTL_D1A_DIPCTL_START) / 4);
  //     MUINT32 u4RegCnt_end = (_A_P2(SLK_D5A_SLK_SIZE) / 4);

  //     u4RegCount = u4RegCnt_end - u4RegCnt_start + 1;
  //     u4StartRegCount = u4RegCnt_start;
  return MTRUE;
}

void HalIspExif::getCamSysDebugInfo(
    size_t sensor_idx, size_t /* sensor_dev_id */, uint64_t /* user_id */,
    mtk::isphal::v1_0::IspBlockControl* camSysInfo,
    mtk::isphal::v1_0::ReturnParamP1* result_P1) {
  AAA_DEBUG_INFO2_T& rDbgIspInfo =
    camSysInfo->base->RgbwModeInfo.fgWpath?
      *reinterpret_cast<AAA_DEBUG_INFO2_T*>(result_P1->exif_wPath.data.data()) :
      *reinterpret_cast<AAA_DEBUG_INFO2_T*>(result_P1->exif.data.data());
  ////////////////////////////////////////////////////////////////////////////
  //  (1) Header.
  ////////////////////////////////////////////////////////////////////////////
  rDbgIspInfo.rISPDebugInfo.hdr = g_rIspExifDebugInfoHdr;
  ////////////////////////////////////////////////////////////////////////////
  //  (2) Body.
  ////////////////////////////////////////////////////////////////////////////
  NSIspExifDebug::IspDebugTag* rTags =
      &rDbgIspInfo.rISPDebugInfo.debugInfo.tags[0];

  // ISP debug tag version
  setIspIdx(rTags, NSIspExifDebug::IspTagVersion,
            NSIspExifDebug::IspDebugTagVersion);

  setIspIdx(rTags, NSIspExifDebug::M_P1_Feature,
            camSysInfo->base->
              rMapping_Info_with_sys_info.mapping_info.eFeature);
  setIspIdx(rTags, NSIspExifDebug::M_P1_SensorMode,
            camSysInfo->base->
              rMapping_Info_with_sys_info.mapping_info.eSensorMode);
  setIspIdx(rTags, NSIspExifDebug::M_P1_SensorFeature,
            camSysInfo->base->
              rMapping_Info_with_sys_info.mapping_info.eSensorFeature);
  setIspIdx(rTags, NSIspExifDebug::M_P1_TargetSize,
            camSysInfo->base->
              rMapping_Info_with_sys_info.mapping_info.eYUVSize);
  setIspIdx(rTags, NSIspExifDebug::M_P1_Flash,
            camSysInfo->base->
              rMapping_Info_with_sys_info.mapping_info.eFlash);
  setIspIdx(rTags, NSIspExifDebug::M_P1_APP,
            camSysInfo->base->
              rMapping_Info_with_sys_info.mapping_info.eApp);

#ifdef NVRAM_ISP_REGS_FACEDETECTION_GROUP_NUM
  setIspIdx(rTags, NSIspExifDebug::M_P1_FaceDetection,
            camSysInfo->base->
              rMapping_Info_with_sys_info.mapping_info.eFaceDetection[0]);
#else
  setIspIdx(rTags, NSIspExifDebug::M_P1_FaceDetection,
            camSysInfo->base->
              rMapping_Info_with_sys_info.mapping_info.eFaceDetection);
#endif

  setIspIdx(rTags, NSIspExifDebug::M_P1_Custom_00,
            camSysInfo->base->
              rMapping_Info_with_sys_info.mapping_info.eCustom);
  setIspIdx(rTags, NSIspExifDebug::M_P1_ZoomIdx,
            camSysInfo->base->
              rMapping_Info_with_sys_info.mapping_info.eZoom[0]);
  setIspIdx(rTags, NSIspExifDebug::M_P1_LV_Idx,
            camSysInfo->base->
              rMapping_Info_with_sys_info.mapping_info.eLV[0]);
  setIspIdx(rTags, NSIspExifDebug::M_P1_CT_Idx,
            camSysInfo->base->
              rMapping_Info_with_sys_info.mapping_info.eCT[0]);

  // RAWIspCamInfo
  setIspIdx(rTags, NSIspExifDebug::UPPER_CT_IDX_P1,
    camSysInfo->base->int_sys_info.idx_ct_u[0]);
  setIspIdx(rTags, NSIspExifDebug::LOWER_CT_IDX_P1,
    camSysInfo->base->int_sys_info.idx_ct_l[0]);
  setIspIdx(rTags, NSIspExifDebug::UPPER_LV_IDX_P1,
    camSysInfo->base->int_sys_info.idx_lv_u[0]);
  setIspIdx(rTags, NSIspExifDebug::LOWER_LV_IDX_P1,
    camSysInfo->base->int_sys_info.idx_lv_l[0]);
  setIspIdx(rTags, NSIspExifDebug::ZoomRatio_x100_P1,
            camSysInfo->base->i4ZoomRatio_x100);

  // Adb control Interp
  setIspIdx(rTags, NSIspExifDebug::Adb_Interp,
            mtk::isphal::GET_PROP("vendor.dataprovider.interpolation.enable",
                                  0));

  // Only P1 paramctrl info  RawAB TG Size
  setIspIdx(rTags, NSIspExifDebug::SensorIdx, sensor_idx);

  // AE Info
  setIspIdx(rTags, NSIspExifDebug::ISP_AE_EXP_NE_MODE,
      camSysInfo->base->ae_info.exp_table.table[AE_EXP_MODE_NE_T].mode);
  setIspIdx(rTags, NSIspExifDebug::ISP_AE_EXP_NE_ISP_GAIN,
      camSysInfo->base->ae_info.exp_table.table[AE_EXP_MODE_NE_T].isp_gain);
  setIspIdx(rTags, NSIspExifDebug::ISP_AE_EXP_NE_AFE_GAIN,
      camSysInfo->base->ae_info.exp_table.table[AE_EXP_MODE_NE_T].afe_gain);
  setIspIdx(rTags, NSIspExifDebug::ISP_AE_EXP_NE_ISO,
      camSysInfo->base->ae_info.exp_table.table[AE_EXP_MODE_NE_T].iso);
  setIspIdx(rTags, NSIspExifDebug::ISP_AE_EXP_NE_EXPOSURE_NS,
      camSysInfo->base->ae_info.exp_table.table[AE_EXP_MODE_NE_T].exposure_ns);
  setIspIdx(rTags, NSIspExifDebug::ISP_AE_EXP_NE_CG_GAIN,
      camSysInfo->base->ae_info.calc_table.table[AE_EXP_MODE_NE_T].dcg_gain);

  setIspIdx(rTags, NSIspExifDebug::ISP_AE_EXP_ME_MODE,
      camSysInfo->base->ae_info.exp_table.table[AE_EXP_MODE_ME_T].mode);
  setIspIdx(rTags, NSIspExifDebug::ISP_AE_EXP_ME_ISP_GAIN,
      camSysInfo->base->ae_info.exp_table.table[AE_EXP_MODE_ME_T].isp_gain);
  setIspIdx(rTags, NSIspExifDebug::ISP_AE_EXP_ME_AFE_GAIN,
      camSysInfo->base->ae_info.exp_table.table[AE_EXP_MODE_ME_T].afe_gain);
  setIspIdx(rTags, NSIspExifDebug::ISP_AE_EXP_ME_ISO,
      camSysInfo->base->ae_info.exp_table.table[AE_EXP_MODE_ME_T].iso);
  setIspIdx(rTags, NSIspExifDebug::ISP_AE_EXP_ME_EXPOSURE_NS,
      camSysInfo->base->ae_info.exp_table.table[AE_EXP_MODE_ME_T].exposure_ns);
  setIspIdx(rTags, NSIspExifDebug::ISP_AE_EXP_ME_CG_GAIN,
      camSysInfo->base->ae_info.calc_table.table[AE_EXP_MODE_ME_T].dcg_gain);

  setIspIdx(rTags, NSIspExifDebug::ISP_AE_EXP_SE_MODE,
      camSysInfo->base->ae_info.exp_table.table[AE_EXP_MODE_SE_T].mode);
  setIspIdx(rTags, NSIspExifDebug::ISP_AE_EXP_SE_ISP_GAIN,
      camSysInfo->base->ae_info.exp_table.table[AE_EXP_MODE_SE_T].isp_gain);
  setIspIdx(rTags, NSIspExifDebug::ISP_AE_EXP_SE_AFE_GAIN,
      camSysInfo->base->ae_info.exp_table.table[AE_EXP_MODE_SE_T].afe_gain);
  setIspIdx(rTags, NSIspExifDebug::ISP_AE_EXP_SE_ISO,
      camSysInfo->base->ae_info.exp_table.table[AE_EXP_MODE_SE_T].iso);
  setIspIdx(rTags, NSIspExifDebug::ISP_AE_EXP_SE_EXPOSURE_NS,
      camSysInfo->base->ae_info.exp_table.table[AE_EXP_MODE_SE_T].exposure_ns);
  setIspIdx(rTags, NSIspExifDebug::ISP_AE_EXP_SE_CG_GAIN,
      camSysInfo->base->ae_info.calc_table.table[AE_EXP_MODE_SE_T].dcg_gain);

  setIspIdx(rTags, NSIspExifDebug::ISP_AE_CAL_NE_MODE,
      camSysInfo->base->ae_info.calc_table.table[AE_EXP_MODE_NE_T].mode);
  setIspIdx(rTags, NSIspExifDebug::ISP_AE_CAL_NE_RATIO,
      camSysInfo->base->ae_info.calc_table.table[AE_EXP_MODE_NE_T].ratio);
  setIspIdx(rTags, NSIspExifDebug::ISP_AE_CAL_ME_MODE,
      camSysInfo->base->ae_info.calc_table.table[AE_EXP_MODE_ME_T].mode);
  setIspIdx(rTags, NSIspExifDebug::ISP_AE_CAL_ME_RATIO,
      camSysInfo->base->ae_info.calc_table.table[AE_EXP_MODE_ME_T].ratio);

  setIspIdx(rTags, NSIspExifDebug::ISP_AE_CAL_FULL_RATIO,
      camSysInfo->base->ae_info.calc_table.full_ratio);

  setIspIdx(rTags, NSIspExifDebug::ISP_FUS_EFFECTIVE_NUM,
      camSysInfo->base->hwhdr_info.i4fus_num);
  setIspIdx(rTags, NSIspExifDebug::SENSOR_SUPPORT_EXP_NUM,
      camSysInfo->base->hwhdr_info.u4support_exp_num);
  setIspIdx(rTags, NSIspExifDebug::AE_INFO_LV_x10_P1,
      camSysInfo->base->ae_info.isp_data.i4RealLightValue_x10);
  setIspIdx(rTags, NSIspExifDebug::CamsysFrameID, camSysInfo->base->u8Id);

  setIspIdx(rTags, NSIspExifDebug::P1_TNCSYO_STT_REQ_NUM,
            camSysInfo->base->fw_me_tcy_info.stt_req_id);

  // AWB Info
  setIspIdx(rTags, NSIspExifDebug::AWB_INFO_GAIN_R,
            camSysInfo->base->awb_info.rpg.i4R);
  setIspIdx(rTags, NSIspExifDebug::AWB_INFO_GAIN_G,
            camSysInfo->base->awb_info.rpg.i4G);
  setIspIdx(rTags, NSIspExifDebug::AWB_INFO_GAIN_B,
            camSysInfo->base->awb_info.rpg.i4B);
  setIspIdx(rTags, NSIspExifDebug::AWB_INFO_CT,
            camSysInfo->base->awb_info.cct);

  ////////////////////////////////////////////////////////////////////////////
  if (camSysInfo->all_result_status[IDXCACHE_VALTYPE_LOWERLV] == true) {
    setIspIdx(rTags, NSIspExifDebug::IDX_CCM_P1_LOWER_LV,
              camSysInfo->all_result[IDXCACHE_VALTYPE_LOWERLV]
                  ->idxBase[EModuleDB_FW_CCM]);
  }

  if (camSysInfo->all_result_status[IDXCACHE_VALTYPE_UPPERLV] == true) {
    setIspIdx(rTags, NSIspExifDebug::IDX_CCM_P1_UPPER_LV,
              camSysInfo->all_result[IDXCACHE_VALTYPE_UPPERLV]
                  ->idxBase[EModuleDB_FW_CCM]);
  }

  if (camSysInfo->all_result_status[IDXCACHE_VALTYPE_CURRENT] == true) {
    setIspIdx(rTags, NSIspExifDebug::IDX_LSC_ZOOM_TBL,
              camSysInfo->all_result[IDXCACHE_VALTYPE_CURRENT]
                  ->idxBase[EModuleDB_LSC_ZOOM_TBL]);
    setIspIdx(rTags, NSIspExifDebug::IDX_TSF_PARA_EX_TBL,
              camSysInfo->all_result[IDXCACHE_VALTYPE_CURRENT]
                  ->idxBase[EModuleDB_TSF_PLUS]);
    setIspIdx(rTags, NSIspExifDebug::IDX_TSF_DATA_TBL,
              camSysInfo->all_result[IDXCACHE_VALTYPE_CURRENT]
                  ->idxBase[EModuleDB_TSF_DATA_TBL]);
    setIspIdx(rTags, NSIspExifDebug::IDX_TSF_PARA_TBL,
              camSysInfo->all_result[IDXCACHE_VALTYPE_CURRENT]
                  ->idxBase[EModuleDB_TSF_PARA_TBL]);
    setIspIdx(rTags, NSIspExifDebug::IDX_LSC_CAP_CT3_TBL,
              camSysInfo->all_result[IDXCACHE_VALTYPE_CURRENT]
                  ->idxBase[EModuleDB_LSC_CAP_CT3_TBL]);
    setIspIdx(rTags, NSIspExifDebug::IDX_LSC_CAP_CT2_TBL,
              camSysInfo->all_result[IDXCACHE_VALTYPE_CURRENT]
                  ->idxBase[EModuleDB_LSC_CAP_CT2_TBL]);
    setIspIdx(rTags, NSIspExifDebug::IDX_LSC_CAP_CT1_TBL,
              camSysInfo->all_result[IDXCACHE_VALTYPE_CURRENT]
                  ->idxBase[EModuleDB_LSC_CAP_CT1_TBL]);
    setIspIdx(rTags, NSIspExifDebug::IDX_LSC_CAP_CT0_TBL,
              camSysInfo->all_result[IDXCACHE_VALTYPE_CURRENT]
                  ->idxBase[EModuleDB_LSC_CAP_CT0_TBL]);
    setIspIdx(rTags, NSIspExifDebug::IDX_LSC_PARA,
              camSysInfo->all_result[IDXCACHE_VALTYPE_CURRENT]
                  ->idxBase[EModuleDB_LSC_PARA]);
    setIspIdx(rTags, NSIspExifDebug::IDX_LSC_EN,
              camSysInfo->all_result[IDXCACHE_VALTYPE_CURRENT]
                  ->idxBase[EModuleDB_LSC_EN]);
    setIspIdx(rTags, NSIspExifDebug::SW_RNR_VST_MODE,
              camSysInfo->all_result[IDXCACHE_VALTYPE_CURRENT]
                  ->idxBase[EModuleDB_FW_RNR_TBL]);
  }

  // SENSOR BIT
  setIspIdx(rTags, NSIspExifDebug::SENSOR_BIT_R1,
            camSysInfo->base->sensor_info.sensor_raw_bit);
  setIspIdx(rTags, NSIspExifDebug::SENSOR_BIT_R2,
            camSysInfo->base->sensor_info.sensor_raw_bit);
  setIspIdx(rTags, NSIspExifDebug::SENSOR_BIT_R3,
            camSysInfo->base->sensor_info.sensor_raw_bit);

  // OP BIT
  setIspIdx(rTags, NSIspExifDebug::SENSOR_OP_BIT_R1,
            camSysInfo->vhdr_instance_info[0].operator_info.operator_bit);
  setIspIdx(rTags, NSIspExifDebug::SENSOR_OP_BIT_R2,
            camSysInfo->vhdr_instance_info[1].operator_info.operator_bit);
  setIspIdx(rTags, NSIspExifDebug::SENSOR_OP_BIT_R3,
            camSysInfo->vhdr_instance_info[2].operator_info.operator_bit);

  // CRM BIT
  setIspIdx(rTags, NSIspExifDebug::CRM_SENSOR_BIT_R1,
            camSysInfo->crm_operator_bit);

  // SENSOR MAX
  setIspIdx(rTags, NSIspExifDebug::SENSOR_MAX_R1,
            camSysInfo->base->sensor_info.saturation_level);
  setIspIdx(rTags, NSIspExifDebug::SENSOR_MAX_R2,
            camSysInfo->base->sensor_info.saturation_level);
  setIspIdx(rTags, NSIspExifDebug::SENSOR_MAX_R3,
            camSysInfo->base->sensor_info.saturation_level);

  // OBC PART
  setIspIdx(rTags, NSIspExifDebug::SW_OBC_R1A_SW_GRAY_SYNC,
            camSysInfo->vhdr_instance_info[0].hwblock_obc_info.sw_gray_sync);
  setIspIdx(rTags, NSIspExifDebug::SW_OBC_R2A_SW_GRAY_SYNC,
            camSysInfo->vhdr_instance_info[1].hwblock_obc_info.sw_gray_sync);
  setIspIdx(rTags, NSIspExifDebug::SW_OBC_R3A_SW_GRAY_SYNC,
            camSysInfo->vhdr_instance_info[2].hwblock_obc_info.sw_gray_sync);

  setIspIdx(rTags, NSIspExifDebug::SW_OBC_SENSOR_MAX_R1,
            camSysInfo->base->sensor_info.saturation_level);
  setIspIdx(rTags, NSIspExifDebug::SW_OBC_SENSOR_MAX_R2,
            camSysInfo->base->sensor_info.saturation_level);
  setIspIdx(rTags, NSIspExifDebug::SW_OBC_SENSOR_MAX_R3,
            camSysInfo->base->sensor_info.saturation_level);

  setIspIdx(rTags, NSIspExifDebug::SW_OBC_PEDESTAL_R1,
            camSysInfo->base->sensor_info.ob_pedestal);
  setIspIdx(rTags, NSIspExifDebug::SW_OBC_PEDESTAL_R2,
            camSysInfo->base->sensor_info.ob_pedestal);
  setIspIdx(rTags, NSIspExifDebug::SW_OBC_PEDESTAL_R3,
            camSysInfo->base->sensor_info.ob_pedestal);

  setIspIdx(rTags, NSIspExifDebug::SW_OBC_SENSOR_BIT_R1,
            camSysInfo->base->sensor_info.sensor_raw_bit);
  setIspIdx(rTags, NSIspExifDebug::SW_OBC_SENSOR_BIT_R2,
            camSysInfo->base->sensor_info.sensor_raw_bit);
  setIspIdx(rTags, NSIspExifDebug::SW_OBC_SENSOR_BIT_R3,
            camSysInfo->base->sensor_info.sensor_raw_bit);

  setIspIdx(rTags, NSIspExifDebug::SW_OBC_OP_BIT_R1,
            camSysInfo->vhdr_instance_info[0].operator_info.operator_bit);
  setIspIdx(rTags, NSIspExifDebug::SW_OBC_OP_BIT_R2,
            camSysInfo->vhdr_instance_info[1].operator_info.operator_bit);
  setIspIdx(rTags, NSIspExifDebug::SW_OBC_OP_BIT_R3,
            camSysInfo->vhdr_instance_info[2].operator_info.operator_bit);

  // intptr_t pP1TuningBuffer = result_P1->tuning_data->p1_meta_buffer.getVa();
  // int u4RegCnt = result_P1->tuning_data->p1_meta_buffer.getBufferSize() / 4;

  setModuleControlExif(rTags, camSysInfo);

  // Since CamSys GGM required
  setIspIdx(rTags, NSIspExifDebug::CONTROL_TONE_MAP_MODE,
            camSysInfo->base->tone_map_mode);

  setIspIdx(rTags, NSIspExifDebug::STANDARD_ENABLE_P1,
            camSysInfo->base->standard_enable);
  setIspIdx(rTags, NSIspExifDebug::AOV_Mode,
            camSysInfo->base->aov_mode);

  setTripodTemporalSmoothExif(rTags, camSysInfo);
}

void HalIspExif::getImgSysDebugInfo(
    size_t /* sensor_idx */, size_t /* sensor_dev_id */, uint64_t /* user_id */,
    mtk::isphal::v1_0::IspBlockControl* imgSysInfo,
    mtk::isphal::v1_0::ReturnParamDip* result_P2) {
  AAA_DEBUG_INFO2_T& rDbgIspInfo =
      *reinterpret_cast<AAA_DEBUG_INFO2_T*>(&(result_P2->exif.data[0]));

  ////////////////////////////////////////////////////////////////////////////
  //  (1) Header.
  ////////////////////////////////////////////////////////////////////////////
  rDbgIspInfo.rISPDebugInfo.hdr = g_rIspExifDebugInfoHdr;

  ////////////////////////////////////////////////////////////////////////////
  //  (2) Body.
  ////////////////////////////////////////////////////////////////////////////
  NSIspExifDebug::IspDebugTag* rTags =
      &rDbgIspInfo.rISPDebugInfo.debugInfo.tags[0];

  // ISP debug tag version
  setIspIdx(rTags, NSIspExifDebug::IspTagVersion,
            NSIspExifDebug::IspDebugTagVersion);
  setIspIdx(rTags, NSIspExifDebug::UniqueKey,
            imgSysInfo->base_imgsys->rNdd_info.ndd_data.timestamp);
  setIspIdx(rTags, NSIspExifDebug::ImgsysFrameID, imgSysInfo->base->u8Id);
  setIspIdx(rTags, NSIspExifDebug::ISP_HQC_ENABLE,
            imgSysInfo->base->is_enable_HQC);
  setIspIdx(rTags, NSIspExifDebug::ISP_HQC_3A_STT_ID,
            imgSysInfo->base->HQC_3A_stt_id);
  setIspIdx(rTags, NSIspExifDebug::ISP_3A_RESULT_ID,
            imgSysInfo->base->ISP_3A_result_id);
  ////////////////////////////////////////////////////////////////////////////
  setIspIdx(rTags, NSIspExifDebug::M_P2_Feature,
            imgSysInfo->base_imgsys->
              rMapping_Info_with_sys_info.mapping_info.eFeature);
  setIspIdx(rTags, NSIspExifDebug::M_P2_SensorMode,
            imgSysInfo->base_imgsys->
              rMapping_Info_with_sys_info.mapping_info.eSensorMode);
  setIspIdx(rTags, NSIspExifDebug::M_P2_SensorFeature,
            imgSysInfo->base_imgsys->
              rMapping_Info_with_sys_info.mapping_info.eSensorFeature);
  setIspIdx(rTags, NSIspExifDebug::M_P2_TargetSize,
            imgSysInfo->base_imgsys->
              rMapping_Info_with_sys_info.mapping_info.eYUVSize);
  setIspIdx(rTags, NSIspExifDebug::M_P2_Flash,
            imgSysInfo->base_imgsys->
              rMapping_Info_with_sys_info.mapping_info.eFlash);
  setIspIdx(rTags, NSIspExifDebug::M_P2_APP,
            imgSysInfo->base_imgsys->
              rMapping_Info_with_sys_info.mapping_info.eApp);

#ifdef NVRAM_ISP_REGS_FACEDETECTION_GROUP_NUM
  setIspIdx(rTags, NSIspExifDebug::M_P2_FaceDetection,
            imgSysInfo->base_imgsys->
              rMapping_Info_with_sys_info.mapping_info.eFaceDetection[0]);
#else
  setIspIdx(rTags, NSIspExifDebug::M_P2_FaceDetection,
            imgSysInfo->base_imgsys->
              rMapping_Info_with_sys_info.mapping_info.eFaceDetection);
#endif

  setIspIdx(rTags, NSIspExifDebug::M_P2_Custom_00,
            imgSysInfo->base_imgsys->
              rMapping_Info_with_sys_info.mapping_info.eCustom);
  setIspIdx(rTags, NSIspExifDebug::M_P2_ZoomIdx,
            imgSysInfo->base_imgsys->
              rMapping_Info_with_sys_info.mapping_info.eZoom[0]);
  setIspIdx(rTags, NSIspExifDebug::M_P2_LV_Idx,
            imgSysInfo->base_imgsys->
              rMapping_Info_with_sys_info.mapping_info.eLV[0]);
  setIspIdx(rTags, NSIspExifDebug::M_P2_CT_Idx,
            imgSysInfo->base_imgsys->
              rMapping_Info_with_sys_info.mapping_info.eCT[0]);

  // CAM_LOGD_IF(m_bDebugEnable & PARAMCTL_LOG_EXIF,"RAWIspCamInfo:");
  setIspIdx(rTags, NSIspExifDebug::UPPER_CT_IDX_P2,
    imgSysInfo->base->int_sys_info.idx_ct_u[0]);
  setIspIdx(rTags, NSIspExifDebug::LOWER_CT_IDX_P2,
    imgSysInfo->base->int_sys_info.idx_ct_l[0]);
  setIspIdx(rTags, NSIspExifDebug::UPPER_LV_IDX_P2,
    imgSysInfo->base->int_sys_info.idx_lv_u[0]);
  setIspIdx(rTags, NSIspExifDebug::LOWER_LV_IDX_P2,
    imgSysInfo->base->int_sys_info.idx_lv_l[0]);
  setIspIdx(rTags, NSIspExifDebug::ZoomRatio_x100_P2,
            imgSysInfo->base->i4ZoomRatio_x100);

  // Size Info
  setIspIdx(rTags, NSIspExifDebug::TG_Size_W,
            imgSysInfo->base->rCropRzInfo.sTGout.width());
  setIspIdx(rTags, NSIspExifDebug::TG_Size_H,
            imgSysInfo->base->rCropRzInfo.sTGout.height());
  setIspIdx(rTags, NSIspExifDebug::DRZS8T_R1_In_Size_W,
            imgSysInfo->base_imgsys->rCropRzInfo.rP1_Crop.size().width());
  setIspIdx(rTags, NSIspExifDebug::DRZS8T_R1_In_Size_H,
            imgSysInfo->base_imgsys->rCropRzInfo.rP1_Crop.size().height());
  setIspIdx(rTags, NSIspExifDebug::DRZS8T_R1_Crop_Ofst_X,
            imgSysInfo->base_imgsys->rCropRzInfo.rP1_Crop.pos().x());
  setIspIdx(rTags, NSIspExifDebug::DRZS8T_R1_Crop_Ofst_Y,
            imgSysInfo->base_imgsys->rCropRzInfo.rP1_Crop.pos().y());
  setIspIdx(rTags, NSIspExifDebug::DRZS8T_R1_Out_W,
            imgSysInfo->base_imgsys->rCropRzInfo.rP1_OutSize.width());
  setIspIdx(rTags, NSIspExifDebug::DRZS8T_R1_Out_H,
            imgSysInfo->base_imgsys->rCropRzInfo.rP1_OutSize.height());

  // Metadata
  // no lce on this platform
  setIspIdx(rTags, NSIspExifDebug::Meta_UpdateMode,
            imgSysInfo->base_imgsys->tuing_update_mode);

  // AE Info
  setIspIdx(rTags, NSIspExifDebug::AE_INFO_REAL_ISO_P2,
            imgSysInfo->base->isp_iso_info[v1_0::kAfterFUS].isp_iso_value);
  setIspIdx(rTags, NSIspExifDebug::AE_INFO_LV_x10_P2,
            imgSysInfo->base->ae_info.isp_data.i4RealLightValue_x10);

  if (imgSysInfo->all_result_status[IDXCACHE_VALTYPE_LOWERLV] == true) {
    setIspIdx(rTags, NSIspExifDebug::IDX_CCM_P2_LOWER_LV,
              imgSysInfo->all_result[IDXCACHE_VALTYPE_LOWERLV]
                  ->idxBase[EModuleDB_FW_CCM]);
  }

  if (imgSysInfo->all_result_status[IDXCACHE_VALTYPE_UPPERLV] == true) {
    setIspIdx(rTags, NSIspExifDebug::IDX_CCM_P2_UPPER_LV,
              imgSysInfo->all_result[IDXCACHE_VALTYPE_UPPERLV]
                  ->idxBase[EModuleDB_FW_CCM]);
  }

  if (imgSysInfo->all_result_status[IDXCACHE_VALTYPE_UPPERLV_UPPERCT] == true) {
    setIspIdx(rTags, NSIspExifDebug::IDX_COLOR_UPPER_LV_UPPER_CT,
              imgSysInfo->all_result[IDXCACHE_VALTYPE_UPPERLV_UPPERCT]
                  ->idxBase[EModuleDB_FW_COLOR]);
  }

  if (imgSysInfo->all_result_status[IDXCACHE_VALTYPE_LOWERLV_UPPERCT] == true) {
    setIspIdx(rTags, NSIspExifDebug::IDX_COLOR_LOWER_LV_UPPER_CT,
              imgSysInfo->all_result[IDXCACHE_VALTYPE_LOWERLV_UPPERCT]
                  ->idxBase[EModuleDB_FW_COLOR]);
  }

  if (imgSysInfo->all_result_status[IDXCACHE_VALTYPE_UPPERLV_LOWERCT] == true) {
    setIspIdx(rTags, NSIspExifDebug::IDX_COLOR_UPPER_LV_LOWER_CT,
              imgSysInfo->all_result[IDXCACHE_VALTYPE_UPPERLV_LOWERCT]
                  ->idxBase[EModuleDB_FW_COLOR]);
  }

  if (imgSysInfo->all_result_status[IDXCACHE_VALTYPE_LOWERLV_LOWERCT] == true) {
    setIspIdx(rTags, NSIspExifDebug::IDX_COLOR_LOWER_LV_LOWER_CT,
              imgSysInfo->all_result[IDXCACHE_VALTYPE_LOWERLV_LOWERCT]
                  ->idxBase[EModuleDB_FW_COLOR]);
  }

  if (imgSysInfo->all_result_status[IDXCACHE_VALTYPE_CURRENT] == true) {
    setIspIdx(rTags, NSIspExifDebug::IDX_COLOR_PARAM_IDX,
              imgSysInfo->all_result[IDXCACHE_VALTYPE_CURRENT]
                  ->idxBase[EModuleDB_COLOR_PARAM]);
    setIspIdx(rTags, NSIspExifDebug::IDX_TSF_PARA_EX_TBL,
              imgSysInfo->all_result[IDXCACHE_VALTYPE_CURRENT]
                  ->idxBase[EModuleDB_TSF_PLUS]);
    setIspIdx(rTags, NSIspExifDebug::SW_RNR_VST_MODE,
              imgSysInfo->all_result[IDXCACHE_VALTYPE_CURRENT]
                  ->idxBase[EModuleDB_FW_RNR_TBL]);
  }

  setP2FaceExif(rTags, imgSysInfo);

  setModuleControlExif(rTags, imgSysInfo);

  setIspIdx(rTags, NSIspExifDebug::CONTROL_EDGE_MODE,
            imgSysInfo->base->edge_mode);
  // Since nr_mode will mix metadata tag MTK_3A_ISP_DISABLE_NR
  setIspIdx(rTags, NSIspExifDebug::CONTROL_NR_MODE,
            imgSysInfo->base_imgsys->nr_mode);

  setIspIdx(rTags, NSIspExifDebug::STANDARD_ENABLE_P2,
            imgSysInfo->base->standard_enable);

  // SENSOR BIT
  setIspIdx(rTags, NSIspExifDebug::SENSOR_BIT_T1,
            imgSysInfo->base->sensor_info.sensor_raw_bit);
  // OP BIT
  setIspIdx(rTags, NSIspExifDebug::SENSOR_OP_BIT_T1,
            imgSysInfo->vhdr_instance_info[3].operator_info.operator_bit);
  // CRM BIT
  setIspIdx(rTags, NSIspExifDebug::CRM_SENSOR_BIT_T1,
            imgSysInfo->crm_operator_bit);
  // SENSOR MAX
  setIspIdx(rTags, NSIspExifDebug::SENSOR_MAX_T1,
            imgSysInfo->base->sensor_info.saturation_level);

  // OBC PART
  setIspIdx(rTags, NSIspExifDebug::SW_OBC_GAIN_OB,
            imgSysInfo->base->obc_gain);
  setIspIdx(rTags, NSIspExifDebug::SW_OBC_T1A_SW_GRAY_SYNC,
            imgSysInfo->vhdr_instance_info[3].hwblock_obc_info.sw_gray_sync);
  setIspIdx(rTags, NSIspExifDebug::SW_OBC_SENSOR_MAX_T1,
            imgSysInfo->base->sensor_info.saturation_level);
  setIspIdx(rTags, NSIspExifDebug::SW_OBC_PEDESTAL_T1,
            imgSysInfo->base->sensor_info.ob_pedestal);
  setIspIdx(rTags, NSIspExifDebug::SW_OBC_SENSOR_BIT_T1,
            imgSysInfo->base->sensor_info.sensor_raw_bit);
  setIspIdx(rTags, NSIspExifDebug::SW_OBC_OP_BIT_T1,
            imgSysInfo->vhdr_instance_info[3].operator_info.operator_bit);

  // MCNR info
  int32_t mcnrInfo = 0;
  mcnrInfo = imgSysInfo->base_imgsys->ds_mode;
  mcnrInfo |= imgSysInfo->base_imgsys->mcnrIspInfo.INLINE_WARP << 2;
  mcnrInfo |= imgSysInfo->base_imgsys->tnr_fw_config.totalScaleNo << 3;
  mcnrInfo |= imgSysInfo->base_imgsys->mcnrIspInfo.PFT_EN << 7;
  mcnrInfo |= imgSysInfo->base_imgsys->mcnrIspInfo.MMG_MODE << 8;
  mcnrInfo |= imgSysInfo->base_imgsys->mcnrIspInfo.VLPNR_EN << 9;
  mcnrInfo |= imgSysInfo->base_imgsys->mcnrIspInfo.IDI_OFF << 10;
  setIspIdx(rTags, NSIspExifDebug::MCNR_INFO, mcnrInfo);
  setIspIdx(rTags, NSIspExifDebug::ME_SRCH_RNG_ZOOM_CROP_EN,
    imgSysInfo->base_imgsys->tnr_fw_config.me_srch_rng_zoom_crop_en);
  setIspIdx(rTags, NSIspExifDebug::MCNR_ME_SRCH_RNG_H,
    imgSysInfo->base_imgsys->tnr_fw_config.mcnr_me_srch_rng_h);
  setIspIdx(rTags, NSIspExifDebug::MCNR_ME_SRCH_RNG_V,
    imgSysInfo->base_imgsys->tnr_fw_config.mcnr_me_srch_rng_v);

  ////////////////////////////////////////////////////////////////////////////
  //  (2.2) ISPComm
  ////////////////////////////////////////////////////////////////////////////
  // MINT32 nvram_size = sizeof(ISP_NVRAM_COMMON_STRUCT) / sizeof(MUINT32);

  // for (MUINT32 i = 0; i < nvram_size; i++) {
  //   MUINT32 const u4TagID = NSIspExifDebug::COMM_Begin + i;
  //   rTags[u4TagID].u4Val = m_isp_param->ISPComm.CommReg[i];
  // }

  // intptr_t pP2TuningBuffer = result_P2->tuning_data->p2_meta_buffer.getVa();
  // int u4RegCnt = result_P2->tuning_data->p2_meta_buffer.getBufferSize();
}

void HalIspExif::setP2FaceExif(NSIspExifDebug::IspDebugTag* rTags,
                               mtk::isphal::v1_0::IspBlockControl* imgSysInfo) {
  SET_FACE_IDX_WITH_IMGSYSINFO(FACE_NUM, FaceNum);
  SET_FACE_IDX_WITH_IMGSYSINFO(FACE_GENDER_NUM, GenderNum);
  SET_FACE_IDX_WITH_IMGSYSINFO(FACE_LandmarkNum, LandmarkNum);

  SET_FACE_IDX_WITH_IMGSYSINFO(FACE_1_1, YUVsts[0][0]);
  SET_FACE_IDX_WITH_IMGSYSINFO(FACE_1_2, YUVsts[0][1]);
  SET_FACE_IDX_WITH_IMGSYSINFO(FACE_1_3, YUVsts[0][2]);
  SET_FACE_IDX_WITH_IMGSYSINFO(FACE_1_4, YUVsts[0][3]);
  SET_FACE_IDX_WITH_IMGSYSINFO(FACE_1_5, YUVsts[0][4]);
  SET_FACE_IDX_WITH_IMGSYSINFO(FACE_1_fld_GenderLabel, fld_GenderLabel[0]);
  SET_FACE_IDX_WITH_IMGSYSINFO(FACE_1_fld_GenderInfo, fld_GenderInfo[0]);
  SET_FACE_IDX_WITH_IMGSYSINFO(FACE_1_fld_rip, fld_rip[0]);
  SET_FACE_IDX_WITH_IMGSYSINFO(FACE_1_fld_rop, fld_rop[0]);
  SET_FACE_IDX_WITH_IMGSYSINFO(FACE_1_rect_1, rect[0][0]);
  SET_FACE_IDX_WITH_IMGSYSINFO(FACE_1_rect_2, rect[0][1]);
  SET_FACE_IDX_WITH_IMGSYSINFO(FACE_1_rect_3, rect[0][2]);
  SET_FACE_IDX_WITH_IMGSYSINFO(FACE_1_rect_4, rect[0][3]);
  SET_FACE_IDX_WITH_IMGSYSINFO(FACE_1_Face_Leye_1, Face_Leye[0][0]);
  SET_FACE_IDX_WITH_IMGSYSINFO(FACE_1_Face_Leye_2, Face_Leye[0][1]);
  SET_FACE_IDX_WITH_IMGSYSINFO(FACE_1_Face_Leye_3, Face_Leye[0][2]);
  SET_FACE_IDX_WITH_IMGSYSINFO(FACE_1_Face_Leye_4, Face_Leye[0][3]);
  SET_FACE_IDX_WITH_IMGSYSINFO(FACE_1_Face_Reye_1, Face_Reye[0][0]);
  SET_FACE_IDX_WITH_IMGSYSINFO(FACE_1_Face_Reye_2, Face_Reye[0][1]);
  SET_FACE_IDX_WITH_IMGSYSINFO(FACE_1_Face_Reye_3, Face_Reye[0][2]);
  SET_FACE_IDX_WITH_IMGSYSINFO(FACE_1_Face_Reye_4, Face_Reye[0][3]);
  SET_FACE_IDX_WITH_IMGSYSINFO(FACE_1_Landmark_CV, Landmark_CV[0]);

  SET_FACE_IDX_WITH_IMGSYSINFO(FACE_2_1, YUVsts[1][0]);
  SET_FACE_IDX_WITH_IMGSYSINFO(FACE_2_2, YUVsts[1][1]);
  SET_FACE_IDX_WITH_IMGSYSINFO(FACE_2_3, YUVsts[1][2]);
  SET_FACE_IDX_WITH_IMGSYSINFO(FACE_2_4, YUVsts[1][3]);
  SET_FACE_IDX_WITH_IMGSYSINFO(FACE_2_5, YUVsts[1][4]);
  SET_FACE_IDX_WITH_IMGSYSINFO(FACE_2_fld_GenderLabel, fld_GenderLabel[1]);
  SET_FACE_IDX_WITH_IMGSYSINFO(FACE_2_fld_GenderInfo, fld_GenderInfo[1]);
  SET_FACE_IDX_WITH_IMGSYSINFO(FACE_2_fld_rip, fld_rip[1]);
  SET_FACE_IDX_WITH_IMGSYSINFO(FACE_2_fld_rop, fld_rop[1]);
  SET_FACE_IDX_WITH_IMGSYSINFO(FACE_2_rect_1, rect[1][0]);
  SET_FACE_IDX_WITH_IMGSYSINFO(FACE_2_rect_2, rect[1][1]);
  SET_FACE_IDX_WITH_IMGSYSINFO(FACE_2_rect_3, rect[1][2]);
  SET_FACE_IDX_WITH_IMGSYSINFO(FACE_2_rect_4, rect[1][3]);
  SET_FACE_IDX_WITH_IMGSYSINFO(FACE_2_Face_Leye_1, Face_Leye[1][0]);
  SET_FACE_IDX_WITH_IMGSYSINFO(FACE_2_Face_Leye_2, Face_Leye[1][1]);
  SET_FACE_IDX_WITH_IMGSYSINFO(FACE_2_Face_Leye_3, Face_Leye[1][2]);
  SET_FACE_IDX_WITH_IMGSYSINFO(FACE_2_Face_Leye_4, Face_Leye[1][3]);
  SET_FACE_IDX_WITH_IMGSYSINFO(FACE_2_Face_Reye_1, Face_Reye[1][0]);
  SET_FACE_IDX_WITH_IMGSYSINFO(FACE_2_Face_Reye_2, Face_Reye[1][1]);
  SET_FACE_IDX_WITH_IMGSYSINFO(FACE_2_Face_Reye_3, Face_Reye[1][2]);
  SET_FACE_IDX_WITH_IMGSYSINFO(FACE_2_Face_Reye_4, Face_Reye[1][3]);
  SET_FACE_IDX_WITH_IMGSYSINFO(FACE_2_Landmark_CV, Landmark_CV[1]);

  SET_FACE_IDX_WITH_IMGSYSINFO(FACE_3_1, YUVsts[2][0]);
  SET_FACE_IDX_WITH_IMGSYSINFO(FACE_3_2, YUVsts[2][1]);
  SET_FACE_IDX_WITH_IMGSYSINFO(FACE_3_3, YUVsts[2][2]);
  SET_FACE_IDX_WITH_IMGSYSINFO(FACE_3_4, YUVsts[2][3]);
  SET_FACE_IDX_WITH_IMGSYSINFO(FACE_3_5, YUVsts[2][4]);
  SET_FACE_IDX_WITH_IMGSYSINFO(FACE_3_fld_GenderLabel, fld_GenderLabel[2]);
  SET_FACE_IDX_WITH_IMGSYSINFO(FACE_3_fld_GenderInfo, fld_GenderInfo[2]);
  SET_FACE_IDX_WITH_IMGSYSINFO(FACE_3_fld_rip, fld_rip[2]);
  SET_FACE_IDX_WITH_IMGSYSINFO(FACE_3_fld_rop, fld_rop[2]);
  SET_FACE_IDX_WITH_IMGSYSINFO(FACE_3_rect_1, rect[2][0]);
  SET_FACE_IDX_WITH_IMGSYSINFO(FACE_3_rect_2, rect[2][1]);
  SET_FACE_IDX_WITH_IMGSYSINFO(FACE_3_rect_3, rect[2][2]);
  SET_FACE_IDX_WITH_IMGSYSINFO(FACE_3_rect_4, rect[2][3]);
  SET_FACE_IDX_WITH_IMGSYSINFO(FACE_3_Face_Leye_1, Face_Leye[2][0]);
  SET_FACE_IDX_WITH_IMGSYSINFO(FACE_3_Face_Leye_2, Face_Leye[2][1]);
  SET_FACE_IDX_WITH_IMGSYSINFO(FACE_3_Face_Leye_3, Face_Leye[2][2]);
  SET_FACE_IDX_WITH_IMGSYSINFO(FACE_3_Face_Leye_4, Face_Leye[2][3]);
  SET_FACE_IDX_WITH_IMGSYSINFO(FACE_3_Face_Reye_1, Face_Reye[2][0]);
  SET_FACE_IDX_WITH_IMGSYSINFO(FACE_3_Face_Reye_2, Face_Reye[2][1]);
  SET_FACE_IDX_WITH_IMGSYSINFO(FACE_3_Face_Reye_3, Face_Reye[2][2]);
  SET_FACE_IDX_WITH_IMGSYSINFO(FACE_3_Face_Reye_4, Face_Reye[2][3]);
  SET_FACE_IDX_WITH_IMGSYSINFO(FACE_3_Landmark_CV, Landmark_CV[2]);

  SET_FACE_IDX_WITH_IMGSYSINFO(FACE_4_1, YUVsts[3][0]);
  SET_FACE_IDX_WITH_IMGSYSINFO(FACE_4_2, YUVsts[3][1]);
  SET_FACE_IDX_WITH_IMGSYSINFO(FACE_4_3, YUVsts[3][2]);
  SET_FACE_IDX_WITH_IMGSYSINFO(FACE_4_4, YUVsts[3][3]);
  SET_FACE_IDX_WITH_IMGSYSINFO(FACE_4_5, YUVsts[3][4]);
  SET_FACE_IDX_WITH_IMGSYSINFO(FACE_4_fld_GenderLabel, fld_GenderLabel[3]);
  SET_FACE_IDX_WITH_IMGSYSINFO(FACE_4_fld_GenderInfo, fld_GenderInfo[3]);
  SET_FACE_IDX_WITH_IMGSYSINFO(FACE_4_fld_rip, fld_rip[3]);
  SET_FACE_IDX_WITH_IMGSYSINFO(FACE_4_fld_rop, fld_rop[3]);
  SET_FACE_IDX_WITH_IMGSYSINFO(FACE_4_rect_1, rect[3][0]);
  SET_FACE_IDX_WITH_IMGSYSINFO(FACE_4_rect_2, rect[3][1]);
  SET_FACE_IDX_WITH_IMGSYSINFO(FACE_4_rect_3, rect[3][2]);
  SET_FACE_IDX_WITH_IMGSYSINFO(FACE_4_rect_4, rect[3][3]);
  SET_FACE_IDX_WITH_IMGSYSINFO(FACE_4_Face_Leye_1, Face_Leye[3][0]);
  SET_FACE_IDX_WITH_IMGSYSINFO(FACE_4_Face_Leye_2, Face_Leye[3][1]);
  SET_FACE_IDX_WITH_IMGSYSINFO(FACE_4_Face_Leye_3, Face_Leye[3][2]);
  SET_FACE_IDX_WITH_IMGSYSINFO(FACE_4_Face_Leye_4, Face_Leye[3][3]);
  SET_FACE_IDX_WITH_IMGSYSINFO(FACE_4_Face_Reye_1, Face_Reye[3][0]);
  SET_FACE_IDX_WITH_IMGSYSINFO(FACE_4_Face_Reye_2, Face_Reye[3][1]);
  SET_FACE_IDX_WITH_IMGSYSINFO(FACE_4_Face_Reye_3, Face_Reye[3][2]);
  SET_FACE_IDX_WITH_IMGSYSINFO(FACE_4_Face_Reye_4, Face_Reye[3][3]);
  SET_FACE_IDX_WITH_IMGSYSINFO(FACE_4_Landmark_CV, Landmark_CV[3]);

  SET_FACE_IDX_WITH_IMGSYSINFO(FACE_5_1, YUVsts[4][0]);
  SET_FACE_IDX_WITH_IMGSYSINFO(FACE_5_2, YUVsts[4][1]);
  SET_FACE_IDX_WITH_IMGSYSINFO(FACE_5_3, YUVsts[4][2]);
  SET_FACE_IDX_WITH_IMGSYSINFO(FACE_5_4, YUVsts[4][3]);
  SET_FACE_IDX_WITH_IMGSYSINFO(FACE_5_5, YUVsts[4][4]);
  SET_FACE_IDX_WITH_IMGSYSINFO(FACE_5_fld_GenderLabel, fld_GenderLabel[4]);
  SET_FACE_IDX_WITH_IMGSYSINFO(FACE_5_fld_GenderInfo, fld_GenderInfo[4]);
  SET_FACE_IDX_WITH_IMGSYSINFO(FACE_5_fld_rip, fld_rip[4]);
  SET_FACE_IDX_WITH_IMGSYSINFO(FACE_5_fld_rop, fld_rop[4]);
  SET_FACE_IDX_WITH_IMGSYSINFO(FACE_5_rect_1, rect[4][0]);
  SET_FACE_IDX_WITH_IMGSYSINFO(FACE_5_rect_2, rect[4][1]);
  SET_FACE_IDX_WITH_IMGSYSINFO(FACE_5_rect_3, rect[4][2]);
  SET_FACE_IDX_WITH_IMGSYSINFO(FACE_5_rect_4, rect[4][3]);
  SET_FACE_IDX_WITH_IMGSYSINFO(FACE_5_Face_Leye_1, Face_Leye[4][0]);
  SET_FACE_IDX_WITH_IMGSYSINFO(FACE_5_Face_Leye_2, Face_Leye[4][1]);
  SET_FACE_IDX_WITH_IMGSYSINFO(FACE_5_Face_Leye_3, Face_Leye[4][2]);
  SET_FACE_IDX_WITH_IMGSYSINFO(FACE_5_Face_Leye_4, Face_Leye[4][3]);
  SET_FACE_IDX_WITH_IMGSYSINFO(FACE_5_Face_Reye_1, Face_Reye[4][0]);
  SET_FACE_IDX_WITH_IMGSYSINFO(FACE_5_Face_Reye_2, Face_Reye[4][1]);
  SET_FACE_IDX_WITH_IMGSYSINFO(FACE_5_Face_Reye_3, Face_Reye[4][2]);
  SET_FACE_IDX_WITH_IMGSYSINFO(FACE_5_Face_Reye_4, Face_Reye[4][3]);
  SET_FACE_IDX_WITH_IMGSYSINFO(FACE_5_Landmark_CV, Landmark_CV[4]);
}

void HalIspExif::setModuleControlExif(
    NSIspExifDebug::IspDebugTag* rTags,
    mtk::isphal::v1_0::IspBlockControl* sysInfo) {
  const int *pCtrl = reinterpret_cast<const int*>(sysInfo->pModulesCtrl);
  if (pCtrl) {
    setIspIdx(rTags, NSIspExifDebug::MODULE_CONTROL_EN, 1);
    const int firstModuleIndex = NSIspExifDebug::MODULE_CONTROL_START + 1;
    for (int module = M_RAW_START; module < M_FEATURE_NUM; module++) {
      setIspIdx(rTags, firstModuleIndex + module, pCtrl[module]);
    }
  }
  return;
}

void HalIspExif::setTripodTemporalSmoothExif(
    NSIspExifDebug::IspDebugTag* rTags,
    mtk::isphal::v1_0::IspBlockControl* camSysInfo) {
  const int firstExifIndex = NSIspExifDebug::SW_TRP_START + 1;
  for (int index = 0; index < camSysInfo->base->tripod_exif.size(); index++) {
    setIspIdx(rTags, firstExifIndex + index,
              camSysInfo->base->tripod_exif[index]);
  }
  return;
}

};  // namespace v1
};  // namespace isphal
};  // namespace mtk
