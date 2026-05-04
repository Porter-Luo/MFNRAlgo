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
#define LOG_TAG "LscMgrApiProcess"

#include <mtkcam-interfaces/utils/debug/Properties.h>

#include <ILscTbl.h>
#include <LscUtil.h>
#include <ShadingTblTransform.h>
#include <aaa_hal_private.h>
#include "LscMgrApi.h"

#include <vector>
#include <memory>

static std::mutex g_algo_mutex;
using mtk::hal3a::IPeripheralController;

bool LscMgrApi::preProcess(const lsc_init_info& initInfo,
                           PRE_PROCESS_OUT_T& preProcessOut) {
  LSC_LOG();

  bool result = true;

  // Try to get 16:9 lsc otp from EEProm. ( sensor support 2-full size )
  int32_t ret_cal_16_9 = -1;
  if (IS_SUPPORT_FULL_SIZE_16_9()) {
    std::shared_ptr<IPeripheralController> peripheral_ctrl =
                  IPeripheralController::GetInstance(initInfo.i4SensorIdx);

    preProcessOut.CalData_16_9 = std::make_unique<CAM_CAL_LSC_DATA_STRUCT>();
    peripheral_ctrl->NotifyEvent(IPeripheralController::kGetCalData,
                                 CAMERA_CAM_CAL_DATA_SHADING_TABLE_16_9,
                                 (intptr_t)(preProcessOut.CalData_16_9.get()),
                                 (intptr_t)&ret_cal_16_9, 0);
    if (ret_cal_16_9 != 0) {
      preProcessOut.CalData_16_9 = nullptr;
    }
  }

  GET_SENSOR_RESOLUTION_INPUT_T sensorResolutionIn = {
      .rSensorStaticInfo = initInfo.sensorStaticInfo,
      .rSensorCropInfo = initInfo.sensorCropInfo};
  getSensorResolution(sensorResolutionIn, preProcessOut.sensorResolution);

  CHECK_SENSOR_CROP_RULES_INPUT_T checkSensorCropRulesIn = {
      .rSensorCropWin = m_rSensorCropWin,
      .numSensorModes = m_u4NumSensorModes,
      .eFullSensorMode = m_eFullSensorMode,
      .hasFullSize_16_9 = preProcessOut.CalData_16_9 ? true : false
    };
  LSC_ASSERT(checkSensorCropRules(checkSensorCropRulesIn) == true,
             "checkSensorCropRules failed");

  for (int i = 0; i < m_u4NumSensorModes; i++) {
    bool is_full_16_9_mode = (preProcessOut.CalData_16_9 &&
                           IS_16_9_SENSOR_MODE(i));
    uint32_t sensor_mode = is_full_16_9_mode ? SENSOR_SCENARIO_ID_NORMAL_VIDEO
                           : m_eFullSensorMode;
    result = convertSensorCrop(m_rSensorCropWin[sensor_mode],
                               m_rSensorCropWin[i], m_rTransformCfg[i]);
  }

  LSC_LOG(
      "Get sensor info done; Check sensor crop rule pass; "
      "Convert sensor crop done, CalData_16_9(%p) CalData_ret(0x%x)",
      preProcessOut.CalData_16_9.get(), ret_cal_16_9);

  return result;
}

bool LscMgrApi::postProcess(const lsc_calc_info& /*calcInfo*/) {
  LSC_LOG_IF(m_bLogEn);
  return false;
}

bool LscMgrApi::getRaTable(const uint8_t* inputTbl,
                           std::vector<float>* const output,
                           ILscTable::TBL_TYPE_T eType,
                           const bool clip1) {
  LSC_LOG_IF(m_bLogEn, "Input type(%d)", eType);
  LSC_ASSERT(nullptr != m_pLscMgrApiImp, "m_pLscMgrApiImp == nullptr");
  LSC_ASSERT(nullptr != m_lsc_asst, "m_lsc_asst == nullptr");
  bool fgRet = true;
  ILscTable::Config rCfg = {};
  ILscTable::RsvdData rRsvd = {};
  ::memcpy(&rCfg, inputTbl, sizeof(ILscTable::Config));
  ::memcpy(&rRsvd, inputTbl + sizeof(ILscTable::Config),
           sizeof(ILscTable::RsvdData));
  if (rCfg.i4GridX > 17 || rCfg.i4GridY > 17 || rCfg.i4GridX <= 0 ||
      rCfg.i4GridY <= 0 || rCfg.i4ImgWd <= 0 || rCfg.i4ImgHt <= 0 ||
      rRsvd.u4HwRto > 32) {
    LSC_ERR("Abnormal config (%d,%d,%d,%d,%d)", rCfg.i4GridX, rCfg.i4GridY,
            rCfg.i4ImgWd, rCfg.i4ImgHt, rRsvd.u4HwRto);
    return false;
  }
  if (eType == ILscTable::GAIN_FLOAT) {
    // Init/Call algorithm to calculate RA table (fixed point)
    LSC_RA_STRUCT RaConfig = {};
    RaConfig.in_data_type = SHADING_TYPE_COEFF;
    RaConfig.out_data_type = SHADING_TYPE_GAIN;  // TSF 4x frame, use coef table
    RaConfig.pix_id = static_cast<int>(BAYER_B);
    RaConfig.lsc_config.raw_wd = rCfg.i4ImgWd;
    RaConfig.lsc_config.raw_ht = rCfg.i4ImgHt;
    RaConfig.lsc_config.x_grid_num = rCfg.i4GridX;
    RaConfig.lsc_config.y_grid_num = rCfg.i4GridY;
    RaConfig.en_log = m_bLogEnAlg;
    RaConfig.en_1xgain_limit = clip1;
    ILscTbl rTmp(NSIspTuning::ILscTable::GAIN_FIXED);
    rTmp.setConfig(rCfg);

    RaConfig.in_tbl = const_cast<int*>(reinterpret_cast<const int*>(
        inputTbl + sizeof(ILscTable::Config) + sizeof(ILscTable::RsvdData)));
    uint8_t* debug_in_tbl = const_cast<uint8_t*>(
        inputTbl + sizeof(ILscTable::Config) + sizeof(ILscTable::RsvdData));
    LSC_LOG_IF(m_bLogEn, "Ra Input(%d), (%d), (%d), (%d), (%d)",
               debug_in_tbl[0], debug_in_tbl[1], debug_in_tbl[2],
               debug_in_tbl[3], debug_in_tbl[4]);
    RaConfig.out_tbl = reinterpret_cast<int*>(rTmp.editData());
    RaConfig.ra = rRsvd.u4HwRto;
    ShadingTrans shadingTrans;
    g_algo_mutex.lock();
    LSC_RESULT result = shadingTrans.shading_SWRA(&RaConfig);
    m_lsc_asst->DumpByNDD(m_ndd_category,
        NSCam::TuningUtils::eModule::kFW_TSF_SWRA_OUTINFO,
        m_ndd_data, &RaConfig, sizeof(RaConfig));
    g_algo_mutex.unlock();
    if (S_LSC_CONVERT_OK != result) {
      LSC_ERR("SWRA calcuate Error(%d)", result);
      fgRet = false;
    }

    // transform from plane table to bayer table
    ILscTbl bayerTbl = rTmp;
    LSC_PLANE2BAYER_STRUCT plane2BayerStrcut = {};
    plane2BayerStrcut.in_nShadeTabHgt = rCfg.i4GridY;
    plane2BayerStrcut.in_nShadeTabWid = rCfg.i4GridX;
    plane2BayerStrcut.in_pix_id = 0;
    plane2BayerStrcut.in_GainTbl = reinterpret_cast<int*>(rTmp.editData());
    plane2BayerStrcut.out_GainTbl = reinterpret_cast<int*>(bayerTbl.editData());
    plane2BayerStrcut.out_pix_id = 3;
    Plane2Inorder(&plane2BayerStrcut);
    m_lsc_asst->DumpByNDD(m_ndd_category,
        NSCam::TuningUtils::eModule::kFW_TSF_PLANE2INORDER_OUTINFO,
        m_ndd_data, &plane2BayerStrcut, sizeof(plane2BayerStrcut));

    // transform fixed point to floating point
    uint32_t u4Count = bayerTbl.getSize() / sizeof(uint32_t);
    output->resize(u4Count);
    LSC_FLOAT_TBL_STRUCT floatGainInput = {};
    floatGainInput.in_nShadeTabHgt = rCfg.i4GridY;
    floatGainInput.in_nShadeTabWid = rCfg.i4GridX;
    floatGainInput.en_1xgain_limit = clip1;
    floatGainInput.en_log = m_bLogEnAlg;
    floatGainInput.in_fixGainTbl = reinterpret_cast<int*>(bayerTbl.editData());
    floatGainInput.out_floatGainTbl = output->data();
    shading_gain_float_gain(&floatGainInput);
    m_lsc_asst->DumpByNDD(m_ndd_category,
        NSCam::TuningUtils::eModule::kFW_TSF_FLOATGAIN_OUTINFO,
        m_ndd_data, &floatGainInput, sizeof(floatGainInput));

    LSC_LOG_IF(m_bLogEn,
               "clip1(%d), ratio(%d), floatGain size(%d), fixGain number(%d), "
               "Ra Table(%f), (%f), (%f), (%f), (%f)",
               clip1,
               rRsvd.u4HwRto, static_cast<uint32_t>(output->size()), u4Count,
               (*output)[0], (*output)[1], (*output)[2], (*output)[3],
               (*output)[4]);
  }
  return fgRet;
}
