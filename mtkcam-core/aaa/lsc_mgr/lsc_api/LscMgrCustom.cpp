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
#define LOG_TAG "LscMgrCustom"

#include <LscUtil.h>
#include <aaa_hal_private.h>
#include <mtkcam-core/aaa/lsc_mgr/lsc_api/LscMgrCustom.h>
#include <mtkcam-core/aaa/lsc_mgr/lsc_util/SampleGainTable.h>
#include <mtkcam-core/aaa/lsc_mgr/lsc_util/ShadingLinkUtil.h>
#include <mtkcam-core/aaa/lsc_mgr/lsc_util/lsc_tbl/TransformTableUtil.h>
#include <isphalimp/utils/Properties.h>
#include <ShadingCustom.h>

#include <algorithm>
#include <memory>
#include <vector>

#define MY_INST NS3Av3::INST_T<LscMgrCustom>
static std::array<MY_INST, SENSOR_IDX_MAX> gMultiton;

LscMgrCommon* LscMgrCustom::GetInstance(uint32_t sensorIdx) {
  if (sensorIdx >= SENSOR_IDX_MAX) {
    LSC_ERR("Unsupport sensor Index: %d", sensorIdx);
    return nullptr;
  }

  MY_INST& rSingleton = gMultiton[sensorIdx];
  std::call_once(rSingleton.onceFlag, [&] {
    rSingleton.instance = std::make_unique<LscMgrCustom>(sensorIdx);
  });

  return rSingleton.instance.get();
}

bool LscMgrCustom::initImp(const lsc_init_info& initInfo,
                           const PRE_PROCESS_OUT_T& preProcessOut) {
  LSC_LOG("TableRotation(%d), rSensorCropWin[0].u4WH(%d, %d)",
          initInfo.calData.SingleLsc.TableRotation,
          preProcessOut.sensorResolution.rSensorCropWin[0].u4W,
          preProcessOut.sensorResolution.rSensorCropWin[0].u4H);
  void* dst = memcpy(&m_rSensorCropWin,
                     &preProcessOut.sensorResolution.rSensorCropWin,
                     sizeof(m_rSensorCropWin));
  m_u4NumSensorModes = preProcessOut.sensorResolution.numSensorModes;
  m_lsc_asst = ILscMgrAsst::CreateInstance(LOG_TAG);

  /* Custom init implementation */
  custom_shading_init_info custom_init_info = {};
  custom_init_info.eSensorDev = initInfo.eSensorDev;
  custom_init_info.i4SensorIdx = initInfo.i4SensorIdx;
  if (CustomShadingFlow::getInstance(m_sensorIdx) != nullptr) {
    CustomShadingFlow::getInstance(m_sensorIdx)->init(custom_init_info);
  } else {
    LSC_ERR("CustomShadingFlow::getInstance m_sensorIdx(%d) is null",
      m_sensorIdx);
  }

  return true;
}

bool LscMgrCustom::configImp(const lsc_config_info& config) {
  getRawSize(config.eSensorMode, m_rSensorCropWin, m_u4NumSensorModes, m_width,
             m_height);
  m_sl2Param = calDefaultSl2Param(m_width, m_height);
  m_sensorMode = (uint32_t)config.eSensorMode;

  /* Custom config implementation */
  custom_shading_config_info custom_config_info = {};
  custom_config_info.eSensorMode = config.eSensorMode;
  custom_config_info.u4Width = config.u4Width;
  custom_config_info.u4Height = config.u4Height;
  if (CustomShadingFlow::getInstance(m_sensorIdx) != nullptr) {
    CustomShadingFlow::getInstance(m_sensorIdx)->config(custom_config_info);
  } else {
    LSC_ERR("CustomShadingFlow::getInstance m_sensorIdx(%d) is null",
      m_sensorIdx);
  }

  // set m_resultGainTable as default table
  m_resultGainTable = sampleGainTable;

  UNPACKED_GAIN_TO_COEF_INPUT_T transGainToCoefInput = {
      .unpackedGainTable = m_resultGainTable,
      .raw_wd = m_width,
      .raw_ht = m_height,
      .in_grid_x = m_gridX,
      .in_grid_y = m_gridY,
      .third_party_gain_1x = m_customGain1x,
      .log_en = true,
  };
  TRANSFORM_WORKING_BUFFER_AND_TABLE_T transGainToCoefInOut = {
      .workingBufferIsInit = m_transformWorkingBufferIsInit,
      .workingBuffer = m_transformWorkingBuffer,
      .outputCoefTable = m_resultCoefTable,
  };
  CALC_SLK_SHAPE_INPUT_T calcSlkShapeInput = {
      .raw_wd = m_width,
      .raw_ht = m_height,
      .in_grid_x = m_gridX,
      .in_grid_y = m_gridY,
      .baseGain = m_customGain1x,
      .gridGain = reinterpret_cast<int32_t*>(
          const_cast<unsigned int*>(m_resultGainTable.data())),
      .log_en = true,
  };
  m_sl2Param = calSl2Param(calcSlkShapeInput);
  transGainToCoef(transGainToCoefInput, transGainToCoefInOut);
  setAndDumpTable("config");
  LSC_LOG("m_width(%d), m_height(%d), m_sensorMode(%d)", m_width, m_height,
          m_sensorMode);

  return true;
}

bool LscMgrCustom::setParamImp(const lsc_input_info& inputInfo) {
  getRawSize(inputInfo.seamlessSensorMode, m_rSensorCropWin, m_u4NumSensorModes,
             m_width, m_height);
  m_sl2Param = calDefaultSl2Param(m_width, m_height);
  m_sensorMode = (uint32_t)inputInfo.seamlessSensorMode;
  LSC_LOG_IF(true,
             "GyroData(%d, %d, %d), m_width(%d), m_height(%d), "
             "m_sensorMode(%d)",
             inputInfo.gyroValue[0], inputInfo.gyroValue[1],
             inputInfo.gyroValue[2], m_width, m_height, m_sensorMode);

  /* Custom set param implementation */
  custom_shading_setParam_info custom_setParam_info = {};
  custom_setParam_info.fgLscOnOff = inputInfo.fgLscOnOff;
  custom_setParam_info.request_id = inputInfo.request_id;
  custom_setParam_info.seamlessSensorMode = inputInfo.seamlessSensorMode;
  if (CustomShadingFlow::getInstance(m_sensorIdx) != nullptr) {
    CustomShadingFlow::getInstance(m_sensorIdx)->setParam(custom_setParam_info);
  } else {
    LSC_ERR("CustomShadingFlow::getInstance m_sensorIdx(%d) is null",
      m_sensorIdx);
  }

  return true;
}

bool LscMgrCustom::calculateImp(const lsc_calc_info& calcInfo) {
  const TSF_INPUT_INFO_T& rInputInfo = calcInfo.rInputInfo;
  if (calcInfo.rInputInfo.is_sw_tsfs) {
    LSC_ERR("No support sw tsfs in customer side");
    return false;
  }
  rInputInfo.out_tsfso_r1 = { .ptr = m_tsfsoStatR1.data(),
                              .size = (uint32_t)m_tsfsoStatR1.size() };
  rInputInfo.out_tsfso_r2 = { .ptr = m_tsfsoStatR2.data(),
                              .size = (uint32_t)m_tsfsoStatR2.size() };
  m_lsc_asst->ProcessTsfInputInfo(rInputInfo);

  m_Tsf3AInfo = calcInfo.rInputInfo.rTsf3AInfo;
  m_u4FrmId = rInputInfo.u4FrmId;
  LSC_LOG_IF(
      true,
      "u4FrmId(%lu), out_tsfso_r1(%p), "
      "out_tsfso_r2(%p), u4CCT(%d), i4LV(%d), RGAIN(%d), "
      "GGAIN(%d), "
      "BGAIN(%d), FLASH_ON(%d), FlashType(%d), FlashState(%d), "
      "BufFlashState(%d), ISO(%d), Shutter(%d), Ae_Y(%d), "
      "m_u4LuxValue_x10000(%d), isAeStable(%d), "
      "isAeLock(%d), isAwbLock(%d), FocusMacro(%d), FocusInf(%d), "
      "ZoomMacro(%d), "
      "ZoomInf(%d), CurFocusPos(%d), CurZoomPos(%d), Rto(%d), "
      "GyroData(%d, %d, %d)",
      rInputInfo.u4FrmId, rInputInfo.out_tsfso_r1.ptr,
      rInputInfo.out_tsfso_r2.ptr,
      m_Tsf3AInfo.m_u4CCT, m_Tsf3AInfo.m_i4LV,
      m_Tsf3AInfo.m_RGAIN, m_Tsf3AInfo.m_GGAIN, m_Tsf3AInfo.m_BGAIN,
      m_Tsf3AInfo.m_FLASH_ON, m_Tsf3AInfo.m_FlashType, m_Tsf3AInfo.m_FlashState,
      m_Tsf3AInfo.m_BufFlashState, m_Tsf3AInfo.m_ISO,
      static_cast<uint32_t>(m_Tsf3AInfo.m_Shutter), m_Tsf3AInfo.m_Ae_Y,
      m_Tsf3AInfo.m_u4LuxValue_x10000, m_Tsf3AInfo.m_isAeStable,
      m_Tsf3AInfo.m_isAeLock, m_Tsf3AInfo.m_isAwbLock, m_Tsf3AInfo.m_FocusMacro,
      m_Tsf3AInfo.m_FocusInf, m_Tsf3AInfo.m_ZoomMacro, m_Tsf3AInfo.m_ZoomInf,
      m_Tsf3AInfo.m_CurFocusPos, m_Tsf3AInfo.m_CurZoomPos, m_Tsf3AInfo.m_Rto,
      m_Tsf3AInfo.m_GyroData[0], m_Tsf3AInfo.m_GyroData[1],
      m_Tsf3AInfo.m_GyroData[2]);

  // default result table
  m_resultGainTable = sampleGainTable;

  /* Custom calculate implementation */
  custom_shading_calc_info custom_calc_info = {};
  custom_calc_info.rto = calcInfo.rto;
  custom_calc_info.eCmd = calcInfo.rInputInfo.eCmd;
  custom_calc_info.u4FrmId = calcInfo.rInputInfo.u4FrmId;
  custom_calc_info.prTSFStatR1 = calcInfo.rInputInfo.out_tsfso_r1.ptr;
  if (CustomShadingFlow::getInstance(m_sensorIdx) != nullptr) {
    CustomShadingFlow::getInstance(m_sensorIdx)->calculate(custom_calc_info,
                                                           m_resultGainTable);
  } else {
    LSC_ERR("CustomShadingFlow::getInstance m_sensorIdx(%d) is null",
      m_sensorIdx);
  }

  // post-process
  UNPACKED_GAIN_TO_COEF_INPUT_T transGainToCoefInput = {
      .unpackedGainTable = m_resultGainTable,
      .raw_wd = m_width,
      .raw_ht = m_height,
      .in_grid_x = m_gridX,
      .in_grid_y = m_gridY,
      .third_party_gain_1x = m_customGain1x,
      .log_en = false,
  };
  TRANSFORM_WORKING_BUFFER_AND_TABLE_T transGainToCoefInOut = {
      .workingBufferIsInit = m_transformWorkingBufferIsInit,
      .workingBuffer = m_transformWorkingBuffer,
      .outputCoefTable = m_resultCoefTable,
  };
  CALC_SLK_SHAPE_INPUT_T calcSlkShapeInput = {
      .raw_wd = m_width,
      .raw_ht = m_height,
      .in_grid_x = m_gridX,
      .in_grid_y = m_gridY,
      .baseGain = m_customGain1x,
      .gridGain = reinterpret_cast<int32_t*>(
          const_cast<unsigned int*>(m_resultGainTable.data())),
      .log_en = true,
  };
  m_sl2Param = calSl2Param(calcSlkShapeInput);
  transGainToCoef(transGainToCoefInput, transGainToCoefInOut);
  int32_t dumpEn = mtk::isphal::GET_PROP("vendor.debug.lscmgr.custom.dump", 0);
  if (dumpEn) {
    dumpData(m_resultCoefTable, "packedGain");
  }
  setAndDumpTable("calc");

  return true;
}

bool LscMgrCustom::getResultImp(std::vector<uint8_t>* const output) {
  LSC_LOG_IF(true);
  output->resize(sizeof(lsc_output_info));
  auto outputInfo = reinterpret_cast<lsc_output_info*>(output->data());
  bool result = true;

  // Default data
  outputInfo->tsfs_r1.TSFS_DGAIN.bits.TSFS_REGEN_Y_EN = 1;
  outputInfo->tsfs_r1.TSFS_DGAIN.bits.TSFS_GAIN = 1024;
  outputInfo->lsc_isp_info.tsfs_gain = 1024;
  outputInfo->tsf_stat_config.horizontal_num = 40;
  outputInfo->tsf_stat_config.vertical_num = 30;
  outputInfo->fgTsfOnOff = true;
  outputInfo->curRsvData.u4HwRto = 32;
  LSC_LOG(
      "Custom default: TSFS_REGEN_Y_EN(%d), TSFS_GAIN(%d), tsfs_gain(%d), "
      "horizontal_num(%d), vertical_num(%d), fgTsfOnOff(%d), u4HwRto(%d)",
      outputInfo->tsfs_r1.TSFS_DGAIN.bits.TSFS_REGEN_Y_EN,
      outputInfo->tsfs_r1.TSFS_DGAIN.bits.TSFS_GAIN,
      outputInfo->lsc_isp_info.tsfs_gain,
      outputInfo->tsf_stat_config.horizontal_num,
      outputInfo->tsf_stat_config.vertical_num, outputInfo->fgTsfOnOff,
      outputInfo->curRsvData.u4HwRto);

  // LSC param
  int32_t OnOff = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.lsc_mgr.enable", 1);
  ILscTable::Config rCfg = m_CurTblForHW.getConfig();
  unsigned int u4XNum = rCfg.rCfgBlk.i4BlkX;
  unsigned int u4YNum = rCfg.rCfgBlk.i4BlkY;
  outputInfo->lsc_param = {.x_blk_num = u4XNum,
                           .y_blk_num = u4YNum,
                           .x_size = u4XNum * 4 * 4 * 8,
                           .y_size = 16,
                           .stride = u4YNum * 4 * 4 * 8};
  void* dst = ::memcpy(outputInfo->lsc_param.table, m_CurTblForHW.getData(),
           m_CurTblForHW.getSize());
  outputInfo->fgLscOnOff = OnOff;
  outputInfo->lsc_isp_info.lscOnOff = outputInfo->fgLscOnOff;
  outputInfo->curCfgData = m_CurTblForHW.getConfig();
  LSC_LOG_IF(true, "OnOff(%d), lsc_param.table(%d %d %d %d %d %d %d %d %d)",
             OnOff, outputInfo->lsc_param.table[0],
             outputInfo->lsc_param.table[1], outputInfo->lsc_param.table[2],
             outputInfo->lsc_param.table[3], outputInfo->lsc_param.table[4],
             outputInfo->lsc_param.table[5], outputInfo->lsc_param.table[6],
             outputInfo->lsc_param.table[7], outputInfo->lsc_param.table[8]);

  // SLK param
  outputInfo->slk_param.center_x = m_sl2Param.i4CenterX;
  outputInfo->slk_param.center_y = m_sl2Param.i4CenterY;
  outputInfo->slk_param.radius_0 = m_sl2Param.i4R0;
  outputInfo->slk_param.radius_1 = m_sl2Param.i4R1;
  outputInfo->slk_param.radius_2 = m_sl2Param.i4R2;
  outputInfo->slk_param.gain0 = m_sl2Param.i4Gain0;
  outputInfo->slk_param.gain1 = m_sl2Param.i4Gain1;
  outputInfo->slk_param.gain2 = m_sl2Param.i4Gain2;
  outputInfo->slk_param.gain3 = m_sl2Param.i4Gain3;
  outputInfo->slk_param.gain4 = m_sl2Param.i4Gain4;
  dst = memcpy(&(outputInfo->lsc_isp_info.sl2_info), &(outputInfo->slk_param),
         sizeof(mtk_cam_uapi_slk_param_prot));
  LSC_LOG(
      "SLK output: center_x(%d), center_y(%d), radius_0(%d), radius_1(%d), "
      "radius_2(%d), gain0(%d), gain1(%d), gain2(%d), gain3(%d), gain4(%d)",
      outputInfo->slk_param.center_x, outputInfo->slk_param.center_y,
      outputInfo->slk_param.radius_0, outputInfo->slk_param.radius_1,
      outputInfo->slk_param.radius_2, outputInfo->slk_param.gain0,
      outputInfo->slk_param.gain1, outputInfo->slk_param.gain2,
      outputInfo->slk_param.gain3, outputInfo->slk_param.gain4);

  setDebugInfo(outputInfo->exif_debug_info);

  outputInfo->lsc_isp_info.lscApiMode = E_LSC_API_CUSTOM_MODE;

  outputInfo->lsc_isp_info.flash_type = m_Tsf3AInfo.m_FlashType;
  outputInfo->lsc_isp_info.flash_status = m_Tsf3AInfo.m_FlashState;
  outputInfo->lsc_isp_info.buf_flash_status = m_Tsf3AInfo.m_BufFlashState;
  outputInfo->lsc_isp_info.u4AvgY = m_Tsf3AInfo.m_Ae_Y;
  outputInfo->lsc_isp_info.u4LuxValue_x10000 = m_Tsf3AInfo.m_u4LuxValue_x10000;
  outputInfo->lsc_isp_info.bAELock = m_Tsf3AInfo.m_isAeLock;
  outputInfo->lsc_isp_info.focus_range_mac = m_Tsf3AInfo.m_FocusMacro;
  outputInfo->lsc_isp_info.focus_range_inf = m_Tsf3AInfo.m_FocusInf;
  outputInfo->lsc_isp_info.zoom_range_tele = m_Tsf3AInfo.m_ZoomMacro;
  outputInfo->lsc_isp_info.zoom_range_wide = m_Tsf3AInfo.m_ZoomInf;
  outputInfo->lsc_isp_info.focus_position = m_Tsf3AInfo.m_CurFocusPos;
  outputInfo->lsc_isp_info.zoom_position = m_Tsf3AInfo.m_CurZoomPos;
  outputInfo->lsc_isp_info.gyroData[0] = m_Tsf3AInfo.m_GyroData[0];
  outputInfo->lsc_isp_info.gyroData[1] = m_Tsf3AInfo.m_GyroData[1];
  outputInfo->lsc_isp_info.gyroData[2] = m_Tsf3AInfo.m_GyroData[2];

  // for custom capture
  if (m_resultGainTable.size() <= MAX_GAIN_TABLE_SIZE) {
    std::copy(m_resultGainTable.begin(), m_resultGainTable.end(),
              outputInfo->lsc_isp_info.resultGainTable);
  } else {
    LSC_ERR("m_resultGainTable.size(%d) is too big",
            static_cast<uint32_t>(m_resultGainTable.size()));
    result = false;
  }

  /* Custom get result implementation */
  custom_shading_result_info custom_result_info = {};
  custom_result_info.pShadingDbgInfo = &outputInfo->exif_debug_info;
  if (CustomShadingFlow::getInstance(m_sensorIdx) != nullptr) {
    CustomShadingFlow::getInstance(m_sensorIdx)->getResult(custom_result_info);
  } else {
    LSC_ERR("CustomShadingFlow::getInstance m_sensorIdx(%d) is null",
      m_sensorIdx);
  }

  // debug log
  LSC_LOG_IF(
      true,
      "lsc_debug: m_sensorIdx(%d), lsc_output_info: fgLscOnOff(%d), "
      "fgTsfOnOff(%d), ShadingDbgInfo(%p), x_blk_num(%d), y_blk_num(%d), "
      "x_size(%d), y_size(%d), stride(%d), table(%p), "
      "stat_horizontal_num(%d), stat_vertical_num(%d), "
      "lsc_isp_info: Gain(%d, %d, %d, %d, %d), m_CurTblForHW.getSize(%d), "
      "lscApiMode(%d), resultGainTable(%d, %d, %d, %d, %d)",
      m_sensorIdx, outputInfo->fgLscOnOff, outputInfo->fgTsfOnOff,
      &outputInfo->exif_debug_info, outputInfo->lsc_param.x_blk_num,
      outputInfo->lsc_param.y_blk_num, outputInfo->lsc_param.x_size,
      outputInfo->lsc_param.y_size, outputInfo->lsc_param.stride,
      outputInfo->lsc_param.table, outputInfo->tsf_stat_config.horizontal_num,
      outputInfo->tsf_stat_config.vertical_num,
      outputInfo->lsc_isp_info.sl2_info.i4Gain0,
      outputInfo->lsc_isp_info.sl2_info.i4Gain1,
      outputInfo->lsc_isp_info.sl2_info.i4Gain2,
      outputInfo->lsc_isp_info.sl2_info.i4Gain3,
      outputInfo->lsc_isp_info.sl2_info.i4Gain4, m_CurTblForHW.getSize(),
      outputInfo->lsc_isp_info.lscApiMode,
      outputInfo->lsc_isp_info.resultGainTable[0],
      outputInfo->lsc_isp_info.resultGainTable[1],
      outputInfo->lsc_isp_info.resultGainTable[2],
      outputInfo->lsc_isp_info.resultGainTable[3],
      outputInfo->lsc_isp_info.resultGainTable[4]);

  return result;
}

bool LscMgrCustom::uninitImp() {
  LSC_LOG();

  custom_shading_uninit_info custom_uninit_info = {};
  if (CustomShadingFlow::getInstance(m_sensorIdx) != nullptr) {
    CustomShadingFlow::getInstance(m_sensorIdx)->uninit(custom_uninit_info);
  } else {
    LSC_ERR("CustomShadingFlow::getInstance m_sensorIdx(%d) is null",
      m_sensorIdx);
  }
  m_lsc_asst = nullptr;

  return true;
}

bool LscMgrCustom::syncSettingImp(const lsc_sync_info& syncInfo) {
  LSC_LOG("previous_master_idx(%d) -> current(%d)",
      syncInfo.previous_master_idx, m_sensorIdx);
  return true;
}
