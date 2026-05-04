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
#define LOG_TAG "PrepareLscTestData"

#include <mtkcam-interfaces/utils/debug/Properties.h>

#include <LscUtil.h>
// #include <ILscMgrApi.h>
#include "LscMgrApiTest.h"

#include <aaa_hal_private.h>

void LscMgrApiTest::prepareInitInfo(lsc_init_info& initInfo) {
  initInfo.eSensorDev = 1;
  initInfo.i4SensorIdx = 0;
  initInfo.sensorStaticInfo.SensorModeNum = 3;
  initInfo.sensorStaticInfo.mode_stats[0].cropInfo.w2_tg_size = 2104;
  initInfo.sensorStaticInfo.mode_stats[0].cropInfo.h2_tg_size = 1560;
  initInfo.sensorCropInfo[0].full_w = 4208;
  initInfo.sensorCropInfo[0].full_h = 3120;
  initInfo.sensorCropInfo[0].x0_offset = 0;
  initInfo.sensorCropInfo[0].y0_offset = 0;
  initInfo.sensorCropInfo[0].w0_size = 4208;
  initInfo.sensorCropInfo[0].h0_size = 3120;
  initInfo.sensorCropInfo[0].scale_w = 2104;
  initInfo.sensorCropInfo[0].scale_h = 1560;
  initInfo.sensorCropInfo[0].x1_offset = 0;
  initInfo.sensorCropInfo[0].x2_tg_offset = 0;
  initInfo.sensorCropInfo[0].y1_offset = 0;
  initInfo.sensorCropInfo[0].y2_tg_offset = 0;
  initInfo.sensorCropInfo[0].w2_tg_size = 2104;
  initInfo.sensorCropInfo[0].h2_tg_size = 1560;

  initInfo.sensorStaticInfo.mode_stats[1].cropInfo.w2_tg_size = 4208;
  initInfo.sensorStaticInfo.mode_stats[1].cropInfo.h2_tg_size = 3120;
  initInfo.sensorCropInfo[1].full_w = 4208;
  initInfo.sensorCropInfo[1].full_h = 3120;
  initInfo.sensorCropInfo[1].x0_offset = 0;
  initInfo.sensorCropInfo[1].y0_offset = 0;
  initInfo.sensorCropInfo[1].w0_size = 4208;
  initInfo.sensorCropInfo[1].h0_size = 3120;
  initInfo.sensorCropInfo[1].scale_w = 4208;
  initInfo.sensorCropInfo[1].scale_h = 3120;
  initInfo.sensorCropInfo[1].x1_offset = 0;
  initInfo.sensorCropInfo[1].x2_tg_offset = 0;
  initInfo.sensorCropInfo[1].y1_offset = 0;
  initInfo.sensorCropInfo[1].y2_tg_offset = 0;
  initInfo.sensorCropInfo[1].w2_tg_size = 4208;
  initInfo.sensorCropInfo[1].h2_tg_size = 3120;

  initInfo.sensorStaticInfo.mode_stats[2].cropInfo.w2_tg_size = 4208;
  initInfo.sensorStaticInfo.mode_stats[2].cropInfo.h2_tg_size = 3120;
  initInfo.sensorCropInfo[2].full_w = 4208;
  initInfo.sensorCropInfo[2].full_h = 3120;
  initInfo.sensorCropInfo[2].x0_offset = 0;
  initInfo.sensorCropInfo[2].y0_offset = 0;
  initInfo.sensorCropInfo[2].w0_size = 4208;
  initInfo.sensorCropInfo[2].h0_size = 3120;
  initInfo.sensorCropInfo[2].scale_w = 4208;
  initInfo.sensorCropInfo[2].scale_h = 3120;
  initInfo.sensorCropInfo[2].x1_offset = 0;
  initInfo.sensorCropInfo[2].x2_tg_offset = 0;
  initInfo.sensorCropInfo[2].y1_offset = 0;
  initInfo.sensorCropInfo[2].y2_tg_offset = 0;
  initInfo.sensorCropInfo[2].w2_tg_size = 4208;
  initInfo.sensorCropInfo[2].h2_tg_size = 3120;

  initInfo.calData;  // no sample yet
  initInfo.mockMode = 0;
  return;
}

void LscMgrApiTest::prepareConfigInfo(lsc_config_info& configInfo) {
  configInfo.eSensorMode = SENSOR_SCENARIO_ID_NORMAL_PREVIEW;
  configInfo.u4Width = 2104;
  configInfo.u4Height = 1560;
  configInfo.mapping_info.eProject = (EProject_T)0;
  configInfo.mapping_info.eAction = (EAction_T)0;
  configInfo.mapping_info.eSensorMode = ESensorMode_Preview;
  configInfo.mapping_info.eFlash = EFlash_No;
  // configInfo.mapping_info.eYUVSize = EYUVSize_SIZE_8K;
  // configInfo.mapping_info.eZoom = EZoom_IDX_00;
  configInfo.mapping_info.eApp = EApp_MTKCam;
  configInfo.mapping_info.eSensorFeature = ESensorFeature_OFF;
  configInfo.mapping_info.eCustomFeature = ECustomFeature_OFF;
  configInfo.mapping_info.eFeature = EFeature_Preview;
  configInfo.mapping_info.eCustom = ECustom_Custom_00;
  configInfo.mapping_info.eStage = EStage_AFBLD_F0;
  // configInfo.mapping_info.eFaceDetection = EFaceDetection_No;
  // configInfo.mapping_info.eRatio = ERatio_IDX_00;
  // configInfo.mapping_info.eLV = ELV_IDX_00;
  // configInfo.mapping_info.eCT = ECT_IDX_00;
  for (int i = 0; i < NVRAM_ISP_REGS_ISO_GROUP_NUM; i++) {
    configInfo.mapping_info.eISO[i] = EISO_IDX_00;
  }
  configInfo.ishighFrameRate = false;
  return;
}

void LscMgrApiTest::prepareInputInfo(lsc_input_info& inputInfo) {
  inputInfo.fgLscOnOff = true;
  inputInfo.request_id = 1;
  inputInfo.gyroValue[0] = 0;
  inputInfo.gyroValue[1] = 0;
  inputInfo.gyroValue[2] = 0;
  inputInfo.seamlessSensorMode = SENSOR_SCENARIO_ID_NORMAL_PREVIEW;
  inputInfo.fglockLsc = false;
  return;
}

void LscMgrApiTest::prepareCalcInfo(lsc_calc_info& calcInfo) {
  calcInfo.rto = 32;
  calcInfo.rInputInfo.eCmd = E_TSF_CMD_IDLE;
  calcInfo.rInputInfo.u4FrmId = 1;
  calcInfo.rInputInfo.rTsf3AInfo;  // default setting in constructure
  calcInfo.rInputInfo.out_tsfso_r1.ptr = nullptr;
  calcInfo.rInputInfo.out_tsfso_r2.ptr = nullptr;
  calcInfo.rInputInfo.ndd_data;
  calcInfo.rInputInfo.ndd_category;
  calcInfo.rInputInfo.mapping_info.eProject = (EProject_T)0;
  calcInfo.rInputInfo.mapping_info.eAction = (EAction_T)0;
  calcInfo.rInputInfo.mapping_info.eSensorMode = ESensorMode_Preview;
  calcInfo.rInputInfo.mapping_info.eFlash = EFlash_No;
  // calcInfo.rInputInfo.mapping_info.eYUVSize = EYUVSize_SIZE_8K;
  // calcInfo.rInputInfo.mapping_info.eZoom = EZoom_IDX_00;
  calcInfo.rInputInfo.mapping_info.eApp = EApp_MTKCam;
  calcInfo.rInputInfo.mapping_info.eSensorFeature = ESensorFeature_OFF;
  calcInfo.rInputInfo.mapping_info.eCustomFeature = ECustomFeature_OFF;
  calcInfo.rInputInfo.mapping_info.eFeature = EFeature_Preview;
  calcInfo.rInputInfo.mapping_info.eCustom = ECustom_Custom_00;
  calcInfo.rInputInfo.mapping_info.eStage = EStage_AFBLD_F0;
  // calcInfo.rInputInfo.mapping_info.eFaceDetection = EFaceDetection_No;
  // calcInfo.rInputInfo.mapping_info.eRatio = ERatio_IDX_00;
  // calcInfo.rInputInfo.mapping_info.eLV = ELV_IDX_00;
  // calcInfo.rInputInfo.mapping_info.eCT = ECT_IDX_00;
  for (int i = 0; i < NVRAM_ISP_REGS_ISO_GROUP_NUM; i++) {
    calcInfo.rInputInfo.mapping_info.eISO[i] = EISO_IDX_00;
  }
  return;
}
