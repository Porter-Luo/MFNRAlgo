/*****************************************************************************
 *  Copyright Statement:
 *  --------------------
 *  This software is protected by Copyright and the information contained
 *  herein is confidential. The software may not be copied and the information
 *  contained herein may not be used or disclosed except with the written
 *  permission of MediaTek Inc. (C) 2008
 *
 *  BY OPENING THIS FILE, BUYER HEREBY UNEQUIVOCALLY ACKNOWLEDGES AND AGREES
 *  THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK SOFTWARE")
 *  RECEIVED FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO BUYER ON
 *  AN "AS-IS" BASIS ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL WARRANTIES,
 *  EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE IMPLIED WARRANTIES OF
 *  MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE OR NONINFRINGEMENT.
 *  NEITHER DOES MEDIATEK PROVIDE ANY WARRANTY WHATSOEVER WITH RESPECT TO THE
 *  SOFTWARE OF ANY THIRD PARTY WHICH MAY BE USED BY, INCORPORATED IN, OR
 *  SUPPLIED WITH THE MEDIATEK SOFTWARE, AND BUYER AGREES TO LOOK ONLY TO SUCH
 *  THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO. MEDIATEK SHALL ALSO
 *  NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE RELEASES MADE TO BUYER'S
 *  SPECIFICATION OR TO CONFORM TO A PARTICULAR STANDARD OR OPEN FORUM.
 *
 *  BUYER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND CUMULATIVE
 *  LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER WILL BE,
 *  AT MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT ISSUE,
 *  OR REFUND ANY SOFTWARE LICENSE FEES OR SERVICE CHARGE PAID BY BUYER TO
 *  MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 *  THE TRANSACTION CONTEMPLATED HEREUNDER SHALL BE CONSTRUED IN ACCORDANCE
 *  WITH THE LAWS OF THE STATE OF CALIFORNIA, USA, EXCLUDING ITS CONFLICT OF
 *  LAWS PRINCIPLES.  ANY DISPUTES, CONTROVERSIES OR CLAIMS ARISING THEREOF AND
 *  RELATED THERETO SHALL BE SETTLED BY ARBITRATION IN SAN FRANCISCO, CA, UNDER
 *  THE RULES OF THE INTERNATIONAL CHAMBER OF COMMERCE (ICC).
 *
 *****************************************************************************/
#define LOG_TAG "cctsvr_handle"
#include <dirent.h>
#include <fcntl.h>
#include <pthread.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <sys/ioctl.h>
#include <sys/poll.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <unistd.h>

#include <sensor_drv.h>

#include <cct_feature.h>
#include <cct_op_handle.h>

#include <cct_imgtool.h>

#include <errcode.h>
#include <mtkcam-interfaces/utils/std/Log.h>
#include <mtkcam-interfaces/utils/std/ULog.h>

#include <aaa_error_code.h>
#include <aaa_types.h>
#include <private/aaa_utils.h>

#include <awb_mgr_if.h>
#include <awb_feature.h>
#include <awb_param.h>

// #include <IHalIsp.h>
#include <ae_mgr_if.h>
#include <mtkcam-interfaces/def/common.h>

#include <mtkcam-core/aaa/lsc_mgr/lsc_util/lsc_tbl/ILscTbl.h>
#include <Mgr3AParam.h>
#include <aaa_hal_def.h>
// #include <isphalimp/v3/HalIspImp.h>
#include <mtkcam-core/aaa/lsc_mgr/lsc_mtk/ILscMgr.h>
#include <lsc/ILscTable.h>
#include <nvbuf_util.h>
#include <string>

#include <ShadingTblTransform.h>  // LSC_CALI_INFO_T, vLsc_Remap_to_Bayer0, ...

CAM_ULOG_DECLARE_MODULE_ID(MOD_CCT_BASIC);
/*********************************************************************/


/*********************************************************************/
#define MY_LOGD(fmt, arg...) CAM_ULOGMD("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGE(fmt, arg...) CAM_ULOGME("[%s] " fmt, __FUNCTION__, ##arg)
#define system_sleep(milisec) (usleep(milisec * 1000))
/**********************************************************************/

#define ISP_ID_TEXT_LENGTH (8)

char gb_MT6757P_ISP_ID_TEXT[ISP_ID_TEXT_LENGTH] = "6757p";
char gb_MT6799P_ISP_ID_TEXT[ISP_ID_TEXT_LENGTH] = "6799p";
char gb_MT6763_ISP_ID_TEXT[ISP_ID_TEXT_LENGTH] = "6763";
char gb_MT6771_ISP_ID_TEXT[ISP_ID_TEXT_LENGTH] = "6771";
char gb_MT6775_ISP_ID_TEXT[ISP_ID_TEXT_LENGTH] = "6775";
char gb_MT6779_ISP_ID_TEXT[ISP_ID_TEXT_LENGTH] = "6779";
char gb_MT6885_ISP_ID_TEXT[ISP_ID_TEXT_LENGTH] = "6885";
char gb_MT6873_ISP_ID_TEXT[ISP_ID_TEXT_LENGTH] = "6873";
char gb_MT6853_ISP_ID_TEXT[ISP_ID_TEXT_LENGTH] = "6853";
char gb_MT6893_ISP_ID_TEXT[ISP_ID_TEXT_LENGTH] = "6893";
char gb_MT6833_ISP_ID_TEXT[ISP_ID_TEXT_LENGTH] = "6833";

#define CCT_AWB_NVRAM_TBL_NO (2)  // (AWB_NVRAM_IDX_NUM)

#define CCT_CMD_OUTBUF_SIZE_COUNT                          \
  (FT_CCT_OP_SENSOR_TYPE_OP_NO + FT_CCT_OP_3A_TYPE_OP_NO + \
  FT_CCT_OP_ISP_TYPE_OP_NO + FT_CCT_OP_CAL_TYPE_OP_NO +   \
  FT_CCT_OP_INTERNAL_TYPE_OP_NO + FT_CCT_OP_EMCAM_TYPE_OP_NO)

#define MS_SLEEP(x) (usleep(x * 1000))

MINT32 giCctCmdOutBufSize[CCT_CMD_OUTBUF_SIZE_COUNT][2] = {
    {FT_CCT_OP_GET_SENSOR, sizeof(FT_CCT_ON_BOARD_SENSOR)},
    {FT_CCT_OP_SET_SENSOR_REG, 0},
    {FT_CCT_OP_GET_SENSOR_REG, sizeof(ACDK_CCT_REG_RW_STRUCT)},
    {FT_CCT_OP_LSC_GET_SENSOR_RESOLUTION,
     sizeof(ACDK_CCT_SENSOR_RESOLUTION_STRUCT)},
    {FT_CCT_OP_GET_SENSOR_MODE_NUM, sizeof(MINT32)},

    {FT_CCT_OP_AE_GET_ON_OFF, sizeof(MINT32)},
    {FT_CCT_OP_AE_SET_ON_OFF, 0},
    {FT_CCT_OP_AE_GET_BAND, sizeof(MINT32)},
    {FT_CCT_OP_AE_SET_BAND, 0},
    {FT_CCT_OP_AE_GET_METERING_MODE, sizeof(MINT32)},
    {FT_CCT_OP_AE_SET_METERING_MODE, 0},
    {FT_CCT_OP_AE_GET_SCENE_MODE, sizeof(MINT32)},
    {FT_CCT_OP_AE_SET_SCENE_MODE, 0},
    {FT_CCT_OP_AE_GET_AUTO_PARA, sizeof(ACDK_AE_MODE_CFG_T)},
    {FT_CCT_OP_AE_SET_AUTO_PARA, 0},
    {FT_CCT_OP_AE_GET_CAPTURE_PARA, sizeof(ACDK_AE_MODE_CFG_T)},
    {FT_CCT_OP_AE_SET_CAPTURE_PARA, 0},
    {FT_CCT_OP_AF_GET_RANGE, sizeof(af_FocusRange)},
    {FT_CCT_OP_AF_GET_POS, sizeof(MINT32)},
    {FT_CCT_OP_AF_SET_POS, 0},
    {FT_CCT_OP_AWB_GET_ON_OFF, sizeof(MINT32)},
    {FT_CCT_OP_AWB_SET_ON_OFF, 0},
    {FT_CCT_OP_AWB_GET_LIGHT_PROB, sizeof(AWB_LIGHT_PROBABILITY_T)},
    {FT_CCT_OP_AWB_GET_MODE, sizeof(MINT32)},
    {FT_CCT_OP_AWB_SET_MODE, 0},
    {FT_CCT_OP_AWB_GET_GAIN, sizeof(AWB_GAIN_T)},
    {FT_CCT_OP_AWB_SET_GAIN, 0},
    {FT_CCT_OP_FLASH_GET_MODE, sizeof(MINT32)},
    {FT_CCT_OP_FLASH_SET_MODE, 0},

    {FT_CCT_OP_GET_ID, ISP_ID_TEXT_LENGTH},
    {FT_CCT_OP_ISP_GET_ON_OFF, sizeof(MINT32)},
    {FT_CCT_OP_ISP_SET_ON_OFF, 0},
    {FT_CCT_OP_ISP_GET_CCM_FIXED_ON_OFF, sizeof(MINT32)},
    {FT_CCT_OP_ISP_SET_CCM_FIXED_ON_OFF, 0},
    {FT_CCT_OP_ISP_GET_CCM_MATRIX, sizeof(ACDK_CCT_CCM_STRUCT)},
    {FT_CCT_OP_ISP_SET_CCM_MATRIX, 0},
#ifdef TMP_CLOSE
    {FT_CCT_OP_ISP_GET_INDEX, sizeof(CUSTOM_NVRAM_REG_INDEX)},
#else
    {FT_CCT_OP_ISP_GET_INDEX, 0},
#endif
    {FT_CCT_OP_ISP_GET_SMOOTH_CCM, sizeof(MUINT32)},
    {FT_CCT_OP_ISP_SET_SMOOTH_CCM, 0},
    {FT_CCT_OP_GET_SHADING_ON_OFF, sizeof(MINT32)},
    {FT_CCT_OP_SET_SHADING_ON_OFF, 0},
    {FT_CCT_OP_GET_SHADING_INDEX, sizeof(MINT32)},
    {FT_CCT_OP_SET_SHADING_INDEX, 0},
    {FT_CCT_OP_GET_SHADING_TSF_ON_OFF, sizeof(MINT32)},
    {FT_CCT_OP_SET_SHADING_TSF_ON_OFF, 0},

    {FT_CCT_OP_CAL_CDVT_CALIBRATION,
     sizeof(ACDK_CDVT_SENSOR_CALIBRATION_OUTPUT_T)},
    {FT_CCT_OP_CAL_CDVT_TEST, sizeof(AP_ACDK_CDVT_SENSOR_TEST_OUTPUT_T)},
    {FT_CCT_OP_CAL_SHADING, sizeof(MUINT32)},
    {FT_CCT_OP_CAL_AE_GET_FALRE, sizeof(MUINT32)},
    {FT_CCT_OP_CAL_AE_GET_EV, sizeof(MUINT32)},
    {FT_CCT_OP_CAL_FLASH, sizeof(MUINT32)},

    {FT_CCT_OP_AE_SET_AUTO_EXPOSURE_ON_OFF, 0},
    {FT_CCT_OP_AE_SET_AEMODE, 0},
    {FT_CCT_OP_AE_GET_AEMODE, sizeof(MINT32)},
    {FT_CCT_OP_AE_SET_SENSOR_PARA, 0},
    {FT_CCT_OP_AE_GET_SENSOR_PARA, sizeof(AE_SENSOR_PARAM_T)},
    {FT_CCT_OP_AF_SET_ON_OFF, 0},
    {FT_CCT_OP_GET_SHADING_PARA, sizeof(ACDK_CCT_SHADING_COMP_STRUCT)},
    {FT_CCT_OP_SET_SHADING_TABLE_POLYCOEF, 0},

    {FT_CCT_OP_AF_BRECKET_STEP, 0},
    {FT_CCT_OP_AE_BRECKET_STEP, 0},
    {FT_CCT_OP_AF_SET_AFMODE, 0},
    {FT_CCT_OP_AF_AUTOFOCUS, 0},
    {FT_CCT_OP_AF_FULL_SCAN_SET_INTERVAL, 0},
    {FT_CCT_OP_AF_FULL_SCAN_SET_DACSTEP, 0},
    {FT_CCT_OP_AF_FULL_SCAN_TRIGGER, 0},
    {FT_CCT_OP_AF_SET_AREA, 0},
    {FT_CCT_OP_FLASH_CALIBRATION, 0},
    {FT_CCT_OP_AE_SET_CAPTURE_ISO, 0},
    {FT_CCT_OP_AE_SET_CAPTURE_SENSOR_GAIN, 0},
    {FT_CCT_OP_AE_APPLY_CAPTURE_AE_PARAM, 0},
    {FT_CCT_OP_AE_SET_CAPTURE_EXP_TIME_US, 0},
    {FT_CCT_OP_AE_SET_VHDR_RATIO, 0},
    {FT_CCT_OP_AE_SET_AE_MODE, 0},
    {FT_CCT_OP_AWB_SET_MTK_ENABLE, 0},
    {FT_CCT_OP_AWB_SET_SENSOR_ENABLE, 0},
    {FT_CCT_OP_AE_EV_CALIBRATION, 0},
    {FT_CCT_OP_SET_RESULT_FILE_PATH, 0},
    {FT_CCT_OP_AE_BRECKET_STEP_HIGH_PERSION_EV, 0},
    {FT_CCT_OP_AE_LOCK_EXPOSURE, 0},
    {FT_CCT_OP_UPDATE_CAPTURE_PARAMS, 0}

    //   {  FT_CCT_OP_ISP_GET_NVRAM_NUMBER, CCT_NVRAM_STRUCT_MAXIMUM *
    //   sizeof(MINT32) }, {  FT_CCT_OP_ISP_GET_NVRAM_DATA,             0 },
    //   {  FT_CCT_OP_ISP_SET_NVRAM_DATA,             0 },
    //   {  FT_CCT_OP_ISP_SAVE_NVRAM_DATA,            0 },
};

MINT32 giCctNvramCmdOutBufSize[CCT_NVRAM_DATA_ENUM_MAX][2] = {
    {CCT_NVRAM_DATA_LSC_PARA, sizeof(winmo_cct_shading_comp_struct)},
    {CCT_NVRAM_DATA_LSC_TABLE, sizeof(CCT_SHADING_TAB_STRUCT)},
    {CCT_NVRAM_DATA_LSC, sizeof(NVRAM_CAMERA_SHADING_STRUCT)},
    {CCT_NVRAM_DATA_AE_PLINE, sizeof(AE_PLINETABLE_T)},
    {CCT_NVRAM_DATA_AE,
     sizeof(AE_NVRAM_T) *
         CAM_SCENARIO_NUM},  // need to support 7 scenarios ... Done
    {CCT_NVRAM_DATA_AF,
     sizeof(NVRAM_LENS_PARA_STRUCT)},  // need to support 7 scenarios
    {CCT_NVRAM_DATA_AWB,
     sizeof(AWB_NVRAM_T) *
         CAM_SCENARIO_NUM},  // need to support 7 scenarios ... Done
    {CCT_NVRAM_DATA_ISP, sizeof(NVRAM_CAMERA_ISP_PARAM_STRUCT)},
    {CCT_NVRAM_DATA_FEATURE, sizeof(NVRAM_CAMERA_FEATURE_STRUCT)},
//    {CCT_NVRAM_DATA_STROBE, sizeof(NVRAM_CAMERA_STROBE_STRUCT)},
//    {CCT_NVRAM_DATA_FLASH_AWB, sizeof(FLASH_AWB_NVRAM_T)},
//    {CCT_NVRAM_DATA_FLASH_CALIBRATION,
//     sizeof(NVRAM_CAMERA_FLASH_CALIBRATION_STRUCT)},
    {CCT_NVRAM_DATA_3A, sizeof(NVRAM_CAMERA_3A_STRUCT)}};

#ifdef mt6775
MINT32 giCctNvramNumber[0][0] = {};
#else
MINT32 giCctNvramNumber[CCT_NVRAM_STRUCT_MAXIMUM][2] = {
    {CCT_NVRAM_STRUCT_SIZE_SHADING, sizeof(NVRAM_CAMERA_SHADING_STRUCT)},
    {CCT_NVRAM_STRUCT_SIZE_AE_PLINE, sizeof(AE_PLINETABLE_T)},
    {CCT_NVRAM_STRUCT_SIZE_LENS_PARA, sizeof(NVRAM_LENS_PARA_STRUCT)},
    {CCT_NVRAM_STRUCT_SIZE_ISP_PARAM, sizeof(NVRAM_CAMERA_ISP_PARAM_STRUCT)},
    {CCT_NVRAM_STRUCT_SIZE_FEATURE, sizeof(NVRAM_CAMERA_FEATURE_STRUCT)},
//    {CCT_NVRAM_STRUCT_SIZE_STROBE, sizeof(NVRAM_CAMERA_STROBE_STRUCT)},
//    {CCT_NVRAM_STRUCT_SIZE_FLASH_CALIBRATION,
//     sizeof(NVRAM_CAMERA_FLASH_CALIBRATION_STRUCT)},
    {CCT_NVRAM_STRUCT_SIZE_3A, sizeof(NVRAM_CAMERA_3A_STRUCT)},
};
#endif

void setPropInt(const char* key, const int value) {
  char sValue[20] = {'\0'};
  if (snprintf(sValue, sizeof(sValue), "%d", value) < 0) {
    MY_LOGE("snprintf fail!");
  }
  int ret = NSCam::Utils::Properties::property_set(key, sValue);
  MY_LOGD("setprop(%d), %s / %s", ret, key, sValue);
}

CctHandle* CctHandle::createInstance(IMGSENSOR_SENSOR_IDX eSensorEnum) {
  int err;
  NvramDrvBase* pnvram_drv;

  MY_LOGD("CctHandle createInstance +");
  pnvram_drv = NvramDrvBase::createInstance();

  // NvBufUtil::getInstance().setAndroidMode(0);
  MUINT32 sensorDev = NS3Av3::mapSensorIdxToDev(eSensorEnum);

  MY_LOGD("CctHandle createInstance -");
  return new CctHandle(pnvram_drv, eSensorEnum);
}

void CctHandle::destroyInstance() {
  delete this;
}

CctHandle::CctHandle(NvramDrvBase* pnvram_drv,
                     MUINT32 sensor_id)
    : rawStride(0),
      rawWidth(0),
      rawHeight(0),
      rawBitDepth(0),
      rawColorOrder(0),
      rawUnpackBuf(NULL),
      unpackBufSize(0),
      packFileSize(0),
      capturCallBack(NULL),
      m_eSensorEnum((IMGSENSOR_SENSOR_IDX)sensor_id),
      m_bGetSensorStaticInfo(MFALSE),
      m_pIHal3A(NULL),
      m_pNvramDrv(pnvram_drv) {
  MY_LOGD("CctHandle construct +");
  MY_LOGD("SensorIdx (%d) is used", m_eSensorEnum);

  m_sensorIdx = m_eSensorEnum;
  m_sensorDev = NS3Av3::mapSensorIdxToDev(m_sensorIdx);

  MY_LOGD("CctHandle construct -");
}

CctHandle::~CctHandle() {
  if (rawUnpackBuf) {
    free(rawUnpackBuf);
  }
}

void CctHandle::init(std::function<void(void*, MINT32)> capCB) {
  MY_LOGD("CctHandle init +");

  capturCallBack = capCB;
  MY_LOGD("save capturCallBack function");

  m_pIHal3A = mtk::hal3a::IHal3A::GetInstance(m_sensorIdx);
  MY_LOGD("CCT by sensorIdx(%d)", m_sensorIdx);

  if (!m_pIHal3A)
    MY_LOGE("IHal3A::GetInstance() fail! m_pIHal3A is NULL!");

  int ret = IAeMgr::getInstance().CCTOPAEHintCCTEnabled(m_sensorIdx);
  MY_LOGD("Hint AE that CCT is actived(%d), ret(%d)", m_sensorIdx, ret);

  MY_LOGD("CctHandle init -");
}

MINT32
CctHandle::cct_getSensorStaticInfo() {
  if (m_bGetSensorStaticInfo)
    return CCTIF_NO_ERROR;
  if (m_pIHal3A)
    m_pIHal3A->GetSensorStaticInfo(&m_SensorStaticInfo);
  m_bGetSensorStaticInfo = MTRUE;
  return SENSOR_NO_ERROR;
}

MINT32
CctHandle::cct_QuerySensor(MVOID* a_pCCTSensorInfoOut,
                           MUINT32* pRealParaOutLen) {
  MINT32 err = SENSOR_NO_ERROR;

  memset(reinterpret_cast<void*>(&m_SensorStaticInfo), 0x0,
         sizeof(NSCam::SensorStaticInfo));
  cct_getSensorStaticInfo();

  FT_CCT_ON_BOARD_SENSOR* pSensorEngInfoOut =
      reinterpret_cast<FT_CCT_ON_BOARD_SENSOR*>(a_pCCTSensorInfoOut);
  pSensorEngInfoOut->sensor_count = 1;

  pSensorEngInfoOut->sensor[0].type =
      m_SensorStaticInfo.sensorType;  // ACDK_Sensor.Type
  pSensorEngInfoOut->sensor[0].device_id =
      m_SensorStaticInfo.sensorDevID;  // ACDK_Sensor.DeviceId
  pSensorEngInfoOut->sensor[0].width = m_SensorStaticInfo.
      mode_stats[SENSOR_SCENARIO_ID_NORMAL_CAPTURE].cropInfo.w2_tg_size;
  pSensorEngInfoOut->sensor[0].height = m_SensorStaticInfo.
      mode_stats[SENSOR_SCENARIO_ID_NORMAL_CAPTURE].cropInfo.h2_tg_size;
  pSensorEngInfoOut->sensor[0].start_pixel_bayer_ptn =
      m_SensorStaticInfo.sensorFormatOrder;
                               // ACDK_Sensor.StartPixelBayerPtn =>
                               // AP_SENSOR_OUTPUT_FORMAT_RAW_R, ...
  pSensorEngInfoOut->sensor[0].grab_x_offset = 0;  // ACDK_Sensor.GrabXOffset
  pSensorEngInfoOut->sensor[0].grab_y_offset = 0;

  memset(&pSensorEngInfoOut->sensor[1], 0x0, sizeof(FT_CCT_SENSOR));
  memset(&pSensorEngInfoOut->sensor[2], 0x0, sizeof(FT_CCT_SENSOR));
  memset(&pSensorEngInfoOut->sensor[3], 0x0, sizeof(FT_CCT_SENSOR));

  *pRealParaOutLen = sizeof(FT_CCT_ON_BOARD_SENSOR);

  return err;
}

MINT32
CctHandle::cct_GetSensorRes(MVOID* pCCTSensorResOut, MUINT32* pRealParaOutLen) {
  MINT32 err = SENSOR_NO_ERROR;

  cct_getSensorStaticInfo();

  ACDK_CCT_SENSOR_RESOLUTION_STRUCT* pSensorResolution =
      reinterpret_cast<ACDK_CCT_SENSOR_RESOLUTION_STRUCT*>(pCCTSensorResOut);
  pSensorResolution->SensorPreviewWidth = m_SensorStaticInfo.
          mode_stats[SENSOR_SCENARIO_ID_NORMAL_PREVIEW].cropInfo.w2_tg_size;
  pSensorResolution->SensorPreviewHeight = m_SensorStaticInfo.
          mode_stats[SENSOR_SCENARIO_ID_NORMAL_PREVIEW].cropInfo.h2_tg_size;
  pSensorResolution->SensorFullWidth = m_SensorStaticInfo.
          mode_stats[SENSOR_SCENARIO_ID_NORMAL_CAPTURE].cropInfo.w2_tg_size;
  pSensorResolution->SensorFullHeight = m_SensorStaticInfo.
          mode_stats[SENSOR_SCENARIO_ID_NORMAL_CAPTURE].cropInfo.h2_tg_size;
  pSensorResolution->SensorVideoWidth = m_SensorStaticInfo.
          mode_stats[SENSOR_SCENARIO_ID_NORMAL_VIDEO].cropInfo.w2_tg_size;
  pSensorResolution->SensorVideoHeight = m_SensorStaticInfo.
          mode_stats[SENSOR_SCENARIO_ID_NORMAL_VIDEO].cropInfo.h2_tg_size;
  pSensorResolution->SensorVideo1Width = m_SensorStaticInfo.
          mode_stats[SENSOR_SCENARIO_ID_HIGHSPEED_VIDEO].cropInfo.w2_tg_size;
  pSensorResolution->SensorVideo1Height = m_SensorStaticInfo.
          mode_stats[SENSOR_SCENARIO_ID_HIGHSPEED_VIDEO].cropInfo.h2_tg_size;
  pSensorResolution->SensorVideo2Width = m_SensorStaticInfo.
          mode_stats[SENSOR_SCENARIO_ID_SLIM_VIDEO].cropInfo.w2_tg_size;
  pSensorResolution->SensorVideo2Height = m_SensorStaticInfo.
          mode_stats[SENSOR_SCENARIO_ID_SLIM_VIDEO].cropInfo.h2_tg_size;
  pSensorResolution->SensorCustom1Width = m_SensorStaticInfo.
          mode_stats[SENSOR_SCENARIO_ID_CUSTOM1].cropInfo.w2_tg_size;
  pSensorResolution->SensorCustom1Height = m_SensorStaticInfo.
          mode_stats[SENSOR_SCENARIO_ID_CUSTOM1].cropInfo.h2_tg_size;
  pSensorResolution->SensorCustom2Width = m_SensorStaticInfo.
          mode_stats[SENSOR_SCENARIO_ID_CUSTOM2].cropInfo.w2_tg_size;
  pSensorResolution->SensorCustom2Height = m_SensorStaticInfo.
          mode_stats[SENSOR_SCENARIO_ID_CUSTOM2].cropInfo.h2_tg_size;
  pSensorResolution->SensorCustom3Width = m_SensorStaticInfo.
          mode_stats[SENSOR_SCENARIO_ID_CUSTOM3].cropInfo.w2_tg_size;
  pSensorResolution->SensorCustom3Height = m_SensorStaticInfo.
          mode_stats[SENSOR_SCENARIO_ID_CUSTOM3].cropInfo.h2_tg_size;
  pSensorResolution->SensorCustom4Width = m_SensorStaticInfo.
          mode_stats[SENSOR_SCENARIO_ID_CUSTOM4].cropInfo.w2_tg_size;
  pSensorResolution->SensorCustom4Height = m_SensorStaticInfo.
          mode_stats[SENSOR_SCENARIO_ID_CUSTOM4].cropInfo.h2_tg_size;
  pSensorResolution->SensorCustom5Width = m_SensorStaticInfo.
          mode_stats[SENSOR_SCENARIO_ID_CUSTOM5].cropInfo.w2_tg_size;
  pSensorResolution->SensorCustom5Height = m_SensorStaticInfo.
          mode_stats[SENSOR_SCENARIO_ID_CUSTOM5].cropInfo.h2_tg_size;

  printf("[CCTOPGetSensorRes] PreviewWidth = %d, PreviewHeight = %d\n",
         pSensorResolution->SensorPreviewWidth,
         pSensorResolution->SensorPreviewHeight);
  printf("[CCTOPGetSensorRes] SensorFullWidth = %d, SensorFullHeight = %d\n",
         pSensorResolution->SensorFullWidth,
         pSensorResolution->SensorFullHeight);
  printf("[CCTOPGetSensorRes] SensorVideoWidth = %d, SensorVideoHeight = %d\n",
         pSensorResolution->SensorVideoWidth,
         pSensorResolution->SensorVideoHeight);
  printf(
      "[CCTOPGetSensorRes] SensorVideo1Width = %d, SensorVideo1Height = %d\n",
      pSensorResolution->SensorVideo1Width,
      pSensorResolution->SensorVideo1Height);
  printf(
      "[CCTOPGetSensorRes] SensorVideo2Width = %d, SensorVideo2Height = %d\n",
      pSensorResolution->SensorVideo2Width,
      pSensorResolution->SensorVideo2Height);
  printf(
      "[CCTOPGetSensorRes] SensorCustom1Width = %d, SensorCustom1Height = %d\n",
      pSensorResolution->SensorCustom1Width,
      pSensorResolution->SensorCustom1Height);
  printf(
      "[CCTOPGetSensorRes] SensorCustom2Width = %d, SensorCustom2Height = %d\n",
      pSensorResolution->SensorCustom2Width,
      pSensorResolution->SensorCustom2Height);
  printf(
      "[CCTOPGetSensorRes] SensorCustom3Width = %d, SensorCustom3Height = %d\n",
      pSensorResolution->SensorCustom3Width,
      pSensorResolution->SensorCustom3Height);
  printf(
      "[CCTOPGetSensorRes] SensorCustom4Width = %d, SensorCustom4Height = %d\n",
      pSensorResolution->SensorCustom4Width,
      pSensorResolution->SensorCustom4Height);
  printf(
      "[CCTOPGetSensorRes] SensorCustom5Width = %d, SensorCustom5Height = %d\n",
      pSensorResolution->SensorCustom5Width,
      pSensorResolution->SensorCustom5Height);

  MY_LOGD("[CCTOPGetSensorRes] PreviewWidth = %d, PreviewHeight = %d\n",
          pSensorResolution->SensorPreviewWidth,
          pSensorResolution->SensorPreviewHeight);
  MY_LOGD("[CCTOPGetSensorRes] SensorFullWidth = %d, SensorFullHeight = %d\n",
          pSensorResolution->SensorFullWidth,
          pSensorResolution->SensorFullHeight);
  MY_LOGD("[CCTOPGetSensorRes] SensorVideoWidth = %d, SensorVideoHeight = %d\n",
          pSensorResolution->SensorVideoWidth,
          pSensorResolution->SensorVideoHeight);
  MY_LOGD(
      "[CCTOPGetSensorRes] SensorVideo1Width = %d, SensorVideo1Height = %d\n",
      pSensorResolution->SensorVideo1Width,
      pSensorResolution->SensorVideo1Height);
  MY_LOGD(
      "[CCTOPGetSensorRes] SensorVideo2Width = %d, SensorVideo2Height = %d\n",
      pSensorResolution->SensorVideo2Width,
      pSensorResolution->SensorVideo2Height);
  MY_LOGD(
      "[CCTOPGetSensorRes] SensorCustom1Width = %d, SensorCustom1Height = %d\n",
      pSensorResolution->SensorCustom1Width,
      pSensorResolution->SensorCustom1Height);
  MY_LOGD(
      "[CCTOPGetSensorRes] SensorCustom2Width = %d, SensorCustom2Height = %d\n",
      pSensorResolution->SensorCustom2Width,
      pSensorResolution->SensorCustom2Height);
  MY_LOGD(
      "[CCTOPGetSensorRes] SensorCustom3Width = %d, SensorCustom3Height = %d\n",
      pSensorResolution->SensorCustom3Width,
      pSensorResolution->SensorCustom3Height);
  MY_LOGD(
      "[CCTOPGetSensorRes] SensorCustom4Width = %d, SensorCustom4Height = %d\n",
      pSensorResolution->SensorCustom4Width,
      pSensorResolution->SensorCustom4Height);
  MY_LOGD(
      "[CCTOPGetSensorRes] SensorCustom5Width = %d, SensorCustom5Height = %d\n",
      pSensorResolution->SensorCustom5Width,
      pSensorResolution->SensorCustom5Height);

  *pRealParaOutLen = sizeof(ACDK_CCT_SENSOR_RESOLUTION_STRUCT);

  return err;
}

MINT32
CctHandle::cct_ReadSensorReg(MVOID* puParaIn,
                             MVOID* puParaOut,
                             MUINT32* pu4RealParaOutLen) {
  MINT32 err = SENSOR_NO_ERROR;
  ACDK_SENSOR_FEATURE_ENUM eSensorFeature = SENSOR_FEATURE_GET_REGISTER;
  PACDK_CCT_REG_RW_STRUCT pSensorRegInfoIn = (PACDK_CCT_REG_RW_STRUCT)puParaIn;
  PACDK_CCT_REG_RW_STRUCT pSensorRegInfoOut =
      (PACDK_CCT_REG_RW_STRUCT)puParaOut;
  MUINT32 Data[2], sensorParaLen;
  // IHalSensor* pHalSensorObj;

  MY_LOGD("[ACDK_CCT_OP_READ_SENSOR_REG]\n");

  Data[0] = pSensorRegInfoIn->RegAddr;
  Data[1] = 0;

  sensorParaLen = 2 * sizeof(MUINT32);

  // Sensor hal init
  // IHalSensorList* const pIHalSensorList = IHalSensorList::get();
  // CAM_ULOG_ASSERT(Utils::ULog::MOD_ISP_MGR, pIHalSensorList != nullptr,
  // "[%s]: make HAL sensor list fail!", __FUNCTION__);
  // pHalSensorObj = pIHalSensorList->createSensor("cct_sensor_access", 0);

  // if (pHalSensorObj == NULL) {
  // MY_LOGE("[AAA Sensor Mgr] Can not create SensorHal obj\n");
  // return SENSOR_INVALID_SENSOR;
  // }

  // err = pHalSensorObj->sendCommand(
  // m_sensorDev, SENSOR_CMD_SET_CCT_FEATURE_CONTROL,
  // (MUINTPTR)&eSensorFeature, (MUINTPTR)&Data[0], (MUINTPTR)&sensorParaLen);

  pSensorRegInfoOut->RegAddr = pSensorRegInfoIn->RegAddr;
  pSensorRegInfoOut->RegData = Data[1];

  *pu4RealParaOutLen = sizeof(ACDK_CCT_REG_RW_STRUCT);

  if (err != SENSOR_NO_ERROR) {
    MY_LOGE("[CCTOReadSensorReg() error]\n");
    return err;
  }

  MY_LOGD("[CCTOReadSensorReg] regAddr = %x, regData = %x\n", Data[0], Data[1]);

  return err;
}

/*******************************************************************************
 *
 ***************************************************************************/
MINT32
CctHandle::cct_WriteSensorReg(MVOID* puParaIn) {
  MINT32 err = SENSOR_NO_ERROR;
  ACDK_SENSOR_FEATURE_ENUM eSensorFeature = SENSOR_FEATURE_SET_REGISTER;
  PACDK_CCT_REG_RW_STRUCT pSensorRegInfoIn = (PACDK_CCT_REG_RW_STRUCT)puParaIn;
  MUINT32 Data[2], sensorParaLen;
  // IHalSensor* pHalSensorObj;

  MY_LOGD("[ACDK_CCT_OP_WRITE_SENSOR_REG]\n");

  Data[0] = pSensorRegInfoIn->RegAddr;
  Data[1] = pSensorRegInfoIn->RegData;

  sensorParaLen = 2 * sizeof(MUINT32);

  // Sensor hal init
  // IHalSensorList* const pIHalSensorList = IHalSensorList::get();
  // CAM_ULOG_ASSERT(Utils::ULog::MOD_ISP_MGR, pIHalSensorList != nullptr,
  // "[%s]: make HAL sensor list fail!", __FUNCTION__);
  // pHalSensorObj = pIHalSensorList->createSensor("cct_sensor_access", 0);

  // if (pHalSensorObj == NULL) {
  // MY_LOGE("[AAA Sensor Mgr] Can not create SensorHal obj\n");
  // return SENSOR_INVALID_SENSOR;
  // }

  // err = pHalSensorObj->sendCommand(
  // m_sensorDev, SENSOR_CMD_SET_CCT_FEATURE_CONTROL,
  // (MUINTPTR)&eSensorFeature, (MUINTPTR)&Data[0], (MUINTPTR)&sensorParaLen);

  if (err != SENSOR_NO_ERROR) {
    MY_LOGE("[CCTOPWriteSensorReg() error]\n");
    return err;
  }

  MY_LOGD("[CCTOPWriteSensorReg] regAddr = %x, regData = %x\n", Data[0],
          Data[1]);

  return err;
}

/* setIspOnOff */
MVOID
CctHandle::setIspOnOff_OBC(MBOOL const /* fgOn */) {}

MVOID
CctHandle::setIspOnOff_BPC(MBOOL const /* fgOn */) {}

MVOID
CctHandle::setIspOnOff_DM(MBOOL const /* fgOn */) {}

MVOID
CctHandle::setIspOnOff_LDNR(MBOOL const /* fgOn */) {}

MVOID
CctHandle::setIspOnOff_CCM(MBOOL const /* fgOn */) {}

MVOID
CctHandle::setIspOnOff_YNR(MBOOL const /* fgOn */) {}

MVOID
CctHandle::setIspOnOff_GGM(MBOOL const /* fgOn */) {}

MVOID
CctHandle::setIspOnOff_EE(MBOOL const /* fgOn */) {}

MVOID
CctHandle::setIspOnOff_CNR(MBOOL const /* fgOn */) {}

MVOID
CctHandle::setIspOnOff_COLOR(MBOOL const /* fgOn */) {}

MVOID
CctHandle::setIspOnOff_LPCNR(MBOOL const /* fgOn */) {}

/* getIspOnOff */
MBOOL
CctHandle::getIspOnOff_OBC() const {
  return false;
}

MBOOL
CctHandle::getIspOnOff_BPC() const {
  return false;
}

MBOOL
CctHandle::getIspOnOff_DM() const {
  return false;
}

MBOOL
CctHandle::getIspOnOff_LDNR() const {
  return false;
}

MBOOL
CctHandle::getIspOnOff_CCM() const {
  return false;
}

MBOOL
CctHandle::getIspOnOff_YNR() const {
  return false;
}

MBOOL
CctHandle::getIspOnOff_GGM() const {
  return false;
}

MBOOL
CctHandle::getIspOnOff_EE() const {
  return false;
}

MBOOL
CctHandle::getIspOnOff_CNR() const {
  return false;
}

MBOOL
CctHandle::getIspOnOff_COLOR() const {
  return false;
}

MBOOL
CctHandle::getIspOnOff_LPCNR() const {
  return false;
}

MINT32
CctHandle::setIspOnOff(MUINT32 const u4Category, MBOOL const fgOn) {
#define SET_ISP_ON_OFF(_category)                \
  case ISP_CATEGORY_##_category:                 \
    setIspOnOff_##_category(fgOn);               \
    MY_LOGD("[setIspOnOff] < %s >", #_category); \
    break

  switch (u4Category) {
    SET_ISP_ON_OFF(OBC);
    SET_ISP_ON_OFF(BPC);
    SET_ISP_ON_OFF(DM);
    SET_ISP_ON_OFF(LDNR);
    SET_ISP_ON_OFF(CCM);
    SET_ISP_ON_OFF(YNR);
    SET_ISP_ON_OFF(GGM);
    SET_ISP_ON_OFF(EE);
    SET_ISP_ON_OFF(CNR);
    SET_ISP_ON_OFF(COLOR);
    SET_ISP_ON_OFF(LPCNR);

    default:
      MY_LOGE("[setIspOnOff] Unsupported Category(%d)", u4Category);
      return CCTIF_BAD_PARAM;
  }
  MY_LOGD("[%s] (u4Category, fgOn) = (%d, %d)", __FUNCTION__, u4Category, fgOn);
  return CCTIF_NO_ERROR;
}

MINT32
CctHandle::getIspOnOff(MUINT32 const u4Category, MBOOL& rfgOn) const {
#define GET_ISP_ON_OFF(_category)                \
  case ISP_CATEGORY_##_category:                 \
    MY_LOGD("[getIspOnOff] < %s >", #_category); \
    rfgOn = getIspOnOff_##_category();           \
    break

  switch (u4Category) {
    GET_ISP_ON_OFF(OBC);
    GET_ISP_ON_OFF(BPC);
    GET_ISP_ON_OFF(DM);
    GET_ISP_ON_OFF(LDNR);
    GET_ISP_ON_OFF(CCM);
    GET_ISP_ON_OFF(YNR);
    GET_ISP_ON_OFF(GGM);
    GET_ISP_ON_OFF(EE);
    GET_ISP_ON_OFF(CNR);
    GET_ISP_ON_OFF(COLOR);
    GET_ISP_ON_OFF(LPCNR);

    default:
      MY_LOGE("[getIspOnOff] Unsupported Category(%d)", u4Category);
      return CCTIF_BAD_PARAM;
  }
  MY_LOGD("[%s] (u4Category, rfgOn) = (%d, %d)", __FUNCTION__, u4Category,
          rfgOn);
  return CCTIF_NO_ERROR;
}

MINT32
CctHandle::cct_HandleSensorOp(CCT_OP_ID op,
                              MUINT32 u4ParaInLen,
                              MUINT8* puParaIn,
                              MUINT32 u4ParaOutLen,
                              MUINT8* puParaOut,
                              MUINT32* pu4RealParaOutLen) {
  MINT32 err = CCTIF_NO_ERROR;
  MY_LOGD(
      "[%s] op(%d), u4ParaInLen(%d), puParaIn(%p), u4ParaOutLen(%d), "
      "puParaOut(%p), pu4RealParaOutLen(%p)",
      __FUNCTION__, op, u4ParaInLen, puParaIn, u4ParaOutLen, puParaOut,
      pu4RealParaOutLen);

  char cmd[1024] = {'\0'};
  char val[1024] = {'\0'};
  switch (op) {
    case FT_CCT_OP_GET_SENSOR:
      if (u4ParaOutLen == sizeof(FT_CCT_ON_BOARD_SENSOR) && puParaOut != NULL) {
        err = cct_QuerySensor(puParaOut, pu4RealParaOutLen);
      } else {
        err = CCTIF_BAD_PARAM;
        *pu4RealParaOutLen = 0;
      }
      break;
    case FT_CCT_OP_SWITCH_SENSOR:
      break;
    case FT_CCT_OP_SET_SENSOR_REG:
      if (u4ParaInLen == sizeof(ACDK_CCT_REG_RW_STRUCT) && puParaIn != NULL)
        err = cct_WriteSensorReg(puParaIn);
      else
        err = CCTIF_BAD_PARAM;
      *pu4RealParaOutLen = 0;
      break;
    case FT_CCT_OP_GET_SENSOR_REG:
      if (u4ParaInLen == sizeof(ACDK_CCT_REG_RW_STRUCT) && puParaIn != NULL &&
          puParaOut != NULL) {
        err = cct_ReadSensorReg(puParaIn, puParaOut, pu4RealParaOutLen);
      } else {
        err = CCTIF_BAD_PARAM;
        *pu4RealParaOutLen = 0;
      }
      break;
    case FT_CCT_OP_LSC_GET_SENSOR_RESOLUTION:
      if (puParaOut != NULL) {
        err = cct_GetSensorRes(puParaOut, pu4RealParaOutLen);
      } else {
        err = CCTIF_BAD_PARAM;
        *pu4RealParaOutLen = 0;
      }
      break;
    case FT_CCT_OP_GET_SENSOR_MODE_NUM:
      if (puParaOut != NULL) {
        *reinterpret_cast<MINT32*>(puParaOut) = 3;
        *pu4RealParaOutLen = 4;
      }
      break;
    case FT_CCT_OP_TEST_SET_PROP:  // cmd for test only
      if (puParaIn != NULL && u4ParaInLen > 0) {
        MINT32 cmdlen;

        cmdlen = strlen(reinterpret_cast<char*>(puParaIn));

        strncpy(cmd, reinterpret_cast<char*>(puParaIn), 1024);
        cmd[1023] = '\0';
        strncpy(val, reinterpret_cast<char*>(puParaIn + cmdlen + 1), 1024);
        val[1023] = '\0';
        MY_LOGD("Property %s set to %s", cmd, val);
        // property_set(cmd, val);
      } else {
        err = CCTIF_BAD_PARAM;
      }
      *pu4RealParaOutLen = 0;
      break;
    case FT_CCT_OP_TEST_GET_PROP:  // cmd for test only
      if (puParaIn != NULL && u4ParaInLen > 0) {
        MINT32 cmdlen;

        cmdlen = strlen(reinterpret_cast<char*>(puParaIn));

        strncpy(cmd, reinterpret_cast<char*>(puParaIn), cmdlen);
        cmd[1023] = '\0';
        // property_get(cmd, val, NULL);
        MY_LOGD("Property %s is %s", cmd, val);
      } else {
        err = CCTIF_BAD_PARAM;
      }
      *pu4RealParaOutLen = 0;
      break;
    default:
      MY_LOGD("Not support cmd %d", (int)op);
      break;
  }
  return err;
}

MINT32
CctHandle::cct_Handle3AOp(CCT_OP_ID op,
                          MUINT32 u4ParaInLen,
                          MUINT8* puParaIn,
                          MUINT32 u4ParaOutLen,
                          MUINT8* puParaOut,
                          MUINT32* pu4RealParaOutLen) {
  MY_LOGD(
      "[%s] op(%d), u4ParaInLen(%d), puParaIn(%p), u4ParaOutLen(%d), "
      "puParaOut(%p), pu4RealParaOutLen(%p)",
      __FUNCTION__, op, u4ParaInLen, puParaIn, u4ParaOutLen, puParaOut,
      pu4RealParaOutLen);

  int ret;
  MINT32 err = CCTIF_NO_ERROR;
  MINT32* i32In = NULL;
  MUINT32 mode;
  MBOOL enable;

  switch (op) {
    case FT_CCT_OP_AE_GET_ON_OFF:
      if (puParaOut != NULL) {
        err = IAeMgr::getInstance()
                  .CCTOPAEGetEnableInfo(m_sensorIdx,
                                        reinterpret_cast<MINT32*>(puParaOut),
                                        pu4RealParaOutLen);
      } else {
        err = CCTIF_BAD_PARAM;
        *pu4RealParaOutLen = 0;
      }
      break;
    case FT_CCT_OP_AE_SET_ON_OFF:
      if (u4ParaInLen == sizeof(MBOOL)) {
        enable = (MBOOL)*puParaIn;
        if (enable) {
          setPropInt("vendor.debug.ae_mgr.preview.update", 0);
          MY_LOGD("set normal mode");
        } else {
          ACDK_AE_MODE_CFG_T aeCfg = {};
          MUINT32 paraLen = 0;
          IAeMgr::getInstance()
              .CCTOPAEGetExpParam(m_sensorIdx,
                                  reinterpret_cast<VOID*>(&aeCfg),
                                  reinterpret_cast<VOID*>(&aeCfg), &paraLen);
          setPropInt("vendor.debug.ae_mgr.shutter", aeCfg.u4Eposuretime);
          setPropInt("vendor.debug.ae_mgr.sensorgain", aeCfg.u4AfeGain);
          setPropInt("vendor.debug.ae_mgr.ispgain", aeCfg.u4IspGain);
          setPropInt("vendor.debug.ae_mgr.preview.update", 1);
          MY_LOGD("set meta mode");
        }
        err = 0;
      } else {
        err = CCTIF_BAD_PARAM;
      }
      *pu4RealParaOutLen = 0;
      break;
    case FT_CCT_OP_AE_GET_METERING_MODE:
      if (puParaOut != NULL) {
        err = IAeMgr::getInstance()
                  .CCTOPAEGetMeteringMode(m_sensorIdx,
                                          reinterpret_cast<MINT32*>(puParaOut),
                                          pu4RealParaOutLen);
      } else {
        err = CCTIF_BAD_PARAM;
        *pu4RealParaOutLen = 0;
      }
      break;
    case FT_CCT_OP_AE_SET_METERING_MODE:
      if (u4ParaInLen == sizeof(MINT32) && puParaIn != NULL) {
        i32In = reinterpret_cast<MINT32*>(puParaIn);
        err = IAeMgr::getInstance().CCTOPAESetMeteringMode(m_sensorIdx, *i32In);
      } else {
        err = CCTIF_BAD_PARAM;
      }
      *pu4RealParaOutLen = 0;
      break;
    case FT_CCT_OP_AE_GET_SCENE_MODE:
      if (puParaOut != NULL) {
        err = IAeMgr::getInstance()
                  .CCTOPAEGetAEScene(m_sensorIdx,
                                     reinterpret_cast<MINT32*>(puParaOut),
                                     pu4RealParaOutLen);
      } else {
        err = CCTIF_BAD_PARAM;
        *pu4RealParaOutLen = 0;
      }
      break;
    case FT_CCT_OP_AE_SET_SCENE_MODE:
      if (u4ParaInLen == sizeof(MINT32) && puParaIn != NULL) {
        i32In = reinterpret_cast<MINT32*>(puParaIn);
        err = IAeMgr::getInstance().CCTOPAESetAEScene(m_sensorIdx, *i32In);
      } else {
        err = CCTIF_BAD_PARAM;
      }
      *pu4RealParaOutLen = 0;
      break;
    case FT_CCT_OP_AE_GET_AUTO_PARA:
      if (puParaOut != NULL) {
        err = IAeMgr::getInstance()
                  .CCTOPAEGetExpParam(m_sensorIdx,
                                      reinterpret_cast<VOID*>(puParaIn),
                                      reinterpret_cast<VOID*>(puParaOut),
                                      pu4RealParaOutLen);
      } else {
        err = CCTIF_BAD_PARAM;
        *pu4RealParaOutLen = 0;
      }
      break;
    case FT_CCT_OP_AE_SET_AUTO_PARA:
      if (u4ParaInLen == sizeof(ACDK_AE_MODE_CFG_T)) {
        ACDK_AE_MODE_CFG_T ae_cfg =
            *reinterpret_cast<ACDK_AE_MODE_CFG_T*>(puParaIn);
        setPropInt("vendor.debug.ae_mgr.shutter", ae_cfg.u4Eposuretime);
        setPropInt("vendor.debug.ae_mgr.sensorgain", ae_cfg.u4AfeGain);
        setPropInt("vendor.debug.ae_mgr.ispgain", ae_cfg.u4IspGain);
      } else {
        err = CCTIF_BAD_PARAM;
      }
      err = 0;
      *pu4RealParaOutLen = 0;
      break;
    case FT_CCT_OP_AE_GET_CAPTURE_PARA:
      if (puParaOut != NULL) {
        err = IAeMgr::getInstance()
                  .CCTOGetCaptureParams(m_sensorIdx,
                                        reinterpret_cast<VOID*>(puParaOut));
        *pu4RealParaOutLen = sizeof(ACDK_AE_MODE_CFG_T);
      } else {
        err = CCTIF_BAD_PARAM;
        *pu4RealParaOutLen = 0;
      }
      break;
    case FT_CCT_OP_AE_SET_CAPTURE_PARA:
      if (u4ParaInLen == sizeof(ACDK_AE_MODE_CFG_T))
        err = IAeMgr::getInstance()
                  .CCTOSetCaptureParams(m_sensorIdx,
                                        reinterpret_cast<VOID*>(puParaIn));
      else
        err = CCTIF_BAD_PARAM;
      *pu4RealParaOutLen = 0;
      break;
    case FT_CCT_OP_AF_GET_RANGE:
      if (puParaOut != NULL) {
        // err = AfMgr::GetInstance(m_sensorIdx).CCTOPAFGetFocusRange( (VOID
        // *)puParaOut, pu4RealParaOutLen);
        typedef struct {
          MINT32 i4InfPos;
          MINT32 i4MacroPos;
        } FOCUS_RANGE_T;
        err = 0;  // just for build pass
        *(reinterpret_cast<FOCUS_RANGE_T*>(puParaOut)) = {0, 1023};
        *pu4RealParaOutLen = 8;
      } else {
        err = CCTIF_BAD_PARAM;
        *pu4RealParaOutLen = 0;
      }
      break;
    case FT_CCT_OP_AF_GET_POS:
      if (puParaOut != NULL) {
        // err = AfMgr::GetInstance(m_sensorIdx).CCTOPAFGetBestPos((MINT32
        // *)puParaOut, pu4RealParaOutLen);
        err = 0;  // just for build pass
        *(reinterpret_cast<MINT32*>(puParaOut)) = 777;
        *pu4RealParaOutLen = 4;
      } else {
        err = CCTIF_BAD_PARAM;
        *pu4RealParaOutLen = 0;
      }
      break;
    case FT_CCT_OP_AF_SET_POS:
      // if (u4ParaInLen == sizeof(MINT32) && puParaIn != NULL)
      // {
      // i32In = (MINT32 *)puParaIn;
      // err = 0;//just for build pass
      // }
      // else
      // err = CCTIF_BAD_PARAM;
      err = 0;
      *pu4RealParaOutLen = 0;
      break;
    case FT_CCT_OP_AWB_GET_ON_OFF:
      if (puParaOut != NULL) {
        err = !IAwbMgr::GetInstance().CCTOPAWBGetEnableInfo(m_sensorIdx,
                                      reinterpret_cast<MINT32*>(puParaOut),
                                      pu4RealParaOutLen);
      } else {
        err = CCTIF_BAD_PARAM;
        *pu4RealParaOutLen = 0;
      }
      break;
    case FT_CCT_OP_AWB_SET_ON_OFF:
      if (u4ParaInLen == sizeof(MBOOL)) {
        enable = (MBOOL)*puParaIn;
        if (enable)
          err = !IAwbMgr::GetInstance().CCTOPAWBEnable(m_sensorIdx);
        else
          err = !IAwbMgr::GetInstance().CCTOPAWBDisable(m_sensorIdx);
      } else {
        err = CCTIF_BAD_PARAM;
      }
      *pu4RealParaOutLen = 0;
      break;
    case FT_CCT_OP_AWB_GET_LIGHT_PROB:
      if (puParaOut != NULL) {
        err = !IAwbMgr::GetInstance().CCTOPAWBGetLightProb(m_sensorIdx,
                                      reinterpret_cast<VOID*>(puParaOut),
                                      pu4RealParaOutLen);
      } else {
        err = CCTIF_BAD_PARAM;
        *pu4RealParaOutLen = 0;
      }
      break;
    case FT_CCT_OP_AWB_GET_MODE:
      if (puParaOut != NULL) {
        err = !IAwbMgr::GetInstance().CCTOPAWBGetAWBMode(m_sensorIdx,
                                      reinterpret_cast<MINT32*>(puParaOut),
                                      pu4RealParaOutLen);
      } else {
        err = CCTIF_BAD_PARAM;
        *pu4RealParaOutLen = 0;
      }
      break;
    case FT_CCT_OP_AWB_SET_MODE:
      if (u4ParaInLen == sizeof(MINT32) && puParaIn != NULL) {
        i32In = reinterpret_cast<MINT32*>(puParaIn);
        if (*i32In < (MINT32)LIB3A_AWB_MODE_NUM)
          err = !IAwbMgr::GetInstance().CCTOPAWBSetAWBMode(m_sensorIdx, *i32In);
      } else {
        err = CCTIF_BAD_PARAM;
      }
      *pu4RealParaOutLen = 0;
      break;
    case FT_CCT_OP_AWB_GET_GAIN:
      if (puParaOut != NULL) {
        err = !IAwbMgr::GetInstance().CCTOPAWBGetAWBGain(m_sensorIdx,
                                      reinterpret_cast<VOID*>(puParaOut),
                                      pu4RealParaOutLen);
      } else {
        err = CCTIF_BAD_PARAM;
        *pu4RealParaOutLen = 0;
      }
      break;
    case FT_CCT_OP_AWB_SET_GAIN:
      if (u4ParaInLen == sizeof(AWB_GAIN_T))
        err = !IAwbMgr::GetInstance().CCTOPAWBSetAWBGain(m_sensorIdx,
                                      reinterpret_cast<VOID*>(puParaIn));
      else
        err = CCTIF_BAD_PARAM;
      *pu4RealParaOutLen = 0;
      break;
    default:
      MY_LOGD("Not support cmd %d", (int)op);
      break;
  }
  return err;
}

MINT32
CctHandle::cct_HandleIspOp(CCT_OP_ID op,
                           MUINT32 u4ParaInLen,
                           MUINT8* puParaIn,
                           MUINT32 u4ParaOutLen,
                           MUINT8* puParaOut,
                           MUINT32* pu4RealParaOutLen) {
  MBOOL ret = 0;
  MINT32 err = CCTIF_NO_ERROR;

  switch (op) {
    case FT_CCT_OP_GET_ID: {
      if (ISP_ID_TEXT_LENGTH != u4ParaOutLen || !pu4RealParaOutLen ||
          !puParaOut) {
        err = CCTIF_BAD_PARAM;
      } else {
        *pu4RealParaOutLen = 0;
        memset(reinterpret_cast<void*>(puParaOut), 0, ISP_ID_TEXT_LENGTH);

#ifdef PLATFORM_mt6873
        strncpy(reinterpret_cast<char*>(puParaOut), gb_MT6873_ISP_ID_TEXT,
                ISP_ID_TEXT_LENGTH);
#elif defined PLATFORM_mt8195
        strncpy(reinterpret_cast<char*>(puParaOut), gb_MT6873_ISP_ID_TEXT,
                ISP_ID_TEXT_LENGTH);
#elif defined PLATFORM_mt6853
        strncpy(reinterpret_cast<char*>(puParaOut), gb_MT6853_ISP_ID_TEXT,
                ISP_ID_TEXT_LENGTH);
#elif defined PLATFORM_mt6893
        strncpy(reinterpret_cast<char*>(uParaOut), gb_MT6893_ISP_ID_TEXT,
                ISP_ID_TEXT_LENGTH);
#elif defined PLATFORM_mt6833
        strncpy(reinterpret_cast<char*>(puParaOut), gb_MT6833_ISP_ID_TEXT,
                ISP_ID_TEXT_LENGTH);
#else
        strncpy(reinterpret_cast<char*>(puParaOut), gb_MT6885_ISP_ID_TEXT,
                ISP_ID_TEXT_LENGTH);
#endif
        puParaOut[ISP_ID_TEXT_LENGTH-1] = '\0';
        *pu4RealParaOutLen = ISP_ID_TEXT_LENGTH;
        MY_LOGD("( FT_CCT_OP_GET_ID ) done, ID:%s\n", (char*)(puParaOut));
      }
    } break;
    case FT_CCT_OP_ISP_GET_ON_OFF: {
      if (sizeof(CCT_ISP_CATEGORY_T) != u4ParaInLen || !puParaIn) {
        err = CCTIF_BAD_PARAM;
        break;
      }
      if (sizeof(ACDK_CCT_FUNCTION_ENABLE_STRUCT) != u4ParaOutLen ||
          !pu4RealParaOutLen || !puParaOut) {
        err = CCTIF_BAD_PARAM;
        break;
      }
      *pu4RealParaOutLen = 0;
      CCT_ISP_CATEGORY_T const eCategory =
          *reinterpret_cast<CCT_ISP_CATEGORY_T*>(puParaIn);
      MBOOL& rfgEnable =
          reinterpret_cast<ACDK_CCT_FUNCTION_ENABLE_STRUCT*>(puParaOut)->Enable;

      // err = getIspOnOff(eCategory, rfgEnable);
      rfgEnable = MTRUE;

      *pu4RealParaOutLen = sizeof(ACDK_CCT_FUNCTION_ENABLE_STRUCT);
      MY_LOGD("[-FT_CCT_OP_ISP_GET_ON_OFF] (eCategory, rfgEnable)=(%d, %d)",
              eCategory, rfgEnable);
    } break;
    case FT_CCT_OP_ISP_SET_ON_OFF: {
      MY_LOGD("[-FT_CCT_OP_ISP_SET_ON_OFF] size=%lu, %lu, %u, %p",
              sizeof(CCT_ISP_CATEGORY_T), sizeof(MBOOL), u4ParaInLen, puParaIn);
      if ((sizeof(CCT_ISP_CATEGORY_T) + sizeof(MBOOL)) != u4ParaInLen ||
          !puParaIn) {
        err = CCTIF_BAD_PARAM;
        break;
      }
      *pu4RealParaOutLen = 0;
      CCT_ISP_CATEGORY_T const eCategory =
          *reinterpret_cast<CCT_ISP_CATEGORY_T const*>(puParaIn);
      MBOOL enable = (MBOOL) * (puParaIn + 4);

      if (enable)
        err = setIspOnOff(eCategory, 1);
      else
        err = setIspOnOff(eCategory, 0);

      MY_LOGD("[-FT_CCT_OP_ISP_SET_ON_OFF] eCategory(%d), err(%x)", eCategory,
              err);
    } break;
    case FT_CCT_OP_ISP_GET_CCM_FIXED_ON_OFF: {
      MINT32 en = 0, dyccm = 0;

      MY_LOGD("[FT_CCT_OP_ISP_GET_CCM_FIXED_ON_OFF]\n");
      if (sizeof(ACDK_CCT_FUNCTION_ENABLE_STRUCT) != u4ParaOutLen ||
          !pu4RealParaOutLen || !puParaOut)
        return CCTIF_BAD_PARAM;
      *pu4RealParaOutLen = 0;
      reinterpret_cast<ACDK_CCT_FUNCTION_ENABLE_STRUCT*>(puParaOut)->Enable =
          en;
      *pu4RealParaOutLen = sizeof(ACDK_CCT_FUNCTION_ENABLE_STRUCT);
      err = CCTIF_NO_ERROR;

      MY_LOGD("( FT_CCT_OP_ISP_GET_CCM_FIXED_ON_OFF ) done, en=%d\n", en);
    } break;
    case FT_CCT_OP_ISP_SET_CCM_FIXED_ON_OFF: {
      if (puParaIn == NULL) {
        err = CCTIF_BAD_PARAM;
        break;
      }
      MBOOL enable = (MBOOL) * (puParaIn);
      MY_LOGD("CCM ON/OFF, DYNAMIC_BYPASS_MODE =%d", enable);

      MBOOL fgOn = MTRUE;
      MBOOL fgOff = MFALSE;
      if (enable) {
        MINT32 ret2 = 0;
        ret &= ret2;
      } else {
        MINT32 ret2 = 0;
        ret &= ret2;
      }

      *pu4RealParaOutLen = 0;
      err = CCTIF_NO_ERROR;
    } break;
    case FT_CCT_OP_ISP_GET_CCM_MATRIX: {
      if (sizeof(ACDK_CCT_CCM_STRUCT) != u4ParaOutLen || !pu4RealParaOutLen ||
          !puParaOut) {
        err = CCTIF_BAD_PARAM;
        break;
      }
      *pu4RealParaOutLen = 0;
      ACDK_CCT_CCM_STRUCT* const pDst =
          reinterpret_cast<ACDK_CCT_CCM_STRUCT*>(puParaOut);

      ISP_NVRAM_CCM_T ccm = {};
      MINT32 ccm_id =
          3;  // 3 means dip_ccm_a in V4L2, ISP_MGR_CCM::ECCM_D1 in isp_6s
      pDst->M11 = ccm.cnv_1.bits.CCM_CNV_00;  // ccm.conv0a.bits.G2G_CNV_00;
      pDst->M12 = ccm.cnv_1.bits.CCM_CNV_01;  // ccm.conv0a.bits.G2G_CNV_01;
      pDst->M13 = ccm.cnv_2.bits.CCM_CNV_02;  // ccm.conv0b.bits.G2G_CNV_02;
      pDst->M21 = ccm.cnv_3.bits.CCM_CNV_10;  // ccm.conv1a.bits.G2G_CNV_10;
      pDst->M22 = ccm.cnv_3.bits.CCM_CNV_11;  // ccm.conv1a.bits.G2G_CNV_11;
      pDst->M23 = ccm.cnv_4.bits.CCM_CNV_12;  // ccm.conv1b.bits.G2G_CNV_12;
      pDst->M31 = ccm.cnv_5.bits.CCM_CNV_20;  // ccm.conv2a.bits.G2G_CNV_20;
      pDst->M32 = ccm.cnv_5.bits.CCM_CNV_21;  // ccm.conv2a.bits.G2G_CNV_21;
      pDst->M33 = ccm.cnv_6.bits.CCM_CNV_22;  // ccm.conv2b.bits.G2G_CNV_22;

      *pu4RealParaOutLen = sizeof(ACDK_CCT_CCM_STRUCT);

      MY_LOGD("[ACDK_CCT_V2_OP_AWB_GET_CURRENT_CCM]\n");
      MY_LOGD("M11 0x%03X\n", pDst->M11);
      MY_LOGD("M12 0x%03X\n", pDst->M12);
      MY_LOGD("M13 0x%03X\n", pDst->M13);
      MY_LOGD("M21 0x%03X\n", pDst->M21);
      MY_LOGD("M22 0x%03X\n", pDst->M22);
      MY_LOGD("M23 0x%03X\n", pDst->M23);
      MY_LOGD("M31 0x%03X\n", pDst->M31);
      MY_LOGD("M32 0x%03X\n", pDst->M32);
      MY_LOGD("M33 0x%03X\n", pDst->M33);

      MY_LOGD("( FT_CCT_OP_ISP_GET_CCM_MATRIX ) done\n");
    } break;
    case FT_CCT_OP_ISP_SET_CCM_MATRIX: {
      if (sizeof(ACDK_CCT_CCM_STRUCT) != u4ParaInLen || !puParaIn) {
        err = CCTIF_BAD_PARAM;
        break;
      }
      *pu4RealParaOutLen = 0;
      MY_LOGD("[ACDK_CCT_V2_OP_AWB_SET_CURRENT_CCM]\n");

      ISP_NVRAM_CCM_T rDst;
      ACDK_CCT_CCM_STRUCT* const pSrc =
          reinterpret_cast<ACDK_CCT_CCM_STRUCT*>(puParaIn);
      /*
          rDst.conv0a.bits.G2G_CNV_00 = pSrc->M11;
          rDst.conv0a.bits.G2G_CNV_01 = pSrc->M12;
          rDst.conv0b.bits.G2G_CNV_02 = pSrc->M13;
          rDst.conv1a.bits.G2G_CNV_10 = pSrc->M21;
          rDst.conv1a.bits.G2G_CNV_11 = pSrc->M22;
          rDst.conv1b.bits.G2G_CNV_12 = pSrc->M23;
          rDst.conv2a.bits.G2G_CNV_20 = pSrc->M31;
          rDst.conv2a.bits.G2G_CNV_21 = pSrc->M32;
          rDst.conv2b.bits.G2G_CNV_22 = pSrc->M33;
      */
      rDst.cnv_1.bits.CCM_CNV_00 = pSrc->M11;
      rDst.cnv_1.bits.CCM_CNV_01 = pSrc->M12;
      rDst.cnv_2.bits.CCM_CNV_02 = pSrc->M13;
      rDst.cnv_3.bits.CCM_CNV_10 = pSrc->M21;
      rDst.cnv_3.bits.CCM_CNV_11 = pSrc->M22;
      rDst.cnv_4.bits.CCM_CNV_12 = pSrc->M23;
      rDst.cnv_5.bits.CCM_CNV_20 = pSrc->M31;
      rDst.cnv_5.bits.CCM_CNV_21 = pSrc->M32;
      rDst.cnv_6.bits.CCM_CNV_22 = pSrc->M33;

      MINT32 ccm_id_1 =
          0;  // 0 cam_ccm_r1 in V4L2, ISP_MGR_CCM::ECCM_R1 in isp_6s
      MINT32 ccm_id_2 =
          3;  // 3 means dip_ccm_a in V4L2, ISP_MGR_CCM::ECCM_D1 in isp_6s

      usleep(200000);
      MY_LOGD("M11 0x%03X", pSrc->M11);
      MY_LOGD("M12 0x%03X", pSrc->M12);
      MY_LOGD("M13 0x%03X", pSrc->M13);
      MY_LOGD("M21 0x%03X", pSrc->M21);
      MY_LOGD("M22 0x%03X", pSrc->M22);
      MY_LOGD("M23 0x%03X", pSrc->M23);
      MY_LOGD("M31 0x%03X", pSrc->M31);
      MY_LOGD("M32 0x%03X", pSrc->M32);
      MY_LOGD("M33 0x%03X", pSrc->M33);

      MY_LOGD("( FT_CCT_OP_ISP_SET_CCM_MATRIX ) done\n");
    } break;
    case FT_CCT_OP_ISP_GET_INDEX:
      err = CCTIF_BAD_PARAM;
      break;
    case FT_CCT_OP_GET_SHADING_ON_OFF: {
      if (sizeof(ACDK_CCT_FUNCTION_ENABLE_STRUCT) != u4ParaOutLen ||
          !pu4RealParaOutLen || !puParaOut) {
        err = CCTIF_BAD_PARAM;
        break;
      }
      *pu4RealParaOutLen = 0;
      ACDK_CCT_FUNCTION_ENABLE_STRUCT* const pShadingPara =
          reinterpret_cast<ACDK_CCT_FUNCTION_ENABLE_STRUCT*>(puParaOut);
    } break;
    case FT_CCT_OP_SET_SHADING_ON_OFF: {
      if (sizeof(ACDK_CCT_FUNCTION_ENABLE_STRUCT) != u4ParaInLen || !puParaIn) {
        err = CCTIF_BAD_PARAM;
        break;
      }
      *pu4RealParaOutLen = 0;
      ACDK_CCT_FUNCTION_ENABLE_STRUCT* const pShadingPara =
          reinterpret_cast<ACDK_CCT_FUNCTION_ENABLE_STRUCT*>(puParaIn);

      MY_LOGD("[%s] SET_SHADING_ON_OFF(%s)", __FUNCTION__,
              (pShadingPara->Enable ? "On" : "Off"));
    } break;
    case FT_CCT_OP_GET_SHADING_INDEX: {
      if (!puParaOut) {
        err = CCTIF_BAD_PARAM;
        break;
      }
      *pu4RealParaOutLen = 0;
      MUINT32* pShadingIndex = reinterpret_cast<MUINT32*>(puParaOut);

      MY_LOGD("[%s] GET_SHADING_INDEX(%d)", __FUNCTION__, *pShadingIndex);
    } break;
    case FT_CCT_OP_SET_SHADING_INDEX: {
      if (!puParaIn) {
        err = CCTIF_BAD_PARAM;
        break;
      }
      *pu4RealParaOutLen = 0;
      MUINT32 u4CCT = *reinterpret_cast<MUINT8*>(puParaIn);

      MY_LOGD("[%s] SET_SHADING_INDEX(%d)", __FUNCTION__, u4CCT);
    } break;
    case FT_CCT_OP_GET_SHADING_TSF_ON_OFF: {
      if (!puParaOut) {
        err = CCTIF_BAD_PARAM;
        break;
      }
      UINT32 u4OnOff = 0;
      *pu4RealParaOutLen = 0;
      MY_LOGD("[%s] + GET_SHADING_TSF_ONOFF", __FUNCTION__);
    } break;
    case FT_CCT_OP_SET_SHADING_TSF_ON_OFF: {
      if (puParaIn == NULL) {
        err = CCTIF_BAD_PARAM;
        break;
      }
      UINT32 u4OnOff = *(reinterpret_cast<UINT32*>(puParaIn));
      *pu4RealParaOutLen = 0;
      MY_LOGD("[%s] + SET_SHADING_TSF_ONOFF(%d)", __FUNCTION__, u4OnOff);
    } break;
    default:
      MY_LOGD("Not support cmd %d", (int)op);
      break;
  }
  return err;
}

MINT32
CctHandle::cctNvram_GetNvramStruct(MINT32 inSize,
                                   MINT32* /* pInBuf */,
                                   MINT32 outSize,
                                   MINT32* pOutBuf,
                                   MINT32* pRealOutSize) {
  *pRealOutSize = 0;
  if (inSize == 0) {
    MY_LOGD("[%s] get all NVRAM structure parameters", __FUNCTION__);
    int output_count = CCT_NVRAM_STRUCT_MAXIMUM;
    int output_size = output_count * sizeof(MINT32);
    if (outSize < output_size) {
      MY_LOGE("[%s] outSize too small (%d, %d)", __FUNCTION__, outSize,
              output_size);
      return CCTIF_BAD_PARAM;
    }

    for (int i = 0; i < output_count; i++) {
      pOutBuf[i] = giCctNvramNumber[i][1];
    }
    *pRealOutSize = output_size;
  } else {
    // partial modules
    MY_LOGE("[%s] partial modules not support", __FUNCTION__);
    return CCTIF_BAD_PARAM;
  }
  return 0;
}
MINT32
CctHandle::cct_HandleNvramOp(CCT_OP_ID op,
                             MUINT32 u4ParaInLen,
                             MUINT8* puParaIn,
                             MUINT32 u4ParaOutLen,
                             MUINT8* puParaOut,
                             MUINT32* pu4RealParaOutLen) {
  CCT_NVRAM_DATA_T dtype;
  MINT32 inSize, outSize;
  MINT32* pRealOutSize = NULL;
  MUINT32 inOffset;
  MUINT8 *pInBuf, *pOutBuf;
  MINT32 status = 0;

  switch (op) {
    case FT_CCT_OP_ISP_GET_NVRAM_DATA:
      if (!puParaOut) {
        break;
      }
      dtype = *(reinterpret_cast<CCT_NVRAM_DATA_T*>(puParaIn));
      inSize = u4ParaInLen - sizeof(CCT_NVRAM_DATA_T);
      pInBuf = (puParaIn + sizeof(CCT_NVRAM_DATA_T));
      outSize = u4ParaOutLen;
      pOutBuf = puParaOut;
      pRealOutSize = reinterpret_cast<MINT32*>(pu4RealParaOutLen);
      status =
          cctNvram_GetNvramData(dtype, inSize, pInBuf, outSize,
                                reinterpret_cast<void*>(pOutBuf), pRealOutSize);
      break;
    case FT_CCT_OP_ISP_SET_NVRAM_DATA:
      dtype = *(reinterpret_cast<CCT_NVRAM_DATA_T*>(puParaIn));
      inSize = u4ParaInLen - sizeof(CCT_NVRAM_DATA_T);
      pInBuf = (puParaIn + sizeof(CCT_NVRAM_DATA_T));
      status = cctNvram_SetNvramData(dtype, inSize, pInBuf);
      *pu4RealParaOutLen = 0;
      break;
    case FT_CCT_OP_ISP_SET_PARTIAL_NVRAM_DATA:
      // For this command FT_CCT_OP_ISP_SET_PARTIAL_NVRAM_DATA, there are 2
      // parameters in the beginning of puParaIn buffer. The 1st parameter is
      // dtype (data type) and the 2nd is inOffset (in buffer offset)
      //
      dtype = *(reinterpret_cast<CCT_NVRAM_DATA_T*>(puParaIn));
      inOffset = *((reinterpret_cast<CCT_NVRAM_DATA_T*>(puParaIn)) + 1);
      inSize = u4ParaInLen - sizeof(CCT_NVRAM_DATA_T) - sizeof(MUINT32);
      pInBuf = (puParaIn + sizeof(CCT_NVRAM_DATA_T) + sizeof(MUINT32));
      status = cctNvram_SetPartialNvramData(dtype, inSize, inOffset, pInBuf);
      *pu4RealParaOutLen = 0;
      break;
    case FT_CCT_OP_ISP_SAVE_NVRAM_DATA:
      dtype = *(reinterpret_cast<CCT_NVRAM_DATA_T*>(puParaIn));
      status = cctNvram_SaveNvramData(dtype);
      *pu4RealParaOutLen = 0;
      break;
    case FT_CCT_OP_ISP_GET_NVRAM_STRUCT:
      if (!puParaOut) {
        break;
      }
      inSize = u4ParaInLen;
      outSize = u4ParaOutLen;
      pRealOutSize = reinterpret_cast<MINT32*>(pu4RealParaOutLen);
      status = cctNvram_GetNvramStruct(
          inSize, reinterpret_cast<MINT32*>(puParaIn), outSize,
          reinterpret_cast<MINT32*>(puParaOut), pRealOutSize);
      break;
    default:
      MY_LOGD("Not support cmd %d", (int)op);
      break;
  }
  return status;
}

MINT32
CctHandle::cct_HandleEmcamOp(CCT_OP_ID op,
                             MUINT32 u4ParaInLen,
                             MUINT8* puParaIn,
                             MUINT32 u4ParaOutLen,
                             MUINT8* puParaOut,
                             MUINT32* pu4RealParaOutLen) {
  MY_LOGD(
      "[%s] op(%x), u4ParaInLen(%d), puParaIn(%p), (*puParaIn)(%d), "
      "u4ParaOutLen(%d), puParaOut(%p), pu4RealParaOutLen(%p)",
      __FUNCTION__, op, u4ParaInLen, puParaIn,
      *(reinterpret_cast<MINT32*>(puParaIn)),
      u4ParaOutLen, puParaOut, pu4RealParaOutLen);

  int ret;
  MINT32 err = CCTIF_NO_ERROR;
  MINT32* i32In = NULL;
  MUINT32 u4SubCmdRealOutLen = 0;
  MBOOL enable = MFALSE;
  AE_MODE_CFG_T ae_cfg = {};
  ACDK_AE_MODE_CFG_T acdk_ae_cfg = {};
  // lambda function for saving result to file
  auto saveResult = [this](std::string sResult) -> MBOOL {
    FILE* fp = NULL;
    if ((fp = fopen(this->mEmResultPath.c_str(), "wb")) != NULL) {
      if (fwrite(sResult.c_str(), sResult.length(), 1, fp) != 1)
        MY_LOGE("fwrite() fail!");
      if (fclose(fp))
        MY_LOGE("fclose() fail!");
      // MY_LOGD("fwrite to %s,
      // %s",this->mEmResultPath,sResult.string());
      return MTRUE;
    } else {
      MY_LOGE("fopen %s fail!", mEmResultPath.c_str());
      return MFALSE;
    }
  };
  //
  std::string sResult = std::string("Result=Fail\n");
  saveResult(sResult);
  //
  switch (op) {
    // case FT_CCT_OP_AF_BRECKET_STEP:
    // *pu4RealParaOutLen = 0;
    // err = S_AF_OK;
    // MY_LOGD("FT_CCT_OP_AF_BRECKET_STEP is no longer supported!");
    // break;
    case FT_CCT_OP_AE_BRECKET_STEP:
      *pu4RealParaOutLen = 0;
      MY_LOGD("FT_CCT_OP_AE_BRECKET_STEP");
      if (u4ParaInLen == sizeof(MINT32) && puParaIn != NULL) {
        i32In = reinterpret_cast<MINT32*>(puParaIn);
        /*
        IAeMgr::getInstance()
            .sendAECtrl(m_sensorIdx,
                        EAECtrl_SetAEEVCompIndex, *i32In, 0.1f, NULL, NULL);
        */
        MY_LOGD("setAEEVCompIndex : %d (x 0.1ev)", *i32In);
        sResult = std::string("Result=OK\n");
        saveResult(sResult);
      } else {
        MY_LOGE("[%s] CCTIF_BAD_PARAM", __FUNCTION__);
        err = CCTIF_BAD_PARAM;
      }
      break;
    case FT_CCT_OP_AE_BRECKET_STEP_HIGH_PERSION_EV:
      *pu4RealParaOutLen = 0;
      MY_LOGD("FT_CCT_OP_AE_BRECKET_STEP_HIGH_PERSION_EV");
      if (u4ParaInLen == sizeof(MINT32) && puParaIn != NULL) {
        // get realISO
        ae_device_info rDeviceInfo;
        IAeMgr::getInstance()
            .sendAECtrl(m_sensorIdx,
                        EAECtrl_GetSensorDeviceInfo,
                        reinterpret_cast<MINTPTR>(&rDeviceInfo), NULL, NULL,
                        NULL);
        MINT64 isoBase = rDeviceInfo.iso_gain;

        // get current EV value
        strAEOutput aeOutput = {};
        i32In = reinterpret_cast<MINT32*>(puParaIn);
        // set EVValue
        // AE off
        {
          MUINT32 aeMode = MTK_CONTROL_AE_MODE_OFF;
          IAeMgr::getInstance()
              .sendAECtrl(m_sensorIdx,
                          EAECtrl_SetAEMode, aeMode, MTRUE, NULL, NULL);
          MY_LOGD("set MTK_CONTROL_AE_MODE (OFF)");
        }
        AE_SENSOR_PARAM_T strSensorParams = {};
        strSensorParams.u4Sensitivity =
            (MUINT32)((MINT64)aeOutput.EvSetting.u4AfeGain *
                      aeOutput.EvSetting.u4IspGain * isoBase / 1024 /
                      4096);  // ISP6: must /4096, ISP5 & older: must / 1024
        strSensorParams.u8ExposureTime =
            ((MUINT64)aeOutput.EvSetting.u4Eposuretime) * 1000;
        // strSensorParams.u8FrameDuration = rNewParam.i8FrameDuration;
        MY_LOGD(
            "rDeviceInfo.u4MiniISOGain(%d), aeOutput: EvSetting.u4AfeGain(%d) "
            "EvSetting.u4IspGain(%d) ",
            rDeviceInfo.iso_gain, aeOutput.EvSetting.u4AfeGain,
            aeOutput.EvSetting.u4IspGain);
        MY_LOGD("set AE_SENSOR_PARAM_T:u4Sensitivity (%d)",
                strSensorParams.u4Sensitivity);
        MY_LOGD("set AE_SENSOR_PARAM_T:u8ExposureTime (%ld) ",
                strSensorParams.u8ExposureTime);
        IAeMgr::getInstance()
            .sendAECtrl(m_sensorIdx,
                        EAECtrl_SetSensorParams,
                        reinterpret_cast<MINTPTR>(&(strSensorParams)), NULL,
                        NULL, NULL);
        //
        usleep(150 * 1000);  // sleep 150ms (need wait at least 1 frame)
        //
        // set preview AE info to capture param
        //
        AE_PERFRAME_INFO_T AEPerframeInfo = {};
        // err = AeMgr::getInstance(m_sensorIdx).getAEInfo(AEPerframeInfo);
        //
        acdk_ae_cfg.u4ExposureMode = 0;
        acdk_ae_cfg.u4Eposuretime =
            AEPerframeInfo.ae_exp_table.table[AE_EXP_MODE_NE].exposure_ns /
            1000;
        acdk_ae_cfg.u4GainMode = 0;
        acdk_ae_cfg.u4AfeGain =
            AEPerframeInfo.ae_exp_table.table[AE_EXP_MODE_NE].afe_gain;
        acdk_ae_cfg.u4IspGain =
            AEPerframeInfo.ae_exp_table.table[AE_EXP_MODE_NE].isp_gain;
        acdk_ae_cfg.u4ISO =
            AEPerframeInfo.ae_exp_table.table[AE_EXP_MODE_NE].iso;
        acdk_ae_cfg.u2FrameRate = AEPerframeInfo.rAEUpdateInfo.u2FrameRate_x10;
        // acdk_ae_cfg.u2CaptureFlareGain =
        // AEPerframeInfo.rAEISPInfo.i2FlareGain;
        // acdk_ae_cfg.u2CaptureFlareValue =
        //     AEPerframeInfo.rAEISPInfo.i2FlareOffset;
        //
        MY_LOGD("set acdk_ae_cfg.u4Eposuretime (%d)",
                acdk_ae_cfg.u4Eposuretime);
        MY_LOGD("set acdk_ae_cfg.u4AfeGain (%d) ", acdk_ae_cfg.u4AfeGain);
        MY_LOGD("set acdk_ae_cfg.u4ISO (%d) ", acdk_ae_cfg.u4ISO);
        //
        err = IAeMgr::getInstance()
                  .CCTOSetCaptureParams(m_sensorIdx,
                                        reinterpret_cast<VOID*>(&acdk_ae_cfg));
        //
        sResult = std::string("Result=OK\n");
        saveResult(sResult);
      } else {
        MY_LOGE("[%s] CCTIF_BAD_PARAM", __FUNCTION__);
        err = CCTIF_BAD_PARAM;
      }
      break;
    // case FT_CCT_OP_AF_SET_AFMODE:
    // *pu4RealParaOutLen = 0;
    // err = S_AF_OK;
    // MY_LOGD("FT_CCT_OP_AF_SET_AFMODE is no longer supported!");
    // break;
    case FT_CCT_OP_AE_SET_AE_MODE:
      *pu4RealParaOutLen = 0;
      MY_LOGD("FT_CCT_OP_AE_SET_AE_MODE");
      if (u4ParaInLen == sizeof(MINT32) && puParaIn != NULL) {
        i32In = reinterpret_cast<MINT32*>(puParaIn);
        err = IAeMgr::getInstance()
                  .sendAECtrl(m_sensorIdx,
                              EAECtrl_SetAEMode, *i32In, MTRUE, NULL, NULL);
        MY_LOGD("setAEMode(%d)", *i32In);
        if (err != S_AF_OK) {
          MY_LOGE("[%s] setAEMode failed", __FUNCTION__);
          break;
        }
        //
        sResult = std::string("Result=OK\n");
        saveResult(sResult);
      } else {
        err = CCTIF_BAD_PARAM;
      }
      break;
      // case FT_CCT_OP_AF_AUTOFOCUS:
      // *pu4RealParaOutLen = 0;
      // err = S_AF_OK;
      // MY_LOGD("FT_CCT_OP_AF_AUTOFOCUS is no longer supported!");
      // sResult = std::string("Result=OK\n");
      // saveResult(sResult);
      // break;
      // case FT_CCT_OP_AF_FULL_SCAN_SET_INTERVAL:
      // *pu4RealParaOutLen = 0;
      // MY_LOGD("FT_CCT_OP_AF_FULL_SCAN_SET_INTERVAL");
      // if(u4ParaInLen == sizeof(MINT32) && puParaIn != NULL)
      // {
      // i32In = (MINT32 *)puParaIn;
      // MY_LOGD("setFullScanInterval(%d)",*i32In);
      // mEmFullScanInterval = *i32In;

      // sResult = std::string("Result=OK\n");
      // saveResult(sResult);
      // }
      // else
      // err = CCTIF_BAD_PARAM;
      // break;
      // case FT_CCT_OP_AF_FULL_SCAN_SET_DACSTEP:
      // *pu4RealParaOutLen = 0;
      // MY_LOGD("FT_CCT_OP_AF_FULL_SCAN_SET_DACSTEP");
      // if(u4ParaInLen == sizeof(MINT32) && puParaIn != NULL)
      // {
      // i32In = (MINT32 *)puParaIn;
      // MY_LOGD("setFullScanDacStep(%d)",*i32In);
      // mEmFullScanDacStep = *i32In;

      // sResult = std::string("Result=OK\n");
      // saveResult(sResult);
      // }
      // else
      // err = CCTIF_BAD_PARAM;
      // break;
      // case FT_CCT_OP_AF_FULL_SCAN_TRIGGER: {
      // *pu4RealParaOutLen = 0;
      // err = S_AF_OK;
      // MY_LOGD("FT_CCT_OP_AF_FULL_SCAN_TRIGGER is no longer supported!");
      // sResult = std::string("Result=OK\n");
      // saveResult(sResult);
      // break;
      // }
      // case FT_CCT_OP_AF_SET_AREA:
      // MY_LOGD("FT_CCT_OP_AF_SET_AREA");
      // *pu4RealParaOutLen = 0;
      // if(u4ParaInLen == sizeof(MINT32) && puParaIn != NULL)
      // {
      // i32In = (MINT32 *)puParaIn;
      // if(*i32In <= 0 || *i32In > 100)
      // {
      // MY_LOGE("set CCTOPAFSetAfArea(%d), the value is invalid (must between
      // 1~100)",*i32In);
      // }
      // else
      // {
      // MY_LOGD("set CCTOPAFSetAfArea(%d)",*i32In);

      // sResult = std::string("Result=OK\n");
      // saveResult(sResult);
      // }
      // }
      // else
      // {
      // MY_LOGE("CCTIF_BAD_PARAM
      // u4ParaInLen(%d),puParaIn(%p)",u4ParaInLen,puParaIn); err =
      // CCTIF_BAD_PARAM;
      // }
      // break;
    case FT_CCT_OP_AE_GET_ON_OFF:
      if (puParaOut != NULL) {
        err = IAeMgr::getInstance()
                  .CCTOPAEGetEnableInfo(m_sensorIdx,
                                        reinterpret_cast<MINT32*>(puParaOut),
                                        pu4RealParaOutLen);
      } else {
        err = CCTIF_BAD_PARAM;
        *pu4RealParaOutLen = 0;
      }
      break;
    case FT_CCT_OP_AE_SET_ON_OFF:
      MY_LOGD("FT_CCT_OP_AE_SET_ON_OFF");
      if (u4ParaInLen == sizeof(MBOOL)) {
        enable = (MBOOL)*puParaIn;
        if (enable) {
          setPropInt("vendor.debug.ae_mgr.preview.update", 0);
          MY_LOGD("set normal mode");
        } else {
          ACDK_AE_MODE_CFG_T aeCfg = {};
          MUINT32 paraLen = 0;
          IAeMgr::getInstance()
              .CCTOPAEGetExpParam(m_sensorIdx,
                                  reinterpret_cast<VOID*>(&aeCfg),
                                  reinterpret_cast<VOID*>(&aeCfg), &paraLen);
          setPropInt("vendor.debug.ae_mgr.shutter", aeCfg.u4Eposuretime);
          setPropInt("vendor.debug.ae_mgr.sensorgain", aeCfg.u4AfeGain);
          setPropInt("vendor.debug.ae_mgr.ispgain", aeCfg.u4IspGain);
          setPropInt("vendor.debug.ae_mgr.preview.update", 1);
          MY_LOGD("set meta mode");
        }
        err = 0;
      } else {
        err = CCTIF_BAD_PARAM;
      }
      *pu4RealParaOutLen = 0;
      break;
    case FT_CCT_OP_AE_SET_CAPTURE_ISO:
      MY_LOGD("FT_CCT_OP_AE_SET_CAPTURE_ISO");
      if (u4ParaInLen == sizeof(MINT32) && puParaIn != NULL) {
        i32In = reinterpret_cast<MINT32*>(puParaIn);
        mEmCaptureIso = *i32In;
        mEmCaptureGainMode = 1;
        MY_LOGD("set mEmCaptureIso(%d) mEmCaptureGainMode(%d)", mEmCaptureIso,
                mEmCaptureGainMode);
        //
        sResult = std::string("Result=OK\n");
        saveResult(sResult);
      } else {
        MY_LOGE("CCTIF_BAD_PARAM u4ParaInLen(%d),puParaIn(%p)", u4ParaInLen,
                puParaIn);
        err = CCTIF_BAD_PARAM;
      }
      *pu4RealParaOutLen = 0;
      break;
    case FT_CCT_OP_AE_SET_CAPTURE_SENSOR_GAIN:
      MY_LOGD("FT_CCT_OP_AE_SET_CAPTURE_SENSOR_GAIN");
      if (u4ParaInLen == sizeof(MINT32) && puParaIn != NULL) {
        i32In = reinterpret_cast<MINT32*>(puParaIn);
        mEmCaptureSensorGain = *i32In;
        mEmCaptureGainMode = 0;
        MY_LOGD("set mEmCaptureSensorGain(%d) mEmCaptureGainMode(%d)",
                mEmCaptureSensorGain, mEmCaptureGainMode);
        //
        sResult = std::string("Result=OK\n");
        saveResult(sResult);
      } else {
        MY_LOGE("CCTIF_BAD_PARAM u4ParaInLen(%d),puParaIn(%p)", u4ParaInLen,
                puParaIn);
        err = CCTIF_BAD_PARAM;
      }
      *pu4RealParaOutLen = 0;
      break;
    case FT_CCT_OP_AE_SET_CAPTURE_EXP_TIME_US:
      MY_LOGD("FT_CCT_OP_AE_SET_CAPTURE_EXP_TIME_US");
      if (u4ParaInLen == sizeof(MINT32) && puParaIn != NULL) {
        i32In = reinterpret_cast<MINT32*>(puParaIn);
        mEmCaptureExpTimeUs = *i32In;
        MY_LOGD("set mEmCaptureExpTimeUs(%d)", mEmCaptureExpTimeUs);
        //
        sResult = std::string("Result=OK\n");
        saveResult(sResult);
      } else {
        MY_LOGE("CCTIF_BAD_PARAM u4ParaInLen(%d),puParaIn(%p)", u4ParaInLen,
                puParaIn);
        err = CCTIF_BAD_PARAM;
      }
      *pu4RealParaOutLen = 0;
      break;
    case FT_CCT_OP_AE_APPLY_CAPTURE_AE_PARAM:
      MY_LOGD("FT_CCT_OP_AE_APPLY_CAPTURE_AE_PARAM");
      if (u4ParaInLen == sizeof(MINT32) && puParaIn != NULL) {
        // AE off
        // {
          // MUINT32 aeMode = MTK_CONTROL_AE_MODE_OFF;
          // AeMgr::getInstance(m_sensorIdx)
              // .sendAECtrl(EAECtrl_SetAEMode, aeMode, MTRUE, NULL, NULL);
          // MY_LOGD("set MTK_CONTROL_AE_MODE (OFF)");
        // }
        //
        // AE_SENSOR_PARAM_T strSensorParams = {};
        // AE_PERFRAME_INFO_T AEPerframeInfo;
        // err = AeMgr::getInstance(m_sensorIdx).getAEInfo(AEPerframeInfo);
        //
        // acdk_ae_cfg.u4ExposureMode = 0;
        // acdk_ae_cfg.u4Eposuretime =
        // AEPerframeInfo.rAEISPInfo.u8P1Exposuretime_ns / 1000;
        // acdk_ae_cfg.u4GainMode = mEmCaptureGainMode;
        // acdk_ae_cfg.u4AfeGain = AEPerframeInfo.rAEISPInfo.u4P1SensorGain;
        // acdk_ae_cfg.u4IspGain = AEPerframeInfo.rAEISPInfo.u4P1DGNGain;
        // acdk_ae_cfg.u4ISO = AEPerframeInfo.rAEISPInfo.u4P1RealISOValue;
        // acdk_ae_cfg.u2FrameRate =
        // AEPerframeInfo.rAEUpdateInfo.u2FrameRate_x10;
        // acdk_ae_cfg.u2CaptureFlareGain =
        // AEPerframeInfo.rAEISPInfo.i2FlareGain;
        // acdk_ae_cfg.u2CaptureFlareValue =
        // AEPerframeInfo.rAEISPInfo.i2FlareOffset;
        //
        // strSensorParams.u4Sensitivity = acdk_ae_cfg.u4ISO;
        // strSensorParams.u8ExposureTime =
        // ((int64_t)acdk_ae_cfg.u4Eposuretime) * 1000;
        //
        if (mEmCaptureGainMode == 1) {  // iso
          // if (mEmCaptureIso == 0) {
          // MY_LOGD(
          // "mEmCaptureGainMode == 1 but mEmCaptureIso == 0, no need to "
          // "update capture iso");
          // } else {
          // acdk_ae_cfg.u4GainMode = 1;
          // acdk_ae_cfg.u4ISO = mEmCaptureIso;
          // strSensorParams.u4Sensitivity = acdk_ae_cfg.u4ISO;
          // MY_LOGD("apply u4GainMode(%d) u4ISO(%d)", acdk_ae_cfg.u4GainMode,
          // acdk_ae_cfg.u4ISO);
          // }
        } else {  // sensor gain
          if (mEmCaptureSensorGain == 0) {
            MY_LOGD(
                "mEmCaptureGainMode == 0 but mEmCaptureSensorGain == 0, no "
                "need to update capture sensor gain");
          } else {
            // acdk_ae_cfg.u4GainMode = 0;
            // acdk_ae_cfg.u4AfeGain = mEmCaptureSensorGain;
            // ae_device_info rDeviceInfo;
            // AeMgr::getInstance(m_sensorIdx)
                // .sendAECtrl(EAECtrl_GetSensorDeviceInfo,
                        // reinterpret_cast<MINTPTR>(&rDeviceInfo), NULL, NULL,
                            // NULL);
            // MINT64 isoBase = rDeviceInfo.iso_gain;
            // strSensorParams.u4Sensitivity =
            // (MUINT32)((MINT64)acdk_ae_cfg.u4AfeGain *
            // acdk_ae_cfg.u4IspGain * isoBase / 1024 /
            // 4096);  // ISP6: must /4096, ISP5 & older: must / 1024
            // MY_LOGD(
            // "u4Sensitivity(%d) = "
            // "u4AfeGain(%d)*u4IspGain(%d)*isoBase(%d)/1024/4096",
            // strSensorParams.u4Sensitivity, acdk_ae_cfg.u4AfeGain,
            // acdk_ae_cfg.u4IspGain, isoBase);
            // MY_LOGD("apply u4GainMode(%d) u4AfeGain(%d)",
            // acdk_ae_cfg.u4GainMode, acdk_ae_cfg.u4AfeGain);
            setPropInt("vendor.debug.ae_mgr.sensorgain", mEmCaptureSensorGain);
          }
        }
        //
        if (mEmCaptureExpTimeUs == 0) {
          MY_LOGD(
              "mEmCaptureExpTimeUs == 0 , no need to update capture exp time");
        } else {
          // acdk_ae_cfg.u4Eposuretime = mEmCaptureExpTimeUs;
          // strSensorParams.u8ExposureTime =
          // ((int64_t)acdk_ae_cfg.u4Eposuretime) * 1000;
          // MY_LOGD("apply u4Eposuretime(%d)", acdk_ae_cfg.u4Eposuretime);
          setPropInt("vendor.debug.ae_mgr.shutter", mEmCaptureExpTimeUs);
        }
        //
        // err = AeMgr::getInstance(m_sensorIdx)
        // .CCTOSetCaptureParams(reinterpret_cast<VOID*>(&acdk_ae_cfg));
        //
        // MY_LOGD("set AE_SENSOR_PARAM_T:u4Sensitivity (%d)",
        // strSensorParams.u4Sensitivity);
        // MY_LOGD("set AE_SENSOR_PARAM_T:u8ExposureTime (%d) ",
        // strSensorParams.u8ExposureTime);
        // AeMgr::getInstance(m_sensorIdx)
            // .sendAECtrl(EAECtrl_SetSensorParams,
                        // reinterpret_cast<MINTPTR>(&(strSensorParams)), NULL,
                        // NULL, NULL);
        //
        sResult = std::string("Result=OK\n");
        saveResult(sResult);
      } else {
        MY_LOGE("CCTIF_BAD_PARAM u4ParaInLen(%d),puParaIn(%p)", u4ParaInLen,
                puParaIn);
        err = CCTIF_BAD_PARAM;
      }
      *pu4RealParaOutLen = 0;
      break;
    case FT_CCT_OP_AE_SET_VHDR_RATIO:
      MY_LOGD("FT_CCT_OP_AE_SET_VHDR_RATIO");
      *pu4RealParaOutLen = 0;
      if (u4ParaInLen == sizeof(MINT32) && puParaIn != NULL) {
        i32In = reinterpret_cast<MINT32*>(puParaIn);
        MY_LOGD("set setEMVHDRratio(%d)", *i32In);
        //
        // AE mode off
        {
          MUINT32 aeMode = MTK_CONTROL_AE_MODE_OFF;
          IAeMgr::getInstance()
              .sendAECtrl(m_sensorIdx,
                          EAECtrl_SetAEMode, aeMode, MTRUE, NULL, NULL);
          MY_LOGD("set MTK_CONTROL_AE_MODE (OFF)");
        }
        // UpdateSensorParams to apply hdr ratio
        AE_SENSOR_PARAM_T strSensorParams = {};
        // AeMgr::getInstance(m_sensorIdx).getSensorParams(strSensorParams);
        IAeMgr::getInstance()
            .sendAECtrl(m_sensorIdx, EAECtrl_SetSensorParams,
                        reinterpret_cast<MINTPTR>(&(strSensorParams)), NULL,
                        NULL, NULL);
        //
        sResult = std::string("Result=OK\n");
        saveResult(sResult);
      } else {
        MY_LOGE("CCTIF_BAD_PARAM u4ParaInLen(%d),puParaIn(%p)", u4ParaInLen,
                puParaIn);
        err = CCTIF_BAD_PARAM;
      }
      break;
    case FT_CCT_OP_AWB_SET_MTK_ENABLE:
      MY_LOGD("FT_CCT_OP_AWB_SET_MTK_ENABLE");
      *pu4RealParaOutLen = 0;
      if (u4ParaInLen == sizeof(MINT32) && puParaIn != NULL) {
        i32In = reinterpret_cast<MINT32*>(puParaIn);
        // m_pIHal3A->send3ACtrl(E3ACtrl_SetAwbBypCalibration, *i32In, 0);
        MY_LOGD("send3ACtrl(E3ACtrl_SetAwbBypCalibration , %d, 0)", *i32In);
        //
        sResult = std::string("Result=OK\n");
        saveResult(sResult);
      } else {
        MY_LOGE("CCTIF_BAD_PARAM u4ParaInLen(%d),puParaIn(%p)", u4ParaInLen,
                puParaIn);
        err = CCTIF_BAD_PARAM;
      }
      break;
    case FT_CCT_OP_AWB_SET_SENSOR_ENABLE:
      MY_LOGD("FT_CCT_OP_AWB_SET_SENSOR_ENABLE");
      *pu4RealParaOutLen = 0;
      if (u4ParaInLen == sizeof(MINT32) && puParaIn != NULL) {
        i32In = reinterpret_cast<MINT32*>(puParaIn);
        // IHalSensor* pHalSensorObj;
        // Sensor hal init
        // IHalSensorList* const pIHalSensorList = IHalSensorList::get();
        // CAM_ULOG_ASSERT(Utils::ULog::MOD_ISP_MGR, pIHalSensorList != nullptr,
        // "[%s]: make HAL sensor list fail!", __FUNCTION__);
        // pHalSensorObj = pIHalSensorList->createSensor("cct_sensor_access",
        // 0);

        // if (pHalSensorObj == NULL) {
        // MY_LOGE("[AAA Sensor Mgr] Can not create SensorHal obj\n");
        // err = CCTIF_UNKNOWN_ERROR;
        // } else {
        // MINT32 errSensor = SENSOR_NO_ERROR;
        // errSensor = pHalSensorObj->sendCommand(
        // pIHalSensorList->querySensorDevIdx(m_sensorDev),
        // SENSOR_CMD_SET_SENSOR_OTP_AWB_CMD, (MUINTPTR)i32In, 0, 0);
        // MY_LOGD(
        // "pHalSensorObj->sendCommand(SENSOR_CMD_SET_SENSOR_OTP_AWB_CMD , "
        // "%d, 0)",
        // *i32In);

        // if (errSensor != SENSOR_NO_ERROR) {
        // MY_LOGE(
        // "pHalSensorObj->sendCommand(SENSOR_CMD_SET_SENSOR_OTP_AWB_CMD),"
        // " err=%d",
        // errSensor);
        // err = CCTIF_UNKNOWN_ERROR;
        // }
        // }
        //
        sResult = std::string("Result=OK\n");
        saveResult(sResult);
      } else {
        MY_LOGE("CCTIF_BAD_PARAM u4ParaInLen(%d),puParaIn(%p)", u4ParaInLen,
                puParaIn);
        err = CCTIF_BAD_PARAM;
      }
      break;
    case FT_CCT_OP_AE_EV_CALIBRATION:
      MY_LOGD("FT_CCT_OP_AE_EV_CALIBRATION");
      *pu4RealParaOutLen = 0;
      if (u4ParaInLen == sizeof(MINT32) && puParaIn != NULL) {
        i32In = reinterpret_cast<MINT32*>(puParaIn);
        MINT32 iInputValue = *i32In;
        MINT32 iAECurrentEV = 0;
        MINT32 i4BVOffset = 0;
        MUINT32 iOutLen = 0;
        MINT32 iResult = 0;
        // m_pIHal3A->send3ACtrl(NS3Av3::E3ACtrl_GetCurrentEV,
        // reinterpret_cast<MINTPTR>(&iAECurrentEV),
        // reinterpret_cast<MINTPTR>(&iOutLen));
        // m_pIHal3A->send3ACtrl(NS3Av3::E3ACtrl_GetBVOffset,
        // reinterpret_cast<MINTPTR>(&i4BVOffset),
        // reinterpret_cast<MINTPTR>(&iOutLen));
        iResult = (iAECurrentEV + i4BVOffset) - iInputValue + 50;
        MY_LOGD(
            "iResult(%d) = (iAECurrentEV(%d) + i4BVOffset(%d)) - "
            "iInputValue(%d) + 50",
            iResult, iAECurrentEV, i4BVOffset, iInputValue);
        //
        sResult = std::string("Result=%d\n", iResult);
        saveResult(sResult);
      } else {
        MY_LOGE("CCTIF_BAD_PARAM u4ParaInLen(%d),puParaIn(%p)", u4ParaInLen,
                puParaIn);
        err = CCTIF_BAD_PARAM;
      }
      break;
    case FT_CCT_OP_SET_RESULT_FILE_PATH:
      MY_LOGD("FT_CCT_OP_SET_RESULT_FILE_PATH");
      *pu4RealParaOutLen = 0;
      char cmd[1024];
      memset(cmd, 0, 1024);
      MUINT32 cmdlen;
      cmdlen = u4ParaInLen;
      strncpy(cmd, reinterpret_cast<char*>(puParaIn), cmdlen);
      cmd[(cmdlen < 1024) ? cmdlen : 1023] = '\0';
      //
      mEmResultPath = std::string(cmd);
      MY_LOGD("mEmResultPath = %s, length(%lu), u4ParaInLen(%d)",
              mEmResultPath.c_str(), mEmResultPath.length(), u4ParaInLen);
      //
      sResult = std::string("Result=OK\n");
      saveResult(sResult);
      //
      break;
    case FT_CCT_OP_AE_LOCK_EXPOSURE:
      MY_LOGD("FT_CCT_OP_AE_LOCK_EXPOSURE");
      *pu4RealParaOutLen = 0;
      if (u4ParaInLen == sizeof(MINT32) && puParaIn != NULL) {
        enable = (MBOOL)*puParaIn;
        if (enable) {
          MY_LOGD("enable(%d) : CCTOPAELockExpSetting", enable);
          err = IAeMgr::getInstance().CCTOPAELockExpSetting(m_sensorIdx);
        } else {
          MY_LOGD("enable(%d) : CCTOPAEUnLockExpSetting", enable);
          err = IAeMgr::getInstance().CCTOPAEUnLockExpSetting(m_sensorIdx);
        }
        //
        sResult = std::string("Result=OK\n");
        saveResult(sResult);
      } else {
        MY_LOGE("CCTIF_BAD_PARAM u4ParaInLen(%d),puParaIn(%p)", u4ParaInLen,
                puParaIn);
        err = CCTIF_BAD_PARAM;
      }
      break;
    case FT_CCT_OP_UPDATE_CAPTURE_PARAMS:
      MY_LOGD("FT_CCT_OP_UPDATE_CAPTURE_PARAMS");
      *pu4RealParaOutLen = 0;
      err = IAeMgr::getInstance()
                .CCTOGetCaptureParams(m_sensorIdx,
                                      reinterpret_cast<VOID*>(&acdk_ae_cfg));
      MY_LOGD("CCTOSetCaptureParams: u4Eposuretime(%d) u4ISO(%d)",
              acdk_ae_cfg.u4Eposuretime, acdk_ae_cfg.u4ISO);
      err = IAeMgr::getInstance()
                .CCTOSetCaptureParams(m_sensorIdx,
                                      reinterpret_cast<VOID*>(&acdk_ae_cfg));
      err = CCTIF_NO_ERROR;
      break;
    default:
      MY_LOGD("Not support cmd %d", (int)op);
      break;
  }
  return err;
}

MUINT32 CctHandle::SetAFMode(MBOOL isAutoMode) {
  MY_LOGD("isAutoMode(%d)\n", isAutoMode);
  return MTRUE;
}

MBOOL bTrueFlag = MTRUE;
MBOOL bFalseFlag = MFALSE;

MRESULT CctHandle::UnpackRAWImage() {
  MRESULT result = S_CCT_CALIBRATION_OK;
  FILE* packFile = NULL;
  MUINT8* t_packBuf = NULL;
  CctImgTool mImgToolObj;

  MY_LOGD("+");

  // src check
  if (packFileSize <= 0) {
    MY_LOGE("no file to unpack");
    result = E_CCT_CALIBRATION_FILE_OPEN_FAIL;
    goto Exit;
  }

  // dst buffer
  if (unpackBufSize != (rawWidth * rawHeight * 2 * sizeof(MUINT8))) {
    MY_LOGD("unpack buffer resize: %d => %lu", unpackBufSize,
            (rawWidth * rawHeight * 2 * sizeof(MUINT8)));

    if (rawUnpackBuf)
      free(rawUnpackBuf);

    unpackBufSize = rawWidth * rawHeight * 2 * sizeof(MUINT8);
    rawUnpackBuf = reinterpret_cast<MUINT8*>(malloc(unpackBufSize));
    if (rawUnpackBuf == NULL) {
      MY_LOGE("rawUnpackBuf memory allocate failed");
      result = E_CCT_CALIBRATION_MEMORY_MAX;
      goto Exit;
    }
  }

  // src buffer & unpacking
  if (!(packFile = fopen(rawFilePath, "rb"))) {
    MY_LOGE("packFile fopen fail");
    result = E_CCT_CALIBRATION_FILE_OPEN_FAIL;
    goto Exit;
  }

  // special case: already unpacked pure raw (.raw file)
  if (packFileSize == unpackBufSize) {
    if (unpackBufSize != fread(rawUnpackBuf, 1, unpackBufSize, packFile)) {
      MY_LOGE("fread failed");
      free(rawUnpackBuf);
      rawUnpackBuf = NULL;
      goto Exit;
    }
  } else {
    if (!(t_packBuf = reinterpret_cast<MUINT8*>(malloc(packFileSize)))) {
      MY_LOGE("t_packBuf memory allocate failed");
      result = E_CCT_CALIBRATION_MEMORY_MAX;
      goto Exit;
    }
    if (packFileSize != fread(t_packBuf, 1, packFileSize, packFile)) {
      MY_LOGE("fread failed");
    }

    // unpacking
    mImgToolObj.vUnPackRawImg(t_packBuf, rawUnpackBuf, packFileSize, rawStride,
                              rawWidth, rawHeight, rawBitDepth);

    free(t_packBuf);
  }

  MY_LOGD("pass");

Exit:
  if (packFile && fclose(packFile))
    MY_LOGE("fclose() fail!");
  MY_LOGD("-");

  return result;
}

MRESULT CctHandle::AnalyzeRAWImage(
    ACDK_CDVT_RAW_ANALYSIS_RESULT_T& RawAnlysRslt) {
  // RawAnlysRslt.fRAvg  = 0;
  // RawAnlysRslt.fGrAvg = 0;
  // RawAnlysRslt.fGbAvg = 0;
  // RawAnlysRslt.fBAvg  = 0;

  MRESULT result = S_CCT_CALIBRATION_OK;
  ROIRect rROI;
  CctImgTool mImgToolObj;

  // unpack raw
  result = UnpackRAWImage();
  if (result != S_CCT_CALIBRATION_OK) {
    MY_LOGE("Unpack Failed!");
    goto Exit;
  }

  // analysis: ROI Parameters Should be Even
  rROI.u4ROIWidth = (rawWidth / 5) & (~(UINT32)0x01);
  rROI.u4ROIHeight = (rawHeight / 5) & (~(UINT32)0x01);
  rROI.u4StartX = ((rawWidth - rROI.u4ROIWidth) >> 1) & (~(UINT32)0x01);
  rROI.u4StartY = ((rawHeight - rROI.u4ROIHeight) >> 1) & (~(UINT32)0x01);

  if (rawUnpackBuf)
    result = mImgToolObj.mrAnalyzeRAWImage(rawUnpackBuf, rawWidth, rawHeight,
                                           (eRAW_ColorOrder)rawColorOrder, rROI,
                                           RawAnlysRslt);
  if (result != S_CCT_IMGTOOL_OK) {
    MY_LOGE(" mImgToolObj.mrAnalyzeRAWImage() error=%d", result);
    result = E_CCT_CALIBRATION_API_FAIL;
  } else {
    result = S_CCT_CALIBRATION_OK;
  }

Exit:
  return result;
}

typedef enum {
  CT_FORMAT_PURE = 1,
  CT_FORMAT_PROC,
  CT_FORMAT_JPEG,
  CT_FORMAT_YV12,
  CT_FORMAT_PROC_LSC_16,
  CT_FORMAT_PURE_W,
  CT_FORMAT_PROC_W
} CT_OUT_FORMAT_T;
typedef enum {
  CT_PROFILE_MODE_PREVIEW = 1,
  CT_PROFILE_MODE_CAPTURE,
  CT_PROFILE_MODE_VIDEO
} CT_PROFILE_MODE_T;
struct CCT_CAPTURE_CALLBACK {
  int out_format;
  int profile_mode;
  int dump_time;
};

MRESULT CctHandle::TakePicture(MUINT32 a_i4SensorMode,
                               MUINT32 a_i4OutFormat,
                               MINT32 expTime = -1) {
  MY_LOGD("TakePicture: sensorMode=%d, outFormat=%d, expTime=%d",
          a_i4SensorMode, a_i4OutFormat, expTime);
  MRESULT result = S_CCT_CALIBRATION_OK;
  int ret = 0;

  MY_LOGD("TakePicture: capturCallBack start");
  CCT_CAPTURE_CALLBACK cb_param;
  cb_param.out_format = static_cast<int>(a_i4OutFormat);
  cb_param.profile_mode = static_cast<int>(a_i4SensorMode);
  cb_param.dump_time = expTime;
  usleep(expTime / 5);

  capturCallBack(reinterpret_cast<void*>(&cb_param),
                 sizeof(CCT_CAPTURE_CALLBACK));
  MY_LOGD("TakePicture: capturCallBack done");

  MY_LOGD("Check Raw File");
  char rawFilename[512];
  memset(rawFilename, 0, 512);

  rawStride = 0;
  rawWidth = 0;
  rawHeight = 0;
  rawBitDepth = 0;
  rawColorOrder = 0;

  memset(rawFilePath, 0, 1024);
  packFileSize = 0;

  char raw_prefix[10] = {'\0'};
  if ((CT_FORMAT_PURE == a_i4OutFormat) ||
      (CT_FORMAT_PURE_W == a_i4OutFormat)) {
    strncpy(raw_prefix, "pure-", 9);
  } else if ((CT_FORMAT_PROC == a_i4OutFormat) ||
             (CT_FORMAT_PROC_LSC_16 == a_i4OutFormat) ||
             (CT_FORMAT_PROC_W == a_i4OutFormat)) {
    strncpy(raw_prefix, "proc-", 9);
  }

  // 1. Get rawFilename
  MY_LOGD("Get rawFilename");
  DIR* dir;
  if ((dir = opendir("/mnt/vendor/cct"))) {
    struct dirent* ptr;

    while ((ptr = readdir(dir)) != NULL) {
      if (ptr->d_name == strstr(ptr->d_name, raw_prefix)) {
        MY_LOGD("rawFilename=%s", ptr->d_name);

        strncpy(rawFilename, ptr->d_name, 511);
        rawFilename[511] = 0;
        break;
      }
    }
    closedir(dir);
  } else {
    MY_LOGE("Failed to open dir: /mnt/vendor/cct");
    result = E_CCT_CALIBRATION_API_FAIL;
    goto CaptureFail;
  }

  // 2. Get Raw Stride/Width/Height/BitDepth/ColorOrder
  MY_LOGD("Get Raw Stride/Width/Height/BitDepth/ColorOrder");

  if (rawFilename[0]) {
    auto getValue = [](int& value, char*& _p) -> void {
      value = 0;
      int c;
      int digFlag = 0;
      do {
        c = *_p++;
        if (c >= '0' && c <= '9') {
          value = 10 * value + (c - '0');
          digFlag = 1;
        } else if (digFlag) {
          break;
        }
      } while (*_p);
    };

    char* t_fname = rawFilename;
    getValue(rawStride, t_fname);
    getValue(rawWidth, t_fname);
    getValue(rawHeight, t_fname);
    getValue(rawBitDepth, t_fname);
    getValue(rawColorOrder, t_fname);
  } else {
    MY_LOGE("Failed to Get Raw Stride/Width/Height/BitDepth/ColorOrder");
    result = E_CCT_CALIBRATION_API_FAIL;
    goto CaptureFail;
  }

  // 3. Get rawFilePath/packFileSize
  MY_LOGD("Get rawFilePath/packFileSize");

  if (rawFilename[0]) {
    MINT32 err = snprintf(rawFilePath, sizeof(rawFilePath), "%s/%s",
                          "/mnt/vendor/cct", rawFilename);
    if (err < 0)
      MY_LOGE("Fail to get rawFilePath");
    FILE* rawFile = fopen(rawFilePath, "rb");
    if (rawFile) {
      if (fseek(rawFile, 0, SEEK_END))
        MY_LOGE("fseek() fail!");
      packFileSize = ftell(rawFile);
      if (packFileSize == -1)
        MY_LOGE("ftell() fail!");
      if (fclose(rawFile))
        MY_LOGE("fclose() fail!");
    } else {
      MY_LOGE("File open failed: %s", rawFilePath);
      result = E_CCT_CALIBRATION_FILE_OPEN_FAIL;
      goto CaptureFail;
    }
  } else {
    MY_LOGE("Failed to Get rawFilePath/packFileSize");
    result = E_CCT_CALIBRATION_API_FAIL;
    goto CaptureFail;
  }

  return result;

CaptureFail:
  memset(rawFilePath, 0, 1024);
  packFileSize = 0;
  rawStride = 0;
  rawWidth = 0;
  rawHeight = 0;
  rawBitDepth = 0;
  rawColorOrder = 0;

  return result;
}

/////////////////////////////////////////////////////////////////////////
//
//   mrCalculateSlope () -
//!  brief calculate slope
//!
/////////////////////////////////////////////////////////////////////////
MRESULT CctHandle::CalculateSlope(DOUBLE a_dX0,
                                  DOUBLE a_dY0,
                                  DOUBLE a_dX1,
                                  DOUBLE a_dY1,
                                  DOUBLE a_dX2,
                                  DOUBLE a_dY2,
                                  DOUBLE a_dX3,
                                  DOUBLE a_dY3,
                                  DOUBLE& a_dSlope) {
  DOUBLE dTemp0 =
      4 * (a_dX0 * a_dY0 + a_dX1 * a_dY1 + a_dX2 * a_dY2 + a_dX3 * a_dY3);
  DOUBLE dTemp1 =
      (a_dX0 + a_dX1 + a_dX2 + a_dX3) * (a_dY0 + a_dY1 + a_dY2 + a_dY3);
  DOUBLE dTemp2 =
      4 * (a_dX0 * a_dX0 + a_dX1 * a_dX1 + a_dX2 * a_dX2 + a_dX3 * a_dX3);
  DOUBLE dTemp3 =
      (a_dX0 + a_dX1 + a_dX2 + a_dX3) * (a_dX0 + a_dX1 + a_dX2 + a_dX3);

  a_dSlope = (dTemp0 - dTemp1) / (dTemp2 - dTemp3);

  return S_CCT_CALIBRATION_OK;
}

/////////////////////////////////////////////////////////////////////////
//
//   mrExpLinearity () -
//!  @brief exposure time linearity test
//!  @param a_i4Gain: snsor gain (base = 1024)
//!  @param a_i4ExpMode: [0] exposure line [1] exposure time in us
//!  @param a_i4ExpStart: the starting exposure line or exposure time
//!  @param a_i4ExpEnd: the ending exposure line or exposure time
//!  @param a_i4ExpInterval: The exposure interval in exposure line or exposure
//!  time
//!  @param a_i4SensorMode: [0] preview [1] capture
//!  @param a_prSensorTestOutput: pointer to sensor test output structure
//!
/////////////////////////////////////////////////////////////////////////
MRESULT CctHandle::mrExpLinearity(
    MINT32 a_i4Gain,
    MINT32 a_i4ExpMode,
    MINT32 a_i4ExpStart,
    MINT32 a_i4ExpEnd,
    MINT32 a_i4ExpInterval,
    MINT32 a_i4SensorMode,
    ACDK_CDVT_SENSOR_TEST_OUTPUT_T* a_prSensorTestOutput) {
  MY_LOGD("+");
  MY_LOGD("a_i4Gain = %d", a_i4Gain);
  MY_LOGD("a_i4ExpMode = %d", a_i4ExpMode);
  MY_LOGD("a_i4ExpStart = %d", a_i4ExpStart);
  MY_LOGD("a_i4ExpEnd = %d", a_i4ExpEnd);
  MY_LOGD("a_i4ExpInterval = %d", a_i4ExpInterval);
  MY_LOGD("a_i4SensorMode = %d", a_i4SensorMode);

  MRESULT mrRet = S_CCT_CALIBRATION_OK;
  MUINT32 u4RetLen = 0;
  MINT32 i4SequenceNo = 0;

  a_prSensorTestOutput->i4ErrorCode = 0;  // No error

  MY_LOGD("Disable 3A");
  cct_OpDispatch(FT_CCT_OP_AWB_SET_ON_OFF, sizeof(MBOOL),
                 reinterpret_cast<MUINT8*>(&bFalseFlag), 0, NULL, &u4RetLen);
  cct_InternalOp(FT_CCT_OP_AF_SET_ON_OFF, sizeof(MBOOL),
                 reinterpret_cast<MUINT8*>(&bFalseFlag), 0, NULL, &u4RetLen);

  for (MINT32 i4Exp = a_i4ExpStart; i4Exp <= a_i4ExpEnd;
       i4Exp += a_i4ExpInterval) {
    MY_LOGD("[SET] ExpMode:%d Eposuretime = %d, AfeGain = %d", a_i4ExpMode,
            i4Exp, a_i4Gain);
    setPropInt("vendor.debug.ae_mgr.shutter", i4Exp);
    setPropInt("vendor.debug.ae_mgr.sensorgain", a_i4Gain);
    setPropInt("vendor.debug.ae_mgr.ispgain", 4096);
    if (a_i4SensorMode == CT_PROFILE_MODE_CAPTURE)
      setPropInt("vendor.debug.ae_mgr.capture.update", 1);
    else
      setPropInt("vendor.debug.ae_mgr.preview.update", 1);

    system_sleep(100);

    /*
     *   Take Picture
     */
    CT_OUT_FORMAT_T dump_format = CT_FORMAT_PURE;
    if (NSCam::Utils::Properties::property_get_int32("cct.rgbw.raw.mode", 0)
        == 1)
      dump_format = CT_FORMAT_PURE_W;
    if ((mrRet = TakePicture(a_i4SensorMode, dump_format, (5 * i4Exp))) !=
        S_CCT_CALIBRATION_OK) {
      MY_LOGE("TakePicture Fail");
      a_prSensorTestOutput->i4ErrorCode = 1;  // RAW analysis error
      goto Exit;
    }

    /*
     *   Raw Analysis
     */
    ACDK_CDVT_RAW_ANALYSIS_RESULT_T rawAnalysisResult = {};
    if ((mrRet = AnalyzeRAWImage(rawAnalysisResult)) != S_CCT_CALIBRATION_OK) {
      MY_LOGE("AnalyzeRAWImage Fail");
      a_prSensorTestOutput->i4ErrorCode = 1;  // RAW analysis error
      goto Exit;
    }

    if (i4SequenceNo >= 0)
      a_prSensorTestOutput->rRAWAnalysisResult[i4SequenceNo] =
          rawAnalysisResult;

    MY_LOGD(
        "(%d) Raw: Ravg=%4.2f, Gravg=%4.2f, Gbavg=%4.2f, Bavg=%4.2f, Median=%d",
        i4SequenceNo, rawAnalysisResult.fRAvg, rawAnalysisResult.fGrAvg,
        rawAnalysisResult.fGbAvg, rawAnalysisResult.fBAvg,
        rawAnalysisResult.u4Median);
    i4SequenceNo++;
  }

  a_prSensorTestOutput->i4TestCount = i4SequenceNo;

Exit:
  if (a_i4ExpMode) {
    MY_LOGD("Restore Exp Mode to Time base");
    if (a_i4SensorMode == CT_PROFILE_MODE_CAPTURE)
      setPropInt("vendor.debug.ae_mgr.capture.update", 0);
    else
      setPropInt("vendor.debug.ae_mgr.preview.update", 0);
  }

#if USE_DYNAMIC_BUF
  // free image buffer if it exist
  if (m_pucRawBuf != NULL) {
    free(m_pucRawBuf);
    m_pucRawBuf = NULL;
  }
#endif

  MY_LOGD("Restore 3A");
  if (a_i4SensorMode == CT_PROFILE_MODE_CAPTURE)
    setPropInt("vendor.debug.ae_mgr.capture.update", 0);
  else
    setPropInt("vendor.debug.ae_mgr.preview.update", 0);
  cct_InternalOp(FT_CCT_OP_AF_SET_ON_OFF, sizeof(MBOOL),
                 reinterpret_cast<MUINT8*>(&bTrueFlag), 0, NULL, &u4RetLen);
  cct_OpDispatch(FT_CCT_OP_AWB_SET_ON_OFF, sizeof(MBOOL),
                 reinterpret_cast<MUINT8*>(&bTrueFlag), 0, NULL, &u4RetLen);

  MY_LOGD("-");

  return mrRet;
}

/////////////////////////////////////////////////////////////////////////
//
//   mrGainLinearity () -
//!  @brief sensor gain linearity test
//!  @param a_i4ExpTime: exposure time in us
//!  @param a_i4GainStart: the starting senaor gain (base = 1024)
//!  @param a_i4GainEnd: the ending senaor gain (base = 1024)
//!  @param a_i4GainInterval: The test senaor gain interval (base = 1024)
//!  @param a_i4SensorMode: [0] preview [1] capture
//!  @param a_prSensorTestOutput: pointer to sensor test output structure
//!
/////////////////////////////////////////////////////////////////////////
MRESULT CctHandle::mrGainLinearity(
    MINT32 a_i4ExpTime,
    MINT32 a_i4GainStart,
    MINT32 a_i4GainEnd,
    MINT32 a_i4GainInterval,
    MINT32 a_i4SensorMode,
    ACDK_CDVT_SENSOR_TEST_OUTPUT_T* a_prSensorTestOutput) {
  MY_LOGD("+");
  MY_LOGD("a_i4ExpTime = %d", a_i4ExpTime);
  MY_LOGD("a_i4GainStart = %d", a_i4GainStart);
  MY_LOGD("a_i4GainEnd = %d", a_i4GainEnd);
  MY_LOGD("a_i4GainInterval = %d", a_i4GainInterval);
  MY_LOGD("a_i4SensorMode = %d", a_i4SensorMode);

  MRESULT mrRet = S_CCT_CALIBRATION_OK;
  MUINT32 u4RetLen = 0;
  MINT32 i4SequenceNo = 0;

  a_prSensorTestOutput->i4ErrorCode = 0;  // No error

  MY_LOGD("Disable 3A");
  cct_OpDispatch(FT_CCT_OP_AWB_SET_ON_OFF, sizeof(MBOOL),
                 reinterpret_cast<MUINT8*>(&bFalseFlag), 0, NULL, &u4RetLen);
  cct_InternalOp(FT_CCT_OP_AF_SET_ON_OFF, sizeof(MBOOL),
                 reinterpret_cast<MUINT8*>(&bFalseFlag), 0, NULL, &u4RetLen);

  for (MINT32 i4Gain = a_i4GainStart; i4Gain <= a_i4GainEnd;
       i4Gain += a_i4GainInterval) {
    MY_LOGD("[GET] u8ExposureTime = %d, u4Sensitivity = %d", a_i4ExpTime,
            i4Gain);
    setPropInt("vendor.debug.ae_mgr.shutter", a_i4ExpTime);
    setPropInt("vendor.debug.ae_mgr.sensorgain", i4Gain);
    setPropInt("vendor.debug.ae_mgr.ispgain", 4096);
    if (a_i4SensorMode == CT_PROFILE_MODE_CAPTURE)
      setPropInt("vendor.debug.ae_mgr.capture.update", 1);
    else
      setPropInt("vendor.debug.ae_mgr.preview.update", 1);

    system_sleep(100);

    /*
     *   Take Picture
     */
    CT_OUT_FORMAT_T dump_format = CT_FORMAT_PURE;
    if (NSCam::Utils::Properties::property_get_int32("cct.rgbw.raw.mode", 0)
        == 1)
      dump_format = CT_FORMAT_PURE_W;
    if ((mrRet = TakePicture(a_i4SensorMode, dump_format,
                             (5 * a_i4ExpTime))) != S_CCT_CALIBRATION_OK) {
      MY_LOGE("TakePicture Fail");
      a_prSensorTestOutput->i4ErrorCode = 1;  // RAW analysis error
      goto Exit;
    }

    /*
     *   Raw Analysis
     */
    ACDK_CDVT_RAW_ANALYSIS_RESULT_T rawAnalysisResult = {};
    if ((mrRet = AnalyzeRAWImage(rawAnalysisResult)) != S_CCT_CALIBRATION_OK) {
      MY_LOGE("AnalyzeRAWImage Fail");
      a_prSensorTestOutput->i4ErrorCode = 1;  // RAW analysis error
      goto Exit;
    }

    if (i4SequenceNo >= 0)
      a_prSensorTestOutput->rRAWAnalysisResult[i4SequenceNo] =
          rawAnalysisResult;

    MY_LOGD(
        "(%d) Raw: Ravg=%4.2f, Gravg=%4.2f, Gbavg=%4.2f, Bavg=%4.2f, Median=%d",
        i4SequenceNo, rawAnalysisResult.fRAvg, rawAnalysisResult.fGrAvg,
        rawAnalysisResult.fGbAvg, rawAnalysisResult.fBAvg,
        rawAnalysisResult.u4Median);

    i4SequenceNo++;
  }

  a_prSensorTestOutput->i4TestCount = i4SequenceNo;

Exit:

#if USE_DYNAMIC_BUF
  // free image buffer if it exist
  if (m_pucRawBuf != NULL) {
    free(m_pucRawBuf);
    m_pucRawBuf = NULL;
  }
#endif

  MY_LOGD("Restore 3A");
  if (a_i4SensorMode == CT_PROFILE_MODE_CAPTURE)
    setPropInt("vendor.debug.ae_mgr.capture.update", 0);
  else
    setPropInt("vendor.debug.ae_mgr.preview.update", 0);
  cct_InternalOp(FT_CCT_OP_AF_SET_ON_OFF, sizeof(MBOOL),
                 reinterpret_cast<MUINT8*>(&bTrueFlag), 0, NULL, &u4RetLen);
  cct_OpDispatch(FT_CCT_OP_AWB_SET_ON_OFF, sizeof(MBOOL),
                 reinterpret_cast<MUINT8*>(&bTrueFlag), 0, NULL, &u4RetLen);

  MY_LOGD("-");

  return mrRet;
}

/////////////////////////////////////////////////////////////////////////
//
//   mrGainTableLinearity () -
//!  @brief sensor gain linearity test (gain table)
//!  @param a_i4ExpTime: exposure time in us
//!  @param a_i4GainTableSize: gain table dimension
//!  @param a_pi4GainTable: pointer to gain table
//!  @param a_i4SensorMode: [0] preview [1] capture
//!  @param a_prSensorTestOutput: pointer to sensor test output structure
//!
/////////////////////////////////////////////////////////////////////////
MRESULT CctHandle::mrGainTableLinearity(
    MINT32 a_i4ExpTime,
    MINT32 a_i4GainTableSize,
    MINT32* a_pi4GainTable,
    MINT32 a_i4SensorMode,
    ACDK_CDVT_SENSOR_TEST_OUTPUT_T* a_prSensorTestOutput) {
  MY_LOGD("+");
  MY_LOGD("a_i4ExpTime = %d", a_i4ExpTime);
  MY_LOGD("a_i4GainTableSize = %d", a_i4GainTableSize);

  for (MINT32 i = 0; i < a_i4GainTableSize; i++) {
    MY_LOGD("GAIN_TABLE [%d] = %d", i, a_pi4GainTable[i]);
  }
  MY_LOGD("a_i4SensorMode = %d\n", a_i4SensorMode);
  MY_LOGD("=====================\n");

  MRESULT mrRet = S_CCT_CALIBRATION_OK;
  MUINT32 u4RetLen = 0;
  MINT32 i4SequenceNo = 0;

  a_prSensorTestOutput->i4ErrorCode = 0;  // No error

  MY_LOGD("Disable 3A");
  cct_OpDispatch(FT_CCT_OP_AWB_SET_ON_OFF, sizeof(MBOOL),
                 reinterpret_cast<MUINT8*>(&bFalseFlag), 0, NULL, &u4RetLen);
  cct_InternalOp(FT_CCT_OP_AF_SET_ON_OFF, sizeof(MBOOL),
                 reinterpret_cast<MUINT8*>(&bFalseFlag), 0, NULL, &u4RetLen);

  for (MINT32 i4GainTableIndex = 0; i4GainTableIndex < a_i4GainTableSize;
       i4GainTableIndex++) {
    MY_LOGD("[SET] Eposuretime = %d, AfeGain = %d", a_i4ExpTime,
            a_pi4GainTable[i4GainTableIndex]);

    setPropInt("vendor.debug.ae_mgr.shutter", a_i4ExpTime);
    setPropInt("vendor.debug.ae_mgr.sensorgain",
               a_pi4GainTable[i4GainTableIndex]);
    setPropInt("vendor.debug.ae_mgr.ispgain", 4096);
    if (a_i4SensorMode == CT_PROFILE_MODE_CAPTURE)
      setPropInt("vendor.debug.ae_mgr.capture.update", 1);
    else
      setPropInt("vendor.debug.ae_mgr.preview.update", 1);

    system_sleep(100);

    /*
     *   Take Picture
     */
    CT_OUT_FORMAT_T dump_format = CT_FORMAT_PURE;
    if (NSCam::Utils::Properties::property_get_int32("cct.rgbw.raw.mode", 0)
        == 1)
      dump_format = CT_FORMAT_PURE_W;
    if ((mrRet = TakePicture(a_i4SensorMode, dump_format,
                             (5 * a_i4ExpTime))) != S_CCT_CALIBRATION_OK) {
      MY_LOGE("TakePicture Fail \n");
      a_prSensorTestOutput->i4ErrorCode = 1;  // RAW analysis error
      goto Exit;
    }

    /*
     *   Raw Analysis
     */
    ACDK_CDVT_RAW_ANALYSIS_RESULT_T rawAnalysisResult = {};
    if ((mrRet = AnalyzeRAWImage(rawAnalysisResult)) != S_CCT_CALIBRATION_OK) {
      MY_LOGE("AnalyzeRAWImage Fail");
      a_prSensorTestOutput->i4ErrorCode = 1;  // RAW analysis error
      goto Exit;
    }

    if (i4SequenceNo >= 0)
      a_prSensorTestOutput->rRAWAnalysisResult[i4SequenceNo] =
          rawAnalysisResult;

    MY_LOGD(
        "(%d) Raw: Ravg=%4.2f, Gravg=%4.2f, Gbavg=%4.2f, Bavg=%4.2f, Median=%d",
        i4SequenceNo, rawAnalysisResult.fRAvg, rawAnalysisResult.fGrAvg,
        rawAnalysisResult.fGbAvg, rawAnalysisResult.fBAvg,
        rawAnalysisResult.u4Median);
    i4SequenceNo++;
  }

  a_prSensorTestOutput->i4TestCount = i4SequenceNo;

Exit:

#if USE_DYNAMIC_BUF
  // free image buffer if it exist
  if (m_pucRawBuf != NULL) {
    free(m_pucRawBuf);
    m_pucRawBuf = NULL;
  }
#endif

  MY_LOGD("Restore 3A");
  if (a_i4SensorMode == CT_PROFILE_MODE_CAPTURE)
    setPropInt("vendor.debug.ae_mgr.capture.update", 0);
  else
    setPropInt("vendor.debug.ae_mgr.preview.update", 0);
  cct_InternalOp(FT_CCT_OP_AF_SET_ON_OFF, sizeof(MBOOL),
                 reinterpret_cast<MUINT8*>(&bTrueFlag), 0, NULL, &u4RetLen);
  cct_OpDispatch(FT_CCT_OP_AWB_SET_ON_OFF, sizeof(MBOOL),
                 reinterpret_cast<MUINT8*>(&bTrueFlag), 0, NULL, &u4RetLen);

  MY_LOGD("-");

  return mrRet;
}

/////////////////////////////////////////////////////////////////////////
//
//   mrOBStability () -
//!  @brief OB stability test
//!  @param a_i4ExpTime: exposure time in us
//!  @param a_i4GainStart: the starting senaor gain (base = 1024)
//!  @param a_i4GainEnd: the ending senaor gain (base = 1024)
//!  @param a_i4GainInterval: The test senaor gain interval (base = 1024)
//!  @param a_i4SensorMode: [0] preview [1] capture
//!  @param a_prSensorTestOutput: pointer to sensor test output structure
//!
/////////////////////////////////////////////////////////////////////////
MRESULT CctHandle::mrOBStability(
    MINT32 a_i4ExpTime,
    MINT32 a_i4GainStart,
    MINT32 a_i4GainEnd,
    MINT32 a_i4GainInterval,
    MINT32 a_i4SensorMode,
    ACDK_CDVT_SENSOR_TEST_OUTPUT_T* a_prSensorTestOutput) {
  MY_LOGD("+");
  MY_LOGD("a_i4ExpTime = %d", a_i4ExpTime);
  MY_LOGD("a_i4GainStart = %d", a_i4GainStart);
  MY_LOGD("a_i4GainEnd = %d", a_i4GainEnd);
  MY_LOGD("a_i4GainInterval = %d", a_i4GainInterval);
  MY_LOGD("a_i4SensorMode = %d", a_i4SensorMode);

  MRESULT mrRet = S_CCT_CALIBRATION_OK;
  MUINT32 u4RetLen = 0;
  MINT32 i4SequenceNo = 0;
  MINT32 i4TestCnt, i4Gain;

  a_prSensorTestOutput->i4ErrorCode = 0;  // No error

  if (a_i4GainStart == a_i4GainEnd) {
    i4TestCnt = a_i4GainInterval;
  } else {
    i4TestCnt = ((a_i4GainEnd - a_i4GainStart) + (a_i4GainInterval - 1)) /
                a_i4GainInterval;

    if (((a_i4GainEnd - a_i4GainStart) % a_i4GainInterval) == 0) {
      i4TestCnt++;
    }
  }

  MY_LOGD("[mrOBStability] Test Count = %d", i4TestCnt);

  MY_LOGD("Disable 3A");
  cct_OpDispatch(FT_CCT_OP_AWB_SET_ON_OFF, sizeof(MBOOL),
                 reinterpret_cast<MUINT8*>(&bFalseFlag), 0, NULL, &u4RetLen);
  cct_InternalOp(FT_CCT_OP_AF_SET_ON_OFF, sizeof(MBOOL),
                 reinterpret_cast<MUINT8*>(&bFalseFlag), 0, NULL, &u4RetLen);

  for (int i = 0; i < i4TestCnt; i++) {
    (a_i4GainStart == a_i4GainEnd)
        ? (i4Gain = a_i4GainStart)
        : (i4Gain = a_i4GainStart + (i * a_i4GainInterval));
    MY_LOGD("[SET] Eposuretime = %d, AfeGain = %d", a_i4ExpTime, i4Gain);

    setPropInt("vendor.debug.ae_mgr.shutter", a_i4ExpTime);
    setPropInt("vendor.debug.ae_mgr.sensorgain", i4Gain);
    setPropInt("vendor.debug.ae_mgr.ispgain", 4096);
    if (a_i4SensorMode == CT_PROFILE_MODE_CAPTURE)
      setPropInt("vendor.debug.ae_mgr.capture.update", 1);
    else
      setPropInt("vendor.debug.ae_mgr.preview.update", 1);

    system_sleep(100);

    /*
     *   Take Picture
     */
    CT_OUT_FORMAT_T dump_format = CT_FORMAT_PURE;
    if (NSCam::Utils::Properties::property_get_int32("cct.rgbw.raw.mode", 0)
        == 1)
      dump_format = CT_FORMAT_PURE_W;
    if ((mrRet = TakePicture(a_i4SensorMode, dump_format,
                             (5 * a_i4ExpTime))) != S_CCT_CALIBRATION_OK) {
      MY_LOGE("TakePicture Fail ");
      a_prSensorTestOutput->i4ErrorCode = 1;  // RAW analysis error
      goto Exit;
    }

    /*
     *   Raw Analysis
     */
    ACDK_CDVT_RAW_ANALYSIS_RESULT_T rawAnalysisResult = {};
    if ((mrRet = AnalyzeRAWImage(rawAnalysisResult)) != S_CCT_CALIBRATION_OK) {
      MY_LOGE("AnalyzeRAWImage Fail");
      a_prSensorTestOutput->i4ErrorCode = 1;  // RAW analysis error
      goto Exit;
    }

    if (i4SequenceNo >= 0)
      a_prSensorTestOutput->rRAWAnalysisResult[i4SequenceNo] =
          rawAnalysisResult;

    MY_LOGD(
        "(%d) Raw: Ravg=%4.2f, Gravg=%4.2f, Gbavg=%4.2f, Bavg=%4.2f, Median=%d",
        i4SequenceNo, rawAnalysisResult.fRAvg, rawAnalysisResult.fGrAvg,
        rawAnalysisResult.fGbAvg, rawAnalysisResult.fBAvg,
        rawAnalysisResult.u4Median);

    i4SequenceNo++;
  }

  a_prSensorTestOutput->i4TestCount = i4SequenceNo;

Exit:

#if USE_DYNAMIC_BUF
  // free image buffer if it exist
  if (m_pucRawBuf != NULL) {
    free(m_pucRawBuf);
    m_pucRawBuf = NULL;
  }
#endif

  MY_LOGD("Restore 3A");
  if (a_i4SensorMode == CT_PROFILE_MODE_CAPTURE)
    setPropInt("vendor.debug.ae_mgr.capture.update", 0);
  else
    setPropInt("vendor.debug.ae_mgr.preview.update", 0);
  cct_InternalOp(FT_CCT_OP_AF_SET_ON_OFF, sizeof(MBOOL),
                 reinterpret_cast<MUINT8*>(&bTrueFlag), 0, NULL, &u4RetLen);
  cct_OpDispatch(FT_CCT_OP_AWB_SET_ON_OFF, sizeof(MBOOL),
                 reinterpret_cast<MUINT8*>(&bTrueFlag), 0, NULL, &u4RetLen);

  MY_LOGD("-");

  return mrRet;
}

/////////////////////////////////////////////////////////////////////////
//
//   mrGainTableOBStability () -
//!  @brief OB stability test (gain table)
//!  @param a_i4ExpTime: exposure time in us
//!  @param a_i4GainTableSize: gain table dimension
//!  @param a_pi4GainTable: pointer to gain table
//!  @param a_i4SensorMode: [0] preview [1] capture
//!  @param a_prSensorTestOutput: pointer to sensor test output structure
//!
/////////////////////////////////////////////////////////////////////////
MRESULT CctHandle::mrGainTableOBStability(
    MINT32 a_i4ExpTime,
    MINT32 a_i4GainTableSize,
    MINT32* a_pi4GainTable,
    MINT32 a_i4SensorMode,
    ACDK_CDVT_SENSOR_TEST_OUTPUT_T* a_prSensorTestOutput) {
  MY_LOGD("+");
  MY_LOGD("a_i4ExpTime = %d", a_i4ExpTime);
  MY_LOGD("a_i4GainTableSize = %d", a_i4GainTableSize);
  MY_LOGD("a_i4SensorMode = %d", a_i4SensorMode);

  for (int i = 0; i < a_i4GainTableSize; i++) {
    MY_LOGD("GAIN_TABLE[%d] = %d", i, a_pi4GainTable[i]);
  }

  MRESULT mrRet = S_CCT_CALIBRATION_OK;
  MUINT32 u4RetLen = 0;
  MINT32 i4SequenceNo = 0;
  MINT32 i4TestCnt, i4Gain;

  a_prSensorTestOutput->i4ErrorCode = 0;  // No error

  MY_LOGD("Disable 3A");
  cct_OpDispatch(FT_CCT_OP_AWB_SET_ON_OFF, sizeof(MBOOL),
                 reinterpret_cast<MUINT8*>(&bFalseFlag), 0, NULL, &u4RetLen);
  cct_InternalOp(FT_CCT_OP_AF_SET_ON_OFF, sizeof(MBOOL),
                 reinterpret_cast<MUINT8*>(&bFalseFlag), 0, NULL, &u4RetLen);

  for (MINT32 i4GainTableIndex = 0; i4GainTableIndex < a_i4GainTableSize;
       i4GainTableIndex++) {
    MY_LOGD("[SET] Eposuretime = %d, AfeGain = %d", a_i4ExpTime,
            a_pi4GainTable[i4GainTableIndex]);

    setPropInt("vendor.debug.ae_mgr.shutter", a_i4ExpTime);
    setPropInt("vendor.debug.ae_mgr.sensorgain",
               a_pi4GainTable[i4GainTableIndex]);
    setPropInt("vendor.debug.ae_mgr.ispgain", 4096);
    if (a_i4SensorMode == CT_PROFILE_MODE_CAPTURE)
      setPropInt("vendor.debug.ae_mgr.capture.update", 1);
    else
      setPropInt("vendor.debug.ae_mgr.preview.update", 1);

    system_sleep(100);

    /*
     *   Take Picture
     */
    CT_OUT_FORMAT_T dump_format = CT_FORMAT_PURE;
    if (NSCam::Utils::Properties::property_get_int32("cct.rgbw.raw.mode", 0)
        == 1)
      dump_format = CT_FORMAT_PURE_W;
    if ((mrRet = TakePicture(a_i4SensorMode, dump_format,
                             (5 * a_i4ExpTime))) != S_CCT_CALIBRATION_OK) {
      MY_LOGE("TakePicture Fail ");
      a_prSensorTestOutput->i4ErrorCode = 1;  // RAW analysis error
      goto Exit;
    }

    /*
     *   Raw Analysis
     */
    ACDK_CDVT_RAW_ANALYSIS_RESULT_T rawAnalysisResult = {};
    if ((mrRet = AnalyzeRAWImage(rawAnalysisResult)) != S_CCT_CALIBRATION_OK) {
      MY_LOGE("AnalyzeRAWImage Fail");
      a_prSensorTestOutput->i4ErrorCode = 1;  // RAW analysis error
      goto Exit;
    }

    if (i4SequenceNo >= 0)
      a_prSensorTestOutput->rRAWAnalysisResult[i4SequenceNo] =
          rawAnalysisResult;

    MY_LOGD(
        "(%d) Raw: Ravg=%4.2f, Gravg=%4.2f, Gbavg=%4.2f, Bavg=%4.2f, Median=%d",
        i4SequenceNo, rawAnalysisResult.fRAvg, rawAnalysisResult.fGrAvg,
        rawAnalysisResult.fGbAvg, rawAnalysisResult.fBAvg,
        rawAnalysisResult.u4Median);

    i4SequenceNo++;
  }

  a_prSensorTestOutput->i4TestCount = i4SequenceNo;

Exit:

#if USE_DYNAMIC_BUF
  // free image buffer if it exist
  if (m_pucRawBuf != NULL) {
    free(m_pucRawBuf);
    m_pucRawBuf = NULL;
  }
#endif

  MY_LOGD("Restore 3A");
  if (a_i4SensorMode == CT_PROFILE_MODE_CAPTURE)
    setPropInt("vendor.debug.ae_mgr.capture.update", 0);
  else
    setPropInt("vendor.debug.ae_mgr.preview.update", 0);

  cct_InternalOp(FT_CCT_OP_AF_SET_ON_OFF, sizeof(MBOOL),
                 reinterpret_cast<MUINT8*>(&bTrueFlag), 0, NULL, &u4RetLen);
  cct_OpDispatch(FT_CCT_OP_AWB_SET_ON_OFF, sizeof(MBOOL),
                 reinterpret_cast<MUINT8*>(&bTrueFlag), 0, NULL, &u4RetLen);

  MY_LOGD("-");

  return mrRet;
}

/////////////////////////////////////////////////////////////////////////
//
//   mrCalOB () -
//!  @brief OB calibration
//!  @param a_i4ExpTime: exposure time in us
//!  @param a_i4Gain: senaor gain (base = 1024)
//!  @param a_i4RepeatTimes: repeat times for OB calibration
//!  @param a_i4SensorMode: [0] preview [1] capture
//!  @param prSensorCalibrationOutput: pointer to sensor calibration output
//!  structure
//!
/////////////////////////////////////////////////////////////////////////
MRESULT CctHandle::mrCalOB(
    MINT32 a_i4ExpTime,
    MINT32 a_i4Gain,
    MINT32 a_i4RepeatTimes,
    MINT32 a_i4SensorMode,
    ACDK_CDVT_SENSOR_CALIBRATION_OUTPUT_T* prSensorCalibrationOutput) {
  MY_LOGD("+");
  MY_LOGD("a_i4ExpTime = %d\n", a_i4ExpTime);
  MY_LOGD("a_i4Gain = %d\n", a_i4Gain);
  MY_LOGD("a_i4RepeatTimes = %d\n", a_i4RepeatTimes);
  MY_LOGD("a_i4SensorMode = %d\n", a_i4SensorMode);

  MRESULT mrRet = S_CCT_CALIBRATION_OK;
  MUINT32 u4RetLen = 0;
  MINT32 i4SequenceNo = 0;
  MINT32 u4OBSum = 0;

  prSensorCalibrationOutput->i4ErrorCode = 0;  // No error

  MY_LOGD("Disable 3A");
  cct_OpDispatch(FT_CCT_OP_AWB_SET_ON_OFF, sizeof(MBOOL),
                 reinterpret_cast<MUINT8*>(&bFalseFlag), 0, NULL, &u4RetLen);
  cct_InternalOp(FT_CCT_OP_AF_SET_ON_OFF, sizeof(MBOOL),
                 reinterpret_cast<MUINT8*>(&bFalseFlag), 0, NULL, &u4RetLen);

  for (MINT32 i = 0; i < a_i4RepeatTimes; i++) {
    MY_LOGD("[SET] Eposuretime = %d, AfeGain = %d", a_i4ExpTime, a_i4Gain);

    setPropInt("vendor.debug.ae_mgr.shutter", a_i4ExpTime);
    setPropInt("vendor.debug.ae_mgr.sensorgain", a_i4Gain);
    setPropInt("vendor.debug.ae_mgr.ispgain", 4096);
    if (a_i4SensorMode == CT_PROFILE_MODE_CAPTURE)
      setPropInt("vendor.debug.ae_mgr.capture.update", 1);
    else
      setPropInt("vendor.debug.ae_mgr.preview.update", 1);

    system_sleep(100);

    /*
     *   Take Picture
     */
    CT_OUT_FORMAT_T dump_format = CT_FORMAT_PURE;
    if (NSCam::Utils::Properties::property_get_int32("cct.rgbw.raw.mode", 0)
        == 1)
      dump_format = CT_FORMAT_PURE_W;
    if ((mrRet = TakePicture(a_i4SensorMode, dump_format,
                             (5 * a_i4ExpTime))) != S_CCT_CALIBRATION_OK) {
      MY_LOGE("TakePicture Fail \n");
      prSensorCalibrationOutput->i4ErrorCode = 1;  // RAW analysis error
      goto Exit;
    }

    /*
     *   Raw Analysis
     */
    ACDK_CDVT_RAW_ANALYSIS_RESULT_T rawAnalysisResult = {};
    if ((mrRet = AnalyzeRAWImage(rawAnalysisResult)) != S_CCT_CALIBRATION_OK) {
      MY_LOGE("AnalyzeRAWImage Fail");
      prSensorCalibrationOutput->i4ErrorCode = 1;  // RAW analysis error
      goto Exit;
    } else {
      u4OBSum += rawAnalysisResult.u4Median;
    }

    MY_LOGD(
        "(%d) Raw: Ravg=%4.2f, Gravg=%4.2f, Gbavg=%4.2f, Bavg=%4.2f, Median=%d",
        i4SequenceNo, rawAnalysisResult.fRAvg, rawAnalysisResult.fGrAvg,
        rawAnalysisResult.fGbAvg, rawAnalysisResult.fBAvg,
        rawAnalysisResult.u4Median);

    i4SequenceNo++;
  }

  prSensorCalibrationOutput->i4OB =
      (MINT32)((((DOUBLE)u4OBSum) / a_i4RepeatTimes) + 0.5);

Exit:

#if USE_DYNAMIC_BUF
  // free image buffer if it exist
  if (m_pucRawBuf != NULL) {
    free(m_pucRawBuf);
    m_pucRawBuf = NULL;
  }
#endif
  MY_LOGD("Restore 3A");
  if (a_i4SensorMode == CT_PROFILE_MODE_CAPTURE)
    setPropInt("vendor.debug.ae_mgr.capture.update", 0);
  else
    setPropInt("vendor.debug.ae_mgr.preview.update", 0);

  cct_InternalOp(FT_CCT_OP_AF_SET_ON_OFF, sizeof(MBOOL),
                 reinterpret_cast<MUINT8*>(&bTrueFlag), 0, NULL, &u4RetLen);
  cct_OpDispatch(FT_CCT_OP_AWB_SET_ON_OFF, sizeof(MBOOL),
                 reinterpret_cast<MUINT8*>(&bTrueFlag), 0, NULL, &u4RetLen);

  MY_LOGD("-");

  return mrRet;
}

#define OB_SLOPEx1_UNIT (512)
#include <math.h>

/////////////////////////////////////////////////////////////////////////
//
//   mrCalMinISO () -
//!  @brief minimum ISO calibration
//!  @param a_i4LV: LV of light source box (format: real LV x 10; ex. 100 =
//!  LV10)
//!  @param a_i4FNo: lens f/number (format: real f/number x 10; ex. 28 = f/2.8)
//!  @param a_i4OBLevel: sensor OB level
//!  @param a_i450Hz60Hz: [0] 50Hz [1] 60Hz
//!  @param a_i4SensorMode: [0] preview [1] capture
//!  @param prSensorCalibrationOutput: pointer to sensor calibration output
//!  structure
//!
/////////////////////////////////////////////////////////////////////////
MRESULT CctHandle::mrCalMinISO(
    MINT32 a_i4LV,
    MINT32 a_i4FNo,
    MINT32 a_i4OBLevel,
    MINT32 a_i450Hz60Hz,
    MINT32 a_i4SensorMode,
    ACDK_CDVT_SENSOR_CALIBRATION_OUTPUT_T* prSensorCalibrationOutput) {
  MY_LOGD("+");
  MY_LOGD("a_i4LV = %d", a_i4LV);
  MY_LOGD("a_i4FNo = %d", a_i4FNo);
  MY_LOGD("a_i4OBLevel = %d", a_i4OBLevel);
  MY_LOGD("a_i450Hz60Hz = %d", a_i450Hz60Hz);
  MY_LOGD("a_i4SensorMode = %d", a_i4SensorMode);

  MRESULT mrRet = S_CCT_CALIBRATION_OK;
  MUINT32 u4RetLen = 0;
  MINT32 i4SequenceNo = 0;
  MINT32 u4OBSum = 0;

  prSensorCalibrationOutput->i4ErrorCode = 0;  // No error

  /*
   *   Disable Auto Mode for Capture
   */
  MY_LOGD("Disable 3A");
  cct_OpDispatch(FT_CCT_OP_AWB_SET_ON_OFF, sizeof(MBOOL),
                 reinterpret_cast<MUINT8*>(&bFalseFlag), 0, NULL, &u4RetLen);
  cct_InternalOp(FT_CCT_OP_AF_SET_ON_OFF, sizeof(MBOOL),
                 reinterpret_cast<MUINT8*>(&bFalseFlag), 0, NULL, &u4RetLen);

  DOUBLE dFNo;                 // F/Number
  DOUBLE dAV;                  // AV
  DOUBLE dLV;                  // LV
  DOUBLE dTV;                  // TV
  DOUBLE dDefaultExpTInSec;    // Default exposure time in sec
  MINT32 i4DefaultExpTInUS;    // Default exposure time in us
  DOUBLE dDefaultExpTGavg;     // G average with default exposure time
  DOUBLE dTargetGavg;          // Target G average (18% reflectance)
  DOUBLE dTargetExpTInSec;     // Target exposure time in sec
  MINT32 i4TargetExpTInUS;     // Target exposure time in us
  MINT32 i4TargetExpTInUs_UA;  // Flicker-free target exposure time (upper
                               // approximation)
  MINT32 i4TargetExpTInUs_LA;  // Flicker-free target exposure time (lower
                               // approximation)
  DOUBLE dTargetGavg_UA;       // G average with i4TargetExpTInUs_UA
  DOUBLE dTargetGavg_LA;       // G average with i4TargetExpTInUs_LA
  DOUBLE dMinimumISO;          // Minimum ISO
  MINT32 i4Gain = 1024;        // Sensor gain = 1024
  // ISP_NVRAM_OBC_T obc;
  MINT32 backup_bypass;
  ACDK_CDVT_RAW_ANALYSIS_RESULT_T rawAnalysisResult = {};

  /*
   *   Use OBCGain to Compensate OB Level
   */
  MUINT32 u4OBISPRAWGain = (MUINT32)(
      (((DOUBLE)1023) / (1023 - a_i4OBLevel)) * OB_SLOPEx1_UNIT + 0.5);

  /*
   *   Enable Dynamic Bypass
   */

  /*
   *   Prepare OB
   */

  prSensorCalibrationOutput->i4ErrorCode = 0;  // no error

  /*  STEP 1
   *   Calculate Flicker Free Default Exposure Time
   */
  MY_LOGD("____STEP 1. Calculate Flicker-Free Default Exposure Time____");

  /*
   *   Calculate default exposure time (assume minimum ISO = 100)
   */
  dFNo = ((DOUBLE)a_i4FNo) / 10;
  dAV = 2 * log10((DOUBLE)dFNo) /
        log10((DOUBLE)2);  // AV = 2xlog2(f/no) = 2xlog10(f/no)/log10(2);
  dLV = ((DOUBLE)a_i4LV) / 10;
  dTV = dLV - dAV;                      // TV = LV - AV
  dDefaultExpTInSec = pow(2, 0 - dTV);  // T = 2^-TV (uint: sec)
  i4DefaultExpTInUS = (MINT32)(dDefaultExpTInSec * 1000000 + 0.5);

  if (a_i450Hz60Hz == 0) {  // 50Hz
    i4DefaultExpTInUS = (i4DefaultExpTInUS / 10000 + 1) * 10000;
  } else {  // 60Hz
    i4DefaultExpTInUS = (i4DefaultExpTInUS / 8333 + 1) * 8333;
  }

  dDefaultExpTInSec = ((DOUBLE)i4DefaultExpTInUS) / 1000000;

  MY_LOGD("[F/Number] = %4.2f", dFNo);
  MY_LOGD("[AV] = %4.2f", dAV);
  MY_LOGD("[LV] = %4.2f", dLV);
  MY_LOGD("[TV] = %4.2f", dTV);
  MY_LOGD("[Default Exposure Time in SEC] = %2.15f", dDefaultExpTInSec);
  MY_LOGD("[Default Exposure Time in US] = %d", i4DefaultExpTInUS);
  MY_LOGD("[Flicker-Free Default Exposure Time in SEC] = %2.15f",
          dDefaultExpTInSec);
  MY_LOGD("[Flicker-Free Default Exposure Time in US] = %d", i4DefaultExpTInUS);

  /*  STEP 2
   *   Calculate Target Exposure Time
   */
  MY_LOGD("____STEP 2. Calculate Target Exposure Time____");

  MY_LOGD("[SET] Eposuretime = %d, AfeGain = %d", i4DefaultExpTInUS, i4Gain);

  setPropInt("vendor.debug.ae_mgr.shutter", i4DefaultExpTInUS);
  setPropInt("vendor.debug.ae_mgr.sensorgain", i4Gain);
  setPropInt("vendor.debug.ae_mgr.ispgain", 4096);
  if (a_i4SensorMode == CT_PROFILE_MODE_CAPTURE)
    setPropInt("vendor.debug.ae_mgr.capture.update", 1);
  else
    setPropInt("vendor.debug.ae_mgr.preview.update", 1);

  system_sleep(100);

  /*
   *   Take Picture
   */
  CT_OUT_FORMAT_T dump_format = CT_FORMAT_PROC_LSC_16;
    if (NSCam::Utils::Properties::property_get_int32("cct.rgbw.raw.mode", 0)
        == 1)
      dump_format = CT_FORMAT_PROC_W;
  if ((mrRet = TakePicture(a_i4SensorMode, dump_format,
                           (5 * i4DefaultExpTInUS))) != S_CCT_CALIBRATION_OK) {
    MY_LOGE("TakePicture Fail ");
    prSensorCalibrationOutput->i4ErrorCode = 1;  // RAW analysis error
    goto Exit;
  }

  /*
   *   Raw Analysis
   */
  if ((mrRet = AnalyzeRAWImage(rawAnalysisResult)) != S_CCT_CALIBRATION_OK) {
    MY_LOGE("AnalyzeRAWImage Fail");
    prSensorCalibrationOutput->i4ErrorCode = 1;  // RAW analysis error
    goto Exit;
  }

  MY_LOGD(
      "(%d) Raw: Ravg=%4.2f, Gravg=%4.2f, Gbavg=%4.2f, Bavg=%4.2f, Median=%d",
      i4SequenceNo, rawAnalysisResult.fRAvg, rawAnalysisResult.fGrAvg,
      rawAnalysisResult.fGbAvg, rawAnalysisResult.fBAvg,
      rawAnalysisResult.u4Median);

  // Calculate target exposure time
  dDefaultExpTGavg = (rawAnalysisResult.fGrAvg + rawAnalysisResult.fGbAvg) / 2;
  dTargetGavg = 0.18 * 1023;  // 18% reflectance
  dTargetExpTInSec = (dDefaultExpTInSec * dTargetGavg) / dDefaultExpTGavg;
  i4TargetExpTInUS = (MINT32)(dTargetExpTInSec * 1000000 + 0.5);

  MY_LOGD("[Gavg with Default Exposure Time] = %4.2f", dDefaultExpTGavg);
  MY_LOGD("[Target Gavg] = %4.2f", dTargetGavg);
  MY_LOGD("[Target Exposure Time in SEC] = %2.15f", dTargetExpTInSec);
  MY_LOGD("[Target Exposure Time in US] = %d", i4TargetExpTInUS);

  if (i4TargetExpTInUS > 1000000) {              // > 1sec
    prSensorCalibrationOutput->i4ErrorCode = 2;  // Luminance level is too dark
    goto Exit;
  }

  if (a_i450Hz60Hz == 0) {  // 50Hz
    if (i4TargetExpTInUS < 10000) {
      prSensorCalibrationOutput->i4ErrorCode =
          3;  // Luminance level is too bright
      goto Exit;
    }

    i4TargetExpTInUs_LA = (i4TargetExpTInUS / 10000) * 10000;
    i4TargetExpTInUs_UA = i4TargetExpTInUs_LA + 10000;
  } else {  // 60Hz
    if (i4TargetExpTInUS < 8333) {
      prSensorCalibrationOutput->i4ErrorCode =
          3;  // Luminance level is too bright
      goto Exit;
    }

    i4TargetExpTInUs_LA = (i4TargetExpTInUS / 8333) * 8333;
    i4TargetExpTInUs_UA = i4TargetExpTInUs_LA + 8333;
  }

  MY_LOGD("[Flicker-Free Target Exposure Time Upper Approximation in US] = %d",
          i4TargetExpTInUs_UA);
  MY_LOGD("[Flicker-Free Target Exposure Time Lower Approximation in US] = %d",
          i4TargetExpTInUs_LA);

  /*
   *  Step 3. Get target G average (lower approximation)____
   */
  MY_LOGD("____STEP 3. Get Target G Average (Lower Approximation)____");

  MY_LOGD("[SET] Eposuretime = %d, AfeGain = %d", i4TargetExpTInUs_LA, i4Gain);

  setPropInt("vendor.debug.ae_mgr.shutter", i4TargetExpTInUs_LA);
  setPropInt("vendor.debug.ae_mgr.sensorgain", i4Gain);
  setPropInt("vendor.debug.ae_mgr.ispgain", 4096);
  if (a_i4SensorMode == CT_PROFILE_MODE_CAPTURE)
    setPropInt("vendor.debug.ae_mgr.capture.update", 1);
  else
    setPropInt("vendor.debug.ae_mgr.preview.update", 1);

  system_sleep(100);

  /*
   *   Take Picture
   */
  dump_format = CT_FORMAT_PROC_LSC_16;
    if (NSCam::Utils::Properties::property_get_int32("cct.rgbw.raw.mode", 0)
        == 1)
      dump_format = CT_FORMAT_PROC_W;
  if ((mrRet = TakePicture(a_i4SensorMode, dump_format,
                           (5 * i4TargetExpTInUs_LA))) !=
      S_CCT_CALIBRATION_OK) {
    MY_LOGE("TakePicture Fail ");
    prSensorCalibrationOutput->i4ErrorCode = 1;  // RAW analysis error
    goto Exit;
  }

  if ((mrRet = AnalyzeRAWImage(rawAnalysisResult)) != S_CCT_CALIBRATION_OK) {
    MY_LOGE("AnalyzeRAWImage Fail");
    prSensorCalibrationOutput->i4ErrorCode = 1;  // RAW analysis error
    goto Exit;
  }

  MY_LOGD(
      "(%d) Raw: Ravg=%4.2f, Gravg=%4.2f, Gbavg=%4.2f, Bavg=%4.2f, Median=%d",
      i4SequenceNo, rawAnalysisResult.fRAvg, rawAnalysisResult.fGrAvg,
      rawAnalysisResult.fGbAvg, rawAnalysisResult.fBAvg,
      rawAnalysisResult.u4Median);

  /*
   *   Get target G average (lower approximation)
   */
  dTargetGavg_LA = (rawAnalysisResult.fGrAvg + rawAnalysisResult.fGbAvg) / 2;

  MY_LOGD("[Target G Average (Lower Approximation)] = %4.2f", dTargetGavg_LA);

  /*
   *    STEP 4. Get target G average (upper approximation)____
   */
  MY_LOGD("____STEP 4. Get Target G Average (Upper Approximation)____");

  MY_LOGD("[SET] Eposuretime = %d, AfeGain = %d", i4TargetExpTInUs_UA, i4Gain);

  setPropInt("vendor.debug.ae_mgr.shutter", i4TargetExpTInUs_UA);
  setPropInt("vendor.debug.ae_mgr.sensorgain", i4Gain);
  setPropInt("vendor.debug.ae_mgr.ispgain", 4096);
  if (a_i4SensorMode == CT_PROFILE_MODE_CAPTURE)
    setPropInt("vendor.debug.ae_mgr.capture.update", 1);
  else
    setPropInt("vendor.debug.ae_mgr.preview.update", 1);

  system_sleep(100);

  /*
   *   Take Picture
   */
  dump_format = CT_FORMAT_PROC_LSC_16;
    if (NSCam::Utils::Properties::property_get_int32("cct.rgbw.raw.mode", 0)
        == 1)
      dump_format = CT_FORMAT_PROC_W;
  if ((mrRet = TakePicture(a_i4SensorMode, dump_format,
                           (5 * i4TargetExpTInUs_UA))) !=
      S_CCT_CALIBRATION_OK) {
    MY_LOGE("TakePicture Fail ");
    prSensorCalibrationOutput->i4ErrorCode = 1;  // RAW analysis error
    goto Exit;
  }

  /*
   *   Raw Analysis
   */
  if ((mrRet = AnalyzeRAWImage(rawAnalysisResult)) != S_CCT_CALIBRATION_OK) {
    MY_LOGE("AnalyzeRAWImage Fail");
    prSensorCalibrationOutput->i4ErrorCode = 1;  // RAW analysis error
    goto Exit;
  }

  MY_LOGD(
      "(%d) Raw: Ravg=%4.2f, Gravg=%4.2f, Gbavg=%4.2f, Bavg=%4.2f, Median=%d",
      i4SequenceNo, rawAnalysisResult.fRAvg, rawAnalysisResult.fGrAvg,
      rawAnalysisResult.fGbAvg, rawAnalysisResult.fBAvg,
      rawAnalysisResult.u4Median);

  // Get target G average (upper approximation)
  dTargetGavg_UA = (rawAnalysisResult.fGrAvg + rawAnalysisResult.fGbAvg) / 2;

  MY_LOGD("[Target G Average (Upper Approximation)] = %4.2f", dTargetGavg_UA);

  /*
   *   Step 5. calculate minimum ISO____
   */
  MY_LOGD("____STEP 5. Calculate Minimum ISO____");

  i4TargetExpTInUS =
      i4TargetExpTInUs_UA - (dTargetGavg_UA - dTargetGavg) *
                                (i4TargetExpTInUs_UA - i4TargetExpTInUs_LA) /
                                (dTargetGavg_UA - dTargetGavg_LA);
  dTargetExpTInSec = ((DOUBLE)i4TargetExpTInUS) / 1000000;
  dTV = 0 - log10((DOUBLE)dTargetExpTInSec) / log10((DOUBLE)2);
  dMinimumISO = 100 * pow(2, dAV + dTV - dLV);
  prSensorCalibrationOutput->i4MinISO = (MINT32)(dMinimumISO + 0.5);

  MY_LOGD("[Target Exposure Time in US] = %d", i4TargetExpTInUS);
  MY_LOGD("[Target Exposure Time in SEC] = %1.15f", dTargetExpTInSec);
  MY_LOGD("[TV] = %4.2f", dTV);
  MY_LOGD("[AV] = %4.2f", dAV);
  MY_LOGD("[LV] = %4.2f", dLV);
  MY_LOGD("[Minimum ISO] = %4.0f", dMinimumISO);

Exit:

#if USE_DYNAMIC_BUF
  // free image buffer if it exist
  if (m_pucRawBuf != NULL) {
    free(m_pucRawBuf);
    m_pucRawBuf = NULL;
  }
#endif

  MY_LOGD("Restore 3A");
  if (a_i4SensorMode == CT_PROFILE_MODE_CAPTURE)
    setPropInt("vendor.debug.ae_mgr.capture.update", 0);
  else
    setPropInt("vendor.debug.ae_mgr.preview.update", 0);

  cct_InternalOp(FT_CCT_OP_AF_SET_ON_OFF, sizeof(MBOOL),
                 reinterpret_cast<MUINT8*>(&bTrueFlag), 0, NULL, &u4RetLen);
  cct_OpDispatch(FT_CCT_OP_AWB_SET_ON_OFF, sizeof(MBOOL),
                 reinterpret_cast<MUINT8*>(&bTrueFlag), 0, NULL, &u4RetLen);

  MY_LOGD("-");

  return mrRet;
}

/////////////////////////////////////////////////////////////////////////
//
//   mrCalMinimumSaturationGain () -
//!  @brief minimum saturation gain calibration
//!  @param a_i4TargetDeclineRate: target decline rate for knee point detection
//!  @param a_i4GainBuffer: gain buffer to cover sensor module difference
//!  @param a_i4OBLevel: sensor OB level
//!  @param a_i450Hz60Hz: [0] 50Hz [1] 60Hz
//!  @param a_i4SensorMode: [0] preview [1] capture
//!  @param a_i4MinSatGain: minimum saturation gain calibration result
//!  @param prSensorCalibrationOutput: pointer to sensor calibration output
//!  structure
//!
/////////////////////////////////////////////////////////////////////////
MRESULT CctHandle::mrCalMinimumSaturationGain(
    MINT32 a_i4TargetDeclineRate,
    MINT32 a_i4GainBuffer,
    MINT32 a_i4OBLevel,
    MINT32 a_i450Hz60Hz,
    MINT32 a_i4SensorMode,
    ACDK_CDVT_SENSOR_CALIBRATION_OUTPUT_T* prSensorCalibrationOutput) {
  MY_LOGD("+");
  MY_LOGD("a_i4TargetDeclineRate = %d", a_i4TargetDeclineRate);
  MY_LOGD("a_i4GainBuffer = %d", a_i4GainBuffer);
  MY_LOGD("a_i4OBLevel = %d", a_i4OBLevel);
  MY_LOGD("a_i450Hz60Hz = %d", a_i450Hz60Hz);
  MY_LOGD("a_i4SensorMode = %d", a_i4SensorMode);

  MRESULT mrRet = S_CCT_CALIBRATION_OK;
  MUINT32 u4RetLen = 0;
  MINT32 i4SequenceNo = 0;
  MINT32 MFPos = 0, u4OBSum = 0;

  ACDK_CDVT_RAW_ANALYSIS_RESULT_T
  rRAWAnalysisResult[100];  // for temp storage and debug purpose
  ACDK_CDVT_RAW_ANALYSIS_RESULT_T rawAnalysisResult = {};
  MUINT32 u4MaxExposureUS = 250000;

  memset(rRAWAnalysisResult, 0, sizeof(ACDK_CDVT_RAW_ANALYSIS_RESULT_T) * 100);

  prSensorCalibrationOutput->i4ErrorCode = 0;  // No error

  MY_LOGD("Disable 3A");
  cct_OpDispatch(FT_CCT_OP_AWB_SET_ON_OFF, sizeof(MBOOL),
                 reinterpret_cast<MUINT8*>(&bFalseFlag), 0, NULL, &u4RetLen);
  cct_InternalOp(FT_CCT_OP_AF_SET_ON_OFF, sizeof(MBOOL),
                 reinterpret_cast<MUINT8*>(&bFalseFlag), 0, NULL, &u4RetLen);

  /*
   *   STEP 1. check if sensor can saturate with exposure time = 0.5 sec____
   */
  MY_LOGD(
      "____STEP 1. Check If Sensor Can Saturate with Exposure Time = 0.5 "
      "sec____");

  MINT32 i4ExpStartInUS, i4ExpEndInUS, i4ExpInterval;
  DOUBLE dG0, dG1, dG2, dG3;     // for slope calculation
  DOUBLE dSlope;                 // for slope calculation
  DOUBLE dMovingSlope[60] = {};  // moving slope
  MINT32 i4Gain = 1024;          // sensor gain = 1024
  // ISP_NVRAM_OBC_T obc;
  MINT32 backup_bypass;

  MINT32 i, n;
  DOUBLE dCumulativeMovingSlope;  // Cumulative moving slope
  DOUBLE dDeclineRate;            // Slope decline rate
  DOUBLE dTargetDeclineRate = ((DOUBLE)a_i4TargetDeclineRate) / 100;
  DOUBLE dGainBuffer = ((DOUBLE)a_i4GainBuffer) / 100;
  DOUBLE dPreviousDeclineRate = 0;  // previous slope decline rate
  DOUBLE dMaxLinearG = 0;           // maximum linear G (decline rate = 90%)
  DOUBLE dDefaultMinSatGain;        // default minimum gain
  DOUBLE dMinSatGain;  // add 10% buffer to cover different sensor module

  /*
   *   Use OBCGain to Compensate OB Level
   */
  MUINT32 u4OBISPRAWGain = (MUINT32)(
      (((DOUBLE)1023) / (1023 - a_i4OBLevel)) * OB_SLOPEx1_UNIT + 0.5);

  /*
   *   Enable Dynamic Bypass
   */

  /*
   *   Prepare OB
   */

  // determine ExpStart, ExpEnd, and ExpInterval
  if (a_i450Hz60Hz == 0) {  // 50Hz
    i4ExpEndInUS = u4MaxExposureUS;
    i4ExpStartInUS = u4MaxExposureUS - 3 * 10000;
    i4ExpInterval = 10000;
  } else {  // 60Hz
    i4ExpEndInUS = u4MaxExposureUS;
    i4ExpStartInUS = u4MaxExposureUS - 3 * 8333;
    i4ExpInterval = 8333;
  }

  for (MINT32 ExpT = i4ExpStartInUS; ExpT <= i4ExpEndInUS;
       ExpT += i4ExpInterval) {
    MY_LOGD(
        "[CctHandle::mrCalMinimumSaturationGain] 1st ExpT = %d, Pat.No = %d",
        ExpT, i4SequenceNo);
    MY_LOGD("[SET] Eposuretime = %d, AfeGain = %d", ExpT, i4Gain);

    setPropInt("vendor.debug.ae_mgr.shutter", ExpT);
    setPropInt("vendor.debug.ae_mgr.sensorgain", i4Gain);
    setPropInt("vendor.debug.ae_mgr.ispgain", 4096);
    if (a_i4SensorMode == CT_PROFILE_MODE_CAPTURE)
      setPropInt("vendor.debug.ae_mgr.capture.update", 1);
    else
      setPropInt("vendor.debug.ae_mgr.preview.update", 1);

    system_sleep(100);

    /*
     *   Take Picture
     */
    CT_OUT_FORMAT_T dump_format = CT_FORMAT_PROC_LSC_16;
    if (NSCam::Utils::Properties::property_get_int32("cct.rgbw.raw.mode", 0)
        == 1)
      dump_format = CT_FORMAT_PROC_W;
    if ((mrRet = TakePicture(a_i4SensorMode, dump_format,
                             (5 * ExpT))) != S_CCT_CALIBRATION_OK) {
      MY_LOGE("TakePicture Fail ");
      prSensorCalibrationOutput->i4ErrorCode = 1;  // RAW analysis error
      goto Exit;
    }

    /*
     *   Raw Analysis
     */
    if ((mrRet = AnalyzeRAWImage(rawAnalysisResult)) != S_CCT_CALIBRATION_OK) {
      MY_LOGE("AnalyzeRAWImage Fail");
      prSensorCalibrationOutput->i4ErrorCode = 1;  // RAW analysis error
      goto Exit;
    }
    if (i4SequenceNo >= 0)
      rRAWAnalysisResult[i4SequenceNo] = rawAnalysisResult;

    // MY_LOGD("(%d) Raw: Ravg=%4.2f, Gravg=%4.2f, Gbavg=%4.2f, Bavg=%4.2f,
    // Median=%d", i4SequenceNo,
    //        rawAnalysisResult.fRAvg, rawAnalysisResult.fGrAvg,
    //        rawAnalysisResult.fGbAvg, rawAnalysisResult.fBAvg,
    //        rawAnalysisResult.u4Median);

    i4SequenceNo++;
  }

  dG0 = (rRAWAnalysisResult[0].fGrAvg + rRAWAnalysisResult[0].fGbAvg) / 2;
  dG1 = (rRAWAnalysisResult[1].fGrAvg + rRAWAnalysisResult[1].fGbAvg) / 2;
  dG2 = (rRAWAnalysisResult[2].fGrAvg + rRAWAnalysisResult[2].fGbAvg) / 2;
  dG3 = (rRAWAnalysisResult[3].fGrAvg + rRAWAnalysisResult[3].fGbAvg) / 2;

  CalculateSlope(0, dG0, 1, dG1, 2, dG2, 3, dG3, dSlope);

  MY_LOGD("===================");
  MY_LOGD("1st [G0] = %4.2f", dG0);
  MY_LOGD("1st [G1] = %4.2f", dG1);
  MY_LOGD("1st [G2] = %4.2f", dG2);
  MY_LOGD("1st [G3] = %4.2f", dG3);
  MY_LOGD("1st [Slope] = %4.2f", dSlope);
  MY_LOGD("===================");

  if (dSlope > 2) {
    MY_LOGD("____STEP 1. dSlope > 2");
    prSensorCalibrationOutput->i4ErrorCode = 2;  // Luminance level is too dark
    goto Exit;
  }

  /*
   *   Step 2. collect moving slope based on 4 consecutive Gavg____
   */
  MY_LOGD("____STEP 2. Collect Moving Slope Based on 4 Consecutive Gavg____");

  // determine ExpStart, ExpEnd, and ExpInterval
  if (a_i450Hz60Hz == 0) {  // 50Hz
    i4ExpEndInUS = u4MaxExposureUS;
    i4ExpStartInUS = 10000;
    i4ExpInterval = 10000;
  } else {  // 60Hz
    i4ExpEndInUS = u4MaxExposureUS;
    i4ExpStartInUS = 8333;
    i4ExpInterval = 8333;
  }

  i4SequenceNo = 0;

  for (MINT32 ExpT = i4ExpStartInUS; ExpT <= i4ExpEndInUS;
       ExpT += i4ExpInterval) {
    MY_LOGD(
        "[CctHandle::mrCalMinimumSaturationGain] 2nd ExpT = %d, Pat.No = %d",
        ExpT, i4SequenceNo);
    MY_LOGD("[SET] Eposuretime = %d, AfeGain = %d", ExpT, i4Gain);

    setPropInt("vendor.debug.ae_mgr.shutter", ExpT);
    setPropInt("vendor.debug.ae_mgr.sensorgain", i4Gain);
    setPropInt("vendor.debug.ae_mgr.ispgain", 4096);
    if (a_i4SensorMode == CT_PROFILE_MODE_CAPTURE)
      setPropInt("vendor.debug.ae_mgr.capture.update", 1);
    else
      setPropInt("vendor.debug.ae_mgr.preview.update", 1);

    system_sleep(100);

    /*
     *   Take Picture
     */
    CT_OUT_FORMAT_T dump_format = CT_FORMAT_PROC_LSC_16;
    if (NSCam::Utils::Properties::property_get_int32("cct.rgbw.raw.mode", 0)
        == 1)
      dump_format = CT_FORMAT_PROC_W;
    if ((mrRet = TakePicture(a_i4SensorMode, dump_format,
                             (5 * ExpT))) != S_CCT_CALIBRATION_OK) {
      MY_LOGE("TakePicture 2nd Fail ");
      prSensorCalibrationOutput->i4ErrorCode = 1;  // RAW analysis error
      goto Exit;
    }

    /*
     *   Raw Analysis
     */
    if ((mrRet = AnalyzeRAWImage(rawAnalysisResult)) != S_CCT_CALIBRATION_OK) {
      MY_LOGE("AnalyzeRAWImage 2nd Fail");
      prSensorCalibrationOutput->i4ErrorCode = 1;  // RAW analysis error
      goto Exit;
    }

    if (i4SequenceNo >= 0)
      rRAWAnalysisResult[i4SequenceNo] = rawAnalysisResult;

    // MY_LOGD("(%d) Raw: Ravg=%4.2f, Gravg=%4.2f, Gbavg=%4.2f, Bavg=%4.2f,
    // Median=%d", i4SequenceNo,
    //        rawAnalysisResult.fRAvg, rawAnalysisResult.fGrAvg,
    //        rawAnalysisResult.fGbAvg, rawAnalysisResult.fBAvg,
    //        rawAnalysisResult.u4Median);

    /*
     *   Collect moving slope
     */
    if (i4SequenceNo >= 3) {
      dG0 = (rRAWAnalysisResult[i4SequenceNo - 3].fGrAvg +
             rRAWAnalysisResult[i4SequenceNo - 3].fGbAvg) /
            2;
      dG1 = (rRAWAnalysisResult[i4SequenceNo - 2].fGrAvg +
             rRAWAnalysisResult[i4SequenceNo - 2].fGbAvg) /
            2;
      dG2 = (rRAWAnalysisResult[i4SequenceNo - 1].fGrAvg +
             rRAWAnalysisResult[i4SequenceNo - 1].fGbAvg) /
            2;
      dG3 = (rRAWAnalysisResult[i4SequenceNo].fGrAvg +
             rRAWAnalysisResult[i4SequenceNo].fGbAvg) /
            2;

      CalculateSlope(0, dG0, 1, dG1, 2, dG2, 3, dG3, dSlope);

      dMovingSlope[i4SequenceNo] = dSlope;

      MY_LOGD("2nd [G0] = %4.2f", dG0);
      MY_LOGD("2nd [G1] = %4.2f", dG1);
      MY_LOGD("2nd [G2] = %4.2f", dG2);
      MY_LOGD("2nd [G3] = %4.2f", dG3);
      MY_LOGD("2nd [Slope] = %4.2f", dSlope);

      if ((dSlope > -2) && (dSlope < 2)) {  // Almost saturate
        break;
      }
    }

    i4SequenceNo++;
  }

  if (i4SequenceNo < 10) {
    MY_LOGE("[i4SequenceNo < 13], Luminance level is too bright ");
    prSensorCalibrationOutput->i4ErrorCode =
        3;  // Luminance level is too bright
    goto Exit;
  }

  /*
   *   ____Step 3. Calculate minimum saturation gain____
   */
  MY_LOGD("____STEP 3. Calculate Minimum Saturation Gain____");

  n = 0;
  dCumulativeMovingSlope = dMovingSlope[3];

  for (i = 3; i <= i4SequenceNo; i++) {
    dDeclineRate = 1 - (dMovingSlope[i] / dCumulativeMovingSlope);

    MY_LOGD(
        "[%d] dTargetDeclineRate = %4.4f; dDeclineRate = %4.4f; dMovingSlope = "
        "%4.2f; dCumulativeMovingSlope = %4.2f",
        i, dTargetDeclineRate, dDeclineRate, dMovingSlope[i],
        dCumulativeMovingSlope);

    if (dDeclineRate < dTargetDeclineRate) {
      dPreviousDeclineRate = dDeclineRate;  // Backup previous decline rate
      dCumulativeMovingSlope =
          (dMovingSlope[i] + dCumulativeMovingSlope * n) / (n + 1);
      n++;
    } else {  // Estimate maximum linear G
      dG0 = (rRAWAnalysisResult[i - 1].fGrAvg +
             rRAWAnalysisResult[i - 1].fGbAvg) /
            2;
      dG1 = (rRAWAnalysisResult[i].fGrAvg + rRAWAnalysisResult[i].fGbAvg) / 2;

      dMaxLinearG = dG0 + (dG1 - dG0) *
                              (dTargetDeclineRate - dPreviousDeclineRate) /
                              (dDeclineRate - dPreviousDeclineRate);

      MY_LOGD("[DeclineRate0] = %4.4f", dPreviousDeclineRate);
      MY_LOGD("[DeclineRate1] = %4.4f", dDeclineRate);
      MY_LOGD("[TargetDeclineRate] = %4.4f", dTargetDeclineRate);
      MY_LOGD("[Index0] = %d", i - 1);
      MY_LOGD("[Index1] = %d", i);
      MY_LOGD("[G0] = %4.2f", dG0);
      MY_LOGD("[G1] = %4.2f", dG1);
      MY_LOGD("[MaxLinearG] = %4.2f", dMaxLinearG);

      break;
    }
  }

  dDefaultMinSatGain = ((DOUBLE)1023) / dMaxLinearG;
  dMinSatGain = dDefaultMinSatGain * (1 + dGainBuffer);
  prSensorCalibrationOutput->i4MinSatGain =
      ((MINT32)(dMinSatGain * 1024 + 4) / 8) * 8;  // must be multiple of 8

  MY_LOGD("dDefaultMinSatGain = %4.4f", dDefaultMinSatGain);
  MY_LOGD("dGainBuffer = %4.4f", dGainBuffer);
  MY_LOGD("dMinSatGain = %4.4f", dMinSatGain);
  MY_LOGD("i4MinSatGain = %d", prSensorCalibrationOutput->i4MinSatGain);

  MY_LOGD("============ Debug Info =============");
  MY_LOGD("[Exp]  [R]   [Gr]   [Gb]   [B]");

  for (MINT32 i = 0; i <= i4SequenceNo; i++) {
    MY_LOGD("[%d] %4.2f %4.2f %4.2f %4.2f", i + 1, rRAWAnalysisResult[i].fRAvg,
            rRAWAnalysisResult[i].fGrAvg, rRAWAnalysisResult[i].fGbAvg,
            rRAWAnalysisResult[i].fBAvg);
  }

  MY_LOGD("======================================");

Exit:

#if USE_DYNAMIC_BUF
  // free image buffer if it exist
  if (m_pucRawBuf != NULL) {
    free(m_pucRawBuf);
    m_pucRawBuf = NULL;
  }
#endif

  MY_LOGD("Restore 3A");
  if (a_i4SensorMode == CT_PROFILE_MODE_CAPTURE)
    setPropInt("vendor.debug.ae_mgr.capture.update", 0);
  else
    setPropInt("vendor.debug.ae_mgr.preview.update", 0);

  cct_InternalOp(FT_CCT_OP_AF_SET_ON_OFF, sizeof(MBOOL),
                 reinterpret_cast<MUINT8*>(&bTrueFlag), 0, NULL, &u4RetLen);
  cct_OpDispatch(FT_CCT_OP_AWB_SET_ON_OFF, sizeof(MBOOL),
                 reinterpret_cast<MUINT8*>(&bTrueFlag), 0, NULL, &u4RetLen);

  MY_LOGD("-");

  return mrRet;
}

MBOOL
CctHandle::getShadingOnOff() {
  MUINT32 u4RetLen = 0;
  ACDK_CCT_FUNCTION_ENABLE_STRUCT rOnOff = {};

  cct_OpDispatch(FT_CCT_OP_GET_SHADING_ON_OFF, 0, NULL,
                 sizeof(ACDK_CCT_FUNCTION_ENABLE_STRUCT),
                 reinterpret_cast<MUINT8*>(&rOnOff), &u4RetLen);

  MY_LOGD("fgOnOff(%d)", rOnOff.Enable);

  return rOnOff.Enable;
}

MRESULT
CctHandle::setShadingOnOff(MBOOL fgOnOff) {
  MUINT32 u4RetLen = 0;
  ACDK_CCT_FUNCTION_ENABLE_STRUCT rOnOff;
  rOnOff.Enable = fgOnOff;

  MY_LOGD("fgOnOff(%d)", fgOnOff);

  cct_OpDispatch(FT_CCT_OP_SET_SHADING_ON_OFF,
                 sizeof(ACDK_CCT_FUNCTION_ENABLE_STRUCT),
                 reinterpret_cast<MUINT8*>(&rOnOff), 0, NULL, &u4RetLen);

  return S_CCT_CALIBRATION_OK;
}

MBOOL
CctHandle::GetShadingRaw(eACDK_CAMERA_MODE mode, UINT8 /*ColorTemp*/) {
  MBOOL enable = MTRUE;
  MBOOL disable = MFALSE;
  MBOOL SHAD_EN;
  MUINT32 len;

#define ispEnumSize sizeof(CCT_ISP_CATEGORY_T)
#define boolSize sizeof(MBOOL)
#define paraSize (ispEnumSize + boolSize)

  MUINT8 paraInOBC[paraSize] = {0};
  CCT_ISP_CATEGORY_T ispMduOBC = ISP_CATEGORY_OBC;
  memcpy(paraInOBC, reinterpret_cast<MUINT8*>(&ispMduOBC), ispEnumSize);
  memcpy(paraInOBC + ispEnumSize, reinterpret_cast<MUINT8*>(&enable), boolSize);
  MY_LOGD("paraInOBC(%p)", paraInOBC);
  cct_OpDispatch(FT_CCT_OP_ISP_SET_ON_OFF, (MUINT32)paraSize,
                 reinterpret_cast<MUINT8*>(paraInOBC), 0, NULL, &len);

  SHAD_EN = getShadingOnOff();
  setShadingOnOff(MFALSE);

  CT_OUT_FORMAT_T dump_format = CT_FORMAT_PROC_LSC_16;
  if (NSCam::Utils::Properties::property_get_int32("cct.rgbw.raw.mode", 0)
      == 1)
    dump_format = CT_FORMAT_PROC_W;
  if (TakePicture(mode, dump_format) != S_CCT_CALIBRATION_OK) {
    MY_LOGE("[%s] Get RAW Image Fail \n", __FUNCTION__);
    MY_LOGE(" Get Capture Image Buffer Addr Fail\n");
    setShadingOnOff(SHAD_EN);
    return MFALSE;
  }

  setShadingOnOff(SHAD_EN);

  // unpack raw
  if (UnpackRAWImage() != S_CCT_CALIBRATION_OK) {
    MY_LOGE("Unpack Failed!");
    return MFALSE;
  }

  return MTRUE;
}

MINT32
CctHandle::cct_HandleCalibrationOp(CCT_OP_ID op,
                                   MUINT32 u4ParaInLen,
                                   MUINT8* puParaIn,
                                   MUINT32 u4ParaOutLen,
                                   MUINT8* puParaOut,
                                   MUINT32* pu4RealParaOutLen) {
  MY_LOGD(
      "[%s] op(%d), u4ParaInLen(%d), puParaIn(%p), u4ParaOutLen(%d), "
      "puParaOut(%p), pu4RealParaOutLen(%p)",
      __FUNCTION__, op, u4ParaInLen, puParaIn, u4ParaOutLen, puParaOut,
      pu4RealParaOutLen);

  MINT32 err = CCTIF_NO_ERROR;
  MINT32 fgRet = S_CCT_CALIBRATION_OK;

  switch (op) {
    case FT_CCT_OP_CAL_CDVT_CALIBRATION: {
      if (puParaOut == NULL) {
        MY_LOGE("[%s] puParaOut is NULL", __FUNCTION__);
        err = CCTIF_UNKNOWN_ERROR;
        break;
      }
      ACDK_CDVT_SENSOR_CALIBRATION_INPUT_T* prSensorCalibrationInput =
          reinterpret_cast<ACDK_CDVT_SENSOR_CALIBRATION_INPUT_T*>(puParaIn);
      ACDK_CDVT_SENSOR_CALIBRATION_OUTPUT_T* prSensorCalibrationOutput =
          reinterpret_cast<ACDK_CDVT_SENSOR_CALIBRATION_OUTPUT_T*>(puParaOut);
      memset(prSensorCalibrationOutput, 0x0,
             sizeof(ACDK_CDVT_SENSOR_CALIBRATION_OUTPUT_T));
      *pu4RealParaOutLen = sizeof(ACDK_CDVT_SENSOR_CALIBRATION_OUTPUT_T);

      MY_LOGD("=========================================");
      MY_LOGD("eCalibrationItem = %d",
              prSensorCalibrationInput->eCalibrationItem);
      MY_LOGD("eSensorMode = %d", prSensorCalibrationInput->eSensorMode);
      MY_LOGD("rOB.i4ExpTime = %d", prSensorCalibrationInput->rOB.i4ExpTime);
      MY_LOGD("rOB.i4Gain = %d", prSensorCalibrationInput->rOB.i4Gain);
      MY_LOGD("rOB.i4RepeatTimes = %d",
              prSensorCalibrationInput->rOB.i4RepeatTimes);
      MY_LOGD("rMinISO.i4LV = %d", prSensorCalibrationInput->rMinISO.i4LV);
      MY_LOGD("rMinISO.i4FNumber = %d",
              prSensorCalibrationInput->rMinISO.i4FNumber);
      MY_LOGD("rMinISO.eFlicker = %d",
              prSensorCalibrationInput->rMinISO.eFlicker);
      MY_LOGD("rMinISO.i4OB = %d", prSensorCalibrationInput->rMinISO.i4OB);
      MY_LOGD("rMinSatGain.i4TargetDeclineRate = %d",
              prSensorCalibrationInput->rMinSatGain.i4TargetDeclineRate);
      MY_LOGD("rMinSatGain.i4GainBuffer = %d",
              prSensorCalibrationInput->rMinSatGain.i4GainBuffer);
      MY_LOGD("rMinSatGain.eFlicker = %d",
              prSensorCalibrationInput->rMinSatGain.eFlicker);
      MY_LOGD("rMinSatGain.i4OB = %d",
              prSensorCalibrationInput->rMinSatGain.i4OB);
      MY_LOGD("=========================================");

      switch (prSensorCalibrationInput->eCalibrationItem) {
        case ACDK_CDVT_CALIBRATION_OB:
          mrCalOB(prSensorCalibrationInput->rOB.i4ExpTime,
                  prSensorCalibrationInput->rOB.i4Gain,
                  prSensorCalibrationInput->rOB.i4RepeatTimes,
                  (INT32)prSensorCalibrationInput->eSensorMode,
                  prSensorCalibrationOutput);

          break;
        case ACDK_CDVT_CALIBRATION_MIN_ISO:
          mrCalMinISO(prSensorCalibrationInput->rMinISO.i4LV,
                      prSensorCalibrationInput->rMinISO.i4FNumber,
                      prSensorCalibrationInput->rMinISO.i4OB,
                      (INT32)prSensorCalibrationInput->rMinISO.eFlicker,
                      (INT32)prSensorCalibrationInput->eSensorMode,
                      prSensorCalibrationOutput);
          break;
        case ACDK_CDVT_CALIBRATION_MIN_SAT_GAIN:
          mrCalMinimumSaturationGain(
              prSensorCalibrationInput->rMinSatGain.i4TargetDeclineRate,
              prSensorCalibrationInput->rMinSatGain.i4GainBuffer,
              prSensorCalibrationInput->rMinSatGain.i4OB,
              (INT32)prSensorCalibrationInput->rMinSatGain.eFlicker,
              (INT32)prSensorCalibrationInput->eSensorMode,
              prSensorCalibrationOutput);
          break;
      }
      MY_LOGD("=========================================");
      MY_LOGD("i4ErrorCode = %d", prSensorCalibrationOutput->i4ErrorCode);
      MY_LOGD("i4MinISO = %d", prSensorCalibrationOutput->i4MinISO);
      MY_LOGD("i4MinSatGain = %d", prSensorCalibrationOutput->i4MinSatGain);
      MY_LOGD("i4OB = %d", prSensorCalibrationOutput->i4OB);
      MY_LOGD("=========================================");
    } break;

    case FT_CCT_OP_CAL_CDVT_TEST: {
      if (puParaOut == NULL) {
        MY_LOGE("[%s] puParaOut is NULL", __FUNCTION__);
        err = CCTIF_UNKNOWN_ERROR;
        break;
      }
      ACDK_CDVT_SENSOR_TEST_INPUT_T* prSensorTestInput =
          reinterpret_cast<ACDK_CDVT_SENSOR_TEST_INPUT_T*>(puParaIn);
      AP_ACDK_CDVT_SENSOR_TEST_OUTPUT_T* prSensorTestOutput =
          reinterpret_cast<AP_ACDK_CDVT_SENSOR_TEST_OUTPUT_T*>(puParaOut);
      ACDK_CDVT_SENSOR_TEST_OUTPUT_T sensor_test_output;
      memset(prSensorTestOutput, 0x0,
             sizeof(AP_ACDK_CDVT_SENSOR_TEST_OUTPUT_T));
      memset(&sensor_test_output, 0x0, sizeof(ACDK_CDVT_SENSOR_TEST_OUTPUT_T));
      *pu4RealParaOutLen = sizeof(AP_ACDK_CDVT_SENSOR_TEST_OUTPUT_T);

      MY_LOGD("=========================================\n");
      MY_LOGD("eTestItem = %d", prSensorTestInput->eTestItem);
      MY_LOGD("eSensorMode = %d", prSensorTestInput->eSensorMode);
      MY_LOGD("rExpLinearity.i4Gain = %d",
              prSensorTestInput->rExpLinearity.i4Gain);
      MY_LOGD("rExpLinearity.eExpMode = %d",
              prSensorTestInput->rExpLinearity.eExpMode);
      MY_LOGD("rExpLinearity.i4ExpStart = %d",
              prSensorTestInput->rExpLinearity.i4ExpStart);
      MY_LOGD("rExpLinearity.i4ExpEnd = %d",
              prSensorTestInput->rExpLinearity.i4ExpEnd);
      MY_LOGD("rExpLinearity.i4ExpInterval = %d",
              prSensorTestInput->rExpLinearity.i4ExpInterval);
      MY_LOGD("rGainLinearityOBStability.eGainControlMode = %d",
              prSensorTestInput->rGainLinearityOBStability.eGainControlMode);
      MY_LOGD("rGainLinearityOBStability.i4ExpTime = %d",
              prSensorTestInput->rGainLinearityOBStability.i4ExpTime);
      MY_LOGD("prSensorTestInput->rGainLinearityOBStability.i4GainStart = %d",
              prSensorTestInput->rGainLinearityOBStability.i4GainStart);
      MY_LOGD("prSensorTestInput->rGainLinearityOBStability.i4GainEnd = %d",
              prSensorTestInput->rGainLinearityOBStability.i4GainEnd);
      MY_LOGD(
          "prSensorTestInput->rGainLinearityOBStability.i4GainInterval = %d",
          prSensorTestInput->rGainLinearityOBStability.i4GainInterval);
      MY_LOGD("=========================================\n");

      switch (prSensorTestInput->eTestItem) {
        case ACDK_CDVT_TEST_EXPOSURE_LINEARITY:
          mrExpLinearity(prSensorTestInput->rExpLinearity.i4Gain,
                         (INT32)prSensorTestInput->rExpLinearity.eExpMode,
                         prSensorTestInput->rExpLinearity.i4ExpStart,
                         prSensorTestInput->rExpLinearity.i4ExpEnd,
                         prSensorTestInput->rExpLinearity.i4ExpInterval,
                         (INT32)prSensorTestInput->eSensorMode,
                         &sensor_test_output);
          break;

        case ACDK_CDVT_TEST_GAIN_LINEARITY:
          if (prSensorTestInput->rGainLinearityOBStability.eGainControlMode ==
              ACDK_CDVT_GAIN_CONFIG) {
            mrGainLinearity(
                prSensorTestInput->rGainLinearityOBStability.i4ExpTime,
                prSensorTestInput->rGainLinearityOBStability.i4GainStart,
                prSensorTestInput->rGainLinearityOBStability.i4GainEnd,
                prSensorTestInput->rGainLinearityOBStability.i4GainInterval,
                (INT32)prSensorTestInput->eSensorMode, &sensor_test_output);
          } else {  // ACDK_CDVT_GAIN_TABLE
            mrGainTableLinearity(
                prSensorTestInput->rGainLinearityOBStability.i4ExpTime,
                prSensorTestInput->rGainLinearityOBStability.i4GainTableSize,
                prSensorTestInput->rGainLinearityOBStability.i4GainTable,
                (INT32)prSensorTestInput->eSensorMode, &sensor_test_output);
          }
          break;
        case ACDK_CDVT_TEST_OB_STABILITY:
          if (prSensorTestInput->rGainLinearityOBStability.eGainControlMode ==
              ACDK_CDVT_GAIN_CONFIG) {
            mrOBStability(
                prSensorTestInput->rGainLinearityOBStability.i4ExpTime,
                prSensorTestInput->rGainLinearityOBStability.i4GainStart,
                prSensorTestInput->rGainLinearityOBStability.i4GainEnd,
                prSensorTestInput->rGainLinearityOBStability.i4GainInterval,
                (INT32)prSensorTestInput->eSensorMode, &sensor_test_output);
          } else {  // ACDK_CDVT_GAIN_TABLE
            mrGainTableOBStability(
                prSensorTestInput->rGainLinearityOBStability.i4ExpTime,
                prSensorTestInput->rGainLinearityOBStability.i4GainTableSize,
                prSensorTestInput->rGainLinearityOBStability.i4GainTable,
                (INT32)prSensorTestInput->eSensorMode, &sensor_test_output);
          }
          break;
        default:
          MY_LOGE("No this test: prSensorTestInput->eTestItem = %d",
                  prSensorTestInput->eTestItem);
          break;
      }
      MY_LOGD("=========================================\n");
      MY_LOGD("i4ErrorCode = %d\n", sensor_test_output.i4ErrorCode);
      MY_LOGD("i4TestCount = %d\n", sensor_test_output.i4TestCount);
      for (INT32 i = 0; i < sensor_test_output.i4TestCount; i++) {
        MY_LOGD("[%d] %4.2f %4.2f %4.2f %4.2f %d \n", i,
                sensor_test_output.rRAWAnalysisResult[i].fRAvg,
                sensor_test_output.rRAWAnalysisResult[i].fGrAvg,
                sensor_test_output.rRAWAnalysisResult[i].fGbAvg,
                sensor_test_output.rRAWAnalysisResult[i].fBAvg,
                sensor_test_output.rRAWAnalysisResult[i].u4Median);
      }
      MY_LOGD("=========================================\n");
      MY_LOGD("Translate to AP_ACDK_CDVT_SENSOR_TEST_OUTPUT_T\n");
      prSensorTestOutput->i4ErrorCode = sensor_test_output.i4ErrorCode;
      prSensorTestOutput->i4TestCount = sensor_test_output.i4TestCount;
      for (int cnt = 0; cnt < prSensorTestOutput->i4TestCount; cnt++) {
        prSensorTestOutput->rRAWAnalysisResult[cnt].fRAvg = static_cast<int>(
            sensor_test_output.rRAWAnalysisResult[cnt].fRAvg * 1000);
        prSensorTestOutput->rRAWAnalysisResult[cnt].fGrAvg = static_cast<int>(
            sensor_test_output.rRAWAnalysisResult[cnt].fGrAvg * 1000);
        prSensorTestOutput->rRAWAnalysisResult[cnt].fGbAvg = static_cast<int>(
            sensor_test_output.rRAWAnalysisResult[cnt].fGbAvg * 1000);
        prSensorTestOutput->rRAWAnalysisResult[cnt].fBAvg = static_cast<int>(
            sensor_test_output.rRAWAnalysisResult[cnt].fBAvg * 1000);
        prSensorTestOutput->rRAWAnalysisResult[cnt].u4Median =
            sensor_test_output.rRAWAnalysisResult[cnt].u4Median;
      }
      MY_LOGD("=========================================\n");
    } break;
    case FT_CCT_OP_CAL_SHADING:
      // yiyi, shading
      {
        typedef ACDK_CCT_LSC_CAL_SET_STRUCT i_type;
        i_type* const pShadingCalSet = reinterpret_cast<i_type*>(puParaIn);

        if (sizeof(i_type) != u4ParaInLen || !puParaIn)
          return E_CCT_CALIBRATION_BAD_ARG;

        MY_LOGD("ACDK_CCT_V2_OP_SHADING_CAL: mode(%d), ctIdx(%d)",
                pShadingCalSet->mode, pShadingCalSet->colorTemp);
        MUINT32 _mode = (MUINT32)pShadingCalSet->mode;
        MUINT32 _max_mode = (MUINT32)CAMERA_MODE_NUM;
        if (_mode < _max_mode) {
          MY_LOGD(
              "Cal Shading xstart(%d) ystart(%d) xend(%d) yend(%d) ratio(%d) "
              "ct(%d)",
              pShadingCalSet->boundaryStartX, pShadingCalSet->boundaryStartY,
              pShadingCalSet->boundaryEndX, pShadingCalSet->boundaryEndY,
              pShadingCalSet->attnRatio, pShadingCalSet->colorTemp);
          fgRet = S_CCT_CALIBRATION_OK;
        } else {
          MY_LOGE("Erro Cal mode:(%d)", pShadingCalSet->mode);
          fgRet = E_CCT_CALIBRATION_BAD_ARG;
        }
      }
      break;
    case FT_CCT_OP_CAL_AE_GET_FALRE:
      if (puParaOut == NULL) {
        MY_LOGE("[%s] puParaOut is NULL", __FUNCTION__);
        err = CCTIF_UNKNOWN_ERROR;
        break;
      }
      break;
    case FT_CCT_OP_CAL_AE_GET_EV:
      if (puParaOut == NULL) {
        MY_LOGE("[%s] puParaOut is NULL", __FUNCTION__);
        err = CCTIF_UNKNOWN_ERROR;
        break;
      }
      err = IAeMgr::getInstance()
                .CCTOPAEGetCurrentEV(m_sensorIdx,
                                     reinterpret_cast<MINT32*>(puParaOut),
                                     pu4RealParaOutLen);
      break;
    default:
      MY_LOGE("Not support cmd %d", (int)op);
      fgRet = E_CCT_CALIBRATION_BAD_ARG;
      break;
  }

  if (fgRet != S_CCT_CALIBRATION_OK) {
    MY_LOGE("fgRet=0x%x, err=0x%x", fgRet, err);
    err = CCTIF_UNKNOWN_ERROR;
  }
  return err;
}

MINT32
CctHandle::cct_OpDispatch(CCT_OP_ID op,
                          MUINT32 u4ParaInLen,
                          MUINT8* puParaIn,
                          MUINT32 u4ParaOutLen,
                          MUINT8* puParaOut,
                          MUINT32* pu4RealParaOutLen) {
  MINT32 status = 0;

  if (op >= FT_CCT_OP_SENSOR_START && op < FT_CCT_OP_3A_START) {
    status = cct_HandleSensorOp(op, u4ParaInLen, puParaIn, u4ParaOutLen,
                                puParaOut, pu4RealParaOutLen);
  } else if (op >= FT_CCT_OP_3A_START && op < FT_CCT_OP_ISP_START) {
    status = cct_Handle3AOp(op, u4ParaInLen, puParaIn, u4ParaOutLen, puParaOut,
                            pu4RealParaOutLen);
  } else if (op >= FT_CCT_OP_ISP_START && op < FT_CCT_OP_NVRAM_START) {
    status = cct_HandleIspOp(op, u4ParaInLen, puParaIn, u4ParaOutLen, puParaOut,
                             pu4RealParaOutLen);
  } else if (op >= FT_CCT_OP_NVRAM_START && op < FT_CCT_OP_CAL_START) {
    status = cct_HandleNvramOp(op, u4ParaInLen, puParaIn, u4ParaOutLen,
                               puParaOut, pu4RealParaOutLen);
  } else if (op >= FT_CCT_OP_CAL_START && op < FT_CCT_OP_SHELL_START) {
    status = cct_HandleCalibrationOp(op, u4ParaInLen, puParaIn, u4ParaOutLen,
                                     puParaOut, pu4RealParaOutLen);
  } else if (op >= FT_CCT_OP_INTERNAL_START && op < FT_CCT_OP_EMCAM_START) {
    MY_LOGE("[%s] op=0x%x is not open for use", __FUNCTION__, op);
    // status = cct_InternalOp(op, u4ParaInLen, puParaIn, u4ParaOutLen,
    // puParaOut, pu4RealParaOutLen);
  } else if (op >= FT_CCT_OP_EMCAM_START && op < FT_CCT_OP_END) {
    status = cct_HandleEmcamOp(op, u4ParaInLen, puParaIn, u4ParaOutLen,
                               puParaOut, pu4RealParaOutLen);
  } else {
    //???
  }

  return status;
}

MINT32
CctHandle::cct_InternalOp(CCT_OP_ID op,
                          MUINT32 u4ParaInLen,
                          MUINT8* puParaIn,
                          MUINT32 u4ParaOutLen,
                          MUINT8* puParaOut,
                          MUINT32* pu4RealParaOutLen) {
  MY_LOGD(
      "[%s] op(%d), u4ParaInLen(%d), puParaIn(%p), u4ParaOutLen(%d), "
      "puParaOut(%p), pu4RealParaOutLen(%p)",
      __FUNCTION__, op, u4ParaInLen, puParaIn, u4ParaOutLen, puParaOut,
      pu4RealParaOutLen);

  MINT32 err = CCTIF_NO_ERROR;
  MBOOL enable = MFALSE;

  switch (op) {
    case FT_CCT_OP_AE_SET_AUTO_EXPOSURE_ON_OFF:
      *pu4RealParaOutLen = 0;
      break;
    case FT_CCT_OP_AE_SET_AEMODE:
      *pu4RealParaOutLen = 0;
      break;
    case FT_CCT_OP_AE_GET_AEMODE:
      break;
    case FT_CCT_OP_AE_SET_SENSOR_PARA:
      *pu4RealParaOutLen = 0;
      break;
    case FT_CCT_OP_AE_GET_SENSOR_PARA:
      break;
    case FT_CCT_OP_AF_SET_ON_OFF:
      if (u4ParaInLen == sizeof(MBOOL)) {
        err = 0;
        enable = (MBOOL)*puParaIn;
        mtk::hal3a::v1_0::mtk_3a_param param = {};
        mtk::hal3a::mgr3a::Mgr3AParam param_t = {};
        if (enable)
          param.af_mode = MTK_CONTROL_AF_MODE_AUTO;
        else
          param.af_mode = MTK_CONTROL_AF_MODE_OFF;
        // AfMgrAdapt::SetParams(param, param_t, &(param_t.af.af));
      } else {
        err = CCTIF_BAD_PARAM;
      }
      *pu4RealParaOutLen = 0;
      MY_LOGD("FT_CCT_OP_AF_SET_ON_OFF: %d", enable);
      break;
    case FT_CCT_OP_GET_SHADING_PARA: {
      if (!puParaIn) {
        err = CCTIF_BAD_PARAM;
        break;
      }
      if (!puParaOut) {
        err = CCTIF_BAD_PARAM;
        break;
      }
      *pu4RealParaOutLen = 0;
      ESensorMode_T eSensorMode = *reinterpret_cast<ESensorMode_T*>(puParaIn);
      ACDK_CCT_SHADING_COMP_STRUCT* const pShadingPara =
          reinterpret_cast<ACDK_CCT_SHADING_COMP_STRUCT*>(puParaOut);

      MY_LOGD("[%s] GET_SHADING_PARA SensorMode(%d)", __FUNCTION__,
              eSensorMode);
    } break;
    case FT_CCT_OP_SET_SHADING_TABLE_POLYCOEF: {
      if (!puParaIn) {
        err = CCTIF_BAD_PARAM;
        break;
      }
      *pu4RealParaOutLen = 0;
      ACDK_CCT_TABLE_SET_STRUCT* pShadingtabledata =
          reinterpret_cast<ACDK_CCT_TABLE_SET_STRUCT*>(puParaIn);

      MUINT8* pSrc = reinterpret_cast<MUINT8*>(pShadingtabledata->pBuffer);
      MUINT32 u4CtIdx = pShadingtabledata->ColorTemp;
      MUINT32 u4Size = pShadingtabledata->Length;

      MY_LOGD(
          "[%s] + SET_SHADING_TABLE: SensorMode(%d),CT(%d),Src(%p),Size(%d)",
          __FUNCTION__, pShadingtabledata->Mode, u4CtIdx, pSrc, u4Size);

      if (pSrc == NULL) {
        MY_LOGE("SET_SHADING_TABLE: NULL pSrc");
        return CCTIF_BAD_PARAM;
      }

      if (u4CtIdx >= 4) {
        MY_LOGE("SET_SHADING_TABLE: Wrong CtIdx(%d)", u4CtIdx);
        return CCTIF_BAD_PARAM;
      }
      MY_LOGD("[%s] - SET_SHADING_TABLE", __FUNCTION__);
    } break;
    default:
      break;
  }
  if (err != CCTIF_NO_ERROR) {
    MY_LOGE("ret = %d", err);
  }
  return err;
}

MINT32
CctHandle::cct_GetCctOutBufSize(CCT_OP_ID op, MINT32 dtype) {
  MINT32 idx;

  if (op >= FT_CCT_OP_NVRAM_START && op < FT_CCT_OP_END) {
    if (op == FT_CCT_OP_ISP_GET_NVRAM_STRUCT) {
      return (CCT_NVRAM_STRUCT_MAXIMUM * sizeof(MINT32));
    }
    // determine the output data size by according the op and dtype
    if (op == FT_CCT_OP_ISP_SAVE_NVRAM_DATA ||
        op == FT_CCT_OP_ISP_SET_NVRAM_DATA)
      return 0;
    if (op == FT_CCT_OP_ISP_GET_NVRAM_DATA) {
      if (dtype >= CCT_NVRAM_DATA_ENUM_MAX || dtype < 0)
        return -2;  // data type not found
      else
        return giCctNvramCmdOutBufSize[dtype][1];
    }
    return -1;
  } else {
    // determine the output data size by according the op only
    idx = 0;
    for (int i = 0; i < CCT_CMD_OUTBUF_SIZE_COUNT; i++) {
      if (giCctCmdOutBufSize[i][0] == op) {
        idx = i;
        break;
      }
    }

    if (idx >= 0 && giCctCmdOutBufSize[idx][0] == op)
      return giCctCmdOutBufSize[idx][1];
    else
      return -1;  // OP_NOT_FOUND
  }
}

MINT32
CctHandle::cct_GetCctOutBufSize(CCT_OP_ID op,
                                MUINT32 u4ParaInLen,
                                MUINT8* puParaIn) {
  MINT32 idx;
  MINT32 dtype;

  if (op >= FT_CCT_OP_NVRAM_START && op < FT_CCT_OP_NVRAM_TYPE_MAX) {
    if (op == FT_CCT_OP_ISP_GET_NVRAM_STRUCT) {
      if (u4ParaInLen == 0) {
        return (CCT_NVRAM_STRUCT_MAXIMUM * sizeof(MINT32));
      } else {
        return -2;
      }
    }
    // determine the output data size by according the op and dtype
    if (puParaIn == NULL || u4ParaInLen < 4)
      return -2;
    if (op == FT_CCT_OP_ISP_SAVE_NVRAM_DATA ||
        op == FT_CCT_OP_ISP_SET_NVRAM_DATA)
      return 0;
    if (op == FT_CCT_OP_ISP_GET_NVRAM_DATA) {
      if (u4ParaInLen >= sizeof(MINT32)) {
        dtype = *(reinterpret_cast<MINT32*>(puParaIn));
        if (dtype >= CCT_NVRAM_DATA_ENUM_MAX || dtype < 0) {
          return -2;  // data type not found
        } else {
          MY_LOGD("CCT NVRAM cmd enum[%d] Out Buffer size:%d", dtype,
                  giCctNvramCmdOutBufSize[dtype][1]);
          return giCctNvramCmdOutBufSize[dtype][1];
        }
      } else {
        return -2;
      }
    }
    return -1;
  } else {
    // determine the output data size by according the op only
    idx = 0;
    for (int i = 0; i < CCT_CMD_OUTBUF_SIZE_COUNT; i++) {
      if (giCctCmdOutBufSize[i][0] == op) {
        idx = i;
        break;
      }
    }

    if (idx >= 0 && giCctCmdOutBufSize[idx][0] == op) {
      MY_LOGD("CCT cmd Out Buffer size:%d", giCctCmdOutBufSize[idx][1]);
      return giCctCmdOutBufSize[idx][1];
    } else {
      return 0;  // for test only
                 // return -1;      // OP_NOT_FOUND
    }
  }
}

MINT32
CctHandle::cctNvram_GetNvramData(CCT_NVRAM_DATA_T dataType,
                                 MINT32 inSize,
                                 MUINT8* pInBuf,
                                 MINT32 outSize,
                                 void* pOutBuf,
                                 MINT32* pRealOutSize) {
  MINT32 err = CCTIF_NO_ERROR;
  MINT32 ret;

  MY_LOGD("[%s] dataType=%d, inSize=%d, outSize=%d", __FUNCTION__, dataType,
          inSize, outSize);

  switch (dataType) {
    case CCT_NVRAM_DATA_LSC_PARA: {
      winmo_cct_shading_comp_struct* const pShadingPara =
          reinterpret_cast<winmo_cct_shading_comp_struct*>(pOutBuf);
      *pRealOutSize = sizeof(winmo_cct_shading_comp_struct);
    } break;
    case CCT_NVRAM_DATA_LSC_TABLE: {
      CCT_SHADING_TAB_STRUCT* CctTabPtr;

      if (sizeof(CCT_SHADING_TAB_STRUCT) != outSize || !pRealOutSize ||
          !pOutBuf) {
        err = CCTIF_BAD_PARAM;
        break;
      }
      if ((inSize < 4) || !pInBuf) {
        err = CCTIF_BAD_PARAM;
        break;
      }

      CctTabPtr = reinterpret_cast<CCT_SHADING_TAB_STRUCT*>(pInBuf);

      CCT_SHADING_TAB_STRUCT* const pShadingtabledata =
          reinterpret_cast<CCT_SHADING_TAB_STRUCT*>(pOutBuf);
      pShadingtabledata->length = MAX_SHADING_PvwFrm_SIZE;
      pShadingtabledata->color_temperature = CctTabPtr->color_temperature;
      pShadingtabledata->offset = CctTabPtr->offset;
      pShadingtabledata->mode = CctTabPtr->mode;

      MUINT8* pDst = reinterpret_cast<MUINT8*>(pShadingtabledata->table);
      MUINT32 u4CtIdx = pShadingtabledata->color_temperature;
      MUINT32 u4Size = pShadingtabledata->length;

      MY_LOGD(
          "[%s +] GET_SHADING_TABLE: SensorMode(%d),CT(%d),Src(%p),Size(%d)",
          __FUNCTION__, pShadingtabledata->mode, u4CtIdx, pDst, u4Size);

      if (pDst == NULL) {
        MY_LOGE("GET_SHADING_TABLE: NULL pDst");
        err = CCTIF_BAD_PARAM;
        break;
      }

      if (u4CtIdx >= 4) {
        MY_LOGE("GET_SHADING_TABLE: Wrong CtIdx(%d)", u4CtIdx);
        err = CCTIF_BAD_PARAM;
        break;
      }
      MY_LOGD("[%s -] GET_SHADING_TABLE", __FUNCTION__);
      *pRealOutSize = sizeof(CCT_SHADING_TAB_STRUCT);
    } break;
    case CCT_NVRAM_DATA_AE_PLINE:
      if (sizeof(AE_PLINETABLE_T) != outSize || !pRealOutSize || !pOutBuf) {
        err = CCTIF_BAD_PARAM;
        break;
      }
      break;
#ifdef mt6775
    case CCT_NVRAM_DATA_AE:
      if (sizeof(AE_NVRAM_T) * CAM_SCENARIO_NUM != outSize || !pRealOutSize ||
          !pOutBuf) {
        err = CCTIF_BAD_PARAM;
        break;
      }
      err = AeMgr::getInstance(m_sensorIdx)
                .CCTOPAEGetNVRAMParam(reinterpret_cast<VOID*>(pOutBuf),
                                      reinterpret_cast<MUINT32*>(pRealOutSize));

      break;
#endif
    case CCT_NVRAM_DATA_AF:
      MY_LOGD("CCT_NVRAM_DATA_AF is no longer supported!");
      err = 0;
      break;
#ifdef mt6775
    case CCT_NVRAM_DATA_AWB:
      if (sizeof(AWB_NVRAM_T) * CAM_SCENARIO_NUM != outSize || !pRealOutSize ||
          !pOutBuf) {
        err = CCTIF_BAD_PARAM;
        break;
      }
      err = IAwbMgr::GetInstance().CCTOPAWBGetNVRAMParam(m_sensorIdx,
                                  reinterpret_cast<VOID*>(pOutBuf),
                                  reinterpret_cast<MUINT32*>(pRealOutSize));

      break;
#endif
    default:
      MY_LOGD("Not support cmd %d", (int)dataType);
      break;
  }
  if (pRealOutSize) {
    MY_LOGD("[%s] err=%d, pRealOutSize=%d", __FUNCTION__, err, *pRealOutSize);
  }
  return err;
}

MINT32
CctHandle::cctNvram_SetNvramData(CCT_NVRAM_DATA_T dataType,
                                 MINT32 inSize,
                                 MUINT8* pInBuf) {
  MINT32 err = CCTIF_NO_ERROR;
  MINT32 ret;

  MY_LOGD("[%s] dataType=%d, inSize=%d", __FUNCTION__, dataType, inSize);

  switch (dataType) {
    case CCT_NVRAM_DATA_LSC_PARA: {
      if (sizeof(winmo_cct_shading_comp_struct) != inSize || !pInBuf) {
        err = CCTIF_BAD_PARAM;
        break;
      }

      winmo_cct_shading_comp_struct* const pShadingPara =
          reinterpret_cast<winmo_cct_shading_comp_struct*>(pInBuf);
    } break;
    case CCT_NVRAM_DATA_LSC_TABLE: {
      if (sizeof(CCT_SHADING_TAB_STRUCT) != inSize || !pInBuf) {
        err = CCTIF_BAD_PARAM;
        break;
      }

      CCT_SHADING_TAB_STRUCT* const pShadingtabledata =
          reinterpret_cast<CCT_SHADING_TAB_STRUCT*>(pInBuf);

      // MUINT8* pSrc = (MUINT8*)(pShadingtabledata->pBuffer);
      MUINT8* pSrc = reinterpret_cast<MUINT8*>(pShadingtabledata->table);
      MUINT32 u4CtIdx = pShadingtabledata->color_temperature;
      MUINT32 u4Size = pShadingtabledata->length;

      MY_LOGD(
          "[%s +] SET_SHADING_TABLE: SensorMode(%d),CT(%d),Src(%p),Size(%d)",
          __FUNCTION__, pShadingtabledata->mode, u4CtIdx, pSrc, u4Size);

      if (pSrc == NULL) {
        MY_LOGE("SET_SHADING_TABLE: NULL pSrc");
        err = CCTIF_BAD_PARAM;
        break;
      }

      if (u4CtIdx >= 4) {
        MY_LOGE("SET_SHADING_TABLE: Wrong CtIdx(%d)", u4CtIdx);
        err = CCTIF_BAD_PARAM;
        break;
      }
    } break;
    case CCT_NVRAM_DATA_LSC:
      // This case combined CCT_NVRAM_DATA_LSC_PARA and CCT_NVRAM_DATA_LSC_TABLE
      {
        if (sizeof(NVRAM_CAMERA_SHADING_STRUCT) != inSize || !pInBuf) {
          err = CCTIF_BAD_PARAM;
          break;
        }
      }
      break;
    case CCT_NVRAM_DATA_AE_PLINE:
      if (sizeof(AE_PLINETABLE_T) != inSize || !pInBuf) {
        err = CCTIF_BAD_PARAM;
        break;
      }
      // err = AeMgr::getInstance(m_sensorIdx)
      //          .CCTOPAEApplyPlineNVRAM(reinterpret_cast<VOID*>(pInBuf));
      break;
#ifdef mt6775
    case CCT_NVRAM_DATA_AE: {
      if (sizeof(AE_NVRAM_T) != (inSize - 4) || !pInBuf) {
        err = CCTIF_BAD_PARAM;
        break;
      }
      MINT32 scenarioMode = *reinterpret_cast<MINT32*>(pInBuf);
      err = AeMgr::getInstance(m_sensorIdx)
                .CCTOPAEApplyNVRAMParam(reinterpret_cast<VOID*>(pInBuf + 4),
                                        scenarioMode);
      break;
    }
#endif
    case CCT_NVRAM_DATA_AF:
      MY_LOGD("CCT_NVRAM_DATA_AF is no longer supported!");
      err = 0;
      break;
    case CCT_NVRAM_DATA_AWB: {
      if (sizeof(AWB_NVRAM_T) != (inSize - 4) || !pInBuf) {
        err = CCTIF_BAD_PARAM;
        break;
      }
      MINT32 scenarioMode = *reinterpret_cast<MINT32*>(pInBuf);
      err = IAwbMgr::GetInstance().CCTOPAWBApplyNVRAMParam(m_sensorIdx,
                                  reinterpret_cast<VOID*>(pInBuf + 4),
                                  scenarioMode);
      break;
    }
    default:
      MY_LOGD("Not support cmd %d", (int)dataType);
      break;
  }

  MY_LOGD("[%s] err=%d", __FUNCTION__, err);
  return err;
}

MINT32
CctHandle::cctNvram_SetPartialNvramData(CCT_NVRAM_DATA_T dataType,
                                        MINT32 inSize,
                                        MUINT32 bufOffset,
                                        MUINT8* /* pInBuf */) {
  MINT32 err = CCTIF_NO_ERROR;
  MINT32 ret;

  MY_LOGD("[%s] dataType=%d, inSize=%d, bufOffset=%d", __FUNCTION__, dataType,
          inSize, bufOffset);

  switch (dataType) {
    default:
      err = CCTIF_BAD_PARAM;
      break;
  }
  MY_LOGD("[%s] err=%d", __FUNCTION__, err);
  return err;
}

MINT32
CctHandle::cctNvram_SaveNvramData(CCT_NVRAM_DATA_T dataType) {
  MINT32 err = CCTIF_NO_ERROR;
  MINT32 ret;

  MY_LOGD("[%s] dataType=%d", __FUNCTION__, dataType);

  switch (dataType) {
    case CCT_NVRAM_DATA_LSC_PARA:
      break;
    case CCT_NVRAM_DATA_LSC_TABLE: {
    } break;
    case CCT_NVRAM_DATA_AE_PLINE:
      // err = AeMgr::getInstance(m_sensorIdx).CCTOPAESavePlineNVRAM();
      break;
#ifdef mt6775
    case CCT_NVRAM_DATA_AE:
      err = AeMgr::getInstance(m_sensorIdx).CCTOPAESaveNVRAMParam();
      break;
#endif
    case CCT_NVRAM_DATA_AF:
      MY_LOGD("CCT_NVRAM_DATA_AF is no longer supported!");
      err = 0;
      break;
#ifdef mt6775
    case CCT_NVRAM_DATA_AWB:
      err = IAwbMgr::GetInstance().CCTOPAWBSaveNVRAMParam(m_sensorIdx);
      break;
#endif
#ifndef mt6775
    case CCT_NVRAM_DATA_3A:
      // err = AeMgr::getInstance(m_sensorIdx).CCTOPAESaveNVRAMParam();
      break;
#endif
    default:
      MY_LOGD("Not support cmd %d", (int)dataType);
      break;
  }
  MY_LOGD("[%s] err=%d", __FUNCTION__, err);
  return err;
}
