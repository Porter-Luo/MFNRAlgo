// Copyright (c) 2020 MediaTek Inc.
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

#define LOG_TAG "ImgSensorDrv"

#include "include/imgsensor_drv.h"

#include <fcntl.h>
#include <stdio.h>
#include <string.h>
#include <sys/ioctl.h>

#include <linux/ioctl.h>
#include <linux/v4l2-controls.h>
#include <linux/v4l2-subdev.h>

#include <camera_custom_imgsensor_cfg.h>
#include <mtkcam-interfaces/utils/std/ULog.h>
#include <hw_integration.h>

#include <vector>

#include "kernel-headers/kd_imgsensor.h"

#include "kernel-headers/imgsensor-user_vnd.h"
#include "include/sensor-ctrl.h"
#include "include/sensor-entity.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_IMGSENSOR_BASIC);
#define LOG_MSG(fmt, arg...) CAM_ULOGMD("[%s]" fmt, __FUNCTION__, ##arg)
#define LOG_WRN(fmt, arg...) \
  CAM_ULOGMD("[%s]Warning(%5d):" fmt, __FUNCTION__, __LINE__, ##arg)
#define LOG_ERR(fmt, arg...) \
  CAM_ULOGME("[%s]Err(%5d):" fmt, __FUNCTION__, __LINE__, ##arg)
#define ASSERT(cond, fmt, arg...) \
  CAM_ULOG_ASSERT(NSCam::Utils::ULog::MOD_IMGSENSOR_BASIC, cond, fmt, ##arg)


static __u32 convert_shutter_time(__u32 shutter_in_ms, __u32 linetime_in_us) {
  int64_t tmp;

  tmp = shutter_in_ms;

  tmp = ((1000 * (tmp)) / linetime_in_us);
  if (!tmp) {
    LOG_MSG("invalid shutter %u m_linetime %u\n", shutter_in_ms,
            linetime_in_us);
    tmp = 1;
  }

  return (__u32)tmp;
}

static __u64 get_pclk(int fd, int scenario) {
  struct mtk_pclk_by_scenario info;
  int ret = 0;

  info.scenario_id = scenario;
  ret = ::ioctl(fd, VIDIOC_MTK_G_PCLK_BY_SCENARIO, &info);

  if (ret != 0) {
    LOG_MSG("%s ret=%d\n", __func__, ret);
  }

  return info.pclk;
}

static __u32 get_llp_fll(int fd, int scenario) {
  struct mtk_llp_fll_by_scenario info;
  int ret = 0;

  info.scenario_id = scenario;
  ret = ::ioctl(fd, VIDIOC_MTK_G_LLP_FLL_BY_SCENARIO, &info);

  if (ret != 0) {
    LOG_MSG("%s ret=%d\n", __func__, ret);
  }

  return info.fll << 16 | info.llp;
}

static __u32 get_linetime(__u32 linenum, __u64 pclk) {
  if (!pclk) {
    return 0;
  }

  // 1000 base, aka nanosecord, ex. 33657 mean 33.657 us
  return (MUINT32)((MUINT64)linenum * 1000000 / (pclk / 1000));
}

/******************************************************************************
 *
 ******************************************************************************/
ImgSensorDrv* ImgSensorDrv::getInstance(IMGSENSOR_SENSOR_IDX sensorIdx) {
  static ImgSensorDrv inst[IMGSENSOR_SENSOR_IDX_MAX_NUM];

  if (sensorIdx < IMGSENSOR_SENSOR_IDX_MAX_NUM &&
      sensorIdx >= IMGSENSOR_SENSOR_IDX_MIN_NUM)
    return &inst[sensorIdx];
  else
    return NULL;
}

/*******************************************************************************
 *
 ********************************************************************************/
ImgSensorDrv::ImgSensorDrv() {
  m_LineTimeInus = 31;
  m_MinFrameLength = 0;
  m_fd = -1;
  m_user = 0;
  m_pCustomCfg = NULL;
  m_sensorIdx = IMGSENSOR_SENSOR_IDX_NONE;
  memset(&m_drvInfo, 0, sizeof(SENSORDRV_INFO_STRUCT));
  m_pSensorInfo = NULL;
}

/*******************************************************************************
 *
 ********************************************************************************/
ImgSensorDrv::~ImgSensorDrv() {
  LOG_MSG("[~ImgSensorDrv]\n");
}

/*******************************************************************************
 *
 ********************************************************************************/
MINT32
ImgSensorDrv::searchSensor() {
  if (m_pSensorInfo)
    return SENSOR_ALREADY_SEARCH;

  return SENSOR_INVALID_DRIVER;
}

/*******************************************************************************
 *
 ********************************************************************************/
MINT32
ImgSensorDrv::init(IMGSENSOR_SENSOR_IDX sensorIdx) {
  LOG_MSG("[init] imgsensor_drv");
  int debug_log_predefined = sensor_ctrl_g_debug_log_more();
  std::lock_guard _l(mLock);

  m_sensorIdx = sensorIdx;
  m_pCustomCfg = NSCamCustomSensor::getCustomConfig(sensorIdx);

  if (m_pCustomCfg == NULL) {
    LOG_ERR("Invalid custom configuration");
    return SENSOR_UNKNOWN_ERROR;
  }

  m_pSensorInfo = sensor_entity_get_info_by_idx(m_sensorIdx);
  if (!m_pSensorInfo)
    return SENSOR_INVALID_DRIVER;

  m_fd = ::open(m_pSensorInfo->devpath, O_RDWR);
  if (debug_log_predefined)
    LOG_MSG("m_fd(%d)\n", m_fd);
  if (m_fd < 0)
    return SENSOR_INVALID_DRIVER;

  getInfo();

  return SENSOR_NO_ERROR;
}

/*******************************************************************************
 *
 ********************************************************************************/
MINT32
ImgSensorDrv::uninit() {
  LOG_MSG("[uninit] imgsensor_drv m_fd %d\n", m_fd);
  int debug_log_predefined = sensor_ctrl_g_debug_log_more();
  std::lock_guard _l(mLock);

  if (m_fd >= 0) {
    if (::close(m_fd))
      LOG_MSG("m_fd(%d) close failed\n", m_fd);
    m_fd = -1;
    if (debug_log_predefined)
      LOG_MSG("m_fd(%d)\n", m_fd);
  }

  return SENSOR_NO_ERROR;
}

/*******************************************************************************
 *
 ********************************************************************************/
MINT32
ImgSensorDrv::setScenario(SENSOR_SCENARIO_ID_ENUM scenarioID,
                          MUINT32 framerate,
                          MUINT32 hdrMode,
                          MUINT32 pdafMode) {
  MINT32 ret = SENSOR_NO_ERROR;

  MUINT32 i = 0;
  struct ACDK_SENSOR_EXPOSURE_WINDOW_STRUCT ImageWindow;
  struct ACDK_SENSOR_CONFIG_STRUCT SensorConfigData;
  struct mtk_sensor_control control;
  struct mtk_llp_fll llp_fll;
  __u64 pclk = 0;
  __u32 llp, fll;

  MUINT16 pFeaturePara16[2];
  MUINT32 FeaturePara32;

  ret = ::ioctl(m_fd, VIDIOC_MTK_S_FRAMERATE, &framerate);
  if (ret < 0) {
    LOG_ERR("[setScenario]: SENSOR_FEATURE_SET_FRAMERATE error\n");
    return SENSOR_UNKNOWN_ERROR;
  }

  ret = ::ioctl(m_fd, VIDIOC_MTK_S_HDR, &hdrMode);
  if (ret < 0) {
    LOG_ERR("[setScenario]: SENSOR_FEATURE_SET_HDR error\n");
    return SENSOR_UNKNOWN_ERROR;
  }

  ret = ::ioctl(m_fd, VIDIOC_MTK_S_PDAF, &pdafMode);
  if (ret < 0) {
    LOG_ERR("[setScenario]: SENSOR_FEATURE_SET_PDAF error\n");
    return SENSOR_UNKNOWN_ERROR;
  }

  control.scenario_id = scenarioID;
  control.p_window = &ImageWindow;
  control.p_config = &SensorConfigData;

  ret = ::ioctl(m_fd, VIDIOC_MTK_S_CONTROL, &control);
  if (ret < 0) {
    LOG_ERR("[setScenario]Err-ctrlCode (%s) \n", strerror(errno));
    return -errno;
  }

  ret = ::ioctl(m_fd, VIDIOC_MTK_G_PCLK, &pclk);
  if (ret < 0) {
    LOG_ERR("[init]:  SENSOR_FEATURE_GET_PIXEL_CLOCK_FREQ error\n");
    return SENSOR_UNKNOWN_ERROR;
  }

  ret = ::ioctl(m_fd, VIDIOC_MTK_G_LLP_FLL, &llp_fll);
  if (ret < 0) {
    LOG_ERR("[setScenario]: SENSOR_FEATURE_GET_PERIOD error\n");
    return SENSOR_UNKNOWN_ERROR;
  }

  llp = llp_fll.llp;
  fll = llp_fll.fll;

  if (pclk) {
    if (pclk >= 1000) {
      m_LineTimeInus = get_linetime(llp, pclk);
      // LineTimeInus 1000 base, aka nanosecord, ex. 33657 mean 33.657 us
      m_MinFrameLength = (MUINT32)fll;
    } else {
      LOG_ERR("[setScenario]: Sensor clock too slow = %llu %d\n", pclk, llp);
    }

    LOG_MSG(
        "[setScenario]DevID = %d, m_LineTimeInus = %d Scenario id = %d, "
        "PixelClk = %llu, PixelInLine = %d, Framelength = %d\n",
        m_sensorIdx, m_LineTimeInus, scenarioID, pclk, llp, fll);
  }

  return ret;
}

MINT32
ImgSensorDrv::getScenarioId() {
  struct v4l2_subdev_format format;
  int ret = 0;

  format.which = V4L2_SUBDEV_FORMAT_ACTIVE;

  ret = ::ioctl(m_fd, VIDIOC_SUBDEV_G_FMT, &format);

  if (ret < 0) {
    return 0;
  }

  return (format.format.code >> 16) & 0xff;
}

MINT32
ImgSensorDrv::setIntegration() {
  int ret = 0;

  if (m_fd >= 0)
    ret = setHwIntegration(m_sensorIdx, m_fd);

  ASSERT(((ret != INVALID_INTE_PARAM) ||
    (HwIntegrationStatus(m_sensorIdx) != INVALID_INTE_PARAM)),
    "\nCRDISPATCH_KEY:MtkCam/sensor: Invalid integration argument");

  return ret;
}

MINT32
ImgSensorDrv::resetIntegration() {
  int ret = 0;

  ret = resetHwIntegration(m_sensorIdx);

  return ret;
}

/*******************************************************************************
 *
 ********************************************************************************/

static int getVcInfo2(int fd, MUINT32* parg1, MUINT32* parg2, MUINT32* parg3) {
  int ret = 0;
  struct mtk_vcinfo_by_scenario info;
  struct SENSOR_VC_INFO2_STRUCT vcInfo2;
  NSCam::SensorVCInfo2* pInfo2 =
    reinterpret_cast<NSCam::SensorVCInfo2*>(parg1);

  info.scenario_id = *parg2;
  info.p_vcinfo = &vcInfo2;
  ::memset(&vcInfo2, 0, sizeof(vcInfo2));
  ret = ::ioctl(fd, VIDIOC_MTK_G_VCINFO_BY_SCENARIO, &info);

  pInfo2->VC_Num = vcInfo2.VC_Num;
  pInfo2->VC_PixelNum = vcInfo2.VC_PixelNum;
  pInfo2->ModeSelect = vcInfo2.ModeSelect;
  pInfo2->EXPO_Ratio = vcInfo2.EXPO_Ratio;
  pInfo2->ODValue = vcInfo2.ODValue;
  pInfo2->RG_STATSMODE = vcInfo2.RG_STATSMODE;

  pInfo2->vcInfo2s.clear();

  for (int i = 0; i < 8; i++) {
    if (vcInfo2.vc_info[i].VC_FEATURE > VC_NONE &&
        vcInfo2.vc_info[i].VC_FEATURE < VC_MAX_NUM &&
        vcInfo2.vc_info[i].VC_SIZEH_PIXEL != 0 &&
        vcInfo2.vc_info[i].VC_SIZEV != 0) {
        if (vcInfo2.vc_info[i].VC_DataType == 0x2b ||
                vcInfo2.vc_info[i].DT_REMAP_TO_TYPE ==
                    MTK_MBUS_FRAME_DESC_REMAP_TO_RAW10)
                vcInfo2.vc_info[i].VC_SIZEH_BYTE =
                    vcInfo2.vc_info[i].VC_SIZEH_PIXEL * 10 / 8;
        else if (vcInfo2.vc_info[i].VC_DataType == 0x2c ||
                vcInfo2.vc_info[i].DT_REMAP_TO_TYPE
                == MTK_MBUS_FRAME_DESC_REMAP_TO_RAW12)
                vcInfo2.vc_info[i].VC_SIZEH_BYTE =
                    vcInfo2.vc_info[i].VC_SIZEH_PIXEL * 12 / 8;
        else if (vcInfo2.vc_info[i].VC_DataType == 0x2d ||
                vcInfo2.vc_info[i].DT_REMAP_TO_TYPE
                == MTK_MBUS_FRAME_DESC_REMAP_TO_RAW14)
                vcInfo2.vc_info[i].VC_SIZEH_BYTE =
                    vcInfo2.vc_info[i].VC_SIZEH_PIXEL * 14 / 8;
        else
                vcInfo2.vc_info[i].VC_SIZEH_BYTE =
                    vcInfo2.vc_info[i].VC_SIZEH_PIXEL;
        pInfo2->vcInfo2s.push_back(vcInfo2.vc_info[i]);
    }
  }

  return ret;
}

static int preloadEeprom(int fd, MUINT32* parg1) {
  int ret = 0;

  sensor_ctrl_s_sensor_power(fd, 1);
  ret = ::ioctl(fd, VIDIOC_MTK_G_PRELOAD_EEPROM_DATA, parg1);
  sensor_ctrl_s_sensor_power(fd, 0);

  return ret;
}

MINT32
ImgSensorDrv::sendCommand(MUINT32 cmd,
                          MUINTPTR arg1,
                          MUINTPTR arg2,
                          MUINTPTR arg3,
                          int req_fd) {
  int ret = 0, cmdBeforePowerOn = 0;
  // int debug_log_predefined = sensor_ctrl_g_debug_log_more();

  // parg#: pointer to paras, regard pointed variable as MUINT32 type
  /// Notice: Regard the type of varibale used in middleware to be MUINT32
  /// Should discuss this part with middleware when you need to create a new
  /// sendCommand enum
  MUINT32* parg1 = reinterpret_cast<MUINT32*>(arg1);
  MUINT32* parg2 = reinterpret_cast<MUINT32*>(arg2);
  MUINT32* parg3 = reinterpret_cast<MUINT32*>(arg3);

  // parg#Addr: pointer to an adress. Regard pointed variable as MUINTPTR type,
  // cause it's a pointer address.
  // MUINTPTR* parg1Addr = (MUINTPTR*)parg1;
  MUINTPTR* parg2Addr = reinterpret_cast<MUINTPTR*>(parg2);
  MUINTPTR* parg3Addr = reinterpret_cast<MUINTPTR*>(parg3);

  MINT32 err = SENSOR_NO_ERROR;

  ACDK_SENSOR_FEATURE_ENUM FeatureId = SENSOR_FEATURE_BEGIN;
  MUINT8* pFeaturePara = NULL;
  // Pointer to feature data that communicate with kernel
  MUINT32 FeatureParaLen = 0, u4temp = 0;  // The length of feature data

  MUINT64 FeaturePara[4] = {0};
  // Convert input paras to match the format used in kernel
  MUINT64 u8temp = 0;
  MUINT8 i;
  float ratio[3] = {0};
  int fd = m_fd;

  {
    // std::lock_guard _l(mLock);
    if (fd < 0) {
      // if (debug_log_predefined)
      //   LOG_MSG("if fd < 0:(%d)\n", fd);
      if ((fd = ::open(m_pSensorInfo->devpath, O_RDWR)) < 0) {
        // if (debug_log_predefined)
        //   LOG_MSG("if open fd < 0:(%d)\n", fd);
        return SENSOR_INVALID_DRIVER;
      }
      cmdBeforePowerOn = 1;
    }
  }

  switch (cmd) {
    case CMD_SENSOR_SET_SENSOR_EXP_TIME:
      u4temp = convert_shutter_time(*parg1, m_LineTimeInus);
      ret = sensor_ctrl_s_cid_val(fd, req_fd, V4L2_CID_EXPOSURE, u4temp);
      break;

    case CMD_SENSOR_SET_SENSOR_EXP_LINE:
      ret = sensor_ctrl_s_cid_val(fd, req_fd, V4L2_CID_EXPOSURE, *parg1);
      break;

    case CMD_SENSOR_SET_SENSOR_GAIN:
      ret = sensor_ctrl_s_cid_val(fd, req_fd, V4L2_CID_ANALOGUE_GAIN,
                                  *parg1 >> 4);
      break;

    case CMD_SENSOR_SET_SENSOR_DUAL_GAIN:
      ret = sensor_ctrl_s_dual_gain(fd, req_fd, *parg1 >> 4, *parg2 >> 4);
      break;

    case CMD_SENSOR_SET_FLICKER_FRAME_RATE:
      ret = sensor_ctrl_s_anti_flicker(fd, req_fd, *parg1);
      break;

    case CMD_SENSOR_SET_VIDEO_FRAME_RATE:
      ret = ::ioctl(fd, VIDIOC_MTK_S_VIDEO_FRAMERATE, parg1);
      break;

    case CMD_SENSOR_SET_MAX_FRAME_RATE_BY_SCENARIO: {
      struct mtk_fps_by_scenario info;
      info.scenario_id = *parg1;
      info.fps = *parg2;
      ret = ::ioctl(fd, VIDIOC_MTK_S_MAX_FPS_BY_SCENARIO, &info);
    } break;

    case CMD_SENSOR_SET_TEST_PATTERN_OUTPUT:
      ret = sensor_ctrl_s_test_pattern(fd, req_fd, *parg1);
      break;

    case CMD_SENSOR_SET_ESHUTTER_GAIN: {
      __u32 shutter = convert_shutter_time(*parg1, m_LineTimeInus);
      __u32 gain = (*(parg1 + 1)) >> 4;  // Sensor gain from 10b to 6b base
      ret = sensor_ctrl_s_shutter_gain_sync(fd, req_fd, shutter, gain);
    } break;

    /*Set shuttter and fraem time at the same time*/
    case CMD_SENSOR_SET_SENSOR_EXP_FRAME_TIME:
      FeatureId = SENSOR_FEATURE_SET_SHUTTER_FRAME_TIME;
      FeaturePara[0] = ((1000 * (MUINT64)(*parg1)) / m_LineTimeInus) +
                       ((1000 * (MUINT64)(*parg1)) % m_LineTimeInus ? 1 : 0);
      FeaturePara[1] = ((1000 * (MUINT64)(*parg2)) / m_LineTimeInus) +
                       ((1000 * (MUINT64)(*parg1)) % m_LineTimeInus ? 1 : 0);
      FeaturePara[2] = (parg3 != NULL) ? (*parg3) : 0;

      if (FeaturePara[0] == 0) {  // avoid the line number to zero
        LOG_MSG("[CMD_SENSOR_SET_EXP_TIME] LineTimeInus = %llu %d\n",
                (int64_t)FeaturePara[0], m_LineTimeInus);
        FeaturePara[0] = 1;
      }
      if (FeaturePara[1] == 0) {  // avoid the line number to zero
        LOG_MSG("[CMD_SENSOR_SET_EXP_TIME] LineTimeInus = %llu %d\n",
                (int64_t)FeaturePara[1], m_LineTimeInus);
        FeaturePara[1] = 1;
      }
      LOG_MSG("[SET_SENSOR_EXP_FRAME_TIME] ExpTime/FrmTime=(%u/%u) "
              "ExpLine/FrmLength/LineTimeInus/MinFrmLength=(%llu/%llu/%u/%u)\n",
              *parg1, *parg2, (int64_t)FeaturePara[0], (int64_t)FeaturePara[1],
              m_LineTimeInus, m_MinFrameLength);

      if (m_MinFrameLength > FeaturePara[1]) {
        LOG_ERR("[SET_SENSOR_EXP_FRAME_TIME] Error: Set framelength (%llu) is "
                "smaller than MinFrmLength (%u)!!!",
                (int64_t)FeaturePara[1], m_MinFrameLength);
        err = SENSOR_INVALID_PARA;
        break;
      }
      ret = sensor_ctrl_s_shutter_frame_length(fd, req_fd, FeaturePara[0],
                                               FeaturePara[1], FeaturePara[2]);
      break;

    case CMD_SENSOR_GET_INPUT_BIT_ORDER:
      *parg1 = m_pCustomCfg->bitOrder;
      break;

    case CMD_SENSOR_GET_SENSOR_ORIENTATION_ANGLE:
      *parg1 = m_pCustomCfg->orientation;
      break;

    case CMD_SENSOR_GET_SENSOR_FACING_DIRECTION:
      *parg1 = m_pCustomCfg->dir;
      break;

    case CMD_SENSOR_GET_SENSOR_VIEWANGLE:
      *parg1 = m_pCustomCfg->horizontalFov;
      *parg2 = m_pCustomCfg->verticalFov;
      break;

    case CMD_SENSOR_GET_PIXEL_CLOCK_FREQ:
      ret = ::ioctl(fd, VIDIOC_MTK_G_PCLK, reinterpret_cast<MUINT64*>(arg1));
      break;

    case CMD_SENSOR_GET_AE_EFFECTIVE_FRAME_FOR_LE:
      ret = ::ioctl(fd, VIDIOC_MTK_G_AE_EFFECTIVE_FRAME_FOR_LE, parg1);
      break;

    case CMD_SENSOR_GET_AE_FRAME_MODE_FOR_LE:
      ret = ::ioctl(fd, VIDIOC_MTK_G_AE_FRAME_MODE_FOR_LE, parg1);
      break;

    case CMD_SENSOR_GET_FRAME_SYNC_PIXEL_LINE_NUM: {
      struct mtk_llp_fll_by_scenario info;
      info.scenario_id = getScenarioId();
      ret = ::ioctl(fd, VIDIOC_MTK_G_LLP_FLL_BY_SCENARIO, &info);
      *parg1 = info.fll << 16 | info.llp;
    } break;

    case CMD_SENSOR_GET_PIXEL_CLOCK_FREQ_BY_SCENARIO: {
      // Get from preload
      if ((MUINT32)(*parg1) < m_scenario_info.size())
        *(reinterpret_cast<MUINT64*>(arg2)) =
          m_scenario_info.at((MUINT32)(*parg1)).pclk;
    } break;

    case CMD_SENSOR_GET_OFFSET_TO_START_OF_EXPOSURE:
      // Get from preload
      if ((MUINT32)(*parg1) < m_scenario_info.size())
        *parg2 = m_scenario_info.at((MUINT32)(*parg1)).start_exp_offset;
      break;

    case CMD_SENSOR_GET_FRAME_SYNC_PIXEL_LINE_NUM_BY_SCENARIO: {
      // Get from preload
      if ((MUINT32)(*parg1) < m_scenario_info.size())
        *parg2 = m_scenario_info.at((MUINT32)(*parg1)).llp_fll;
    } break;

    case CMD_SENSOR_GET_DEFAULT_FRAME_RATE_BY_SCENARIO: {
      // Get from preload
      if ((MUINT32)(*parg1) < m_scenario_info.size())
        *parg2 = m_scenario_info.at((MUINT32)(*parg1)).fps;
    } break;

    case CMD_SENSOR_GET_TEST_PATTERN_CHECKSUM_VALUE:
      ret = ::ioctl(fd, VIDIOC_MTK_G_TEST_PATTERN_CHECKSUM, parg1);
      break;

    case CMD_SENSOR_GET_TEMPERATURE_VALUE:
      ret = sensor_ctrl_g_temperature(fd, reinterpret_cast<int*>(parg1));
      break;

    case CMD_SENSOR_GET_SENSOR_CROP_WIN_INFO: {
      // Get from preload
      if ((MUINT32)(*parg1) < m_scenario_info.size()) {
        memcpy(parg2, &m_scenario_info.at((MUINT32)(*parg1)).winsize_info,
                sizeof(struct SENSOR_WINSIZE_INFO_STRUCT));
      }
    } break;

    case CMD_SENSOR_GET_SENSOR_VC_INFO2:
      ret = getVcInfo2(fd, parg1, parg2, parg3);
      break;

    case CMD_SENSOR_GET_SENSOR_PDAF_INFO: {
      struct mtk_pdaf_info_by_scenario info;
      info.scenario_id = *parg1;
      info.p_pd = (struct SET_PD_BLOCK_INFO_T*)parg2;
      ret = ::ioctl(fd, VIDIOC_MTK_G_PDAF_INFO_BY_SCENARIO, &info);
    } break;

    case CMD_SENSOR_GET_SENSOR_PDAF_REG_SETTING: {
      struct mtk_regs info;
      info.size = *parg1;
      info.p_buf = reinterpret_cast<__u16*>(*parg2Addr);
          //  the address of pointer pointed
      ret = ::ioctl(fd, VIDIOC_MTK_G_PDAF_REGS, &info);
    } break;

    case CMD_SENSOR_SET_SENSOR_PDAF_REG_SETTING: {
      struct mtk_regs info;
      info.size = *parg1;
      info.p_buf = reinterpret_cast<__u16*>(*parg2Addr);
          //  the address of pointer pointed
      ret = ::ioctl(fd, VIDIOC_MTK_S_PDAF_REGS, &info);
    } break;

    case CMD_SET_PDFOCUS_AREA:
      ret = sensor_ctrl_s_pdfocus_area(fd, req_fd, *parg1, *parg2);
      break;

    case CMD_SENSOR_GET_PDAF_DATA: {
      struct mtk_pdaf_data info;
      info.offset = *parg1;
      info.p_buf = reinterpret_cast<__u8*>((*parg2Addr));
          //  the address of pointer pointed
      info.size = *parg3;
      ret = ::ioctl(fd, VIDIOC_MTK_G_PDAF_DATA, &info);
    } break;

    case CMD_SENSOR_GET_4CELL_DATA: {
      struct mtk_4cell_data info;
      info.type = *parg1;                // 4CELL_CAL_TYPE_ENUM
      info.p_buf = reinterpret_cast<__u8*>((*parg2Addr));
          //  the address of pointer
      info.size = *parg3;
      ret = ::ioctl(fd, VIDIOC_MTK_G_4CELL_DATA, &info);
    } break;

    case CMD_SENSOR_PRELOAD_EEPROM_DATA: {
      ret = preloadEeprom(fd, parg1);
    } break;

    case CMD_SENSOR_GET_MIPI_PIXEL_RATE: {
      struct mtk_mipi_pixel_rate info;
      info.scenario_id = *parg1;
      ret = ::ioctl(fd, VIDIOC_MTK_G_MIPI_PIXEL_RATE, &info);
      *parg2 = info.mipi_pixel_rate;
    } break;

    case CMD_SENSOR_GET_FINE_INTEG_LINE_BY_SCENARIO: {
      struct mtk_fine_integ_line info;
      info.scenario_id = *parg1;
      ret = ::ioctl(fd, VIDIOC_MTK_G_FINE_INTEG_LINE_BY_SCENARIO, &info);
      *parg2 = info.fine_integ_line;
    } break;

    case CMD_SENSOR_GET_SENSOR_HDR_CAPACITY: {
      // Get from preload
      if ((MUINT32)(*parg1) < m_scenario_info.size())
        *parg2 = m_scenario_info.at((MUINT32)(*parg1)).hdr_cap;
    } break;

    case CMD_SENSOR_GET_SENSOR_PDAF_CAPACITY: {
      struct mtk_cap info;
      info.scenario_id = *parg1;
      ret = ::ioctl(fd, VIDIOC_MTK_G_PDAF_CAP, &info);
      *parg2 = info.cap;
    } break;

    case CMD_SENSOR_GET_SENSOR_RGBW_OUTPUT_MODE: {
      // Get from preload
      if ((MUINT32)(*parg1) < m_scenario_info.size())
        *parg2 = m_scenario_info.at((MUINT32)(*parg1)).rgbw_out_mode;
    } break;

    case CMD_SENSOR_SET_SENSOR_AWB_GAIN: {
      __u32 gr = *(parg1 + 0), r = *(parg1 + 1), b = *(parg1 + 2);
      __u32 gb = *(parg1 + 3);
      ret = sensor_ctrl_s_awb_gain(fd, req_fd, gr, r, b, gb);
    } break;

    // TODO(MTK)
    case CMD_SENSOR_SET_YUV_FEATURE_CMD:
      FeatureId = SENSOR_FEATURE_SET_YUV_CMD;
      FeaturePara[0] = *parg1;
      FeaturePara[1] = *parg2;
      FeatureParaLen = sizeof(MUINT64) * 2;
      pFeaturePara = reinterpret_cast<MUINT8*>(FeaturePara);
      break;

    case CMD_SENSOR_GET_DCG_GAIN_RATIO_TABLE_BY_SCENARIO: {
      struct mtk_DCG_gain_ratio_table info;
      info.scenario_id = *parg1;
      info.size = *parg2;  // size of buff in Byte
      info.p_buf = reinterpret_cast<__u32*>((*parg3Addr));
      if (info.size && info.p_buf) {
        ret = ::ioctl(m_fd,
                      VIDIOC_MTK_G_DCG_GAIN_RATIO_TABLE_BY_SCENARIO, &info);
      } else {
        ret = ::ioctl(m_fd,
                      VIDIOC_MTK_G_DCG_GAIN_RATIO_TABLE_SIZE_BY_SCENARIO,
                      &info);
        *parg2 = info.size;
      }
    } break;

    case CMD_SENSOR_GET_DCG_GAIN_RATIO_RANGE_BY_SCENARIO: {
      struct mtk_DCG_gain_ratio_range_by_scenario info;
      info.scenario_id = *parg1;
      ret = ::ioctl(m_fd, VIDIOC_MTK_G_DCG_GAIN_RATIO_RANGE_BY_SCENARIO, &info);
      *parg2 = info.min_gain_ratio;
      *parg3 = info.max_gain_ratio;
    } break;

    case CMD_SENSOR_GET_DCG_TYPE_BY_SCENARIO: {
      struct mtk_DCG_type_by_scenario info;
      info.scenario_id = *parg1;
      ret = ::ioctl(m_fd, VIDIOC_MTK_G_DCG_TYPE_BY_SCENARIO, &info);
      *parg2 = info.dcg_mode;
      *parg3 = info.dcg_gain_mode;
    } break;

    case CMD_SENSOR_GET_MULTI_EXP_GAIN_RANGE_BY_SCENARIO: {
      struct mtk_multi_exp_gain_range_by_scenario info;
      info.scenario_id = *parg1;
      info.multi_exp_gain_range = (struct mtk_multi_exp_gain_range*)parg3;
      ret = ::ioctl(m_fd, VIDIOC_MTK_G_MULTI_EXP_GAIN_RANGE_BY_SCENARIO, &info);
      *parg2 = info.exp_cnt;
    } break;

    case CMD_SENSOR_GET_MULTI_EXP_SHUTTER_RANGE_BY_SCENARIO: {
      struct mtk_multi_exp_shutter_range_by_scenario info;
      info.scenario_id = *parg1;
      info.multi_exp_shutter_range = (struct mtk_multi_exp_shutter_range*)parg3;
      ret = ::ioctl(m_fd,
                  VIDIOC_MTK_G_MULTI_EXP_SHUTTER_RANGE_BY_SCENARIO, &info);
      *parg2 = info.exp_cnt;
    } break;

    /*
    // TODO(MTK)
    case CMD_SENSOR_SET_YUV_SINGLE_FOCUS_MODE:
      // FeatureId = SENSOR_FEATURE_SINGLE_FOCUS_MODE;
      // LOG_MSG("CMD_SENSOR_SINGLE_FOCUS_MODE\n");
      break;

    // TODO(MTK)
    case CMD_SENSOR_SET_YUV_CANCEL_AF:
      // FeatureId = SENSOR_FEATURE_CANCEL_AF;
      // LOG_MSG("CMD_SENSOR_CANCEL_AF\n");
      break;

    // TODO(MTK)
    case CMD_SENSOR_SET_YUV_CONSTANT_AF:
      // FeatureId = SENSOR_FEATURE_CONSTANT_AF;
      break;

    // TODO(MTK)
    case CMD_SENSOR_SET_YUV_INFINITY_AF:
      // FeatureId = SENSOR_FEATURE_INFINITY_AF;
      break;

    // TODO(MTK)
    case CMD_SENSOR_SET_YUV_AF_WINDOW:
      FeatureId = SENSOR_FEATURE_SET_AF_WINDOW;
      FeaturePara[0] = (MUINTPTR)parg1;
      FeatureParaLen = sizeof(MUINT64);
      pFeaturePara = reinterpret_cast<MUINT8*>(FeaturePara);
      // LOG_MSG("zone_addr=0x%llu\n", FeaturePara[0]);
      break;

    // TODO(MTK)
    case CMD_SENSOR_SET_YUV_AE_WINDOW:
      FeaturePara[0] = (MUINTPTR)parg1;
      FeatureParaLen = sizeof(MUINT64);
      pFeaturePara = reinterpret_cast<MUINT8*>(FeaturePara);
      // LOG_MSG("AEzone_addr=0x%llu\n", FeaturePara[0]);
      break;

    // TODO(MTK)
    case CMD_SENSOR_SET_YUV_GAIN_AND_EXP_LINE:
      FeatureId = SENSOR_FEATURE_SET_GAIN_AND_ESHUTTER;
      FeaturePara[0] = *parg1;  // from 10b to 6b base
      FeaturePara[1] = *parg2;
      FeatureParaLen = sizeof(MUINT64) * 2;
      pFeaturePara = reinterpret_cast<MUINT8*>(FeaturePara);
      break;

    // TODO(MTK)
    case CMD_SENSOR_SET_YUV_3A_CMD:
      FeatureId = SENSOR_FEATURE_SET_YUV_3A_CMD;
      FeaturePara[0] = *parg1;
      FeatureParaLen = sizeof(MUINT64);
      pFeaturePara = reinterpret_cast<MUINT8*>(FeaturePara);
      break;

    // TODO(MTK)
    case CMD_SENSOR_GET_YUV_AF_STATUS:
      FeatureId = SENSOR_FEATURE_GET_AF_STATUS;
      FeatureParaLen = sizeof(MUINT64);
      pFeaturePara = reinterpret_cast<MUINT8*>(FeaturePara);
      break;

    // TODO(MTK)
    case CMD_SENSOR_GET_YUV_AE_STATUS:
      FeatureId = SENSOR_FEATURE_GET_AE_STATUS;
      FeatureParaLen = sizeof(MUINT64);
      pFeaturePara = reinterpret_cast<MUINT8*>(FeaturePara);
      break;

    // TODO(MTK)
    case CMD_SENSOR_GET_YUV_AWB_STATUS:
      FeatureId = SENSOR_FEATURE_GET_AWB_STATUS;
      FeatureParaLen = sizeof(MUINT64);
      pFeaturePara = reinterpret_cast<MUINT8*>(FeaturePara);
      break;

    // TODO(MTK)
    case CMD_SENSOR_GET_YUV_EV_INFO_AWB_REF_GAIN:
      FeatureId = SENSOR_FEATURE_GET_EV_AWB_REF;
      FeaturePara[0] = (MUINTPTR)parg1;
      FeatureParaLen = sizeof(MUINT64);
      pFeaturePara = reinterpret_cast<MUINT8*>(FeaturePara);
      break;

    // TODO(MTK)
    case CMD_SENSOR_GET_YUV_CURRENT_SHUTTER_GAIN_AWB_GAIN:
      FeatureId = SENSOR_FEATURE_GET_SHUTTER_GAIN_AWB_GAIN;
      FeaturePara[0] = (MUINTPTR)parg1;
      FeatureParaLen = sizeof(MUINT64);
      pFeaturePara = reinterpret_cast<MUINT8*>(FeaturePara);
      break;

    // TODO(MTK)
    case CMD_SENSOR_GET_YUV_AF_MAX_NUM_FOCUS_AREAS:
      FeatureId = SENSOR_FEATURE_GET_AF_MAX_NUM_FOCUS_AREAS;
      FeatureParaLen = sizeof(MUINT64);
      pFeaturePara = reinterpret_cast<MUINT8*>(FeaturePara);
      break;

    // TODO(MTK)
    case CMD_SENSOR_GET_YUV_AE_MAX_NUM_METERING_AREAS:
      FeatureId = SENSOR_FEATURE_GET_AE_MAX_NUM_METERING_AREAS;
      FeatureParaLen = sizeof(MUINT64);
      pFeaturePara = reinterpret_cast<MUINT8*>(FeaturePara);
      break;

    // TODO(MTK)
    case CMD_SENSOR_GET_YUV_EXIF_INFO:
      FeatureId = SENSOR_FEATURE_GET_EXIF_INFO;
      FeaturePara[0] = (MUINTPTR)parg1;
      FeatureParaLen = sizeof(MUINT64);
      pFeaturePara = reinterpret_cast<MUINT8*>(FeaturePara);
      break;

    // TODO(MTK)
    case CMD_SENSOR_GET_YUV_DELAY_INFO:
      //FeatureId = SENSOR_FEATURE_GET_DELAY_INFO;
      //FeaturePara[0] = (MUINTPTR)parg1;
      //FeatureParaLen = sizeof(MUINT64);
      //pFeaturePara = reinterpret_cast<MUINT8*>(FeaturePara);
      break;

    // TODO(MTK)
    case CMD_SENSOR_GET_YUV_AE_AWB_LOCK_INFO:
      //FeatureId = SENSOR_FEATURE_GET_AE_AWB_LOCK_INFO;
      //FeatureParaLen = sizeof(MUINT64) * 2;
      //pFeaturePara = reinterpret_cast<MUINT8*>(FeaturePara);
      break;

    // TODO(MTK)
    case CMD_SENSOR_GET_YUV_AE_FLASHLIGHT_INFO:
      //FeatureId = SENSOR_FEATURE_GET_AE_FLASHLIGHT_INFO;
      //FeaturePara[0] = (MUINTPTR)parg1;
      //FeatureParaLen = sizeof(MUINT64);
      //pFeaturePara = reinterpret_cast<MUINT8*>(FeaturePara);
      // LOG_MSG("FLASHLIGHT_INFO=0x%x\n", u4FeaturePara[0]);
      break;

    // TODO(MTK)
    case CMD_SENSOR_GET_YUV_TRIGGER_FLASHLIGHT_INFO:
      //FeatureId = SENSOR_FEATURE_GET_TRIGGER_FLASHLIGHT_INFO;
      //FeatureParaLen = sizeof(MUINT64);
      //pFeaturePara = reinterpret_cast<MUINT8*>(FeaturePara);
      break;

    // TODO(MTK)
    case CMD_SENSOR_SET_YUV_AUTOTEST:
      //FeatureId = SENSOR_FEATURE_AUTOTEST_CMD;
      //FeatureParaLen = sizeof(MUINT64) * 2;
      //pFeaturePara = reinterpret_cast<MUINT8*>(FeaturePara);
      break;
    */
    case CMD_SENSOR_SET_IHDR_SHUTTER_GAIN: {
      __u32 le_shutter = convert_shutter_time(*parg1, m_LineTimeInus);
      __u32 se_shutter = convert_shutter_time(*parg2, m_LineTimeInus);
      __u32 gain = *parg3 >> 4;  // from 10b to 6b base
      ret = sensor_ctrl_s_ihdr_shutter_gain(fd, req_fd, le_shutter,
                                            se_shutter, gain);
    } break;

    case CMD_SENSOR_SET_HDR_SHUTTER: {
      __u32 le_shutter = convert_shutter_time(*parg1, m_LineTimeInus);
      __u32 se_shutter = convert_shutter_time(*parg2, m_LineTimeInus);
      ret = sensor_ctrl_s_hdr_shutter(fd, req_fd, le_shutter, se_shutter);
    } break;

    case CMD_SENSOR_SET_HDR_ATR: {
      __u32 limit_gain = *parg1, ltc_rate = *parg2, post_gain = *parg3;
      ret =
          sensor_ctrl_s_hdr_atr(fd, req_fd, limit_gain, ltc_rate, post_gain);
    } break;

    case CMD_SENSOR_SET_HDR_TRI_GAIN:
      FeatureId = SENSOR_FEATURE_SET_HDR_TRI_GAIN;
      if (m_LineTimeInus == 0)
        LOG_ERR("LineTime can not be 0");
      for (i = 0; i < 3; i++) {
        if (m_shutter[i] == 0 || m_LineTimeInus == 0) {
          LOG_ERR(
              "Exposure Time or lineTime can not be 0, index:%d, m_shutter:%d",
              i, m_shutter[i]);
          continue;
        }
        /*driver shutter-line number*/
        u4temp = (1000 * m_shutter[i]) / m_LineTimeInus;
        if (u4temp == 0) {       // avoid the line number to zero
          LOG_MSG(
              "[CMD_SENSOR_SET_HDR_TRI_GAIN] shutter[%d]=%d, LineTimeInus=%d\n",
              i, m_shutter[i], m_LineTimeInus);
          u4temp = 1;
        }
        ratio[i] = static_cast<float>((1000 * m_shutter[i])) /
                   static_cast<float>((u4temp * m_LineTimeInus));
                  /*algo /driver shutter*/
        if (ratio[i] == 0)
          ratio[i] = 1;
      }
      LOG_MSG("[CMD_SENSOR_SET_HDR_TRI_GAIN] ratio[0] = %f, ratio[1] = %f, "
              "ratio[2] = %f\n",
              ratio[0], ratio[1], ratio[2]);

      FeaturePara[0] = *parg1;  // from 10b to 6b base
      FeaturePara[0] = FeaturePara[0] * ratio[0];
      // LOG_MSG("[CMD_SENSOR_SET_HDR_TRI_GAIN] LongGain[0] = %llu\n",
      // FeaturePara[0]);
      FeaturePara[0] >>= 4;
      FeaturePara[1] = (*parg2) * ratio[1];
      // LOG_MSG("[CMD_SENSOR_SET_HDR_TRI_GAIN] MiddleGain[1] = %llu\n",
      // FeaturePara[1]);
      FeaturePara[1] >>= 4;
      FeaturePara[2] = (*parg3) * ratio[2];
      // LOG_MSG("[CMD_SENSOR_SET_HDR_TRI_GAIN] ShortGain[2] = %llu\n",
      // FeaturePara[2]);
      FeaturePara[2] >>= 4;
      sensor_ctrl_s_hdr_tri_gain(fd, req_fd, FeaturePara[0], FeaturePara[1],
                                 FeaturePara[2]);
      LOG_MSG(
          "[CMD_SENSOR_SET_HDR_TRI_GAIN] LongGain[0] = %llu, MiddleGain = "
          "%llu, ShortGain = %llu\n",
          FeaturePara[0], FeaturePara[1], FeaturePara[2]);
      break;

    case CMD_SENSOR_SET_HDR_TRI_SHUTTER: {
      __u32 le_shutter = convert_shutter_time(*parg1, m_LineTimeInus);
      __u32 me_shutter = convert_shutter_time(*parg2, m_LineTimeInus);
      __u32 se_shutter = convert_shutter_time(*parg3, m_LineTimeInus);
      ret = sensor_ctrl_s_hdr_tri_shutter(fd, req_fd, le_shutter, me_shutter,
                                          se_shutter);
      m_shutter[0] = *parg1;
      m_shutter[1] = *parg2;
      m_shutter[2] = *parg3;
    } break;
    case CMD_SENSOR_SET_SENSOR_LSC_TBL: {
      struct mtk_lsc_tbl info;
      info.index = *parg1;
      info.p_buf = reinterpret_cast<__u16*>(*parg2Addr);
      info.size = *parg3;
      ret = ::ioctl(fd, VIDIOC_MTK_S_LSC_TBL, &info);
    } break;
    case CMD_SENSOR_GET_BINNING_TYPE: {
      struct mtk_binning_type info;
      NSCam::IHalSensor::ConfigParam* pConfigParam =
          (NSCam::IHalSensor::ConfigParam*)parg2;
      info.scenario_id = pConfigParam->scenarioId;
      info.HDRMode = pConfigParam->HDRMode;
      ret = ::ioctl(fd, VIDIOC_MTK_G_BINNING_TYPE, &info);
      *parg1 = info.binning_type;
    } break;
    case CMD_SENSOR_GET_SENSOR_SYNC_MODE_CAPACITY:
      *parg1 = 0;
      break;
    case CMD_SENSOR_GET_SENSOR_SYNC_MODE:
      *parg1 = 0;
      break;
    case CMD_SENSOR_SET_SENSOR_SYNC_MODE:
      break;
    case CMD_SENSOR_GET_GAIN_RANGE_BY_SCENARIO: {
      struct mtk_gain_range_by_scenario info;
      info.scenario_id = *parg1;
      ret = ::ioctl(fd, VIDIOC_MTK_G_GAIN_RANGE_BY_SCENARIO, &info);
      *parg2 = info.min_gain;
      *parg3 = info.max_gain;
    } break;
    case CMD_SENSOR_GET_BASE_GAIN_ISO_AND_STEP: {
      struct mtk_base_gain_iso_n_step info;
      ret = ::ioctl(fd, VIDIOC_MTK_G_BASE_GAIN_ISO_N_STEP, &info);
      *parg1 = info.min_gain_iso;
      *parg2 = info.gain_step * 16;  // convert from 64 to 1024 base
      *parg3 = info.gain_type;
    } break;
    case CMD_SENSOR_GET_MIN_SHUTTER_BY_SCENARIO: {
      struct mtk_min_shutter_by_scenario info;
      info.scenario_id = *parg1;
      ret = ::ioctl(fd, VIDIOC_MTK_G_MIN_SHUTTER_BY_SCENARIO, &info);
      *parg2 = info.min_shutter;
      if (parg3)
          *parg3 = info.shutter_step;
    } break;
    case CMD_SENSOR_GET_DIG_GAIN_RANGE_BY_SCENARIO: {
      struct mtk_gain_range_by_scenario info;
      info.scenario_id = *parg1;
      info.min_gain =
      info.max_gain = 0;
      ret = ::ioctl(fd, VIDIOC_MTK_G_DIG_GAIN_RANGE_BY_SCENARIO, &info);
      *parg2 = info.min_gain;
      *parg3 = info.max_gain;
    } break;
    case CMD_SENSOR_GET_DIG_GAIN_STEP: {
      *parg1 = 0;
      ret = ::ioctl(fd, VIDIOC_MTK_G_DIG_GAIN_STEP, parg1);
    } break;

    case CMD_SENSOR_GET_ANA_GAIN_TABLE: {
      struct mtk_ana_gain_table info;
      info.size = *parg1;  // size of buff in Byte
      info.p_buf = reinterpret_cast<__u32*>((*parg2Addr));
      if (info.size && info.p_buf) {
        ret = ::ioctl(fd, VIDIOC_MTK_G_ANA_GAIN_TABLE, &info);
      } else {
        ret = ::ioctl(fd, VIDIOC_MTK_G_ANA_GAIN_TABLE_SIZE, &info);
        *parg1 = info.size;
      }
    } break;
    case CMD_SENSOR_GET_STAGGER_MAX_EXP_TIME: {
      struct mtk_stagger_max_exp_time info;
      info.scenario_id = *parg1;
      info.exposure = *parg2;
      ret = sensor_ctrl_g_stagger_max_exp_time(fd, &info);
      *parg3 = info.max_exp_time;
    } break;
    case CMD_SENSOR_GET_MAX_EXP_LINE_BY_SCENARIO: {
      struct mtk_max_exp_line info;

      info.scenario_id = *parg1;
      info.exposure = *parg2;
      ret = sensor_ctrl_g_max_exp_line(fd, &info);
      *parg3 = info.max_exp_line;
    } break;
    case CMD_SENSOR_GET_SEAMLESS_SCENARIOS: {
      std::vector<uint32_t> *p_scenario = (std::vector<uint32_t> *)parg2;

      // Get from preload
      if ((MUINT32)(*parg1) < m_scenario_info.size()) {
        *p_scenario = m_scenario_info.at((MUINT32)(*parg1))
                        .target_seamless_scenario;
        if (parg3)
          *parg3 = m_scenario_info.at((MUINT32)(*parg1)).target_seamless_count;
      }
    } break;
    case CMD_SENSOR_GET_EXPOSURE_MARGIN_BY_SCENARIO: {
      struct mtk_exp_margin info;
      __u32 scenario = *parg1;
      __u64 linetimeInNs = 0;
      __u32 llp = get_llp_fll(fd, scenario) & 0xFFFF;
      __u64 pclk = get_pclk(fd, scenario);

      linetimeInNs = get_linetime(llp, pclk);

      info.scenario_id = scenario;
      ret = sensor_ctrl_g_exposure_margin(fd, &info);
      *parg2 = (__u32)(info.margin * linetimeInNs / 1000);
    } break;
    case CMD_SENSOR_GET_CUSTOM_READOUT_BY_SCENARIO: {
      struct mtk_sensor_value info;
      info.scenario_id = *parg1;
      ret = ::ioctl(fd, VIDIOC_MTK_G_CUSTOM_READOUT_BY_SCENARIO, &info);
      *parg2 = info.value;
    } break;
    // Get Sensor outputformat
    case CMD_SENSOR_GET_OUTPUT_FORMAT_BY_SCENARIO: {
      struct mtk_sensor_value info;
      info.scenario_id = *parg1;
      ret = ::ioctl(fd, VIDIOC_MTK_G_OUTPUT_FORMAT_BY_SCENARIO, &info);
      *parg2 = info.value;
    } break;
    case CMD_SENSOR_GET_DO_NOT_POWER_ON:
      ret = sensor_ctrl_g_do_not_power_on(m_fd, reinterpret_cast<int*>(parg1));
      break;
    case CMD_SENSOR_GET_DCG_RATIO_GROUP_BY_SCENARIO: {
      struct mtk_dcg_ratio_group_by_scenario info;
      info.scenario_id = *parg1;
      info.dcg_ratio_group = reinterpret_cast<uint32_t*>(parg2);
      ret = ::ioctl(m_fd, VIDIOC_MTK_G_DCG_RATIO_GROUP_BY_SCENARIO, &info);
    } break;
    default:
      LOG_ERR("[sendCommand]Command ID = %d is undefined\n", cmd);
      err = SENSOR_UNKNOWN_ERROR;
  }
  {
    // std::lock_guard _l(mLock);
    if (cmdBeforePowerOn && fd >= 0) {
      // if (debug_log_predefined)
      //   LOG_MSG("before close fd(%d),cmd(%d)\n", fd, cmd);
      if (::close(fd))
        LOG_MSG("close fd(%d) failed\n", fd);
      fd = -1;
      // if (debug_log_predefined)
      //   LOG_MSG("after close fd(%d)\n", fd);
    }
  }
  if (ret) {
    LOG_ERR("[sendCommand] cmd(%d),ret(%d)\n", cmd, ret);
    return SENSOR_UNKNOWN_ERROR;
  }
  return err;
}

/*******************************************************************************
 *
 ********************************************************************************/
MUINT32
ImgSensorDrv::getID() {
  if (m_pSensorInfo)
    return m_pSensorInfo->drv_info.id;
  return 0;
}

/*******************************************************************************
 * Get dts index id
 ********************************************************************************/
MUINT32
ImgSensorDrv::getDtsIdx() {
  if (m_pSensorInfo)
    return m_pSensorInfo->drv_info.dts_idx;
  return 0;
}

/*******************************************************************************
 *
 ********************************************************************************/
MUINT8* ImgSensorDrv::getName() {
  if (m_pSensorInfo)
    return const_cast<MUINT8*>(
      reinterpret_cast<const MUINT8*>(m_pSensorInfo->drv_info.name));
  return NULL;
}

/*******************************************************************************
 *
 ********************************************************************************/
IMAGE_SENSOR_TYPE
ImgSensorDrv::getType() {
  ACDK_SENSOR_INFO_STRUCT& info = m_drvInfo.info;
  return ImgSensorDrv::getType_by_Scenario(info.SensorOutputDataFormat);
}

/*******************************************************************************
 *
 ********************************************************************************/
IMAGE_SENSOR_TYPE
ImgSensorDrv::getType_by_Scenario(
  ACDK_SENSOR_OUTPUT_DATA_FORMAT_ENUM sensor_output_format) {
  LOG_MSG("[getType_by_Scenario] SensorOutputDataFormat[%u]\n",
    sensor_output_format);

  if (sensor_output_format <= SENSOR_OUTPUT_FORMAT_RAW_R) {
    return IMAGE_SENSOR_TYPE_RAW;
  } else if (sensor_output_format >= SENSOR_OUTPUT_FORMAT_RAW8_B &&
             sensor_output_format <= SENSOR_OUTPUT_FORMAT_RAW8_R) {
    return IMAGE_SENSOR_TYPE_RAW8;
  } else if (sensor_output_format >= SENSOR_OUTPUT_FORMAT_UYVY &&
             sensor_output_format <= SENSOR_OUTPUT_FORMAT_YVYU) {
    return IMAGE_SENSOR_TYPE_YUV;
  } else if (sensor_output_format >= SENSOR_OUTPUT_FORMAT_CbYCrY &&
             sensor_output_format <= SENSOR_OUTPUT_FORMAT_YCrYCb) {
    return IMAGE_SENSOR_TYPE_YCBCR;
  } else if (sensor_output_format >= SENSOR_OUTPUT_FORMAT_RAW_RWB_B &&
             sensor_output_format <= SENSOR_OUTPUT_FORMAT_RAW_RWB_R) {
    return IMAGE_SENSOR_TYPE_RAW;
  } else if (sensor_output_format >= SENSOR_OUTPUT_FORMAT_RAW_4CELL_B &&
             sensor_output_format <= SENSOR_OUTPUT_FORMAT_RAW_4CELL_R) {
    return IMAGE_SENSOR_TYPE_RAW;
  } else if (sensor_output_format >=
                 SENSOR_OUTPUT_FORMAT_RAW_4CELL_HW_BAYER_B &&
             sensor_output_format <=
                 SENSOR_OUTPUT_FORMAT_RAW_4CELL_HW_BAYER_R) {
    return IMAGE_SENSOR_TYPE_RAW;

  } else if (sensor_output_format >=
                 SENSOR_OUTPUT_FORMAT_RAW_4CELL_BAYER_B &&
             sensor_output_format <=
                 SENSOR_OUTPUT_FORMAT_RAW_4CELL_BAYER_R) {
    return IMAGE_SENSOR_TYPE_RAW;
  } else if (sensor_output_format == SENSOR_OUTPUT_FORMAT_RAW_MONO) {
    return IMAGE_SENSOR_TYPE_RAW;
  } else if (sensor_output_format >= SENSOR_OUTPUT_FORMAT_RAW12_B &&
      sensor_output_format <= SENSOR_OUTPUT_FORMAT_RAW12_R) {
    return IMAGE_SENSOR_TYPE_RAW12;
  } else if (sensor_output_format >= SENSOR_OUTPUT_FORMAT_RAW14_B &&
      sensor_output_format <= SENSOR_OUTPUT_FORMAT_RAW14_R) {
    return IMAGE_SENSOR_TYPE_RAW14;
  } else if (sensor_output_format ==
                 SENSOR_OUTPUT_FORMAT_SENSING_MODE_RAW_MONO ||
             sensor_output_format ==
                 SENSOR_OUTPUT_FORMAT_VIEWING_MODE_RAW_MONO) {
    return IMAGE_SENSOR_TYPE_RAW8;
  } else if (sensor_output_format == SENSOR_OUTPUT_FORMAT_RAW_IR) {
    return IMAGE_SENSOR_TYPE_RAW;
  } else if (sensor_output_format == SENSOR_OUTPUT_FORMAT_RAW12_TOF) {
    return IMAGE_SENSOR_TYPE_RAW12;
  } else if (sensor_output_format == SENSOR_OUTPUT_FORMAT_NV12 ||
             sensor_output_format == SENSOR_OUTPUT_FORMAT_NV21) {
    return IMAGE_SENSOR_TYPE_RAW8;  // customized nv12 (raw8 in actual)
  } else if (sensor_output_format == SENSOR_OUTPUT_FORMAT_YUV_P010 ||
             sensor_output_format == SENSOR_OUTPUT_FORMAT_YVU_P010) {
    return IMAGE_SENSOR_TYPE_RAW;  // customized p010 (raw10 in actual)
  } else {
    return IMAGE_SENSOR_TYPE_UNKNOWN;
  }

  return IMAGE_SENSOR_TYPE_UNKNOWN;
}

/*******************************************************************************
 *
 ********************************************************************************/
MINT32
ImgSensorDrv::open() {
  if (m_fd < 0) {
    LOG_ERR("m_fd fail, open must be called after init");
    return -1;
  }

  return sensor_ctrl_s_sensor_power(m_fd, 1);
}

/*******************************************************************************
 *
 ********************************************************************************/
MINT32
ImgSensorDrv::close() {
  if (m_fd < 0) {
    LOG_ERR("m_fd fail, close must be called after init");
    return -1;
  }

  return sensor_ctrl_s_sensor_power(m_fd, 0);
}

/*******************************************************************************
 *
 ********************************************************************************/
MBOOL
ImgSensorDrv::initSetting() {
  if (m_fd < 0) {
    LOG_ERR("m_fd fail, initSetting must be called after init");
    return MFALSE;
  }

  return (sensor_ctrl_s_sensor_init(m_fd) == 0);
}

/*******************************************************************************
 *
 ********************************************************************************/
MBOOL
ImgSensorDrv::switchAovMclk_Ulposc(IMGSENSOR_SENSOR_IDX sensorIdx) {
  int ret = 0;
  int debug_log_predefined = sensor_ctrl_g_debug_log_more();
  int fd = -1;

  LOG_MSG("[switchAovMclk_Ulposc] imgsensor_drv");
  std::lock_guard _l(mLock);

  m_sensorIdx = sensorIdx;

  m_pSensorInfo = sensor_entity_get_info_by_idx(m_sensorIdx);
  if (!m_pSensorInfo)
    return SENSOR_INVALID_DRIVER;

  fd = ::open(m_pSensorInfo->devpath, O_RDWR);
  if (fd < 0) {
    LOG_ERR("fd(%d)(fail)\n", fd);
    return MFALSE;
  }

  ret = sensor_ctrl_s_aov_sensor_mclk_ulposc(fd, 1);

  if (fd >= 0) {
    if (::close(fd))
      LOG_MSG("fd(%d) close failed\n", fd);
    fd = -1;
    if (debug_log_predefined)
      LOG_MSG("fd(%d)\n", fd);
  }

  return ret;
}

MBOOL
ImgSensorDrv::switchAovMclk_Normal(IMGSENSOR_SENSOR_IDX sensorIdx) {
  int ret = 0;
  int debug_log_predefined = sensor_ctrl_g_debug_log_more();
  int fd = -1;

  LOG_MSG("[switchAovMclk_Normal] imgsensor_drv");
  std::lock_guard _l(mLock);

  m_sensorIdx = sensorIdx;

  m_pSensorInfo = sensor_entity_get_info_by_idx(m_sensorIdx);
  if (!m_pSensorInfo)
    return SENSOR_INVALID_DRIVER;

  fd = ::open(m_pSensorInfo->devpath, O_RDWR);
  if (fd < 0) {
    LOG_ERR("fd(%d)(fail)\n", fd);
    return MFALSE;
  }

  ret = sensor_ctrl_s_aov_sensor_mclk_ulposc(fd, 0);

  if (fd >= 0) {
    if (::close(fd))
      LOG_MSG("fd(%d) close failed\n", fd);
    fd = -1;
    if (debug_log_predefined)
      LOG_MSG("fd(%d)\n", fd);
  }

  return ret;
}

/*******************************************************************************
 *
 ********************************************************************************/
MINT32
ImgSensorDrv::preloadSensorModeInfo(MUINT32 maxModeNum) {
  int ret = 0;

  if (!m_scenario_info.empty()) {
    LOG_MSG("[%s] already preloaded\n", __func__);
    return ret;
  }

  LOG_MSG("[%s] start preload sensor mode info\n", __func__);

  m_scenario_info.clear();

  for (int scenario = 0; scenario < maxModeNum; scenario++) {
    struct SensorScenarioInfo sensor_info;

    // hdr info
    {
      struct mtk_cap info;
      info.scenario_id = scenario;
      ret = ::ioctl(m_fd, VIDIOC_MTK_G_HDR_CAP, &info);
      sensor_info.hdr_cap = info.cap;
    }

    // rgbw info
    {
      struct mtk_cap info;
      info.scenario_id = scenario;
      ret = ::ioctl(m_fd, VIDIOC_MTK_G_RGBW_OUTPUT_MODE, &info);
      sensor_info.rgbw_out_mode = info.cap;
    }

    // winsize info
    {
      struct mtk_crop_by_scenario info;
      info.scenario_id = scenario;
      info.p_winsize = (struct SENSOR_WINSIZE_INFO_STRUCT*)
                         &sensor_info.winsize_info;
      ret = ::ioctl(m_fd, VIDIOC_MTK_G_CROP_BY_SCENARIO, &info);
    }

    // llp and fll info
    {
      sensor_info.llp_fll = get_llp_fll(m_fd, scenario);
    }

    // pclk info
    {
      sensor_info.pclk = get_pclk(m_fd, scenario);
    }

    // fps info
    {
      struct mtk_fps_by_scenario info;
      info.scenario_id = scenario;
      ret = ::ioctl(m_fd, VIDIOC_MTK_G_DEF_FPS_BY_SCENARIO, &info);
      sensor_info.fps = info.fps;
    }

    // seamless scenarios
    {
      struct mtk_seamless_target_scenarios info;
      __u32 targets[SENSOR_SCENARIO_ID_MAX];

      info.scenario_id = scenario;
      info.target_scenario_ids = targets;

      ret = ioctl(m_fd, VIDIOC_MTK_G_SEAMLESS_SCENARIO, &info);
      info.count = 0;
      for (int i = 0;
           i < SENSOR_SCENARIO_ID_MAX &&
           targets[i] != SENSOR_SCENARIO_ID_NONE;
           ++i) {
        sensor_info.target_seamless_scenario.push_back(targets[i]);
        if (targets[i] != 0xff)
          info.count++;
      }
      sensor_info.target_seamless_count = info.count;
    }

    // start of exposure
    {
      ret = ::ioctl(m_fd, VIDIOC_MTK_G_OFFSET_TO_START_OF_EXPOSURE,
              &sensor_info.start_exp_offset);
#if IS_K6989V1_64_TEE_CTS_SUPPORT
      // project customized define
      sensor_info.start_exp_offset += 1000000;
      LOG_MSG("start_exp_offset +1 ms\n");
#endif
      LOG_MSG("start_exp_offset = %u ns\n", sensor_info.start_exp_offset);
    }

    m_scenario_info.push_back(sensor_info);
  }

  return ret;
}

/*******************************************************************************
 *
 ********************************************************************************/
MINT32
ImgSensorDrv::getInfo() {
  int ret;
  struct mtk_feature_info info;
  struct ACDK_SENSOR_CONFIG_STRUCT config;
  struct v4l2_subdev_mbus_code_enum mbus_code_enum;

  info.scenario_id = 0;
  info.p_info = &m_drvInfo.info;
  info.p_config = &config;
  info.p_resolution = &m_drvInfo.resolutionInfo;

  ret = ::ioctl(m_fd, VIDIOC_MTK_G_FEATURE_INFO, &info);
  if (ret) {
    LOG_ERR("[getinfo2]err-ctrlcode (%s) \n", strerror(errno));
    free(info.p_config);
    return -errno;
  }

  for (int i = SENSOR_SCENARIO_ID_MIN;
        i < SENSOR_SCENARIO_ID_MAX; i++) {
        LOG_MSG("%s %d m_fd %d w=0x%x,h=0x%x\n",
            _scenario_names[i],
            i,
            m_fd,
            m_drvInfo.resolutionInfo.SensorWidth[i],
            m_drvInfo.resolutionInfo.SensorHeight[i]);
  }

  ::memset(&mbus_code_enum, 0, sizeof(mbus_code_enum));
  mbus_code_enum.which = V4L2_SUBDEV_FORMAT_ACTIVE;
  mbus_code_enum.pad = 0;
  mbus_code_enum.index = 0;

  ret = ::ioctl(m_fd, VIDIOC_SUBDEV_ENUM_MBUS_CODE, &mbus_code_enum);
  if (ret)
    LOG_ERR("failed to get mbus_code (%s) \n", strerror(errno));

  m_mbus_code = mbus_code_enum.code;

  // preload sensor mode info
  preloadSensorModeInfo(info.p_info->SensorModeNum);

  return SENSOR_NO_ERROR;
}

/*******************************************************************************
 *
 ********************************************************************************/
SENSORDRV_INFO_STRUCT* ImgSensorDrv::getDrvInfo() {
  return &m_drvInfo;
}

/*******************************************************************************
 *
 ********************************************************************************/
MINT32
ImgSensorDrv::featureControl(ACDK_SENSOR_FEATURE_ENUM FeatureId,
                             MUINT8* pFeaturePara,
                             MUINT32 featureParaLen) {
  LOG_ERR("%s %d is not supported\n", __func__, FeatureId);
  return SENSOR_NO_ERROR;
}
