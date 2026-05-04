/********************************************************************************************
 *     LEGAL DISCLAIMER
 *     Copyright [2020] <MediaTek>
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
#ifndef AAA_LSC_MGR_INCLUDE_LSCMGRCOMMONSTRUCT_H_
#define AAA_LSC_MGR_INCLUDE_LSCMGRCOMMONSTRUCT_H_

#include <lsc/ILscTable.h>

#include <Local.h>
#include <aaa_types.h>
#include <camera_custom_nvram.h>
#include <isp_tuning.h>
#include <public/aaa_hal_common.h>

#include <isp_tuning_cam_info.h>  // db mapping info
#include <mtkcam-interfaces/utils/ndd/INdd.h>

#include <camsys/mtk_cam_metabuf.h>

#include <mtkcam-core/aaa/lsc_mgr/lsc_util/SensorInfoUtil.h>
#include <mtkcam-interfaces/hw/mem/cam_cal_drv.h>

#include <memory>
#include <string>
#include <vector>

/**
 * Struct to init LscMgr
 */
typedef struct {
  const CAM_CAL_LSC_DATA_STRUCT& CalData; /**< LSC data in EEPROM */
  const std::unique_ptr<CAM_CAL_LSC_DATA_STRUCT>& CalData_16_9;
  /** Sensor related infomation */
  const GET_SENSOR_RESOLUTION_OUTPUT_T& sensorResolution;
  /** Shading transform config for each sensor mode */
  const ILscTable::TransformCfg_T(&transformCfg)[SENSOR_SCENARIO_ID_MAX];
  const uint32_t mockMode;  /**< mock mode switch */
} LSC_INIT_INFO_T;

/**
 * Struct to config LscMgr
 */
typedef struct {
  NSIspTuning::CAM_IDX_QRY_COMB_ISP7
      mapping_info;     /**< Tuning mapping information from DB */
  bool ishighFrameRate; /**< If we are in high framerate */
  bool isAovEnable;     /**< Check if AOV is enabled */
  const int32_t eisMargin;
  bool isRgbwEn;
  const uint32_t bitDepth;
} LSC_CONFIG_INFO_T;

/**
 * Struct to set perframe parameter to LscMgr
 */
typedef struct {
  SENSOR_SCENARIO_ID_ENUM seamlessSensorMode; /**< Seamless Sensor Mode */
  bool fglscOnOff;                            /**< Set lsc on or off */
  std::array<int32_t, 3> gyroValue;           /**< Gyro data */
  bool fglockLsc;                             /**< Set lsc lock or not */
  uint64_t request_id;                        /**< Current request id */
  bool fgfdEnable;                            /**< Face detection on or off */
  void* pFaces;                               /**< Face Info */
  bool fgSeamlessCap;                         /**<Seamless capture or not */
  int32_t orientation;                        /**<sensor orientation */
} LSC_PARAM_INFO_T;

/**
 * Struct to set fast transform information to LscMgr
 */
typedef struct {
  SENSOR_SCENARIO_ID_ENUM newSensorMode; /**< New sensor mode */
} LSC_FASTTRANSFORM_INFO_T;

/*
 * Enum to know current calculation status
 */
typedef enum {
  E_TSF_CMD_IDLE = 0, /**< IDLE status, will not happened */
  E_TSF_CMD_NORMAL,   /**< NORMAL status, for preview usage */
  E_TSF_CMD_HQC,      /**< HQC status, for HQC capture usage */
} E_TSF_CMD_T;

/**
 * Struct of 3A information to calculate lsc algorithm
 */
typedef struct TSF_3A_INFO {
  uint32_t m_u4CCT;                  /**< color temperature */
  int32_t m_i4LV;                    /**< light value */
  int32_t m_RGAIN;                   /**< AWB R channel gain value */
  int32_t m_GGAIN;                   /**< AWB G channel gain value */
  int32_t m_BGAIN;                   /**< AWB B channel gain value */
  bool m_FLASH_ON;                   /**< Is flash on or off */
  uint32_t m_FlashType;              /**< Flash type */
  uint32_t m_FlashState;             /**< Flash state */
  uint32_t m_BufFlashState;          /**< Stt buffer flash state */
  int32_t m_ISO;                     /**< ISO value */
  int64_t m_Shutter;                 /**< Shutter value */
  int32_t m_Ae_Y;                    /**< AE target value */
  uint32_t m_u4LuxValue_x10000;      /**< Lux value */
  int32_t m_isAeStable;              /**< If AE is stable or not */
  int32_t m_isAeLock;                /**< If AE is lock or not */
  int32_t m_isAwbLock;               /**< If AWB is lock or not*/
  int32_t m_FocusMacro;              /**< Focus macro position */
  int32_t m_FocusInf;                /**< Focus infinite position */
  int32_t m_ZoomMacro;               /**< Focus zoom macro position */
  int32_t m_ZoomInf;                 /**< Focus zoom infinite position */
  int32_t m_CurFocusPos;             /**< Current focus position */
  int32_t m_CurZoomPos;              /**< Current zoom focus position */
  uint32_t m_Rto;                    /**< Current shading ratio */
  std::array<int32_t, 3> m_GyroData; /**< Gyro data */

  int32_t m_orient;

  TSF_3A_INFO()
      : m_u4CCT(5000),
        m_i4LV(1000),
        m_RGAIN(512),
        m_GGAIN(512),
        m_BGAIN(512),
        m_FLASH_ON(0),
        m_FlashType(0),
        m_FlashState(0),
        m_BufFlashState(0),
        m_ISO(100),
        m_Shutter(30000000),
        m_Ae_Y(10000),
        m_u4LuxValue_x10000(0),
        m_isAeStable(1),
        m_isAeLock(0),
        m_isAwbLock(0),
        m_FocusMacro(1023),
        m_FocusInf(0),
        m_ZoomMacro(1023),
        m_ZoomInf(0),
        m_CurFocusPos(0),
        m_CurZoomPos(0),
        m_Rto(32),
        m_GyroData{},
        m_orient(0) {}
} TSF_3A_INFO;

struct OutTsfso {
  uint8_t* ptr = nullptr;
  uint32_t size = 0;
};
/**
 * Struct of information to calculate lsc algorithm
 */
typedef struct {
  E_TSF_CMD_T eCmd;                     /**< Current calculation status */
  uint64_t u4FrmId;                     /**< Frame id */
  TSF_3A_INFO rTsf3AInfo;               /**< 3A information for calculation */
  // mtk_cam_uapi_tsf_stats tsf_stats;     /**< TSFSO  stt buffer*/
  mutable OutTsfso out_tsfso_r1;        /**< Output for TSFSO_R1 stt buffer*/
  mutable OutTsfso out_tsfso_r2;        /**< Output for TSFSO_R2 stt buffer*/
  const mtk_cam_uapi_meta_raw_stats_0* stt_buf = nullptr;
  mutable NSCam::TuningUtils::NddData ndd_data; /**< NDD data information*/
  mutable NSCam::TuningUtils::eCategory ndd_category; /**< NDD category*/
  NSIspTuning::CAM_IDX_QRY_COMB_ISP7
      mapping_info; /**< Tuning mapping information from DB */
  std::shared_ptr<std::vector<double>> oisPositionX; /**< OIS position X */
  std::shared_ptr<std::vector<double>> oisPositionY; /**< OIS position Y */
  uint64_t driver_frame_id;
  int32_t eisMargin;
  bool log_en = false;
  bool is_sw_tsfs = false;
} TSF_INPUT_INFO_T;

/**
 * SLK register configuration structure
 */
typedef struct {
  uint32_t i4CenterX; /**< SLK register: center X value */
  uint32_t i4CenterY; /**< SLK register: center Y value */
  uint32_t i4R0;      /**< SLK register: R0 value */
  uint32_t i4R1;      /**< SLK register: R1 value */
  uint32_t i4R2;      /**< SLK register: R2 value */
  uint32_t i4Gain0;   /**< SLK register: Gain0 value */
  uint32_t i4Gain1;   /**< SLK register: Gain1 value */
  uint32_t i4Gain2;   /**< SLK register: Gain2 value */
  uint32_t i4Gain3;   /**< SLK register: Gain3 value */
  uint32_t i4Gain4;   /**< SLK register: Gain4 value */
  uint32_t i4SetZero; /**< SLK register: Set Zero value */
} SL2_CFG_T;

/**
 * LscTuningProvider Init backup info
 */
typedef struct {
  bool isValid;
  CAM_CAL_LSC_DATA_STRUCT calData;
  std::unique_ptr<CAM_CAL_LSC_DATA_STRUCT> calData_16_9;
  SensorCropInfo_T sensorCropWin[SENSOR_SCENARIO_ID_MAX];
  uint32_t fullSensorMode;
  uint32_t numSensorModes;
  uint32_t rawFmtType;
  ILscTable::TransformCfg_T transformCfg[SENSOR_SCENARIO_ID_MAX];
} LscTuningProviderInitInfo_T;

/**
 * Struct to calculate one shot TSF
 */
typedef struct {
  NSIspTuning::CAM_IDX_QRY_COMB_ISP7
      mapping_info;     /**< Tuning mapping information from DB */
  const uint32_t bitDepth;              /**< bit depth info*/
  bool fgfdEnable;                      /**< Face detection on or off */
  uint32_t m_faceNum;                   /**< Face number */
  void* pfaces;                         /**< Face area */
  int32_t m_faceRect[15][4];              /**< Face area */
  mutable OutTsfso out_tsfso_r1;        /**< Output for TSFSO_R1 stt buffer*/
  mutable OutTsfso out_tsfso_r2;        /**< Output for TSFSO_R2 stt buffer*/
  TSF_3A_INFO rTsf3AInfo;               /**< 3A information for calculation */
} LSC_ONESHOT_INFO_T;

#endif  // AAA_LSC_MGR_INCLUDE_LSCMGRCOMMONSTRUCT_H_
