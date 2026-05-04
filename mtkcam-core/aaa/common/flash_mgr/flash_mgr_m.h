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
 * MediaTek Inc. (C) 2010. All rights reserved.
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

#ifndef AAA_COMMON_FLASH_MGR_FLASH_MGR_M_H_
#define AAA_COMMON_FLASH_MGR_FLASH_MGR_M_H_

/* camera headers */
#include <FlashAlg.h>
#include <dbg_flash_param.h>
#include <flash_awb_param.h>  // needed by FlashAlg.h
#include <flash_mgr.h>
#include <flash_param.h>  // needed by FlashAlg.h
#include <flash_db_general_type.h>

#include <vector>
#include <mutex>
#include <deque>

#define FLASH_STATE_STACK_NUM 3

/** flash error return */
typedef enum {
  FL_ERR_FlashModeNotSupport = -100,
  FL_ERR_AFLampModeNotSupport = -100,
  FL_ERR_SetLevelFail = -101,
} FlashMgrEnum;

typedef enum {
  FLASH_TYPE_REAR_CT_0_PART_0 = 0,
  FLASH_TYPE_REAR_CT_1_PART_0,
  FLASH_TYPE_FRONT_CT_0_PART_0,
  FLASH_TYPE_FRONT_CT_1_PART_0,
  FLASH_TYPE_REAR_CT_0_PART_1,
  FLASH_TYPE_REAR_CT_1_PART_1,
  FLASH_TYPE_FRONT_CT_0_PART_1,
  FLASH_TYPE_FRONT_CT_1_PART_1,
} FlashDeviceID;

/** flash capture */
typedef struct {
  float digRatio;  /** digial zoom ratio (from API) */
  int aeScene;     /** ae scene (from AE management) */
  int flashMode;   /** flash internal mode (from API) */
  int vBat;        /** battery voltage in mV (from power sysfs) */
  int flickerMode; /** filcker mode (from arguments of doPfOneFrame()) */
  float evComp;    /** EV compensation (from API) */
  int isBurst;     /** continue shot (from API) */

  /*
   * Defined in mtkcam/include/mtkcam-interfaces/def/Modes.h
   * enum EAppMode
   * {
   *     eAppMode_DefaultMode = 0, // Default Mode
   *     eAppMode_EngMode,         // Engineer Mode
   *     eAppMode_AtvMode,         // ATV Mode
   *     eAppMode_StereoMode,      // Stereo Mode
   *     eAppMode_VtMode,          // VT Mode
   *     eAppMode_PhotoMode,       // Photo Mode
   *     eAppMode_VideoMode,       // Video Mode
   *     eAppMode_ZsdMode,         // ZSD Mode
   *     eAppMode_FactoryMode,     // Factory Mode
   *     eAppMode_DualCam,         // Dual Zoom Mode
   * };
   */
  int hasHw;
  int inCharge;
  int isBatLow;
  int isChargerReady;
  int manualExposureTime;
  int manualSensitivity;
  int subFlashState;
  int hasPanelFlash;
  int useFlashFlow;
} FlashCapInfo;

/** flash capture reply */
typedef struct {
  int capIso;
  int capAfeGain;
  int capIspGain;
  int capExp;
  int capDuty;
  int capDutyLT;
  int dutyNum;
  int dutyNumLT;

  int pfStartTime; /** pre-flash start time(ms) */
  int pfCoolTime;
  int pfRunTime;     /** pre-flash run time(ms) */
  int pfEndTime;     /** pre-flash end time(ms) */
  int pfRunStartFrm; /** pre-flash run frame number */
  int pfRunFrms;     /** pre-flash run frame count */
  int pfApplyFrm;
  int pfFrameCycle;
  int pfIteration;

  int pfState;
  int pfPreState;

  int isMainFlash;
  int isPreFlash;
  int pfAlgoDone;
  int flashAlgoVersion;

  int errCnt;
  int err1;
  int err2;
  int err3;
  int errTime1;
  int errTime2;
  int errTime3;
} FlashCapRep;

/*Face Information for face flash algorithm*/
typedef struct {
  int x1;
  int y1;
  int x2;
  int y2;
  float weight;
} FaceInformation;

/* Pre-Flash speedup parameters */
typedef struct {
  float min;
  float max;
  float slope;
  float offset;
} ClampedLinearFunction;

typedef struct {
  int16_t distance_cm;
  ClampedLinearFunction func;
} ClampedLinearModel;

const uint8_t kModelNum = 3;
typedef struct {
  ClampedLinearModel model[kModelNum];
} PreFlashSpeedUpParameter;

typedef struct {
  bool flash_enable;
  float distance_cm;
  float current_ev;
  int16_t real_lv_x10;
  int32_t request_id;
  PreFlashSpeedUpParameter param;
} PreFlashSpeedUpInput;

typedef struct {
  float speedup_ev;
} PreFlashSpeedUpOutput;

typedef struct {
  PreFlashSpeedUpInput in_last;
  PreFlashSpeedUpInput in_flash_off;
  PreFlashSpeedUpInput in_flash_on;
} PreFlashSpeedUpDumpInfo;

/* Flash calibration frame */
#define FLASH_CALI_FRAME 13

class CaliData {
 public:
  int duty;
  int dutyLT;
  float ref;
  int exp;
  int afe;
  int isp;
  float y[FLASH_CALI_FRAME];
  float r[FLASH_CALI_FRAME];
  float g[FLASH_CALI_FRAME];
  float b[FLASH_CALI_FRAME];
  int t[FLASH_CALI_FRAME];
};

typedef std::deque<CaliData> dqCaliData;
typedef std::vector<int> vectorInt;

struct AeOut {
  int exp;
  int afe;
  int isp;
  int isEnd;
};

struct AeIn {
  int sensorDev;
  double y;
  double tar;
  double tarMax;
  double tarMin;
};

/**
 * FlashMgr: the class is mainly for handling flash.
 */
class FlashMgrM : public FlashMgr {
 public:
  /**
   * @brief Constructor
   */
  explicit FlashMgrM(int sensorDev);

  /**
   * @brief Deconstructor
   */
  ~FlashMgrM();

  /**
   * @brief Get the handle of FlashMgr with singleton pattern
   */
  static FlashMgrM* getInstance(int sensorDev);

  int32_t Init(const flash_init_info& info);
  int32_t Uninit();
  int32_t Start(const flash_start_info& info);
  int32_t Stop();  // no need

  int32_t Config(const flash_config_info& info);  // setInCharge
  int32_t LightWeightReConfig(const flash_config_info& info);
  int32_t SetParam(const flash_input_info& info);
  int32_t DoPreCalc(const flash_calc_info& info);
  int32_t DoCalc(const flash_calc_info& info);
  int32_t GetResult(std::vector<uint8_t>* const output);
  int32_t SendFlashCtrl(eFlashCtrl ctrl_enum,
                        void* ctrl_in, int size_in,
                        void* ctrl_out, int size_out);

  /************************************************************
   * Life Cycle
   ***********************************************************/

  /**
   * @brief Initialize flash.
   *
   * Triggered at enter camera.
   */
  int init(const char *db_Path);

  int cctToRgb(int32_t i4AWBCCT);
  int getPanelRgb(void);

  /**
   * @brief Uninitialize flash.
   *
   * Triggered at exit camera.
   */
  int uninit();

  /**
   * @brief Start flash.
   *
   * Triggered at config or start image sensors.
   * It means that 3A starts to preview, capture, video record.
   * In other words, it usually comes with changing sensor mode.
   */
  int start();

  /**
   * @brief Stop flash.
   *
   * Triggered at stop image sensors.
   */
  int stop();

  /************************************************************
   * Attribute
   ***********************************************************/

  /**
   * @brief is instance avalible for operation
   * @return available status
   */
  int isAvailable();

  /**
   * @brief get in charge status
   * @return get the current instance is in charge or not
   */
  int getInCharge();

  /**
   * @brief set in charge
   * @param[in] inCharge: the current instance is in charge or not
   */
  int setInCharge(int inCharge);

  /**
   * @brief get flash algo version
   * @return 2: Flash AE v2.0, 3: Flash AE v3.0
   */
  int getFlashAlgoVersion();

  /**
   * @brief Set digital zoom.
   * @param[in] digx100: digital zoom ratio * 100
   */
  int setDigZoom(int digx100);

  /**
   * @brief Set EV compensation value.
   *
   * The EV compensation value = EV index * EV step.
   *
   * @param[in] index: index of EV compensation
   * @param[in] evStep: step of EV compensation
   */
  int setEvComp(int index, float evStep);

  /**
   * @brief Set manual exposure time from metadata
   * @param[in] i8ExposureTime: Exposure time in nanoseconds
   */
  int setManualExposureTime(int64_t i8ExposureTime);

  /**
   * @brief Set manual sensitivity from metadata
   * @param[in] i4Sensitivity: Sensitivity (ISO) value
   */
  int setManualSensitivity(int32_t i4Sensitivity);

  int setMultiCapture(int multiCapture);

  int setTuningMapInfo(const flash_tuning_map_info& info);

  /**
   * @brief check if firing flash or not at capture.
   * @return 1: fire flash at capture, 0: NOT fire at capture.
   */
  int isFlashOnCapture();
  int setIsFlashOnCapture(int flashOnCapture);

  int setFlashDriverCapability(const flash_driver_capability& cap);
  int setFlashDriverInfo(const flash_driver_info& info);
  int setSensorInfo(const flash_sensor_info& info);
  int clearOutput();

  // int setAEInfo(flash_ae_update_info* pInfo);
  int setLVValue(int lv);
  int setBVTrigger(int bvTrigger);

  /************************************************************
   * Main Function
   ***********************************************************/

  /**
   * @brief Do flash pre-capture flow.
   *
   * Called by 3A at each preview frame in pre-capture state.
   */
  int doPfOneFrame(flash_exe_para* para, flash_exe_rep* rep);
  int doPfOneFrameNormal(flash_exe_para* para, flash_exe_rep* rep);

  /**
   * @brief End flash pre-capture flow.
   *
   * Called at the end of preview frame in pre-capture state.
   */
  int endPrecapture();

  /**
   * @brief set flash AE Algo Exposure input .
   *
   * Called at the end of pre-capture state.
   */
  int setAlgoExpPara(int exp, int afe, int isp, int isFlashOn);

  /**
   * @brief Get debug information.
   */
  int getDebugInfo(FLASH_DEBUG_INFO_T* p);

  /**
   * @brief set/get Panel Flash State
   */
  int setSubFlashState(int state);
  int getSubFlashState();

  /************************************************************
   * Flash calibration
   ***********************************************************/
  int flashFullCalibration(flash_exe_para* para, flash_exe_rep* rep);
  int flashFastCalibration(flash_exe_para* para, flash_exe_rep* rep);

  int dumpMainFlashAAO(const void* aao);

  void setMVHDRMode(int mode);

  /**
   * @brief Set/Get to support customized panel flash
   */
  int setSubFlashCustomization(int en);
  int getSubFlashCustomization();

  int setFDInfo(flash_face_metadata faces);

  /***********************************************************
   *High brightness flow
   **********************************************************/
  void setAeExp(int exp, int afe, int isp);

 private:
  /** pre-capture flow */
  int pfStart(flash_exe_para* in, flash_exe_rep* rep);
  void updateCapInfo(flash_exe_para* in);

  int pfRun(flash_exe_para* para, flash_exe_rep* rep);

  /**
   * @brief Check if firing flash or not.
   *
   * This function will check flash hardware, power status and flash style from
   * custom. And decide whether if run flash pre-capture algo and firing capture
   * flash or not. Called in the first step of pre-capture flow.
   *
   * @return 1: fire flash, 0: NOT fire flash.
   */
  int isNeedFiringFlash();

  /**
   * @brief Get flash project parameters.
   *
   * Flash project parameters is classified by AE scene and force flash
   *
   * @param[in] aeScene: AE scene (defined in AEPlinetable.h)
   * @param[in] isForceFlash: is force flash or not
   * @return flash project parameter
   */
  FLASH_PROJECT_PARA& getFlashProjectPara(int aeScene, int isForceFlash);

  /************************************************************
   * Algo adapter layer
   ***********************************************************/
  /**
   * 1. Set pline to algo
   *    It converts AE capture pline or strobe pline to algo pline.
   * 2. set ISO gain to algo
   */
  void hw_setCapPline(FLASH_PROJECT_PARA* pPrjPara);

  /**
   * 1. Set pline to algo
   *    It converts AE preview pline to algo pline.
   */
  void hw_setPfPline();

  /** set flash profile to algo */
  void hw_setFlashProfile();

  /**
   * 1. Set preference to algo
   * 2. Set EV compensation to algo
   * 3. Set debug data size to algo
   */
  void hw_setPreference(FLASH_PROJECT_PARA* pPrjPara);

  /**
   * 1. Update AE capture parameters
   */
  void hw_setCapExp(FlashAlgExpPara* expPara);

  /**
   * 1. Update slow sync flash AE capture parameters
   */
  void hw_setSlowSyncCapExp(SlowSyncParaOut* pParaOut);

  /**
   * 1. Update ai flash AE capture parameters
   */
  void hw_setAiFlashCapExp(FlashAlgExpPara* expPara);

  /** convert AAO footprint to algo statistic data structure */
  int hw_convertAaStt(FlashAlgStaData* staData,
                      const void* staBuf,
                      int w,
                      int h,
                      int isSE = 0);

  /************************************************************
   * AE wrapper layer
   ***********************************************************/

  /**
   * DEPRECATED.
   */
  int updateAeParams(int exp, int afe, int isp, int isCapture);

  void setAeExpSetting(ae_exposure_setting *setting, int exp,
                      int iso, int iso_base, int mode);
  bool isExpTableValid(const ae_exposure_setting_table& table);

  /************************************************************
   * Misc
   ***********************************************************/
  void gainToIso(int afe, int isp, int* iso);
  void isoToGain(int iso, int* afe, int* isp);
  void showProjectPara(FLASH_PROJECT_PARA* pp);
  int getEV(uint64_t exp_ns, int iso);

  void dumpDebugData(const void* buf,
                     int w,
                     int h,
                     int sceneCount,
                     int frameCount);
  void setDebugDataPath();

  inline void setDebugTag(FLASH_DEBUG_INFO_T* a_rFlashInfo,
                          int32_t a_i4ID,
                          int32_t a_i4Value) {
    if (a_i4ID < 0)
      return;

    a_rFlashInfo->Tag[a_i4ID].u4FieldID =
        FLASHTAG(FLASH_DEBUG_FLASH_MODULE_ID, a_i4ID, 0);
    a_rFlashInfo->Tag[a_i4ID].u4FieldValue = a_i4Value;
  }

  void addErr(int err);

  /***********************************************************
   *Manual flash flow
   **********************************************************/
  bool isManualFlashFlow();
  bool isShutterPriorityMode();
  bool isISOPriorityMode();
  void switchManualExposureSetting(int* exp,
                                   int* iso,
                                   const int mExp,
                                   const int mIso);

  /***********************************************************
   * Get face information
   **********************************************************/
  void getFaceInformation(flash_face_metadata* pFaces);
  void setFaceFlashAlgoInformation(FlashAlgFacePos* pFaceInfo);
  void faceInfoSort();
  void coordinateConverter();

  /************************************************************
   * Flash-AE decider
   ***********************************************************/
  bool isEisStable();
  bool isAcceGyroStable();
  bool isLowReflectance();
  bool isLowConfidence();
  bool isWellControl();
  void searchPlineIndex(strEvSetting* a_rEvSettingInput,
                        strEvSetting* a_rEvSettingOutput,
                        int i4DeltaBv);
  void CalculateEtGainMainFlash();
  void CWVControl();
  void EtGainTrans4();
  void decideMainFlashEng();
  void dumpDeciderInfo();
  int refineFlashAEResult();
  void getAIFlashResult(FlashAlgFacePos* pFaceInfo);
  void allocFlashOnAAOBuffer();
  void freeFlashOnAAOBuffer();
  void setFlashOnAAOBuffer(const void *buf);
  void* getFlashOnAAOBuffer();
  void setAAOHistogramData(const void *buf);

  /************************************************************
   * Precapture speed-up
   ***********************************************************/
  void getPreFlashSpeedUpParameter(PreFlashSpeedUpParameter& param);
  void calculatePreFlashSpeedUpEv(const PreFlashSpeedUpInput in,
                                  PreFlashSpeedUpOutput& out);
  void dumpPreFlashSpeedUpInfo();

  /************************************************************
   * Flash AWB
   ***********************************************************/
  void calculateFlashAwb();
  void calculateAiFlashAwb();
  void resetFlashAwb();

  /************************************************************
   * Flash cct
   ***********************************************************/
  int adjExp(int* exp, int* afe, int* isp, double m = 1);
  int setExp(int sensorDev, int exp, int afe, int isp);
  void doAeInit();
  int doAe(AeIn* in, AeOut* out);

  int dumpExp(const char* fname, int exp, int afe, int isp);
  int dumpFlashAe(const char* fname,
                FlashCalibrationData flashCalibrationData,
                int len,
                int div = FLASH_CUSTOM_MAX_DUTY_NUM_HT);
  int dumpFlashAwb(const char* fname,
                 FlashCalibrationData flashCalibrationData,
                 int len,
                 int isDual,
                 int dutyNum,
                 int dutyNumLt);
  int dumpDequeCaliData(const char* fname,
                      const dqCaliData& caliData1,
                      const dqCaliData& caliData2,
                      const dqCaliData& caliData3,
                      int driverFault);

  int dumpCalibrationResult(const char* fname, int calResult);
  int checkGain(int mFacingSensor, int dutyNum, int dutyNumLt, int mSensorIdx,
              FlashCalibrationData claibrationDataDefault);

 private:
  mutable std::mutex mLock;
  int mSensorDev;
  int mSensorIdx;
  int mFacingSensor;

  /** preview */
  int mFlashStateStack[FLASH_STATE_STACK_NUM];

  /** pre-capture */
  int mPfFrameCount; /** frame number of each pre-flash */
  int mPfPolicy;     /** pre-flash flow policy*/
  FlashAlgExpPara mAlgoExpPara;
  FlashAlgAAOHistogram mAlgoAAOHistogram;

  /** capture */
  FlashCapInfo mCapInfo;
  FlashCapRep mCapRep;

  /** debug */
  int mDebugSceneCnt;

  int mPropFlashMfOn;
  int mPropFlashMfDuty;
  int mPropFlashMfDutyLt;

  int mMainFlashAAOCnt;
  int mCalibrationAAOCnt;

  /** Face Information */
  FaceInformation mFaceInfo[FLASH_FACE_MAX_NUM];
  /*First element is face number and following position
    order is left, top, right, bottom.*/
  int mConvertedFacesPos[4 * FLASH_FACE_MAX_NUM + 1];
  int mFaceNumber;
  int mWidth;
  int mHeight;

  /** sensor information **/
  unsigned int mSensorMode;
  unsigned int mSensorLineLength;
  unsigned int mSensorLineTime;
  unsigned int mSensorFineIntegLine;
  unsigned int mSensorPixelClk;
  float mSensorFno;

  static int mSpMode;

  /** Flash-AE decider */
  int mIsLowRef;
  // strAEOutput m_strTorchAEOutput;
  int32_t mDeltaBV;
  bool mAEStable;
  int m_i4EngPreflash;
  int m_i4EngMainflash;
  strEvSetting m_strEtGainNormal;
  strEvSetting m_strEtGainTorchAE;
  strEvSetting m_strEtGainMainFlash;
  int m_IsMvHDREnable;

  /** duty */
  int mDutyNum;
  int mDutyNumLT;

  /** gain base*/
  int mIspGainBase;
  int mAfeGainBase;

  /**panel rgb**/
  int m_i4Panel_rgb;
  // ISP6.0 AAO parsing
  int mLinearOutputEn;

  int mSubFlashCustomization;

  flash_driver_capability mDriverCap;
  flash_driver_info mDriverInfo;
  flash_sensor_info mSensorInfo;
  flash_driver_setting mDriverSetting;
  flash_driver_setting mAiFlashSetting;
  flash_exe_rep mExeRep;
  flash_ae_setting mAeSetting;
  flash_sensor_setting mSensorSetting;
  flash_mdla_info mMdlaInfo;
  flash_cali_info mCaliInfo;
  flash_awb_setting mAwbSetting;
  flash_tg_setting mTgSetting;
  flash_config_info mConfigInfo;
  flash_ParamMapKey mMapInfo;
  flash_duty_setting mDutySetting[FLASH_SCENARIO_NUM];

  uint32_t mDevMaxGain;
  uint32_t mDevMiniIso;
  strAETable mCapAEPlineTable;
  ae_pline_anchor_table m_rCurrentPreviewPlineTable;
  FLASH_DEBUG_INFO_T mExifInfo;
  int mIsAiFlashOn;

  uint32_t mAAOYWidth;
  uint32_t mAAOYHeight;
  uint32_t mAAOYResizeWidth;
  uint32_t mAAOYResizeHeight;
  int mLVValue;
  int mStrobeBVTrigger;
  int32_t mStrobeBVTriggerThreshold;
  int mFlashOnExp;
  int mFlashOnAfe;
  int mFlashOnIsp;
  int mIsoBase;
  int mFlashOffExp;
  int mFlashOffAfe;
  int mFlashOffIsp;
  int mFlashOffIsoBase;
  PreFlashSpeedUpParameter mPreFlashSpeedUpParam;
  PreFlashSpeedUpDumpInfo mSpeedUpDumpInfo;

  flash_awb_gain_t mPreFlashOnGain;
  flash_awb_gain_t mPreFlashOffGain;
  int mAiFlashDuty;
  uint32_t mFlashAwbWeight;
  uint32_t mAiFlashAwbWeight;
  int mResetFlashAwb;

  int mDumpFlashDuty;
  uint32_t mDumpFlashAwbWeight;
  flash_awb_gain_t mDumpPreFlashOnGain;
  flash_awb_gain_t mDumpPreFlashOffGain;
  flash_awb_gain_t mDumpResultFlashGain;

  int mPreFlash;

  flash_util_ptr m_util_list;
};

#endif  // AAA_COMMON_FLASH_MGR_FLASH_MGR_M_H_
