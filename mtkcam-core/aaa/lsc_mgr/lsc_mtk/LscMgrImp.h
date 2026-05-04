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
#ifndef AAA_LSC_MGR_LSC_MTK_LSCMGRIMP_H_
#define AAA_LSC_MGR_LSC_MTK_LSCMGRIMP_H_

#include <ILscTbl.h>
#include <ILscTsf.h>
#include <LscTuningProvider.h>
#include <ShadingTblTransform.h>
#include <camera_custom_nvram.h>
#include <mtkcam-core/aaa/lsc_mgr/lsc_mtk/LscDataPool.h>

#include <list>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include <ILscMgr.h>

class LscMgrImp : public ILscMgr {
 public:
  static ILscMgr* createInstance(uint32_t const sensor_idx,
                                 uint64_t const user_id);

  static ILscMgr* getInstance(uint32_t const sensor_idx,
                              uint64_t const user_id);

  virtual bool destroyInstance() { return true; }

  virtual bool init(const LSC_INIT_INFO_T& initInfo);
  virtual bool initWithLscTuningProvider();
  virtual bool config(const LSC_CONFIG_INFO_T& configInfo);
  virtual bool setParam(const LSC_PARAM_INFO_T& paramInfo);
  virtual bool uninit();

  virtual bool setSensorMode(SENSOR_SCENARIO_ID_ENUM eSensorMode);
  virtual void setOnOff(bool fgOnOff) { m_fgOnOff = fgOnOff; }
  virtual bool getOnOff() const { return m_fgOnOff; }
  virtual void setRatio(uint32_t rto);
  virtual void setRequestID(uint64_t request_id) { m_request_id = request_id; }
  virtual void setLockLsc(bool fglockLsc);

  virtual bool getResult(std::vector<uint8_t>* const output);

  virtual bool update(const TSF_INPUT_INFO_T& rInputInfo);
  virtual void setTsfOnOff(bool fgOnOff);
  virtual bool getTsfOnOff() const;
  virtual void setGyroData(const std::array<int, 3>& gyroData);
  virtual bool fastSwitchTransform(
      const LSC_FASTTRANSFORM_INFO_T& fastswitchtransforminfo,
      const void* lsc_info,
      std::vector<uint8_t>* const output);
  virtual bool updateTsfPlus(const void* pTsfso,
                             uint32_t* pInput,
                             uint32_t* pOutput);
  // One Shot Scenario
  virtual bool oneShotLsc(const LSC_ONESHOT_INFO_T& oneShotInfo,
                          uint8_t* tsf_prior2_gain,
                          uint32_t* pOutput,
                          void* pShadingDbgInfo);
  virtual bool oneShotConfig(const LSC_CONFIG_INFO_T& configInfo);
  virtual ILscDataPool* getDataPool();

  LscMgrImp(uint32_t i4SensorIdx, uint64_t user_id);
  virtual ~LscMgrImp();

  typedef enum {
    E_LSC_ALIGN_OTP_ERR = -1,           // use default table
    E_LSC_ALIGN_USE_CCT = 0,            // use default table
    E_LSC_ALIGN_NO_OTP = 1,             // use default table
    E_LSC_ALIGN_MTK_OTP_ALIGN_OK = 2,   // use aligned table
    E_LSC_ALIGN_MTK_OTP_ALIGN_ERR = 3,  // use default table
  } E_LSC_ALIGN_FLAG_T;

  typedef enum {
    E_LSC_OTP_ERROR = 0,
    E_LSC_NO_OTP = 1,
    E_LSC_WITH_MTK_OTP = 2
  } E_LSC_OTP_T;

  typedef enum {
    EStageNone = 0,
    EStageInitDone,
    EStageConfigDone,
    EStageSetSensorModeDone,
  } E_MtkLscMgrStage;

  typedef enum {
    E_LSC_LOW_COLOR_TEMPERATURE = 0,
    E_LSC_MEDIUM_COLOR_TEMPERATURE = 1,
    E_LSC_HIGH_COLOR_TEMPERATURE = 2,
    E_LSC_OTP_ALIGN_NUM = 3,
    E_LSC_FLASH = 3,
  } E_LSC_SHADING_TABLE_IDX_T;

  typedef enum {
    E_LSC_PRECROP_TBL = 0,
    E_LSC_PRECROP_GOLDENTBL = 1,
    E_LSC_PRECROP_GUALIGNTBL = 2,
    E_LSC_PRECROP_FLASHTBL = 3,
    E_LSC_PRECROP_NUM,
  } E_LSC_PRECROP_T;

  typedef enum { E_LSC_TRFM_OK = 0, E_LSC_TRFM_ERR = 1 } E_LSC_TRFM_FLAG_T;

  typedef struct {
    SENSOR_SCENARIO_ID_ENUM old_sensor_mode;
    SENSOR_SCENARIO_ID_ENUM new_sensor_mode;
    ILscTable::TransformCfg_T& oldTrfmCfg;
    ILscTable::TransformCfg_T& newTrfmCfg;
    ILscTable::Config oldTblCfg;
    ILscTbl& curTblForHW;
    ILscTbl& newSensorModeBaseTbl;
    ILscTbl& transformedTbl;
  } REFORM_TBL_CFG_T;

  struct PreCropTbl {
    std::atomic<bool> is_crop_done = false;
    /* Only use in 2 full size sensor: 16:9 */
    std::atomic<bool> is_crop_done_16_9 = false;
    ILscTbl tbl[E_LSC_PRECROP_NUM][SENSOR_SCENARIO_ID_MAX];
  };

 private:
  bool showResolutionInfo();

  void loadEEPromDataFlow();

  bool calSl2Config(uint32_t u4Wd, uint32_t u4Ht, SL2_CFG_T& rSl2Cfg) const;

  bool resetLscTbl();
  bool loadTableFlow();
  bool doShadingAlign();
  void doShadingTrfm();
  void shadingTrfmCore(ILscTbl& rTarget,
                       ILscTbl& rCapTbl,
                       const ILscTable::TransformCfg_T& rTrfmCfg);
  void reformTbl(REFORM_TBL_CFG_T& rReformTblCfg, bool& fgResetTsf);
  bool mergeAndCrop(ILscTbl& src, ILscTbl& rbaseTbl, ILscTbl& output);
  void getTsfResult();
  void getSlkResult(mtk_cam_uapi_slk_param_prot& slk_param);
  uint32_t getTsfsGain();
  bool getIsOtpOn() const {
    return (m_eAlignFlag == E_LSC_ALIGN_MTK_OTP_ALIGN_OK);
  }
  uint32_t getRatio() const { return m_u4Rto; }
  void getTsfo(uint8_t* pOutput);
  int32_t getDebugInfo(SHADING_DEBUG_INFO_T& rShadingDbgInfo);
  int32_t getCurrTblCfg(ILscTable::Config& config,
                        ILscTable::RsvdData& rsvData) const;
  void getTsfStatConf(mtk_cam_uapi_tsf_param& tsf_stat_config);
  const ILscTable::TransformCfg_T& getCurTrfmCfg() const {
    return m_rCurTrfmCfg;
  }
  void changeThreadSetting();
  void preCrop();
  void preCrop_16_9();
  void updateLsc();
  void getWPathLsc(mtk_cam_uapi_lsc_param_prot& lsc_param_w) const;

  uint64_t m_userId;
  int32_t m_i4SensorIdx;
  SENSOR_SCENARIO_ID_ENUM m_eSensorMode;
  uint32_t m_eFullSensorMode;
  uint32_t m_u4NumSensorModes;
  uint32_t m_rawFmtType;
  SensorCropInfo_T m_rSensorCropWin[SENSOR_SCENARIO_ID_MAX];
  ILscTable::TransformCfg_T m_rTransformCfg[SENSOR_SCENARIO_ID_MAX];

  uint32_t m_u4Width;
  uint32_t m_u4Height;
  // OTP
  struct OtpInfo {
    E_LSC_OTP_T state = E_LSC_NO_OTP;
    CAM_CAL_SINGLE_LSC_STRUCT data = {};
  };
  OtpInfo* m_p_otp = nullptr;
  OtpInfo m_otp_dft;  // default otp for 4:3
  std::unique_ptr<OtpInfo> m_otp_16_9 = nullptr;  // otp for 16:9
  std::shared_ptr<ILscTbl> m_pUnit;
  std::shared_ptr<ILscTbl> m_pGolden;

  bool m_fgOnOff;
  E_MtkLscMgrStage m_stage;
  E_LSC_ALIGN_FLAG_T* m_p_eAlignFlag = nullptr;
  E_LSC_ALIGN_FLAG_T m_eAlignFlag;
  E_LSC_ALIGN_FLAG_T m_eAlignFlag_16_9 = E_LSC_ALIGN_USE_CCT;
  uint32_t m_u4Rto;
  bool m_i4LogEn;
  bool m_LogEnAlg;
  bool m_bdump;
  SL2_CFG_T m_Sl2Cfg;
  ILscTbl m_CapLscTbl[SHADING_SUPPORT_CT_NUM];
  ILscTbl m_CurLscTbl[SHADING_SUPPORT_CT_NUM];
  ILscTbl m_GoldenHwTbl;     // Golden table save in tuning data
  ILscTbl m_curGoldenHwTbl;  // Golden table with transform
  ILscTbl m_GUAlignTbl;      // GU align table
  ILscTbl m_curGUAlignTbl;   // GU align table with transform
  ILscTbl m_transformedTbl;  // table after sensor size change for tsf
  // table after sensor size change for tsf
  ILscTbl m_lastTbl[SENSOR_SCENARIO_ID_MAX];
  //
  string m_db_sensor_name;
  NVRAM_CAMERA_SHADING_STRUCT* m_prShadingLut;
  NVRAM_CAMERA_SHADING_ZOOM_LENS_MAPPING_STRUCT* m_prZoomLensPara;
  NVRAM_CAMERA_SHADING_TSF_EXTEND_STRUCT* m_prTsfExtPara;
  LscTuningProvider* m_pLscTuningProvider;
  ILscTsf* m_pTsf;
  ILscTbl* m_pCurTblFromTSF;
  ILscTbl* m_pCurTblFromTSFCapTbl;
  ILscTbl* m_pCurTblForHW;
  ILscTbl* m_pCapLscTbl = nullptr;
  std::unique_ptr<ILscTbl[]> m_CapLscTbl_16_9 = nullptr;
  uint64_t m_request_id;
  uint64_t m_seamlessRequestID;

  ILscTable::TransformCfg_T m_rCurTrfmCfg;
  uint32_t m_u4TsfsGain;
  std::array<int32_t, 3> m_i4GyroData;

  // shading transform algo instance
  ShadingTrans m_ShadingTrans;
  LSC_WORKBUF_SIZE m_lscWorkBufSize;

  std::array<ILscTbl, E_LSC_PRECROP_NUM> m_preCropCapTbl;
  PreCropTbl* m_pPreCrop = nullptr;
  std::thread m_preCropThread;

  bool m_fgLockLsc;
  uint32_t m_mockMode;
  bool m_fgFirstInit;
  bool m_fgFirstInit_16_9 = true;
  bool* m_p_fgFirstInit = nullptr;
  bool m_rgbwEn;
  int32_t m_eisMargin;
  uint32_t m_bitDepth;
  TSF_3A_INFO m_Tsf3AInfo;
  int32_t m_orientation;
  std::unique_ptr<LscDataPool> m_data_pool = nullptr;
  std::mutex m_one_shot_lock = {};
};

#endif  // AAA_LSC_MGR_LSC_MTK_LSCMGRIMP_H_
