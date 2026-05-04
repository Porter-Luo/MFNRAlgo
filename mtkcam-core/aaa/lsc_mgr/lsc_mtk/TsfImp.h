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
#ifndef AAA_LSC_MGR_LSC_MTK_TSFIMP_H_
#define AAA_LSC_MGR_LSC_MTK_TSFIMP_H_

#include <atomic>
#include <memory>
#include <string>
#include <vector>

#include "ILscTbl.h"
#include "ILscTsf.h"
#include "LscTuningProvider.h"
#include "MTKTsf.h"
#include "ShadingTblTransform.h"
#include "TsfInputStat.h"
#include "mtkcam-interfaces/taskmgr/CentralTaskMgr.h"

#include "lsc_mtk/ILscMgrAsst.h"

constexpr const uint32_t tsfExifSize = 303;

class TsfImp : public ILscTsf {
 public:
  static ILscTsf* createInstance(uint32_t const sensor_idx,
                                 uint64_t const user_id);
  virtual void destroyInstance();
  virtual bool init(const TSF_INIT_INFO_T& input);
  virtual bool uninit();
  virtual bool setOnOff(bool fgOnOff);
  virtual bool getOnOff() const;
  virtual bool setConfig(const TSF_CONFIG_INFO_T& cfg);
  virtual bool update(const TSF_INPUT_INFO_T& rInputInfo);
  virtual void updateTable(ILscTbl*& result, ILscTbl*& resultCap);
  virtual bool updateSl2(SL2_CFG_T& rSl2Cfg) const;
  virtual uint32_t getTsfsGain() const;
  virtual void getTsfo(uint8_t* pOutput) const;
  virtual bool setDebugInfo(void* pDbgInfo) const;

  virtual bool isInit() const;
  virtual bool getTsfsConfig(uint32_t& u4StatW, uint32_t& u4StatH) const;
  virtual void setIsMonoSensor(bool fgOnOff) { m_isMonoSensor = fgOnOff; }
  virtual void setUpdateFrameRate(const bool isHighFrameRate);
  virtual void setFDInfo(bool fdEnable, void* pFaces);
  virtual void setFDInfoViaArea(uint32_t faceNum,
                                const int32_t (&faceRect)[15][4]);
  virtual void getTsfPrior2Gain(uint8_t* out_ptr) const;
  TsfImp(uint32_t sensorIdx, uint64_t userId);
  virtual ~TsfImp();

 private:
#define DEFAULT_UPDATE_RATE 3
#define RING_TBL_NUM 4
#define RING_TBL_MSK 0x3

  typedef enum {
    E_TSF_NOT_READY = 0,
    E_TSF_READY = 1,
    E_TSF_OPT_DONE = 2,
    E_TSF_FAIL = 255
  } E_TSF_STATE_T;

  typedef enum {
    EStageNone = 0,
    EStageInitDone,
    EStageConfigDone,
  } E_MtkTsfMgrStage;

  struct TSF_ALGO_REGISTER_OUTPUT_T {
    ILscTbl tsfRingTbl;
    ILscTbl tsfRingGainTbl;
    SL2_PARAM_STRUCT slkOutput;
    uint32_t gainForTSFO;
    std::array<int32_t, tsfExifSize> exifData;
  };

  void doUpdateFunc();
  void doUpdateHQCFunc();

  void createTsf();
  void destroyTsf();
  bool loadOtpDataForTsf();

  bool convert(const TSF_INPUT_STAT_T& rInputStat,
               ILscTbl* pInputTbl,
               MTK_TSF_SET_PROC_INFO_STRUCT& rProcInfo) const;
  bool tsfResetTbl(const ILscTbl* pInputTbl, const SL2_CFG_T& rSl2Cfg);

  bool tsfInit();

  void tsfBatch(const TSF_INPUT_STAT_T& rInputStat,
                ILscTbl* pInputTbl,
                ILscTbl* pOutputTbl,
                ILscTbl* pOutputGainTbl);
  SL2_PARAM_STRUCT calSl2Param(ILscTbl* pInputGainTbl);
  void dumpDebugData();
  bool requireTsfDone() const;
  void updateTsfInputInfo(const TSF_INPUT_INFO_T& rInputInfo);
  void flush();

  // tsf
  uint64_t m_userId;
  uint32_t m_i4SensorIdx;
  SENSOR_SCENARIO_ID_ENUM m_eSensorMode;
  int32_t m_i4LogEn;
  uint32_t m_u4FullW;
  uint32_t m_u4FullH;
  uint32_t m_stepCountOfUpdateRate;
  uint32_t m_curStep;
  uint32_t m_updateFrameCount;
  E_TSF_CMD_T m_curCmd;
  bool m_bTSF;
  bool m_bTSFAlgInit;

  ILscTbl m_rLscBaseTbl;
  TSF_INPUT_STAT_T m_rStat;
  ILscTable::TransformCfg_T m_rTransformCfg;
  TSF_ALGO_REGISTER_OUTPUT_T m_algoOutput[RING_TBL_NUM];
  // hqc flow implementation
  TSF_ALGO_REGISTER_OUTPUT_T m_hqcOutput;
  ILscTbl m_GoldenHwTbl;
  ILscTbl m_GUAlignTbl;
  ILscTbl m_FlashTbl;
  std::atomic<uint32_t> m_u4RingIdx;

  MTKTsf* m_prTsf;
  MTK_TSF_ENV_INFO_STRUCT m_rTsfEnvInfo;
  MTK_TSF_LSC_PARAM_STRUCT m_rTsfLscParam;
  MTK_TSF_RESULT_INFO_STRUCT m_rTsfResult;

  // job queue
  std::atomic<bool> m_fgThreadExec;
  std::shared_ptr<NSCam::CTM::TaskQueue> m_taskQue;
  std::shared_ptr<NSCam::CTM::TaskHandle> m_taskHandle;

  uint32_t m_blockW;
  uint32_t m_blockH;

  int32_t m_prevFocusPos;

  E_MtkTsfMgrStage m_stage;
  bool m_isOtpOnOff;
  bool m_isMonoSensor;

  NVRAM_CAMERA_SHADING_STRUCT* m_prShadingLut;
  NVRAM_CAMERA_SHADING_ZOOM_LENS_MAPPING_STRUCT* m_prZoomLensPara;
  NVRAM_CAMERA_SHADING_TSF_EXTEND_STRUCT* m_prTsfExtPara;
  int32_t* m_ptsfPara;
  uint32_t* m_ptsfData;
  LscTuningProvider* m_pLscTuningProvider;

  std::unique_ptr<uint8_t[]> m_workingBuffer;
  std::unique_ptr<uint8_t[]> m_debugDumpBuffer;
  bool m_bwaitDone;
  int32_t m_eisMargin;
  bool m_fdEnable;
  uint32_t m_faceNum;
  int32_t m_faceRect[15][4];
  bool m_faceMetaEn;
  NSCam::TuningUtils::NddData m_ndd_data;       /**< NDD data information*/
  NSCam::TuningUtils::eCategory m_ndd_category; /**< NDD category*/
  bool m_rgbwEn;
  std::unique_ptr<ILscMgrAsst> m_lsc_asst = nullptr;

  // memory for MTK_TSF_RESULT_INFO_STRUCT
  std::unique_ptr<uint8_t[]> m_out_tsf_prior2_gain = nullptr;
  std::unique_ptr<int32_t[]> m_in_ccm_matrix = nullptr;
  std::unique_ptr<int32_t[]> m_in_ggm_lut = nullptr;

  LscDataPool* m_data_pool;
};
#endif  // AAA_LSC_MGR_LSC_MTK_TSFIMP_H_
