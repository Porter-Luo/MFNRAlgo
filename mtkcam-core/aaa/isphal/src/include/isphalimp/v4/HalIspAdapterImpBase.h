/* Copyright Statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein
 * is confidential and proprietary to MediaTek Inc. and/or its licensors.
 * Without the prior written permission of MediaTek inc. and/or its licensors,
 * any reproduction, modification, use or disclosure of MediaTek Software,
 * and information contained herein, in whole or in part, shall be strictly
 * prohibited.
 */
/* MediaTek Inc. (C) 2020. All rights reserved.
 *
 * BY OPENING THIS FILE, RECEIVER HEREBY UNEQUIVOCALLY ACKNOWLEDGES AND AGREES
 * THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK SOFTWARE")
 * RECEIVED FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO RECEIVER ON
 * AN "AS-IS" BASIS ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL WARRANTIES,
 * EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE IMPLIED WARRANTIES OF
 * MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE OR NONINFRINGEMENT.
 * NEITHER DOES MEDIATEK PROVIDE ANY WARRANTY WHATSOEVER WITH RESPECT TO THE
 * SOFTWARE OF ANY THIRD PARTY WHICH MAY BE USED BY, INCORPORATED IN, OR
 * SUPPLIED WITH THE MEDIATEK SOFTWARE, AND RECEIVER AGREES TO LOOK ONLY TO SUCH
 * THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO. RECEIVER EXPRESSLY
 * ACKNOWLEDGES THAT IT IS RECEIVER'S SOLE RESPONSIBILITY TO OBTAIN FROM ANY
 * THIRD PARTY ALL PROPER LICENSES CONTAINED IN MEDIATEK SOFTWARE. MEDIATEK
 * SHALL ALSO NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE RELEASES MADE TO
 * RECEIVER'S SPECIFICATION OR TO CONFORM TO A PARTICULAR STANDARD OR OPEN
 * FORUM. RECEIVER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND
 * CUMULATIVE LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER
 * WILL BE, AT MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT
 * ISSUE, OR REFUND ANY SOFTWARE LICENSE FEES OR SERVICE CHARGE PAID BY RECEIVER
 * TO MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 * The following software/firmware and/or related documentation ("MediaTek
 * Software") have been modified by MediaTek Inc. All revisions are subject to
 * any receiver's applicable license agreements with MediaTek Inc.
 */

#ifndef AAA_ISPHAL_SRC_INCLUDE_ISPHALIMP_V4_HALISPADAPTERIMPBASE_H_
#define AAA_ISPHAL_SRC_INCLUDE_ISPHALIMP_V4_HALISPADAPTERIMPBASE_H_

#include <IHalIsp.h>
#include <IPluginNotifier.h>
#include <mtkcam-interfaces/hw/sensor/IHalSensor.h>
#include <mtkcam-interfaces/isphal/IHalISPAdapter.h>
#include <mtkcam-interfaces/utils/ndd/INdd.h>
#include <mtkcam-interfaces/utils/odt/IOnDeviceTuning.h>
#include <mtkcam-interfaces/utils/sys/GyroMVProvider.h>
#include <tuning_mapping/cam_idx_struct_ext.h>

// ion buffer flush
#include <CacheFlusher.h>

// v4l2 part
#include <isphal/TuningParam.h>

#include <condition_variable>
#include <deque>
#include <memory>  // std: unique_ptr
#include <mutex>
#include <tuple>    // std tuple
#include <utility>  // std: pair
#include <vector>   // std: vector

#include "lsc_mtk/ILscMgrAsst.h"

namespace mtk {
namespace ispcf {

#define PRE_ALLOC_PERFRAME_NUM (8)
#define PRE_ALLOC_PERSTAGE_NUM (16)

using NSCam::TuningUtils::INdd;
using NSCam::TuningUtils::IOdtUtils;

class HalISPAdapterImpBase : public IHalISPAdapter {
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:  //    Ctor/Dtor.
  explicit HalISPAdapterImpBase(int32_t const i4SensorIdx, uint64_t userId);
  virtual ~HalISPAdapterImpBase();

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Interfaces.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

  /**
   * @brief init ISP
   * @param [in] strUser: user name in char
   * @return
   * - bool value of TRUE/FALSE.
   */
  virtual bool init4CamSys(const char* strUser, bool mock = false);

  /**
   * @brief uninit ISP
   * @param [in] strUser: user name in char
   * @return
   * - bool value of TRUE/FALSE.
   */
  virtual bool uninit4Camsys(const char* strUser);

  /**
   * @brief config ISP setting
   * @param [in] rConfigInfo ISP setting of mtk_isp_config
   * @return
   * - bool value of TRUE/FALSE.
   */
  virtual bool config4Camsys(const mtk_isp_config& rConfigInfo);

  /**
   * @brief set sensor mode
   * @param [in] i4SensorMode
   * @return
   * - NULL
   */
  virtual void setSensorMode(int32_t i4SensorMode);

  /**
   * @Prepare ISP settings for Mediatek P1 ISP driver according to the
   * configurations of |requestQ|.
   * @param [in] requestQ: p1 request metadata
   * @param [in] fgForce: dummy request
   * @param [out] resultMeta: result of p1 metadata
   * @return
   * - bool value of TRUE/FALSE.
   */
  virtual int getCamSysMetaTuning(
      uint64_t frmId,
      uint64_t aaaFrmId,
      const std::vector<mtk_hal3a_metaset*>& requestQ,
      const isphal::IspTuningCamsysControl& tuning_control,
      isphal::IspTuningBufferP1& tuning_data);

  virtual bool notifyCamSysMetaTuning(
      uint64_t frmId,
      uint64_t aaaFrmId,
      const std::vector<mtk_hal3a_metaset*>& requestQ,
      const mtk::isphal::IspTuningCamsysControl& tuning_control,
      mtk::isphal::IspTuningBufferP1& tuning_data);

  /**
   * @Prepare ISP settings for Mediatek P2 ISP driver according to the given
   * configurations of |control|.
   * @param [in] control_from_history: p2 request metadata from history
   * @param [in] control_per_stage: p2 request metadata for each stage
   * @param [in] tuning_control: Import setting corresponding to
   * control_per_stage
   * @param [out] tuning_data: tuning buffer for pass-1 setting
   * @param [out] resultMeta: result of metadata
   * @return
   * - bool value of TRUE/FALSE.
   */
  virtual bool getCamSysReprocMetaTuning(
      const mtk_halisp_metaset& control_from_history,
      const mtk_halisp_metaset& control_per_stage,
      const mtk::isphal::IspTuningControl& tuning_control,
      mtk::isphal::IspTuningBufferP1& tuning_data,
      mtk_halisp_metaset* pResult);

  /**
   * @brief get ISP setting
   * @param [in] frmId: want to get the result of setting with frame id
   * @param [out] result: output metadata for p1
   * @return
   * - bool value of TRUE/FALSE.
   */
  virtual bool getResultByFrameID(uint64_t frmId,
                                  const mtk_frame_info& frame_info,
                                  mtk_hal3a_metaset* result);

  virtual int getImgSysMetaTuning(
      const mtk_halisp_metaset& control_from_camsys,
      const mtk_halisp_metaset& control_imgsys,
      const mtk::isphal::IspTuningControl& tuning_control,
      const mtk::isphal::IspTuningStatisticsP2& tuning_statistics,
      mtk::isphal::IspTuningBufferP2& tuning_data,
      mtk_halisp_metaset* resultMeta);

  virtual int batchImgSysMetaTuning(
      const mtk_halisp_metaset& control_from_camsys,
      std::vector<mtk_imgsys_halisp_config>& tuning_config_set,
      mtk_halisp_metaset* resultMeta,
      std::shared_ptr<isphal::P2ISPFrameMetadataInfo> meta_info);

  /**
   * @brief Set FD info to isp
   * @param [in] prFaces: MtkCameraFaceMetadata for setting isp
   * @return
   * - MBOOL value of TRUE/FALSE.
   */
  virtual bool setFDInfo(void* prFaces, bool FdEN);

  /**
   * @brief Query current isp buf information
   * @param [out] bufferInfo
   * @return
   * - bool value of TRUE/FALSE.
   */
  virtual bool queryISPBufferInfo(mtk_isp_buf_info* bufferInfo,
                                  isphal::size imgSize);

  /**
   * @brief standard api to Send isp control
   * @param [in] eISPCtrl: control code
   * @param [in] iArg1: input1
   * @param [in]
   * @param [in] iArg2: input2
   * @return 0 for ok, otherwise checks POSIX error code. Basically, if the
   *         control is not support, returns -ENOTSUP.
   */
  virtual int sendIspCtrl(kISPCtrl_T eISPCtrl,
                          intptr_t iArg1,
                          uint32_t sizeArg1,
                          intptr_t iArg2,
                          uint32_t sizeArg2);

 private:
  int32_t m_i4LogEn;
  int32_t m_i4DbCheckLogEn;
  int32_t m_i4PerframeUpdateDbgInfo;
  std::mutex m_Lock;
  std::mutex m_rResultMtx;
  std::condition_variable m_rResultCond;
  int32_t m_sensor_index;
  int32_t m_i4SensorDev;
  int32_t m_i4SensorId;
  uint64_t m_user_id;
  int32_t m_i4SubsampleCount;
  uint8_t m_u1ColorCorrectMode;
  int32_t m_i4TestSensorPatternMode;
  bool m_bIsCapEnd;
  int32_t m_i4RecorderEnable;
  int32_t m_AI_3A_Enable;
  MRect active_array_rect;
  bool m_FD_enable;
  MtkCameraFaceMetadata m_FD_info;

  std::shared_ptr<mtk::ispcf::IPluginNotifier> m_pPluginNotifier;
  std::shared_ptr<isphal::v1::IHalIsp> m_pHalisp;
  mtk::isphal::v1_0::IspPerframeControl m_P1CamInfo;
  mtk::isphal::v1_0::IspReadOnlyControl m_P1CamInfo_3a;

  std::shared_ptr<NSCam::CacheFlusher> m_cache_flusher;

  std::shared_ptr<NSCam::Utils::GyroMVProvider > mpGyroMVProvider;
  NSCam::Utils::GyroMVResult m_gro_result;
  bool m_fgRgbwMode;
  mtk_isp_buf_info m_bufferInfo;
  isphal::v1_0::ReturnParamP1 m_result_p1;

  // sensor crop info
  SensorCropWinInfo m_cropInfo[ESensorMode_NUM] = {};

  // NDD Utils
  INdd* m_ndd;
  std::shared_ptr<IOdtUtils> m_odt;

  // LSC Assist
  std::unique_ptr<ILscMgrAsst> m_lsc_asst = nullptr;

  // local queue for p1 caminfo of isp
#define Q_CAM_INFO_SIZE (7)

  enum kISP_PORT_SEL_TUP {
    kISP_PORT_SEL_TUP_PORT_ID = 0,
    kISP_PORT_SEL_TUP_PORT_VAL,
    kISP_PORT_SEL_TUP_TYPE
  };

  enum kISP_PORT_SEL_TYPE { kISP_PORT_SEL_TYPE_IN = 0, kISP_PORT_SEL_TYPE_OUT };

  typedef struct {
    bool is_imgo_full_processed = false;
    IMetadata::Memory cam_info;
    IMetadata::Memory cam_info_3a;
    IMetadata::Memory meta_mapping_info;
    IMetadata::Memory meta_mapping_info_with_sys_info;
    IMetadata::Memory meta_db_sceanrio;
    IMetadata::Memory meta_hlr_data;
    IMetadata::Memory meta_wb_data;
    mtk::isphal::v1_0::ExifInfoinQue exif;
    bool ccm_valid;
    mtk::isphal::v1_0::ColorCorrectionTransform color_correction_transform;
    // port id, value, in/out
    std::vector<std::tuple<uint32_t, uint8_t, kISP_PORT_SEL_TYPE>> port_sel;
    std::mutex mutex_lock;

    void reset() {
      is_imgo_full_processed = false;
      exif.valid = false;
      ccm_valid = false;
      port_sel.clear();
    }
    void clear() {
      cam_info.clear();
      cam_info_3a.clear();
      meta_mapping_info.clear();
      meta_mapping_info_with_sys_info.clear();
      meta_db_sceanrio.clear();
      meta_hlr_data.clear();
      exif.data.clear();
    }
  } ISP_QUE_INFO;

  std::array<std::pair<std::atomic_uint64_t, ISP_QUE_INFO>, Q_CAM_INFO_SIZE>
      m_isp_info_que = {};
  uint32_t oldest_que_idx = 0;

  std::mutex camsys_meta_mutex;
  size_t camsys_meta_version;
  IMetadata::Memory m_meta_tsf_data;

  std::mutex m_record_mutex;
  std::deque<std::pair<uint64_t, uint64_t>> m_dueRecord;

  // IMetadata struct
  typedef struct {
    IMetadata::Memory caminfoRoMeta;
    IMetadata::Memory tsfsoRoMeta;
    IMetadata::Memory shadingRoMeta;
    IMetadata::Memory moduleRoMeta;
    IMetadata::Memory shadingWRoMeta;
    IMetadata::Memory cacRoMeta;
    IMetadata::Memory ltmRoMeta;
    IMetadata::Memory ltmWRoMeta;
  } pipelineMetadataSet;

  typedef struct {
    IMetadata::Memory caminfoRoMeta;
    IMetadata::Memory shadingRoMeta;
    IMetadata::Memory cacRoMeta;
    IMetadata::Memory ltmRoMeta;
    IMetadata::Memory ltmWRoMeta;
  } camsysReprocMetadataSet;

  class mtk::isphal::ControlPoolHandler<mtk::isphal::v1_0::IspPerframeControl,
                                        PRE_ALLOC_PERFRAME_NUM>
      m_frame_ctrl_handler;

  class mtk::isphal::ControlPoolHandler<mtk::isphal::v1_0::IspImgSysControl,
                                        PRE_ALLOC_PERSTAGE_NUM>
      m_stage_ctrl_handler;

  // pivate member function
  bool getCurrResult(uint64_t u8FrmId,
                     isphal::v1_0::ReturnParamP1* result_p1,
                     bool need_exif = 0);
  bool mergeExif(void* exif_data, NSCam::IMetadata::Memory& pISPDbg_from_3A);
  bool queryToneMapCurve(const mtk_halisp_metaset& control,
                         isphal::v1_0::IspPerframeControl& tuning_param);
  bool queryGyroMVInfo(isphal::v1_0::IspPerframeControl& cam_info);
  void queryRawOutBit(const mtk::isphal::IspTuningBufferP1& tuning_data,
                      isphal::v1_0::IspPerframeControl& cam_info);

  void setupCamsysSelectInfo(const mtk::isphal::IspTuningBufferP1& tuning_data,
                             isphal::v1_0::ReturnParamP1& result_p1,
                             mtk::isphal::v1_0::IspPerframeControl& cam_info);

  void retrieveVpuoSelectInfo(isphal::v1_0::ReturnParamP1* result_p1);

  void retrieveImgoSelectInfo(ISP_QUE_INFO* isp_info,
                              isphal::v1_0::ReturnParamP1* result_p1);

  void retrieveDrzb2noSelectInfo(ISP_QUE_INFO* isp_info,
                                 isphal::v1_0::ReturnParamP1* result_p1);

  void parseCamSysMetadata(mtk::isphal::v1_0::TuningParamP1* tuning_param_p1,
                           mtk_hal3a_metaset* it,
                           MUINT8* i4CapIntent,
                           int* retModuleMeta,
                           IMetadata::Memory& moduleRoMeta);

  bool checkPipelineHistory(
      const mtk::isphal::IspTuningStatisticsP2& tuning_statistics,
      isphal::v1_0::TuningParamDip& tuning_param_p2);

  bool storePipelineHistory(
      isphal::v1_0::TuningParamDip& tuning_param_p2,
      const mtk::isphal::IspTuningStatisticsP2& tuning_statistics);

  bool parsePipelineMetadata(
      pipelineMetadataSet& roMeta,
      const mtk_halisp_metaset& control_from_camsys,
      const bool& is_capture,
      const mtk::isphal::IspTuningStatisticsP2& tuning_statistics,
      isphal::v1_0::TuningParamDip& tuning_param_p2,
      isphal::v1_0::TuningParamStage& tuning_param_stage,
      int32_t& camsysFrmId);

  bool parseCamsysReprocMetadata(camsysReprocMetadataSet& roMeta,
                                 const mtk_halisp_metaset& control_from_camsys,
                                 const bool& is_capture,
                                 isphal::v1_0::TuningParamP1& tuning_param_p2);

  bool parseImgSysMetadata(const mtk_halisp_metaset& control_imgsys,
                           mtk::isphal::v1_0::IspImgSysControl& imgsys_info);

  bool parseCamSysBriefPart(const mtk::isphal::IspTuningControl& tuning_control,
                            mtk::isphal::v1_0::IspPerframeControl& imgsys_info);

  bool parseImgSysBriefPart(const mtk::isphal::IspTuningControl& tuning_control,
                            const mtk::isphal::IspTuningBufferP2& tuning_data,
                            mtk::isphal::v1_0::IspImgSysControl& imgsys_info);

  bool mixMetadataParseResult(
      bool is_capture,
      bool is_need_exif,
      const isphal::v1_0::HalIspInputSetup& camsys_working_variable,
      mtk::isphal::v1_0::IspPerframeControl& cam_info,
      mtk::isphal::v1_0::IspImgSysControl& imgsys_info);

  void printCamsysParseResult(uint64_t frmId,
                              uint64_t aaaFrmId,
                              MUINT8 i4CapIntent,
                              isphal::v1_0::TuningParamP1& tuning_param_p1,
                              isphal::v1_0::ReturnParamP1& result_p1);

  bool printImgsysParseResult(
      bool is_capture,
      bool is_need_exif,
      const isphal::v1_0::HalIspInputSetup& camsys_working_variable,
      mtk::isphal::v1_0::IspPerframeControl& cam_info,
      std::vector<mtk::isphal::v1_0::IspImgSysControl*>& imgsys_info_list,
      const uint8_t* pModulesCtrl,
      const int32_t& camsysFrmId);

  bool ionBufferFlush(isphal::v1_0::ReturnParamDip& result_p2);

  bool setupCamsysExifRequire(const mtk_halisp_metaset& control_from_camsys,
                              isphal::v1_0::TuningParamP1& tuning_param_p1,
                              isphal::v1_0::ReturnParamP1& result_p1,
                              mtk_halisp_metaset* resultMeta,
                              NSCam::IMetadata& rexifMeta,
                              NSCam::IMetadata::Memory& rpdbgIsp);

  bool setupImgsysExifRequire(const mtk_halisp_metaset& control_from_camsys,
                              isphal::v1_0::TuningParamDip& tuning_param_p2,
                              isphal::v1_0::ReturnParamDip& result_p2,
                              mtk_halisp_metaset* resultMeta,
                              NSCam::IMetadata& rexifMeta,
                              NSCam::IMetadata::Memory& rpdbgIsp,
                              NSCam::IMetadata::Memory& rpdbg3A);

  void updateCamsysExif2Metadata(isphal::v1_0::TuningParamP1& tuning_param_p1,
                                 isphal::v1_0::ReturnParamP1& result_p1,
                                 NSCam::IMetadata& rexifMeta,
                                 NSCam::IMetadata::Memory& rpdbgIsp,
                                 mtk_halisp_metaset* resultMeta);

  void updateImgsysExif2Metadata(isphal::v1_0::TuningParamDip& tuning_param_p2,
                                 isphal::v1_0::ReturnParamDip& result_p2,
                                 NSCam::IMetadata& rexifMeta,
                                 NSCam::IMetadata::Memory& rpdbgIsp,
                                 mtk_halisp_metaset* resultMeta);

  void updateCamInfo2Metadata(const isphal::v1_0::IspPerframeControl& cam_info,
                              mtk_halisp_metaset* resultMeta);

  void updateResult2Metadata(
      const mtk_halisp_metaset& control_from_camsys,
      isphal::v1_0::TuningParamDip& tuning_param_p2,
      isphal::v1_0::ReturnParamDip& result_p2,
      isphal::v1_0::TuningParamStage& tuning_param_stage,
      mtk_halisp_metaset* resultMeta);

  void updatePipelineMetadata(
      const isphal::v1_0::TuningParamDip& tuning_param_p2,
      const isphal::v1_0::TuningParamStage& tuning_param_stage,
      const mtk::isphal::IspTuningStatisticsP2& tuning_statistics,
      const mtk_halisp_metaset& control_from_camsys);

  void releaseImgsysMemory(isphal::v1_0::TuningParamDip& tuning_param_p2);

  int32_t OdtMetaBuffer(uint32_t u4dump_module,
                        uint32_t request_id,
                        uint32_t eStage,
                        int32_t frame_index,
                        struct isphal::v1_0::NddInfo& ndd_info,
                        void* p_meta_buffer,
                        uint64_t size);

  int32_t dumpISPNDD(uint32_t u4dump_module,
                     struct isphal::v1_0::NddInfo& ndd_info,
                     void* p_meta_buffer,
                     uint64_t size);

  int32_t dumpISPInfo(struct isphal::v1_0::NddInfo& ndd_info,
                      isphal::v1_0::ExifInfo3A& exif_3a,
                      isphal::v1_0::ExifInfoP2& exif_isp);
};

};      // namespace ispcf
};      // namespace mtk
#endif  // AAA_ISPHAL_SRC_INCLUDE_ISPHALIMP_V4_HALISPADAPTERIMPBASE_H_
