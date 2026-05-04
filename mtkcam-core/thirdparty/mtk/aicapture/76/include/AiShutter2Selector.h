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
 * MediaTek Inc. (C) 2021. All rights reserved.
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

#ifndef THIRDPARTY_MTK_AICAPTURE_76_INCLUDE_AISHUTTER2SELECTOR_H_
#define THIRDPARTY_MTK_AICAPTURE_76_INCLUDE_AISHUTTER2SELECTOR_H_

// mtkcam-core
#include <mtkcam-core/feature/featurePipe/CaptureTuningProvider.h>

// mtkcam-interfaces
#include <mtkcam-interfaces/aaahal/aaa_hal_ctrl/IHal3ACommon.h>
#include <mtkcam-interfaces/feature/zsl/types.h>
#include <mtkcam-interfaces/thirdparty/mtk/mtk_feature_type.h>
#include <mtkcam-interfaces/utils/ndd/INdd.h>

#include <MTKIMGSEL.h>  // libcamera_feature/libais2_lib

#include <vector>
#include <map>
#include <memory>
#include <set>

#include "ICore.h"

namespace NSCam {
namespace aicapture {

class AiShutter2Selector : public NSCam::ZslPolicy::ISelector {
  using CaptureTuningProvider =
      NSCam::NSCamFeature::NSFeaturePipe::NSCapture::CaptureTuningProvider;

  using SensorType = mtk::aimub::imgsel::SensorType;
  using ImageType = mtk::aimub::imgsel::ImageType;
  using Tone = mtk::aimub::imgsel::Tone;
  using FrameIn = mtk::aimub::imgsel::FrameIn;
  using Storage = mtk::aimub::imgsel::Storage;

  /*
   *  Construction & Initialization
   */
 public:
  static MUINT8 getZsdBufferMaxNum();

  struct Config {
    MUINT32 timestamp;
    MINT64 feature;
    MINT32 sensor_id;
    MINT32 valid_exp_num;
    MBOOL is_isphidl;
    MBOOL is_force_enable;
  };
  static std::shared_ptr<AiShutter2Selector> create(const Config& cfg);

 public:
  explicit AiShutter2Selector(const Config& cfg);
  virtual ~AiShutter2Selector();

  /*
   *  ReqSetting
   */
 private:
  struct ReqSetting {
    MUINT32 history_frame_no;
    MUINT8 pre_collect_frame_no;
    MBOOL is_forced_nonzsl;
    MINT32 exp_level;
    MINT8 blob_type;
    MBOOL is_bss_enable;
    MBOOL is_clone;

    ReqSetting()
        : history_frame_no(UINT32_MAX)
        , pre_collect_frame_no(UINT8_MAX)
        , is_forced_nonzsl(MFALSE)
        , exp_level(0)
        , blob_type(0)
        , is_bss_enable(MFALSE)
        , is_clone(0) {}
  };

  void dumpReqSetting() const;

  /*
   *  For MTKIMGSEL phase_1
   */
 public:
  struct SelectIn {
    NSCam::ZslPolicy::IHistoryFrameOperator* history_frame_operator;
    IMetadata* hal_meta_in;
  };
  void doSelect(const SelectIn& in);

 private:
  bool odt_doSelect();

  void convertToAlgoInput_1(
      mtk::aimub::imgsel::Input1& selector_algo_in_1,
      const std::map<uint32_t, HistoryFrame>& history_frames,
      IMetadata* log_meta);

  void convertFromAlgoOutput_1(
      mtk::aimub::imgsel::Output1& selector_algo_out_1,
      IMetadata* log_meta);

  void extractRepickInfo(
      const std::map<uint32_t, HistoryFrame>& history_frames,
      const std::map<uint32_t, InflightFrame>& inflight_frames);

  void generateOut_negotiate(
      std::map<uint32_t, OpT>& select_out);

  void extractMSTMParam(
      const IMetadata* meta);

  MUINT32 extractAlgo(
      const Tone& tone,
      const bool& is_zsl,
      const bool& is_abnormal);

   /*
   *  For MTKIMGSEL phase_2
   */
 public:
  struct BSSDropIn {
    MUINT8 idx;
    IMetadata* app_meta_in;
    IMetadata* hal_meta_in;
    IMetadata* dynamic_meta_in;
  };
  void doBSSDrop(const std::vector<BSSDropIn>& in);

 private:
  bool odt_BSSDrop();

  void extractGoldenIdx(
      const std::vector<BSSDropIn>& v_bss_drop_in);

  void extractAWBParam(
      const std::vector<BSSDropIn>& v_bss_drop_in);

  void convertToAlgoInput_2(
      mtk::aimub::imgsel::Input2& selector_algo_in_2,
      const std::vector<BSSDropIn>& v_bss_drop_in);

  void convertFromAlgoOutput_2(
      const mtk::aimub::imgsel::Output2& selector_algo_out_2);

  Tone algo2Tone(const MUINT32& algo);

  /*
   *  For MTKIMGSEL phase_1 & phase_2
   */
 private:
  SensorType decideSensorType();

  void extractFrameIn(
      FrameIn& frame_in,
      const IMetadata* app_meta,
      const IMetadata* hal_meta,
      const MUINT32& frame_no,
      const MINT32& exp_level = MTK_3A_FEATURE_AE_EXPOSURE_LEVEL_NONE);

  void extractIMGSELAEInfo(
      FrameIn& frame_in,
      const MINT32& exp_level,
      const IMetadata* hal_meta,
      const mtk::hal3a::mtk_hal3a_ae_info* ae_info);

  ImageType extractImageType(
      const int32_t& exp_mode,
      const IMetadata* meta);

  ImageType expLevel2ImageType(const MINT32& exp_level);

  MINT32 imageType2ExpLevel(const ImageType& imgo_type);

  MINT32 expLevel2BlobType(const MINT32& exp_level);

  /*
   *  For NSCam::ZslPolicy::ISelector
   */
 public:
  virtual const char* getName() const;
  virtual SelectOutputParams select(SelectInputParams const& in);

 private:
  struct HistoryFrameInfo {
    bool is_zsd = false;
    bool is_golden = 0;
    uint8_t NE_idx = 0;
    uint8_t ME_idx = 0;
    uint8_t SE_idx = 0;
    std::map<MINT32, uint8_t> m_exp_to_idx;
  };

  void setZSD(
      const std::map<uint32_t, HistoryFrame>& history_frames);

  void convertToRepickInput(
      mtk::aimub::imgsel::RepickInput& repick_input,
      const int64_t& duration_ms,
      const std::map<uint32_t, HistoryFrame>& history_frames,
      IMetadata* log_meta);

  void convertFromRepickOutput(
      mtk::aimub::imgsel::RepickOutput& repick_output,
      IMetadata* log_meta);

  void updateRepickInfo(
      const std::map<uint32_t, HistoryFrame>& history_frames);

  void collectHistoryFrame(
      const std::map<uint32_t, HistoryFrame>& history_frames);

  void generateOut_select(
    SelectOutputParams& out,
    const std::map<int32_t, ZslFrameInfo>& zsl_request_frames,
    const std::map<uint32_t, HistoryFrame>& history_frames,
    const std::map<uint32_t, PreCollectSelectInfo>& pre_collect_frames);

  void updateReqSetting(
      const MUINT8& pre_collect_frame_no,
      const MUINT32& history_frame_no);

  void extractHistoryFrameInfo(
      const uint32_t& history_frame_no,
      const std::map<uint32_t, HistoryFrame>& history_frames,
      const int32_t& req_index,
      const ReqSetting& req_setting);

  void dumpHistoryFrameInfo() const;

  void extractBlobOrder(
      HistoryFrameInfo& history_frame_info,
      const IMetadata* meta);

  void setBufferIndex(
      IMetadata* meta,
      const MINT8& blob_type,
      const HistoryFrameInfo& history_frame_info);

  /*
   * Common
   */
 private:
  bool is_valid_history_frame(
      const HistoryFrame& history_frame,
      const uint32_t& history_frame_no,
      const uint32_t& sensor_id);

  /*
   *  For ISPHIDL
   */
 public:
  MVOID updateFrameCnt(const MUINT8& frame_cnt);

 private:
  struct Pack {
    ReqSetting req_setting;
    uint32_t zsd_frame_no;
    MUINT32 algo;
    bool is_offline_awb;
    ICore::MSTMParam mstm_param;
    Storage selector_algo_storage;
  };

  void packPack(
      IMetadata* meta,
      const ReqSetting& req_setting);

  void unpackPack(
      const std::vector<BSSDropIn>& v_bss_drop_in);

  /*
   *  Accessor
   */
 public:
  inline MBOOL need_qbin() {return need_qbin_;}
  inline MBOOL enable() const {return enable_;}
  inline MUINT32 algo() const {return algo_;}
  inline MUINT8 frame_cnt() const {return frame_cnt_;}
  inline MUINT8 pre_collect_frame_cnt() const {return pre_collect_frame_cnt_;}
  inline MUINT8 bss_frame_cnt() const {return bss_frame_cnt_;}
  inline ReqSetting req_setting(const MUINT8& frame_idx) const {
    return v_req_setting_.at(frame_idx);
  }
  inline MBOOL v_is_bss_enable(const MUINT8& frame_idx) const {
    return v_is_bss_enable_.at(frame_idx);
  }
  inline MINT32 exp_level(
      const MUINT8& frame_idx) const {
    return v_exp_level_.at(frame_idx);
  }
  inline std::vector<MINT32> v_pre_collect_exp_level(
      const MUINT8& frame_idx) const {
    return v_v_pre_collect_exp_level_.at(frame_idx);
  }
  inline MUINT8 golden_NE_idx() const {return golden_NE_idx_;}
  inline MUINT8 last_frame_idx() const {return last_frame_idx_;}
  inline MUINT8 process_frame_cnt() const {return process_frame_cnt_;}
  inline std::vector<MUINT8> process_frame_idx() const {
      return v_process_frame_idx_;
  }
  inline bool is_offline_awb() const {return is_offline_awb_;}
  inline ICore::MSTMParam mstm_param() {return mstm_param_;}

 private:
  Config cfg_;
  MBOOL need_qbin_;
  int64_t zsl_time_diff_ms_;
  std::shared_ptr<CaptureTuningProvider> tuning_provider_;

  // generate during MTKIMGSEL main1
  MBOOL enable_;
  MUINT32 algo_;
  std::vector<ReqSetting> v_req_setting_;
  MUINT8 frame_cnt_;
  MUINT8 pre_collect_frame_cnt_;
  MUINT8 bss_frame_cnt_;
  std::vector<MBOOL> v_is_bss_enable_;
  std::vector<MINT32> v_exp_level_;
  std::vector<std::vector<MINT32>> v_v_pre_collect_exp_level_;
  Storage selector_algo_storage_;

  // repick
  MBOOL need_repick_;
  MUINT32 last_repick_hf_no_;
  std::set<MUINT32> s_old_backup_repick_hf_no_;
  std::set<MUINT32> s_backup_repick_hf_no_;

  // generate during MTKIMGSEL main2
  MUINT8 golden_NE_idx_;
  MUINT8 golden_SE_idx_;
  MUINT8 last_frame_idx_;
  std::vector<MUINT8> v_process_frame_idx_;
  MUINT8 process_frame_cnt_;

  // generate during MTKIMGSEL main1 & main2
  bool is_offline_awb_;
  ICore::MSTMParam mstm_param_;

  // use & generate during NSCam::ZslPolicy::ISelector
  uint32_t zsd_frame_no_;
  MUINT8 collected_cnt_;
  std::set<MUINT32> s_collect_history_frame_no_;
  std::map<uint32_t, HistoryFrameInfo> m_history_frame_info_;

  // NDD
  NSCam::TuningUtils::NddData ndd_data_;

  // ISPHIDL
  MUINT8 pending_cnt_;
  MBOOL is_unpacked_;
};  // class AiShutter2Selector

};  // namespace aicapture
};  // namespace NSCam

#endif  // THIRDPARTY_MTK_AICAPTURE_76_INCLUDE_AISHUTTER2SELECTOR_H_
