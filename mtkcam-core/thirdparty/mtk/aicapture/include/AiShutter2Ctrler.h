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

#ifndef THIRDPARTY_MTK_AICAPTURE_INCLUDE_AISHUTTER2CTRLER_H_
#define THIRDPARTY_MTK_AICAPTURE_INCLUDE_AISHUTTER2CTRLER_H_

// mtkcam-core
#include <mtkcam-core/feature/FaceRelight/IFaceRelight.h>

// mtkcam-interfaces
#include <mtkcam-interfaces/thirdparty/plugin/PipelinePluginType.h>
#include <mtkcam-interfaces/thirdparty/plugin/PipelinePlugin.h>
#include <mtkcam-interfaces/def/common.h>

#include <memory>
#include <future>
#include <vector>
#include <map>

#include "ICore.h"
#include "./type.h"
#include "./AiShutter2Selector.h"

namespace NSCam {
namespace aicapture {

class AiShutter2Ctrler {
  using RequestPtr = NSCam::NSPipelinePlugin::MultiFramePlugin::Request::Ptr;
  using RequestCallbackPtr =
    NSCam::NSPipelinePlugin::MultiFramePlugin::RequestCallback::Ptr;

 public:
  struct Config {
    MUINT32 timestamp;
    MINT64 feature;
    MINT32 sensor_id;
    MINT32 valid_exp_num;
    MBOOL is_rgbw;
    MBOOL is_ufbc;
    MBOOL is_isphidl;
    MBOOL is_force_enable;
  };

  struct DetermineIn {
    NSCam::ZslPolicy::IHistoryFrameOperator* history_frame_operator;
    IMetadata* hal_meta_in;
  };

 public:
  static std::shared_ptr<AiShutter2Ctrler> create(const Config& cfg);

 public:
  explicit AiShutter2Ctrler(const Config& cfg);
  ~AiShutter2Ctrler();

 public:
  void determine(const DetermineIn& in);

  // Check if enable face relight
  void handleFR(IMetadata* meta);

  MVOID updateFrameCnt(const MUINT8 frame_cnt);
  MVOID updateBssMeta(const MUINT8 frame_idx, IMetadata* hal_meta_in);
  MVOID updateEvMeta(const MUINT8 frame_idx, IMetadata* hal_meta_in);
  MVOID updatePreCollectEvMeta(const MUINT8 frame_idx, IMetadata* hal_meta_in);
  MVOID updateSubFeatureMeta(IMetadata* hal_meta_in);
  MBOOL prepare(RequestPtr req, RequestCallbackPtr cb);
  MBOOL process();
  MBOOL wait();
  void onComplete();

 public:  // accessor
  inline MBOOL need_qbin() const {return need_qbin_;}
  inline MBOOL enable() const {return enable_;}
  inline MUINT32 timestamp() const {return cfg_.timestamp;}
  inline MBOOL is_rgbw() {return cfg_.is_rgbw;}
  inline MUINT8 frame_cnt() const {return frame_cnt_;}
  inline MUINT8 pre_collect_frame_cnt() const {return pre_collect_frame_cnt_;}
  inline std::shared_ptr<AiShutter2Selector> selector() const {
      return selector_;
  }

 private:
  MINT32 queryBufferIndex(const IMetadata* hal_meta_in);
  MVOID parseMeta(const IMetadata* hal_meta_in);
  MVOID nddOdtRawIn(
      mcam::IImageBuffer* raw_buf_in,
      IMetadata* hal_meta_in,
      const MINT32& frame_idx);

 private:
  Config cfg_;

  std::shared_ptr<AiShutter2Selector> selector_;
  MBOOL need_qbin_;

  MBOOL enable_;

  MINT32 unique_key_;

  MUINT8 frame_cnt_;
  MUINT8 pre_collect_frame_cnt_;
  MUINT8 process_frame_cnt_;

  struct ParsedReq {
    MINT32 sensor_id;
    MINT8 bss_idx;

    mcam::IImageBuffer* raw_buf_in;
    mcam::IImageBuffer* mono_buf_in;
    mcam::IImageBuffer* qbin_buf_in;
    mcam::IImageBuffer* yuv_buf_in;
    mcam::IImageBuffer* raw_buf_out;
    IMetadata* app_meta_in;
    IMetadata* hal_meta_in;
    IMetadata* dynamic_meta_in;
    IMetadata* app_meta_out;
    IMetadata* hal_meta_out;

    RequestPtr req_ptr;
    RequestCallbackPtr cb_ptr;
  };
  typedef MUINT8 RequestIdx;
  std::map<RequestIdx, ParsedReq> m_parsed_req_;

  std::shared_ptr<ICore> core_;
  ICore::Callback input_cb_;

  std::shared_future<MBOOL> future_;

  std::shared_ptr<NSCam::FR::IFaceRelight> fr_processor_;
};  // class AiShutter2Ctrler
};  // namespace aicapture
};  // namespace NSCam

#endif  // THIRDPARTY_MTK_AICAPTURE_INCLUDE_AISHUTTER2CTRLER_H_
