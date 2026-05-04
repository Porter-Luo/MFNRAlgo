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

#ifndef FEATURE_AICAPTURE_CORE_76_INCLUDE_CORE_H_
#define FEATURE_AICAPTURE_CORE_76_INCLUDE_CORE_H_
#include <mtkcam-interfaces/utils/std/JobQueue.h>

#include <mtkcam-core/hw/imgstream/IImgStream.h>
#include <mtkcam-core/feature/FaceRelight/IFaceRelight.h>
#include <mtkcam-core/feature/featurePipe/CaptureOdtUtil.h>
#include <mtkcam-core/feature/featurePipe/CapturePerfCtrler.h>

#include <list>
#include <memory>
#include <vector>
#include <utility>

#include "ICore.h"
#include "IFefm.h"
#include "IIsp.h"
#include "IModel.h"
#include "IReusedBufMgr.h"
#include "IWarp.h"

#include "./frameprocessor.h"
#include "./framecomposer.h"

namespace NSCam {
namespace aicapture {
class FrameComposer;

class Core : public ICore {
 public:
  using CaptureOdtUtil =
      NSCam::NSCamFeature::NSFeaturePipe::NSCapture::CaptureOdtUtil;
  using CapturePerfCtrler =
      NSCam::NSCamFeature::NSFeaturePipe::NSCapture::CapturePerfCtrler;

 public:
  MBOOL init(const Config& cfg);
  MBOOL prepare(const Pack &pack);
  MBOOL process(Callback& cb);
  MINT32 queryMainFrameIndex() {return main_frame_idx_;}

 private:
  void parseMeta(const Pack &pack);
  void prepareComposer();
  void prepareFaceRelight();
  void calToneMatrix();
  void setExifInfo();
  void dumpTuning();
  void odtReadBackPrivate();
  void odtHack(const Pack &pack);
  void aaaDebug();
  void remapMultiWB();

 public:
  Core();
  ~Core();

 private:
  MUINT32 algo_;
  MSize raw_size_;
  MSize yuv_size_;
  MSize me_yuv_size_;
  MINT32 frame_cnt_;
  MINT32 capture_frame_cnt_;
  MINT32 sensor_id_;
  MBOOL flash_;
  MBOOL is_rgbw_;
  MBOOL is_ufbc_;
  bool bpc_en_;

  IMetadata* hal_meta_out_;
  mcam::IImageBuffer* raw_out_;

  MUINT8 base_ccm_matrix_idx_;
  ICore::MSTMParam mstm_param_ = {};
  bool is_offline_awb_;

 private:
  std::shared_ptr<JobQueue<void()>> major_queue_;
  std::shared_ptr<JobQueue<void()>> minor_queue_;
  std::shared_ptr<IWarp> warp_processor_;
  std::shared_ptr<IFefm> fefm_processor_;
  std::shared_ptr<IIsp> isp_processor_;
  std::shared_ptr<ITuning> tuning_provider_;

 private:
  std::shared_ptr<NSImgStream::IImgStream> imgstream_;

 private:
  Pack bss_pack_;
  std::vector<Pack> ref_pack_;

  std::shared_ptr<BaseFrameProcessor> base_frame_processor_;
  std::vector<std::shared_ptr<RefFrameProcessor>> ref_frame_processor_;

  MUINT8 last_frame_idx_;

  std::shared_ptr<FrameComposer> composer_;

  MINT32 unique_key_;

  MINT32 bss_frame_idx_;
  MINT32 main_frame_idx_;
  std::list<MINT32> l_frame_idx_;

  MINT32 bayer_order_;

  std::shared_ptr<CapturePerfCtrler> perf_ctrler_;
  std::shared_ptr<CaptureOdtUtil> odt_;

  std::shared_ptr<IReusedBufMgr> wpeo_buf_pool_;

  // face relighting
  MBOOL fr_en_ = MFALSE;
  std::shared_ptr<FR::IFaceRelight> fr_processor_;

  // add for odt
  MINT32 bss_frame_idx_odt_;
  MINT32 ob_offset_odt_[4];
  std::vector<std::pair<MINT32, struct AeSetting>> ae_setting_odt_;
};  // class Core
};  // namespace aicapture
};  // namespace NSCam

#endif  // FEATURE_AICAPTURE_CORE_76_INCLUDE_CORE_H_
