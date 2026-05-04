/* Copyright Statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein
 * is confidential and proprietary to MediaTek Inc. and/or its licensors.
 * Without the prior written permission of MediaTek inc. and/or its licensors,
 * any reproduction, modification, use or disclosure of MediaTek Software,
 * and information contained herein, in whole or in part, shall be strictly
 * prohibited.
 *
 * MediaTek Inc. (C) 2021. All rights reserved.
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

#ifndef FEATURE_AICAPTURE_MODULE_76_ISP_INCLUDE_ISP_H_
#define FEATURE_AICAPTURE_MODULE_76_ISP_INCLUDE_ISP_H_

#include <mtkcam-core/hw/imgstream/IImgStream.h>

#include <mtkcam-interfaces/isphal/IHalISPAdapter.h>
#include <mtkcam-interfaces/isphal/IspTuningMeta.h>
#include <tuning_mapping/cam_idx_struct_ext.h>

#include <memory>
#include <vector>

#include "IBuf.h"
#include "IIsp.h"

namespace NSCam {
namespace aicapture {
class Isp : public IIsp {
 public:
  explicit Isp(const IIsp::Config &cfg);
  ~Isp() {}

 public:
  MBOOL processBssR2Y(const BssR2YPack& pack);
  MBOOL processBssYuv(const BssYuvPack& pack);
  MBOOL processBssYuvTnc(const BssYuvTncPack& pack);
  MBOOL processRefR2Y(const RefR2YPack& pack);
  MBOOL processRefYuv(const RefYuvPack& pack);
  MBOOL processPreBPC(const PreBPCPack& pack);
  MBOOL processAFLSC(const AFLSCPack& pack);
  MBOOL processBeforeMSTM(const BeforeMSTMPack& pack);
  MBOOL preprocessLSC();
  void waitLSCPreprocess();

 public:
  size_t getImgsysStatSize() const;
  size_t getImgsysMetaSize(const MSize& timgiSize) const;

 private:
  struct P2ISPPack {
    // input image buffer
    mcam::IImageBuffer* timgi_raw;
    mcam::IImageBuffer* timgo_raw;
    mcam::IImageBuffer* timgi_yuv;
    mcam::IImageBuffer* imgi_yuv;
    mcam::IImageBuffer* tnci;

    // output image buffer
    mcam::IImageBuffer* img3o;
    mcam::IImageBuffer* img2o;
    mcam::IImageBuffer* tncso;

    IMetadata* app_meta_in;
    IMetadata* hal_meta_in;
    IMetadata* app_meta_out;
    IMetadata* hal_meta_out;

    vector<int>* ccm_matrix;

    MINT32 hlr_hdr_ratio = -1;
    MINT32 dgn_gain = -1;

    MBOOL need_update_fd = false;

    MINT32 unique_key;
    NSIspTuning::EStage_T stage;
  };
  MBOOL processP2ISP(const P2ISPPack& pack);

  MBOOL prepareImgParams(
      NSImgStream::ImgParams* p_param,
      IImageBuffer* tuning,
      const P2ISPPack& pack);

  std::shared_ptr<IBuf> prepareTuning(
      const P2ISPPack& pack);

  std::shared_ptr<MtkCameraFaceMetadata> updateFD(
      const P2ISPPack& pack);

  MVOID setPortInfo(
      NSImgStream::PortInfo* p_port_info,
      IImageBuffer* image_buffer,
      const MUINT32 port_idx);
  MVOID dumpPortInfo(
      const NSImgStream::PortInfo& port_info,
      const MBOOL& is_out = false);

  MVOID debugP2ISP(const P2ISPPack& pack);

 private:
  MVOID setP2ISPInfo();

  std::shared_ptr<IBuf> allocateTuning(const MSize& timgiSize);

 private:
  IIsp::Config cfg_;

  std::shared_ptr<NSImgStream::IImgStream> imgstream_;

  std::shared_ptr<mtk::ispcf::IHalISPAdapter> isphal_;

  std::shared_ptr<CaptureOdtUtil> odt_;

  mtk_isp_buf_info isphal_info_;

  std::condition_variable cv_;
};  // class Isp
};  // namespace aicapture
};  // namespace NSCam

#endif  // FEATURE_AICAPTURE_MODULE_76_ISP_INCLUDE_ISP_H_
