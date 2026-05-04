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
 * MediaTek Inc. (C) 2018. All rights reserved.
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

#ifndef FEATURE_CORE_FEATUREPIPE_VSDOF_DEPTHMAP_5_5_BUFFERSIZEMGR_BASEBUFFERSIZEMGR_H_
#define FEATURE_CORE_FEATUREPIPE_VSDOF_DEPTHMAP_5_5_BUFFERSIZEMGR_BASEBUFFERSIZEMGR_H_

#include "mtkcam-interfaces/def/common.h"
#include "mtkcam-interfaces/feature/stereo/hal/StereoArea.h"
#include "mtkcam-interfaces/feature/stereo/hal/stereo_common.h"

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace NSDepthMap {

// base class for buffer size mgr
class BaseBufferSizeMgr {
 public:
  using SCENARIO_T = StereoHAL::ENUM_STEREO_SCENARIO;
  using StereoArea = StereoHAL::StereoArea;

  virtual ~BaseBufferSizeMgr() {}

  struct BaseBufferSize {
    BaseBufferSize() : m_scenario(StereoHAL::eSTEREO_SCENARIO_RECORD) {}
    explicit BaseBufferSize(const SCENARIO_T& s) : m_scenario(s) {}
    // scenario
    SCENARIO_T m_scenario;
  };

  struct P1BufferSize : public BaseBufferSize {
    P1BufferSize() {}
    explicit P1BufferSize(const SCENARIO_T& s) : BaseBufferSize(s) {}
    //
    void debug() const;
    // P1 Hal Buffer (only query size for check)
    MSize mMAIN1_FE_SIZE;
    MSize mMAIN2_FE_SIZE;
    MSize mMAIN1_DEPTH_SIZE;
    MSize mMAIN2_DEPTH_SIZE;
    uint32_t mMAIN1_FE_STRIDE = 0;
    uint32_t mMAIN2_FE_STRIDE = 0;
    uint32_t mMAIN1_DEPTH_STRIDE = 0;
    uint32_t mMAIN2_DEPTH_STRIDE = 0;
  };

  struct FEFMBufferSize : public BaseBufferSize {
    FEFMBufferSize() {}
    explicit FEFMBufferSize(const SCENARIO_T& s) : BaseBufferSize(s) {}
    //
    void debug() const;
    // FEInput
    StereoArea mFEB_INPUT_SIZE_MAIN1;
    StereoArea mFEB_INPUT_SIZE_MAIN1_NONSLANT;
    StereoArea mFEB_INPUT_SIZE_MAIN2;
    StereoArea mFEB_INPUT_SIZE_MAIN2_NONSLANT;
    StereoArea mFEC_INPUT_SIZE_MAIN1;
    StereoArea mFEC_INPUT_SIZE_MAIN2;
  };

  struct N3DBufferSize : public BaseBufferSize {
    N3DBufferSize() {}
    explicit N3DBufferSize(const SCENARIO_T& s) : BaseBufferSize(s) {}
    //
    void debug() const;
    //
    StereoArea mWARP_IMG_SIZE;
    StereoArea mWARP_MASK_SIZE;
    StereoArea mWARP_MAP_SIZE_MAIN2;
  };

  struct DVSBufferSize : public BaseBufferSize {
    DVSBufferSize() {}
    explicit DVSBufferSize(const SCENARIO_T& s) : BaseBufferSize(s) {}
    //
    void debug() const;
    //
    StereoArea mDV_LR_SIZE;
    StereoArea mCFM_SIZE;
    StereoArea mNOC_SIZE;
    StereoArea mCFM_NONSLANT_SIZE;
    StereoArea mNOC_NONSLANT_SIZE;
  };

  struct DVPBufferSize : public BaseBufferSize {
    DVPBufferSize() {}
    explicit DVPBufferSize(const SCENARIO_T& s) : BaseBufferSize(s) {}
    //
    void debug() const;
    //
    StereoArea mASF_CRM_SIZE;
    StereoArea mASF_HF_SIZE;
    StereoArea mASF_RD_SIZE;
    StereoArea mDMW_SIZE;
  };

  struct DLDepthBufferSize : public BaseBufferSize {
    DLDepthBufferSize() {}
    explicit DLDepthBufferSize(const SCENARIO_T& s) : BaseBufferSize(s) {}
    //
    void debug() const;
    //
    StereoArea mDLDEPTH_SIZE;
    StereoArea mDLDEPTH_SIZE_NONSLANT;
  };

  struct GFBufferSize : public BaseBufferSize {
    GFBufferSize() {}
    explicit GFBufferSize(const SCENARIO_T& s) : BaseBufferSize(s) {}
    //
    void debug() const;
    //
    StereoArea mDEPTHMAP_SIZE;
    StereoArea mDMBG_SIZE;
    MSize mGFAFOUT_SIZE;
  };

 public:
  virtual const P1BufferSize& getP1() = 0;
  virtual const FEFMBufferSize& getFEFM() = 0;
  virtual const N3DBufferSize& getN3D() = 0;
  virtual const DVSBufferSize& getDVS() = 0;
  virtual const DVPBufferSize& getDVP() = 0;
  virtual const DLDepthBufferSize& getDLDepth() = 0;
  virtual const GFBufferSize& getGF() = 0;

  virtual const size_t getTuningBufPoolSize() = 0;
  virtual const void setTuningBufPoolSize(size_t sz) = 0;
};

}  // namespace NSDepthMap
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam

#endif  // FEATURE_CORE_FEATUREPIPE_VSDOF_DEPTHMAP_5_5_BUFFERSIZEMGR_BASEBUFFERSIZEMGR_H_
