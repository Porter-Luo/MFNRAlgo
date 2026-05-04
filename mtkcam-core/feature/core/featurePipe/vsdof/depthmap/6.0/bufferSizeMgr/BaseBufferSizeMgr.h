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

#ifndef FEATURE_CORE_FEATUREPIPE_VSDOF_DEPTHMAP_6_0_BUFFERSIZEMGR_BASEBUFFERSIZEMGR_H_
#define FEATURE_CORE_FEATUREPIPE_VSDOF_DEPTHMAP_6_0_BUFFERSIZEMGR_BASEBUFFERSIZEMGR_H_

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
  using AREA_T = StereoHAL::StereoArea;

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
    // tg crop
    MRect mMAIN1_DEPTH_P1_CROP;
    MRect mMAIN2_DEPTH_P1_CROP;
    MRect mMAIN1_FE_P1_CROP;
    MRect mMAIN2_FE_P1_CROP;
  };

  struct RootBufferSize : public BaseBufferSize {
    RootBufferSize() {}
    explicit RootBufferSize(const SCENARIO_T& s) : BaseBufferSize(s) {}
    //
    void debug() const;
    //
    AREA_T mMAIN1_OIS_VECTOR_SIZE;
    AREA_T mMAIN2_OIS_VECTOR_SIZE;
  };

  struct FEFMBufferSize : public BaseBufferSize {
    FEFMBufferSize() {}
    explicit FEFMBufferSize(const SCENARIO_T& s) : BaseBufferSize(s) {}
    //
    void debug() const;
    AREA_T mMAX_TRAW_DS_SIZE;
    //
    AREA_T mFE_WARP_MAP_SIZE_MAIN1;
    AREA_T mFE_WARP_MAP_SIZE_MAIN2;
    // FEInput
    AREA_T mMAX_FEB_INPUT_SIZE_MAIN1;
    AREA_T mMAX_FEB_INPUT_SIZE_MAIN2;
    AREA_T mMAX_FEC_INPUT_SIZE_MAIN1;
    AREA_T mMAX_FEC_INPUT_SIZE_MAIN2;
    // FEO
    AREA_T mFEOB;
    AREA_T mFEOC;
    // FMO
    AREA_T mFMOB;
    AREA_T mFMOC;
  };

  struct N3DBufferSize : public BaseBufferSize {
    N3DBufferSize() {}
    explicit N3DBufferSize(const SCENARIO_T& s) : BaseBufferSize(s) {}
    //
    void debug() const;
    //
    AREA_T mWARP_MAP_SIZE_MAIN2;
  };

  struct WPEBufferSize : public BaseBufferSize {
    WPEBufferSize() {}
    explicit WPEBufferSize(const SCENARIO_T& s) : BaseBufferSize(s) {}
    //
    void debug() const;
    //
    AREA_T mWARP_IMG_SIZE;
    AREA_T mWARP_MASK_SIZE;
    AREA_T mWARP_MAP_SIZE_MAIN1;
  };

  struct DVSBufferSize : public BaseBufferSize {
    DVSBufferSize() {}
    explicit DVSBufferSize(const SCENARIO_T& s) : BaseBufferSize(s) {}
    //
    void debug() const;
    //
    AREA_T mDV_LR_SIZE;
    AREA_T mCFM_SIZE;
    AREA_T mNOC_SIZE;
    AREA_T mHIST_SIZE;
    AREA_T mCFM_NONSLANT_SIZE;
    AREA_T mNOC_NONSLANT_SIZE;
  };

  struct DVPBufferSize : public BaseBufferSize {
    DVPBufferSize() {}
    explicit DVPBufferSize(const SCENARIO_T& s) : BaseBufferSize(s) {}
    //
    void debug() const;
    //
    AREA_T mASF_CRM_SIZE;
    AREA_T mASF_HF_SIZE;
    AREA_T mWMF_RD_SIZE;
    AREA_T mDMW_SIZE;
  };

  struct DLDepthBufferSize : public BaseBufferSize {
    DLDepthBufferSize() {}
    explicit DLDepthBufferSize(const SCENARIO_T& s) : BaseBufferSize(s) {}
    //
    void debug() const;
    //
    AREA_T mDLDEPTH_SIZE;
    AREA_T mDLDEPTH_SIZE_NONSLANT;
  };

  struct SlantBufferSize : public BaseBufferSize {
    SlantBufferSize() {}
    explicit SlantBufferSize(const SCENARIO_T& s) : BaseBufferSize(s) {}
    //
    void debug() const;
    //
    AREA_T mSLANT_WARP_MAP_SIZE;
  };

  struct GFBufferSize : public BaseBufferSize {
    GFBufferSize() {}
    explicit GFBufferSize(const SCENARIO_T& s) : BaseBufferSize(s) {}
    //
    void debug() const;
    //
    AREA_T mDEPTHMAP_SIZE;
    AREA_T mDMBG_SIZE;
    AREA_T mIIR_SIZE;
    AREA_T mGFAFOUT_SIZE;
  };

 public:
  virtual const P1BufferSize& getP1() = 0;
  virtual const RootBufferSize& getRoot() = 0;
  virtual const FEFMBufferSize& getFEFM() = 0;
  virtual const N3DBufferSize& getN3D() = 0;
  virtual const DVSBufferSize& getDVS() = 0;
  virtual const DVPBufferSize& getDVP() = 0;
  virtual const DLDepthBufferSize& getDLDepth() = 0;
  virtual const GFBufferSize& getGF() = 0;
  virtual const SlantBufferSize& getSlant() = 0;

  virtual const size_t getTuningBufPoolSize() = 0;
  virtual const void setTuningBufPoolSize(size_t sz) = 0;
};

}  // namespace NSDepthMap
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam

#endif  // FEATURE_CORE_FEATUREPIPE_VSDOF_DEPTHMAP_6_0_BUFFERSIZEMGR_BASEBUFFERSIZEMGR_H_
