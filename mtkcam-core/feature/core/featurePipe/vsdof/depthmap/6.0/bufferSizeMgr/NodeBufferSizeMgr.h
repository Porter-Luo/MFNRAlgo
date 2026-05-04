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

#ifndef FEATURE_CORE_FEATUREPIPE_VSDOF_DEPTHMAP_6_0_BUFFERSIZEMGR_NODEBUFFERSIZEMGR_H_
#define FEATURE_CORE_FEATUREPIPE_VSDOF_DEPTHMAP_6_0_BUFFERSIZEMGR_NODEBUFFERSIZEMGR_H_

#include <memory>

#include "mtkcam-interfaces/def/common.h"
#include "mtkcam-interfaces/feature/stereo/hal/stereo_common.h"

#include "6.0/bufferSizeMgr/BaseBufferSizeMgr.h"

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace NSDepthMap {

class DepthMapPipeUsage;

// control all the buffer size in VSDOF
class NodeBufferSizeMgr : public BaseBufferSizeMgr {
 public:
  explicit NodeBufferSizeMgr(const DepthMapPipeUsage& usage);
  virtual ~NodeBufferSizeMgr();

 public:
  struct NodeP1BufferSize : public BaseBufferSizeMgr::P1BufferSize {
    NodeP1BufferSize() {}
    explicit NodeP1BufferSize(const SCENARIO_T& scenario);
  };

  struct NodeRootBufferSize : public BaseBufferSizeMgr::RootBufferSize {
    NodeRootBufferSize() {}
    NodeRootBufferSize(const DepthMapPipeUsage& usage,
                       const SCENARIO_T& scenario);
  };

  struct NodeFEFMBufferSize : public BaseBufferSizeMgr::FEFMBufferSize {
    NodeFEFMBufferSize() {}
    NodeFEFMBufferSize(const DepthMapPipeUsage& usage,
                       const SCENARIO_T& scenario);
  };

  struct NodeN3DBufferSize : public BaseBufferSizeMgr::N3DBufferSize {
    NodeN3DBufferSize() {}
    explicit NodeN3DBufferSize(const SCENARIO_T& scenario);
  };

  struct NodeWPEBufferSize : public BaseBufferSizeMgr::WPEBufferSize {
    NodeWPEBufferSize() {}
    explicit NodeWPEBufferSize(const SCENARIO_T& scenario);
  };

  struct NodeDVSBufferSize : public BaseBufferSizeMgr::DVSBufferSize {
    NodeDVSBufferSize() {}
    explicit NodeDVSBufferSize(const SCENARIO_T& scenario);
  };

  struct NodeDVPBufferSize : public BaseBufferSizeMgr::DVPBufferSize {
    NodeDVPBufferSize() {}
    explicit NodeDVPBufferSize(const SCENARIO_T& scenario);
  };

  struct NodeGFBufferSize : public BaseBufferSizeMgr::GFBufferSize {
    NodeGFBufferSize() {}
    explicit NodeGFBufferSize(const SCENARIO_T& scenario);
  };

  struct NodeDLDepthBufferSize : public BaseBufferSizeMgr::DLDepthBufferSize {
    NodeDLDepthBufferSize() {}
    explicit NodeDLDepthBufferSize(const SCENARIO_T& scenario);
  };

  struct NodeSlantBufferSize : public BaseBufferSizeMgr::SlantBufferSize {
    NodeSlantBufferSize() {}
    explicit NodeSlantBufferSize(const SCENARIO_T& scenario);
  };

  virtual const BaseBufferSizeMgr::P1BufferSize& getP1() { return mP1Size; }

  virtual const BaseBufferSizeMgr::RootBufferSize& getRoot() {
    return mRootSize;
  }
  virtual const BaseBufferSizeMgr::FEFMBufferSize& getFEFM() {
    return mFEFMSize;
  }
  virtual const BaseBufferSizeMgr::N3DBufferSize& getN3D() { return mN3DSize; }
  virtual const BaseBufferSizeMgr::WPEBufferSize& getWPE() { return mWPESize; }
  virtual const BaseBufferSizeMgr::DVSBufferSize& getDVS() { return mDVSSize; }
  virtual const BaseBufferSizeMgr::DVPBufferSize& getDVP() { return mDVPSize; }
  virtual const BaseBufferSizeMgr::GFBufferSize& getGF() { return mGFSize; }
  virtual const BaseBufferSizeMgr::DLDepthBufferSize& getDLDepth() {
    return mDLDepthSize;
  }
  virtual const BaseBufferSizeMgr::SlantBufferSize& getSlant() {
    return mSlantSize;
  }
  virtual const void setTuningBufPoolSize(size_t size) {
    mTuningBufPoolSize = size;
  }
  virtual const size_t getTuningBufPoolSize() { return mTuningBufPoolSize; }

 private:
  const DepthMapPipeUsage& mPipeUsage;

  NodeP1BufferSize mP1Size;
  NodeRootBufferSize mRootSize;
  NodeFEFMBufferSize mFEFMSize;
  NodeN3DBufferSize mN3DSize;
  NodeWPEBufferSize mWPESize;
  NodeDVSBufferSize mDVSSize;
  NodeDVPBufferSize mDVPSize;
  NodeGFBufferSize mGFSize;
  NodeDLDepthBufferSize mDLDepthSize;
  NodeSlantBufferSize mSlantSize;
  size_t mTuningBufPoolSize = 0;
};

}  // namespace NSDepthMap
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam

#endif  // FEATURE_CORE_FEATUREPIPE_VSDOF_DEPTHMAP_6_0_BUFFERSIZEMGR_NODEBUFFERSIZEMGR_H_
