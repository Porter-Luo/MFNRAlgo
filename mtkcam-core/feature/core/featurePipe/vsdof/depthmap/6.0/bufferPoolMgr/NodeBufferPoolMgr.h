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

#ifndef FEATURE_CORE_FEATUREPIPE_VSDOF_DEPTHMAP_6_0_BUFFERPOOLMGR_NODEBUFFERPOOLMGR_H_
#define FEATURE_CORE_FEATUREPIPE_VSDOF_DEPTHMAP_6_0_BUFFERPOOLMGR_NODEBUFFERPOOLMGR_H_

#define BUFFER_NAME_PREFIX "DMP_"
#define CONCAT(PREFIX, BUF_NAME) PREFIX BUF_NAME

#include <memory>
#include <unordered_map>
#include <vector>

#include "mtkcam-interfaces/def/common.h"
#include "mtkcam-interfaces/feature/stereo/hal/stereo_common.h"

#include "6.0/DepthMapPipeType.h"
#include "6.0/bufferPoolMgr/BaseBufferPoolMgr.h"
#include "6.0/bufferSizeMgr/BaseBufferSizeMgr.h"
#include "6.0/policy/BufferCountPolicy.h"

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace NSDepthMap {

class DepthMapPipeUsage;
class NodeBufferSizeMgr;
class BufferCountPolicy;

// enable_shared_from_this will prevent from multiple shared pointer
// think he is the only owner of this object which will cause multiple
// delete of the object
class NodeBufferPoolMgr
    : public BaseBufferPoolMgr,
      public std::enable_shared_from_this<NodeBufferPoolMgr> {
 public:
  NodeBufferPoolMgr(const PipeNodeBitSet& bitset,
                    const DepthMapPipeUsage& usage,
                    const std::shared_ptr<NodeBufferSizeMgr>& manager,
                    const std::shared_ptr<BufferCountPolicy>& policy);
  virtual ~NodeBufferPoolMgr();

  using SFBuf = BaseBufferPoolMgr::SFBuf;
  using SGBuf = BaseBufferPoolMgr::SGBuf;
  using STBuf = BaseBufferPoolMgr::STBuf;
  using IIBufPtr = BaseBufferPoolMgr::IIBufPtr;

  using FBPoolPtr = BaseBufferPoolMgr::FBPoolPtr;
  using GBPoolPtr = BaseBufferPoolMgr::GBPoolPtr;

  using BufType = BaseBufferPoolMgr::BufType;

  using SCENARIO_T = BaseBufferSizeMgr::SCENARIO_T;
  using AREA_T = BaseBufferSizeMgr::AREA_T;
  using STAGE = StageExecutionTime::eEnumeratorStageType;

  SFBuf request(const BufferID_T& id) override;
  SGBuf requestGB(const BufferID_T& id) override;
  SFBuf requestTB(const BufferID_T& id) override;
  mcam::IImageBuffer* requestStaticBuffer(const BufferID_T& id) override;
  bool requestGBs(const BufferID_T& id,
                  std::vector<mcam::IImageBuffer*>& vBuffers) override;
  bool queryBufferType(const BufferID_T& id, BufType& type) override;
  std::shared_ptr<BaseBufferHandler> createBufferPoolHandler() override;

  // create ImageBuffer pool
  void CREATE_IMGBUF_POOL(FBPoolPtr& pool,
                          const char* name,
                          const MSize& size,
                          const EImageFormat& fmt,
                          const uint32_t& usage);

  // create GraphicBuffer pool
  void CREATE_GRABUF_POOL(GBPoolPtr& pool,
                           const char* name,
                           const MSize& size,
                           const EImageFormat& fmt,
                           const uint32_t& usage);
  // allocate buffer pool
  template <typename T>
  void ALLOCATE_BUFFER_POOL(T& pool, const STAGE& stageId);

  std::shared_ptr<NodeBufferPoolMgr> getPtr() { return shared_from_this(); }

 private:
  // initialize all buffer pool
  bool initializeBufferPool();
  // initialize node's buffer pools
  bool initTuningBufferPool();
  bool initRootBufferPool();
  bool initCtrlMetaBufferPool();
  bool initFEFMBufferPool();
  bool initN3DBufferPool();
  bool initWPEBufferPool();
  bool initDVSBufferPool();
  bool initDVPBufferPool();
  bool initGFBufferPool();
  bool initDLDepthBufferPool();
  bool initMEBufferPool();
  bool initSlantBufferPool();
  bool initStaticBuffers();
  // create DVS P4 buffer pool for DV_L and DV_R
  bool createDV_LR();
  // create DVGF buffer pool for IIR
  bool createIIR();
  // build the mapping between buffer id and image buffer pool
  bool buildImageBufferPoolMap();
  // build the mapping between buffer id and its buffer type
  bool buildBufferTypeMap();
  // destroy all ImageBuffer pool
  void uninit();
  // unlock & delete static buffers
  void uninitStaticBuffers();

 private:
  const DepthMapPipeUsage& m_pipe_usage;

  std::shared_ptr<NodeBufferSizeMgr> m_buffer_size_mgr;

  std::shared_ptr<BufferCountPolicy> m_buf_count_policy;

  // node bit set: indicate which buffer are active
  const PipeNodeBitSet m_node_bit_set;

  // buffer count coefficient
  const int m_odt_coefficient;

  // ion pool mapping
  std::unordered_map<BufferID_T, FBPoolPtr> mIonBufMap;

  // graphic pool mapping
  std::unordered_map<BufferID_T, GBPoolPtr> mGraBufMap;

  // tuning pool mapping
  std::unordered_map<BufferID_T, FBPoolPtr> mTunBufMap;

  // Used to define the buffer type of all buffers inside this bufferPoolMgr,
  std::unordered_map<BufferID_T, BufType> mBufTypeMap;

  // static buffers have only one user
  std::unordered_map<BufferID_T, IIBufPtr> mStaticBufMap;

  // ++++++++++++++++++++ Buffer Pools ++++++++++++++++++++++++++++++++//
  // ----------------------Root section------------------------------- //
  FBPoolPtr mRootOISDisplacement_Main1;
  FBPoolPtr mRootOISDisplacement_Main2;
  // ----------------------FEFM section------------------------------- //
  // tuning
  FBPoolPtr mTuningBufPool;
  // Control Meta
  FBPoolPtr mCtrlMetaBufPool;
  // TRAW DS2 buffer
  FBPoolPtr mFE_DS2_BufPool_Main1;
  FBPoolPtr mFE_DS2_BufPool_Main2;
  // WPE output buffer
  FBPoolPtr mFEBInBufPool_Main1;
  FBPoolPtr mFEBInBufPool_Main2;
  // FEO buffer
  FBPoolPtr mFEOB_BufPool;
  FBPoolPtr mFEOC_BufPool;
  FBPoolPtr mFMOB_BufPool;
  FBPoolPtr mFMOC_BufPool;
  // FE Input Buffer
  FBPoolPtr mFECInBufPool_Main1;
  FBPoolPtr mFECInBufPool_Main2;
  // Warp grid
  FBPoolPtr mFEFMWarpMapBufPool_Main1;
  FBPoolPtr mFEFMWarpMapBufPool_Main2;
  // ----------------------WPE section-------------------------------- //
  // MV_Y
  FBPoolPtr mWarpImgBufPool_Main1;
  // MASK_M
  FBPoolPtr mWarpMaskBufPool_Main1;
  // SV_Y
  FBPoolPtr mWarpImgBufPool_Main2;
  // MASK_S
  FBPoolPtr mWarpMaskBufPool_Main2;
  // Main1 WarpMap (2-plane)
  FBPoolPtr mWarpMapBufPool_Main1;
  // Main2 WarpMap (2-plane)
  FBPoolPtr mWarpMapBufPool_Main2;
  // ----------------------DVS section-------------------------------- //
  FBPoolPtr mCFMImgBufPool;
  FBPoolPtr mNOCImgBufPool;
  FBPoolPtr mHISTImgBufPool;
  // ----------------------DVP section-------------------------------- //
  FBPoolPtr mASFCRMImgBufPool;
  FBPoolPtr mASFHFImgBufPool;
  FBPoolPtr mWMFRDImgBufPool;
  FBPoolPtr mDMWImgBufPool;
  // ----------------------GF section-------------------------------- //
  FBPoolPtr mGFAFOutImgBufPool;
  FBPoolPtr mInternalDMBGImgBufPool;
  FBPoolPtr mInternalSwHwOptDepthImgBufPool;
  // ----------------------ME section-------------------------------- //
  FBPoolPtr mMeWarpMapBufPool;
  FBPoolPtr mWarpPreImgBufPool_Main1;
  FBPoolPtr mWarpPreDLDepthImgBufPool;
  // ----------------------DLDepth section--------------------------- //
  FBPoolPtr mInternalDLDepthImgBufPool;
  FBPoolPtr mInternalDLCFMImgBufPool;
  // ----------------------Slant section----------------------------- //
  FBPoolPtr mCFMImgBufPool_NonSlant;
  FBPoolPtr mNOCImgBufPool_NonSlant;
  FBPoolPtr mInternalDLDepthImgBufPool_NonSlant;
  FBPoolPtr mInternalDLCFMImgBufPool_NonSlant;
  FBPoolPtr mSlantNOCWarpMapBufPool;
  FBPoolPtr mSlantCFMWarpMapBufPool;
  FBPoolPtr mSlantDLDepthWarpMapBufPool;
  FBPoolPtr mSlantDLCFMWarpMapBufPool;
  // ----------------------static section--------------------------- //
  IIBufPtr mMain1_MASK_M = nullptr;
  IIBufPtr mDV_L = nullptr;
  IIBufPtr mDV_R = nullptr;
  IIBufPtr mIIR = nullptr;
};

}  // namespace NSDepthMap
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam

#endif  // FEATURE_CORE_FEATUREPIPE_VSDOF_DEPTHMAP_6_0_BUFFERPOOLMGR_NODEBUFFERPOOLMGR_H_
