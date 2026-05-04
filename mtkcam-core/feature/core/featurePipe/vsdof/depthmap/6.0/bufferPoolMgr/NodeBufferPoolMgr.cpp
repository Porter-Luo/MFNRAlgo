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

#define LOG_TAG "DepthMapPipe/NodeBufferPoolMgr"

#include "6.0/bufferPoolMgr/NodeBufferPoolMgr.h"

#include <algorithm>
#include <future>
#include <memory>
#include <queue>
#include <thread>
#include <utility>
#include <vector>

#include "mtkcam-interfaces/feature/stereo/hal/stereo_size_provider.h"
#include "mtkcam-interfaces/feature/stereo/pipe/IDepthMapPipe.h"

#include "6.0/utils/Log.h"
#include "6.0/DepthMapPipeNode.h"
#include "6.0/DepthMapPipeUtils.h"
#include "6.0/DepthMapPipeType.h"
#include "6.0/bufferPoolMgr/NodeBufferHandler.h"
#include "6.0/bufferSizeMgr/NodeBufferSizeMgr.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_SFPIPE_DEPTH);

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace NSDepthMap {

uint32_t queryStrideInPixels(const uint32_t& fmt,
                             const uint32_t& i,
                             const uint32_t& width) {
  return  Utils::Format::queryPlaneWidthInPixels(fmt, i, width) *
          Utils::Format::queryPlaneBitsPerPixel(fmt, i) / 8;
}

NodeBufferPoolMgr::NodeBufferPoolMgr(
        const PipeNodeBitSet& bitset,
        const DepthMapPipeUsage& usage,
        const std::shared_ptr<NodeBufferSizeMgr>& manager,
        const std::shared_ptr<BufferCountPolicy>& policy)
    : m_node_bit_set(bitset),
      m_pipe_usage(usage),
      m_buffer_size_mgr(manager),
      m_buf_count_policy(policy),
      m_odt_coefficient(m_pipe_usage.needOdt() ? 3 : 1) {
  CAM_ULOGM_TAGLIFE("NodeBufferPoolMgr::ctor");
  if (!this->initializeBufferPool()) {
    VSDOF_LOGE("Failed to initialize buffer pool set! Cannot continue..");
    uninit();
    return;
  }
  this->buildImageBufferPoolMap();
  this->buildBufferTypeMap();
  VSDOF_LOGI("ctor, this:%p", this);
}

NodeBufferPoolMgr::~NodeBufferPoolMgr() {
  CAM_ULOGM_TAGLIFE("NodeBufferPoolMgr::dtor");
  uninit();
  VSDOF_LOGI("dtor, this:%p", this);
}

void NodeBufferPoolMgr::uninit() {
  TRACE_FUNC_ENTER();
  // destroy buffer pools
  // ----------------------TUNING section----------------------------- //
  FatImageBufferPool::destroy(mTuningBufPool);
  // ----------------------CTRLMETA section--------------------------- //
  FatImageBufferPool::destroy(mCtrlMetaBufPool);
  // ----------------------Root section------------------------------- //
  FatImageBufferPool::destroy(mRootOISDisplacement_Main1);
  FatImageBufferPool::destroy(mRootOISDisplacement_Main2);
  // ----------------------FEFM section------------------------------- //
  FatImageBufferPool::destroy(mFE_DS2_BufPool_Main1);
  FatImageBufferPool::destroy(mFE_DS2_BufPool_Main2);
  FatImageBufferPool::destroy(mFEBInBufPool_Main1);
  FatImageBufferPool::destroy(mFEBInBufPool_Main2);
  FatImageBufferPool::destroy(mFEOB_BufPool);
  FatImageBufferPool::destroy(mFEOC_BufPool);
  FatImageBufferPool::destroy(mFMOB_BufPool);
  FatImageBufferPool::destroy(mFMOC_BufPool);
  FatImageBufferPool::destroy(mFECInBufPool_Main1);
  FatImageBufferPool::destroy(mFECInBufPool_Main2);
  FatImageBufferPool::destroy(mFEFMWarpMapBufPool_Main1);
  FatImageBufferPool::destroy(mFEFMWarpMapBufPool_Main2);
  // ----------------------WPE section-------------------------------- //
  FatImageBufferPool::destroy(mWarpImgBufPool_Main1);
  FatImageBufferPool::destroy(mWarpImgBufPool_Main2);
  FatImageBufferPool::destroy(mWarpMaskBufPool_Main1);
  FatImageBufferPool::destroy(mWarpMaskBufPool_Main2);
  FatImageBufferPool::destroy(mWarpMapBufPool_Main1);
  FatImageBufferPool::destroy(mWarpMapBufPool_Main2);
  // ----------------------DPE section-------------------------------- //
  FatImageBufferPool::destroy(mCFMImgBufPool);
  FatImageBufferPool::destroy(mNOCImgBufPool);
  FatImageBufferPool::destroy(mHISTImgBufPool);
  // ----------------------DVP section-------------------------------- //
  FatImageBufferPool::destroy(mASFCRMImgBufPool);
  FatImageBufferPool::destroy(mASFHFImgBufPool);
  FatImageBufferPool::destroy(mWMFRDImgBufPool);
  FatImageBufferPool::destroy(mDMWImgBufPool);
  // ----------------------GF section-------------------------------- //
  FatImageBufferPool::destroy(mGFAFOutImgBufPool);
  FatImageBufferPool::destroy(mInternalDMBGImgBufPool);
  FatImageBufferPool::destroy(mInternalSwHwOptDepthImgBufPool);
  // ----------------------ME section-------------------------------- //
  FatImageBufferPool::destroy(mMeWarpMapBufPool);
  FatImageBufferPool::destroy(mWarpPreImgBufPool_Main1);
  FatImageBufferPool::destroy(mWarpPreDLDepthImgBufPool);
  // ----------------------DLDEpth section--------------------------- //
  FatImageBufferPool::destroy(mInternalDLDepthImgBufPool);
  FatImageBufferPool::destroy(mInternalDLCFMImgBufPool);
  // ----------------------Slant section----------------------------- //
  FatImageBufferPool::destroy(mCFMImgBufPool_NonSlant);
  FatImageBufferPool::destroy(mNOCImgBufPool_NonSlant);
  FatImageBufferPool::destroy(mInternalDLDepthImgBufPool_NonSlant);
  FatImageBufferPool::destroy(mInternalDLCFMImgBufPool_NonSlant);
  FatImageBufferPool::destroy(mSlantNOCWarpMapBufPool);
  FatImageBufferPool::destroy(mSlantCFMWarpMapBufPool);
  FatImageBufferPool::destroy(mSlantDLDepthWarpMapBufPool);
  FatImageBufferPool::destroy(mSlantDLCFMWarpMapBufPool);
  // ----------------------Static section--------------------------- //
  uninitStaticBuffers();

  TRACE_FUNC_EXIT();
}

SmartFatImageBuffer NodeBufferPoolMgr::request(const BufferID_T& id) {
  TRACE_FUNC_ENTER();
  const auto& it = mIonBufMap.find(id);
  if (it != mIonBufMap.end()) {
    TIME_THREHOLD(10, "request ION buffer id=%d %s", id, onDumpBIDToName(id));
    return it->second->request();
  }
  TRACE_FUNC_EXIT();
  return SFBuf();
}

SmartGraphicBuffer NodeBufferPoolMgr::requestGB(const BufferID_T& id) {
  TRACE_FUNC_ENTER();
  const auto& it = mGraBufMap.find(id);
  if (it != mGraBufMap.end()) {
    TIME_THREHOLD(10, "request GB buffer id=%d %s", id, onDumpBIDToName(id));
    return it->second->request();
  }
  TRACE_FUNC_EXIT();
  return SGBuf();
}

SmartFatImageBuffer NodeBufferPoolMgr::requestTB(const BufferID_T& id) {
  TRACE_FUNC_ENTER();
  const auto& it = mTunBufMap.find(id);
  if (it != mTunBufMap.end()) {
    TIME_THREHOLD(10, "request TUN buffer id=%d %s", id, onDumpBIDToName(id));
    return it->second->request();
  }
  TRACE_FUNC_EXIT();
  return SFBuf();
}

mcam::IImageBuffer* NodeBufferPoolMgr::requestStaticBuffer(
    const BufferID_T& id) {
  TRACE_FUNC_ENTER();
  if (mStaticBufMap.count(id) > 0) {
    TIME_THREHOLD(10, "request STA buffer id=%d %s", id, onDumpBIDToName(id));
    return mStaticBufMap.at(id).get();
  }
  TRACE_FUNC_EXIT();
  return nullptr;
}

bool NodeBufferPoolMgr::requestGBs(const BufferID_T& id,
                                   std::vector<mcam::IImageBuffer*>& vBuffers) {
  TRACE_FUNC_ENTER();
  const auto& it = mGraBufMap.find(id);
  if (it != mGraBufMap.end()) {
    GBPoolPtr& pool = it->second;
    GraphicBufferPool::CONTAINER_TYPE poolContents = pool->getPoolContents();
      for (auto& handle : poolContents) {
        if (std::find(vBuffers.begin(), vBuffers.end(),
                      handle->mImageBuffer.get()) == vBuffers.end()) {
          vBuffers.push_back(handle->mImageBuffer.get());
        }
      }
  }
  TRACE_FUNC_EXIT();
  return true;
}

BufferPoolHandlerPtr NodeBufferPoolMgr::createBufferPoolHandler() {
  return std::make_shared<NodeBufferHandler>(getPtr(), m_pipe_usage);
}

bool NodeBufferPoolMgr::queryBufferType(const BufferID_T& id, BufType& type) {
  TRACE_FUNC_ENTER();
  const auto& it = mBufTypeMap.find(id);
  if (it != mBufTypeMap.end()) {
    type = it->second;
    return true;
  }
  TRACE_FUNC_EXIT();
  return false;
}

bool NodeBufferPoolMgr::initializeBufferPool() {
  CAM_ULOGM_TAGLIFE("NodeBufferPoolMgr::initializeBufferPool");
  TRACE_FUNC_ENTER();
  bool bRet = true;
  // more +1 for static buffers
  std::queue<std::future<bool> > __futures;
  // std::future<bool> vFutures[eDPETHMAP_PIPE_NODE_SIZE + 1];
  // size_t index = 0;

  // Tuning buffer pool
  __futures.push(std::async(
        std::launch::async, &NodeBufferPoolMgr::initTuningBufferPool, this));
  // Ctrl Meta buffer pool
  __futures.push(std::async(
        std::launch::async, &NodeBufferPoolMgr::initCtrlMetaBufferPool, this));
  // Root buffer pool
  if (m_node_bit_set.test(eDPETHMAP_PIPE_NODEID_ROOT)) {
    __futures.push(std::async(
        std::launch::async, &NodeBufferPoolMgr::initRootBufferPool, this));
  }
  // FEFM buffer pool
  if (m_node_bit_set.test(eDPETHMAP_PIPE_NODEID_FEFM)) {
    __futures.push(std::async(
        std::launch::async, &NodeBufferPoolMgr::initFEFMBufferPool, this));
  }
  // N3D buffer pool
  if (m_node_bit_set.test(eDPETHMAP_PIPE_NODEID_N3D))
    __futures.push(std::async(
        std::launch::async, &NodeBufferPoolMgr::initN3DBufferPool, this));
  // WPE buffer pool
  if (m_node_bit_set.test(eDPETHMAP_PIPE_NODEID_WPE))
    __futures.push(std::async(
        std::launch::async, &NodeBufferPoolMgr::initWPEBufferPool, this));
  // DVS buffer pool
  if (m_node_bit_set.test(eDPETHMAP_PIPE_NODEID_DVS)) {
    __futures.push(std::async(
        std::launch::async, &NodeBufferPoolMgr::initDVSBufferPool, this));
  }
  // DVP buffer pool
  if (m_node_bit_set.test(eDPETHMAP_PIPE_NODEID_DVP)) {
    __futures.push(std::async(
        std::launch::async, &NodeBufferPoolMgr::initDVPBufferPool, this));
  }
  // GF buffer pool
  if (m_node_bit_set.test(eDPETHMAP_PIPE_NODEID_GF))
    __futures.push(std::async(
        std::launch::async, &NodeBufferPoolMgr::initGFBufferPool, this));
  // DLDEPTH buffer pool
  if (m_node_bit_set.test(eDPETHMAP_PIPE_NODEID_DLDEPTH))
    __futures.push(std::async(
        std::launch::async, &NodeBufferPoolMgr::initDLDepthBufferPool, this));
  // ME buffer pool
  if (m_node_bit_set.test(eDPETHMAP_PIPE_NODEID_ME))
    __futures.push(std::async(
        std::launch::async, &NodeBufferPoolMgr::initMEBufferPool, this));
  // Slant buffer pool
  if (m_node_bit_set.test(eDPETHMAP_PIPE_NODEID_SLANT))
    __futures.push(std::async(
        std::launch::async, &NodeBufferPoolMgr::initSlantBufferPool, this));
  // Static buffers
  __futures.push(std::async(
      std::launch::async, &NodeBufferPoolMgr::initStaticBuffers, this));

  // wait all futures
  while (!__futures.empty()) {
    __futures.front().get();
    __futures.pop();
  }

  TRACE_FUNC_EXIT();
  return bRet;
}

bool NodeBufferPoolMgr::initTuningBufferPool() {
  CAM_ULOGM_TAGLIFE("NodeBufferPoolMgr::initTuningBufferPool");
  TRACE_FUNC_ENTER();
  /**********************************************************************
   * Tuning buffer pools
   **********************************************************************/
  // Tuning : size is queried once in ImgParamTemplateProvider::init();
  CREATE_IMGBUF_POOL(mTuningBufPool, CONCAT(BUFFER_NAME_PREFIX, "TUN"),
                     MSize(m_buffer_size_mgr->getTuningBufPoolSize(), 1),
                     eImgFmt_ISP_TUNING,
                     FatImageBufferPool::USAGE_HW_AND_SW);
  ALLOCATE_BUFFER_POOL(mTuningBufPool, STAGE::STAGE_TYPE_MAX_HW_RUN);

  TRACE_FUNC_EXIT();
  return true;
}

bool NodeBufferPoolMgr::initCtrlMetaBufferPool() {
  CAM_ULOGM_TAGLIFE("NodeBufferPoolMgr::initCtrlMetaBufferPool");
  TRACE_FUNC_ENTER();
  /**********************************************************************
   * Control Meta buffer pools
   **********************************************************************/
  // Control Meta: the buffer size is the size of imgsys_control_meta
  CREATE_IMGBUF_POOL(mCtrlMetaBufPool, CONCAT(BUFFER_NAME_PREFIX, "CtrlMeta"),
                     MSize(sizeof(imgsys_control_meta), 1),
                     eImgFmt_BLOB,
                     FatImageBufferPool::USAGE_HW_AND_SW);
  ALLOCATE_BUFFER_POOL(mCtrlMetaBufPool, STAGE::STAGE_TYPE_MAX_HW_RUN);
  TRACE_FUNC_EXIT();
  return true;
}

bool NodeBufferPoolMgr::initRootBufferPool() {
  CAM_ULOGM_TAGLIFE("NodeBufferPoolMgr::initRootBufferPool");
  TRACE_FUNC_ENTER();
  const auto& rRootSize = m_buffer_size_mgr->getRoot();
  // Main1 OIS Displacement
  CREATE_IMGBUF_POOL(mRootOISDisplacement_Main1,
                     CONCAT(BUFFER_NAME_PREFIX, "OIS_DISP_M"),
                     MSize(rRootSize.mMAIN1_OIS_VECTOR_SIZE.size.w *
                           rRootSize.mMAIN1_OIS_VECTOR_SIZE.size.h *
                           sizeof(double) * 2, 1),
                     eImgFmt_BLOB,
                     FatImageBufferPool::USAGE_SW);
  ALLOCATE_BUFFER_POOL(mRootOISDisplacement_Main1, STAGE::STAGE_TYPE_ROOT);

  // Main2 OIS Displacement
  CREATE_IMGBUF_POOL(mRootOISDisplacement_Main2,
                     CONCAT(BUFFER_NAME_PREFIX, "OIS_DISP_S"),
                     MSize(rRootSize.mMAIN2_OIS_VECTOR_SIZE.size.w *
                           rRootSize.mMAIN2_OIS_VECTOR_SIZE.size.h *
                           sizeof(double) * 2, 1),
                     eImgFmt_BLOB,
                     FatImageBufferPool::USAGE_SW);
  ALLOCATE_BUFFER_POOL(mRootOISDisplacement_Main2, STAGE::STAGE_TYPE_ROOT);
  TRACE_FUNC_EXIT();
  return true;
}

bool NodeBufferPoolMgr::initFEFMBufferPool() {
  CAM_ULOGM_TAGLIFE("NodeBufferPoolMgr::initFEFMBufferPool");
  TRACE_FUNC_ENTER();
  const auto& rFEFMSize    = m_buffer_size_mgr->getFEFM();
  const auto FEB_IN_FORMAT = m_pipe_usage.needF0DS2()
                             ? eImgFmt_Y8 : eImgFmt_MTK_YUV_P012;
  //============================================================================
  // Stage B(1)
  //============================================================================
  {
    const MSize FEB_IN_SIZE   = rFEFMSize.mMAX_FEB_INPUT_SIZE_MAIN1.size;
    const MSize FEO_SIZE      = rFEFMSize.mFEOB.size;
    const MSize FMO_SIZE      = rFEFMSize.mFMOB.size;
    // FE1B_IN
    CREATE_IMGBUF_POOL(mFEBInBufPool_Main1,
                       CONCAT(BUFFER_NAME_PREFIX, "FE1BIn"),
                       FEB_IN_SIZE, FEB_IN_FORMAT,
                       FatImageBufferPool::USAGE_HW);
    // FE2B_IN
    CREATE_IMGBUF_POOL(mFEBInBufPool_Main2,
                       CONCAT(BUFFER_NAME_PREFIX, "FE2BIn"),
                       FEB_IN_SIZE, FEB_IN_FORMAT,
                       FatImageBufferPool::USAGE_HW);
    // FEBO
    CREATE_IMGBUF_POOL(mFEOB_BufPool, CONCAT(BUFFER_NAME_PREFIX, "FEB"),
                       FEO_SIZE, eImgFmt_Y8,
                       FatImageBufferPool::USAGE_HW);
    // FMBO
    CREATE_IMGBUF_POOL(mFMOB_BufPool, CONCAT(BUFFER_NAME_PREFIX, "FMB"),
                       FMO_SIZE, eImgFmt_Y8,
                       FatImageBufferPool::USAGE_HW);
  }

  //============================================================================
  // Stage C(2)
  //============================================================================
  {
    const MSize FEC_IN_SIZE   = rFEFMSize.mMAX_FEC_INPUT_SIZE_MAIN1.size;
    const MSize FEO_SIZE      = rFEFMSize.mFEOC.size;
    const MSize FMO_SIZE      = rFEFMSize.mFMOC.size;

    // FE1C_IN
    CREATE_IMGBUF_POOL(mFECInBufPool_Main1,
                       CONCAT(BUFFER_NAME_PREFIX, "FE1CIn"),
                       FEC_IN_SIZE, eImgFmt_Y8,
                       FatImageBufferPool::USAGE_HW);

    // FE2C_IN
    CREATE_IMGBUF_POOL(mFECInBufPool_Main2,
                       CONCAT(BUFFER_NAME_PREFIX, "FE2CIn"),
                       FEC_IN_SIZE, eImgFmt_Y8,
                       FatImageBufferPool::USAGE_HW);

    // FECO
    CREATE_IMGBUF_POOL(mFEOC_BufPool, CONCAT(BUFFER_NAME_PREFIX, "FEC"),
                       FEO_SIZE, eImgFmt_Y8,
                       FatImageBufferPool::USAGE_HW);
    // FMCO
    CREATE_IMGBUF_POOL(mFMOC_BufPool, CONCAT(BUFFER_NAME_PREFIX, "FMC"),
                       FMO_SIZE, eImgFmt_Y8,
                       FatImageBufferPool::USAGE_HW);
  }

  // WarpMap Main1
  CREATE_IMGBUF_POOL(mFEFMWarpMapBufPool_Main1,
                     CONCAT(BUFFER_NAME_PREFIX, "FEFMWMap_M"),
                     rFEFMSize.mFE_WARP_MAP_SIZE_MAIN1, eImgFmt_WARP_2PLANE,
                     FatImageBufferPool::USAGE_HW_AND_SW);

  // WarpMap Main2
  CREATE_IMGBUF_POOL(mFEFMWarpMapBufPool_Main2,
                     CONCAT(BUFFER_NAME_PREFIX, "FEFMWMap_S"),
                     rFEFMSize.mFE_WARP_MAP_SIZE_MAIN2, eImgFmt_WARP_2PLANE,
                     FatImageBufferPool::USAGE_HW_AND_SW);

  // ODT flow, FEFM needs extra buffer
  // times 2 as buffer pool share BID
  ALLOCATE_BUFFER_POOL(mFEOB_BufPool, STAGE::STAGE_TYPE_FEFMO);
  ALLOCATE_BUFFER_POOL(mFEOC_BufPool, STAGE::STAGE_TYPE_FEFMO);
  ALLOCATE_BUFFER_POOL(mFMOB_BufPool, STAGE::STAGE_TYPE_FEFMO);
  ALLOCATE_BUFFER_POOL(mFMOC_BufPool, STAGE::STAGE_TYPE_FEFMO);

  // FEB/FEC_Input buffer pool- ALLOCATE buffers
  ALLOCATE_BUFFER_POOL(mFEBInBufPool_Main1, STAGE::STAGE_TYPE_FEIN);
  ALLOCATE_BUFFER_POOL(mFEBInBufPool_Main2, STAGE::STAGE_TYPE_FEIN);
  ALLOCATE_BUFFER_POOL(mFECInBufPool_Main1, STAGE::STAGE_TYPE_FEIN);
  ALLOCATE_BUFFER_POOL(mFECInBufPool_Main2, STAGE::STAGE_TYPE_FEIN);

  ALLOCATE_BUFFER_POOL(mFEFMWarpMapBufPool_Main1, STAGE::STAGE_TYPE_FEIN);
  ALLOCATE_BUFFER_POOL(mFEFMWarpMapBufPool_Main2, STAGE::STAGE_TYPE_FEIN);
  //
  if (m_pipe_usage.needF0DS2()) {
    const MSize scaleSize = rFEFMSize.mMAX_TRAW_DS_SIZE.size;
    CREATE_IMGBUF_POOL(mFE_DS2_BufPool_Main1,
                       CONCAT(BUFFER_NAME_PREFIX, "FE_DS2_M"),
                       scaleSize, FEB_IN_FORMAT,
                       FatImageBufferPool::USAGE_HW_AND_SW);
    CREATE_IMGBUF_POOL(mFE_DS2_BufPool_Main2,
                       CONCAT(BUFFER_NAME_PREFIX, "FE_DS2_S"),
                       scaleSize, FEB_IN_FORMAT,
                       FatImageBufferPool::USAGE_HW_AND_SW);

    ALLOCATE_BUFFER_POOL(mFE_DS2_BufPool_Main1, STAGE::STAGE_TYPE_FEIN);
    ALLOCATE_BUFFER_POOL(mFE_DS2_BufPool_Main2, STAGE::STAGE_TYPE_FEIN);
  }
  TRACE_FUNC_EXIT();
  return true;
}

bool NodeBufferPoolMgr::initN3DBufferPool() {
  CAM_ULOGM_TAGLIFE("NodeBufferPoolMgr::initN3DBufferPool");
  TRACE_FUNC_ENTER();
  if (!m_pipe_usage.isN3DLearningMode()) {
    const auto& rN3DSize = m_buffer_size_mgr->getN3D();
    // Wmap_S
    CREATE_IMGBUF_POOL(mWarpMapBufPool_Main2,
                      CONCAT(BUFFER_NAME_PREFIX, "WPEWMap_S"),
                      rN3DSize.mWARP_MAP_SIZE_MAIN2, eImgFmt_WARP_2PLANE,
                      FatImageBufferPool::USAGE_HW_AND_SW);
    ALLOCATE_BUFFER_POOL(mWarpMapBufPool_Main2, STAGE::STAGE_TYPE_N3D);
  }
  TRACE_FUNC_EXIT();
  return true;
}

bool NodeBufferPoolMgr::initWPEBufferPool() {
  CAM_ULOGM_TAGLIFE("NodeBufferPoolMgr::initWPEBufferPool");
  const auto& rWPESize = m_buffer_size_mgr->getWPE();
  // MV_Y
  CREATE_IMGBUF_POOL(mWarpImgBufPool_Main1,
                     CONCAT(BUFFER_NAME_PREFIX, "WarpImg_M"),
                     rWPESize.mWARP_IMG_SIZE, eImgFmt_NV12,
                     FatImageBufferPool::USAGE_HW);
  // Wmap_M
  CREATE_IMGBUF_POOL(mWarpMapBufPool_Main1,
                     CONCAT(BUFFER_NAME_PREFIX, "WPEWMap_M"),
                     rWPESize.mWARP_MAP_SIZE_MAIN1, eImgFmt_WARP_2PLANE,
                     FatImageBufferPool::USAGE_HW_AND_SW);
  // MASK_M
  CREATE_IMGBUF_POOL(mWarpMaskBufPool_Main1,
                     CONCAT(BUFFER_NAME_PREFIX, "WPEMask_M"),
                     rWPESize.mWARP_MASK_SIZE, eImgFmt_Y8,
                     FatImageBufferPool::USAGE_HW);
  // SV_Y
  CREATE_IMGBUF_POOL(mWarpImgBufPool_Main2,
                     CONCAT(BUFFER_NAME_PREFIX, "WarpImg_S"),
                     rWPESize.mWARP_IMG_SIZE, eImgFmt_NV12,
                     FatImageBufferPool::USAGE_HW);
  // MASK_S
  CREATE_IMGBUF_POOL(mWarpMaskBufPool_Main2,
                     CONCAT(BUFFER_NAME_PREFIX, "WPEMask_S"),
                     rWPESize.mWARP_MASK_SIZE, eImgFmt_Y8,
                     FatImageBufferPool::USAGE_HW);

  ALLOCATE_BUFFER_POOL(mWarpMapBufPool_Main1, STAGE::STAGE_TYPE_WPE);
  ALLOCATE_BUFFER_POOL(mWarpImgBufPool_Main1, STAGE::STAGE_TYPE_WPE_LOOP);
  ALLOCATE_BUFFER_POOL(mWarpImgBufPool_Main2, STAGE::STAGE_TYPE_WPE_LOOP);
  ALLOCATE_BUFFER_POOL(mWarpMaskBufPool_Main1, STAGE::STAGE_TYPE_WPE);
  ALLOCATE_BUFFER_POOL(mWarpMaskBufPool_Main2, STAGE::STAGE_TYPE_WPE);

  return true;
}

bool NodeBufferPoolMgr::initDVSBufferPool() {
  CAM_ULOGM_TAGLIFE("NodeBufferPoolMgr::initDVSBufferPool");
  TRACE_FUNC_ENTER();
  const auto& rDVSSize = m_buffer_size_mgr->getDVS();
  // CFM
  CREATE_IMGBUF_POOL(mCFMImgBufPool, CONCAT(BUFFER_NAME_PREFIX, "CFM"),
                     rDVSSize.mCFM_SIZE, eImgFmt_Y8,
                     FatImageBufferPool::USAGE_HW_AND_SW);
  // NOC
  CREATE_IMGBUF_POOL(mNOCImgBufPool, CONCAT(BUFFER_NAME_PREFIX, "NOC"),
                     rDVSSize.mNOC_SIZE, eImgFmt_Y8,
                     FatImageBufferPool::USAGE_HW_AND_SW);
  // HIST
  CREATE_IMGBUF_POOL(mHISTImgBufPool, CONCAT(BUFFER_NAME_PREFIX, "HIST"),
                     rDVSSize.mHIST_SIZE, eImgFmt_STA_4BYTE,
                     FatImageBufferPool::USAGE_HW_AND_SW);
  // allocate
  ALLOCATE_BUFFER_POOL(mCFMImgBufPool, STAGE::STAGE_TYPE_DVS);
  ALLOCATE_BUFFER_POOL(mHISTImgBufPool, STAGE::STAGE_TYPE_DVS);
  if (m_pipe_usage.isUnprocessedDepthMode()) {
    ALLOCATE_BUFFER_POOL(mNOCImgBufPool, STAGE::STAGE_TYPE_DVS_LOOP);
  } else {
    ALLOCATE_BUFFER_POOL(mNOCImgBufPool, STAGE::STAGE_TYPE_DVS);
  }
  TRACE_FUNC_EXIT();
  return true;
}

bool NodeBufferPoolMgr::initDVPBufferPool() {
  CAM_ULOGM_TAGLIFE("NodeBufferPoolMgr::initDVPBufferPool");
  TRACE_FUNC_ENTER();
  const auto& rDVPSize = m_buffer_size_mgr->getDVP();
  // ASF_CRM
  CREATE_IMGBUF_POOL(mASFCRMImgBufPool, CONCAT(BUFFER_NAME_PREFIX, "ASFCRM"),
                     rDVPSize.mASF_CRM_SIZE, eImgFmt_Y8,
                     FatImageBufferPool::USAGE_HW);
  // ASF HF
  CREATE_IMGBUF_POOL(mASFHFImgBufPool, CONCAT(BUFFER_NAME_PREFIX, "ASFHF"),
                     rDVPSize.mASF_HF_SIZE, eImgFmt_Y8,
                     FatImageBufferPool::USAGE_HW);
  // WMF RD
  CREATE_IMGBUF_POOL(mWMFRDImgBufPool, CONCAT(BUFFER_NAME_PREFIX, "WMFRD"),
                     rDVPSize.mWMF_RD_SIZE, eImgFmt_Y8,
                     FatImageBufferPool::USAGE_HW);
  // DMW
  CREATE_IMGBUF_POOL(mDMWImgBufPool, CONCAT(BUFFER_NAME_PREFIX, "DMW"),
                     rDVPSize.mDMW_SIZE, eImgFmt_Y8,
                     FatImageBufferPool::USAGE_HW);
  // allocate
  ALLOCATE_BUFFER_POOL(mASFCRMImgBufPool, STAGE::STAGE_TYPE_DVP);
  ALLOCATE_BUFFER_POOL(mWMFRDImgBufPool, STAGE::STAGE_TYPE_DVP);
  if (m_pipe_usage.isHwHoleFilledMode()) {
    if (m_pipe_usage.isWMFOn()) {
      ALLOCATE_BUFFER_POOL(mASFHFImgBufPool, STAGE::STAGE_TYPE_DVP);
      ALLOCATE_BUFFER_POOL(mDMWImgBufPool, STAGE::STAGE_TYPE_DVP_LOOP);
    } else {
      ALLOCATE_BUFFER_POOL(mASFHFImgBufPool, STAGE::STAGE_TYPE_DVP_LOOP);
      ALLOCATE_BUFFER_POOL(mDMWImgBufPool, STAGE::STAGE_TYPE_DVP);
    }
  } else {
    ALLOCATE_BUFFER_POOL(mASFHFImgBufPool, STAGE::STAGE_TYPE_DVP);
    ALLOCATE_BUFFER_POOL(mDMWImgBufPool, STAGE::STAGE_TYPE_DVP);
  }
  TRACE_FUNC_EXIT();
  return true;
}

bool NodeBufferPoolMgr::initGFBufferPool() {
  CAM_ULOGM_TAGLIFE("NodeBufferPoolMgr::initGFBufferPool");
  TRACE_FUNC_ENTER();
  const auto& rGFSize = m_buffer_size_mgr->getGF();
  const MSize szDMBGSize = rGFSize.mDMBG_SIZE;
  const MSize szDepthMapSize = rGFSize.mDEPTHMAP_SIZE;
  const MSize szGFAFOutSize = rGFSize.mGFAFOUT_SIZE;
  // GFAF (GF1)
  CREATE_IMGBUF_POOL(mGFAFOutImgBufPool, CONCAT(BUFFER_NAME_PREFIX, "GFAFO"),
                     szGFAFOutSize, eImgFmt_BLOB,
                     FatImageBufferPool::USAGE_SW);
  ALLOCATE_BUFFER_POOL(mGFAFOutImgBufPool, STAGE::STAGE_TYPE_GF);
  // GF (GF2)
  if (m_pipe_usage.isSwOptimizedMode() ||
      m_pipe_usage.isHwOptimizedMode()) {
    CREATE_IMGBUF_POOL(mInternalSwHwOptDepthImgBufPool,
                       CONCAT(BUFFER_NAME_PREFIX, "SwHwOptDepth"),
                       szDepthMapSize,
                       eImgFmt_Y8, FatImageBufferPool::USAGE_SW);
    // 3: preProc + DVGF + postProc
    ALLOCATE_BUFFER_POOL(mInternalSwHwOptDepthImgBufPool,
                         STAGE::STAGE_TYPE_GF_TOTAL);
  } else {
    CREATE_IMGBUF_POOL(mInternalDMBGImgBufPool,
                       CONCAT(BUFFER_NAME_PREFIX, "DMBG"),
                       szDMBGSize, eImgFmt_Y8, FatImageBufferPool::USAGE_SW);
    // 3: preProc + DVGF + postProc
    ALLOCATE_BUFFER_POOL(mInternalDMBGImgBufPool, STAGE::STAGE_TYPE_GF_TOTAL);
  }
  TRACE_FUNC_EXIT();
  return true;
}

bool NodeBufferPoolMgr::initDLDepthBufferPool() {
  CAM_ULOGM_TAGLIFE("NodeBufferPoolMgr::initDLDepthBufferPool");
  TRACE_FUNC_ENTER();
  const auto& rDLDepthSize = m_buffer_size_mgr->getDLDepth();
  const MSize szDLDepthSize = rDLDepthSize.mDLDEPTH_SIZE;
  const MSize szDLDepthSize_NonSlant = rDLDepthSize.mDLDEPTH_SIZE_NONSLANT;
  // DLDepth
  CREATE_IMGBUF_POOL(mInternalDLDepthImgBufPool,
                     CONCAT(BUFFER_NAME_PREFIX , "DLDepth"),
                     szDLDepthSize, eImgFmt_Y8,
                     FatImageBufferPool::USAGE_HW_AND_SW);
  // DLCFM
  CREATE_IMGBUF_POOL(mInternalDLCFMImgBufPool,
                     CONCAT(BUFFER_NAME_PREFIX, "DLCFM"),
                     szDLDepthSize, eImgFmt_Y8,
                     FatImageBufferPool::USAGE_HW_AND_SW);
  // allocate
  ALLOCATE_BUFFER_POOL(mInternalDLDepthImgBufPool,
                       STAGE::STAGE_TYPE_DLDEPTH_LOOP);
  ALLOCATE_BUFFER_POOL(mInternalDLCFMImgBufPool, STAGE::STAGE_TYPE_DLDEPTH);
  TRACE_FUNC_EXIT();
  return true;
}

bool NodeBufferPoolMgr::initMEBufferPool() {
  CAM_ULOGM_TAGLIFE("NodeBufferPoolMgr::initMEBufferPool");
  TRACE_FUNC_ENTER();
  const auto& rWPESize = m_buffer_size_mgr->getWPE();
  const auto& rDLDepthSize = m_buffer_size_mgr->getDLDepth();
  const auto& scen = m_pipe_usage.getStereoScenario();
  const MSize szMVYSize = rWPESize.mWARP_IMG_SIZE;
  const MSize szDLDepthSize = rDLDepthSize.mDLDEPTH_SIZE;

  const auto pSizeProvder = IStereoSizeProvider::getInstance();
  const MSize szMeMap = pSizeProvder->getBufferSize(E_ME_WARP_MAP, scen);

  // Rotated MeMap
  CREATE_IMGBUF_POOL(mMeWarpMapBufPool,
                     CONCAT(BUFFER_NAME_PREFIX, "MeWMap"),
                     szMeMap, eImgFmt_WARP_2PLANE,
                     FatImageBufferPool::USAGE_HW_AND_SW);
  // Warped Pre-MV_Y
  CREATE_IMGBUF_POOL(mWarpPreImgBufPool_Main1,
                     CONCAT(BUFFER_NAME_PREFIX, "WarpPre_M"),
                     szMVYSize, eImgFmt_NV12,
                     FatImageBufferPool::USAGE_HW_AND_SW);
  // Warped Pre-DLDepth
  CREATE_IMGBUF_POOL(mWarpPreDLDepthImgBufPool,
                     CONCAT(BUFFER_NAME_PREFIX, "WarpPreDLDepth"),
                     szDLDepthSize, eImgFmt_Y8,
                     FatImageBufferPool::USAGE_HW_AND_SW);
  // allocate
  ALLOCATE_BUFFER_POOL(mWarpPreImgBufPool_Main1, STAGE::STAGE_TYPE_ME);
  ALLOCATE_BUFFER_POOL(mMeWarpMapBufPool, STAGE::STAGE_TYPE_ME);
  ALLOCATE_BUFFER_POOL(mWarpPreDLDepthImgBufPool, STAGE::STAGE_TYPE_ME);
  TRACE_FUNC_EXIT();
  return true;
}

bool NodeBufferPoolMgr::initSlantBufferPool() {
  CAM_ULOGM_TAGLIFE("NodeBufferPoolMgr::initSlantBufferPool");
  TRACE_FUNC_ENTER();
  const auto& rDVSSize = m_buffer_size_mgr->getDVS();
  const auto& rDLDepthSize = m_buffer_size_mgr->getDLDepth();
  const auto& rSlantSize = m_buffer_size_mgr->getSlant();
  const MSize szSlantWarpMapSize = rSlantSize.mSLANT_WARP_MAP_SIZE;

  // non-slant CFM
  CREATE_IMGBUF_POOL(mCFMImgBufPool_NonSlant,
                      CONCAT(BUFFER_NAME_PREFIX, "CFM_NS"),
                      rDVSSize.mCFM_NONSLANT_SIZE, eImgFmt_Y8,
                      FatImageBufferPool::USAGE_HW_AND_SW);
  // non-slant NOC
  CREATE_IMGBUF_POOL(mNOCImgBufPool_NonSlant,
                      CONCAT(BUFFER_NAME_PREFIX, "NOC_NS"),
                      rDVSSize.mNOC_NONSLANT_SIZE, eImgFmt_Y8,
                      FatImageBufferPool::USAGE_HW_AND_SW);
  // Non-Slant DLDepth
  CREATE_IMGBUF_POOL(mInternalDLDepthImgBufPool_NonSlant,
                      CONCAT(BUFFER_NAME_PREFIX, "DLDepth_NS"),
                      rDLDepthSize.mDLDEPTH_SIZE_NONSLANT, eImgFmt_Y8,
                      FatImageBufferPool::USAGE_HW_AND_SW);
  // Non-Slant DLCFM
  CREATE_IMGBUF_POOL(mInternalDLCFMImgBufPool_NonSlant,
                      CONCAT(BUFFER_NAME_PREFIX, "DLCFM_NS"),
                      rDLDepthSize.mDLDEPTH_SIZE_NONSLANT, eImgFmt_Y8,
                      FatImageBufferPool::USAGE_HW_AND_SW);
  // NOC WarpMap
  CREATE_IMGBUF_POOL(mSlantNOCWarpMapBufPool,
                      CONCAT(BUFFER_NAME_PREFIX, "SLANT_NOC_WMAP"),
                      szSlantWarpMapSize, eImgFmt_WARP_2PLANE,
                      FatImageBufferPool::USAGE_HW_AND_SW);

  // CFM WarpMap
  CREATE_IMGBUF_POOL(mSlantCFMWarpMapBufPool,
                      CONCAT(BUFFER_NAME_PREFIX, "SLANT_CFM_WMAP"),
                      szSlantWarpMapSize, eImgFmt_WARP_2PLANE,
                      FatImageBufferPool::USAGE_HW_AND_SW);

  // DLDepth WarpMap
  CREATE_IMGBUF_POOL(mSlantDLDepthWarpMapBufPool,
                      CONCAT(BUFFER_NAME_PREFIX, "SLANT_DLDEPTH_WMAP"),
                      szSlantWarpMapSize, eImgFmt_WARP_2PLANE,
                      FatImageBufferPool::USAGE_HW_AND_SW);

  // DLCFM WarpMap
  CREATE_IMGBUF_POOL(mSlantDLCFMWarpMapBufPool,
                      CONCAT(BUFFER_NAME_PREFIX, "SLANT_DLCFM_WMAP"),
                      szSlantWarpMapSize, eImgFmt_WARP_2PLANE,
                      FatImageBufferPool::USAGE_HW_AND_SW);

  // allocate
  ALLOCATE_BUFFER_POOL(mCFMImgBufPool_NonSlant,
                       STAGE::STAGE_TYPE_SLANT_NOC);
  ALLOCATE_BUFFER_POOL(mNOCImgBufPool_NonSlant,
                       STAGE::STAGE_TYPE_SLANT_NOC_LOOP);
  ALLOCATE_BUFFER_POOL(mInternalDLDepthImgBufPool_NonSlant,
                       STAGE::STAGE_TYPE_SLANT_DLDEPTH_LOOP);
  ALLOCATE_BUFFER_POOL(mInternalDLCFMImgBufPool_NonSlant,
                       STAGE::STAGE_TYPE_SLANT_DLDEPTH);
  ALLOCATE_BUFFER_POOL(mSlantNOCWarpMapBufPool,
                       STAGE::STAGE_TYPE_SLANT_NOC);
  ALLOCATE_BUFFER_POOL(mSlantCFMWarpMapBufPool,
                       STAGE::STAGE_TYPE_SLANT_NOC);
  ALLOCATE_BUFFER_POOL(mSlantDLDepthWarpMapBufPool,
                       STAGE::STAGE_TYPE_SLANT_DLDEPTH);
  ALLOCATE_BUFFER_POOL(mSlantDLCFMWarpMapBufPool,
                       STAGE::STAGE_TYPE_SLANT_DLDEPTH);
  TRACE_FUNC_EXIT();
  return true;
}

bool NodeBufferPoolMgr::initStaticBuffers() {
  CAM_ULOGM_TAGLIFE("NodeBufferPoolMgr::initStaticBuffers");
  TRACE_FUNC_ENTER();
  if (!m_pipe_usage.isN3DLearningMode()) {
    if (m_pipe_usage.isDpeP4On()) {
      createDV_LR();
    }
    if (m_pipe_usage.isHwGFOn()) {
      createIIR();
    }
  }
  TRACE_FUNC_EXIT();
  return true;
}

bool NodeBufferPoolMgr::createDV_LR() {
  CAM_ULOGM_TAGLIFE("NodeBufferPoolMgr::createDV_LR");
  TRACE_FUNC_ENTER();
  const auto& rDVSSize = m_buffer_size_mgr->getDVS();
  const auto format = eImgFmt_Y8;
  const uint32_t usage = mcam::eBUFFER_USAGE_SW_READ_OFTEN |
                         mcam::eBUFFER_USAGE_SW_WRITE_OFTEN |
                         mcam::eBUFFER_USAGE_HW_CAMERA_READWRITE;
  mcam::IImageBufferAllocator::ImgParam imgParam(format, rDVSSize.mDV_LR_SIZE,
                                                 usage);

#define ALLOCATE_AND_LOCK_BUF(buf, bufName)                                 \
  buf = mcam::IImageBufferAllocator::alloc(BUFFER_NAME_PREFIX,              \
                                           bufName, imgParam);              \
  if (buf == nullptr) {                                                     \
    VSDOF_LOGE("failed to allocate %s", #buf);                              \
    return MFALSE;                                                          \
  }                                                                         \
  buf->lockBuf(bufName, usage);                                             \
  VSDOF_LOGI("Create Static Buffer, " #buf " size=%dx%d format=%x ",        \
              buf->getImgSize().w, buf->getImgSize().h,                     \
              buf->getImgFormat());
  //
  ALLOCATE_AND_LOCK_BUF(mDV_L, "STATIC_DV_L");
  ALLOCATE_AND_LOCK_BUF(mDV_R, "STATIC_DV_R");
#undef ALLOCATE_AND_LOCK_BUF
  //
  TRACE_FUNC_EXIT();
  return true;
}

bool NodeBufferPoolMgr::createIIR() {
  CAM_ULOGM_TAGLIFE("NodeBufferPoolMgr::createIIR");
  TRACE_FUNC_ENTER();
  const auto& rGFSize = m_buffer_size_mgr->getGF();
  const auto format = eImgFmt_Y8;
  const uint32_t usage = mcam::eBUFFER_USAGE_SW_READ_OFTEN |
                         mcam::eBUFFER_USAGE_SW_WRITE_OFTEN |
                         mcam::eBUFFER_USAGE_HW_CAMERA_READWRITE;
  mcam::IImageBufferAllocator::ImgParam imgParam(format, rGFSize.mIIR_SIZE,
                                                 usage);

#define ALLOCATE_AND_LOCK_BUF(buf, bufName)                                 \
  buf = mcam::IImageBufferAllocator::alloc(BUFFER_NAME_PREFIX,              \
                                           bufName, imgParam);              \
  if (buf == nullptr) {                                                     \
    VSDOF_LOGE("failed to allocate %s", #buf);                              \
    return MFALSE;                                                          \
  }                                                                         \
  buf->lockBuf(bufName, usage);                                             \
  VSDOF_LOGI("Create Static Buffer, " #buf " size=%dx%d format=%x ",        \
              buf->getImgSize().w, buf->getImgSize().h,                     \
              buf->getImgFormat());
  //
  ALLOCATE_AND_LOCK_BUF(mIIR, "STATIC_IIR");
#undef ALLOCATE_AND_LOCK_BUF
  //
  TRACE_FUNC_EXIT();
  return true;
}

void NodeBufferPoolMgr::uninitStaticBuffers() {
  CAM_ULOGM_TAGLIFE("NodeBufferPoolMgr::uninitStaticBuffers");
  TRACE_FUNC_ENTER();
#define UNLOCK_AND_DESTROY_BUF(buf) \
  if (buf) {                        \
    buf->unlockBuf(#buf);           \
  }
  UNLOCK_AND_DESTROY_BUF(mMain1_MASK_M);
  UNLOCK_AND_DESTROY_BUF(mDV_L);
  UNLOCK_AND_DESTROY_BUF(mDV_R);
  UNLOCK_AND_DESTROY_BUF(mIIR);
#undef UNLOCK_AND_DESTROY_BUF
  TRACE_FUNC_EXIT();
}

bool NodeBufferPoolMgr::buildImageBufferPoolMap() {
  TRACE_FUNC_ENTER();
  auto addToIonBufMap = [&](const BufferID_T& id, FBPoolPtr& pool) {
    if (pool) {
      mIonBufMap.emplace(std::make_pair(id, pool));
    }
  };

  auto addToGraBufMap = [&](const BufferID_T& id, GBPoolPtr& pool) {
    if (pool) {
      mGraBufMap.emplace(std::make_pair(id, pool));
    }
  };

  auto addToTunBufMap = [&](const BufferID_T& id, FBPoolPtr& pool) {
    if (pool) {
      mTunBufMap.emplace(std::make_pair(id, pool));
    }
  };

  auto addToStaticMap = [&](const BufferID_T& id, IIBufPtr& ptr) {
    if (ptr) {
      mStaticBufMap.emplace(id, ptr);
    }
  };

  auto Decision = [&](const NodeID_T id) -> bool {
    return m_node_bit_set.test(id);
  };

  // Tuning
  addToTunBufMap(BID_TUNING_IN, mTuningBufPool);

  // Ctrl Meta
  addToIonBufMap(BID_CTRLMETA_IN, mCtrlMetaBufPool);

  // Root Part
  if (m_node_bit_set.test(eDPETHMAP_PIPE_NODEID_ROOT)) {
    if (m_pipe_usage.isOISOn()) {
      // OIS Displacement
      addToIonBufMap(BID_ROOT_IN_OIS_MAIN1, mRootOISDisplacement_Main1);
      addToIonBufMap(BID_ROOT_IN_OIS_MAIN2, mRootOISDisplacement_Main2);
    }
  }

  // FEFM Part
  if (Decision(eDPETHMAP_PIPE_NODEID_FEFM)) {
    addToIonBufMap(BID_FEFM_FE1B_INPUT, mFEBInBufPool_Main1);
    addToIonBufMap(BID_FEFM_FE2B_INPUT, mFEBInBufPool_Main2);
    addToIonBufMap(BID_FEFM_OUT_FE1BO, mFEOB_BufPool);
    addToIonBufMap(BID_FEFM_OUT_FE2BO, mFEOB_BufPool);
    addToIonBufMap(BID_FEFM_OUT_FE1CO, mFEOC_BufPool);
    addToIonBufMap(BID_FEFM_OUT_FE2CO, mFEOC_BufPool);
    addToIonBufMap(BID_FEFM_OUT_FMBO_RL, mFMOB_BufPool);
    addToIonBufMap(BID_FEFM_OUT_FMBO_LR, mFMOB_BufPool);
    addToIonBufMap(BID_FEFM_OUT_FMCO_LR, mFMOC_BufPool);
    addToIonBufMap(BID_FEFM_OUT_FMCO_RL, mFMOC_BufPool);
    addToIonBufMap(BID_FEFM_FE1C_INPUT, mFECInBufPool_Main1);
    addToIonBufMap(BID_FEFM_FE2C_INPUT, mFECInBufPool_Main2);
    addToIonBufMap(BID_FEFM_WARPMAP_MAIN1, mFEFMWarpMapBufPool_Main1);
    addToIonBufMap(BID_FEFM_WARPMAP_MAIN2, mFEFMWarpMapBufPool_Main2);

    addToIonBufMap(BID_FEFM_FE1B_INPUT_ODT, mFEBInBufPool_Main1);
    addToIonBufMap(BID_FEFM_FE2B_INPUT_ODT, mFEBInBufPool_Main2);
    addToIonBufMap(BID_FEFM_FE1C_INPUT_ODT, mFECInBufPool_Main1);
    addToIonBufMap(BID_FEFM_FE2C_INPUT_ODT, mFECInBufPool_Main2);
    addToIonBufMap(BID_FEFM_OUT_FE1BO_ODT, mFEOB_BufPool);
    addToIonBufMap(BID_FEFM_OUT_FE2BO_ODT, mFEOB_BufPool);
    addToIonBufMap(BID_FEFM_OUT_FE1CO_ODT, mFEOC_BufPool);
    addToIonBufMap(BID_FEFM_OUT_FE2CO_ODT, mFEOC_BufPool);
    if (m_pipe_usage.needF0DS2()) {
      addToIonBufMap(BID_FEFM_FE_DS2_MAIN1, mFE_DS2_BufPool_Main1);
      addToIonBufMap(BID_FEFM_FE_DS2_MAIN1_ODT, mFE_DS2_BufPool_Main1);
      addToIonBufMap(BID_FEFM_FE_DS2_MAIN2, mFE_DS2_BufPool_Main2);
      addToIonBufMap(BID_FEFM_FE_DS2_MAIN2_ODT, mFE_DS2_BufPool_Main2);
    }
  }
  // N3D
  if (Decision(eDPETHMAP_PIPE_NODEID_N3D)) {
    // Warping Grid
    addToIonBufMap(BID_N3D_IN_WARPMAP_MAIN2, mWarpMapBufPool_Main2);
    addToIonBufMap(BID_N3D_OUT_WARPMAP_MAIN2, mWarpMapBufPool_Main2);
  }
  // WPE
  if (Decision(eDPETHMAP_PIPE_NODEID_WPE)) {
    // MV_Y
    addToIonBufMap(BID_WPE_OUT_MV_Y, mWarpImgBufPool_Main1);
    addToIonBufMap(BID_WPE_OUT_MV_Y_PRE, mWarpImgBufPool_Main1);
    // MASK_M
    addToIonBufMap(BID_WPE_OUT_MASK_M, mWarpMaskBufPool_Main1);
    // SV_Y
    addToIonBufMap(BID_WPE_OUT_SV_Y, mWarpImgBufPool_Main2);
    addToIonBufMap(BID_WPE_OUT_SV_Y_PRE, mWarpImgBufPool_Main2);
    // MASK_S
    addToIonBufMap(BID_WPE_OUT_MASK_S, mWarpMaskBufPool_Main2);
    // WarpMap Main1
    addToIonBufMap(BID_WPE_IN_WARPMAP_MAIN1, mWarpMapBufPool_Main1);
  }
  // DVS Part
  if (Decision(eDPETHMAP_PIPE_NODEID_DVS)) {
    // CFM
    addToIonBufMap(BID_OCC_OUT_CFM_M, mCFMImgBufPool);
    addToIonBufMap(BID_OCC_OUT_CFM_M_PRE, mCFMImgBufPool);
    // NOC
    addToIonBufMap(BID_OCC_OUT_NOC_M, mNOCImgBufPool);
    // HIST
    addToIonBufMap(BID_DVS_OUT_HIST, mHISTImgBufPool);
    //
    if (m_pipe_usage.isSlantCamera() || m_pipe_usage.isOISOn()) {
      // CFM
      addToIonBufMap(BID_OCC_OUT_CFM_M_NONSLANT, mCFMImgBufPool_NonSlant);
      addToIonBufMap(BID_OCC_OUT_CFM_M_NONSLANT_PRE, mCFMImgBufPool_NonSlant);
      // NOC
      addToIonBufMap(BID_OCC_OUT_NOC_M_NONSLANT, mNOCImgBufPool_NonSlant);
      // CFM WarpMap
      addToIonBufMap(BID_SLANT_IN_NOC_WARPMAP, mSlantNOCWarpMapBufPool);
      // NOC WarpMap
      addToIonBufMap(BID_SLANT_IN_CFM_WARPMAP, mSlantCFMWarpMapBufPool);
    }
  }
  // DVP Part
  if (Decision(eDPETHMAP_PIPE_NODEID_DVP)) {
    // ASF_CRM
    addToIonBufMap(BID_ASF_OUT_CRM, mASFCRMImgBufPool);
    // ASF_HF
    addToIonBufMap(BID_ASF_OUT_HF, mASFHFImgBufPool);
    addToIonBufMap(BID_ASF_OUT_HF_PRE, mASFHFImgBufPool);
    // WMF_RD
    addToIonBufMap(BID_WMF_OUT_RD, mWMFRDImgBufPool);
    // DMW
    addToIonBufMap(BID_WMF_OUT_DMW, mDMWImgBufPool);
    addToIonBufMap(BID_WMF_OUT_DMW_PRE, mDMWImgBufPool);
  }
  // GF Part
  if (Decision(eDPETHMAP_PIPE_NODEID_GF)) {
    // GFAFOut
    addToIonBufMap(BID_GFAF_OUT_IMG, mGFAFOutImgBufPool);
    // INTERNAL DMBG
    addToIonBufMap(BID_GF_INTERNAL_DMBG, mInternalDMBGImgBufPool);
    // INTERNAL DEPTHMAP
    addToIonBufMap(BID_GF_INTERNAL_DEPTHMAP, mInternalSwHwOptDepthImgBufPool);
    if (m_pipe_usage.isSwOptimizedMode() || m_pipe_usage.isHwOptimizedMode()) {
      addToIonBufMap(BID_GF_PREPROC_OUT_IMG, mInternalSwHwOptDepthImgBufPool);
      addToIonBufMap(BID_GF_DVGF_OUT_IMG, mInternalSwHwOptDepthImgBufPool);

      addToIonBufMap(BID_GF_PREPROC_OUT_IMG_ODT,
                     mInternalSwHwOptDepthImgBufPool);
      addToIonBufMap(BID_GF_DVGF_OUT_IMG_ODT,
                     mInternalSwHwOptDepthImgBufPool);
    } else {
      addToIonBufMap(BID_GF_PREPROC_OUT_IMG, mInternalDMBGImgBufPool);
      addToIonBufMap(BID_GF_DVGF_OUT_IMG, mInternalDMBGImgBufPool);

      addToIonBufMap(BID_GF_PREPROC_OUT_IMG_ODT, mInternalDMBGImgBufPool);
      addToIonBufMap(BID_GF_DVGF_OUT_IMG_ODT, mInternalDMBGImgBufPool);
    }
  }
  // DLDepth Part
  if (Decision(eDPETHMAP_PIPE_NODEID_DLDEPTH)) {
    // Depth
    addToIonBufMap(BID_DLDEPTH_INTERNAL_DEPTHMAP,
                   mInternalDLDepthImgBufPool);
    addToIonBufMap(BID_DLDEPTH_INTERNAL_DEPTHMAP_PRE,
                   mInternalDLDepthImgBufPool);
    // CFM
    addToIonBufMap(BID_DLDEPTH_OUT_CFM_M, mInternalDLCFMImgBufPool);
    addToIonBufMap(BID_DLDEPTH_OUT_CFM_M_PRE, mInternalDLCFMImgBufPool);
    // Slant Case
    if (m_pipe_usage.isSlantCamera() || m_pipe_usage.isOISOn()) {
      // non-slant depth
      addToIonBufMap(BID_DLDEPTH_INTERNAL_DEPTHMAP_NONSLANT,
                     mInternalDLDepthImgBufPool_NonSlant);
      addToIonBufMap(BID_DLDEPTH_INTERNAL_DEPTHMAP_NONSLANT_PRE,
                     mInternalDLDepthImgBufPool_NonSlant);
      // non-slant CFM
      addToIonBufMap(BID_DLDEPTH_OUT_CFM_M_NONSLANT,
                     mInternalDLCFMImgBufPool_NonSlant);
      addToIonBufMap(BID_DLDEPTH_OUT_CFM_M_NONSLANT_PRE,
                     mInternalDLCFMImgBufPool_NonSlant);
      // DLDepth WarpMap
      addToIonBufMap(BID_SLANT_IN_DLDEPTH_WARPMAP,
                     mSlantDLDepthWarpMapBufPool);
      // DLCFM WarpMap
      addToIonBufMap(BID_SLANT_IN_DLCFM_WARPMAP, mSlantDLCFMWarpMapBufPool);
    }
  }
  // ME Part
  if (Decision(eDPETHMAP_PIPE_NODEID_ME)) {
    addToIonBufMap(BID_ME_IN_WARPMAP, mMeWarpMapBufPool);
    addToIonBufMap(BID_ME_ROT_WARPMAP_MV_Y, mMeWarpMapBufPool);
    addToIonBufMap(BID_ME_ROT_WARPMAP_DLDEPTH_DEPTHMAP, mMeWarpMapBufPool);
    addToIonBufMap(BID_ME_OUT_MV_Y_PRE, mWarpPreImgBufPool_Main1);
    addToIonBufMap(BID_ME_OUT_DLDEPTH_DEPTHMAP_PRE, mWarpPreDLDepthImgBufPool);
  }
  // Static part
  {
    // DV_LR
    if (m_pipe_usage.isDpeP4On()) {
      addToStaticMap(BID_DVS_OUT_DV_L_STATIC, mDV_L);
      addToStaticMap(BID_DVS_OUT_DV_R_STATIC, mDV_R);
    }
    // IIR
    if (m_pipe_usage.isHwGFOn()) {
      addToStaticMap(BID_GF_INTERNAL_IIR_STATIC, mIIR);
    }
  }
  TRACE_FUNC_EXIT();
  return true;
}

bool NodeBufferPoolMgr::buildBufferTypeMap() {
  TRACE_FUNC_ENTER();
  // ion buffer
  for (const auto& it : mIonBufMap) {
    mBufTypeMap.emplace(std::make_pair(it.first, eBUFFER_IMAGE));
  }
  // graphic buffer
  for (const auto& it : mGraBufMap) {
    mBufTypeMap.emplace(std::make_pair(it.first, eBUFFER_GRAPHIC));
  }
  // tuning buffer
  for (const auto& it : mTunBufMap) {
    mBufTypeMap.emplace(std::make_pair(it.first, eBUFFER_TUNING));
  }
  // static buffer
  for (const auto& it : mStaticBufMap) {
    mBufTypeMap.emplace(std::make_pair(it.first, eBUFFER_STATIC));
  }
  TRACE_FUNC_EXIT();
  return true;
}

void NodeBufferPoolMgr::CREATE_IMGBUF_POOL(FBPoolPtr& pool,
                                           const char* name,
                                           const MSize& size,
                                           const EImageFormat& fmt,
                                           const uint32_t& usage) {
  // fill in config info
  PoolConfig config;
  config.size = size;
  config.format = fmt;
  config.usage = usage;
  // create buffer
  pool = FatImageBufferPool::create(name, name, config);
  VSDOF_LOGI("Create FatImageBufferPool:: %s"
             " size=%dx%d format=%x", name, size.w, size.h, fmt);
}

// create GraphicBuffer pool
void NodeBufferPoolMgr::CREATE_GRABUF_POOL(GBPoolPtr& pool,
                                           const char* name,
                                           const MSize& size,
                                           const EImageFormat& fmt,
                                           const uint32_t& usage) {
  // fill in config info
  PoolConfig config;
  config.size = size;
  config.format = fmt;
  config.usage = usage;
  // create buffer
  pool = GraphicBufferPool::create(name, name, config);
  VSDOF_LOGI("Create GraphicBufferPool:: %s"
             " size=%dx%d format=%x", name, size.w, size.h, fmt);
}

// allocate buffer pool
template <typename T>
void NodeBufferPoolMgr::ALLOCATE_BUFFER_POOL(T& pool, const STAGE& stageId) {
  const uint32_t size = m_buf_count_policy->getStageBufCount(stageId);
  VSDOF_LOGI("ALLOCATE_BUFFER_POOL %s ---- %d", pool->getName(), size);
  if (!pool->allocate(size)) {
    VSDOF_LOGE("Allocate %s image buffer failed", pool->getName());
  }
}

}  // namespace NSDepthMap
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam
