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

#include "5.5/bufferPoolMgr/NodeBufferPoolMgr.h"

#include <algorithm>
#include <future>
#include <memory>
#include <queue>
#include <thread>
#include <utility>
#include <vector>

#include "mtkcam-interfaces/feature/stereo/hal/stereo_size_provider.h"
#include "mtkcam-interfaces/feature/stereo/pipe/IDepthMapPipe.h"

#include "5.5/utils/Log.h"
#include "5.5/DepthMapPipeNode.h"
#include "5.5/DepthMapPipeUtils.h"
#include "5.5/DepthMapPipeType.h"
#include "5.5/StageExecutionTime.h"
#include "5.5/bufferPoolMgr/NodeBufferHandler.h"
#include "5.5/bufferSizeMgr/NodeBufferSizeMgr.h"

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

// query the FEO buffer size from the input buffer size and block size
// iBufSize: FE input buffer size
// iBlockSize: FE block size
// rFEOSize: FEO buffer size
bool queryFEOBufferSize(const MSize& iBufSize,
                        const uint32_t& iBlockSize,
                        MSize& rFEOSize) {
  if (iBlockSize == 0) {
    VSDOF_LOGE("invalid block size for FEFM");
    return false;
  }
  rFEOSize.w = iBufSize.w / iBlockSize * 40;
  rFEOSize.h = iBufSize.h / iBlockSize;

  VSDOF_LOGI("iBufSize=%dx%d iBlockSize=%d rFEOSize=%dx%d", iBufSize.w,
              iBufSize.h, iBlockSize, rFEOSize.w, rFEOSize.h);
  return true;
}

// query the FMO buffer size from the input FEO buffer size and block
// szFEOBuffer: FEO buffer size
// rFMOSize: FMO buffer size
bool queryFMOBufferSize(const MSize& szFEOBuffer, MSize& rFMOSize) {
  rFMOSize.w = (szFEOBuffer.w / 40) * 2;
  rFMOSize.h = szFEOBuffer.h;
  VSDOF_LOGI("szFEOBuffer=%dx%d rFMOSize=%dx%d", szFEOBuffer.w,
              szFEOBuffer.h, rFMOSize.w, rFMOSize.h);
  return true;
}

NodeBufferPoolMgr::NodeBufferPoolMgr(
        const PipeNodeBitSet& bitset,
        const DepthMapPipeUsage& usage,
        const std::shared_ptr<NodeBufferSizeMgr>& manager)
    : m_node_bit_set(bitset),
      m_pipe_usage(usage),
      m_buffer_size_mgr(manager),
      m_odt_coefficient(m_pipe_usage.needOdt() ? 3 : 1) {
  VSDOF_LOGI("+, this(%p)", this);
  if (!this->initializeBufferPool()) {
    VSDOF_LOGE("Failed to initialize buffer pool set! Cannot continue..");
    uninit();
    return;
  }
  this->buildImageBufferPoolMap();
  this->buildBufferTypeMap();
  VSDOF_LOGI("-");
}

NodeBufferPoolMgr::~NodeBufferPoolMgr() {
  VSDOF_LOGI("+");
  uninit();
  VSDOF_LOGI("-");
}

void NodeBufferPoolMgr::uninit() {
  TRACE_FUNC_ENTER();
  // destroy buffer pools
  // ----------------------TUNING section----------------------------- //
  FatImageBufferPool::destroy(mTuningBufPool);
  // ----------------------FEFM section------------------------------- //
  if (m_node_bit_set.test(eDPETHMAP_PIPE_NODEID_FEFM)) {
    FatImageBufferPool::destroy(mFEOB_BufPool);
    FatImageBufferPool::destroy(mFEOC_BufPool);
    FatImageBufferPool::destroy(mFMOB_BufPool);
    FatImageBufferPool::destroy(mFMOC_BufPool);
    FatImageBufferPool::destroy(mFECInBufPool_Main1);
    FatImageBufferPool::destroy(mFECInBufPool_Main2);
    FatImageBufferPool::destroy(mFEFMWarpMapBufPool_Main1);
    FatImageBufferPool::destroy(mFEFMWarpMapBufPool_Main2);
  }
  // ----------------------WPE section-------------------------------- //
  if (m_node_bit_set.test(eDPETHMAP_PIPE_NODEID_WPE)) {
    FatImageBufferPool::destroy(mWarpImgBufPool_Main1);
    FatImageBufferPool::destroy(mWarpImgBufPool_Main2);
    FatImageBufferPool::destroy(mWarpMaskBufPool_Main2);
    FatImageBufferPool::destroy(mWarpMapBufPool_Main2);
  }
  // ----------------------DPE section-------------------------------- //
  if (m_node_bit_set.test(eDPETHMAP_PIPE_NODEID_DVS)) {
    FatImageBufferPool::destroy(mCFMImgBufPool);
    FatImageBufferPool::destroy(mNOCImgBufPool);
    FatImageBufferPool::destroy(mCFMImgBufPool_NonSlant);
    FatImageBufferPool::destroy(mNOCImgBufPool_NonSlant);
  }
  // ----------------------DVP section-------------------------------- //
  if (m_node_bit_set.test(eDPETHMAP_PIPE_NODEID_DVP)) {
    FatImageBufferPool::destroy(mASFCRMImgBufPool);
    FatImageBufferPool::destroy(mASFRDImgBufPool);
    FatImageBufferPool::destroy(mASFHFImgBufPool);
    FatImageBufferPool::destroy(mDMWImgBufPool);
  }
  // ----------------------GF section-------------------------------- //
  if (m_node_bit_set.test(eDPETHMAP_PIPE_NODEID_GF)) {
    FatImageBufferPool::destroy(mGFAFOutImgBufPool);
    FatImageBufferPool::destroy(mInternalDMBGImgBufPool);
    FatImageBufferPool::destroy(mInternalSwOptDepthImgBufPool);
  }
  // ----------------------ME section-------------------------------- //
  if (m_node_bit_set.test(eDPETHMAP_PIPE_NODEID_ME)) {
    FatImageBufferPool::destroy(mMeWarpMapBufPool);
    FatImageBufferPool::destroy(mWarpPreImgBufPool_Main1);
    FatImageBufferPool::destroy(mWarpPreDLDepthImgBufPool);
  }
  // ----------------------DLDEpth section--------------------------- //
  if (m_node_bit_set.test(eDPETHMAP_PIPE_NODEID_DLDEPTH)) {
    FatImageBufferPool::destroy(mInternalDLDepthImgBufPool);
    FatImageBufferPool::destroy(mInternalDLDepthImgBufPool_NonSlant);
    FatImageBufferPool::destroy(mInternalDLCFMImgBufPool);
    FatImageBufferPool::destroy(mInternalDLCFMImgBufPool_NonSlant);
  }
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
  // FEFM buffer pool
  if (m_node_bit_set.test(eDPETHMAP_PIPE_NODEID_FEFM)) {
    __futures.push(std::async(
        std::launch::async, &NodeBufferPoolMgr::initFEFMBufferPool, this));
  }
  // N3D buffer pool
  if (m_node_bit_set.test(eDPETHMAP_PIPE_NODEID_N3D))
    __futures.push(std::async(
        std::launch::async, &NodeBufferPoolMgr::initN3DWPEBufferPool, this));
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
  TRACE_FUNC_ENTER();
  /**********************************************************************
   * Tuning buffer pools
   **********************************************************************/
  // Tuning : size is queried once in ImgParamTemplateProvider::init()
  CREATE_IMGBUF_POOL(mTuningBufPool, CONCAT(BUFFER_NAME_PREFIX, "TUN"),
                     MSize(m_buffer_size_mgr->getTuningBufPoolSize(), 1),
                     eImgFmt_ISP_TUNING,
                     FatImageBufferPool::USAGE_HW_AND_SW);
  ALLOCATE_BUFFER_POOL(mTuningBufPool, MAX_PER_FRAME_HW_RUN);

  TRACE_FUNC_EXIT();
  return true;
}

bool NodeBufferPoolMgr::initFEFMBufferPool() {
  TRACE_FUNC_ENTER();
  const auto& rFEFMSize = m_buffer_size_mgr->getFEFM();
  /**********************************************************************
   * FE/FM has 3 stage A,B,C, currently only apply 2 stage FEFM: stage=B(1),C(2)
   **********************************************************************/
  // FE/FM buffer pool - stage B
  uint32_t iBlockSize = StereoSettingProvider::fefmBlockSize(1);
  // query the FEO buffer size from FE input buffer size
  const auto areaFE1BIn = rFEFMSize.mFEB_INPUT_SIZE_MAIN1;
  MSize szFEBufSize = areaFE1BIn.contentSize();
  MSize szFEOBufferSize, szFMOBufferSize;
  queryFEOBufferSize(szFEBufSize, iBlockSize, szFEOBufferSize);
  // create buffer pool
  CREATE_IMGBUF_POOL(mFEOB_BufPool, CONCAT(BUFFER_NAME_PREFIX, "FEB"),
                     szFEOBufferSize, eImgFmt_Y8,
                     FatImageBufferPool::USAGE_HW);
  // query the FMO buffer size from FEO size
  queryFMOBufferSize(szFEOBufferSize, szFMOBufferSize);
  // create buffer pool
  CREATE_IMGBUF_POOL(mFMOB_BufPool, CONCAT(BUFFER_NAME_PREFIX, "FMB"),
                     szFMOBufferSize, eImgFmt_Y8,
                     FatImageBufferPool::USAGE_HW);

  // FE/FM buffer pool - stage C
  iBlockSize = StereoSettingProvider::fefmBlockSize(2);
  // query FEO/FMO size and create pool
  szFEBufSize = MSize(szFEBufSize.w / 2, szFEBufSize.h / 2);
  queryFEOBufferSize(szFEBufSize, iBlockSize, szFEOBufferSize);
  CREATE_IMGBUF_POOL(mFEOC_BufPool, CONCAT(BUFFER_NAME_PREFIX, "FEC"),
                     szFEOBufferSize, eImgFmt_Y8,
                     FatImageBufferPool::USAGE_HW);
  queryFMOBufferSize(szFEOBufferSize, szFMOBufferSize);
  CREATE_IMGBUF_POOL(mFMOC_BufPool, CONCAT(BUFFER_NAME_PREFIX, "FMC"),
                     szFMOBufferSize, eImgFmt_Y8,
                     FatImageBufferPool::USAGE_HW);

  // create the FE input buffer pool - stage B (the seocond FE input buffer)
  // FEC Main1 input
  CREATE_IMGBUF_POOL(mFECInBufPool_Main1, CONCAT(BUFFER_NAME_PREFIX, "FE1CIn"),
                     szFEBufSize, eImgFmt_Y8,
                     FatImageBufferPool::USAGE_HW);

  // FEC Main2 input (align with Main1)
  CREATE_IMGBUF_POOL(mFECInBufPool_Main2, CONCAT(BUFFER_NAME_PREFIX, "FE2CIn"),
                     szFEBufSize, eImgFmt_Y8,
                     FatImageBufferPool::USAGE_HW);

  // WarpMap Main1
  CREATE_IMGBUF_POOL(mFEFMWarpMapBufPool_Main1,
                     CONCAT(BUFFER_NAME_PREFIX, "FEFMWMap_M"),
                     MSize(2, 2), eImgFmt_WARP_2PLANE,
                     FatImageBufferPool::USAGE_HW_AND_SW);

  // WarpMap Main2
  CREATE_IMGBUF_POOL(mFEFMWarpMapBufPool_Main2,
                     CONCAT(BUFFER_NAME_PREFIX, "FEFMWMap_S"),
                     MSize(2, 2), eImgFmt_WARP_2PLANE,
                     FatImageBufferPool::USAGE_HW_AND_SW);

  // FEO/FMO buffer pool- ALLOCATE buffers : Main1+Main2 -> two working set
  // ODT flow, FEFM needs extra buffer
  const size_t FEFMO_BUFFER_COUNT =
    2 * m_odt_coefficient * CALC_BUFFER_COUNT(ROOT_RUN_MS + FEFM_RUN_MS +
                                              N3D_RUN_MS + N3D_LEARNING_RUN_MS);
  ALLOCATE_BUFFER_POOL(mFEOB_BufPool, FEFMO_BUFFER_COUNT);
  ALLOCATE_BUFFER_POOL(mFEOC_BufPool, FEFMO_BUFFER_COUNT);
  ALLOCATE_BUFFER_POOL(mFMOB_BufPool, FEFMO_BUFFER_COUNT);
  ALLOCATE_BUFFER_POOL(mFMOC_BufPool, FEFMO_BUFFER_COUNT);

  // FEB/FEC_Input buffer pool- ALLOCATE buffers
  ALLOCATE_BUFFER_POOL(mFECInBufPool_Main1, 2 * m_odt_coefficient);
  ALLOCATE_BUFFER_POOL(mFECInBufPool_Main2, 2 * m_odt_coefficient);

  ALLOCATE_BUFFER_POOL(mFEFMWarpMapBufPool_Main1, 2);
  ALLOCATE_BUFFER_POOL(mFEFMWarpMapBufPool_Main2, 2);

  TRACE_FUNC_EXIT();
  return true;
}

bool NodeBufferPoolMgr::initN3DWPEBufferPool() {
  TRACE_FUNC_ENTER();
  const auto& rN3DSize = m_buffer_size_mgr->getN3D();
  // SW read/write, hw read
  uint32_t usage = mcam::eBUFFER_USAGE_SW_READ_OFTEN |
                   mcam::eBUFFER_USAGE_SW_WRITE_OFTEN |
                   mcam::eBUFFER_USAGE_HW_CAMERA_READ;

  // INIT N3D/WPE output buffer pool
  // MV_Y
  CREATE_IMGBUF_POOL(mWarpImgBufPool_Main1,
                     CONCAT(BUFFER_NAME_PREFIX, "WarpImg_M"),
                     rN3DSize.mWARP_IMG_SIZE, eImgFmt_NV12, usage);
  // SV_Y
  CREATE_IMGBUF_POOL(mWarpImgBufPool_Main2,
                     CONCAT(BUFFER_NAME_PREFIX, "WarpImg_S"),
                     rN3DSize.mWARP_IMG_SIZE, eImgFmt_NV12,
                     FatImageBufferPool::USAGE_HW);
  // MASK_S
  CREATE_IMGBUF_POOL(mWarpMaskBufPool_Main2,
                     CONCAT(BUFFER_NAME_PREFIX, "N3DMask_S"),
                     rN3DSize.mWARP_MASK_SIZE, eImgFmt_Y8,
                     FatImageBufferPool::USAGE_HW);
  // WarpMap
  CREATE_IMGBUF_POOL(mWarpMapBufPool_Main2,
                     CONCAT(BUFFER_NAME_PREFIX, "WPEWMap_S"),
                     rN3DSize.mWARP_MAP_SIZE_MAIN2, eImgFmt_WARP_2PLANE,
                     FatImageBufferPool::USAGE_HW_AND_SW);

  // allocate
  const size_t __bufferCount = CALC_BUFFER_COUNT(N3D_RUN_MS + WPE_RUN_MS +
                                                 DVS_RUN_MS + DVP_RUN_MS);
  ALLOCATE_BUFFER_POOL(mWarpImgBufPool_Main1, __bufferCount);
  ALLOCATE_BUFFER_POOL(mWarpImgBufPool_Main2, __bufferCount);
  ALLOCATE_BUFFER_POOL(mWarpMaskBufPool_Main2, __bufferCount);
  ALLOCATE_BUFFER_POOL(mWarpMapBufPool_Main2, __bufferCount);
  ALLOCATE_BUFFER_POOL(mWarpMaskBufPool_Main2, __bufferCount);

  TRACE_FUNC_EXIT();
  return true;
}

bool NodeBufferPoolMgr::initDVSBufferPool() {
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
  // allocate
  const size_t __bufferCount = CALC_BUFFER_COUNT(DVS_RUN_MS + DLDEPTH_RUN_MS +
                                                 SLANT_RUN_MS + GF_RUN_MS);
  ALLOCATE_BUFFER_POOL(mCFMImgBufPool, __bufferCount);
  ALLOCATE_BUFFER_POOL(mNOCImgBufPool, __bufferCount);

  // slant camera case
  if (m_pipe_usage.isSlantCamera()) {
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
    ALLOCATE_BUFFER_POOL(mCFMImgBufPool_NonSlant, __bufferCount);
    ALLOCATE_BUFFER_POOL(mNOCImgBufPool_NonSlant, __bufferCount);
  }
  TRACE_FUNC_EXIT();
  return true;
}

bool NodeBufferPoolMgr::initDVPBufferPool() {
  TRACE_FUNC_ENTER();
  const auto& rDVPSize = m_buffer_size_mgr->getDVP();
  // ASF_CRM
  CREATE_IMGBUF_POOL(mASFCRMImgBufPool, CONCAT(BUFFER_NAME_PREFIX, "ASFCRM"),
                     rDVPSize.mASF_CRM_SIZE, eImgFmt_Y8,
                     FatImageBufferPool::USAGE_HW);
  // ASF RD
  CREATE_IMGBUF_POOL(mASFRDImgBufPool, CONCAT(BUFFER_NAME_PREFIX, "ASFRD"),
                     rDVPSize.mASF_RD_SIZE, eImgFmt_Y8,
                     FatImageBufferPool::USAGE_HW);
  // ASF HF
  CREATE_IMGBUF_POOL(mASFHFImgBufPool, CONCAT(BUFFER_NAME_PREFIX, "ASFHF"),
                     rDVPSize.mASF_HF_SIZE, eImgFmt_Y8,
                     FatImageBufferPool::USAGE_HW);
  // DMW
  CREATE_IMGBUF_POOL(mDMWImgBufPool, CONCAT(BUFFER_NAME_PREFIX, "DMW"),
                     rDVPSize.mDMW_SIZE, eImgFmt_Y8,
                     FatImageBufferPool::USAGE_HW);
  // allocate
  const size_t __bufferCount = CALC_BUFFER_COUNT(DVP_RUN_MS + GF_RUN_MS);
  ALLOCATE_BUFFER_POOL(mASFCRMImgBufPool, __bufferCount);
  ALLOCATE_BUFFER_POOL(mASFRDImgBufPool, __bufferCount);
  ALLOCATE_BUFFER_POOL(mASFHFImgBufPool, __bufferCount);
  ALLOCATE_BUFFER_POOL(mDMWImgBufPool, __bufferCount);

  TRACE_FUNC_EXIT();
  return true;
}

bool NodeBufferPoolMgr::initGFBufferPool() {
  TRACE_FUNC_ENTER();
  const auto& rGFSize = m_buffer_size_mgr->getGF();
  const MSize szDMBGSize = rGFSize.mDMBG_SIZE;
  const MSize szDepthMapSize = rGFSize.mDEPTHMAP_SIZE;
  const MSize szGFAFOutSize = rGFSize.mGFAFOUT_SIZE;

  const size_t __bufferCount = CALC_BUFFER_COUNT(GF_RUN_MS) + 1;
  // GFAF (GF1)
  CREATE_IMGBUF_POOL(mGFAFOutImgBufPool, CONCAT(BUFFER_NAME_PREFIX, "GFAFO"),
                     szGFAFOutSize, eImgFmt_BLOB,
                     FatImageBufferPool::USAGE_SW);
  ALLOCATE_BUFFER_POOL(mGFAFOutImgBufPool, __bufferCount);
  // GF (GF2)
  if (m_pipe_usage.isSwOptimizedMode()) {
    CREATE_IMGBUF_POOL(mInternalSwOptDepthImgBufPool,
                       CONCAT(BUFFER_NAME_PREFIX, "SwOptDepth"), szDepthMapSize,
                       eImgFmt_Y8, FatImageBufferPool::USAGE_SW);
    ALLOCATE_BUFFER_POOL(mInternalSwOptDepthImgBufPool, __bufferCount);
  } else {
    CREATE_IMGBUF_POOL(mInternalDMBGImgBufPool,
                       CONCAT(BUFFER_NAME_PREFIX, "DMBG"),
                       szDMBGSize, eImgFmt_Y8, FatImageBufferPool::USAGE_SW);
    ALLOCATE_BUFFER_POOL(mInternalDMBGImgBufPool, __bufferCount);
  }
  TRACE_FUNC_EXIT();
  return true;
}

bool NodeBufferPoolMgr::initDLDepthBufferPool() {
  TRACE_FUNC_ENTER();
  const auto& rDLDepthSize = m_buffer_size_mgr->getDLDepth();
  const MSize szDLDepthSize = rDLDepthSize.mDLDEPTH_SIZE;
  const MSize szDLDepthSize_NonSlant = rDLDepthSize.mDLDEPTH_SIZE_NONSLANT;
  const size_t __bufferCount = CALC_BUFFER_COUNT(DLDEPTH_RUN_MS +
                                                 SLANT_RUN_MS + GF_RUN_MS);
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
  ALLOCATE_BUFFER_POOL(mInternalDLDepthImgBufPool, __bufferCount);
  ALLOCATE_BUFFER_POOL(mInternalDLCFMImgBufPool, __bufferCount);
  // Non-slant case
  if (m_pipe_usage.isSlantCamera()) {
    // Non-Slant DLDepth
    CREATE_IMGBUF_POOL(mInternalDLDepthImgBufPool_NonSlant,
                       CONCAT(BUFFER_NAME_PREFIX, "DLDepth_NS"),
                       szDLDepthSize_NonSlant, eImgFmt_Y8,
                       FatImageBufferPool::USAGE_HW_AND_SW);
    // Non-Slant DLCFM
    CREATE_IMGBUF_POOL(mInternalDLCFMImgBufPool_NonSlant,
                       CONCAT(BUFFER_NAME_PREFIX, "DLCFM_NS"),
                       szDLDepthSize_NonSlant, eImgFmt_Y8,
                       FatImageBufferPool::USAGE_HW_AND_SW);
    // allocate
    ALLOCATE_BUFFER_POOL(mInternalDLDepthImgBufPool_NonSlant, __bufferCount);
    ALLOCATE_BUFFER_POOL(mInternalDLCFMImgBufPool_NonSlant, __bufferCount);
  }
  TRACE_FUNC_EXIT();
  return true;
}

bool NodeBufferPoolMgr::initMEBufferPool() {
  TRACE_FUNC_ENTER();
  const auto& rN3DSize = m_buffer_size_mgr->getN3D();
  const auto& rDLDepthSize = m_buffer_size_mgr->getDLDepth();
  const auto& scen = m_pipe_usage.getStereoScenario();
  const MSize szMVYSize = rN3DSize.mWARP_IMG_SIZE;
  const MSize szDLDepthSize = rDLDepthSize.mDLDEPTH_SIZE;

  auto const pSizeProvder = IStereoSizeProvider::getInstance();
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
  const size_t __bufferCount = CALC_BUFFER_COUNT(ME_RUN_MS + DLDEPTH_RUN_MS);
  ALLOCATE_BUFFER_POOL(mWarpPreImgBufPool_Main1, __bufferCount);
  ALLOCATE_BUFFER_POOL(mMeWarpMapBufPool, __bufferCount * 2);
  ALLOCATE_BUFFER_POOL(mWarpPreDLDepthImgBufPool, __bufferCount);
  TRACE_FUNC_EXIT();
  return true;
}

bool NodeBufferPoolMgr::initStaticBuffers() {
  TRACE_FUNC_ENTER();
  // Warp map image params
  const auto format = eImgFmt_WARP_2PLANE;
  const int plane = Utils::Format::queryPlaneCount(format);
  size_t stride[3] = {0, 0, 0};
  size_t boundary[3] = {0, 0, 0};
  const MSize WarpMapSize(2, 2);
  for (unsigned idx = 0; idx < plane; ++idx) {
    stride[idx] = queryStrideInPixels(format, idx, WarpMapSize.w);
  }
  // buffer params
  const int32_t rotAngle = StereoSettingProvider::getModuleRotation();
  SCENARIO_T scenario = m_pipe_usage.getStereoScenario();
  const uint32_t usage = mcam::eBUFFER_USAGE_SW_READ_OFTEN |
                         mcam::eBUFFER_USAGE_SW_WRITE_OFTEN |
                         mcam::eBUFFER_USAGE_HW_CAMERA_READWRITE;
  mcam::IImageBufferAllocator::ImgParam imgParam(format, WarpMapSize, usage);
// allocate & lockBuf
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
  ALLOCATE_AND_LOCK_BUF(mN3DWMap_Main1, "STATIC_N3DWMAP_M");
#undef ALLOCATE_AND_LOCK_BUF
  //
  const auto& rP1Size = m_buffer_size_mgr->getP1();
  const auto& rN3DSize = m_buffer_size_mgr->getN3D();
  // WarpMap for MV_Y, Main1 Depth -> MV_Y
  {
    // input
    const MSize srcImgSize = rP1Size.mMAIN1_DEPTH_SIZE;
    // output
    const MSize dstImgSize = rN3DSize.mWARP_IMG_SIZE.size;
    AlgoSWUtil::GetGridInfo info(mN3DWMap_Main1.get(),
                                 srcImgSize,
                                 MSize(0, 0),
                                 MRect(MPoint(0, 0), MSize(0, 0)),
                                 dstImgSize,
                                 rotAngle);
    if (!AlgoSWUtil::getGrid(info)) {
      VSDOF_LOGE("[WarpMap for MV_Y] failed to getGrid");
      return false;
    }
  }
  // N3D Main1 MASK_M
  if (!createMain1MASK())
    return false;
  if (m_pipe_usage.isDpeP4On()) {
    createDV_LR();
  }

  dumpStaticBuffers();

  TRACE_FUNC_EXIT();
  return true;
}

bool NodeBufferPoolMgr::createDV_LR() {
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

void NodeBufferPoolMgr::uninitStaticBuffers() {
  TRACE_FUNC_ENTER();
#define UNLOCK_AND_DESTROY_BUF(buf) \
  if (buf) {                        \
    buf->unlockBuf(#buf);           \
  }
  UNLOCK_AND_DESTROY_BUF(mN3DWMap_Main1);
  UNLOCK_AND_DESTROY_BUF(mMain1_MASK_M);
  UNLOCK_AND_DESTROY_BUF(mDV_L);
  UNLOCK_AND_DESTROY_BUF(mDV_R);
#undef UNLOCK_AND_DESTROY_BUF
  TRACE_FUNC_EXIT();
}

void NodeBufferPoolMgr::dumpStaticBuffers() {
  if (!GETPROP("vendor.debug.DepthPipe.TO_DUMP_STATIC_BUFFERS"))
    return;

  TRACE_FUNC_ENTER();
  const size_t PATH_SIZE = 1024;
  char filename[PATH_SIZE];
#define DUMP_STATIC_BUF(BID, buf)                                       \
  if (buf) {                                                            \
    memset(filename, 0, sizeof(filename));                              \
    int cx = 0;                                                         \
    cx = snprintf(                                                      \
        filename, PATH_SIZE,                                            \
        "/data/vendor/camera_dump/000000000-0000-0000-main-undef-" #BID \
        "__%dx%d",                                                    \
        buf->getImgSize().w, buf->getImgSize().h);                      \
    buf->saveToFile(filename);                                          \
  }
  DUMP_STATIC_BUF(BID_N3D_OUT_WARPMAP_MAIN1_STATIC, mN3DWMap_Main1);
  DUMP_STATIC_BUF(BID_WPE_OUT_MASK_M_STATIC, mMain1_MASK_M);
#undef DUMP_STATIC_BUF
  TRACE_FUNC_EXIT();
}

bool NodeBufferPoolMgr::createMain1MASK() {
  TRACE_FUNC_ENTER();
  const auto format = eImgFmt_Y8;
  const int plane = Utils::Format::queryPlaneCount(format);
  size_t stride[3] = {0, 0, 0};
  size_t boundary[3] = {0, 0, 0};
  const uint32_t usage = mcam::eBUFFER_USAGE_SW_READ_OFTEN |
                         mcam::eBUFFER_USAGE_SW_WRITE_OFTEN |
                         mcam::eBUFFER_USAGE_HW_CAMERA_READ;
  //
  auto pSizeProvder = IStereoSizeProvider::getInstance();
  StereoArea areaMask_M =
      pSizeProvder->getBufferSize(E_MASK_M_Y, m_pipe_usage.getStereoScenario());
  StereoArea areaMask_M_NONSLANT = pSizeProvder->getBufferSize(
      E_RECT_IN_M, m_pipe_usage.getStereoScenario());
  for (unsigned idx = 0; idx < plane; ++idx) {
    stride[idx] = queryStrideInPixels(format, idx, areaMask_M.size.w);
  }
  mcam::IImageBufferAllocator::ImgParam imgParam(format, areaMask_M.size,
                                                 usage);
  const char* bufName = "STATIC_MASK_M";
  mMain1_MASK_M =
      mcam::IImageBufferAllocator::alloc(BUFFER_NAME_PREFIX,
                                         bufName,
                                         imgParam);
  if (mMain1_MASK_M == nullptr) {
    VSDOF_LOGE("failed to allocate mMain1_MASK_M");
    return false;
  }
  mMain1_MASK_M->lockBuf(bufName, usage);
  AlgoSWUtil::GetMaskInfo maskInfo(mMain1_MASK_M.get(),
                                   areaMask_M_NONSLANT,
                                   areaMask_M,
                                   StereoSettingProvider::getModuleRotation());
  if (!AlgoSWUtil::geneMain1Mask(maskInfo)) {
    VSDOF_LOGE("failed to generate Main1 Mask!");
    return false;
  }
  TRACE_FUNC_EXIT();
  return true;
}

bool NodeBufferPoolMgr::buildImageBufferPoolMap() {
  TRACE_FUNC_ENTER();
  auto addToIonBufMap = [&](const BufferID_T& id, FBPoolPtr& pool) {
    mIonBufMap.emplace(std::make_pair(id, pool));
  };

  auto addToGraBufMap = [&](const BufferID_T& id, GBPoolPtr& pool) {
    mGraBufMap.emplace(std::make_pair(id, pool));
  };

  auto addToTunBufMap = [&](const BufferID_T& id, FBPoolPtr& pool) {
    mTunBufMap.emplace(std::make_pair(id, pool));
  };

  auto addToStaticMap = [&](const BufferID_T& id, IIBufPtr& ptr) {
    mStaticBufMap.emplace(id, ptr);
  };

  // Tuning
  addToTunBufMap(BID_TUNING_IN, mTuningBufPool);

  // FEFM Part
  if (m_node_bit_set.test(eDPETHMAP_PIPE_NODEID_FEFM)) {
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

    addToIonBufMap(BID_FEFM_FE1C_INPUT_ODT, mFECInBufPool_Main1);
    addToIonBufMap(BID_FEFM_FE2C_INPUT_ODT, mFECInBufPool_Main2);
    addToIonBufMap(BID_FEFM_OUT_FE1BO_ODT, mFEOB_BufPool);
    addToIonBufMap(BID_FEFM_OUT_FE2BO_ODT, mFEOB_BufPool);
    addToIonBufMap(BID_FEFM_OUT_FE1CO_ODT, mFEOC_BufPool);
    addToIonBufMap(BID_FEFM_OUT_FE2CO_ODT, mFEOC_BufPool);
  }
  // N3D
  if (m_node_bit_set.test(eDPETHMAP_PIPE_NODEID_N3D)) {
    // MV_Y
    addToIonBufMap(BID_WPE_OUT_MV_Y, mWarpImgBufPool_Main1);
    addToIonBufMap(BID_WPE_OUT_MV_Y_PRE, mWarpImgBufPool_Main1);
    // SV_Y
    addToIonBufMap(BID_WPE_OUT_SV_Y, mWarpImgBufPool_Main2);
    addToIonBufMap(BID_WPE_OUT_SV_Y_PRE, mWarpImgBufPool_Main2);
    // MASK_S
    addToIonBufMap(BID_WPE_OUT_MASK_S, mWarpMaskBufPool_Main2);
    // Warping Grid
    addToIonBufMap(BID_N3D_OUT_WARPMAP_MAIN2, mWarpMapBufPool_Main2);
  }
  // DVS Part
  if (m_node_bit_set.test(eDPETHMAP_PIPE_NODEID_DVS)) {
    // CFM
    addToIonBufMap(BID_OCC_OUT_CFM_M, mCFMImgBufPool);
    addToIonBufMap(BID_OCC_OUT_CFM_M_PRE, mCFMImgBufPool);
    // NOC
    addToIonBufMap(BID_OCC_OUT_NOC_M, mNOCImgBufPool);
    //
    if (m_pipe_usage.isSlantCamera()) {
      // CFM
      addToIonBufMap(BID_OCC_OUT_CFM_M_NONSLANT, mCFMImgBufPool_NonSlant);
      addToIonBufMap(BID_OCC_OUT_CFM_M_NONSLANT_PRE, mCFMImgBufPool_NonSlant);
      // NOC
      addToIonBufMap(BID_OCC_OUT_NOC_M_NONSLANT, mNOCImgBufPool_NonSlant);
    }
  }
  // DVP Part
  if (m_node_bit_set.test(eDPETHMAP_PIPE_NODEID_DVP)) {
    // ASF_CRM
    addToIonBufMap(BID_ASF_OUT_CRM, mASFCRMImgBufPool);
    // ASF_RD
    addToIonBufMap(BID_ASF_OUT_RD, mASFRDImgBufPool);
    // ASF_HF
    addToIonBufMap(BID_ASF_OUT_HF, mASFHFImgBufPool);
    addToIonBufMap(BID_ASF_OUT_HF_PRE, mASFHFImgBufPool);
    // DMW
    addToIonBufMap(BID_WMF_OUT_DMW, mDMWImgBufPool);
    addToIonBufMap(BID_WMF_OUT_DMW_PRE, mDMWImgBufPool);
  }
  // GF Part
  if (m_node_bit_set.test(eDPETHMAP_PIPE_NODEID_GF)) {
    // GFAFOut
    addToIonBufMap(BID_GFAF_OUT_IMG, mGFAFOutImgBufPool);
    // INTERNAL DMBG
    addToIonBufMap(BID_GF_INTERNAL_DMBG, mInternalDMBGImgBufPool);
    // INTERNAL DEPTHMAP
    addToIonBufMap(BID_GF_INTERNAL_DEPTHMAP, mInternalSwOptDepthImgBufPool);
  }
  // DLDepth Part
  if (m_node_bit_set.test(eDPETHMAP_PIPE_NODEID_DLDEPTH)) {
    // Depth
    addToIonBufMap(BID_DLDEPTH_INTERNAL_DEPTHMAP,
                   mInternalDLDepthImgBufPool);
    addToIonBufMap(BID_DLDEPTH_INTERNAL_DEPTHMAP_PRE,
                   mInternalDLDepthImgBufPool);
    // CFM
    addToIonBufMap(BID_DLDEPTH_OUT_CFM_M, mInternalDLCFMImgBufPool);
    addToIonBufMap(BID_DLDEPTH_OUT_CFM_M_PRE, mInternalDLCFMImgBufPool);
    // Slant Case
    if (m_pipe_usage.isSlantCamera()) {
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
    }
  }
  // ME Part
  if (m_node_bit_set.test(eDPETHMAP_PIPE_NODEID_ME)) {
    addToIonBufMap(BID_ME_IN_WARPMAP, mMeWarpMapBufPool);
    addToIonBufMap(BID_ME_ROT_WARPMAP_MV_Y, mMeWarpMapBufPool);
    addToIonBufMap(BID_ME_ROT_WARPMAP_DLDEPTH_DEPTHMAP, mMeWarpMapBufPool);
    addToIonBufMap(BID_ME_OUT_MV_Y_PRE, mWarpPreImgBufPool_Main1);
    addToIonBufMap(BID_ME_OUT_DLDEPTH_DEPTHMAP_PRE, mWarpPreDLDepthImgBufPool);
  }
  // Static part
  {
    addToStaticMap(BID_N3D_OUT_WARPMAP_MAIN1_STATIC, mN3DWMap_Main1);
    addToStaticMap(BID_WPE_OUT_MASK_M_STATIC, mMain1_MASK_M);
    // DV_LR
    if (m_pipe_usage.isDpeP4On()) {
      addToStaticMap(BID_DVS_OUT_DV_L_STATIC, mDV_L);
      addToStaticMap(BID_DVS_OUT_DV_R_STATIC, mDV_R);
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
  config.allocateCB = allocateCB;
  config.releaseCB = releaseCB;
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
  config.allocateCB = allocateCB;
  config.releaseCB = releaseCB;
  // create buffer
  pool = GraphicBufferPool::create(name, name, config);
  VSDOF_LOGI("Create GraphicBufferPool:: %s"
             " size=%dx%d format=%x", name, size.w, size.h, fmt);
}

// allocate buffer pool
template <typename T>
void NodeBufferPoolMgr::ALLOCATE_BUFFER_POOL(T& pool, const uint32_t& size) {
  VSDOF_LOGI("ALLOCATE_BUFFER_POOL %s ---- %d", pool->getName(), size);
  if (!pool->allocate(size)) {
    VSDOF_LOGE("Allocate %s image buffer failed", pool->getName());
  }
}

}  // namespace NSDepthMap
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam
