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

#define LOG_TAG "DepthMapPipe/DepthMapFlowOption"

#include "6.0/flowOption/DepthMapFlowOption.h"

#include <memory>
#include <utility>

#include "./camera_custom_stereo.h"
#include "./isp_tuning.h"

#include "mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h"
#include "mtkcam-interfaces/def/common.h"
#include "mtkcam-interfaces/feature/stereo/hal/stereo_setting_provider.h"

#include "mtkcam-core/feature/vsdof/providers/fefm_setting_provider/stereo_fefm_setting_provider.h"

#include "6.0/utils/Log.h"
#include "6.0/DepthMapPipe.h"
#include "6.0/DepthMapPipeUsage.h"
#include "6.0/DepthMapPipeNode.h"
#include "6.0/bufferPoolMgr/BaseBufferHandler.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_SFPIPE_DEPTH);

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace NSDepthMap {

DepthMapFlowOption::DepthMapFlowOption(
        const DepthMapPipeUsage& usage,
        const std::shared_ptr<NodeBufferSizeMgr>& bufferSizeMgr,
        const std::shared_ptr<NodeImageSizeMgr>& imgSizeMgr,
        const std::shared_ptr<SensorDataMgr>& DataMgr)
    : m_pipe_usage(usage), m_sensor_data_mgr(DataMgr) {
  CAM_ULOGM_TAGLIFE("DepthMapFlowOption::ctor");
  // make FlowOption owns ImgParamTemplateProvider
  m_param_builder = std::make_unique<ImgParamTemplateProvider>(
      m_pipe_usage, bufferSizeMgr, imgSizeMgr, DataMgr);
  VSDOF_LOGI("ctor, this(%p)", this);
}

DepthMapFlowOption::~DepthMapFlowOption() {
  CAM_ULOGM_TAGLIFE("DepthMapFlowOption::dtor");
  VSDOF_LOGI("dtor, this(%p)", this);
}

bool DepthMapFlowOption::queryPipeNodeBitSet(PipeNodeBitSet& nodeBitSet) {
  TRACE_FUNC_ENTER();
  nodeBitSet.reset();

  auto SetNode = [&](const NodeID_T& node, const bool& value) {
    nodeBitSet.set(node, value);
  };

  // default
  SetNode(eDPETHMAP_PIPE_NODEID_ROOT, 1);
  SetNode(eDPETHMAP_PIPE_NODEID_FEFM, 1);
  SetNode(eDPETHMAP_PIPE_NODEID_N3D, 1);
  SetNode(eDPETHMAP_PIPE_NODEID_WPE, 1);
  SetNode(eDPETHMAP_PIPE_NODEID_DVS, 1);
  // check mode
  SetNode(eDPETHMAP_PIPE_NODEID_DVP, 0);
  SetNode(eDPETHMAP_PIPE_NODEID_GF, 0);
  SetNode(eDPETHMAP_PIPE_NODEID_GFAF, 0);
  SetNode(eDPETHMAP_PIPE_NODEID_ME, 0);
  SetNode(eDPETHMAP_PIPE_NODEID_DLDEPTH, 0);
  SetNode(eDPETHMAP_PIPE_NODEID_SLANT, 0);

  if (m_pipe_usage.isTKVSDoFMode() ||
      m_pipe_usage.isSwOptimizedMode() || m_pipe_usage.isHwOptimizedMode()) {
    // GF/GFAF
    SetNode(eDPETHMAP_PIPE_NODEID_GF, 1);
    SetNode(eDPETHMAP_PIPE_NODEID_GFAF, 1);
    if (m_pipe_usage.isStereoPreview()) {
      // DVP
      SetNode(eDPETHMAP_PIPE_NODEID_DVP, 1);
    } else if (m_pipe_usage.isStereoRecord()) {
      // DLDEPTH
      SetNode(eDPETHMAP_PIPE_NODEID_DLDEPTH, 1);
    }
  } else if (m_pipe_usage.isHwHoleFilledMode()) {
    // DVP
    SetNode(eDPETHMAP_PIPE_NODEID_DVP, 1);
  } else if (m_pipe_usage.isAIDepthHoleFilledMode()) {
    // DLDEPTH
    SetNode(eDPETHMAP_PIPE_NODEID_DLDEPTH, 1);
  } else if (m_pipe_usage.isUnprocessedDepthMode()) {
    // 3rd party
  } else if (m_pipe_usage.isN3DLearningMode()) {
    SetNode(eDPETHMAP_PIPE_NODEID_WPE, 0);
    SetNode(eDPETHMAP_PIPE_NODEID_DVS, 0);
  } else {
    VSDOF_LOGE("invalid FeatureMode");
    return false;
  }

  // ME
  if (m_pipe_usage.isMEOn()) {
    SetNode(eDPETHMAP_PIPE_NODEID_ME, 1);
  }

  if (!m_pipe_usage.isN3DLearningMode() &&
      (m_pipe_usage.isSlantCamera() || m_pipe_usage.isOISOn())) {
    // SLANT
    SetNode(eDPETHMAP_PIPE_NODEID_SLANT, 1);
  }
  TRACE_FUNC_EXIT();
  return true;
}

bool DepthMapFlowOption::buildPipeGraph(DepthMapPipe* pPipe,
                                        const NodeMap_T& nodeMap) {
  CAM_ULOGM_TAGLIFE("DepthMapFlowOption::buildPipeGraph");
  TRACE_FUNC_ENTER();
  DepthMapPipeNode* pRootNode = nullptr;
  DepthMapPipeNode* pFEFMNode = nullptr;
  DepthMapPipeNode* pN3DNode = nullptr;
  DepthMapPipeNode* pWPENode = nullptr;
  DepthMapPipeNode* pDVSNode = nullptr;
  DepthMapPipeNode* pDVPNode = nullptr;
  DepthMapPipeNode* pMENode = nullptr;
  DepthMapPipeNode* pDLDepthNode = nullptr;
  DepthMapPipeNode* pGFNode = nullptr;
  DepthMapPipeNode* pGFAFNode = nullptr;
  DepthMapPipeNode* pSlantNode = nullptr;

  auto FindNode = [&](DepthMapPipeNode*& pNode, const NodeID_T& id) -> void {
    auto search = nodeMap.find(id);
    if (search != nodeMap.end()) {
      pNode = search->second;
    }
  };

  FindNode(pRootNode, eDPETHMAP_PIPE_NODEID_ROOT);
  FindNode(pFEFMNode, eDPETHMAP_PIPE_NODEID_FEFM);
  FindNode(pN3DNode, eDPETHMAP_PIPE_NODEID_N3D);
  FindNode(pWPENode, eDPETHMAP_PIPE_NODEID_WPE);
  FindNode(pDVSNode, eDPETHMAP_PIPE_NODEID_DVS);
  FindNode(pDVPNode, eDPETHMAP_PIPE_NODEID_DVP);
  FindNode(pMENode, eDPETHMAP_PIPE_NODEID_ME);
  FindNode(pDLDepthNode, eDPETHMAP_PIPE_NODEID_DLDEPTH);
  FindNode(pGFNode, eDPETHMAP_PIPE_NODEID_GF);
  FindNode(pGFAFNode, eDPETHMAP_PIPE_NODEID_GFAF);
  FindNode(pSlantNode, eDPETHMAP_PIPE_NODEID_SLANT);

  auto ConnectNode = [&](const DataID_T& id,
                         DepthMapPipeNode*& src,
                         DepthMapPipeNode*& dst) {
    if (src != nullptr && dst != nullptr) {
      pPipe->connectData(id, id, *src, *dst);
      mvAllowDataIDMap.emplace(std::make_pair(id, true));
    }
  };

  auto ConnectPipe = [&](const DataID_T& id,
                         DepthMapPipeNode*& src) {
    if (src != nullptr && pPipe != nullptr) {
      pPipe->connectData(id, id, *src, pPipe);
      mvAllowDataIDMap.emplace(std::make_pair(id, true));
    }
  };

  // Root
  ConnectNode(FEFM_ENQUE, pRootNode, pFEFMNode);
  ConnectNode(N3D_ENQUE, pRootNode, pN3DNode);

  ConnectPipe(TO_DUMP_YUVS, pRootNode);
  ConnectPipe(REQUEST_DEPTH_NOT_READY, pRootNode);
  ConnectPipe(ROOT_FRAME_DONE, pRootNode);
  ConnectPipe(GF_EARLY_NOTIFY_P2A, pRootNode);

  // FEFM
  ConnectNode(FEFM_TO_N3D_FEOFMO, pFEFMNode, pN3DNode);

  // depth output node (only one node can output depth)
  if (pGFNode != nullptr) {
    ConnectPipe(GF_OUT_DMBG, pGFNode);
    ConnectPipe(GF_OUT_INTERNAL_DMBG, pGFNode);
    ConnectPipe(GF_OUT_DEPTHMAP, pGFNode);
    ConnectPipe(GF_OUT_INTERNAL_DEPTH, pGFNode);
    ConnectPipe(GF_EARLY_NOTIFY_P2A, pGFNode);
  } else if (pDVPNode != nullptr) {
    ConnectPipe(DVP_OUT_DEPTHMAP, pDVPNode);
    ConnectPipe(DVP_OUT_INTERNAL_DEPTH, pDVPNode);
  } else if (pSlantNode != nullptr) {
    ConnectPipe(SLANT_OUT_DEPTHMAP, pSlantNode);
    ConnectPipe(SLANT_OUT_INTERNAL_DEPTH, pSlantNode);
  } else if (pDLDepthNode != nullptr) {
    ConnectPipe(DLDEPTH_OUT_DEPTHMAP, pDLDepthNode);
    ConnectPipe(DLDEPTH_OUT_INTERNAL_DEPTH, pDLDepthNode);
  } else {
    ConnectPipe(DVS_OUT_DEPTHMAP, pDVSNode);
    ConnectPipe(DVS_OUT_INTERNAL_DEPTH, pDVSNode);
  }
  // N3D WPE
  if (pWPENode != nullptr) {
    ConnectNode(N3D_TO_WPE_WARPMTX, pN3DNode, pWPENode);
    ConnectNode(WPE_TO_DVS_WARP_IMG, pWPENode, pDVSNode);
  }
  // DVP (preview)
  if (pDVPNode != nullptr) {
    if (pSlantNode != nullptr) {
      ConnectNode(DVS_TO_SLANT_NOC_CFM, pDVSNode, pSlantNode);
      ConnectNode(SLANT_TO_DVP_NOC_CFM, pSlantNode, pDVPNode);
    } else {
      ConnectNode(DVS_TO_DVP_NOC_CFM, pDVSNode, pDVPNode);
    }
  // DLDepth (record)
  } else if (pDLDepthNode != nullptr) {
    ConnectNode(DVS_TO_DLDEPTH_MVSV_NOC, pDVSNode, pDLDepthNode);
    if (pSlantNode != nullptr) {
      ConnectNode(DLDEPTH_TO_SLANT_DEPTH, pDLDepthNode, pSlantNode);
    }
  // DVS Out
  } else if (pSlantNode != nullptr) {
    ConnectNode(DVS_TO_SLANT_NOC_CFM, pDVSNode, pSlantNode);
  }
  // ME
  if (pMENode != nullptr) {
    ConnectNode(ME_ENQUE, pRootNode, pMENode);
    ConnectPipe(NOTIFY_PS_EVENT, pMENode);
    if (pDLDepthNode != nullptr) {
      ConnectNode(ME_TO_DLDEPTH_WARP_PRE, pMENode, pDLDepthNode);
    }
  }
  // GF
  if (pGFNode != nullptr) {
    ConnectNode(DVS_TO_GFAF_NOC_CFM, pDVSNode, pGFAFNode);
    ConnectNode(GFAF_TO_GF, pGFAFNode, pGFNode);

    if (pDVPNode != nullptr) {
      ConnectNode(DVP_TO_GF_DMW_N_DEPTH, pDVPNode, pGFNode);
    } else if (pSlantNode != nullptr) {
      ConnectNode(SLANT_TO_GF_DEPTH_CFM, pSlantNode, pGFNode);
    } else if (pDLDepthNode != nullptr) {
      ConnectNode(DLDEPTH_TO_GF_DEPTHMAP, pDLDepthNode, pGFNode);
    }

    ConnectPipe(REQUEST_DEPTH_NOT_READY, pGFNode);
  }
  // default node graph - Error handling
  for (auto item : nodeMap) {
    ConnectPipe(ERROR_OCCUR_NOTIFY, item.second);
    ConnectPipe(DEPTHPIPE_BUF_RELEASED_DEPTH, item.second);
    ConnectPipe(DEPTHPIPE_BUF_RELEASED_FE, item.second);
  }

  // NDD dump
  ConnectPipe(TO_DUMP_NDD_ROOT, pRootNode);
  ConnectPipe(TO_DUMP_NDD_FEFM, pFEFMNode);
  ConnectPipe(TO_DUMP_NDD_N3D, pN3DNode);
  ConnectPipe(TO_DUMP_NDD_WPE, pWPENode);
  ConnectPipe(TO_DUMP_NDD_DVS, pDVSNode);
  ConnectPipe(TO_DUMP_NDD_DVP, pDVPNode);
  ConnectPipe(TO_DUMP_NDD_ME, pMENode);
  ConnectPipe(TO_DUMP_NDD_DLDEPTH, pDLDepthNode);
  ConnectPipe(TO_DUMP_NDD_GFAF, pGFAFNode);
  ConnectPipe(TO_DUMP_NDD_SLANT, pSlantNode);
  ConnectPipe(TO_DUMP_NDD_GF, pGFNode);

  if (!pPipe->setRootNode(pRootNode)) {
    VSDOF_LOGE("setRootNode failed");
    return false;
  }
  TRACE_FUNC_EXIT();
  return true;
}

bool DepthMapFlowOption::checkConnected(DepthMapPipeDataID dataID) {
  // check data id is allowed to handledata or not
  bool ret = true;
  if (!mvAllowDataIDMap.count(dataID)) {
    ret = false;
  }
  return ret;
}

bool DepthMapFlowOption::buildImgParam(const NodeID_T& id,
                                       const RequestPtr& rReq,
                                       NSImgStream::ImgParams& rParam) {
  return m_param_builder->buildImgParam(id, rReq, rParam);
}

bool DepthMapFlowOption::buildDPEParam(const NodeID_T& id,
                                       const RequestPtr& rReq,
                                       DPEParamV4L2& rParam) {
  return m_param_builder->buildDPEParam(id, rReq, rParam);
}

bool DepthMapFlowOption::buildN3DParam(
    const NodeID_T& id,
    const RequestPtr& data,
    StereoHAL::N3D_HAL_IN_PARAM_WARPING& param) {
  return m_param_builder->buildN3DParam(id, data, param);
}

}  // namespace NSDepthMap
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam
