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

#ifndef FEATURE_CORE_FEATUREPIPE_VSDOF_DEPTHMAP_6_0_FLOWOPTION_DEPTHMAPFLOWOPTION_H_
#define FEATURE_CORE_FEATUREPIPE_VSDOF_DEPTHMAP_6_0_FLOWOPTION_DEPTHMAPFLOWOPTION_H_

#include <memory>
#include <unordered_map>

#include "mtkcam-core/hw/imgstream/IImgStream.h"
#include "mtkcam-core/feature/vsdof/hal/n3d_hal.h"

#include "6.0/DepthMapRequest.h"
#include "6.0/DepthMapPipeType.h"
#include "6.0/flowOption/imgparams/ImgParamTemplateProvider.h"

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace NSDepthMap {

class DepthMapPipe;
class NodeBufferSizeMgr;
class NodeImageSizeMgr;
class SensorDataMgr;

class DPEParamV4L2;

class DepthMapFlowOption {
 public:
  DepthMapFlowOption(const DepthMapPipeUsage& usage,
                     const std::shared_ptr<NodeBufferSizeMgr>& bufferSizeMgr,
                     const std::shared_ptr<NodeImageSizeMgr>& imgSizeMgr,
                     const std::shared_ptr<SensorDataMgr>& DataMgr);
  virtual ~DepthMapFlowOption();

 public:
  bool queryPipeNodeBitSet(PipeNodeBitSet& rSet);

  bool buildPipeGraph(DepthMapPipe* pPipe, const NodeMap_T& rMap);
  bool checkConnected(DepthMapPipeDataID dataID);

  // entry to call ImgParamTemplateProvider::buildImgParam()
  bool buildImgParam(const NodeID_T& id,
                     const RequestPtr& rReq,
                     NSImgStream::ImgParams& rOutParam);
  // entry to call ImgParamTemplateProvider::buildDPEParam()
  bool buildDPEParam(const NodeID_T& id,
                     const RequestPtr& rReq,
                     DPEParamV4L2& rOutParam);
  // entry to call ImgParamTemplateProvider::buildN3DParam()
  bool buildN3DParam(const NodeID_T& id,
                     const RequestPtr& data,
                     StereoHAL::N3D_HAL_IN_PARAM_WARPING& param);

 private:
  const DepthMapPipeUsage& m_pipe_usage;
  std::unique_ptr<ImgParamTemplateProvider> m_param_builder;
  std::unordered_map<DepthMapPipeDataID, bool> mvAllowDataIDMap;
  std::shared_ptr<SensorDataMgr> m_sensor_data_mgr;
};

}  // namespace NSDepthMap
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam

#endif  // FEATURE_CORE_FEATUREPIPE_VSDOF_DEPTHMAP_6_0_FLOWOPTION_DEPTHMAPFLOWOPTION_H_
