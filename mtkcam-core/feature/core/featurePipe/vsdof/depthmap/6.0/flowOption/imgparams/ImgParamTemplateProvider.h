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
 * MediaTek Inc. (C) 2017. All rights reserved.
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

#ifndef FEATURE_CORE_FEATUREPIPE_VSDOF_DEPTHMAP_6_0_FLOWOPTION_IMGPARAMS_IMGPARAMTEMPLATEPROVIDER_H_
#define FEATURE_CORE_FEATUREPIPE_VSDOF_DEPTHMAP_6_0_FLOWOPTION_IMGPARAMS_IMGPARAMTEMPLATEPROVIDER_H_

#include <list>
#include <map>
#include <memory>
#include <mutex>
#include <tuple>
#include <unordered_map>
#include <vector>

#include "mtkcam-core/feature/vsdof/hal/n3d_hal.h"

#include "mtkcam-interfaces/utils/TuningUtils/CommonRule.h"
#include "mtkcam-interfaces/isphal/IHalISPAdapter.h"

#include "6.0/sensorData/SensorDataMgr.h"
#include "6.0/DepthMapPipeUsage.h"
#include "6.0/DepthMapRequest.h"
#include "6.0/DepthMapPipeUtils.h"
#include "6.0/DepthMapPipeType.h"
#include "6.0/bufferPoolMgr/BaseBufferHandler.h"

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace NSDepthMap {

enum PQSerialID { WDMAO_SID, WROTO_SID };

class NodeBufferSizeMgr;
class NodeImageSizeMgr;
class SensorDataMgr;

class DPEParamV4L2;

class SensorContext {
 public:
  explicit SensorContext(const uint32_t& sensorID);
  virtual ~SensorContext();

  void init();
  void uninit();

 public:
  uint32_t mSensorID;
  mtk_isp_buf_info mISPHalInfo;
  std::shared_ptr<mtk::ispcf::IHalISPAdapter> mISPHal = NULL;
};
using SensorContextPtr = std::unique_ptr<SensorContext>;

// ImgParams template creator for depth generateion
class ImgParamTemplateProvider {
 public:
  class ISPParam {
   public:
    // ISPParamHint is some necessary information for ISPParam to use
    class ISPParamHint {
     public:
      ISPParamHint(
           const RequestPtr& pRequest,
           Filler& rImgFiller,
           const NodeID_T& nodeID,
           const uint32_t& frameID,
           const uint32_t& sensorID,
           const uint32_t& stageID);
      virtual ~ISPParamHint() = default;

     public:
      RequestPtr mRequest;
      Filler& mImgFiller;
      NodeID_T mNodeID;
      uint32_t mFrameID;
      uint32_t mSensorID;
      uint32_t mStageID;
    };
    using ISPParamHintPtr = std::shared_ptr<ISPParamHint>;
    ISPParam(ImgParamTemplateProvider& provider, ISPParamHintPtr& hint);
    virtual ~ISPParam();

    void init();
    void uninit();

    void setPQInfo();

    size_t getBitDepth(EImageFormat fmt);
    mtk::isphal::size toIspHalSize(const MSize size);
    mtk::isphal::size toIspHalSize(const NSImgStream::CropInfo cropInfo);
    mtk::isphal::Buffer toIspHalBuffer(mcam::IImageBuffer* pImgBuf,
                                       const bool needVA);
    mtk::isphal::ImageBuffer toIspHalImageBuffer(mcam::IImageBuffer* pImgBuf);

   private:
    ImgParamTemplateProvider& mParent;
    ISPParamHintPtr mHintPtr;

    mtk_halisp_metaset mInMetaSet;
    mtk_halisp_metaset mOutMetaSet;
    mtk::isphal::IspTuningControl mControl;
    mtk::isphal::IspTuningBufferP2 mOutTun;
    mtk::isphal::IspTuningStatisticsP2 mInStt;
  };

  ImgParamTemplateProvider(
      const DepthMapPipeUsage& rUsage,
      const std::shared_ptr<NodeBufferSizeMgr>& bufferSizeMgr,
      const std::shared_ptr<NodeImageSizeMgr>& imgSizeMgr,
      const std::shared_ptr<SensorDataMgr>& DataMgr);
  virtual ~ImgParamTemplateProvider();

  //
  void init();
  void uninit();
  // ISPHal instances are created in config-level
  bool buildSensorContextMap(const std::vector<uint32_t>& sensorIDs);
  //
  bool queryTuningInfo(const NodeID_T& nodeID,
                       const RequestPtr& pRequest,
                       const uint32_t& frameID,
                       Filler& rImgFiller,
                       const uint32_t& sensorID,
                       const uint32_t stageID);
  // prepare template param in config level
  bool prepareFEFM();
  bool prepareWPE();
  bool prepareME();
  bool prepareSlant();
  // Normal
  bool prepareFEFM_Normal(NSImgStream::ImgParams& rParam);
  bool prepareWPE_Normal(NSImgStream::ImgParams& rParam);
  bool prepareME_Normal(NSImgStream::ImgParams& param);
  bool prepareSlant_Normal(NSImgStream::ImgParams& param);
  //
  bool prepareFEFM_DS2_Main1(uint32_t frameID,
                             NSImgStream::ImgParams& rImgParam);
  bool prepareFEFM_DS2_Main2(uint32_t frameID,
                             NSImgStream::ImgParams& rImgParam);
  bool prepareFEFM_Stage1_Main1(uint32_t frameID,
                                 NSImgStream::ImgParams& rImgParam);
  bool prepareFEFM_Stage1_Main2(uint32_t frameID,
                                 NSImgStream::ImgParams& rImgParam);
  bool prepareFEFM_Stage2_Main1(uint32_t frameID,
                                 NSImgStream::ImgParams& rImgParam);
  bool prepareFEFM_Stage2_Main2(uint32_t frameID,
                                 NSImgStream::ImgParams& rImgParam);
  bool prepareFEFM_Stage3_Main1(uint32_t frameID,
                                 NSImgStream::ImgParams& rImgParam);
  bool prepareFEFM_Stage3_Main2(uint32_t frameID,
                                 NSImgStream::ImgParams& rImgParam);
  bool prepareFEFM_FM(uint32_t frameID, NSImgStream::ImgParams& rImgParam);
  //
  bool prepareWPE_Stage1_Main1(uint32_t frameID,
                                NSImgStream::ImgParams& rImgParam);
  bool prepareWPE_Stage1_Main2(uint32_t frameID,
                                NSImgStream::ImgParams& rImgParam);
  //
  bool prepareME_Stage1(uint32_t frameID,
                        NSImgStream::ImgParams& param);
  bool prepareME_Stage2(uint32_t frameID,
                        NSImgStream::ImgParams& param);
  //
  bool prepareSlant_Stage1(uint32_t frameID,
                           NSImgStream::ImgParams& param);
  bool prepareSlant_Stage2(uint32_t frameID,
                           NSImgStream::ImgParams& param);

  // build template param in request level
  // buildImgParam is a wrapper for users to call
  bool buildImgParam(NodeID_T nodeID,
                     const RequestPtr& rReq,
                     NSImgStream::ImgParams& rParm);
  bool buildDPEParam(NodeID_T nodeID,
                     const RequestPtr& rReq,
                     DPEParamV4L2& rParm);
  //
  bool buildFEFM(NodeID_T nodeID,
                 const RequestPtr& rReq,
                 NSImgStream::ImgParams& rParm);
  bool buildWPE(NodeID_T nodeID,
                const RequestPtr& rReq,
                NSImgStream::ImgParams& rParm);
  bool buildME(NodeID_T user,
               const RequestPtr& data,
               NSImgStream::ImgParams& param);
  bool buildSlant(NodeID_T nodeID,
                  const RequestPtr& rReq,
                  NSImgStream::ImgParams& param);
  // DPE
  bool buildDVS(NodeID_T user,
                const RequestPtr& data,
                DPEParamV4L2& param);
  bool buildDVP(NodeID_T user,
                const RequestPtr& data,
                DPEParamV4L2& param);
  bool buildDVGF(NodeID_T user,
                 const RequestPtr& data,
                 DPEParamV4L2& param);
  // N3D
  bool buildN3DParam(const NodeID_T user,
                     const RequestPtr& data,
                     StereoHAL::N3D_HAL_IN_PARAM_WARPING& param);

  // Normal
  bool buildFEFM_Normal(NodeID_T nodeID,
                        const RequestPtr& rReq,
                        NSImgStream::ImgParams& rParm);
  bool buildWPE_Normal(NodeID_T nodeID,
                       const RequestPtr& rReq,
                       NSImgStream::ImgParams& rParm);
  bool buildME_Normal(NodeID_T user,
                      const RequestPtr& data,
                      NSImgStream::ImgParams& param);
  bool buildSlant_Normal(NodeID_T nodeID,
                         const RequestPtr& rReq,
                         NSImgStream::ImgParams& param);
  //
  bool buildFEFM_DS2_Main1(NodeID_T nodeID,
                           const RequestPtr& rReq,
                           uint32_t frameID,
                           Filler& filler);
  bool buildFEFM_DS2_Main2(NodeID_T nodeID,
                          const RequestPtr& rReq,
                          uint32_t frameID,
                          Filler& filler);
  bool buildFEFM_Stage1_Main1(NodeID_T nodeID,
                               const RequestPtr& rReq,
                               uint32_t frameID,
                               Filler& filler);
  bool buildFEFM_Stage1_Main2(NodeID_T nodeID,
                               const RequestPtr& rReq,
                               uint32_t frameID,
                               Filler& filler);
  bool buildFEFM_Stage2_Main1(NodeID_T nodeID,
                               const RequestPtr& rReq,
                               uint32_t frameID,
                               Filler& filler);
  bool buildFEFM_Stage2_Main2(NodeID_T nodeID,
                               const RequestPtr& rReq,
                               uint32_t frameID,
                               Filler& filler);
  bool buildFEFM_Stage3_Main1(NodeID_T nodeID,
                               const RequestPtr& rReq,
                               uint32_t frameID,
                               Filler& filler);
  bool buildFEFM_Stage3_Main2(NodeID_T nodeID,
                               const RequestPtr& rReq,
                               uint32_t frameID,
                               Filler& filler);
  bool buildFEFM_FMs(NodeID_T nodeID,
                     const RequestPtr& rReq,
                     uint32_t frameID,
                     Filler& filler);
  bool buildWPE_Stage1_Main1(NodeID_T nodeID,
                             const RequestPtr& rReq,
                             uint32_t frameID,
                             Filler& filler);
  bool buildWPE_Stage1_Main2(NodeID_T nodeID,
                             const RequestPtr& rReq,
                             uint32_t frameID,
                             Filler& filler);
  bool buildME_Stage1(NodeID_T user,
                      const RequestPtr& data,
                      uint32_t frameID,
                      Filler& filler);
  bool buildME_Stage2(NodeID_T user,
                      const RequestPtr& data,
                      uint32_t frameID,
                      Filler& filler);
  bool buildSlant_Stage1(NodeID_T nodeID,
                         const RequestPtr& rReq,
                         uint32_t frameID,
                         Filler& filler);
  bool buildSlant_Stage2(NodeID_T nodeID,
                         const RequestPtr& rReq,
                         uint32_t frameID,
                         Filler& filler);
  // fill grid
  void prepareGrid(const AlgoSWUtil::GetGridInfo& info,
                   const std::shared_ptr<BaseBufferHandler>& handler,
                   const NodeID_T srcNodeID,
                   const bool isMain,
                   const float groupKey,
                   const uint32_t sensorID,
                   const MRect p1Crop,
                   const eDirection direction);
  //
  bool fillDPESettings(NodeID_T nodeID,
                       const RequestPtr& rReq,
                       DPEParamV4L2& rParm);
  bool fillDVSSettings(NodeID_T nodeID,
                       const RequestPtr& rReq,
                       DPEParamV4L2& rParm);
  bool fillDVPSettings(NodeID_T nodeID,
                       const RequestPtr& rReq,
                       DPEParamV4L2& rParm);
  bool fillDVGFSettings(NodeID_T nodeID,
                       const RequestPtr& rReq,
                       DPEParamV4L2& rParm);

 private:
  StereoHAL::StereoArea __getRTImgSize(const ENUM_BUFFER_NAME name,
                                       const bool slanted,
                                       const float pvCropRatio);
  void __getRTImgSize(const MSize inSize_M,
                      const NSCam::MRect inP1Crop_M,
                      const MSize inSize_S,
                      const NSCam::MRect inP1Crop_S,
                      const MSize outSize,
                      const bool IS_MAIN,
                      const STEREO_DMA_PORT port,
                      const float pvCropRatio,
                      NSCam::MRect& outP2Crop,
                      NSCam::MSize& outP2Size);

  bool __getInputBuffer(NodeID_T nodeID,
                        const RequestPtr& data,
                        const BufferID_T& bufferID,
                        mcam::IImageBuffer*& pBuf);

 private:
  const DepthMapPipeUsage& m_pipe_usage;

  std::shared_ptr<NodeBufferSizeMgr> m_buffer_size_mgr;

  std::shared_ptr<NodeImageSizeMgr> m_img_size_mgr;

  std::shared_ptr<SensorDataMgr> m_sensor_data_mgr;

  // FEFM: Main1/2 FEFM
  NSImgStream::ImgParams mFEFM_Normal;
  // WPE: Main1/2 Depth
  NSImgStream::ImgParams mWPE_Normal;
  // ME: Pre MV_V, Pre DLDepth
  NSImgStream::ImgParams mME_Normal;
  // Slant: NOC/DLDepth, CFM/DLCFM
  NSImgStream::ImgParams mSlant_Normal;

  // Record the frame index of the L/R-Side which is defined by ALGO.
  // L-Side could be main1 or main2 which can be identified by the sensors'
  // locations. Frame 0,3,5 is main1, 1,2,6 is main2.
  // Key: preview crop ratio, value<0>: LSide, value<1>: RSide
  std::unordered_map<float, std::tuple<std::vector<unsigned>,
                                       std::vector<unsigned>> > mFrameIdxMap;

  // mISPHalMap is a hash table has the type <key, value> in which
  // key is the sensorID and value is a pointer to SensorContext
  std::unordered_map<uint32_t, SensorContextPtr> mISPHalMap;
};

}  // namespace NSDepthMap
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam

#endif  // FEATURE_CORE_FEATUREPIPE_VSDOF_DEPTHMAP_6_0_FLOWOPTION_IMGPARAMS_IMGPARAMTEMPLATEPROVIDER_H_
