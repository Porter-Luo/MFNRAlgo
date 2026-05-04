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
 * MediaTek Inc. (C) 2016. All rights reserved.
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
#ifndef FEATURE_CORE_FEATUREPIPE_CAPTURE_NODES_ISP7S_P2ANODE_H_
#define FEATURE_CORE_FEATUREPIPE_CAPTURE_NODES_ISP7S_P2ANODE_H_

#include <future>
#include <map>
#include <memory>
#include <thread>
#include <vector>
//
#include "mtkcam-core/hw/imgstream/IImgStream.h"
#include "mtkcam-interfaces/isphal/IHalISPAdapter.h"
//
#include "featurePipe/core/include/CamThreadNode.h"
#include "featurePipe/core/include/Timer.h"
#include "featurePipe/capture/CaptureFeatureNode.h"
#include "featurePipe/capture/nodes/isp7s/FRController.h"

using NSCam::NSImgStream::IImgStream;
using mtk::ispcf::IHalISPAdapter;

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace NSCapture {

class P2ANode : public CaptureFeatureNode {
  friend class IEnqueISPWorker;
  friend class EnqueISPWorker_R2R;
  friend class EnqueISPWorker_R2Y;
  friend class EnqueISPWorker_Y2Y;

 public:
  P2ANode(NodeID_T nid,
          const char* name,
          MINT32 policy = SCHED_NORMAL,
          MINT32 priority = DEFAULT_CAMTHREAD_PRIORITY);
  virtual ~P2ANode();
  MVOID setBufferPool(const std::shared_ptr<CaptureBufferPool>& pool);

 public:
  virtual MBOOL onData(DataID id, const RequestPtr& pRequest);

 protected:
  virtual MBOOL onInit();
  virtual MBOOL onUninit();
  virtual MBOOL onThreadStart();
  virtual MBOOL onThreadStop();
  virtual MBOOL onThreadLoop();
  virtual MERROR evaluate(NodeID_T nodeId,
                          CaptureFeatureInferenceData& rInference);

 public:
  struct RequestHolder : public IHolder {
    explicit RequestHolder(RequestPtr pRequest)
        : mpRequest(pRequest), mStatus(CAP_OK) {}
    ~RequestHolder() {}
    std::vector<std::shared_ptr<IIBuffer>> mpBuffers;
    RequestPtr mpRequest;
    std::shared_ptr<RequestHolder> mpPrecedeOver;
    MERROR mStatus;
    std::vector<std::unique_ptr<IHolder>> mpHolders;
    std::shared_ptr<FRController> mpFRCtrler = nullptr;
  };
  // image processes
  MBOOL onRequestProcess(NodeID_T nodeId, RequestPtr&);
  // routines
  MVOID onRequestFinish(NodeID_T nodeId, RequestPtr&);
  // notify next capture
  MVOID onNotifyNextCapture(MINT32 timing, RequestPtr& pRequest);

 private:
  // request meta update
  MVOID updateFovCropRegion(RequestPtr& pRequest,
                            MINT32 sensorIndex,
                            MetadataID_T metaId);

  inline MBOOL hasSubSensor() { return mSensorIndex2 >= 0; }

  struct RequestPack {
    RequestPtr mpRequest;
    NodeID_T mNodeId = NULL_NODE;
  };
  WaitQueue<RequestPack> mRequestPacks;

  struct ISPOperator {
    std::shared_ptr<IHalISPAdapter> mIspHal = nullptr;
    std::shared_ptr<IImgStream> mImgStream = nullptr;
  };
  std::map<MINT32, ISPOperator> mISPOperators;
  std::shared_ptr<CaptureBufferPool> mpBufferPool;

  struct DebugItem {
    MINT32 mDebugPerFrame = NSCam::Utils::Properties::property_get_int32(
        "vendor.debug.camera.p2c.perframe",
        0);
    MINT32 mDebugCZ = NSCam::Utils::Properties::property_get_int32(
        "vendor.debug.camera.cz.enable",
        -1);
    MINT32 mDebugDRE = NSCam::Utils::Properties::property_get_int32(
        "vendor.debug.camera.dre.enable",
        -1);
    MINT32 mDebugDCE = NSCam::Utils::Properties::property_get_int32(
        "vendor.debug.camera.dce.enable",
        -1);
    MINT32 mDebugHFG = NSCam::Utils::Properties::property_get_int32(
        "vendor.debug.camera.hfg.enable",
        -1);
    DebugItem() {
      if (mDebugPerFrame) {
        mDebugDRE = NSCam::Utils::Properties::property_get_int32(
            "vendor.debug.camera.dre.enable", -1);
        mDebugCZ = NSCam::Utils::Properties::property_get_int32(
            "vendor.debug.camera.cz.enable", -1);
        mDebugHFG = NSCam::Utils::Properties::property_get_int32(
            "vendor.debug.camera.hfg.enable", -1);
      }
    }
  };
  DebugItem mDebugItem;

  struct DumpControl {
    MBOOL mDebugLoadIn = (NSCam::Utils::Properties::property_get_int32(
                           "vendor.debug.odt.enable",
                              0) > 0);
    MBOOL mPerStgOdt = (NSCam::Utils::Properties::property_get_int32(
                           "vendor.debug.perstgodt.enable",
                              0) > 0);
    MBOOL mDebugDump = NSCam::Utils::Properties::property_get_int32(
                           "vendor.debug.camera.p2.dump",
                           0) > 0;
    MBOOL mDumpImg2o = NSCam::Utils::Properties::property_get_int32(
                           "vendor.debug.camera.img2o.dump",
                           0) > 0;
    MBOOL mDumpImg3o = NSCam::Utils::Properties::property_get_int32(
                           "vendor.debug.camera.img3o.dump",
                           0) > 0;
    MBOOL mDumpTimgo = NSCam::Utils::Properties::property_get_int32(
                           "vendor.debug.camera.timgo.dump",
                           0) > 0;
    MUINT32 mDumpTimgoType = NSCam::Utils::Properties::property_get_int32(
        "vendor.debug.camera.timgo.type",
        0);
    MBOOL mDumpIMGI = NSCam::Utils::Properties::property_get_int32(
                          "vendor.debug.camera.imgi.dump",
                          0) > 0;
    MBOOL mDumpLCEI = NSCam::Utils::Properties::property_get_int32(
                          "vendor.debug.camera.lcei.dump",
                          0) > 0;
    MUINT32 mDebugDumpFilter = 0;
    MBOOL mDebugUnpack = MFALSE;
    MBOOL mDumpMFNRYuv = NSCam::Utils::Properties::property_get_int32(
                             "vendor.debug.camera.mfnr.yuv.dump",
                             0) > 0;
#if MTKCAM_TARGET_BUILD_VARIANT != 'u'
    MBOOL mDebugDumpMDP = MTRUE;
#else
    MBOOL mDebugDumpMDP = NSCam::Utils::Properties::property_get_int32(
                              "vendor.debug.camera.mdp.dump",
                              0) > 0;
#endif
    DumpControl() {
      // Enable Dump
      if (mDebugDump) {
        mDebugDumpFilter = NSCam::Utils::Properties::property_get_int32(
            "vendor.debug.camera.p2.dump.filter", 0xFFFF);
        mDebugUnpack = NSCam::Utils::Properties::property_get_int32(
                           "vendor.debug.camera.upkraw.dump", 0) > 0;
      } else {
        mDebugDumpFilter = 0;
        if (mDumpImg3o) {
          mDebugDumpFilter |= DUMP_ROUND1_IMG3O;
          mDebugDumpFilter |= DUMP_ROUND2_IMG3O;
          mDebugDump = MTRUE;
        }
        if (mDumpImg2o) {
          mDebugDumpFilter |= DUMP_ROUND1_IMG2O;
          mDebugDumpFilter |= DUMP_ROUND2_IMG2O;
          mDebugDump = MTRUE;
        }
        if (mDumpTimgo) {
          mDebugDumpFilter |= DUMP_ROUND1_TIMGO;
          mDebugDumpFilter |= DUMP_ROUND2_TIMGO;
          mDebugDump = MTRUE;
        }
        if (mDumpIMGI) {
          mDebugDumpFilter |= DUMP_ROUND1_IMGI;
          mDebugDumpFilter |= DUMP_ROUND2_IMGI;
          mDebugDump = MTRUE;
        }
        if (mDumpLCEI) {
          mDebugDumpFilter |= DUMP_ROUND1_LCEI;
          mDebugDump = MTRUE;
        }
      }
    }
  };
  DumpControl mDumpControl;

  struct SizeConfig {
    MUINT32 mImgSysStat_Size = 0;
    MUINT32 mImgSysMeta_Size = 0;
    void configSize(const mtk_isp_buf_info info) {
      mImgSysStat_Size = info.imgsys_stat_size;
      mImgSysMeta_Size = info.imgsys_capture_meta_size;
    }
  };
  SizeConfig mSizeConfig;
  std::weak_ptr<RequestHolder> mpLastHolder;
  // Postview Delay
  std::weak_ptr<CaptureFeatureRequest> mwpDelayRequest;
  IMetadata mKeepMetaApp;
  IMetadata mKeepMetaHal;
  MINT32 mLastRequestNo = -1;
};
}  // namespace NSCapture
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam
#endif  // FEATURE_CORE_FEATUREPIPE_CAPTURE_NODES_ISP7S_P2ANODE_H_
