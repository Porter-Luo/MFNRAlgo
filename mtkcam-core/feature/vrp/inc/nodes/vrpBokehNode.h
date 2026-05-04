/* Copyright Statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein
 * is confidential and proprietary to MediaTek Inc. and/or its licensors.
 * Without the prior written permission of MediaTek inc. and/or its licensors,
 * any reproduction, modification, use or disclosure of MediaTek Software,
 * and information contained herein, in whole or in part, shall be strictly
 * prohibited.
 *
 * MediaTek Inc. (C) 2021. All rights reserved.
 *
 * BY OPENING THIS FILE, RECEIVER HEREBY UNEQUIVOCALLY ACKNOWLEDGES AND AGREES
 * THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK SOFTWARE")
 * RECEIVED FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO RECEIVER ON
 * AN "AS-IS" BASIS ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL WARRANTIES,
 * EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE IMPLIED WARRANTIES OF
 * MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE OR NONINFRINGEMENT.
 * NEITHER DOES MEDIATEK PROVIDE ANY WARRANTY WHATSOEVER WITH RESPECT TO THE
 * SOFTWARE OF ANY THIRD PARTY WHICH MAY BE USED BY, INCORPORATED IN, OR
 * SUPPLIED WITH THE MEDIATEK SOFTWARE, AND RECEIVER AGREES TO LOOK ONLY TO SUCH
 * THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO. RECEIVER EXPRESSLY
 * ACKNOWLEDGES THAT IT IS RECEIVER'S SOLE RESPONSIBILITY TO OBTAIN FROM ANY
 * THIRD PARTY ALL PROPER LICENSES CONTAINED IN MEDIATEK SOFTWARE. MEDIATEK
 * SHALL ALSO NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE RELEASES MADE TO
 * RECEIVER'S SPECIFICATION OR TO CONFORM TO A PARTICULAR STANDARD OR OPEN
 * FORUM. RECEIVER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND
 * CUMULATIVE LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER
 * WILL BE, AT MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT
 * ISSUE, OR REFUND ANY SOFTWARE LICENSE FEES OR SERVICE CHARGE PAID BY RECEIVER
 * TO MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 * The following software/firmware and/or related documentation ("MediaTek
 * Software") have been modified by MediaTek Inc. All revisions are subject to
 * any receiver's applicable license agreements with MediaTek Inc.
 */
#ifndef FEATURE_VRP_INC_NODES_VRPBOKEHNODE_H_
#define FEATURE_VRP_INC_NODES_VRPBOKEHNODE_H_

#include <functional>  // std::function
#include <memory>  // std::shared_ptr
#include <utility>  // std::move

// VRP
#include "VideoReprocPipeBase.h"
// #include "../utils/VrpTimer.h"
// #include "../utils/VrpDrawUtil.h"
#include "mtkcam-core/feature/vrp/VideoReprocPipe.h"
#include "mtkcam-core/feature/vrp/features/bokeh/v1/FeatureBokeh.h"

// IImgStream
#include "mtkcam-core/hw/imgstream/IImgStream.h"
// NDD
#include "mtkcam-interfaces/utils/ndd/INdd.h"

#define DEBUGMODE 2  // 1: by-pass mode, 2: use IBokehWrapper
// [TODO] remvoe DEBUGMODE

#if (DEBUGMODE == 2)
#include "mtkcam-core/feature/vsdof/wrapper/IBokehWrapper.h"
#endif

namespace NSCam {
namespace Vrp {

class vrpBokehNode {
  //////////////////////// DEBUGMODE: COMMON PART [+] //////////////////////////
 public:
  /** typedef for result callback of vrpBokehNode */
  typedef std::function<void(std::shared_ptr<Request>&&)> ResultCb_T;

 public:  // constructors / destructors
  explicit vrpBokehNode(const ResultCb_T& cb);
  explicit vrpBokehNode(ResultCb_T&& cb);
  vrpBokehNode();
  virtual ~vrpBokehNode();

 public:  // public API for VideoReprocPipe
  /**
   * Method to config BokehWrapper
   *  @param cfg    The Vrp::Config from VRP.
   *  @return 0 indicates to succeed, otherwise checks the error code.
   */
  virtual int32_t init(const std::shared_ptr<Vrp::Config>& cfg);

  /**
   * Method to uninit IP2GMgr and ImgStream.
   *  @return 0 indicates to succeed, otherwise checks the error code.
   */
  virtual int32_t uninit();

  /**
   * Method to send request to BokehWrapper.
   *  @note Same method as process(std::shared_ptr<Request>&& req).
   */
  virtual int32_t process(const std::shared_ptr<Request>& req) {
    std::shared_ptr<Request> r = req;
    return process(std::move(r));
  }

  /**
   * Method to send request to BokehWrapper.
   *  @param request    The Request from VRP.
   *  @return 0 indicates to succeed, otherwise checks the error code.
   */
  virtual int32_t process(std::shared_ptr<Request>&& req);

 protected:  // attributes of vrpBokehNode self
  vrpBokehNode::ResultCb_T mOnResultCb;
// protected:
//  NSCam::TuningUtils::INdd* mNDD = nullptr;
//  ILog mLog;

//  int mForceNdd = 0;
//  int mDumpCtrl = 0;
//////////////////////// DEBUGMODE: COMMON PART [-] ////////////////////////////

#if (DEBUGMODE == 2)  /// DEBUGMODE: IBOKEHWRAPPER [+] /////////////////////////

 public:  // definitions
  using IBokehWrapper =
      NSCam::NSCamFeature::NSFeaturePipe::NSDepthMap::IBokehWrapper;
  using BokehEnqueData_Base =
      NSCam::NSCamFeature::NSFeaturePipe::NSDepthMap::BokehEnqueData_Base;
  using CALLBACK_T = NSCam::NSCamFeature::NSFeaturePipe::NSDepthMap::
      BokehEnqueData_Base::CALLBACK_T;

 protected:  // types
  struct vrpBokehData {
    vrpBokehNode* pNode = nullptr;
    std::shared_ptr<Request> pReq;
  };

 protected:  // attributes of IBokehWrapper
  IBokehWrapper* mpBokehWrapper = nullptr;
  bool mDumpBokeh = false;  // [TODO] dump Bokeh image for debug
  bool mEnableNDD = false;  // [TODO] NDD flow, store enableNDD in per-frame req
  const char* mBufferUser = "VRP";

 protected:  // attributes of vrpBokehNode self
  static MBOOL getResultCallback(BokehEnqueData_Base& data);
  MVOID cleanUp();

#endif  ///////////////// DEBUGMODE: IBOKEHWRAPPER [-] /////////////////////////
};  // class vrpBokehNode

};      // namespace Vrp
};      // namespace NSCam
#endif  // FEATURE_VRP_INC_NODES_VRPBOKEHNODE_H_
