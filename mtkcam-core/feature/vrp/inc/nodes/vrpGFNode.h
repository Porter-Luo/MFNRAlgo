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
#ifndef FEATURE_VRP_INC_NODES_VRPGFNODE_H_
#define FEATURE_VRP_INC_NODES_VRPGFNODE_H_

// VRP
#include "VideoReprocPipeBase.h"

#include <memory>  // std::shared_ptr
#include <vector>  // std::vector

// #include "../utils/VrpTimer.h"
// #include "../utils/VrpDrawUtil.h"
#include "mtkcam-core/feature/vrp/VideoReprocPipe.h"
#include "mtkcam-core/feature/vrp/features/bokeh/v1/FeatureBokeh.h"

// IImgStream
// #include "mtkcam-core/hw/imgstream/IImgStream.h"
// NDD
// #include "mtkcam-interfaces/utils/ndd/INdd.h"

#define DEBUGMODE 3  // 1: by-pass mode, 2: use IGFWrapper, 3: use GFHal
// [TODO] remvoe DEBUGMODE

#if (DEBUGMODE == 2)
#include "mtkcam-core/feature/vsdof/IGFWrapper.h"
#endif

#if (DEBUGMODE == 3)
#include "mtkcam-core/feature/vsdof/hal/gf_hal.h"
#include "mtkcam-interfaces/utils/hw/IFDContainer.h"
#include "mtkcam-interfaces/utils/sys/SensorProvider.h"
#endif

namespace NSCam {
namespace Vrp {

// IImgStream
// using IImgStream = NSCam::NSImgStream::IImgStream;

class vrpGFNode {
  //////////////////////// DEBUGMODE: COMMON PART [+] //////////////////////////

 public:  // constructors / destructors
  vrpGFNode();
  virtual ~vrpGFNode();

 public:  // public API for VideoReprocPipe
  /**
   * Method to configure IGFWrapper.
   *  @param config    The Vrp::Config from VRP.
   *  @return 0 indicates to succeed, otherwise checks the error code.
   */
  virtual int32_t init(const std::shared_ptr<Vrp::Config>& cfg);

  /**
   * Method to uninit IGFWrapper.
   *  @return 0 indicates to succeed, otherwise checks the error code.
   */
  virtual int32_t uninit();

  /**
   * Method to send request to IGFWrapper.
   *  @param request    The Request from VRP.
   *  @return 0 indicates to succeed, otherwise checks the error code.
   */
  virtual int32_t process(std::shared_ptr<Request>& req);
  //////////////////////// DEBUGMODE: COMMON PART [-] //////////////////////////

#if (DEBUGMODE == 2)  /// DEBUGMODE: IGFWRAPPER [+] ////////////////////////////

 public:  // Definitions
  using IGFWrapper = NSCam::NSCamFeature::NSFeaturePipe::NSDepthMap::IGFWrapper;
  using GFEnqueData_Base =
      NSCam::NSCamFeature::NSFeaturePipe::NSDepthMap::GFEnqueData_Base;

 protected:  // Attributes for IGFWrapper
  IGFWrapper* mpGFWrapper = nullptr;
  const char* const mBufferUser = "VRP";
  bool mDumpGF = false;     // [TODO] dump GF image for debug
  bool mEnableNDD = false;  // [TODO] NDD flow, store enableNDD in per-frame req

#endif  ///////////////// DEBUGMODE: IGFWRAPPER [-] ////////////////////////////

#if (DEBUGMODE == 3)  /// DEBUGMODE: GFHal [+] /////////////////////////////////

 public:  // Definitions
  using GF_HAL = StereoHAL::GF_HAL;

  class GyroInfo {
   public:
    const MUINT32 mInterval = 10;  // ms
    const Utils::eSensorType mType = Utils::SENSOR_TYPE_GYRO;
    Utils::SensorData mData;
  };

 protected:  // attributes for GFHal
  std::unique_ptr<GF_HAL> mpGFHal;

  // gyro (for algo new feature, no need for now)
  std::shared_ptr<Utils::SensorProvider> mpSensorProvider;
  GyroInfo mGyroInfo;

  // fd
  std::shared_ptr<IFDContainer> mpFDContainer;
  const MINT64 mTolerance = 30000000;
  std::vector<FD_DATATYPE*> mFdDatas;

 protected:  // attributes of vrpBokehNode self
  MBOOL prepareGFHal_InitParam(const Vrp::ConfigBokeh* cfg,
                               StereoHAL::GF_HAL_INIT_DATA& initData);
  MBOOL prepareAlgoData(const Utils::eSensorType type,
                        Utils::SensorData& data);  // no need for now
  MBOOL prepareGFHal_InputParam(std::shared_ptr<Request>& req,
                                StereoHAL::GF_HAL_IN_DATA& outParam);
  MBOOL prepareGFHal_OutputParam(std::shared_ptr<Request>& req,
                                 StereoHAL::GF_HAL_OUT_DATA& outParam);
  MBOOL parseGFHal_Metadata(const PerframeBokeh* pf,
                            MUINT32 reqNo,
                            StereoHAL::GF_HAL_IN_DATA& inData);
  MVOID printDebugInfo(const StereoHAL::GF_HAL_IN_DATA& inParam,
                       const StereoHAL::GF_HAL_OUT_DATA& outParam,
                       MUINT32 reqNo);
  MVOID cleanUp();
#endif  ///////////////// DEBUGMODE: GFHal [-] /////////////////////////////////
};  // class vrpGFNode

};      // namespace Vrp
};      // namespace NSCam
#endif  // FEATURE_VRP_INC_NODES_VRPGFNODE_H_
