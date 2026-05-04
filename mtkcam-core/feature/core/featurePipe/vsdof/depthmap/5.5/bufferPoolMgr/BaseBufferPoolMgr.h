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

#ifndef FEATURE_CORE_FEATUREPIPE_VSDOF_DEPTHMAP_5_5_BUFFERPOOLMGR_BASEBUFFERPOOLMGR_H_
#define FEATURE_CORE_FEATUREPIPE_VSDOF_DEPTHMAP_5_5_BUFFERPOOLMGR_BASEBUFFERPOOLMGR_H_

#include <memory>
#include <unordered_map>
#include <vector>

#include "FatImageBufferPool.h"
#include "GraphicBufferPool.h"
#include "TuningBufferPool.h"
#include "mtkcam-core/hw/imgstream/IImgStream.h"

#include "5.5/DepthMapPipeType.h"

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace NSDepthMap {

class BaseBufferHandler;

// Base class of BufferPoolMgr
class BaseBufferPoolMgr {
 public:
  typedef enum eDepthBufferType {
    // indicate the image buffer
    eBUFFER_IMAGE,
    // indicate the gralloc buffer
    eBUFFER_GRAPHIC,
    // indicate the tuning buffer
    eBUFFER_TUNING,
    // indicate the static buffer
    eBUFFER_STATIC,
    // any buffer need to be define above this line
    eBUFFER_SIZE
  } BufType;

  // using declaration to make naming easy-reading and easy-maintained
  // ImageBuffer
  using SFBuf = NSCam::NSCamFeature::NSFeaturePipe::SmartFatImageBuffer;
  using SGBuf = NSCam::NSCamFeature::NSFeaturePipe::SmartGraphicBuffer;
  using STBuf = NSCam::NSCamFeature::NSFeaturePipe::SmartTuningBuffer;
  using IIBufPtr = std::shared_ptr<mcam::IImageBuffer>;

  // BufferPool
  using FatBufferPool = NSCam::NSCamFeature::NSFeaturePipe::FatImageBufferPool;
  using GraBufferPool = NSCam::NSCamFeature::NSFeaturePipe::GraphicBufferPool;
  using TunBufferPool = NSCam::NSCamFeature::NSFeaturePipe::TuningBufferPool;

  using FBPoolPtr = std::shared_ptr<FatBufferPool>;
  using GBPoolPtr = std::shared_ptr<GraBufferPool>;

  virtual ~BaseBufferPoolMgr() {}

  // request buffer
  virtual SFBuf request(const BufferID_T& id) = 0;
  // request graphic buffer
  virtual SGBuf requestGB(const BufferID_T& id) = 0;
  // request tuning buffer
  virtual SFBuf requestTB(const BufferID_T& id) = 0;
  // request static buffer
  virtual mcam::IImageBuffer* requestStaticBuffer(const BufferID_T& id) = 0;
  // request all graphic buffer pool buffers
  virtual bool requestGBs(const BufferID_T& id,
                          std::vector<mcam::IImageBuffer*>& vBuffers) = 0;
  // query the buffer type of the buffer
  virtual bool queryBufferType(const BufferID_T& id, BufType& type) = 0;
  // create the BufferPoolHandler of this mgr
  virtual std::shared_ptr<BaseBufferHandler> createBufferPoolHandler() = 0;
};

}  // namespace NSDepthMap
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam

#endif  // FEATURE_CORE_FEATUREPIPE_VSDOF_DEPTHMAP_5_5_BUFFERPOOLMGR_BASEBUFFERPOOLMGR_H_
