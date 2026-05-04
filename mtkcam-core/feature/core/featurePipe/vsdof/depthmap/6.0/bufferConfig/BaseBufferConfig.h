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

#ifndef FEATURE_CORE_FEATUREPIPE_VSDOF_DEPTHMAP_6_0_BUFFERCONFIG_BASEBUFFERCONFIG_H_
#define FEATURE_CORE_FEATUREPIPE_VSDOF_DEPTHMAP_6_0_BUFFERCONFIG_BASEBUFFERCONFIG_H_

#include <map>
#include <vector>

#include "tuning_mapping/cam_idx_struct_ext.h"
#include "mtkcam-interfaces/feature/stereo/pipe/IDepthMapPipe.h"
#include "mtkcam-interfaces/utils/TuningUtils/FileDumpNamingRule.h"
#include "mtkcam-interfaces/utils/ndd/INdd.h"

#include "6.0/DepthMapPipeType.h"

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace NSDepthMap {

struct NddItem {
  BufferID_T bid;
  TuningUtils::eModule module;
  TuningUtils::eSensorId sensorId;
  int stage = -1;
  bool dumpIn = false;  // used in on device tuning flow
};

using NddMap_T = std::map<NodeID_T, std::vector<NddItem> >;
using BidMap_T = std::map<DataID_T, std::vector<BufferID_T> >;

class NodeBufferHandler;

class BufferConfig {
 public:
  BufferConfig();
  virtual ~BufferConfig();

 public:
  bool dumpBufferBase(
            NodeBufferHandler* const pHandler,
            const uint32_t reqNo,
            const DataID_T dataID,
            const char* dataName,
            const NodeID_T nodeID,
            const char* nodeName,
            TuningUtils::FILE_DUMP_NAMING_HINT* const dumpHint,
            const uint32_t depthdelay);

  bool dumpNddBufferBase(
            NodeBufferHandler* const pHandler,
            const uint32_t reqNo,
            const DataID_T dataID,
            const char* dataName,
            const NodeID_T nodeID,
            const char* nodeName,
            const uint32_t masterID,
            const uint32_t slaveID,
            const bool isPreview);

  void onDeviceTuning(const uint32_t reqNo,
                      const NodeID_T nodeID,
                      const uint32_t masterID,
                      const uint32_t slaveID,
                      const bool isPreview,
                      const BufferID_T bufferID,
                      mcam::IImageBuffer* const pBuffer);

 private:
  void constructBidMap();
  void constructNddMap();

  void readBackImage(const char* pUsername,
                     const uint32_t reqNo,
                     const TuningUtils::eModule module,
                     const int32_t stage,
                     const int32_t layer,
                     const int32_t action,
                     const uint32_t sensorID,
                     mcam::IImageBuffer* const pBuffer);

  void addBidMapItem(const DataID_T id, BufferID_T* p);
  void addNddMapItem(const NodeID_T nodeID, NddItem* p);

 private:
  BidMap_T mBidMap;
  NddMap_T mNddMap;
};

}  // namespace NSDepthMap
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam

#endif  // FEATURE_CORE_FEATUREPIPE_VSDOF_DEPTHMAP_6_0_BUFFERCONFIG_BASEBUFFERCONFIG_H_
