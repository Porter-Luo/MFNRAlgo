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
 * MediaTek Inc. (C) 2021. All rights reserved.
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

#ifndef FEATURE_CORE_FEATUREPIPE_STREAMING_NEXTIO_H_
#define FEATURE_CORE_FEATUREPIPE_STREAMING_NEXTIO_H_

#include <fpipe/IOUtil.h>

#include <memory>


#include "NextIO_Demand.h"
#include "NextIO_Request.h"
#include "NextIO_ReqInfo.h"
#include "NextIO_StreamSet.h"
#include "NextIO_StreamOutMap.h"

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {

class StreamingFeatureNode;

class NextIO_Policy {
 public:
  using Buffer_T = ImgBuffer;
  using DataID_T = DataID;
  using Demand_T = NextIO_Demand;
  using DemandHint_T = NextIO_DemandHint;
  using NextIO_T = NextIO;
  using Node_T = NextIO_RequestMap::Node_T;
  using Pool_T = std::shared_ptr<IBufferPool>;
  using BufHolder_T = std::shared_ptr<NextBufHolder>;
  using RequestMap_T = NextIO_RequestMap;
  using ReqInfo_T = NextIO_ReqInfo;
  using Stream_T = NextIO_StreamSet::Stream_T;
  using StreamOutMap_T = NextIO_StreamOutMap;
  using StreamSet_T = NextIO_StreamSet;

 public:
  static const char* toName(const Node_T* node);
  static const char* toName(const Stream_T& stream);
  static const char* toName(const DataID_T& id);
  static bool isShareable(const NextIO& lhs, const NextIO& rhs);
  static bool isHighPriority(const NextIO& io);
  static ImgBuffer acquire(const Pool_T& pool);
  static BufHolder_T createBufHolder(const Pool_T& pool);

 public:
  static Stream_T basicDispatch(const ReqInfo_T& reqInfo,
                                const StreamSet_T& avail,
                                const Stream_T& from);
};

using IOCtrl = IOControl<NextIO_Policy>;
using IOReq = NextIO_Request;
using IOReqMap = NextIO_RequestMap;
using IOReqInfo = NextIO_ReqInfo;
using IODemand = NextIO_Demand;
using IODemandHint = NextIO_DemandHint;
using IOStreamType = NextIO_Stream;
using IOStreamOutMap = NextIO_StreamOutMap;

}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam

#endif  // FEATURE_CORE_FEATUREPIPE_STREAMING_NEXTIO_H_
