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

#include "StreamingFeatureNode.h"

#include "featurePipe/streaming/NextIO.h"

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {

const char* NextIO_Policy::toName(const Node_T* node) {
  return node ? node->getName() : "null";
}

const char* NextIO_Policy::toName(const Stream_T& stream) {
  return stream.c_str();
}

const char* NextIO_Policy::toName(const DataID_T& id) {
  return toName(id);
}

bool NextIO_Policy::isShareable(const NextIO& lhs, const NextIO& rhs) {
  bool ret = true;
  bool inlineWarp = false;
  if (inlineWarp) {
    ret = (lhs.mStream.isRecord() == rhs.mStream.isRecord());
  }
  ret = ret && lhs.isShareable(rhs);
  return ret;
}

bool NextIO_Policy::isHighPriority(const NextIO& io) {
  return io.isHighPriority();
}

ImgBuffer NextIO_Policy::acquire(const Pool_T& pool) {
  return pool ? pool->requestIIBuffer() : Buffer_T();
}

NextIO_Policy::BufHolder_T NextIO_Policy::createBufHolder(const Pool_T& pool) {
  BufHolder_T holder;
  if (pool) {
    holder = std::make_shared<NextBufHolder>(pool);
  }
  return holder;
}

NextIO_Stream NextIO_Policy::basicDispatch(const ReqInfo_T& reqInfo,
                                           const StreamSet_T& avail,
                                           const Stream_T& from) {
  (void)reqInfo;
  (void)avail;
  (void)from;
  return Stream_T::PREVIEW;
}

}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam
