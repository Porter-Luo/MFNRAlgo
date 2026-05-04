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
 * MediaTek Inc. (C) 2020. All rights reserved.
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
#ifndef PIPELINE_HWNODE_P1_INCLUDE_P1IMAGESTREAMINFO_H_
#define PIPELINE_HWNODE_P1_INCLUDE_P1IMAGESTREAMINFO_H_

#include <memory>

#include "P1Common.h"

namespace NSCam {
namespace v3 {
namespace pipeline {
namespace NSP1Node {

using SttInfo = NSCam::plugin::streaminfo::P1STT;
using QueryData = NSCam::v3::IStreamInfo::QueryPrivateData;

enum class STREAM_IMG;

class P1ImageStreamInfo {
 public:
  P1ImageStreamInfo(const std::shared_ptr<IImageStreamInfo>& info,
      STREAM_IMG mId)
    : mInfo(info), mStreamImg(mId) {}

 public:
  const SttInfo* getSttInfo();
  const ImageBufferInfo* getSttInfoPtr();
  MSize getImgSize();
  MINT getImgFormat();
  IImageStreamInfo::BufPlanes_t const& getBufPlanes();
  ImageBufferInfo const& getImageBufferInfo();
  MBOOL isSttExist();

 public:
  char const* getStreamName() {
    if (mInfo)
      return mInfo->getStreamName();
    return 0;
  }
  StreamId_T getStreamId() {
    if (mInfo)
      return mInfo->getStreamId();
    return 0;
  }
  int64_t getStreamUseCase() {
    if (mInfo)
      return mInfo->getStreamUseCase();
    return 0;
  }

  MBOOL isSecure() { return mInfo->isSecure(); }
  auto queryPrivateData() { return mInfo->queryPrivateData(); }

 private:
  std::shared_ptr<IImageStreamInfo> mInfo;
  [[maybe_unused]] STREAM_IMG mStreamImg;
};  // P1ImageStreamInfo

};  // namespace NSP1Node
};  // namespace pipeline
};  // namespace v3
};  // namespace NSCam

#endif  // PIPELINE_HWNODE_P1_INCLUDE_P1IMAGESTREAMINFO_H_
