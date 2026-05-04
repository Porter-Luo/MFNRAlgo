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

#ifndef PIPELINE_HWNODE_P1_INCLUDE_P1UTILITY_H_
#define PIPELINE_HWNODE_P1_INCLUDE_P1UTILITY_H_

#define LOG_TAG "MtkCam/P1NodeImp"

#include <memory>
#include <vector>
#include <unordered_map>
#include <utility>

#include "P1Common.h"

namespace NSCam {
namespace v3 {
namespace pipeline {
namespace NSP1Node {

class P1ImageStreamInfo;
struct ImageSetting;
struct Meta_setting;

class IStreamHandler {
 public:
  enum class STATUS { INIT, SUCCESS, FAILED };
  IStreamHandler() = default;
  virtual ~IStreamHandler() = default;
  virtual int32_t init();
  virtual int32_t acquireBuffer();
  virtual int32_t getImageBuffer(MINT8 const idx,
                                 std::shared_ptr<mcam::IImageBuffer>& rImgBuf);
  virtual int32_t updateSetting(IMetadata* appMeta,
                                std::unordered_map<StreamId_T, MRect>& cropTbl,
                                ImageSetting& setting,
                                Meta_setting& meta_setting);
  virtual int32_t putImageBuffer(MINT8 const idx);
  virtual int32_t releaseBuffer();
  virtual int32_t uninit();
  virtual void setStatus(STATUS);
  virtual int32_t getStreamUsage();
  virtual int64_t getStreamUseCase();
  virtual int32_t getBufferCount();
};

class P1NodeImp;
class Frame;

class FrameImageStreamHandler : public IStreamHandler {
 public:
  FrameImageStreamHandler(StreamId_T,
                          const std::shared_ptr<P1ImageStreamInfo>&,
                          std::weak_ptr<P1NodeImp>&,
                          std::shared_ptr<IPipelineFrame>&,
                          const std::weak_ptr<Frame>&);
  virtual ~FrameImageStreamHandler() = default;
  virtual int32_t init();
  virtual int32_t acquireBuffer();
  virtual int32_t updateSetting(IMetadata* appMeta,
                                std::unordered_map<StreamId_T, MRect>& cropTbl,
                                ImageSetting& setting,
                                Meta_setting& meta_setting);
  virtual int32_t releaseBuffer();
  virtual int32_t getImageBuffer(MINT8 const idx,
                                 std::shared_ptr<mcam::IImageBuffer>& rImgBuf);
  virtual int32_t putImageBuffer(MINT8 const idx);
  virtual int32_t uninit();
  virtual void setStatus(STATUS);
  virtual int32_t getStreamUsage();
  virtual int64_t getStreamUseCase();
  virtual int32_t getBufferCount();

 private:
  void validateStream(ImageSetting&, Meta_setting&, STREAM_IMG);
  const char* getClassName() { return mClassName; }
  // construct data
  StreamId_T mStreamId;
  std::shared_ptr<P1ImageStreamInfo> mpImageStreamInfo;
  std::shared_ptr<IPipelineFrame> mpframe;
  std::weak_ptr<P1NodeImp> mwp1_helper;
  STATUS mStatus;
  // image data
  std::shared_ptr<IImageStreamBuffer> mpImageStreamBuffer;
  std::shared_ptr<mcam::IImageBufferHeap> mpImageBufferHeap;
  std::vector<std::pair<std::shared_ptr<mcam::IImageBuffer>, bool>>
    mvImageBuffer;
  std::weak_ptr<Frame> mwpFrame;
  MINT32 mLogLevel = 0;
  const char* mClassName;
  MBOOL mIsAcquired;
};


};  // namespace NSP1Node
};  // namespace pipeline
};  // namespace v3
};  // namespace NSCam

#endif  // PIPELINE_HWNODE_P1_INCLUDE_P1UTILITY_H_
