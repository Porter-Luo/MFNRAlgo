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

#ifndef PIPELINE_HWNODE_P1_INCLUDE_STREAM_H_
#define PIPELINE_HWNODE_P1_INCLUDE_STREAM_H_

#define LOG_TAG "MtkCam/P1NodeImp"

#include <memory>
#include <vector>
#include <unordered_map>

#include "P1Common.h"
#include "P1StreamPortMap.h"
#include "P1Utility.h"

using NSCam::camsys::pipemgr::isp7::NodeId;

namespace NSCam {
namespace v3 {
namespace pipeline {
namespace NSP1Node {

class P1ImageStreamInfo;
class P1NodeImp;
class Frame;

enum CROP_SOURCE {
  CROP_SOURCE_IMG_SIZE,
  CROP_SOURCE_ACT_ARRY,
  CROP_SOURCE_APP_META,
  CROP_SOURCE_HAL_META,
  CROP_SOURCE_NONE
};
struct ImageSetting {
  STREAM_IMG type = STREAM_IMG::UNKNOWN;
  MRect crop;
  MSize dst_size;
  mcam::IImageBuffer* buf = {nullptr};
  NodeId node_id = camsys::pipemgr::isp7::NODE_ID_UNKNOWN;
  uint8_t sub_idx;
  int64_t use_case;
};
struct Meta_setting {
  MBOOL hasMetaScalerCrop = MFALSE;
  MRect rectScalerCrop;
  MRect rectScalerCropAfterTransform;
  MRect rectHalCrop;
  MRect activeArray;
  MRect rectImgSize;
  MSize sensorSize;
  CROP_SOURCE useCropSource = CROP_SOURCE_NONE;
};
class Stream {
 public:
  Stream(StreamId_T streamId,
         STREAM_IMG,
         const std::shared_ptr<P1ImageStreamInfo>& streamInfo,
         std::weak_ptr<P1NodeImp>& p1,
         std::shared_ptr<IPipelineFrame>& frame,
         const std::weak_ptr<Frame>& wpFrame);
  virtual ~Stream() = default;
  virtual int32_t init();
  virtual int32_t acquire();
  virtual int32_t updateSetting(IMetadata* appMeta,
                                std::unordered_map<StreamId_T, MRect>& cropTbl);
  virtual ImageSetting& getImgSetting(MINT32 index);
  virtual int32_t getImgSettingSize();
  virtual Meta_setting& getMetaSetting() { return mMeta_setting; }
  virtual int32_t release();
  virtual int32_t uninit();
  virtual int32_t updateStatus(MBOOL);
  virtual StreamId_T getStreamId() { return mStreamId; }
  virtual int64_t getStreamUseCase();

 private:
  const char* getClassName() { return mClassName; }
  std::shared_ptr<IImageStreamBuffer> mpImgStreamBuffer;
  std::shared_ptr<P1ImageStreamInfo> mpImageStreamInfo;
  std::vector<ImageSetting> mvImgSetting;
  StreamId_T mStreamId;
  std::weak_ptr<P1NodeImp> mwp1_helper;
  std::shared_ptr<IPipelineFrame> mpframe;
  STREAM_IMG mImg_type;
  Meta_setting mMeta_setting;
  std::weak_ptr<Frame> mwpFrame;
  FrameImageStreamHandler mStreamHandler;
  const char* mClassName;
};

void dumpCropSetting(MINT32 frmNo, MINT32 ReqNo,
        const std::unordered_map<StreamId_T, Meta_setting*>& vMetaSetting);
/*
class Base_Img : public Stream {
public:
    Base_Img() = default;
    virtual ~Base_Img() = default;
    int32_t init();
    int32_t acquire();
    int32_t release();
    int32_t uninit();
    int32_t updateStatue(unint32_t);
};

class FULL_IMG : public Stream {
public:
    FULL_IMG()
    : Base_Img() {}
    virtual ~FULL_IMG() = default;
private:
    sp<IImageStreamBuffer> mpImgStreamBuffer;
    std::shared_ptr<ImageSetting> mImgSetting;
    std::shared_ptr<IStreamHandler> mStreamHandler;
    uint32_t mStatus;
};

class RESIZE_RAW : public Stream {
public:
    RESIZE_RAW()
    : Base_Img() {}
private:
    sp<IImageStreamBuffer> mpImgStreamBuffer;
    std::shared_ptr<ImageSetting> mImgSetting;
    std::shared_ptr<IStreamHandler> mStreamHandler;
    uint32_t mStatus;
};

class PREV_YUV : public Stream {
public:
    PREV_YUV()
    : Base_Img() {}
private:
    sp<IImageStreamBuffer> mpImgStreamBuffer;
    std::shared_ptr<ImageSetting> mImgSetting;
    std::shared_ptr<IStreamHandler> mStreamHandler;
    uint32_t mStatus;
};

*/
};      // namespace NSP1Node
};      // namespace pipeline
};      // namespace v3
};      // namespace NSCam
#endif  // PIPELINE_HWNODE_P1_INCLUDE_STREAM_H_
