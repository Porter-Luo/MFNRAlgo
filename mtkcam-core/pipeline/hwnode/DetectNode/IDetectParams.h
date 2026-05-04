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
 * MediaTek Inc. (C) 2022. All rights reserved.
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

#ifndef PIPELINE_HWNODE_DETECTNODE_IDETECTPARAMS_H_
#define PIPELINE_HWNODE_DETECTNODE_IDETECTPARAMS_H_

#include <mtkcam-interfaces/def/CameraInfo.h>
#include <mtkcam-interfaces/pipeline/stream/IStreamBuffer.h>
#include <mtkcam-interfaces/pipeline/stream/IStreamInfo.h>

#include <memory>

namespace NSCam {
namespace v3 {
namespace pipeline {

/**
   * IDetectInitParams: the parameters for IDetectProcessor to initialize
   *
   * @param openId: the sensor id of current detect node
   * @param cameraInfoMap: static camera info
   */
struct IDetectInitParams {
  int32_t openId = 0;
  CameraInfoMapT cameraInfoMap;
};

/**
   * IDetectConfigParams: the parameters for IDetectProcessor to configure
   *
   * @param inAppMeta: input app meta stream info
   * @param inHalMeta: input hal meta stream info
   * @param outAppMeta: output app meta stream info
   * @param inImage: input image stream info
   * @param inAITrackingYuv: input AI YUV stream info
   * @param baseSensorId: the id of the sensor which used to represent active array
   * @param strategyType: the type of face detection strategy
   * @param fdFps: the target FPS of face detection
   * @param isDirectYuv: indicate whether the source of input image is P1
   * @param isEisOn: indicate whether EIS is running
   * @param isVsdof: indicate whether detection is running under VSDOF mode
   * @param isEarlyCallback: indicate whether the processor should return
   *                         latest result first, then running detection
   * @param isTrackingAF: indicate whether TrackingAF is running
   * @param isVideoMode: indicate whether is in video mode
   * @param isMDPTZ: indicate whether is MDPTZ
   * @param trackingAFFps: the target FPS of TrackingAF
   * @param openId: the sensor id of current detect node
   * @param displaySize: the size of display stream
   */
struct IDetectConfigParams {
  std::shared_ptr<IMetaStreamInfo> inAppMeta;
  std::shared_ptr<IMetaStreamInfo> inHalMeta;
  std::shared_ptr<IMetaStreamInfo> outAppMeta;
  std::shared_ptr<IImageStreamInfo> inImage;
  std::shared_ptr<IImageStreamInfo> inAITrackingYuv;
  int32_t baseSensorId;
  int32_t strategyType;
  int32_t fdFps;
  int trackingAFFps = 30;
  int openId = -1;
  int mtkEisMargin = 0;
  MSize displaySize;
  bool isDirectYuv;
  bool isEisOn;
  bool isFscOn;
  bool isVsdof;
  bool isEarlyCallback;
  bool isTrackingAF = false;
  bool isVideoMode = false;
  bool isMDPTZ = false;
};

/**
 * IDetectFrame: the frame for IDetectProcessor to process
 *
 * @param isReprocessFrame: indicate whether this frame is reprocessed frame
 * @param isMainSensor: indicate whether the sensor of current detect node is preview sensor
 * @param isMultiZoom: indicate whether detection in running under multi-zoom mode
 * @param frameNo: the frame number of current frame
 * @param openId: the sensor id of current detect node
 * @param outAppMetaStreamBuffer: the output app meta stream buffer
 * @param outPhysicalMetaStreamBuffer: the output physical meta stream buffer
 * @param inAppMetaStreamBuffer: the input app meta stream buffer
 * @param inHalMetaStreamBuffer: the input hal meta stream buffer
 * @param inImageStreamBuffer: the input image stream buffer
 * @param inAITrackingYuvStreamBuffer: the input AI YUV stream buffer
 * @param inAppMeta: the input app metadata
 * @param inHalMeta: the input hal metadata
 * @param outAppMeta: the output app metadata
 * @param outPhysicalMeta: the output physical metadata
 * @param inImageBufferHeap: the input image buffer heap
 * @param inImage: the input iamge buffer
 * @param inAITrackingYuvBufferHeap: the AI YUV image buffer heap
 * @param inAITrackingYuv: the AI YUV image buffer
 * @param earlyCallback: the early callback function
 * @param callback: the callback function
 * @param partialCallback: the partial callback function
 */
struct IDetectFrame {
  bool isReprocessFrame;
  bool isMainSensor;
  bool isMultiZoom;
  bool getAppOutMetaSuccess = true;
  int32_t frameNo;
  int openId = -1;
  const char* nodeName;
  std::shared_ptr<IMetaStreamBuffer> outAppMetaStreamBuffer = nullptr;
  std::shared_ptr<IMetaStreamBuffer> outPhysicalMetaStreamBuffer = nullptr;
  std::shared_ptr<IMetaStreamBuffer> inAppMetaStreamBuffer = nullptr;
  std::shared_ptr<IMetaStreamBuffer> inHalMetaStreamBuffer = nullptr;
  std::shared_ptr<IImageStreamBuffer> inImageStreamBuffer = nullptr;
  std::shared_ptr<IImageStreamBuffer> inAITrackingYuvStreamBuffer = nullptr;
  IMetadata* inAppMeta = nullptr;
  IMetadata* inHalMeta = nullptr;
  IMetadata* outAppMeta = nullptr;
  IMetadata* outPhysicalMeta = nullptr;
  IMetadata  partialCbMeta;
  std::shared_ptr<mcam::IImageBufferHeap> inImageBufferHeap = nullptr;
  std::shared_ptr<mcam::IImageBuffer> inImage = nullptr;
  std::shared_ptr<mcam::IImageBufferHeap> inAITrackingYuvBufferHeap = nullptr;
  std::shared_ptr<mcam::IImageBuffer> inAITrackingYuv = nullptr;
  std::function<void(uint32_t frameNo, uint32_t feature)> earlyCallback;
  std::function<void(uint32_t frameNo, uint32_t feature)> callback;
  std::function<void(uint32_t frameNo, IMetadata const* partialAppMeta)>
                                                        partialCallback;
};

}  // namespace pipeline
}  // namespace v3
}  // namespace NSCam

#endif  // PIPELINE_HWNODE_DETECTNODE_IDETECTPARAMS_H_
