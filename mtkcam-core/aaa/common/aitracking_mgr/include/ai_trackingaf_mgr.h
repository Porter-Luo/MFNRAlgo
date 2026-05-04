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
 * MediaTek Inc. (C) 2010. All rights reserved.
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
#ifndef AAA_COMMON_AITRACKING_MGR_INCLUDE_AI_TRACKINGAF_MGR_H_
#define AAA_COMMON_AITRACKING_MGR_INCLUDE_AI_TRACKINGAF_MGR_H_

#include <memory>

#include "mtkcam-interfaces/thirdparty/plugin/PipelinePluginType.h"

#include "OThal.h"

using TrackingAFImage = NSCam::NSPipelinePlugin::TrackingAF::TrackingAFImage;
using TrackingAFResult = NSCam::NSPipelinePlugin::TrackingAF::TrackingAFResult;
using ErrCode = NSCam::NSPipelinePlugin::TrackingAF::ErrCode;

class TrackingAFMgr {
  struct DetectResult {
    int mTargetObjectType = -1;
    float mInitROI[4] = {0.0, 0.0, 0.0, 0.0};
    bool mNeedKeepImg = false;
    bool mNeedReplaceImg = false;
    int mErrorCode = S_AIOD_OK;
  };

 public:
  TrackingAFMgr();
  ~TrackingAFMgr();

  bool process(const TrackingAFImage& trackingImage,
                TrackingAFResult& result);

 private:
  void init(const TrackingAFImage& trackingImage);
  bool processTracking(const TrackingAFImage& trackingImage,
                        const DetectResult& detectResult,
                        TrackingAFResult& result);
  bool setTrackingTarget();
  bool prepareTrackingInput(const TrackingAFImage& trackingImage,
                             const DetectResult& detectResult);
  bool fillResult(const TrackingAFImage& trackingImage,
                   const DetectResult& detectResult,
                   TrackingAFResult& result);
  bool isValidOut(float* validResult, float* validSmoothResult,
                  int imgWidth, int imgHeight);
  bool processObjectDetection(const TrackingAFImage& trackingImage,
                               DetectResult& detectResult);
  bool keepTrackingImage(const TrackingAFImage& img);


  // OTHal
  TrackingInitIn gInitInfo;
  DetectionInitIn gInitInfoD;
  ObjectTrackingIn gProcIn;
  ObjectDetectionIn gProcInD;
  ObjectTrackingOut gResultInfo;
  ObjectDetectionOut gResultInfod;
  AIOT_RESULT_INFO_STRUCT gResultInfo_init;
  TuningInfoOut gTuningInfo;

  // TrackingScenario mScenario = Tracking_None;
  std::shared_ptr<OThal> mpAIOTProc = nullptr;
  bool mAFTrigger = false;
  bool mStartTracking = false;
  int mTouchTriggerHint = false;
  bool mDebugLog = false;
  int mDetectionSt = S_AIOD_OK;
  TrackingAFImage mKeptImage;
  int mProcssMS = 33;
  int mLostingMS = 0;
  MUINT8* mKeptImageBuffer = nullptr;

  bool verifyBBox(float fcx, float fcy, float fwidth, float fheight,
    int img_width, int img_height, int min_width, int min_height);
};

#endif  // AAA_COMMON_AITRACKING_MGR_INCLUDE_AI_TRACKINGAF_MGR_H_
