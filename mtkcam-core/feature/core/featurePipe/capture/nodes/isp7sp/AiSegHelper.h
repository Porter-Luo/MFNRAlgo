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
#ifndef FEATURE_CORE_FEATUREPIPE_CAPTURE_NODES_ISP7SP_AISEGHELPER_H_
#define FEATURE_CORE_FEATUREPIPE_CAPTURE_NODES_ISP7SP_AISEGHELPER_H_

#include <memory>
//
#include "mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h"
#include "mtkcam-core/feature/AIColor/ICaptureAIColor.h"
//
#include "featurePipe/capture/nodes/isp7sp/P2ANode.h"

//
using NSIspTuning::EStage_T;
//
using NSCam::CaptureAIColor::ICaptureAIColor;
using NSCam::CaptureAIColor::ICaptureAIColorContainer;

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace NSCapture {
class AiSegHelper {
 public:
  struct InitParam {
    IMetadata* halMeta = nullptr;
    IMetadata* appMeta = nullptr;
    MINT32 sensorId = 0;
    MINT32 aiSegKey = -1;
    MSize capYuvSize = MSize(0, 0);
    MSize f1YuvSize = MSize(0, 0);
    MSize f0YuvSize = MSize(0, 0);
    bool isCallbackAiSeg = false;
  };
  explicit AiSegHelper(const InitParam &initParam);

  std::shared_ptr<ICaptureAIColor> getCaptureAiSeg();
  bool queryAIColorEnable();
  bool queryNrEnable();
  bool queryEeEnable();

  /**
   * List the possible flows LPNR with AiSeg
   * @param LPNR_AISEG_FLOW_NONE No need to do AiSeg
   * @param LPNR_AISEG_FLOW_TRAW_F1 Use Traw F1 YUVO as CaptureAiSeg input
   * @param LPNR_AISEG_FLOW_TRAW_F0 Use Traw F0 YUVO as CaptureAiSeg input
   * @param LPNR_AISEG_FLOW_CAP_YUV Use Cap YUV as CaptureAiSeg input
   * @param LPNR_AISEG_FLOW_AI_CAPTURE Has processed earlier in AI Capture
   */
  enum LPNR_AISEG_FLOW {
    LPNR_AISEG_FLOW_NONE,
    LPNR_AISEG_FLOW_TRAW_F1,
    LPNR_AISEG_FLOW_TRAW_F0,
    LPNR_AISEG_FLOW_CAP_YUV,
    LPNR_AISEG_FLOW_AI_CAPTURE,
  };
  LPNR_AISEG_FLOW queryFlow();

 private:
  std::shared_ptr<ICaptureAIColor> createCaptureAiSeg(IMetadata* halMeta,
      IMetadata* appMeta, MINT32 sensorId, MINT32 aiSegKey);
  ICaptureAIColor::ProposeOutParam proposeAiSeg(const MINT32 sensorId,
      const IMetadata* halMeta);
  LPNR_AISEG_FLOW initAiSegAndDecideFlow(
    ICaptureAIColor::ProposeOutParam proposeOutParam, const MSize &capYuvSize,
    const MSize &f1YuvSize, const MSize &f0YuvSize);

 private:
  std::shared_ptr<ICaptureAIColor> mCaptureAiSeg;
  LPNR_AISEG_FLOW mAiSegFlow = LPNR_AISEG_FLOW_NONE;
  bool mAIColorEnable = false;
  bool mNrEnable = false;
  bool mEeEnable = false;
};

}  // namespace NSCapture
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam
#endif  // FEATURE_CORE_FEATUREPIPE_CAPTURE_NODES_ISP7SP_AISEGHELPER_H_
