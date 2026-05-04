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

#ifndef INCLUDE_MTKCAM_CORE_FEATURE_AICOLOR_ICAPTUREAICOLOR_H_
#define INCLUDE_MTKCAM_CORE_FEATURE_AICOLOR_ICAPTUREAICOLOR_H_

#include <mtkcam-interfaces/utils/imgbuf/IImageBuffer.h>
#include <mtkcam-interfaces/isphal/IspTuningMeta.h>
#include <mtkcam-interfaces/def/common.h>
#include <mtkcam-core/feature/aiseg/aiseg_hal.h>
#include <mtkcam-halif/utils/metadata/1.x/IMetadata.h>
#include <semaphore.h>

#include <memory>

namespace NSCam {
namespace CaptureAIColor {
/**
 * This is the interface of common module for capture AI assisted color.
 * AI assisted color needs the segmentation map as a hint to achieve color
 * tuning preference for different kinds of labels. For example, we can tune
 * the color of sky into azure blue and keep the blue on the clothes.
 * AI color can combine with any capture feature and ICaptureAIColor can do
 * the job of the common part. The main job of ICaptureAIColor is to generate
 * segmentation map and "AiCaptureInfo" which is the input of AI color FW.
 * There are three main APIs. First, "propose" is used to query whether AI color
 * should be turn on in this capture shot. "process" is used to trigger
 * calculation and "getResult" is used to get the label map and the
 * AiCaptureInfo.
 */
class ICaptureAIColor {
 public:
  /**
   * Creator of ICaptureAIColor instance.
   * @param init Input for the API createInstance.
   * @return The shared_ptr of ICaptureAIColor.
   */
  struct InitParam {
    IMetadata* halMetadata = nullptr;  // A HAL metadata with the iso value.
    IMetadata* appMetadata = nullptr;  // An App metadata.
    MINT32 sensorID = -1;     // halSensorDev_e sensorID;
  };
  static std::shared_ptr<ICaptureAIColor> createInstance(const InitParam &init);

  /**
   * Propose if user should turn on AI color or not and the yuv size which is
   * the input yuv for the AisegHal.
   * @return The propose result.
   */
  struct ProposeOutParam {
    bool enable = false;  // Enable AIColor
    bool enable_nr = false;  // Enable NR
    bool enable_ee = false;  // Enable EE
    MINT32 limit_yuv_height = 0;
    MINT32 limit_yuv_width = 0;
  };
  virtual ProposeOutParam propose() = 0;

  /**
   * If the result from the propose() API is true, then user should call this API
   * to init the AIColor model.
   * @return The result of initing the CaptureAIColor model. True for initing
   * success, false for initing failure. If the model has already initialized, the
   * returned result will also be true.
   * @note User should call this function before calling process().
   * @note User shouldn't call process() if the returned result from this API is false.
   * @note This API was updated at ISP7SP.
   */
  virtual bool init() = 0;

  /**
   * User can choose TIMING for semaphore provided by user to sem_post() or
   * sem_wait() inside CaptureAIColor. User should use this enum by process()
   * @param TIMING_NONE No need semaphore
   * @param TIMING_POST_BEFORE_ENQUE_TRAW sem_post() before enquing TRAW
   */
  enum TIMING {
    TIMING_NONE = 0,
    TIMING_POST_AFTER_ENQUE_TRAW,
  };

  /**
   * In the processing, we would brighten and resize the input YUV to 400*400.
   * Next, trigger the AI segmentation process with the 400x400 YUV as input.
   * Call getResult to get the output of process.
   * @param in The input of the API process.
   * @param semaphore
   * @param timing The timing user wants to set semaphore at
   */
  struct ProcessInParam {
    mcam::IImageBuffer* image = nullptr;  // YUV420 8bit from P1 stage
    std::shared_ptr<sem_t> semaphore = nullptr;
    TIMING timing = TIMING_NONE;
  };
  virtual MVOID process(const ProcessInParam &in) = 0;

  /**
   * This API would return the status of ICaptureAIColor.
   * @return The status of ICaptureAIColor.
   */
  enum ProcessStatus {
    kNotCalled = 0,
    kProcessing,
    kProcessed
  };
  virtual ProcessStatus isProcessed() = 0;

  /**
   * Use this API to get AiCaptureInfo and segment map.
   * @param label_map The segmentation map is used as the input of URZS2T.
   * @param out AiCaptureInfo is used as the input for FW_AICS.
   * Please use ISP external buffer to set it into ISP HAL. Please refer to
   * kISPExtBif_IN_AI_COLOR_CAPTURE_INFO.
   * @note There are three different situations:
   * 1. The API process hasn't been called - getResult will return NE.
   * 2. The API process is processing - getResult will wait until the API process
   * is done and return the output for FW_AICS.
   * 3. The API process is done - getResult will return the output for FW_AICS immediately.
   */
  virtual MVOID getResult(std::shared_ptr<mcam::IImageBuffer> &label_map,
    mtk::isphal::AiCaptureInfo &out) = 0;

  /**
   * Accessor
   * @return The timestamp of the instance.
   */
  virtual MINT32 getTimeStamp() = 0;

  /**
   * To achieve the best performance of Capture AI Assisted Color module, we reuse
   * the AIColor model by the sensorID to save the AIColor model's initing and
   * uniniting time. Call this function to get the AIColorCookie instance. The number
   * of AIColorCookie represents the number of the existing CapturePipe. If the number of
   * AIColorCookie becomes 1 from 0, the AIColor model will be initialized and saved
   * for other user (eg: CapturePipe). On the contrast, if the number of AIColorCookie
   * becomes 0 from 1. The AIColor model will be uninitialized.
   */
  class AIColorCookie {
   public:
    AIColorCookie();
    virtual ~AIColorCookie();
  };
  static std::unique_ptr<ICaptureAIColor::AIColorCookie>
    initAIColor();

 public:
  virtual ~ICaptureAIColor() {}
};  // class ICaptureAIColor

/**
 * To achieve the best performance of Capture AI Assisted Color module, we need
 * to parallel the processing of AI Assisted Color module and capture feature.
 * For example, we could call "process" in AINR flow and getResult in LPNR to
 * achieve better performance. AINR create and process CaptureAIColor and push
 * it into the container. LPNR pop the instance and call getResult to finish
 * AI color flow.
 */
class ICaptureAIColorContainer {
 public:
  /**
   * Push ICaptureAIColor instance into ICaptureAIColorContainer. User would
   * get the non-zero unique key if the action is OK. User uses the unique
   * key to pop out the instance.
   * @param ai_color The instance to be push.
   * @return The unique key for popping out the instance.
   */
  static MINT32 push(std::shared_ptr<ICaptureAIColor> ai_color);

  /**
   * Pop out the ICaptureAIColor instance with the unique key.
   * @param key The unique key from push.
   * @param ai_color Would be not nullptr if the pop is OK.
   * @note Will return NE if ai_color is nullptr.
   */
  static MVOID pop(MINT32 key, std::shared_ptr<ICaptureAIColor> &ai_color);
};  // class ICaptureAIColorContainer

};  // namespace CaptureAIColor
};  // namespace NSCam

#endif  // INCLUDE_MTKCAM_CORE_FEATURE_AICOLOR_ICAPTUREAICOLOR_H_
