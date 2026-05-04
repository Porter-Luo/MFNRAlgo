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
#ifndef INCLUDE_MTKCAM_CORE_FEATURE_MFNR_IMFLLCAPTURER_H_
#define INCLUDE_MTKCAM_CORE_FEATURE_MFNR_IMFLLCAPTURER_H_

#include "IMfllEvents.h"
#include "IMfllImageBuffer.h"
#include "MfllDefs.h"
#include "MfllTypes.h"

#include <memory>
#include <vector>

/* give a symbol here avoid nested include */
namespace mfll {
class IMfllCore;
};

namespace mfll {
/**
 *  MfllCapturer has responsibility to provide YUV and QYUV frames for MfllCore.
 *  Usually, capturer should accept RAW buffers from outside, so here we provide
 *  an interface: IMfllCapturer::queueSourceImage to queue full size RAW to
 *  capturer which should be thread-safe function.
 *
 *  Furthurmore, IMfllCapturer has responsibility to invoke
 *  MfllCore::doAllocRawBuffer
 *  MfllCore::doAllocQyuvBuffer
 *  while capturing in the implementation
 */
class IMfllCapturer {
 public:
  enum class Type {
    RawCapturer,
    YuvCapturer,
  };

 public:
  /**
   *  Create Instance, IMfllCapturer provides different type of capturer for
   *  different purposes.
   *
   *  @param t                    - Type of capturer to be created.
   *  @retrun                     - Instance of IMfllCapturer, if the type of
   *                                capturer is not supported, this method
   *                                returns nullptr.
   */
  static std::shared_ptr<IMfllCapturer> createInstance(
      Type t = Type::RawCapturer);

 public:
  /**
   *  Capture frames with synchronized call. The caller thread will be blocked
   * until frame capturing has been done.
   *
   *  @param[out] raws             - A container will contain captured frames if
   * returns MfllErr_Ok. Caller have to prepare IMfllImageBuffer with the same
   * width and height to capture.
   *  @param[out] rrzos            - A container will contain captured resized
   * raw frames.
   *  @param[out] gmvs             - A container will contain global motion
   * vector information.
   *  @param[out] status           - A container contains results of every
   * frame. If failed, the status will be non-zero
   *  @return                      - If succeed returns MfllErr_Ok.
   *  @note                        - After invoked this method and returns Ok,
   * the frame number will be updated. Invoke getCapturedFrameNum to retrieve
   * frame number. All vector size is supposed to be the same but size of
   * parameter "gmvs" should be (n-1).
   */
  virtual enum MfllErr captureFrames(
      unsigned int captureFrameNum,
      std::vector<std::shared_ptr<IMfllImageBuffer>*>& raws,
      std::vector<std::shared_ptr<IMfllImageBuffer>*>& rrzos,
      std::vector<MfllMotionVector_t*>& gmvs,
      std::vector<int>& status) = 0;

  /**
   *  Capture frames with synchronized call. The caller thread will be blocked
   * until frame capturing has been done.
   *
   *  @param[out] raws             - A container will contain captured frames if
   * returns MfllErr_Ok. Caller have to prepare IMfllImageBuffer with the same
   * width and height to capture.
   *  @param[out] rrzos            - A container will contain captured resized
   * raw frames.
   *  @param[out] qyuvs            - A container will contain captured framees
   * in QYUV format.
   *  @param[out] gmvs             - A container will contain global motion
   * vector information.
   *  @param[out] status           - A container contains results of every
   * frame. If failed, the status will be non-zero
   *  @return                      - If succeed returns MfllErr_Ok.
   *  @note                        - After invoked this method and returns Ok,
   * the frame number will be updated. Invoke getCapturedFrameNum to retrieve
   * frame number. All vector size is supposed to be the same but size of
   * parameter "gmvs" should be (n-1).
   */
  virtual enum MfllErr captureFrames(
      unsigned int captureFrameNum,
      std::vector<std::shared_ptr<IMfllImageBuffer>*>& raws,
      std::vector<std::shared_ptr<IMfllImageBuffer>*>& rrzos,
      std::vector<std::shared_ptr<IMfllImageBuffer>*>& qyuvs,
      std::vector<MfllMotionVector_t*>& gmvs,
      std::vector<int>& status) = 0;

  /**
   *  Capture frames with synchronized call. The caller thread will be blocked
   * until frame capturing has been done.
   *  @param[out] raws
   *  @param[out] rrzos
   *  @param[out] yuvs
   *  @param[out] qyuvs
   *  @param[out] gmvs
   *  @param[out] status           - A container contains results of every
   * frame. If failed, the status will be non-zero
   *  @return
   *  @note
   */
  virtual enum MfllErr captureFrames(
      unsigned int captureFrameNum,
      std::vector<std::shared_ptr<IMfllImageBuffer>*>& raws,
      std::vector<std::shared_ptr<IMfllImageBuffer>*>& rrzos,
      std::vector<std::shared_ptr<IMfllImageBuffer>*>& yuvs,
      std::vector<std::shared_ptr<IMfllImageBuffer>*>& qyuvs,
      std::vector<MfllMotionVector_t*>& gmvs,
      std::vector<int>& status) = 0;

  /**
   *  Capture frames with synchronized call. The caller thread will be blocked
   * until frame capturing has been done.
   *  @param[in]  requestNo
   *  @param[out] yuvs
   *  @param[out] qyuvs
   *  @param[out] gmvs
   *  @param[out] status           - A container contains results of every
   * frame. If failed, the status will be non-zero
   *  @return
   *  @note
   */
  virtual enum MfllErr captureFrames(unsigned int requestNo,
                                     std::shared_ptr<IMfllImageBuffer>* yuvs,
                                     std::shared_ptr<IMfllImageBuffer>* qyuvs,
                                     MfllMotionVector_t* gmvs,
                                     int& status) {
    /*default not supported*/
    return MfllErr_NotSupported;
  }

  /**
   *  Retrieve captured frame number.
   *
   *  @return                 - This method will be avaiable when frames are
   * captured, or retruns 0 as initial state.
   */
  virtual unsigned int getCapturedFrameNum(void) = 0;

  /**
   *  Give reference of IMfllCore
   *  @param c                - IMfllCore address
   */
  virtual void setMfllCore(IMfllCore* c) = 0;

  /**
   *  Tell MfllMfb what mode is using now
   *  @param mode             - Mode to tell, default is MfllMode_NormalMfll
   */
  virtual void setShotMode(const enum MfllMode& mode) = 0;

  /**
   *  MfllCapturer will dispatch events therefore the IMfllEvents is necessary
   * to be set. Without setting event dispatcher, the related events won't be
   * sent.
   *
   *  @param e                 - A strong pointer of IMfllEvents reference.
   *  @return                  - If succeed returns MfllErr_Ok.
   */
  virtual enum MfllErr registerEventDispatcher(
      const std::shared_ptr<IMfllEvents>& e) = 0;

  /**
   *  To queue the bayer source image to capturer if the source image buffer
   *  is provided from other module.
   *
   *  @param img              - IMfllImageBuffer contains bayer pattern source
   * image.
   *  @return                 - If succeed returns MfllErr_Ok.
   */
  virtual enum MfllErr queueSourceImage(
      std::shared_ptr<IMfllImageBuffer>& img) = 0;

  /**
   *  To queue the mono source image to capturer if the bayer and mono image
   *  buffers are provided from other module.
   *
   *  @param img              - IMfllImageBuffer contains mono pattern source
   * image.
   *  @return                 - If succeed returns MfllErr_Ok;
   */
  virtual enum MfllErr queueSourceMonoImage(
      std::shared_ptr<IMfllImageBuffer>& img) = 0;

  /**
   *  To queue the decso buffer to capturer if the dceso image
   *  buffers are provided from other module.
   *
   *  @param buf              - IMfllImageBuffer contains dceso buffer.
   *  @return                 - If succeed returns MfllErr_Ok;
   */
  virtual enum MfllErr queueSourceTncsoBuf(
      std::shared_ptr<IMfllImageBuffer>& /*buf*/) {
    /*default not supported*/
    return MfllErr_NotImplemented;
  }

  /**
   *  To queue GMV (Global Motion Vector) to capturer if the GMV is provided
   *  from other module.
   *  @param mv               - Gloval motion vector
   *  @return                 - If succeed returns MfllErr_Ok.
   */
  virtual enum MfllErr queueGmv(const MfllMotionVector_t& mv) = 0;

  /**
   *  To queue LCSO buffer to capturer for dump. This is not a necessary API,
   *  just for who want to dump LCSO. LCSO buffer will be assigned by the
   *  argument *param2 of the method IMfllEventListener::doneEvent with
   *  EventType_CaptureRaw.
   *
   *  For example:
   *      void MyEventListener::doneEvent(
   *          EventType           e,
   *          MfllEventStatus_t&  status,
   *          void*               pMfllCore,
   *          void*               param1,
   *          void*               param2
   *          )
   *      {
   *          switch (e) {
   *          case EventType_CaptureRaw:
   *              if (param2 != nullptr) {
   *                  IMfllImageBuffer* pLcsoRaw =
   * static_cast<IMfllImageBuffer*>(param2);
   *                  // save LCSO raw
   *                  pLcsoRaw->saveFile(...);
   *              }
   *              else {
   *                  LOGD("LCSO doesn't exist, won't save it");
   *              }
   *          }
   *      }
   *
   *  @param img              - IMfllImageBuffer contains LCSO buffer.
   *  @return                 - If succeed returns MfllErr_Ok.
   *  @note                   - Please invoke this method before
   * queueSourceImage.
   */
  virtual enum MfllErr queueSourceLcsoImage(
      std::shared_ptr<IMfllImageBuffer>& img) = 0;

  /**
   *  To queue RRZO buffer to capturer for raw domain bss and dump.
   *  This is not a necessary API,
   *  just for who want to dump RRZO. RRZO buffer will be assigned by the
   *  argument *param2 of the method IMfllEventListener::doneEvent with
   *  EventType_CaptureRaw.
   *
   *  For example:
   *      void MyEventListener::doneEvent(
   *          EventType           e,
   *          MfllEventStatus_t&  status,
   *          void*               pMfllCore,
   *          void*               param1,
   *          void*               param2
   *          )
   *      {
   *          switch (e) {
   *          case EventType_CaptureRaw:
   *              if (param2 != nullptr) {
   *                  IMfllImageBuffer* pRrzoRaw =
   * static_cast<IMfllImageBuffer*>(param2);
   *                  // save RRZO raw
   *                  pRrzoRaw->saveFile(...);
   *              }
   *              else {
   *                  LOGD("RRZO doesn't exist, won't save it");
   *              }
   *          }
   *      }
   *
   *  @param img              - IMfllImageBuffer contains RRZO buffer.
   *  @return                 - If succeed returns MfllErr_Ok.
   *  @note                   - Please invoke this method before
   * queueSourceImage.
   */
  virtual enum MfllErr queueSourceRrzoImage(
      std::shared_ptr<IMfllImageBuffer>& /*img*/) { /*not necessary API*/
    return MfllErr_NotImplemented;
  }

 protected:
  virtual ~IMfllCapturer(void) {}
};
};      /* namespace mfll */
#endif  // INCLUDE_MTKCAM_CORE_FEATURE_MFNR_IMFLLCAPTURER_H_
