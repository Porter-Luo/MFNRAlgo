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
#ifndef INCLUDE_MTKCAM_CORE_FEATURE_MFNR_IMFLLCORE_H_
#define INCLUDE_MTKCAM_CORE_FEATURE_MFNR_IMFLLCORE_H_

#include "IMfllCapturer.h"
#include "IMfllEventListener.h"
#include "IMfllEvents.h"
#include "IMfllExifInfo.h"
#include "IMfllMfb.h"
#include "MfllDefs.h"
#include "MfllTypes.h"

#include <mtkcam-interfaces/utils/metadata/IMetadata.h>
#include <inc/IMFNRBufferManager.h>

#include <deque>  // std::deque
#include <memory>
#include <string>
#include <vector>

using NSCam::IMetadata;
using NSCam::MSize;
using NSCam::MRect;
using std::vector;

namespace mfll {

class IMfllCore {
 public:
  /**
   *  Morden MFNR supports some derived mutli-frame features. For each core
   *  version, these derived features may be supported.
   */
  enum class Type {
    DEFAULT = 0,
    // Default use MFNR
    MFNR = DEFAULT,
    // AIS equalis to MFNR (until now)
    AIS = MFNR,
    // Mutli Frame High Resolution is a derived feature for DualCam project.
    MFHR,
  };

 public:
  /**
   *  Caller should always create instance via INTERFACE::createInstance method.
   *  And caller also have responsibility to destroy it by invoking
   * destroyInstance. If caller uses android::sp to manager life cycle of
   * instance who doesn't need to invoke destroyInstance to destroy instance.
   *
   *  @param major        - Major version, if the value is or smaller to 0, use
   * default.
   *  @param minor        - Minor version, if the value is or smaller to 0, use
   * default.
   *  @param featured     - Featured version.
   *  @return             - An IMfllCore instance, caller has responsibility to
   * manager it's lifetime.
   */
  static std::shared_ptr<IMfllCore>
  createInstance(int major = 0, int minor = 0, Type featured = Type::DEFAULT);

  /**
   *  Get EventType name in const char*
   *
   *  @param e            - EventType to be retrieved.
   *  @return             - Name of EventType.
   */
  static const char* getEventTypeName(enum EventType e);

  /**
   *  Get QYUV Size incording input yuv size
   *
   *  @param yuv          - Input full yuv size
   *  @param ds           - MFNR run in down scale mode(not support since ISP6s)
   *  @return             - Output qyuv size.
   */
  static MSize calQYuvSize(MSize yuv, bool ds = false);

  /**
   *  Get High resolution mode
   *
   *  @param yuv          - Input full yuv size
   *  @return             - If true MFNR run in High resolution mode.
   */
  static bool isHighResolution(MSize yuv);

 public:
  /**
   *  Init MfllCore, if using MrpMode_BestPerformance, a thread will be create
   *  to allocate memory chunks, notice that, this thread will be joined while
   *  destroying MfllCore.
   *  @param cfg          - MfllConfig_t structure to describe usage
   *  @return             - Returns MfllErr_Ok if works
   */
  virtual enum MfllErr init(const MfllConfig_t& cfg) = 0;
  /**
   *  Run MFLL with specified MfllConfig_t structure from IMfllCore::init.
   *
   *  @return             - If ok returns MfllErr_Ok.
   *  @retval MfllErr_Shooted - This instance is out of date and cannot be
   * triggered again.
   */
  /**
   *  get HalMeta for BssOrderMapping.
   */
  virtual std::deque<IMetadata*> getMetaHal() = 0;

  virtual enum MfllErr doMfll() = 0;

  /**
   *  Tell MFLL to cancel this operation
   */
  virtual enum MfllErr doCancel() = 0;

  /**
   *  Get specified blending frame number.
   *
   *  @return             - Frame number to blend
   */
  virtual unsigned int getBlendFrameNum(void) = 0;

  /**
   *  Get the blended frame number
   *  @return             - Frame number of blended
   */
  virtual unsigned int getFrameBlendedNum(void) = 0;

  /**
   *  Get specified capture frame number.
   *
   *  @return             - Frame number to capture
   */
  virtual unsigned int getCaptureFrameNum(void) = 0;

  /**
   *  Get the number of captured frames
   *  @return             - Frame number of captured
   */
  virtual unsigned int getFrameCapturedNum(void) = 0;

  /**
   *  Get instance num of Memc object.
   *
   *  @return             - Number of Memc instance.
   */
  virtual unsigned int getMemcInstanceNum(void) = 0;

  /**
   *  Get the array of the frame level confidence from ME.
   *
   *  @return             - the array of the frame level confidence from ME.
   */
  virtual vector<int> getMemcFrameLvConfs(void) {
    /*default not supported*/
    return vector<int>();
  }

  /**
   *  After BSS has been applied, the buffer index will be changed.
   *  To use this function to get the original index by the new index
   */
  virtual unsigned int getIndexByNewIndex(const unsigned int& newIndex) = 0;

  /**
   *  Get MFLL core version
   *
   *  @return             - Represents version info in an integer
   *                        e.g.: v2.0, return value will be
   *                        (2 << 16) | (0)
   */
  virtual unsigned int getVersion(void) = 0;

  /**
   *  Get MFLL core version in std::string format
   *
   *  @return             - A std::string object contains version info.
   *                        e.g.: 2.0
   */
  virtual std::string getVersionString(void) = 0;

  /**
   *  Get sensor ID that MFLL is configured as.
   *
   *  @return             - Sensor ID
   *  @note               - Default it returns -1.
   */
  virtual int getSensorId(void) = 0;

  /**
   *  Get current ISO that MFLL is configured as.
   *
   *  @return             - Current real ISO
   *  @note               - This method returns -1 if not configured.
   */
  virtual int getCurrentIso(void) const = 0;

  /**
   *  Get current shutter speed in milliseconds that MFLL is configured as.
   *
   *  @return             - Current shutter speed in milliseconds.
   *  @note               - This method returns -1 if not configured.
   */
  virtual int getCurrentShutter(void) const = 0;

  /**
   *  Retrieve if this MFLL instance shooted or notice
   *
   *  @return             - True or false
   *  @note               - This function is thread-safe.
   */
  virtual bool isShooted(void) = 0;

  /**
   *  Retrieve if thumbnail has been generated during mfnr.
   *
   *  @return             - True or false
   *  @note               - This function is thread-safe.
   */
  virtual bool isThumbnailDone(void) {
    /*default not supported*/
    return false;
  }

  /**
   *  Retrieve if mfll execute single frame processing.
   *
   *  @return             - True or false
   *  @note               - This function is thread-safe.
   */
  virtual bool isSingleFrame(void) {
    /*default not supported*/
    return false;
  }

  /**
   *  Retrieve if blend yuv has been downscale.
   *
   *  @return             - True or false
   *  @note               - This function is thread-safe.
   */
  virtual bool isDownscale(void) {
    /*default not supported*/
    return false;
  }
  /**
   *  Retrieve if memc yuv has been downscale.
   *
   *  @return             - True or false
   *  @note               - This function is thread-safe.
   */
  virtual bool isMemcDownscale(void) {
    /*default not supported*/
    return false;
  }

  virtual void setDownscaleInfo(bool downscale_enabled,
                                int downscale_ratio,
                                int downscale_dividend = 0,
                                int downscale_divisor = 0) {
    /*default not supported*/
    return;
  }

  /**
   *  Retrieve downscale ratio for blended yuv.
   *
   *  @return             - Downscale ratio
   *  @note               - This function is thread-safe.
   */
  virtual int getDownscaleRatio(void) {
    /*default not supported*/
    return 0;
  }

  /**
   *  Retrieve downscale dividend for blended yuv.
   *
   *  @return             - Downscale dividend
   *  @note               - This function is thread-safe.
   */
  virtual int getDownscaleDividend(void) {
    /*default not supported*/
    return 0;
  }

  /**
   *  Retrieve downscale divisor for blended yuv.
   *
   *  @return             - Downscale divisor
   *  @note               - This function is thread-safe.
   */
  virtual int getDownscaleDivisor(void) {
    /*default not supported*/
    return 0;
  }

  /**
   *  To set the ISP tuning hint info to MFNR Core Lib
   *  @param info         - int ISP tuning hint
   *  @return             - If OK returns MfllErr_Ok.
   */
  virtual enum MfllErr setIspTuningHint(const int /*ISP_TuningHint*/) {
    /*default not supported*/
    return MfllErr_Ok;
  }

  /**
   *  Retrieve isp stage to devide eFDContainer_Opt.
   *  @return             - ISP stage
   */
  virtual int getIspTuningHint(void) {
    /*default not supported*/
    return 0;
  }

  /**
   *  Determine if MfllCore runs as full size MC
   *  @return             - True or false.
   *  @note               - This function works only if doMfll has been invoked.
   */
  virtual bool isFullSizeMc(void) = 0;

  /**
   *  Sync and deque input YUV data from capturer
   *  @param requestNo    - request number of queue frame.
   *  @param sourceImg    - Full YUV image of queue frame.
   *  @param quarterImg   - Quarter YUV image of queue frame.
   *  @param mv           - Motion vector of queue frame.
   *
   *  @return             - MfllErr_Ok or not.
   */
  virtual enum MfllErr queueYuvCapture(
      int32_t requestNo,
      std::shared_ptr<IMfllImageBuffer>& sourceImg,
      std::shared_ptr<IMfllImageBuffer>& quarterImg,
      MfllMotionVector mv) {
    /*default not supported*/
    return MfllErr_NotSupported;
  }

  /**
   *  Sync and deque input YUV data from capturer
   *  @param requestNo    - request number of queue frame.
   *  @param sourceImg    - Full YUV image of queue frame.
   *  @param quarterImg   - Quarter YUV image of queue frame.
   *  @param tncso        - dceso buffer of queue frame.
   *  @param mv           - Motion vector of queue frame.
   *
   *  @return             - MfllErr_Ok or not.
   */
  virtual enum MfllErr queueYuvCapture(
      int32_t requestNo,
      std::shared_ptr<IMfllImageBuffer>& sourceImg,
      std::shared_ptr<IMfllImageBuffer>& quarterImg,
      std::shared_ptr<IMfllImageBuffer>& /*tncso*/,
      MfllMotionVector mv) {
    /* default not support mss input*/
    return queueYuvCapture(requestNo, sourceImg, quarterImg, mv);
  }

  /**
   *  Must set before doMfll, tells the following input frame count
   *  @param nums         - request number of queue frame.
   *
   *  @return             - MfllErr_Ok or not.
   */
  virtual enum MfllErr setQueueYuvFramesCounts(uint32_t nums) {
    /*default not supported*/
    return MfllErr_NotSupported;
  }

  /**
   *  MFLL provides that event listener mechanism. You can register event
   * listener to monitor event and pre-process or post-process operation for the
   * event.
   *
   *  @param e            - A IMfllEventListener object with smart pointer
   * protected It means the lifetime of this object will be holded by MfllCore.
   *  @return             - If ok returns MfllErr_Ok.
   *  @retval MfllErr_Shooted - The MFLL instance has shooted and cannot execute
   *                            this operation anymore.
   *  @note               - Operations in event may block MFLL flow.
   *                      - This operation is thread-safe.
   *                      - Lifetime will be extended or managed by strong
   * pointer.
   */
  virtual enum MfllErr registerEventListener(
      const std::shared_ptr<IMfllEventListener>& e) = 0;

  /**
   *  Remove registered event from MFLL.
   *  @param *e           - Identification of IMfllEventListener.
   *  @return             - If ok returns MfllErr_Ok
   *  @retval MfllErr_Shooted - The MFLL instance has shooted and cannot execute
   *                            this operation anymore.
   *  @note               - removing events will travelling all registered
   * events and find the specified event and remove it. It means this operation
   * is high cost, make sure you really want to remove event or just can ignore
   * event.
   *                      - This operation is thread-safe.
   */
  virtual enum MfllErr removeEventListener(IMfllEventListener* e) = 0;

  /**
   *  User can set bypass option before calling doMfll.
   *  @param b            - Bypass option instance to describe the bypass
   * operations
   *  @return             - If applied returns MfllErr_Ok.
   *                        If is doing MFLL, this function doesn't work and
   * returns MfllErr_Shooted.
   */
  virtual enum MfllErr setBypassOption(const MfllBypassOption_t& b) = 0;

  /**
   *  To tell MfllCore to set bypass option for single frame cpature mode.
   *  @return             This medoth will always return MfllErr_Ok but change
   * the behavior of MfllCore
   *  @note               This method only updates partial options of bypass
   * option, if the method "setBypassOption" has been invoked after invoked this
   * method, all the bypass setting for single frame capture will be lost.
   *
   *                      And MfllCore will set a flag as single frame capture
   * because the ISP setting or control flow will be different
   */
  virtual enum MfllErr setBypassOptionAsSingleFrame() = 0;

  /**
   *  Set capture resolution to MFLL
   *  @param width        - Width of capture image
   *  @param height       - Height of capture image
   *  @return             - If ok returns MfllErr_Ok
   *  @retval MfllErr_Shooted - The MFLL instance has shooted and cannot execute
   *                            this operation anymore
   *  @note               - This operation is thread-safe.
   */
  virtual enum MfllErr setCaptureResolution(unsigned int width,
                                            unsigned int height) = 0;

  /**
   *  Set rrzo (resize raw) resolution to MFLL
   *  @param width        - Width of rrzo image
   *  @param height       - Height of rrzo image
   *  @return             - If ok returns MfllErr_Ok
   *  @retval MfllErr_Shooted - The MFLL instance has shooted and cannot execute
   *                            this operation anymore
   *  @note               - This operation is thread-safe.
   */
  virtual enum MfllErr setRrzoResolution(unsigned int /*width*/,
                                         unsigned int /*height*/) {
    /*default not supported*/
    return MfllErr_NotImplemented;
  }

  /**
   *  User may also set capturer to MfllCore. If capturer hasn't been set,
   * MfllCore will invoke IMfllCapturer::createInstance to create IMfllCapturer
   * instance when need.
   *
   *  @param capturer     - A strong pointer contains reference of IMfllCapturer
   * instance.
   *  @return             - If ok returns MfllErr_Ok
   *  @note               - This operation is thread-safe
   *                        Lifetime of capturer should be handled by
   * android::sp.
   */
  virtual enum MfllErr setCapturer(
      const std::shared_ptr<IMfllCapturer>& capturer) = 0;

  /**
   *  User may also set a MFB processor to MfllCore. If MFB processor hasn't
   * been set, MfllCore will invoke IMfllMfb::createInstance to create IMfllMfb
   * instance when need.
   *
   *  @param mfb          - A strong pointer contains reference of IMfllMfb
   * instance.
   *  @return             - If ok returns MfllErr_Ok
   *  @note               - This operation is thread-safe
   */
  virtual enum MfllErr setMfb(const std::shared_ptr<IMfllMfb>& mfb) = 0;

  virtual enum MfllErr setBufferManager(
      const std::shared_ptr<NSCam::plugin::IMFNRBufferManager>& bm) {
    return MfllErr_NotSupported;
  }

  /**
   *  User may also set a Nvram Provider to MfllCore. If Nvram Provider hasn't
   * been set, MfllCore will invoke IMfllNvram::createInstance to create
   * IMfllNvram instance when need.
   *
   *  @param nvramProvider - A strong pointer contains reference of IMfllNvram
   * instance.
   *  @return             - If ok returns MfllErr_Ok
   *  @note               - This operation is thread-safe
   */
  // virtual enum MfllErr setNvramProvider(
  //     const std::shared_ptr<IMfllNvram>& nvramProvider) = 0;

  /**
   *  To register a postview output buffer for MfllCore.
   *  Caller can set postview buffer at anytime but before encoding base YUV,
   * because MfllCore will encode postview YUV during golden YUV.
   *
   *  Notice that, since MFNR v2.0, postview buffer is supposed to be set by
   *  the event of MfllEventListener, or postview buffer will be generated
   *  several times. MFNR v2.X will generate postview in stage BFBLD, SF if
   * postview buffer is available, which means that, caller should set postview
   * buffer just at the timing before BFBLD or SF, and release it after BFBLD or
   * SF.
   *
   *  @param              - A buffer to contain the postview yuv
   *  @param              - Source crop region, base on full size RAW
   *  @sa                 MfllBuffer_PostviewYuv
   *  @sa                 EventType_EncodeYuvBase
   */
  virtual enum MfllErr setPostviewBuffer(
      const std::shared_ptr<IMfllImageBuffer>& buffer,
      const MfllRect_t& srcCropRgn) = 0;

  /**
   *  To register a thumbnail yuv output buffer for MfllCore.
   *  Caller can set thumbnail buffer at anytime but before mixing YUV, because
   *  MfllCore will encode thumbnail YUV during mixing YUV.
   *
   *  @param              - A buffer to contain the thumbnail yuv yuv
   *  @param              - Source crop region, base on full size RAW
   */
  virtual enum MfllErr setThumbnailBuffer(
      const std::shared_ptr<IMfllImageBuffer>& buffer,
      const MUINT32& transform,
      const MRect& srcCropRgn) = 0;

  /**
   *  To set the middleware info to MFNR Core Lib
   *  @param info         - MfllMiddlewareInfo_t structure
   *  @return             - If OK returns MfllErr_Ok.
   */
  virtual enum MfllErr setMiddlewareInfo(const MfllMiddlewareInfo_t& info) = 0;

  /**
   *  To set the mixing YUV buffer type to MFNR Core Lib
   *  @param type         - MixYuvBufferType structure
   *  @param buffer       - Dedicated YUV buffer address for working buffer
   *  @return             - If OK returns MfllErr_Ok.
   */
  virtual enum MfllErr setMixingBuffer(
      const MixYuvBufferType& type,
      const std::shared_ptr<IMfllImageBuffer>& buffer,
      const MUINT32& transform,
      const MRect& srcCropRgn) = 0;

  /**
   *  To register a second yuv output buffer for MfllCore.
   *
   *  @param buffer       - the second yuv output buffer
   *  @param transform    - The transform setting
   *  @param srcCropRgn   - Source crop region, base on full size RAW
   */
  virtual enum MfllErr setMixingBuffer2(
      const std::shared_ptr<IMfllImageBuffer>& buffer,
      const MUINT32& transform,
      const MRect& srcCropRgn) {
    /*default not supported*/
    return MfllErr_NotSupported;
  }

  /**
   *  To register a AI Semantic map output buffer for MfllCore.
   *
   *  @param buffer       - the semantic map output buffer
   *  @param transform    - The transform setting
   *  @param srcCropRgn   - Source crop region, base on full size RAW
   */
  virtual enum MfllErr setSemanticBuffer(
      const std::shared_ptr<IMfllImageBuffer>& buffer,
      const MUINT32& transform,
      const MRect& srcCropRgn) {
    /*default not supported*/
    return MfllErr_NotSupported;
  }

  /**
   *  To tell MFNR core that what kind of input YUV format is going to be used.
   *  This value is only works well with using MfllYuvCapturer, and MFNR Core
   * Library version >= 2.5. This function works only at the timing before
   * invoking IMfllCore::init().
   *  @param fmt          - The input YUV format (Scenario based).
   *  @return             - If OK returns MfllErr_Ok.
   */
  virtual enum MfllErr setInputYuvFormat(const InputYuvFmt fmt) = 0;

  /**
   *  Get the mixing YUV buffer type from MFNR Core Lib
   *  @return             - MixYuvBufferType structure.
   */
  virtual MixYuvBufferType getMixingBufferType() = 0;

  /**
   * To get the input YUV format that MFNR core is using.
   * @return              - The InputYuvFmt indicates the using input YUV
   * format.
   * @note                - This method only works if MFNR Core Library version
   * >= 2.5.
   */
  virtual InputYuvFmt getInputYuvFormat() const = 0;

  /**
   *  Get the size of blend YUV buffer from MFNR Core Lib
   *  @return             - MSize structure.
   */
  virtual enum MfllErr getBlendFrameSize(int& w, int& h) {
    /*default not supported*/
    w = 0;
    h = 0;
    return MfllErr_NotImplemented;
  }

  /**
   *  Returns IMfllCapturer instance that IMfllCore is using.
   *
   *  @return             - If there's no IMfllCapturer is being used, returns
   *                        nullptr.
   */
  virtual std::shared_ptr<IMfllCapturer> getCapturer(void) = 0;

  /**
   *  Returns IMfllMfb instance that IMfllCore is using.
   *
   *  @return             - If there's no IMfllMfb is using,
   * std::shared_ptr<IMfllMfb> contains NULL
   */
  virtual std::shared_ptr<IMfllMfb> getMfb(void) = 0;

  /**
   *  To get IMfllImageBuffer instance in
   * android::std::shared_ptr<IMfllImageBuffer> type.
   *
   *  @param s            - Buffer to release.
   *  @param index        - If the selected buffer is not only just a buffer,
   *                        index will be the index of the serial buffers.
   *  @return             - If this function is fail returns sp<T> which
   * contains NULL pointer.
   *  @sa                 - enum MfllBuffer
   */
  virtual std::shared_ptr<IMfllImageBuffer> retrieveBuffer(
      const enum MfllBuffer& s,
      unsigned int index = 0) = 0;

  /**
   *  To get IMfllImageBuffer instance in
   * android::std::shared_ptr<IMfllImageBuffer> type.
   *
   *  @param s            - Buffer to release.
   *  @param index        - If the selected buffer is not only just a buffer,
   *                        index will be the index of the serial buffers.
   *  @stage              - If the selected buffer is a pyramid,
   *                        stage will be the index of the serial buffers.
   *  @return             - If this function is fail returns sp<T> which
   * contains NULL pointer.
   *  @sa                 - enum MfllBuffer
   */
  virtual std::shared_ptr<IMfllImageBuffer> retrievePyramidBuffer(
      const enum MfllBuffer& s,
      unsigned int index = 0,
      int stage = 0) {
    /*default not supported*/
    index = stage = s;
    return nullptr;
  }

  /**
   *  To release buffer using decStrong rather than directly release. When the
   *  reference count of the IMfllImageBuffer instance is counted to 0, it will
   *  be released.
   *
   *  @param s            - Buffer to release.
   *  @param index        - If the selected buffer is not only just a buffer,
   *                        index will be the index of the serial buffers.
   *  @return             - Returns MfllErr_Ok if ok
   *  @sa                 - enum MfllBuffer
   */
  virtual enum MfllErr releaseBuffer(const enum MfllBuffer& s,
                                     unsigned int index = 0) = 0;

  /**
   *  Update exif info to IMfllExifInfo container
   *  @param key          - Key value is always with type "unsigned int"
   *  @param value        - 32 bits data
   */
  virtual enum MfllErr updateExifInfo(unsigned int key, uint32_t value) = 0;

  /**
   *  Retrieve exif info container
   *  @return             - an unmutable IMfllExifInfo container reference
   */
  virtual const std::shared_ptr<IMfllExifInfo>& getExifContainer() = 0;

  /**
   *  Get the middleware info from MFNR Core Lib
   *  @return             - MfllMiddlewareInfo_t structure.
   */
  virtual MfllMiddlewareInfo_t getMiddlewareInfo() const = 0;

  /**
   *  Set sync data for pass 1 and pass 2. This data should be get by
   * IspSyncControl
   *
   *  @param dataset      - Private data container
   *  @return             - Returns MfllErr_Ok if ok.
   */
  virtual enum MfllErr setSyncPrivateData(const std::deque<void*>& dataset) = 0;

  /**
   *  To set the hal meta out to MFNR Core Lib
   *  @param meta         - The output hal meata buffer of base request
   *  @return             - If OK returns MfllErr_Ok.
   */
  virtual enum MfllErr setHalMetaOutput(IMetadata* pMeta) = 0;

  /**
   *  To set the app meta out to MFNR Core Lib
   *  @param meta         - The output app meata buffer of base request
   *  @return             - If OK returns MfllErr_Ok.
   */
  virtual enum MfllErr setAppMetaOutput(IMetadata* pMeta) = 0;

  /**
   *  Get the CaptureAIColor instance from MFNR Core
   *  @return             - pointer to CaptureAIColor
   */
  virtual void* getCaptureAIColor() {
    return nullptr;
  }

  /**
   *  To call doneEvent when ISP done
   *  @param t            - The Event Type
   *  @param status       - The status of event
   *  @param mfllCore     - The pointer of mfllcore
   */
  virtual void doneEvent(enum EventType t,
                         MfllEventStatus_t& status,
                         void* mfllCore,
                         void* param1 = NULL,
                         void* param2 = NULL) {}

 protected:
  virtual ~IMfllCore(void) {}
};      /* class IMfllCore */
};      /* namespace mfll */
#endif  // INCLUDE_MTKCAM_CORE_FEATURE_MFNR_IMFLLCORE_H_
