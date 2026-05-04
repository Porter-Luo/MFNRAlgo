/* Copyright Statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein
 * is confidential and proprietary to MediaTek Inc. and/or its licensors.
 * Without the prior written permission of MediaTek inc. and/or its licensors,
 * any reproduction, modification, use or disclosure of MediaTek Software,
 * and information contained herein, in whole or in part, shall be strictly
 * prohibited.
 *
 * MediaTek Inc. (C) 2020. All rights reserved.
 *
 * BY OPENING THIS FILE, RECEIVER HEREBY UNEQUIVOCALLY ACKNOWLEDGES AND AGREES
 * THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK SOFTWARE")
 * RECEIVED FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO RECEIVER ON
 * AN "AS-IS" BASIS ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL WARRANTIES,
 * EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE IMPLIED WARRANTIES OF
 * MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE OR NONINFRINGEMENT.
 * NEITHER DOES MEDIATEK PROVIDE ANY WARRANTY WHATSOEVER WITH RESPECT TO THE
 * SOFTWARE OF ANY THIRD PARTY WHICH MAY BE USED BY, INCORPORATED IN, OR
 * SUPPLIED WITH THE MEDIATEK SOFTWARE, AND RECEIVER AGREES TO LOOK ONLY TO SUCH
 * THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO. RECEIVER EXPRESSLY
 * ACKNOWLEDGES THAT IT IS RECEIVER'S SOLE RESPONSIBILITY TO OBTAIN FROM ANY
 * THIRD PARTY ALL PROPER LICENSES CONTAINED IN MEDIATEK SOFTWARE. MEDIATEK
 * SHALL ALSO NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE RELEASES MADE TO
 * RECEIVER'S SPECIFICATION OR TO CONFORM TO A PARTICULAR STANDARD OR OPEN
 * FORUM. RECEIVER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND
 * CUMULATIVE LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER
 * WILL BE, AT MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT
 * ISSUE, OR REFUND ANY SOFTWARE LICENSE FEES OR SERVICE CHARGE PAID BY RECEIVER
 * TO MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 * The following software/firmware and/or related documentation ("MediaTek
 * Software") have been modified by MediaTek Inc. All revisions are subject to
 * any receiver's applicable license agreements with MediaTek Inc.
 */
#ifndef INCLUDE_MTKCAM_CORE_FEATURE_VRP_VIDEOREPROCPIPE_H_
#define INCLUDE_MTKCAM_CORE_FEATURE_VRP_VIDEOREPROCPIPE_H_
#include <chrono>
#include <climits>  // UINT_MAX
#include <cstdint>  // uint32_t
#include <memory>   // std::shared_ptr
#include <string>
#include <tuple>
#include <vector>

#include "mtkcam-core/feature/vrp/defs/Constants.h"
#include "mtkcam-core/feature/vrp/defs/IO.h"

namespace NSCam {
namespace Vrp {

/**
 * VideoReprocPipe is a class to provide Mediatek in house video streaming
 * reprocessing features (DRAM in and DRAM out).
 * @note This class is thread-safe and reentrant, caller has no need to
 * introduce a mutex to protect the operations of this class.
 */
class VideoReprocPipe {
 public:
  /**
   * VideoReprocPipe provides callback mechanism to indicate a given Request has
   * been finished. Caller has to implement a class which inherits this class to
   * have the specific implementation to handle callback events. And invoke
   * VideoReprocPipe::registerResultCallback to register the result callback
   * instance. Notice that, callback functions are invoked by the internal
   * processing thread from VideoReprocPipe, it means if the customized callback
   * function costs long time to execute, the post-processing will be delay.
   *
   *  @note Since `VideoReprocPipe::registerResultCallback` accepts shared_ptr
   *  of ResultCallback, it means caller and VideoReprocPipe will share the
   *  same instance. Derived implementations must guarantee the reimplemented
   *  methods have no race condition.
   */
  class ResultCallback {
   public:
    /**
     * Invoked when the request has been finished.
     *  @param resp The `Response` instance, life cycle is transferred to this
     *  parameter.
     */
    virtual void onProcessed(std::shared_ptr<Response>&& resp) = 0;

   public:
    virtual ~ResultCallback() = default;
  };

 public:
  /**
   * Create the `VideoReprocPipe` instance by the given feature ID.
   * @param fid Feature ID to create the corresponding VideoReprocPipe.
   * @return `nullptr` if failed.
   * @sa `enum FeatureId`.
   */
  static std::shared_ptr<VideoReprocPipe> create(FeatureId fid);

  /**
   * Returns the current VRP version.
   *  @return `std::get<0>` to get major version, `std::get<1>` to get minor
   *  version.
   */
  static std::tuple<int, int> getVersion();

 public:
  /**
   * Configure VideoReprocPipe. All the capability will be decided by this
   * function.
   *  @param cfg The base class configuration, if the given Config is not for
   *  the specific feature, this method returns `-E_INVALID_FID`.
   *  @return `E_OK` for okay, otherwise checks `NSCam::Vrp::ErrorCode`.
   */
  virtual int config(const std::shared_ptr<Config>& cfg) = 0;

  /**
   * Same functionality as `config(const std::shared_ptr<Config>&)`, but take
   * different argument (using move semantic).
   *  @param cfg The rvalue of `std::shared_ptr<Config>`, if the given Config
   *  is not for the specific feature, this method returns `-E_INVALID_FID`.
   *  @return `E_OK` for okay, otherwise checks `NSCam::Vrp::ErrorCode`.
   */
  virtual int config(std::shared_ptr<Config>&& cfg) = 0;

  /**
   * Initalization stage for VideoReprocPipe (for example internal thread
   * creation, tiny memory chunks pre allocate), some lightweight
   * initalizations were introduced here. Caller should always invoke
   * this method after configured VideoReprocPipe instance.
   *  @return `E_OK` for okay, otherwise checks `NSCam::Vrp::ErrorCode`.
   */
  virtual int init() = 0;

  /**
   * Start VideoReprocPipe, start to process requests.
   *  @return `E_OK` for okay, otherwise checks `NSCam::Vrp::ErrorCode`.
   */
  virtual int start() = 0;

  /**
   * Enque a request to VideoReprocessPipe to execute function. The default
   * policy is asynchronous execution, that means this method will return
   * immediately and caller has to wait the `ResultCallback::onProcessed` has
   * been invoked with a `Response` instance. The requests will be execute
   * according to FIFO policy.
   *
   * This method is valid after initialized VideoReprocPipe instance, all
   * requests enqueued to VideoReprocPipe after initialized, but before
   * starting, will be kept in the interal queue of VideoReprocPipe. After
   * started, these pending will be processed one by one immediately.
   *  @param req `shared_ptr` of `Request`, VideoReprocPipe *WON'T* deep copy
   *  it but use it directly. Caller has to take care if there's any race
   *  condition between VideoReprocPipe.
   *
   *  @return `E_OK` for success, checks `NSCam::Vrp::ErrorCode` for more
   *  information.
   *  @note Some derived features may costs some time due to the reason like
   *  directly enqueue this request to driver, implementation-based.
   */
  virtual int enque(const std::shared_ptr<Request>& req) = 0;

  /**
   * Enque a request by using move semantic. Same function to
   * `enque(const std::shared_ptr<Request>&)`.
   *  @param req The `rvalue` of `std::shared_ptr<Request>`.
   *  @return `E_OK` for succeed, otherwise checks `NSCam::Vrp::ErrorCode`.
   */
  virtual int enque(std::shared_ptr<Request>&& req) = 0;

  /**
   * To clear all pending requests in VideoReprocPipe. Only valid after
   * VideoReprocPipe has been initialized, and started. All pending requests
   * will be callback through `ResultCallback::onProcessed` by using caller's
   * thread and marked status as `Response::IGNORED`.
   *
   *  @return `E_OK` for success, otherwise check the `NSCam::Vrp::ErrorCode`.
   */
  virtual int flush() = 0;

  /**
   * Stop VideoReprocPipe, no requests will be processed after invoked this
   * method. This method will block caller's thread until the in-processed
   * request finished.
   *  @param flushPending To flush all pending requests. All pending requests
   *  will be callback through `ResultCallback::onProcessed` by using caller's
   *  thread and marked status as `Response::IGNORED`.
   *  @return `E_OK` for success.
   */
  virtual int stop(bool flushPending = false) = 0;

  /**
   * Uninit VideoReprocPipe. Caller has responsibility to uninitialize
   * VideoReprocPipe instance. (if not, this method will be invoked while
   * destroying VideoReprocPipe instance automatically).
   *  @return `E_OK` for success.
   */
  virtual int uninit() = 0;

  /**
   * Register `VideoReprocPipe::ResultCallback` instance, the given instance
   * *WON'T* be deep copied by VideoReprocPipe but *shared* the instance with
   * caller. Caller has to take care about race condition problems.
   * To clear ResultCallback, give `nullptr`.
   *  @param callback The `ResultCallback` instance.
   *  @return The previous `ResultCallback` instance, may be `nullptr`.
   *  @note Caller is allowed to register new `ResultCallback` anytime, the
   *  old one will be returned.
   */
  virtual std::shared_ptr<ResultCallback> registerResultCallback(
      const std::shared_ptr<ResultCallback>& callback) = 0;

  /**
   * Same functionality of
   * `registerResultCallback(const std::shared_ptr<ResultCallback>&)` but
   * provide move semantic.
   *  @param callback The `rvalue` of `std::shared_ptr<ResultCallback>`.
   *  @return The previous `ResultCallback` instance, may be `nullptr`.
   *  @note Caller is allowed to register new ResultCallback anytime, the
   *  old one will be returned.
   */
  virtual std::shared_ptr<ResultCallback> registerResultCallback(
      std::shared_ptr<ResultCallback>&& callback) = 0;

 public:
  /**
   * Query the current configuration for read only.
   *  @return The read-only base class `Config`.
   */
  virtual const Config* getCurrentConfig() const = 0;

 protected:
  VideoReprocPipe() = default;

 protected:  // copy or move an VideoReprocPipe was forbidden
  VideoReprocPipe(const VideoReprocPipe&) = delete;
  VideoReprocPipe(VideoReprocPipe&&) = delete;
  VideoReprocPipe& operator=(const VideoReprocPipe&) = delete;
  VideoReprocPipe& operator=(VideoReprocPipe&&) = delete;

 public:
  virtual ~VideoReprocPipe() = default;
};  // class VideoReprocPipe
};  // namespace Vrp
};  // namespace NSCam

#endif  // INCLUDE_MTKCAM_CORE_FEATURE_VRP_VIDEOREPROCPIPE_H_
