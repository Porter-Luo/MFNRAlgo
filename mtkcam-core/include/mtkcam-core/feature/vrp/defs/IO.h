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
#ifndef INCLUDE_MTKCAM_CORE_FEATURE_VRP_DEFS_IO_H_
#define INCLUDE_MTKCAM_CORE_FEATURE_VRP_DEFS_IO_H_

#include <functional>  // std::function<>
#include <memory>
#include <string>
#include <tuple>
#include <type_traits>
#include <vector>

#include "mtkcam-core/feature/vrp/defs/Constants.h"
#include "mtkcam-interfaces/utils/metadata/IMetadata.h"
#include "mtkcam-interfaces/utils/imgbuf/IImageBuffer.h"

namespace NSCam {
namespace Vrp {

/**
 * Describe the base class of feature configuration for config time.
 * Derived features have its proprietary implementation but always inherits
 * to this class.
 *  @note This class is reentrant but **NOT** thread-safe.
 */
class Config {
 public:
  /** The feature ID, only derived configuration class can specify. */
  const FeatureId fid = FID_UNDEF;
  bool useCallbackThread = true;

 protected:
  Config() = default;
  explicit Config(FeatureId fid) : fid(fid) {}

 public:
  virtual ~Config() = default;
};

/**
 * Helper to deep copy derived Config classes base on the template class `T`.
 * Equals to `*static_cast<T*>(lhs) = *static_cast<T*>(rhs)`.
 *  @param lhs The destination instance.
 *  @param rhs The source instance.
 *  @return `true` for succeed, `false` for failure due to the different
 *  feature ID.
 */
template <class T>
inline bool copyConfig(Config* lhs, const Config* rhs) {
  static_assert(std::is_base_of<Config, T>::value,
                "cannot copyConfig, the given type is not base of `Config`");
  if (cc_unlikely(lhs->fid != rhs->fid))
    return false;

  auto l = static_cast<T*>(lhs);
  auto r = static_cast<const T*>(rhs);
  *l = *r;
  return true;
}

/**
 * Describe the base class of per-frame settings for runtime. Derived features
 * should inherit this class and realize the proprietary Perframe class.
 *  @note This class is reentrant but NOT thread-safe, caller has responsibiliy
 *  to avoid race condition and memroy barriers stuffs.
 */
class Perframe {
 public:
  /** The feature ID, only derived Perframe classes can specify. */
  const FeatureId fid = FID_UNDEF;

  /**
   * Given total concurrent vrp count
   */
  int64_t concurrentCount = 0;

  /**
   * Given vrp identifier.
   * Using -1 as default value
   */
  int64_t concurrentIndex = -1;

  /**
   * Given the priority index for each vrp instance
   * The index 0 is higher than index 1.
   * The lower index number is more higher priority.
   * Using -1 as default value.
   */
  int64_t concurrentPriority = -1;

 protected:
  Perframe() = default;
  explicit Perframe(FeatureId fid) : fid(fid) {}

 public:
  virtual ~Perframe() = default;
};

/**
 * Helper to deep copy derived Perframe classses based on the template class
 * `T`. Equals to `*static_cast<T*>(lhs) = *static_cast<T*>(rhs)`.
 *  @param lhs The left hand side variable.
 *  @param rhs The right hand side variable.
 *  @return `true` for succeed, `false` for failure due to the different
 *  feature ID.
 */
template <class T>
inline bool copyPerframe(Perframe* lhs, const Perframe* rhs) {
  static_assert(
      std::is_base_of<Perframe, T>::value,
      "cannot copyPerframe, the given type is not base of `Perframe`");
  if (cc_unlikely(lhs->fid != rhs->fid))
    return false;

  auto l = static_cast<T*>(lhs);
  auto r = static_cast<const T*>(rhs);
  *l = *r;
  return true;
}

struct Response;

/**
 * Structure Request represents the per frame request to VideoReprocPipe.
 */
struct Request {
  /** Perframe setting for feature. */
  std::shared_ptr<Perframe> perframe;

  /**
   * The request ID, should be an increasement numeric, caller has
   * responsibiliy to fill it. It doesn't matter if there's duplicated
   * request ID for VideoReprocPipe, but caller may be confused while
   * `VideoReprocPipe::ResultCallback` has been invoked. Caller may need this
   * field to identify which request has been processed.
   */
  int requestId = 0;

  /**Private structure for caller customization, can be `nullptr` . */
  void* priv = nullptr;

  std::shared_ptr<Request> prevRequest = nullptr;
};

/**
 * Structure Response represents the result of VideoReprocPipe.
 */
struct Response {
  /// The status of the corresponding Request in this Response.
  enum Status {
    /// Processed without errors.
    OK = 0,  // Naming reviewed

    /// Processed with failure, the result can not be used.
    FAILED,

    /// The Request has been ignored, see also `VideoReprocPipe::flush`.
    IGNORED,

    /// The Request has been ignored due to timed out.
    TIMED_OUT,  // Naming reviewed

    /// The given Request wasn't processed due to not support.
    NOT_SUPPORT
  };

  /// The corresponding `Request`.
  std::shared_ptr<Request> req;

  /// The processed status of `Response::req`.
  Status status = Response::OK;
  std::shared_ptr<IMetadata> pMetaRet = nullptr;
  std::shared_ptr<IMetadata> pMetaHal = nullptr;
  bool bCompleted = false;
  bool bLastMeta = false;
  std::vector<std::shared_ptr<mcam::IImageBufferHeap>> completedBufs;
};

};  // namespace Vrp
};  // namespace NSCam

#endif  // INCLUDE_MTKCAM_CORE_FEATURE_VRP_DEFS_IO_H_
