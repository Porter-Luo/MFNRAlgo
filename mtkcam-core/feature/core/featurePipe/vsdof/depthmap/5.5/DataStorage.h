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

#ifndef FEATURE_CORE_FEATUREPIPE_VSDOF_DEPTHMAP_5_5_DATASTORAGE_H_
#define FEATURE_CORE_FEATUREPIPE_VSDOF_DEPTHMAP_5_5_DATASTORAGE_H_

#include <functional>
#include <memory>
#include <queue>
#include <shared_mutex>

#include "FatImageBufferPool.h"

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace NSDepthMap {

/**
 * @class DataStorage
 * @brief storage queue for data
 */
template <typename T>
class DataStorage {
 public:
  DataStorage() {}
  virtual ~DataStorage() {}

 public:
  /**
   * @brief get the latest popped buffer
   * @param [out] buffer popped buffer
   * @return
   * - true indicates success.
   * - false indicates failure.
   */
  bool getLatestData(T& buffer) {
    std::shared_lock<std::shared_mutex> _l(m_lock);
    if (!m_is_ready)
      return false;
    buffer = m_latest_data;
    return true;
  }

  /**
   * @brief Set the Latest Data object
   * @param [out] stored data
   * @return
   * - true indicates success.
   * - false indicates failure.
   */
  bool setLatestData(T data) {
    std::unique_lock<std::shared_mutex> _l(m_lock);
    m_latest_data = data;
    m_is_ready = true;
    return true;
  }

 private:
  std::shared_mutex m_lock;
  T m_latest_data;
  bool m_is_ready = false;
};

// Depth Cache
struct DepthBufferInfo {
  DepthBufferInfo() {}
  ~DepthBufferInfo() {
    m_depth = nullptr;
    m_debugInk = nullptr;
  }

  SmartFatImageBuffer m_depth;
  SmartFatImageBuffer m_debugInk;
  uint32_t m_req_no = -1;
};

typedef DataStorage<DepthBufferInfo> DepthInfoStorage;

}  // namespace NSDepthMap
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam

#endif  // FEATURE_CORE_FEATUREPIPE_VSDOF_DEPTHMAP_5_5_DATASTORAGE_H_
