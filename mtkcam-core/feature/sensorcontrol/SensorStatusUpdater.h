/* Copyright Statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein
 * is confidential and proprietary to MediaTek Inc. and/or its licensors.
 * Without the prior written permission of MediaTek inc. and/or its licensors,
 * any reproduction, modification, use or disclosure of MediaTek Software,
 * and information contained herein, in whole or in part, shall be strictly
 * prohibited.
 */
/* MediaTek Inc. (C) 2022. All rights reserved.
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

#ifndef FEATURE_SENSORCONTROL_SENSORSTATUSUPDATER_H_
#define FEATURE_SENSORCONTROL_SENSORSTATUSUPDATER_H_

#include <mtkcam-interfaces/thirdparty/core/sensorcontroldecision/types.h>
#include <mtkcam-interfaces/pipeline/pipeline/IPipelineCallback.h>

#include <string>
#include <memory>
#include <vector>
#include <queue>
#include <unordered_map>
#include <set>

#include "feature/sensorcontrol/types.h"

/******************************************************************************
 *
 ******************************************************************************/
namespace NSCam {
namespace sensorcontrol {

class SensorStatusUpdater {
  using SensorResult = NSCam::v3::pipeline::IPipelineCallback::SensorResult;
  using InstantSensorStatus = sensorcontrol::decision::InstantSensorStatus;

 public:
  /////
  SensorStatusUpdater(std::vector<int32_t> const& vSensorId, uint32_t loglevel);
  ~SensorStatusUpdater();

 public:
  ///// funtions
  /*
   *  update specfic physical sensor status
   */
  bool updateStatus(
          uint32_t sensorId,
          InstantSensorStatus status);

  /*
   *  callback sensor result to updates sensor status
   */
  void onSensorCallback(
          uint32_t reqNo,
          uint32_t sensorId,
          SensorResult::SensorResultType const& cbType);

  /*
   * Query latest cache sensor status
   * this is used to get current requestNo / queryId's corresponding active map.
   * Be aware that current latest active map is already created before.
   */
  bool queryLatestCacheSensorStatus(
          SensorMap<InstantSensorStatus>& activeMap);

  /*
   * get cached sensor status for this request evaluation for consistency.
   * call queryCurrentSensorStatus() and create one if it's not existed.
   * for onPreEvaluateDecision, reqNo is considered as queryId for cache's key.
   */
  bool queryCachedSensorStatus(
          uint32_t reqNo,
          SensorMap<InstantSensorStatus>& activeMap);

  /*
   * clean cached sensor status for this request
   * for onPreEvaluateDecision, reqNo is considered as queryId.
   * and will be cleaned by queryId.
   */
  bool cleanCache(
          uint32_t reqNo);

  /*
   * get current sensor status
   */
  bool queryCurrentSensorStatus(
          SensorMap<InstantSensorStatus>& activeMap) const;

  /*
   * print current sensor status
   */
  void printStatus() const;

 private:
  /////
  SensorMap<InstantSensorStatus> mvLatestSensorActiveMap;
  SensorMap<std::queue<InstantSensorStatus>> mvTransitionHistory;
  mutable std::mutex mInstantLock;
  //
  uint32_t mLatestQueryId = -1;
  std::unordered_map<uint32_t, SensorMap<InstantSensorStatus>> mReqStatusCache;
  mutable std::mutex mCacheLock;
  //
  std::vector<int32_t> const mvSensorId;
  int32_t mLogLevel = 0;
};


/******************************************************************************
 *
 ******************************************************************************/
};      // namespace sensorcontrol
};      // namespace NSCam
#endif  // FEATURE_SENSORCONTROL_SENSORSTATUSUPDATER_H_
