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

#ifndef HW_CAMSYS_CAM_COORDINATOR_CAMCOORDINATORIMP_H_
#define HW_CAMSYS_CAM_COORDINATOR_CAMCOORDINATORIMP_H_
//
#include <unordered_map>
#include <mutex>
#include <memory>
#include <vector>
//
#include "mtkcam-interfaces/hw/camsys/cam_coordinator/ICamCoordinator.h"
#include "mtkcam-interfaces/hw/camsys/cam_coordinator/types.h"
#include "mtkcam-interfaces/utils/std/Trace.h"
#include "mtkcam-core/hw/camsys/cam_coordinator/ICamCoordinatorAgent.h"
#include "mtkcam-core/hw/camsys/resource_decision/IResourceDecision.h"
#include "CamsysManager.h"
//
#define CONCATENATE(arg1, arg2)   arg1##arg2

#define FOR_EACH_1(what, x, ...) APPEND(what, x)
#define FOR_EACH_2(what, x, ...)\
      APPEND(what, x);\
      FOR_EACH_1(what, __VA_ARGS__);
#define FOR_EACH_3(what, x, ...)\
      APPEND(what, x);\
      FOR_EACH_2(what, __VA_ARGS__);
#define FOR_EACH_4(what, x, ...)\
      APPEND(what, x);\
      FOR_EACH_3(what, __VA_ARGS__);
#define FOR_EACH_5(what, x, ...)\
      APPEND(what, x);\
      FOR_EACH_4(what, __VA_ARGS__);
#define FOR_EACH_6(what, x, ...)\
      APPEND(what, x);\
      FOR_EACH_5(what, __VA_ARGS__);
#define FOR_EACH_7(what, x, ...)\
      APPEND(what, x);\
      FOR_EACH_6(what, __VA_ARGS__);
#define FOR_EACH_8(what, x, ...)\
      APPEND(what, x);\
      FOR_EACH_7(what, __VA_ARGS__);

#define APPEND(what, x) what << x;

#define FOR_EACH_NARG(...) FOR_EACH_NARG_(__VA_ARGS__, FOR_EACH_RSEQ_N())
#define FOR_EACH_NARG_(...) FOR_EACH_ARG_N(__VA_ARGS__)
#define FOR_EACH_ARG_N(_1, _2, _3, _4, _5, _6, _7, _8, N, ...) N
#define FOR_EACH_RSEQ_N() 8, 7, 6, 5, 4, 3, 2, 1, 0

#define FOR_EACH_(N, what, x, ...) \
      CONCATENATE(FOR_EACH_, N)(what, x, __VA_ARGS__);
#define FOR_EACH(what, ...) \
      FOR_EACH_(FOR_EACH_NARG(__VA_ARGS__), what, __VA_ARGS__);
#define isLOGDEnable                                                         \
      NSCam::Utils::ULog::ULogger::isNormalDetailsEnabled(                   \
      NSCam::Utils::ULog::getULogModuleId(__ULOG_MODULE_ID),                 \
      NSCam::Utils::ULog::DETAILS_DEBUG)

#define APPEND_LOGD(what, ...)                                               \
      if (isLOGDEnable)                                                      \
      { FOR_EACH(what, __VA_ARGS__) }

#define APPEND_LOGDT(what, ...)                                              \
      if (isLOGDEnable || CAM_TRACE_ENABLED())                               \
      { FOR_EACH(what, __VA_ARGS__) }
/******************************************************************************
 *
 ******************************************************************************/
namespace NSCam {
namespace camsys {
namespace camcoordinator {
class CamCoordinatorImp : public ICamCoordinator {
 public:
  explicit CamCoordinatorImp(const int32_t logLevel);
  ~CamCoordinatorImp();

 public:
  auto registerForAgentKey(
                      const AgentParams& params)
                      -> AgentKey_T override;
  auto unregisterAgentKey(
                      const AgentKey_T)
                      -> int32_t override;
  auto getAgent(
                      const AgentKey_T key)
                      -> std::shared_ptr<ICamCoordinatorAgent>;
  auto queryCamsysCapability(
                      const SensorMap<SensorInfo> &sensorInfoMap,
                      const CamsysCapabilityInputParams &input,
                      CamsysCapabilityOutputParams &output) const
                      -> uint32_t override;
  static
  auto castFrom(
                      std::shared_ptr<ICamCoordinator> ptr)
                      -> std::shared_ptr<CamCoordinatorImp>;
  auto abort()
                      -> int32_t override;
  auto checkAndQueryDMAInfo(
            SensorInfo const& sensorInfo,
            DmaSizeInfoMap<DmaSizeInfoInputParams>const& in,
            DmaSizeInfoMap<DmaSizeInfoOutputParams>& out)
                       -> TryBuildState override;

  auto isRawBufferAllocated() const
                    -> bool override;

 private:
  auto createAgent(
                   AgentParams const& params,
                   AgentKey_T groupId)
                   -> std::shared_ptr<ICamCoordinatorAgent>;

 private:
  std::mutex mLock;
  std::mutex mAgentKeyLock;
  // since may runtime creating
  mutable std::shared_ptr<CamsysManager> mpCamsysManager;
  std::unordered_map<
        AgentKey_T, std::shared_ptr<ICamCoordinatorAgent>> mAgentMap;

 private:
  // Log logLevel
  inline static int32_t mLogLevel = 0;
};
}  // namespace camcoordinator
}  // namespace camsys
}  // namespace NSCam
/******************************************************************************
 *
 ******************************************************************************/

#endif  // HW_CAMSYS_CAM_COORDINATOR_CAMCOORDINATORIMP_H_
