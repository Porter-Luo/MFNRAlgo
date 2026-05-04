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

#ifndef INCLUDE_MTKCAM_CORE_PIPELINE_UTILS_PORTINFO_PORTSMANAGER_H_
#define INCLUDE_MTKCAM_CORE_PIPELINE_UTILS_PORTINFO_PORTSMANAGER_H_

#include <stdint.h>
#include <map>
#include <memory>
#include <shared_mutex>

#include "mtkcam-interfaces/def/common.h"
#include "mtkcam-interfaces/def/SensorMap.h"
#include "mtkcam-interfaces/pipeline/hwnode/StreamId.h"
#include "mtkcam-interfaces/pipeline/stream/IStreamInfo.h"

#include "Singleton.h"
/******************************************************************************
*
*******************************************************************************/
//
namespace NSCam {
namespace v3 {
namespace Utils {

enum eDeviceCategory {
eDataCollectDev,
ePostProcDev,
};

enum ePortUser {
  eCapture,
  eStreaming,
  eCustom,
};



/**
 * An implementation of subject users manager.
 */
class PortsManager:
  public Singleton<PortsManager> {
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  Definitions.
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
    PortsManager();
    auto setConfigInfo(const SensorId_T& sensorId,
                       std::shared_ptr<IImageStreamInfo> pStreamInfo,
                       eDeviceCategory devCategory) -> void;
    auto getConfigSize(const SensorId_T& sensorId,
                       int32_t port,
                       MSize& configSize) -> bool;
    auto getConfigStreamId(const SensorId_T& sensorId,
                       int32_t port,
                       StreamId_T& configStreamId) -> bool;
    auto clearConfigInfo(eDeviceCategory devCategory) -> void;

 protected:
    struct PortInfo {
      int32_t port;
      eDeviceCategory devCategory;
      ePortUser portUser;
      MSize configSize;
      StreamId_T streamId;
      StreamId_T bundleId;
    };

    struct SensorPortsInfo {
      SensorId_T sensorId;
      std::map<uint8_t, std::shared_ptr<PortInfo>> yuvPortsInfos;
    };

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  Data Members.
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 private:
    SensorMap<std::shared_ptr<SensorPortsInfo>> mDataCollectPortInfos;
    SensorMap<std::shared_ptr<SensorPortsInfo>> mPostProcPortInfos;

    std::shared_mutex rwLock;
};

};      // namespace Utils
};      // namespace v3
};      // namespace NSCam
//
#endif  // INCLUDE_MTKCAM_CORE_PIPELINE_UTILS_PORTINFO_PORTSMANAGER_H_
