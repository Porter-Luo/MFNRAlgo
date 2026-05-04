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

#ifndef PIPELINE_HWNODE_P1_INCLUDE_P1COMMON_H_
#define PIPELINE_HWNODE_P1_INCLUDE_P1COMMON_H_

#define LOG_TAG "MtkCam/P1NodeImp"

#include <errno.h>
#include <stdint.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <memory>
#include <unordered_map>
#include <vector>

#include "mtkcam-core/feature/aiseg/aiseg_hal.h"
#include "mtkcam-core/hw/camsys/cam_controller/ICamController.h"
#include "mtkcam-core/hw/camsys/cam_coordinator/ICamCoordinatorAgent.h"
#include "mtkcam-core/hw/camsys/dma_map/dma_map.h"
#include "mtkcam-interfaces/feature/fsc/fsc_hal.h"
#include "mtkcam-interfaces/feature/vhdr/HDRPolicyHelper.h"
#include "mtkcam-interfaces/hw/camsys/P1_dma.h"
#include "mtkcam-interfaces/hw/sensor/IHalSensor.h"
#include "mtkcam-interfaces/pipeline/hwnode/P1Node.h"
#include "mtkcam-interfaces/pipeline/hwnode/StreamId.h"
#include "mtkcam-interfaces/pipeline/stream/IStreamBuffer.h"
#include "mtkcam-interfaces/pipeline/stream/IStreamBufferPool.h"
#include "mtkcam-interfaces/pipeline/stream/IStreamInfo.h"
#include "mtkcam-interfaces/utils/cat/CamAutoTestLogger.h"
#include "mtkcam-interfaces/utils/debug/Properties.h"
#include "mtkcam-interfaces/utils/hw/HwTransform.h"
#include "mtkcam-interfaces/utils/hw/IResourceConcurrency.h"
#include "mtkcam-interfaces/utils/imgbuf/IImageBuffer.h"
#include "mtkcam-interfaces/utils/metadata/client/mtk_metadata_tag.h"
#include "mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h"
#include "mtkcam-interfaces/utils/metadata/mtk_metadata_types.h"
#include "mtkcam-interfaces/utils/std/common.h"
#include "mtkcam-interfaces/utils/std/DebugScanLine.h"
#include "mtkcam-interfaces/utils/sys/SensorProvider.h"
#include "mtkcam-interfaces/utils/sys/GyroMVProvider.h"
#include "mtkcam-interfaces/utils/TuningUtils/FileDumpNamingRule.h"
#include "../../BaseNode.h"
#include "../../MyUtils.h"
#include "mtkcam-core/hw/camsys/pipe_mgr/isp7/FrameJob.h"
#include "mtkcam-interfaces/def/PriorityDefs.h"
#include "mtkcam-interfaces/hw/camsys/pipe_mgr/PipeMgrDefs.h"
#include "mtkcam-interfaces/utils/ndd/INdd.h"
#include "mtkcam-interfaces/utils/odt/IOnDeviceTuning.h"
#include "tuning_mapping/cam_idx_struct_ext.h"
#include "Utils.h"

// using namespace NSCam::camsys::camctrl;
using NSCam::TuningUtils::eCategory;
using NSCam::TuningUtils::eModule;
using NSCam::TuningUtils::INdd;
using NSCam::TuningUtils::IOdtUtils;
using NSCam::TuningUtils::NddData;
using NSIspTuning::EFeature_T;
using NSIspTuning::EStage_T;

namespace NSCam {
namespace v3 {
namespace pipeline {
namespace NSP1Node {

#define STREAM_ITEM_START (0)

#ifdef P1_SENSOR_ROLLING_SKEW_UNKNOWN
#undef P1_SENSOR_ROLLING_SKEW_UNKNOWN
#endif
#define P1_SENSOR_ROLLING_SKEW_UNKNOWN ((MUINT32)0)

#ifdef P1_SENSOR_ROLLING_SKEW_DEFAULT_NS
#undef P1_SENSOR_ROLLING_SKEW_DEFAULT_NS
#endif
#define P1_SENSOR_ROLLING_SKEW_DEFAULT_NS ((MINT64)33000000)

#define DRAWLINE_PORT_YUVO (0x1)
#define DRAWLINE_PORT_IMGO (0x2)

#ifdef P1NODE_RES_CON_ACQUIRE
#undef P1NODE_RES_CON_ACQUIRE
#endif
#define P1NODE_RES_CON_ACQUIRE(Ctrl, Client, Got)                       \
  {                                                                     \
    P1NODE_RES_CON_RETURN(Ctrl, Client);                                \
    if (Got == MFALSE) {                                                \
      Client = Ctrl->requestClient();                                   \
      if (Client != IResourceConcurrency::CLIENT_HANDLER_NULL) {        \
        MY_LOGI("[ResCon][%p-%d] resource acquiring", Ctrl.get(),       \
                (MUINT32)Client);                                       \
        CAM_TRACE_FMT_BEGIN("P1:Res-Acquire[%p-%d]", Ctrl.get(),        \
                            (MUINT32)Client);                           \
        MERROR res = Ctrl->acquireResource(Client);                     \
        CAM_TRACE_FMT_END();                                            \
        if (res == 0) {                                                 \
          MY_LOGI("[ResCon][%p-%d] resource acquired (%d)", Ctrl.get(), \
                  (MUINT32)Client, res);                                \
          Got = MTRUE;                                                  \
        } else {                                                        \
          MY_LOGI("[ResCon][%p-%d] cannot acquire (%d)", Ctrl.get(),    \
                  (MUINT32)Client, res);                                \
          Got = MFALSE;                                                 \
          P1NODE_RES_CON_RETURN(Ctrl, Client);                          \
        }                                                               \
      } else {                                                          \
        MY_LOGI("[ResCon][%p-%d] cannot request", Ctrl.get(),           \
                (MUINT32)Client);                                       \
        Got = MFALSE;                                                   \
      }                                                                 \
    }                                                                   \
  }
//
#ifdef P1NODE_RES_CON_RELEASE
#undef P1NODE_RES_CON_RELEASE
#endif
#define P1NODE_RES_CON_RELEASE(Ctrl, Client, Got)                       \
  {                                                                     \
    if (Got == MTRUE) {                                                 \
      if (Client != IResourceConcurrency::CLIENT_HANDLER_NULL) {        \
        MY_LOGI("[ResCon][%p-%d] resource releasing", Ctrl.get(),       \
                (MUINT32)Client);                                       \
        CAM_TRACE_FMT_BEGIN("P1:Res-Release[%p-%d]", Ctrl.get(),        \
                            (MUINT32)Client);                           \
        MERROR res = Ctrl->releaseResource(Client);                     \
        CAM_TRACE_FMT_END();                                            \
        if (res == 0) {                                                 \
          MY_LOGI("[ResCon][%p-%d] resource released (%d)", Ctrl.get(), \
                  (MUINT32)Client, res);                                \
        } else {                                                        \
          MY_LOGI("[ResCon][%p-%d] cannot release (%d)", Ctrl.get(),    \
                  (MUINT32)Client, res);                                \
        }                                                               \
      }                                                                 \
      Got = MFALSE;                                                     \
    }                                                                   \
    P1NODE_RES_CON_RETURN(Ctrl, Client);                                \
  }
//
#ifdef P1NODE_RES_CON_RETURN
#undef P1NODE_RES_CON_RETURN
#endif
#define P1NODE_RES_CON_RETURN(Ctrl, Client)                         \
  {                                                                 \
    if (Client != IResourceConcurrency::CLIENT_HANDLER_NULL) {      \
      MERROR res = Ctrl->returnClient(Client);                      \
      if (res == 0) {                                               \
        MY_LOGI("[ResCon][%p-%d] client returned (%d)", Ctrl.get(), \
                (MUINT32)Client, res);                              \
      } else {                                                      \
        MY_LOGI("[ResCon][%p-%d] cannot return (%d)", Ctrl.get(),   \
                (MUINT32)Client, res);                              \
      }                                                             \
      Client = IResourceConcurrency::CLIENT_HANDLER_NULL;           \
    }                                                               \
  }

enum class STREAM_META {
  IN_APP = STREAM_ITEM_START,
  IN_HAL,
  OUT_APP,
  OUT_HAL,
  OUT_EARLY_HAL,
  NUM
};

enum class STREAM_IMG {
  IN_YUV = STREAM_ITEM_START,
  IN_OPAQUE,
  OUT_START,
  OUT_OPAQUE = OUT_START,
  OUT_FULL_RAW,
  OUT_CAMSV,
  OUT_FULL_SEAMLESS,
  OUT_LCS,
  OUT_ME,
  OUT_YUV,
  OUT_CAMSV_QBIN_RAW,
  OUT_DRZB2N,
  NUM,
  UNKNOWN = 0xFFFF
};

enum LAUNCH_STATE {
  INACTIVE = 0,          // drv stop
  ACTIVE,                // drv start
  ACTIVE_SENSOR_STOP,    // stop sensor only
  ACTIVE_SENSOR_CFG,     // lagging launch
  ACTIVE_DRV_SUSPEND,    // drv suspend
};

enum STORE_STATE : int32_t {
  DISABLE = 0,
  ENABLE_LOW_FPS,
  ENABLE_PREQUE,
};

inline MBOOL isP1RawOutStream(STREAM_IMG type) {
  return (type == STREAM_IMG::OUT_OPAQUE
       || type == STREAM_IMG::OUT_FULL_RAW
       || type == STREAM_IMG::OUT_FULL_SEAMLESS
       || type == STREAM_IMG::OUT_CAMSV
       || type == STREAM_IMG::OUT_CAMSV_QBIN_RAW
       || type == STREAM_IMG::OUT_DRZB2N);
}

inline MBOOL needBayerSetting(MINT fmt) {
  return fmt == EImageFormat::eImgFmt_FG_BAYER12_PAK_3PLANE ||
          fmt == EImageFormat::eImgFmt_RGB12_PAK_4PLANE;
}

class P1ImageStreamInfo;

// FIXME: GCC 6.1 (C++11) fixed the bug that
//         std::hash lacked specialization for scoped and unscoped enum,
//         thus this class should be removed in the future.
struct StreamEnumHash {
  template <typename T>
  std::size_t operator()(T t) const {
    return static_cast<std::size_t>(t);
  }
};

struct GlobalStreamConfiguration {
  std::unordered_map<StreamId_T, STREAM_META> mStreamIdMetaMap;
  std::unordered_map<StreamId_T, STREAM_IMG> mStreamIdImgMap;
  std::unordered_map<STREAM_IMG,
                     std::vector<std::shared_ptr<P1ImageStreamInfo>>,
                     StreamEnumHash>
      mGlobalImageMap;
  std::unordered_map<STREAM_META,
                     std::shared_ptr<IMetaStreamInfo>,
                     StreamEnumHash>
      mGlobalMetaMap;
  // can use this map to choose specific yuv stream using dma enum
  std::unordered_map<uint16_t, StreamId_T> mPortStreamIdMap;
  MINT32 mOpenId = -1;
  MINT32 mImgDumpEn = 0;
  MINT32 mDumpCropEn = 0;
  MINT32 mFakeTsEn = 0;
  MUINT mSensorFormatOrder = SENSOR_FORMAT_ORDER_NONE;
  MUINT32 mNsRolling = P1_SENSOR_ROLLING_SKEW_UNKNOWN;
  MINT32 mLogLevel = 0;
  P1Node::SensorParams mSensorParams;
  MUINT32 mDebugScanLineMask;
  DebugScanLine* mpDebugScanLine;
};

template <typename T>
inline MBOOL tryGetMetadata(IMetadata* pMetadata,
                            MUINT32 const tag,
                            T& rVal,
                            MUINT idx = 0) {
  if (pMetadata == NULL) {
    MY_LOGW("pMetadata == NULL");
    return MFALSE;
  }

  IMetadata::IEntry entry = pMetadata->entryFor(tag);
  if (!entry.isEmpty()) {
    rVal = entry.itemAt(idx, Type2Type<T>());
    return MTRUE;
  }
  return MFALSE;
}

static inline int64_t getNanosecondsByClockId(clockid_t id) {
  timespec ts;
  if (clock_gettime(id, &ts) == 0) {
    return ts.tv_sec * 1'000'000'000LL + ts.tv_nsec;
  } else {
    return 0;
  }
}

};  // namespace NSP1Node
};  // namespace pipeline
};  // namespace v3
};  // namespace NSCam

#endif  // PIPELINE_HWNODE_P1_INCLUDE_P1COMMON_H_
