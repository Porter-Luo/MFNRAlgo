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
/* MediaTek Inc. (C) 2020. All rights reserved.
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

/*******************************************************************************
 *     LEGAL DISCLAIMER
 *
 *     (Header of MediaTek Software/Firmware Release or Documentation)
 *
 *     BY OPENING OR USING THIS FILE, BUYER HEREBY UNEQUIVOCALLY ACKNOWLEDGES
 *AND AGREES THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK
 *SOFTWARE") RECEIVED FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO
 *BUYER ON AN "AS-IS" BASIS ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL
 *WARRANTIES, EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE IMPLIED
 *WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE OR
 *NONINFRINGEMENT. NEITHER DOES MEDIATEK PROVIDE ANY WARRANTY WHATSOEVER WITH
 *RESPECT TO THE SOFTWARE OF ANY THIRD PARTY WHICH MAY BE USED BY, INCORPORATED
 *IN, OR SUPPLIED WITH THE MEDIATEK SOFTWARE, AND BUYER AGREES TO LOOK ONLY TO
 *SUCH THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO. MEDIATEK SHALL ALSO
 *     NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE RELEASES MADE TO BUYER'S
 *SPECIFICATION OR TO CONFORM TO A PARTICULAR STANDARD OR OPEN FORUM.
 *
 *     BUYER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND CUMULATIVE
 *LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER WILL BE, AT
 *MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT ISSUE, OR
 *REFUND ANY SOFTWARE LICENSE FEES OR SERVICE CHARGE PAID BY BUYER TO MEDIATEK
 *FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 *     THE TRANSACTION CONTEMPLATED HEREUNDER SHALL BE CONSTRUED IN ACCORDANCE
 *WITH THE LAWS OF THE STATE OF CALIFORNIA, USA, EXCLUDING ITS CONFLICT OF LAWS
 *PRINCIPLES.
 ******************************************************************************/
#ifndef FEATURE_COMMON_VSDOF_HAL_N3D_INCLUDE_INTERNAL_N3D_HAL_KERNEL_H_
#define FEATURE_COMMON_VSDOF_HAL_N3D_INCLUDE_INTERNAL_N3D_HAL_KERNEL_H_

#include <MTKStereoKernel.h>
#include <camera_custom_nvram.h>

#include <atomic>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "mtkcam-core/feature/vsdof/hal/n3d_hal.h"
#include "mtkcam-core/feature/vsdof/providers/tuning_provider/stereo_tuning_provider.h"
#include "mtkcam-interfaces/feature/stereo/hal/FastLogger.h"
#include "mtkcam-interfaces/feature/stereo/hal/stereo_common.h"
#include "mtkcam-interfaces/feature/stereo/hal/stereo_size_provider.h"
#include "mtkcam-interfaces/utils/odt/IOnDeviceTuning.h"

// NOTICE: property has 31 characters limitation
// debug.STEREO.log.hal.n3d [0: disable] [1: enable]
#define LOG_PERPERTY PROPERTY_ENABLE_LOG ".hal.n3d"

#define PROPERTY_ENABLE_CC STEREO_PROPERTY_PREFIX "enable_cc"
#define PROPERTY_SYSTEM_CFG STEREO_PROPERTY_PREFIX "system_cfg"

namespace StereoHAL {

enum ENUM_N3D_STAGE { E_WARPING_STAGE, E_LEARNING_STAGE };
static const std::string toN3DStageStr(const ENUM_N3D_STAGE& m) {
  switch (m) {
    case E_WARPING_STAGE:          return "WARPING";
    case E_LEARNING_STAGE:         return "LEARNING";
    default:                       return "NONE";
  }
}

#define MAX_FEFM_RING_BUFFER_SIZE 1
struct FEFM_BUFFER_T {
  MUINT8* addr = nullptr;
  size_t size = 0;  // bytes
};

struct FEFM_RING_BUFFER_T : FEFM_BUFFER_T {
  size_t totalLevel = 0;
  FEFM_BUFFER_T feMain1[MAX_GEO_LEVEL];
  FEFM_BUFFER_T feMain2[MAX_GEO_LEVEL];
  FEFM_BUFFER_T fmLR[MAX_GEO_LEVEL];
  FEFM_BUFFER_T fmRL[MAX_GEO_LEVEL];

  FEFM_RING_BUFFER_T() {}
  explicit FEFM_RING_BUFFER_T(const N3D_HAL_IN_PARAM_LEARNING& data) {
    setHWFEFMData(data);
  }

  void setHWFEFMData(const N3D_HAL_IN_PARAM_LEARNING& data);
};

struct N3D_HAL_KERNEL_INIT_PARAM_COMMON {
  ENUM_N3D_MODE eMode            = ENUM_N3D_MODE::E_DEFAULT;
  ENUM_STEREO_SCENARIO eScenario = eSTEREO_SCENARIO_UNKNOWN;
  size_t warpMapAuxiBufCount     = 0;
};

struct N3D_HAL_KERNEL_INIT_PARAM : public N3D_HAL_KERNEL_INIT_PARAM_COMMON {
  N3D_HAL_KERNEL_INIT_PARAM() {}
  explicit N3D_HAL_KERNEL_INIT_PARAM(const N3D_HAL_INIT_PARAM& param) {
    eScenario           = param.eScenario;
    eMode               = param.eMode;
    warpMapAuxiBufCount = param.warpMapAuxiBufCount;
  }
};

class IStereo3AInfoProvider;
class IStereoNvRamProvider;

class N3D_HAL_KERNEL final {
 public:
  N3D_HAL_KERNEL(const float key,
                 IStereo3AInfoProvider* const p3aProxy,
                 IStereoNvRamProvider* const pNvRam);

  N3D_HAL_KERNEL(const N3D_HAL_KERNEL& rhs) = delete;
  N3D_HAL_KERNEL& operator=(const N3D_HAL_KERNEL& rhs) = delete;

  virtual ~N3D_HAL_KERNEL();

  void init(const N3D_HAL_KERNEL_INIT_PARAM& param);

  bool runWarpMapMain2(const N3D_HAL_IN_PARAM_WARPING& in,
                       N3D_HAL_OUT_PARAM_WARPING& out);

  bool runLearning(const N3D_HAL_IN_PARAM_LEARNING& in);

  void setConvergence(const N3D_HAL_IN_PARAM_CONVERGENCE& in);

  bool isInfLearningDone() const;

 private:
  // init-level
  void __initKernel();
  void __initIioInfo(uint32_t& bufferCount,
                     STEREO_KERNEL_IMG_IO_STRUCT& main,
                     STEREO_KERNEL_IMG_IO_STRUCT& auxi,
                     IStereoSizeProvider* const p);
  void __initGeoInfo(uint32_t& geoInfo,
                     STEREO_KERNEL_GEO_INFO_STRUCT(&geoImg)[MAX_GEO_LEVEL],
                     IStereoSizeProvider* const p);
  void __initAfInfo(STEREO_KERNEL_AF_INIT_STRUCT& main,
                    STEREO_KERNEL_AF_INIT_STRUCT& auxi);
  void __initFovInfo(float(&main)[2], float(&auxi)[2],
                     float& baseline, int32_t& moduleRot);
  void __initRemapInfo(STEREO_KERNEL_FLOW_INFO_STRUCT& main,
                       STEREO_KERNEL_FLOW_INFO_STRUCT& auxi);
  void __initSysConfig(STEREO_KERNEL_MODE& mode, uint32_t& config);
  void __initTuningInfo(int32_t& offset);

  void __doKernelInit();
  void __initWorkingBuffer(const size_t BUFFER_SIZE);
  void __initFeFmRingBuffer();

  void __initModel();

  // request-level
  bool __runStereoKernelMain(const ENUM_N3D_STAGE stage);
  void __runN3DLearningThread();

  void __updateRuntimeAFInfo(const int32_t sensorIndex,
                             const uint32_t frameNumber,
                             STEREO_KERNEL_AF_INFO_STRUCT& result);
  void __updateRuntimeRRZOInfo(const float zoomRatio,
                               const NSCam::MRect main1P1Crop,
                               const NSCam::MSize main1P1OutSize,
                               const NSCam::MRect main2P1Crop,
                               const NSCam::MSize main2P1OutSize,
                               const ENUM_STEREO_SENSOR sensor,
                               STEREO_KERNEL_RRZ_INFO_STRUCT& rrzoInfo);

  void __setFeFmParams(const N3D_HAL_IN_PARAM_LEARNING& data);
  void __notifyLearnResult(const STEREO_KERNEL_RESULT_STRUCT& result);

  // NvRam
  void __loadNvRam();
  void __saveNvRam();
  void __updateNvRam();

  // log (init level)
  void __logInitInfo(const char* prefix,
                     const STEREO_KERNEL_SET_ENV_INFO_STRUCT& initInfo);
  void __logImgInfo(const char* prefix,
                    const STEREO_KERNEL_IMG_INFO_STRUCT& imgInfo);
  void __logRemapInfo(const char* prefix,
                      const STEREO_KERNEL_FLOW_INFO_STRUCT& remapInfo);
  void __logAFInitInfo(const char* prefix,
                       const STEREO_KERNEL_AF_INIT_STRUCT& afInitInfo);
  void __logTuningInfo(const char* prefix,
                       const STEREO_KERNEL_TUNING_PARA_STRUCT& tuningInfo);
  // log (request level)
  void __logSetProcInfo(const char* prefix,
                        const STEREO_KERNEL_SET_PROC_INFO_STRUCT& setprocInfo);
  void __logResultInfo(const char* prefix,
                       const STEREO_KERNEL_RESULT_STRUCT& resultInfo);

  // dump
  void __dumpNdd(NSCam::IMetadata* const pHalMeta,
                 const NSCam::TuningUtils::eModule module,
                 void* buffer, const size_t size);
  void __dumpNdd(NSCam::IMetadata* const pHalMeta,
                 const NSCam::TuningUtils::eModule module,
                 const std::string str);

  enum class ENUM_NVRAM_DIRECTION {
    E_INPUT,
    E_OUTPUT
  };
  void __dumpNvRam(const std::string& prefix,
                   const ENUM_NVRAM_DIRECTION direction);

  void __dumpN3DLog(const std::string& prefix);
  void __dumpN3DInitConfig(const std::string& prefix);
  void __dumpN3DRuntimeConfig(const std::string& prefix);
  void __dumpN3DRuntimeResult(const std::string& prefix);

 private:
  FastLogger __fastLogger;

  const bool __LOG_ENABLED;
  const bool __DUMP_DUAL_NDD;

  // config-level
  const float __KERNEL_KEY;
  const int32_t __MODULE_ROT;
  const bool __SLANT_MODULE;
  const float __BASELINE;
  ENUM_STEREO_SENSOR_RELATIVE_POSITION __R_POS;
  IStereo3AInfoProvider* const __pRaw3aProxy;
  IStereoNvRamProvider* const __pRawNvRam;

  int32_t __sensorIndex[2]    = {0};
  int32_t __sensorDevIndex[2] = {0};

  // init-level
  ENUM_STEREO_SCENARIO __eScenario = eSTEREO_SCENARIO_UNKNOWN;
  ENUM_N3D_MODE __eMode            = ENUM_N3D_MODE::E_DEFAULT;
  bool __isAF[2]                   = {false, false};
  uint32_t __warpMapAuxiBufCount   = 0;
  TUNING_PAIR_LIST_T __tuningList;
  std::shared_ptr<mcam::IImageBuffer> __workBufHolder = nullptr;

  // request-level
  NSCam::TuningUtils::FILE_DUMP_NAMING_HINT* __dumpHint = nullptr;
  NSCam::IMetadata *__pHalMeta = nullptr;
  std::string __initInfoJSON;

  std::atomic<bool> __isInfLearningDone = false;

  // algo
  MTKStereoKernel* __pStereoDrv = nullptr;
  STEREO_KERNEL_SET_ENV_INFO_STRUCT __algoInitInfo;
  STEREO_KERNEL_SET_WORK_BUF_INFO_STRUCT __algoWorkBufInfo;
  STEREO_KERNEL_SET_PROC_INFO_STRUCT __algoProcInfo;
  STEREO_KERNEL_TUNING_PARA_STRUCT __algoTuningInfo;
  STEREO_KERNEL_RESULT_STRUCT __algoResultInfo;

  // fefm
  bool __isExiting = false;
  std::shared_ptr<mcam::IImageBuffer> __fefmRingBufHolder;
  FEFM_RING_BUFFER_T __fefmRingBufInfo[MAX_FEFM_RING_BUFFER_SIZE];
  MUINT32 __fefmRingBufferIndex = 0;

  // multithread learning
  std::thread __learningThread;
  std::mutex __learningMutex;
  std::condition_variable __learningCondVar;
  bool __wakeupLearning = false;

  // calibration
  std::mutex __nvramDumpLock;
  NVRAM_CAMERA_GEOMETRY_STRUCT* __nvramGeoData = nullptr;
  bool __useExternalCalibration = false;
  bool __hasCalibration = false;
  uint8_t* __convAddr = 0;
  uint32_t __convergenceData[128];
  const size_t __CONV_SIZE = sizeof(__convergenceData);  // bytes
};

}  // namespace StereoHAL

#endif  // FEATURE_COMMON_VSDOF_HAL_N3D_INCLUDE_INTERNAL_N3D_HAL_KERNEL_H_
