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
#ifdef LOG_TAG
#undef LOG_TAG
#endif
#define LOG_TAG "N3D_HAL_KERNEL"

#include "internal/n3d_hal_kernel.h"

#include <string>
#include <utility>

#include "mtkcam-core/feature/vsdof/utils/ProfileUtil.h"
#include "mtkcam-interfaces/feature/stereo/hal/stereo_aaa_info_provider.h"
#include "mtkcam-interfaces/utils/calibration/ICalibrationProvider.h"
#include "mtkcam-interfaces/utils/std/ULog.h"

#include "internal/stereo_nvram_provider_imp.h"
#include "internal/common/stereo_dp_util.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_VSDOF_HAL);

#define MY_LOGD(fmt, arg...) CAM_ULOGMD("[%s]" fmt, __FUNCTION__, ##arg)
#define MY_LOGI(fmt, arg...) CAM_ULOGMI("[%s]" fmt, __FUNCTION__, ##arg)
#define MY_LOGE(fmt, arg...) \
  CAM_ULOGME("[%s] %s ERROR(%5d):" fmt, __FUNCTION__, __FILE__, __LINE__, ##arg)

#define MY_LOGD_IF(cond, arg...) \
  if (cond) {                    \
    MY_LOGD(arg);                \
  }

inline bool checkImageBuffer(mcam::IImageBuffer* const image,
                             const char* bufferName) {
  if (image == nullptr) {
    MY_LOGE("%s is NULL", bufferName);
    return false;
  }

  const size_t planeCount = image->getPlaneCount();
  if (planeCount > 0) {
    for (size_t p = 0; p < planeCount; ++p) {
      if (image->getBufVA(p) == 0) {
        MY_LOGE("%s, plane %zu is NULL", bufferName, p);
        return false;
      }
    }
  }

  return true;
}

namespace StereoHAL {

void FEFM_RING_BUFFER_T::setHWFEFMData(const N3D_HAL_IN_PARAM_LEARNING& data) {
  MUINT8* pos = this->addr;

  auto Copy = [&](mcam::IImageBuffer* pSrc) {
    if (pos != nullptr && pSrc != nullptr) {
      const auto width = pSrc->getImgSize().w;
      const auto height = pSrc->getImgSize().h;
      const auto stride = pSrc->getBufStridesInPixel(0);
      auto va = reinterpret_cast<MUINT8*>(pSrc->getBufVA(0));
      for (size_t row = 0; row < height; row++) {
        (void) std::memcpy(pos, va, width);
        va += stride;
        pos += width;
      }
    }
  };

  for (int i = 0; i < MAX_GEO_LEVEL; i++) {
    if (data.geoDataMain1[i]) {
      const auto imgSize = data.geoDataMain1[i]->getImgSize();
      feMain1[i].addr = pos;
      feMain1[i].size = imgSize.w * imgSize.h;
      Copy(data.geoDataMain1[i]);
    }

    if (data.geoDataMain2[i]) {
      const auto imgSize = data.geoDataMain2[i]->getImgSize();
      feMain2[i].addr = pos;
      feMain2[i].size = imgSize.w * imgSize.h;
      Copy(data.geoDataMain2[i]);
    }

    if (data.geoDataLeftToRight[i]) {
      const auto imgSize = data.geoDataLeftToRight[i]->getImgSize();
      fmLR[i].addr = pos;
      fmLR[i].size = imgSize.w * imgSize.h;
      Copy(data.geoDataLeftToRight[i]);
    }

    if (data.geoDataRightToLeft[i]) {
      const auto imgSize = data.geoDataRightToLeft[i]->getImgSize();
      fmRL[i].addr = pos;
      fmRL[i].size = imgSize.w * imgSize.h;
      Copy(data.geoDataRightToLeft[i]);
    }
  }
}

N3D_HAL_KERNEL::N3D_HAL_KERNEL(const float key,
                               IStereo3AInfoProvider* const p3aProxy,
                               IStereoNvRamProvider* const pNvRam)
    : __fastLogger(NSCam::Utils::ULog::MOD_VSDOF_HAL, LOG_TAG, LOG_PERPERTY),
      __LOG_ENABLED(StereoSettingProvider::isLogEnabled(LOG_PERPERTY)),
      __DUMP_DUAL_NDD(StereoSettingProvider::isDualFeatureNDDEnabled()),
      __KERNEL_KEY(key),
      __MODULE_ROT(StereoSettingProvider::getModuleRotation(__KERNEL_KEY)),
      __SLANT_MODULE(StereoSettingProvider::isSlantCameraModule(__KERNEL_KEY)),
      __BASELINE(StereoSettingProvider::getStereoBaseline(__KERNEL_KEY)),
      __R_POS(StereoSettingProvider::getSensorRelativePosition(__KERNEL_KEY)),
      __pRaw3aProxy(p3aProxy),
      __pRawNvRam(pNvRam) {
  auto _p = std::memset(&__algoInitInfo,    0, sizeof(__algoInitInfo));
  _p      = std::memset(&__algoProcInfo,    0, sizeof(__algoProcInfo));
  _p      = std::memset(&__algoTuningInfo,  0, sizeof(__algoTuningInfo));
  _p      = std::memset(&__algoResultInfo,  0, sizeof(__algoResultInfo));
  _p      = std::memset(&__algoWorkBufInfo, 0, sizeof(__algoWorkBufInfo));

  StereoSettingProvider::getStereoSensorIndex(__sensorIndex[0],
                                              __sensorIndex[1],
                                              __KERNEL_KEY);
  StereoSettingProvider::getStereoSensorDevIndex(__sensorDevIndex[0],
                                                 __sensorDevIndex[1],
                                                 __KERNEL_KEY);

  {
    AutoProfileUtil profile(NSCam::Utils::ULog::MOD_VSDOF_HAL, LOG_TAG,
                            "Create MTKStereoKernel");
    __pStereoDrv = MTKStereoKernel::createInstance();
    CAM_ULOG_ASSERT(NSCam::Utils::ULog::MOD_VSDOF_HAL, __pStereoDrv != nullptr,
                    "Create N3D instance Failed!");
  }

  __loadNvRam();

  MY_LOGI("this:%p key:%f pDrv:%p p3aProxy:%p pNvRam:%p, ctor",
           this, __KERNEL_KEY,
           static_cast<void*>(__pStereoDrv),
           const_cast<void*>(static_cast<const void*>(p3aProxy)),
           const_cast<void*>(static_cast<const void*>(pNvRam)));
}

N3D_HAL_KERNEL::~N3D_HAL_KERNEL() {
  __wakeupLearning = true;
  __isExiting      = true;
  {
    AutoProfileUtil profile(NSCam::Utils::ULog::MOD_VSDOF_HAL, LOG_TAG,
                            "Wait Learning Thread to Leave");
    __learningCondVar.notify_all();  // wakeup __learningThread

    if (__learningThread.joinable()) {
      MY_LOGI("Wait learning thread to stop");
      __learningThread.join();
      MY_LOGI("Learning thread stopped");
    } else {
      MY_LOGI("Learning thread is not joinable");
    }
  }

  __saveNvRam();

  if (__pStereoDrv) {
    AutoProfileUtil profile(NSCam::Utils::ULog::MOD_VSDOF_HAL, LOG_TAG,
                            "Delete MTKStereoKernel");
    delete __pStereoDrv;
    __pStereoDrv = nullptr;
  }

  StereoDpUtil::freeImageBuffer(LOG_TAG, __workBufHolder);
  StereoDpUtil::freeImageBuffer(LOG_TAG, __fefmRingBufHolder);

  MY_LOGI("this:%p, dtor", this);
}

void N3D_HAL_KERNEL::init(const N3D_HAL_KERNEL_INIT_PARAM& param) {
  AutoProfileUtil profile(NSCam::Utils::ULog::MOD_VSDOF_HAL, LOG_TAG,
                          "Init N3D Kernel");
  __fastLogger.setSingleLineMode(false);
  __eScenario           = param.eScenario;
  __eMode               = param.eMode;
  __warpMapAuxiBufCount = param.warpMapAuxiBufCount;
  StereoTuningProvider::getN3DTuningInfo(__eScenario, __tuningList);

  __learningThread = std::thread([this] { __runN3DLearningThread(); });

  __initKernel();
  __doKernelInit();
  __initModel();

  __logInitInfo("", __algoInitInfo);
  __logTuningInfo("", __algoTuningInfo);

  return;
}

bool N3D_HAL_KERNEL::runWarpMapMain2(const N3D_HAL_IN_PARAM_WARPING& in,
                                     N3D_HAL_OUT_PARAM_WARPING& out) {
  const std::string STAGE_STR = "WARPING";
  if (!checkImageBuffer(out.warpMapMain2, STAGE_STR.c_str())) {
    return false;
  }

  __dumpHint = in.dumpHint;
  __pHalMeta = in.pHalMeta;

  // DO NOT move this line
  __dumpNvRam(STAGE_STR, ENUM_NVRAM_DIRECTION::E_INPUT);

  __algoProcInfo.frame_number   = in.frameNumber[0];
  __algoProcInfo.request_number = in.requestNumber;
  __algoProcInfo.runtime_cfg = 0;  // warping flag

  __updateRuntimeAFInfo(__sensorIndex[0], in.frameNumber[0],
                        __algoProcInfo.af_main);
  __updateRuntimeAFInfo(__sensorIndex[1], in.frameNumber[1],
                        __algoProcInfo.af_auxi);
  __updateRuntimeRRZOInfo(in.previewCropRatio,
                          in.p1CropMain1,
                          in.p1OutSizeMain1,
                          in.p1CropMain2,
                          in.p1OutSizeMain2,
                          eSTEREO_SENSOR_MAIN1,
                          __algoProcInfo.rrz_proc_main);
  __updateRuntimeRRZOInfo(in.previewCropRatio,
                          in.p1CropMain1,
                          in.p1OutSizeMain1,
                          in.p1CropMain2,
                          in.p1OutSizeMain2,
                          eSTEREO_SENSOR_MAIN2,
                          __algoProcInfo.rrz_proc_auxi);
  {
    auto FillOISInfo = [&](const N3D_OIS_INFO_T& halInfo,
                           STEREO_KERNEL_OIS_INFO_STRUCT& algInfo) {
      algInfo.ois_en = halInfo.isOISOn;
      if (algInfo.ois_en && halInfo.oisGrid) {
        const auto ptr = halInfo.oisGrid;
        algInfo.plane_num = ptr->getPlaneCount();
        for (size_t i = 0; i < algInfo.plane_num; ++i) {
          algInfo.gridIn[i] = reinterpret_cast<int32_t*>(ptr->getBufVA(i));
        }
        algInfo.grid_w = ptr->getImgSize().w;
        algInfo.grid_h = ptr->getImgSize().h;
      }
    };
    FillOISInfo(in.oisInfoMain1, __algoProcInfo.ois_info_main);
    FillOISInfo(in.oisInfoMain2, __algoProcInfo.ois_info_auxi);
  }
  {
    const auto& _pWmap = out.warpMapMain2;
    __algoProcInfo.n3dWMap_auxi.plane_num = _pWmap->getPlaneCount();
    for (size_t i = 0; i <  __algoProcInfo.n3dWMap_auxi.plane_num; i++) {
      // GPU solution needs va
      __algoProcInfo.n3dWMap_auxi.va[i] =
        reinterpret_cast<int32_t*>(_pWmap->getBufVA(i));
      // VPU solution needs fd+offset
      __algoProcInfo.n3dWMap_auxi.fd[i] = _pWmap->getPlaneFD(i);
      __algoProcInfo.n3dWMap_auxi.offset[i] = _pWmap->getPlaneOffsetInBytes(i);
      // unit: bytes
      __algoProcInfo.n3dWMap_auxi.stride[i] = _pWmap->getBufStridesInBytes(i);
      __algoProcInfo.n3dWMap_auxi.sz[i] = _pWmap->getBufSizeInBytes(i);
    }
  }

  {
    AutoProfileUtil profile(NSCam::Utils::ULog::MOD_VSDOF_HAL, LOG_TAG,
                            "N3D_SET_PROC(Warping)");
    MINT32 err = __pStereoDrv->StereoKernelFeatureCtrl(
                   STEREO_KERNEL_FEATURE_SET_PROC_INFO,
                   &__algoProcInfo, NULL);
    if (err) {
      MY_LOGE("SET_PROC_INFO Failed, error %d", err);
    }
  }

  __runStereoKernelMain(E_WARPING_STAGE);

  out.convOffset = reinterpret_cast<float*>(
      __algoResultInfo.out_p[STEREO_KERNEL_OUTPUT_DEPTH])[2];
  out.distance = reinterpret_cast<float*>(
      __algoResultInfo.out_p[STEREO_KERNEL_OUTPUT_DEPTH])[3];

  __isInfLearningDone.store(__algoResultInfo.infinity_learning_done,
                            std::memory_order_release);

  // DO NOT move these lines
  __logSetProcInfo(("["+STAGE_STR+"]").c_str(), __algoProcInfo);
  __dumpNvRam(STAGE_STR, ENUM_NVRAM_DIRECTION::E_OUTPUT);
  __dumpN3DLog(STAGE_STR);
  __dumpN3DInitConfig(STAGE_STR);
  __dumpN3DRuntimeConfig(STAGE_STR);

  return true;
}

bool N3D_HAL_KERNEL::runLearning(const N3D_HAL_IN_PARAM_LEARNING& in) {
  bool isValid = (in.geoDataMain1[0] != nullptr &&
                  in.geoDataMain2[0] != nullptr &&
                  in.geoDataLeftToRight[0] != nullptr &&
                  in.geoDataRightToLeft[0] != nullptr);
  if (isValid) {
    const std::string STAGE_STR = "LEARNING";

    __dumpHint = in.dumpHint;
    __pHalMeta = in.pHalMeta;

    // DO NOT move this line
    __dumpNvRam(STAGE_STR, ENUM_NVRAM_DIRECTION::E_INPUT);

    __algoProcInfo.frame_number   = in.frameNumber[0];
    __algoProcInfo.request_number = in.requestNumber;
    __algoProcInfo.runtime_cfg    = isValid;  // learning flag

    __updateRuntimeAFInfo(__sensorIndex[0], in.frameNumber[0],
                          __algoProcInfo.af_main);
    __updateRuntimeAFInfo(__sensorIndex[1], in.frameNumber[1],
                          __algoProcInfo.af_auxi);
    __updateRuntimeRRZOInfo(in.previewCropRatio,
                            in.p1CropMain1,
                            in.p1OutSizeMain1,
                            in.p1CropMain2,
                            in.p1OutSizeMain2,
                            eSTEREO_SENSOR_MAIN1,
                            __algoProcInfo.rrz_proc_main);
    __updateRuntimeRRZOInfo(in.previewCropRatio,
                            in.p1CropMain1,
                            in.p1OutSizeMain1,
                            in.p1CropMain2,
                            in.p1OutSizeMain2,
                            eSTEREO_SENSOR_MAIN2,
                            __algoProcInfo.rrz_proc_auxi);

    __setFeFmParams(in);
    {
      AutoProfileUtil profile(NSCam::Utils::ULog::MOD_VSDOF_HAL, LOG_TAG,
                              "N3D_SET_PROC(Learning)");
      MINT32 err = __pStereoDrv->StereoKernelFeatureCtrl(
                     STEREO_KERNEL_FEATURE_SET_PROC_INFO,
                     &__algoProcInfo, NULL);
      if (err) {
        MY_LOGE("SET_PROC_INFO Failed, error %d", err);
      }
    }

    // wait last learning to finish
    std::unique_lock<std::mutex> lk(__learningMutex);
    __wakeupLearning = true;
    lk.unlock();
    __learningCondVar.notify_all();  // run __runN3DLearningThread

    // DO NOT move these lines
    __logSetProcInfo(("["+STAGE_STR+"]").c_str(), __algoProcInfo);
    __dumpNvRam(STAGE_STR, ENUM_NVRAM_DIRECTION::E_OUTPUT);
    __dumpN3DLog(STAGE_STR);
    __dumpN3DInitConfig(STAGE_STR);
    __dumpN3DRuntimeConfig(STAGE_STR);
  } else {
    MY_LOGE("Invalid FEFM data: FE: %p %p FM: %p %p",
            in.geoDataMain1[0], in.geoDataMain2[0],
            in.geoDataLeftToRight[0], in.geoDataRightToLeft[0]);
  }

  return isValid;
}

void N3D_HAL_KERNEL::setConvergence(const N3D_HAL_IN_PARAM_CONVERGENCE& in) {
  if (in.len <= __CONV_SIZE) {
    auto _p = std::memcpy(__convergenceData, in.data, in.len);
  } else {
    MY_LOGE("Convergence data is oversized: %zu > %zu", in.len, __CONV_SIZE);
  }
}

bool N3D_HAL_KERNEL::isInfLearningDone() const {
  return __isInfLearningDone.load(std::memory_order_acquire);
}

void N3D_HAL_KERNEL::__initKernel() {
  AutoProfileUtil profile(NSCam::Utils::ULog::MOD_VSDOF_HAL, LOG_TAG,
                          "N3D Kernel Init");
  const auto pSize = IStereoSizeProvider::getInstance();
  ///////////////////////////////////////////
  // DO NOT arbitrary move following lines //
  ///////////////////////////////////////////
  // Warping
  {
    __initIioInfo(__algoInitInfo.warpMapAuxiBufCount,
                  __algoInitInfo.iio_main,
                  __algoInitInfo.iio_auxi, pSize);
  }
  // Geometry
  {
    __initGeoInfo(__algoInitInfo.geo_info,
                  __algoInitInfo.geo_img, pSize);
  }
  // AF
  {
    __initAfInfo(__algoInitInfo.af_init_main,
                 __algoInitInfo.af_init_auxi);
  }
  // Fov
  {
    __initFovInfo(__algoInitInfo.fov_main,
                  __algoInitInfo.fov_auxi,
                  __algoInitInfo.baseline,
                  __algoInitInfo.module_angle);
  }
  // Remap
  {
    __initRemapInfo(__algoInitInfo.flow_main,
                    __algoInitInfo.flow_auxi);
  }
  // System config
  {
    __initSysConfig(__algoInitInfo.n3d_mode,
                    __algoInitInfo.system_cfg);
  }
  // Tuning
  {
    __initTuningInfo(__algoInitInfo.dpe_convergence_offset);
  }

  return;
}

void N3D_HAL_KERNEL::__doKernelInit() {
  AutoProfileUtil profile(NSCam::Utils::ULog::MOD_VSDOF_HAL, LOG_TAG,
                          "Do N3D Kernel Init");
  MRESULT err = __pStereoDrv->StereoKernelInit(&__algoInitInfo,
                                               &__algoTuningInfo);
  if (err) {
    MY_LOGE("StereoKernelInit Failed, error %d", err);
  } else {
    __initWorkingBuffer(__algoInitInfo.working_buffer_size);
    __initFeFmRingBuffer();
  }
  return;
}

void N3D_HAL_KERNEL::__initModel() {
  AutoProfileUtil profile(NSCam::Utils::ULog::MOD_VSDOF_HAL, LOG_TAG,
                          "N3D Model Init");
  MRESULT err = __pStereoDrv->StereoKernelFeatureCtrl(
                  STEREO_KERNEL_FEATURE_MODEL_INIT, NULL, NULL);
  if (err) {
    MY_LOGE("MODEL_INIT Failed, error %d", err);
  }
  return;
}

bool N3D_HAL_KERNEL::__runStereoKernelMain(const ENUM_N3D_STAGE stage) {
  bool ret = true;
  MINT32 err = 0;  // 0: no error. other value: error.
  const std::string STAGE_STR = toN3DStageStr(stage);

  MY_LOGD("%s +", STAGE_STR.c_str());
  {
    AutoProfileUtil profile(NSCam::Utils::ULog::MOD_VSDOF_HAL, LOG_TAG,
                            "Run N3D main");
    err = __pStereoDrv->StereoKernelMain(stage);
  }
  MY_LOGD("%s -", STAGE_STR.c_str());

  if (err) {
    MY_LOGE("StereoKernelMain(%s) Failed, error %d.", STAGE_STR.c_str(), err);
    ret = false;
  } else {
    err = __pStereoDrv->StereoKernelFeatureCtrl(
            STEREO_KERNEL_FEATURE_GET_RESULT, NULL, &__algoResultInfo);
    if (err) {
      MY_LOGE("GET_RESULT Failed, error %d", err);
      ret = false;
    // Update Leaning Result when Learning Done
    } else if (stage == E_LEARNING_STAGE) {
      auto& result = __algoResultInfo.n3dToSat_dataParams;
      // N3D will save learning data to NvRam with key=main, in which
      // the definition is not aligned to SAT
      result.sensorID_Source = __sensorIndex[0];
      result.sensorID_Target = __sensorIndex[1];

      // notify learn result to nvram provider
      __notifyLearnResult(__algoResultInfo);

      __logResultInfo(("["+STAGE_STR+"]").c_str(), __algoResultInfo);
    }
  }

  return ret;
}

void N3D_HAL_KERNEL::__runN3DLearningThread() {
  do {
    std::unique_lock<std::mutex> lk(__learningMutex);
    // Note: wait will unlock lk and then wait
    __learningCondVar.wait(lk, [this] { return __wakeupLearning; });
    __wakeupLearning = false;

    if (__isExiting) {
      MY_LOGD("Leave learning thread");
      break;
    }

    __runStereoKernelMain(E_LEARNING_STAGE);

    __dumpN3DRuntimeResult(toN3DStageStr(E_LEARNING_STAGE));

    lk.unlock();
  } while (1);
}

void N3D_HAL_KERNEL::__updateRuntimeAFInfo(
    const int32_t sensorIndex,
    const uint32_t frameNumber,
    STEREO_KERNEL_AF_INFO_STRUCT& result) {
  // clear old AF
  auto _p = std::memset(&result, 0, sizeof(result));

  // get new AF
  auto pAFInfo = __pRaw3aProxy->getAFInfo(
      {static_cast<int>(sensorIndex), static_cast<int>(frameNumber)});
  if (pAFInfo) {
    result.dac_i    = pAFInfo->cur_dac;
    result.dac_v    = pAFInfo->is_af_stable;
    result.dac_inf  = pAFInfo->dac_min;
    result.dac_mcr  = pAFInfo->dac_max;
  } else {
    MY_LOGE("Cannot get AF info for sensor %d, frame %u",
             sensorIndex, frameNumber);
  }

  return;
}

void N3D_HAL_KERNEL::__updateRuntimeRRZOInfo(
        const float zoomRatio,
        const NSCam::MRect main1P1Crop,
        const NSCam::MSize main1P1OutSize,
        const NSCam::MRect main2P1Crop,
        const NSCam::MSize main2P1OutSize,
        const ENUM_STEREO_SENSOR sensor,
        STEREO_KERNEL_RRZ_INFO_STRUCT& rrzoInfo) {
  MUINT32 junkStride;
  NSCam::MSize szRRZO;
  NSCam::MRect tgCropRect;
  IStereoSizeProvider::getInstance()->getPass1Size(
      {sensor, NSCam::eImgFmt_FG_BAYER10, STEREO_DMA_PORT::YUV_R1,
       __eScenario, zoomRatio, {main1P1Crop, main1P1OutSize},
                               {main2P1Crop, main2P1OutSize}},
      // below are outputs
      tgCropRect, szRRZO, junkStride);

  rrzoInfo.rrz_offset_x = tgCropRect.p.x;
  rrzoInfo.rrz_offset_y = tgCropRect.p.y;
  rrzoInfo.rrz_usage_width = tgCropRect.s.w;
  rrzoInfo.rrz_usage_height = tgCropRect.s.h;
  rrzoInfo.rrz_out_width = szRRZO.w;
  rrzoInfo.rrz_out_height = szRRZO.h;

  return;
}

void N3D_HAL_KERNEL::__loadNvRam() {
  AutoProfileUtil profile(NSCam::Utils::ULog::MOD_VSDOF_HAL, LOG_TAG,
                          "Load NVRAM");
  // Read nvram buffer from StereoNvRamMgr
  if (!static_cast<StereoNvRamProviderImp*>(__pRawNvRam)
        ->_readNvRamBuffer(CAMERA_NVRAM_DATA_GEOMETRY,
                           __sensorDevIndex[0],
                           (void*&)__nvramGeoData)) {
    return;
  }
  auto& stereoNvRamData = __nvramGeoData->StereoNvramData;

  // Get Convergence address
  __convAddr = reinterpret_cast<uint8_t*>(&(stereoNvRamData.StereoData[0]))
                + sizeof(stereoNvRamData.StereoData)
                - __CONV_SIZE;

  // Get Calibration address
  uint32_t calibrationOffset = 0;
  {
    MINT32 err = __pStereoDrv->StereoKernelFeatureCtrl(
                   STEREO_KERNEL_FEATURE_GET_EEPROM_START,
                   NULL, &calibrationOffset);
    if (err) {
      MY_LOGE("GET_EEPROM_START Failed, err %d", err);
      return;
    }
  }
  // Get calibration data
  void* calibrationAddr = &(stereoNvRamData.StereoData[calibrationOffset]);
  auto _p = std::memset(calibrationAddr, 0, CAM_CAL_Stereo_Data_SIZE);
  NSCam::CalibrationResultInMTKFormat cal;
  const auto openId = StereoSettingProvider::getLogicalDeviceID();
  const auto pCalibro = NSCam::ICalibrationProvider::getInstance(openId);
  __hasCalibration = pCalibro->getCalibration(
                         NSCam::E_CALIBRATION_MTK_FORMAT,
                         1 / __KERNEL_KEY, &cal);
  if (__hasCalibration) {
    auto _p = std::memcpy(calibrationAddr, cal.calibration, cal.size);

    __useExternalCalibration =
        (cal.source != NSCam::E_MTK_CALIBRATION_SOURCE_EXTERNAL &&
         cal.source != NSCam::E_MTK_CALIBRATION_SOURCE_SETTING);
  } else {
    MY_LOGI("No stereo calibration data");
  }
  delete pCalibro;  // DO NOT move this line

  // Set calibration data
  {
    MINT32 err = 0;  // 0: no error. other value: error.
    err = __pStereoDrv->StereoKernelFeatureCtrl(
            STEREO_KERNEL_FEATURE_LOAD_NVRAM,
            reinterpret_cast<void*>(stereoNvRamData.StereoData), NULL);
    if (err) {
      MY_LOGE("LOAD_NVRAM failed, err %d", err);
      return;
    }
  }
  MY_LOGI("GeoData:%p StereoData:%p CaliOffset:%u CaliAddr:%p ConvAddr:%p",
           static_cast<void*>(__nvramGeoData), &stereoNvRamData,
           calibrationOffset, calibrationAddr, __convAddr);

  return;
}

void N3D_HAL_KERNEL::__saveNvRam() {
  if (__nvramGeoData == nullptr) {
    return;
  }

  AutoProfileUtil profile(NSCam::Utils::ULog::MOD_VSDOF_HAL, LOG_TAG,
                          "Save NvRam");
  // write learning data back to cache buffer
  __updateNvRam();
  // write convergence data back to cache buffer
  auto _p = std::memcpy(__convAddr, __convergenceData, __CONV_SIZE);
  // write cache buffer back to NvRam buffer
  if (!static_cast<StereoNvRamProviderImp*>(__pRawNvRam)
        ->_writeNvRamBuffer(CAMERA_NVRAM_DATA_GEOMETRY,
                            __sensorDevIndex[0])) {
    MY_LOGE("writeNvRamBuffer Failed");
  }
  return;
}

void N3D_HAL_KERNEL::__updateNvRam() {
  if (__nvramGeoData == nullptr) {
    return;
  }

  AutoProfileUtil profile(NSCam::Utils::ULog::MOD_VSDOF_HAL, LOG_TAG,
                          "Update NvRam");
  MINT32 err = 0;  // 0: no error. other value: error.
  err = __pStereoDrv->StereoKernelFeatureCtrl(
          STEREO_KERNEL_FEATURE_SAVE_NVRAM,
          reinterpret_cast<void*>(__nvramGeoData->StereoNvramData.StereoData),
          NULL);
  if (err) {
    MY_LOGE("SAVE_NVRAM Failed, error %d", err);
  }
  return;
}

void N3D_HAL_KERNEL::__setFeFmParams(const N3D_HAL_IN_PARAM_LEARNING& data) {
  // Prepare buffer
  FEFM_RING_BUFFER_T& ringBuffer = __fefmRingBufInfo[__fefmRingBufferIndex];
  ringBuffer.setHWFEFMData(data);
  ++__fefmRingBufferIndex;
  if (__fefmRingBufferIndex >= MAX_FEFM_RING_BUFFER_SIZE) {
    __fefmRingBufferIndex = 0;
  }

  for (size_t i = 0; i < MAX_GEO_LEVEL; ++i) {
    __algoProcInfo.addr_me[i] =
        reinterpret_cast<MUINT16*>(ringBuffer.feMain1[i].addr);
    __algoProcInfo.addr_ae[i] =
        reinterpret_cast<MUINT16*>(ringBuffer.feMain2[i].addr);
    __algoProcInfo.addr_lr[i] =
        reinterpret_cast<MUINT16*>(ringBuffer.fmLR[i].addr);
    __algoProcInfo.addr_rl[i] =
        reinterpret_cast<MUINT16*>(ringBuffer.fmRL[i].addr);
  }
  return;
}

void N3D_HAL_KERNEL::__notifyLearnResult(
    const STEREO_KERNEL_RESULT_STRUCT& resultInfo) {
  if (!resultInfo.n3dToSat_dataParams.validity) {
    return;
  }
  const auto& toSat = resultInfo.n3dToSat_dataParams;
  N3D_INFO_TO_SAT data;
  {
    data._source              = toSat.sensorID_Source;
    data._target              = toSat.sensorID_Target;
    data._isValid             = toSat.validity;
    data._isLearningCompleted = toSat.is_learning_completed;

    const auto& image         = toSat.image_alignment_params;
    data._frameNo             = image.frame_number;
    data._requestNo           = image.request_number;
    data._homographyType      = image.homography_type;
    data._disparitySampleSize = image.num_disparity_samples;

    auto _ret = std::memcpy(data._homographyList,
                            image.homography_ForRowMajorVectors,
                            sizeof(data._homographyList));
    _ret      = std::memcpy(data._disparityDirection,
                            image.disparity_direction_XY,
                            sizeof(data._disparityDirection));
    _ret      = std::memcpy(data._disparitySamples,
                            image.disparity_samples,
                            sizeof(data._disparitySamples));
  }
  if (!static_cast<StereoNvRamProviderImp*>(__pRawNvRam)
        ->setLearnInfo(data._frameNo, data)) {
    MY_LOGE("Update learning data failed, frame %d", data._frameNo);
  }
}

};  // namespace StereoHAL
