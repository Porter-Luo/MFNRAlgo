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
#ifndef FEATURE_COMMON_VSDOF_HAL_GF_INCLUDE_INTERNAL_GF_HAL_IMP_H_
#define FEATURE_COMMON_VSDOF_HAL_GF_INCLUDE_INTERNAL_GF_HAL_IMP_H_

#ifdef LOG_TAG
#undef LOG_TAG
#endif
#define LOG_TAG "GF_HAL"

#include <libgf/MTKGF.h>
#include <libdvgf/MTKDVGF.h>

#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

#include "mtkcam-core/feature/vsdof/hal/gf_hal.h"
#include "mtkcam-core/feature/vsdof/hal/n3d_hal.h"
#include "mtkcam-core/feature/vsdof/utils/ProfileUtil.h"
#include "mtkcam-interfaces/aaahal/aaa_hal_ctrl/IHal3AAssist.h"
#include "mtkcam-interfaces/utils/odt/IOnDeviceTuning.h"
#include "mtkcam-interfaces/feature/stereo/hal/FastLogger.h"
#include "mtkcam-interfaces/feature/stereo/hal/stereo_aaa_info_provider.h"
#include "mtkcam-interfaces/feature/stereo/hal/stereo_fd_info_provider.h"
#include "mtkcam-interfaces/feature/stereo/hal/stereo_ot_info_provider.h"
#include "mtkcam-interfaces/feature/stereo/hal/stereo_common.h"
#include "mtkcam-interfaces/feature/stereo/hal/stereo_setting_provider.h"
#include "mtkcam-interfaces/feature/stereo/hal/stereo_size_provider.h"
#include "mtkcam-interfaces/utils/std/Log.h"
#include "tuning_mapping/cam_idx_struct_ext.h"

namespace StereoHAL {

// NOTICE: property has 31 characters limitation
// debug.STEREO.log.hal.gf [0: disable] [1: enable]
#define LOG_PERPERTY PROPERTY_ENABLE_LOG ".hal.gf"

class IStereoNvRamProvider;

class GF_HAL_COMMON {
 public:
  GF_HAL_COMMON();
  virtual ~GF_HAL_COMMON();

  void init(const GF_HAL_INIT_DATA& inData, FastLogger* const logger);

  void setParam(const GF_HAL_IN_DATA_COMMON& inData);

  template<typename T>
  void setParam(const T& inData) {
    setParam(static_cast<GF_HAL_IN_DATA_COMMON&>(
      const_cast<T&>(inData)));
  }

 protected:
  // Log
  virtual void _logInitInfo() = 0;
  virtual void _logProcInfo(const char* prefix) = 0;
  virtual void _logResultInfo() = 0;
  virtual void _logBufferInfo(const GFBufferInfo& buf,
                              const size_t index,
                              const char* prefix);
  virtual void _logBufferInfo(const DVGFBufferInfo& buf,
                              const size_t index,
                              const char* prefix);

  // Dump
  virtual void _dumpResultInfo() = 0;
  virtual void _dumpWorkingBuffer();

  virtual void nddDump(NSCam::TuningUtils::eModule module, void* buffer,
                       size_t size) {
    NSCam::TuningUtils::INdd* pNdd = NSCam::TuningUtils::INdd::getInstance();
    if (_pHalMeta && pNdd && pNdd->is_enable_ndd()) {
      NSCam::TuningUtils::NddData data;
      NSCam::TuningUtils::eCategory category =
          NSCam::TuningUtils::eCategory::kSTREAMING;
      pNdd->query_ndd_info(*_pHalMeta, category, data);
      data.stage = NSIspTuning::EStage_GFAF;
      data.sensorId = static_cast<NSCam::TuningUtils::eSensorId>(_sensorIndex);
      NDD_DUMP(NSCam::TuningUtils::eCategory::kSTREAMING, module, data, buffer,
               size);
    }
  }

  virtual void nddDump(NSCam::TuningUtils::eModule module, std::string str) {
    nddDump(module, reinterpret_cast<void*>(const_cast<char*>(str.c_str())),
            str.size());
  }

 protected:
  const bool LOG_ENABLED;
  const bool _DUMP_DUAL_NDD;
  // ===== Init data =====
  ENUM_STEREO_SCENARIO _eScenario = eSTEREO_SCENARIO_PREVIEW;
  NSCam::MSize DMBG_SIZE;
  StereoArea _depthInputArea;

  // ===== Per frame data =====
  int _frameNumber = 0;
  size_t _requestNumber = 0;
  NSCam::TuningUtils::FILE_DUMP_NAMING_HINT* _dumpHint = NULL;
  NSCam::IMetadata *_pHalMeta = nullptr;

  // ===== Common part =====
  int32_t _sensorIndex = -1;
  const int32_t _main1SensorScenario;
  bool _isAFSupported = false;
  const int _moduleRot;

  float _previewCropRatio = 1.0f;
  float _basePreviewCropRatio = 1.0f;
  float _MIN_P1_CROP_RATIO = 1.0f;

  std::shared_ptr<mtk::hal3a::IHal3AAssist> _p3AAssist;
  std::shared_ptr<mcam::IImageBuffer> _workingBuffer;

  // ===== Log & Dump =====
  FastLogger* _fastLogger = nullptr;

  // Algo part
  MTKGF* _pGfDrv = nullptr;
  GFInitInfo _initInfo;
  GFProcInfo _procInfo;
  GFResultInfo _resultInfo;
  DVGFParams* _pDVGFParam = nullptr;
};  // GF_HAL_COMMON

class GF1_HAL : public GF_HAL_COMMON {
 public:
  GF1_HAL();
  virtual ~GF1_HAL();

  void init(const GF_HAL_INIT_DATA& inData, FastLogger* const logger);

  bool GF1Run(const GF1_IN_DATA& inData, GF1_OUT_DATA& outData);

 protected:
  // Log
  void _logInitInfo() override;
  void _logProcInfo(const char* prefix) override;
  void _logResultInfo() override;

  // Dump
  void _dumpResultInfo() override;

 private:
  struct CoordTransformParam {
    float scaleW = 1.0f;
    float scaleH = 1.0f;
    int offsetX = 0;
    int offsetY = 0;

    CoordTransformParam() {}

    CoordTransformParam(float w, float h, int x, int y) {
      scaleW = w;
      scaleH = h;
      offsetX = x;
      offsetY = y;
    }

    CoordTransformParam(float w, float h, NSCam::MPoint offset) {
      scaleW = w;
      scaleH = h;
      offsetX = offset.x;
      offsetY = offset.y;
    }

    CoordTransformParam(NSCam::MSize srcSize,
                        NSCam::MPoint offset,
                        NSCam::MSize dstSize) {
      scaleW = static_cast<float>(dstSize.w) / srcSize.w;
      scaleH = static_cast<float>(dstSize.h) / srcSize.h;
      offsetX = offset.x;
      offsetY = offset.y;
    }

    CoordTransformParam(const NSCam::MRect& srcRect, NSCam::MSize dstSize) {
      scaleW = static_cast<float>(dstSize.w) / srcRect.s.w;
      scaleH = static_cast<float>(dstSize.h) / srcRect.s.h;
      offsetX = srcRect.p.x;
      offsetY = srcRect.p.y;
    }
  };

  void __setGFParams(const GF1_IN_DATA& inData, GF1_OUT_DATA& outData);
  void __runGF(GF1_OUT_DATA& outData);

  void __initAFWinTransform();
  void __initFDDomainTransform();

  bool __validateAFPoint(NSCam::MPoint& ptAF);

  NSCam::MPoint __AFToGFPoint(const NSCam::MPoint& ptAF);
  void __OTToGFPoint(const int& inX, const int& inY,
                     int& outX, int& outY);

  NSCam::MPoint __GFToAFPoint(const GFCoord& ptGF);
  NSCam::MPoint __GFToOTPoint(const GFCoord& ptGF);

  NSCam::MRect __getAFRect(const AF_INFO_TO_VSDOF* afInfo);
  NSCam::MPoint __getTouchPoint(NSCam::MPoint ptIn);
  void __updateDACInfo(const AF_INFO_TO_VSDOF* afInfo, GFDacInfo& dacInfo);

  void __facesToFDinfo(const MtkCameraFaceMetadata* const fd,
                       GFFdInfo& fdInfo, size_t fdIndex);
  void __facePointToGFPoint(int inX, int inY, int& outX, int& outY);

  CoordTransformParam& __getFDTransformParam(float main1RoomRatio);
  CoordTransformParam& __getAFTransformParam(float main1RoomRatio);
  CoordTransformParam& __getOTTransformParam(float main1RoomRatio);

  void __updateZoomParam(float zoomRatio, GFProcInfo& procInfo);

  bool __loadConvergence();

 private:
  std::shared_ptr<N3D_HAL> __n3d;
  std::shared_ptr<IStereoNvRamProvider> __pNvRamMgr;
  std::shared_ptr<IStereo3AInfoProvider> __p3aInfoProvider;
  std::shared_ptr<IStereoFDInfoProvider> __pFDInfoProvider;
  std::shared_ptr<IStereoOTInfoProvider> __pOTInfoProvider;

  const uint32_t __GF_MAX_FD_COUNT =
      sizeof(_procInfo.face) / sizeof(_procInfo.face[0]);

  // TODO(MTK): should add this member in GFProcInfo to prevent
  //            from dangerous operation of (MUINT32* pdLable)
  size_t __pdLabel_Size = 0;

  bool __hasFace = false;

  size_t __histogramOffset = 0;

  // Domain transform
  std::unordered_map<float, CoordTransformParam> __fdTransformMap;
  std::unordered_map<float, CoordTransformParam> __afTransformMap;
  std::unordered_map<float, CoordTransformParam> __otTransformMap;

  NSCam::MPoint __lastTouchPoint = NSCam::MPoint(-1, -1);  // For FF
};                                           // GF1_HAL

class GF2_HAL : public GF_HAL_COMMON {
 public:
  GF2_HAL();
  virtual ~GF2_HAL();

  void init(const GF_HAL_INIT_DATA& inData, FastLogger* const logger);

  bool GF2Run(const GF2_IN_DATA& inData, GF2_OUT_DATA& outData);

 protected:
  // Log
  void _logInitInfo() override;
  void _logProcInfo(const char* prefix) override;
  void _logResultInfo() override;

  // Dump
  void _dumpResultInfo() override;

 private:
  void __setGFParams(const GF2_IN_DATA& gf2Param, GF2_OUT_DATA& gf2Output);
  void __runGF();

 private:
  DVGFParams* __pDVGFParam = nullptr;

  bool __bOutputDepthmap = false;
  std::vector<uint32_t> __ringBufCountList;
};  // GF2_HAL

class GF2_DPP_HAL final : public GF_HAL_COMMON {  // DepthPostProcess
 public:
  GF2_DPP_HAL();
  virtual ~GF2_DPP_HAL();

  void init(const GF_HAL_INIT_DATA& inData, FastLogger* const logger);

  bool GF2PreProcRun(const GF2_PRE_PROC_IN_DATA& inData,
                     GF2_PRE_PROC_OUT_DATA& outData);

  bool GF2PostProcRun(const GF2_POST_PROC_IN_DATA& inData,
                      GF2_POST_PROC_OUT_DATA& outData);

 protected:
  // Log
  void _logInitInfo() override;
  void _logProcInfo(const char* prefix) override;
  void _logResultInfo() override;

  // Dump
  void _dumpResultInfo() override;

 private:
  MTKDVGF* __pDvGfDrv = nullptr;
  DVGFInitInfo __initInfo;
  DVGFPreprocessInfo __preprocInfo;
  DVGFPostprocessInfo __postprocInfo;
};  // GF2_DPP_HAL

class GF_HAL_IMP : public GF_HAL {
 public:
  explicit GF_HAL_IMP(const ENUM_GF_STAGE& stage);
  virtual ~GF_HAL_IMP();

  void init(const GF_HAL_INIT_DATA& initData) override;

  bool GF1Run(const GF1_IN_DATA& inData, GF1_OUT_DATA& outData) override;

  bool GF2PreProcRun(const GF2_PRE_PROC_IN_DATA& inData,
                     GF2_PRE_PROC_OUT_DATA& outData) override;

  bool GF2Run(const GF2_IN_DATA& inData, GF2_OUT_DATA& outData) override;

  bool GF2PostProcRun(const GF2_POST_PROC_IN_DATA& inData,
                      GF2_POST_PROC_OUT_DATA& outData);

  bool GFHALRun(const GF_HAL_IN_DATA &inData,
                GF_HAL_OUT_DATA &outData) override;

 private:
  FastLogger __fastLogger;

  std::shared_ptr<GF1_HAL> __pGF1;
  std::shared_ptr<GF2_HAL> __pGF2;
  std::shared_ptr<GF2_DPP_HAL> __pGF2_DPP;

  // For legacy GFHALRun
  std::shared_ptr<mcam::IImageBuffer> __gf1Output = nullptr;
  GF2_IN_DATA __gf2Input;
};

}  // namespace StereoHAL

#if defined(__func__)
#undef __func__
#endif
#define __func__ __FUNCTION__

#define GF_HAL_DEBUG
#ifdef GF_HAL_DEBUG  // Enable debug log.
#define MY_LOGD(fmt, arg...) CAM_ULOGMD("[%s]" fmt, __func__, ##arg)
#define MY_LOGI(fmt, arg...) CAM_ULOGMI("[%s]" fmt, __func__, ##arg)
#define MY_LOGW(fmt, arg...) \
  CAM_ULOGMW("[%s] WRN(%5d):" fmt, __func__, __LINE__, ##arg)
#define MY_LOGE(fmt, arg...) \
  CAM_ULOGME("[%s] %s ERROR(%5d):" fmt, __func__, __FILE__, __LINE__, ##arg)
#else  // Disable debug log.
#define MY_LOGD(a, ...)
#define MY_LOGI(a, ...)
#define MY_LOGW(a, ...)
#define MY_LOGE(a, ...)
#endif  // GF_HAL_DEBUG

#define MY_LOGV_IF(cond, arg...) \
  if (cond) {                    \
    MY_LOGV(arg);                \
  }
#define MY_LOGD_IF(cond, arg...) \
  if (cond) {                    \
    MY_LOGD(arg);                \
  }
#define MY_LOGI_IF(cond, arg...) \
  if (cond) {                    \
    MY_LOGI(arg);                \
  }
#define MY_LOGW_IF(cond, arg...) \
  if (cond) {                    \
    MY_LOGW(arg);                \
  }
#define MY_LOGE_IF(cond, arg...) \
  if (cond) {                    \
    MY_LOGE(arg);                \
  }

#define SINGLE_LINE_LOG 0
#if (1 == SINGLE_LINE_LOG)
#define FAST_LOGD(fmt, arg...) _fastLogger->FastLogD(fmt, ##arg)
#define FAST_LOGI(fmt, arg...) _fastLogger->FastLogI(fmt, ##arg)
#else
#define FAST_LOGD(fmt, arg...) \
  _fastLogger->FastLogD("[%s]" fmt, __func__, ##arg)
#define FAST_LOGI(fmt, arg...) \
  _fastLogger->FastLogI("[%s]" fmt, __func__, ##arg)
#endif
#define FAST_LOGW(fmt, arg...) \
  _fastLogger->FastLogW("[%s] WRN(%5d):" fmt, __func__, __LINE__, ##arg)
#define FAST_LOGE(fmt, arg...)                                         \
  _fastLogger->FastLogE("[%s] %s ERROR(%5d):" fmt, __func__, __FILE__, \
                        __LINE__, ##arg)

#define FAST_LOG_PRINT _fastLogger->print()

#endif  // FEATURE_COMMON_VSDOF_HAL_GF_INCLUDE_INTERNAL_GF_HAL_IMP_H_
