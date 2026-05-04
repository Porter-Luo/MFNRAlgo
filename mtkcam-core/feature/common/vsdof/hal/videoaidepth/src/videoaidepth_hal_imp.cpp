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
#define LOG_TAG "VIDEO_AIDEPTH_HAL"

#include "internal/videoaidepth_hal_imp.h"

#include <fstream>
#include <iomanip>
#include <memory>
#include <string>

#include "mtkcam-core/feature/vsdof/providers/tuning_provider/stereo_tuning_provider.h"
#include "mtkcam-core/feature/vsdof/utils/ProfileUtil.h"
#include "mtkcam-interfaces/feature/stereo/hal/stereo_common.h"
#include "mtkcam-interfaces/feature/stereo/hal/stereo_setting_provider.h"
#include "mtkcam-interfaces/feature/stereo/hal/stereo_size_provider.h"
#include "mtkcam-interfaces/utils/std/ULog.h"
#include "internal/common/stereo_dp_util.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_VSDOF_HAL);

// vendor.STEREO.log.hal.aidepth [0: disable] [1: enable]
#define LOG_PERPERTY PROPERTY_ENABLE_LOG ".hal.videoaidepth"

#define VIDEO_AIDEPTH_HAL_DEBUG

#ifdef VIDEO_AIDEPTH_HAL_DEBUG  // Enable debug log.

#if defined(__func__)
#undef __func__
#endif
#define __func__ __FUNCTION__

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

#endif  // VIDEO_AIDEPTH_HAL_DEBUG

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
#define FAST_LOGD(fmt, arg...) __fastLogger.FastLogD(fmt, ##arg)
#define FAST_LOGI(fmt, arg...) __fastLogger.FastLogI(fmt, ##arg)
#else
#define FAST_LOGD(fmt, arg...) \
  __fastLogger.FastLogD("[%s]" fmt, __func__, ##arg)
#define FAST_LOGI(fmt, arg...) \
  __fastLogger.FastLogI("[%s]" fmt, __func__, ##arg)
#endif
#define FAST_LOGW(fmt, arg...) \
  __fastLogger.FastLogW("[%s] WRN(%5d):" fmt, __func__, __LINE__, ##arg)
#define FAST_LOGE(fmt, arg...)                                         \
  __fastLogger.FastLogE("[%s] %s ERROR(%5d):" fmt, __func__, __FILE__, \
                        __LINE__, ##arg)

#define FAST_LOG_PRINT __fastLogger.print

inline bool checkImageBuffer(mcam::IImageBuffer* image,
                             const char* bufferName,
                             int planeCountToCheck = 1) {
  if (image == nullptr) {
    MY_LOGE("%s is NULL", bufferName);
    return false;
  }

  if (planeCountToCheck > 0) {
    for (size_t p = 0; p < planeCountToCheck; ++p) {
      if (image->getBufVA(p) == 0) {
        MY_LOGE("%s, plane %zu is NULL", bufferName, p);
        return false;
      }
    }
  } else {
    if (image->getImageBufferHeap() == nullptr ||
        image->getImageBufferHeap()->getHWBuffer() == nullptr) {
      MY_LOGE("%s, getHWBuffer is NULL", bufferName);
      return false;
    }
  }

  return true;
}

namespace StereoHAL {

VIDEO_AIDEPTH_HAL* VIDEO_AIDEPTH_HAL::createInstance(
    VIDEO_AIDEPTH_HAL_INIT_PARAMS param) {
  return new VIDEO_AIDEPTH_HAL_IMP(param);
}

VIDEO_AIDEPTH_HAL_IMP::VIDEO_AIDEPTH_HAL_IMP(
    VIDEO_AIDEPTH_HAL_INIT_PARAMS param)
    : LOG_ENABLED(StereoSettingProvider::isLogEnabled(LOG_PERPERTY)),
      __fastLogger(NSCam::Utils::ULog::MOD_VSDOF_HAL, LOG_TAG, LOG_PERPERTY),
      __isMEEnabled(false) {
  ::memset(&__initInfo, 0, sizeof(__initInfo));
  ::memset(&__tuningInfo, 0, sizeof(__tuningInfo));
  ::memset(&__inputBufferInfo, 0, sizeof(__inputBufferInfo));
  ::memset(&__outputBufferInfo, 0, sizeof(__outputBufferInfo));

  // Create AIDepth instance
  {
    AutoProfileUtil profile(NSCam::Utils::ULog::MOD_VSDOF_HAL, LOG_TAG,
                            "Create MTKVideoAIDepth");
    __pAIDepth = MTKVideoAIDepth::createInstance();
    if (nullptr == __pAIDepth) {
      MY_LOGE("Cannot create instance of VideoAIDepth");
      return;
    }
  }

  __fastLogger.setSingleLineMode(SINGLE_LINE_LOG);

  __mainCamPos = StereoSettingProvider::getSensorRelativePosition();
  __eScenario = StereoSettingProvider::getStereoScenario();
  const auto pSizeProvider = IStereoSizeProvider::getInstance();

  __inputArea = pSizeProvider->getBufferSize(E_MV_Y, __eScenario);
  __inputDepthArea = pSizeProvider->getBufferSize(E_NOC, __eScenario);
  __imgSize = __inputArea.contentSize();

  __init();

  MY_LOGI("ctor, this:%p", this);
}

VIDEO_AIDEPTH_HAL_IMP::~VIDEO_AIDEPTH_HAL_IMP() {
  if (__pAIDepth) {
    AutoProfileUtil profile(NSCam::Utils::ULog::MOD_VSDOF_HAL, LOG_TAG,
                            "Delete MTKVideoAIDepth");
    __pAIDepth->destroyInstance(__pAIDepth);
    __pAIDepth = nullptr;
  }

  for (auto& image : __workingBuffers) {
    if (nullptr != image.get()) {
      StereoDpUtil::freeImageBuffer(LOG_TAG, image);
    }
  }
  __workingBuffers.clear();

  MY_LOGI("dtor, this:%p", this);
}

bool VIDEO_AIDEPTH_HAL_IMP::VideoAIDepthHALRun(
    const VIDEO_AIDEPTH_HAL_PARAMS& param,
    VIDEO_AIDEPTH_HAL_OUTPUT& output) {
  AutoProfileUtil profile(NSCam::Utils::ULog::MOD_VSDOF_HAL, LOG_TAG,
                          "VideoAIDepthHALRun");
  __dumpHint = param.dumpHint;
  ::memset(&__inputBufferInfo, 0, sizeof(__inputBufferInfo));
  ::memset(&__outputBufferInfo, 0, sizeof(__outputBufferInfo));

  return __runAIDepth(param, output);
}

void VIDEO_AIDEPTH_HAL_IMP::__init() {
  // Init AIDepth
  {
    __initInfo.imgWidth = __imgSize.w;
    __initInfo.imgHeight = __imgSize.h;
    __initInfo.flip = __mainCamPos;
    __initInfo.mode = __isMEEnabled ? VIDEOAIDEPTH_MODE_ME
                                    : VIDEOAIDEPTH_MODE_SPATIAL;

    // shift offset
    TUNING_PAIR_LIST_T tuningList;
    uint32_t coreNumber = 0;
    StereoTuningProvider::getVideoAIDepthTuningInfo(coreNumber, tuningList);
    for (auto& param : tuningList) {
      if (param.first == "videoaidepth.shiftOffset") {
        __initInfo.shiftOffset = param.second;
      }
    }

    // confidence enabled
    VideoAIDepthCustomParam param = {
      .key = "conf_en",
      .value = 1
    };
    __tuningInfo.emplace_back(param);

    // set tuning into custom params
    __initInfo.numOfParam = __tuningInfo.size();
    __initInfo.customParams = &__tuningInfo[0];

    // log init data
    __logInitData();

    AutoProfileUtil profile(NSCam::Utils::ULog::MOD_VSDOF_HAL, LOG_TAG,
                            "VideoAIDepth Init");
    __pAIDepth->VideoAIDepthInit(&__initInfo);
  }

  // Create working buffer
  {
    for (auto& image : __workingBuffers) {
      if (nullptr != image.get()) {
        StereoDpUtil::freeImageBuffer(LOG_TAG, image);
      }
    }
    __workingBuffers.clear();
    if (S_VIDEOAIDEPTH_OK == __pAIDepth->VideoAIDepthFeatureCtrl(
                               VIDEOAIDEPTH_FEATURE_CTRL_GET_WORKBUF_SIZE,
                               &__workingBufferInfo)) {
      for (size_t i = 0; i < VIDEOAIDEPTH_WRKBUF_NUM; ++i) {
        auto& bufferSetting = __workingBufferInfo.buf[i];
        // if not ME mode, buffer count will decrease 1
        if (bufferSetting.size == 0) {
          continue;
        }
        std::string bufName = std::string("VAI_HAL_") +
                              std::to_string(i) +
                              std::string("_WORKING_BUFFER");
        std::shared_ptr<mcam::IImageBuffer> image =
            StereoDpUtil::allocImageBuffer(
                LOG_TAG, bufName.c_str(), NSCam::eImgFmt_Y8,
                NSCam::MSize(bufferSetting.size, 1));
        if (image.get()) {
          bufferSetting.fd = image->getPlaneFD(0);
          bufferSetting.va = reinterpret_cast<void*>(image->getBufVA(0));
          __workingBuffers.push_back(image);
          MY_LOGI("[VAIDEPTH_HAL][%zu] Alloc %u bytes for working buffer, "
                  "FD %d, addr %p",
                  i, bufferSetting.size, bufferSetting.fd, bufferSetting.va);
        } else {
          MY_LOGE("Cannot alloc working buffer of size %u",
                   bufferSetting.size);
        }
      }
      if (S_VIDEOAIDEPTH_OK != __pAIDepth->VideoAIDepthFeatureCtrl(
                                 VIDEOAIDEPTH_FEATURE_CTRL_SET_WORKBUF_ADDR,
                                 &__workingBufferInfo)) {
        MY_LOGE("Fail to set working buffer");
      }
    }
  }
}

bool VIDEO_AIDEPTH_HAL_IMP::__runAIDepth(const VIDEO_AIDEPTH_HAL_PARAMS& param,
                                         VIDEO_AIDEPTH_HAL_OUTPUT& output) {
  // Run AIDepth
  bool ret = true;
  {
    AutoProfileUtil profile(NSCam::Utils::ULog::MOD_VSDOF_HAL, LOG_TAG,
                            "Run Video AIDepth Main");
    // Check buffer
    if (!checkImageBuffer(param.imageMain1, "InImgMain1") ||
        !checkImageBuffer(param.imageMain2, "InImgMain2") ||
        !checkImageBuffer(param.disparityMap, "InDisparityMap") ||
        !checkImageBuffer(param.confidenceMap, "InConfidenceMap") ||
        !checkImageBuffer(output.depthMap, "OutDepthMap") ||
        !checkImageBuffer(output.confidenceMap, "OutConfidenceMap")) {
      return false;
    }
    if (!param.noPreBuffer && (
        !checkImageBuffer(param.preImageMain1, "InPreImgMain1") ||
        !checkImageBuffer(param.preDepthMap, "InPreDepthMap"))) {
      return false;
    }
    // Check size
    if (param.imageMain1->getImgSize().w != __inputArea.size.w ||
        param.imageMain1->getImgSize().h != __inputArea.size.h) {
      MY_LOGE("Size mismatch: expect %dx%d, input %dx%d",
              __inputArea.size.w, __inputArea.size.h,
              param.imageMain1->getImgSize().w,
              param.imageMain1->getImgSize().h);
      return false;
    }

    auto SetInImage = [&](const VIDEOAIDEPTH_INPUT_EUNM id,
                          mcam::IImageBuffer* const img) {
      __inputBufferInfo.buf[id].width = __imgSize.w;  // image content size
      __inputBufferInfo.buf[id].height = __imgSize.h;
      __inputBufferInfo.buf[id].stride = img->getBufStridesInPixel(0);
      __inputBufferInfo.buf[id].va = reinterpret_cast<void*>(img->getBufVA(0));
      __inputBufferInfo.buf[id].imgFmt =
        img->getImgFormat() == NSCam::eImgFmt_NV12 ? VIDEOAIDEPTH_IMG_FMT_NV12
                                                   : VIDEOAIDEPTH_IMG_FMT_Y;
    };

    auto SetOutImage = [&](const VIDEOAIDEPTH_OUTPUT_EUNM id,
                           mcam::IImageBuffer* const img) {
      __outputBufferInfo.buf[id].width = img->getImgSize().w;
      __outputBufferInfo.buf[id].height = img->getImgSize().h;
      __outputBufferInfo.buf[id].stride = img->getBufStridesInPixel(0);
      __outputBufferInfo.buf[id].va = reinterpret_cast<void*>(img->getBufVA(0));
      __outputBufferInfo.buf[id].imgFmt =
        img->getImgFormat() == NSCam::eImgFmt_NV12 ? VIDEOAIDEPTH_IMG_FMT_NV12
                                                   : VIDEOAIDEPTH_IMG_FMT_Y;
    };

    // Set meta data
    {
      __inputBufferInfo.isoValue = param.iso;
      __inputBufferInfo.exposureTime = param.exposureTime;
      __inputBufferInfo.isFirst = param.noPreBuffer;
    }
    // Set input image
    {
      SetInImage(VIDEOAIDEPTH_INPUT_MAIN, param.imageMain1);
      SetInImage(VIDEOAIDEPTH_INPUT_SUB, param.imageMain2);
      SetInImage(VIDEOAIDEPTH_INPUT_NOC, param.disparityMap);
      SetInImage(VIDEOAIDEPTH_INPUT_CFM, param.confidenceMap);
      if (!param.noPreBuffer) {
        SetInImage(VIDEOAIDEPTH_INPUT_PRE_MAIN, param.preImageMain1);
        SetInImage(VIDEOAIDEPTH_INPUT_PRE_DEPTH, param.preDepthMap);
      }
    }
    // Set output image
    {
      SetOutImage(VIDEOAIDEPTH_OUTPUT_DEPTH, output.depthMap);
      SetOutImage(VIDEOAIDEPTH_OUTPUT_CFM, output.confidenceMap);
    }

    __logMainData();

    if (S_VIDEOAIDEPTH_OK !=
        __pAIDepth->VideoAIDepthMain(&__inputBufferInfo, &__outputBufferInfo)) {
      ret = false;
      MY_LOGE("VideoAIDepthMain Failed!!!");
    }
  }
  return true;
}

void VIDEO_AIDEPTH_HAL_IMP::__logInitData() {
  if (!LOG_ENABLED) {
    return;
  }

  FAST_LOGD("========= AIDepth Init Info =========");
  FAST_LOGD("[InitInfo.mode]                   %d", __initInfo.mode);
  FAST_LOGD("[InitInfo.imgWidth]               %d", __initInfo.imgWidth);
  FAST_LOGD("[InitInfo.imgHeight]              %d", __initInfo.imgHeight);
  FAST_LOGD("[InitInfo.flip]                   %d", __initInfo.flip);
  FAST_LOGD("[InitInfo.shiftOffset]            %d", __initInfo.shiftOffset);
  FAST_LOGD("[InitInfo.numOfParam]             %d", __initInfo.numOfParam);
  for (size_t i = 0; i < __initInfo.numOfParam; i++) {
    FAST_LOGD("[TuningInfo.params][% 2d]          %s: %d", i,
              __initInfo.customParams[i].key.c_str(),
              __initInfo.customParams[i].value);
  }
  FAST_LOG_PRINT();
}

void VIDEO_AIDEPTH_HAL_IMP::__logMainData() {
  if (!LOG_ENABLED) {
    return;
  }

  FAST_LOGD("======== Video AIDepth Param Info ========");
  FAST_LOGD("[isoValue]                 %d", __inputBufferInfo.isoValue);
  FAST_LOGD("[exposureTime]             %d", __inputBufferInfo.exposureTime);
  FAST_LOGD("[isFirst]                  %d", __inputBufferInfo.isFirst);

  auto LogInImage = [&](const VIDEOAIDEPTH_INPUT_EUNM id) {
// For printing
#ifdef __func__
#undef __func__
#endif
#define __func__ "__logMainData"
    if (__inputBufferInfo.buf[id].va != NULL) {
      FAST_LOGD("[Input][%d][Size]        %ux%u", id,
                __inputBufferInfo.buf[id].width,
                __inputBufferInfo.buf[id].height);
      FAST_LOGD("[Input][%d][Stride]      %u", id,
                __inputBufferInfo.buf[id].stride);
      FAST_LOGD("[Input][%d][ImgFmt]      %u", id,
                __inputBufferInfo.buf[id].imgFmt);
      FAST_LOGD("[Input][%d][VA]          %u", id,
                __inputBufferInfo.buf[id].va);
    }
#undef __func__
  };

  auto LogOutImage = [&](const VIDEOAIDEPTH_OUTPUT_EUNM id) {
// For printing
#ifdef __func__
#undef __func__
#endif
#define __func__ "__logMainData"
    if (__outputBufferInfo.buf[id].va != NULL) {
      FAST_LOGD("[Output][%d][Size]       %ux%u", id,
                __outputBufferInfo.buf[id].width,
                __outputBufferInfo.buf[id].height);
      FAST_LOGD("[Output][%d][Stride]     %u", id,
                __outputBufferInfo.buf[id].stride);
      FAST_LOGD("[Output][%d][ImgFmt]     %u", id,
                __outputBufferInfo.buf[id].imgFmt);
      FAST_LOGD("[Output][%d][VA]         %u", id,
                __outputBufferInfo.buf[id].va);
    }
#undef __func__
  };

  FAST_LOGD("======== Video AIDepth Img Info ==========");
  LogInImage(VIDEOAIDEPTH_INPUT_MAIN);
  LogInImage(VIDEOAIDEPTH_INPUT_SUB);
  LogInImage(VIDEOAIDEPTH_INPUT_NOC);
  LogInImage(VIDEOAIDEPTH_INPUT_CFM);
  LogInImage(VIDEOAIDEPTH_INPUT_PRE_MAIN);
  LogInImage(VIDEOAIDEPTH_INPUT_PRE_DEPTH);

  LogOutImage(VIDEOAIDEPTH_OUTPUT_DEPTH);
  LogOutImage(VIDEOAIDEPTH_OUTPUT_CFM);

  FAST_LOG_PRINT();
}

}  // namespace StereoHAL
