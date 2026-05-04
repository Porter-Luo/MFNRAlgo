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

#include "mtkcam-core/feature/vsdof/utils/ProfileUtil.h"
#include "mtkcam-interfaces/feature/stereo/hal/stereo_aaa_info_provider.h"
#include "mtkcam-interfaces/utils/std/ULog.h"
#include "internal/common/stereo_dp_util.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_VSDOF_HAL);

#define MY_LOGI(fmt, arg...) CAM_ULOGMI("[%s]" fmt, __FUNCTION__, ##arg)
#define MY_LOGE(fmt, arg...) \
  CAM_ULOGME("[%s] %s ERROR(%5d):" fmt, __FUNCTION__, __FILE__, __LINE__, ##arg)

namespace StereoHAL {

void N3D_HAL_KERNEL::__initIioInfo(uint32_t& bufferCount,
                                   STEREO_KERNEL_IMG_IO_STRUCT& main,
                                   STEREO_KERNEL_IMG_IO_STRUCT& auxi,
                                   IStereoSizeProvider* const pSize) {
  if (__eMode != ENUM_N3D_MODE::E_WARPING &&
      __eMode != ENUM_N3D_MODE::E_DEFAULT) {
    return;
  }

  bufferCount = __warpMapAuxiBufCount;

  StereoArea areaRectInM = pSize->getBufferSize(
      E_RECT_IN_M,  __eScenario, __SLANT_MODULE, __KERNEL_KEY);
  StereoArea areaRectInS = pSize->getBufferSize(
      E_RECT_IN_S,  __eScenario, __SLANT_MODULE, __KERNEL_KEY);
  StereoArea areaRectOut = pSize->getBufferSize(
      E_MV_Y,       __eScenario, __SLANT_MODULE, __KERNEL_KEY);
  StereoArea areaWMapM   = pSize->getBufferSize(
      E_WARP_MAP_M, __eScenario, __SLANT_MODULE, __KERNEL_KEY);
  StereoArea areaWMapS   = pSize->getBufferSize(
      E_WARP_MAP_S, __eScenario, __SLANT_MODULE, __KERNEL_KEY);

  // RectInM
  main.inp_w = areaRectInM.size.w;
  main.inp_h = areaRectInM.size.h;
  main.src_w = areaRectInM.contentSize().w;
  main.src_h = areaRectInM.contentSize().h;
  // RectInS
  auxi.src_w = areaRectInS.size.w;
  auxi.src_h = areaRectInS.size.h;
  auxi.inp_w = areaRectInS.contentSize().w;
  auxi.inp_h = areaRectInS.contentSize().h;
  // RectOut
  main.out_w = areaRectOut.size.w;
  main.out_h = areaRectOut.size.h;
  auxi.out_w = areaRectOut.size.w;
  auxi.out_h = areaRectOut.size.h;
  // WarpingGrid
  main.wpe_w = areaWMapM.size.w;
  main.wpe_h = areaWMapM.size.h;
  auxi.wpe_w = areaWMapS.size.w;
  auxi.wpe_h = areaWMapS.size.h;

  return;
}

void N3D_HAL_KERNEL::__initGeoInfo(
    uint32_t& geoInfo,
    STEREO_KERNEL_GEO_INFO_STRUCT(&geoImg)[MAX_GEO_LEVEL],
    IStereoSizeProvider* const p) {
  geoInfo = 2;

  auto GetFEOInfo = [&](const ENUM_BUFFER_NAME stage,
                        STEREO_KERNEL_IMG_INFO_STRUCT& imgInfo) {
    imgInfo.depth = 1;   // pixel depth, YUV:1, RGB: 3, RGBA: 4
    imgInfo.format = 0;  // YUV:0, RGB: 1

    const auto area = p->getBufferSize(
        stage, __eScenario, false, __KERNEL_KEY);

    imgInfo.width = area.size.w;
    imgInfo.height = area.size.h;
    imgInfo.stride = imgInfo.width;
    imgInfo.act_width = area.contentSize().w;
    imgInfo.act_height = area.contentSize().h;
    imgInfo.offset_x = area.startPt.x;
    imgInfo.offset_y = area.startPt.y;

    if (__SLANT_MODULE) {
      const auto rotArea = p->getBufferSize(
          stage, __eScenario, __SLANT_MODULE, __KERNEL_KEY);
      imgInfo.rot_width = rotArea.size.w;
      imgInfo.rot_height = rotArea.size.h;
    }
  };

  auto _ret = std::memset(geoImg, 0, sizeof(geoImg));
  {
    geoImg[0].size = StereoSettingProvider::fefmBlockSize(1);  // 16
    GetFEOInfo(E_FEB_M, geoImg[0].img_main);
    GetFEOInfo(E_FEB_S, geoImg[0].img_auxi);
  }
  {
    geoImg[1].size = StereoSettingProvider::fefmBlockSize(2);  // 8
    GetFEOInfo(E_FEC_M, geoImg[1].img_main);
    GetFEOInfo(E_FEC_S, geoImg[1].img_auxi);
  }

  return;
}

void N3D_HAL_KERNEL::__initAfInfo(STEREO_KERNEL_AF_INIT_STRUCT& main,
                                  STEREO_KERNEL_AF_INIT_STRUCT& auxi) {
  auto _p = std::memset(&main, 0, sizeof(STEREO_KERNEL_AF_INIT_STRUCT));
  _p      = std::memset(&auxi, 0, sizeof(STEREO_KERNEL_AF_INIT_STRUCT));

  STEREO_KERNEL_AF_INIT_STRUCT* afInitInfo[2] = {&main, &auxi};

  int32_t dac_str = 0;
  for (size_t i = 0; i < 2; ++i) {
    auto pAFStaticInfo = __pRaw3aProxy->getAFStaticInfo(__sensorIndex[i]);
    CAM_ULOG_ASSERT(NSCam::Utils::ULog::MOD_VSDOF_HAL, pAFStaticInfo != nullptr,
                    "Cannot get AF static info!");
    __isAF[i] = pAFStaticInfo->is_af;

    if (__isAF[i]) {
      afInitInfo[i]->dac_inf = pAFStaticInfo->af_dac_min;
      afInitInfo[i]->dac_mcr = pAFStaticInfo->af_dac_max;

      dac_str = afInitInfo[i]->dac_inf -
                (afInitInfo[i]->dac_mcr - afInitInfo[i]->dac_inf) * 0.2f;
      if (dac_str < 0) {
        dac_str = 0;
      }
      afInitInfo[i]->dac_str = dac_str;

      afInitInfo[i]->dist_inf = pAFStaticInfo->af_dist_inf;
      afInitInfo[i]->dist_mcr = pAFStaticInfo->af_dist_mcr;
    } else {
      _p = std::memset(afInitInfo[i], 0, sizeof(STEREO_KERNEL_AF_INIT_STRUCT));
    }
  }

  return;
}

void N3D_HAL_KERNEL::__initFovInfo(float(&main)[2], float(&auxi)[2],
                                   float& baseline, int32_t& moduleRot) {
  baseline = __BASELINE;
  moduleRot = __MODULE_ROT;

  SensorFOV mainFov, auxiFov;
  StereoSettingProvider::getStereoCameraFOV(mainFov, auxiFov, __KERNEL_KEY);
  main[0] = mainFov.fov_horizontal;
  main[1] = mainFov.fov_vertical;
  auxi[0] = auxiFov.fov_horizontal;
  auxi[1] = auxiFov.fov_vertical;

  return;
}

void N3D_HAL_KERNEL::__initRemapInfo(
    STEREO_KERNEL_FLOW_INFO_STRUCT& main,
    STEREO_KERNEL_FLOW_INFO_STRUCT& auxi) {
  STEREO_KERNEL_FLOW_INFO_STRUCT* kernelRemapInfos[2] {&main, &auxi};

  ENUM_STEREO_SENSOR sensorEnums[2]{eSTEREO_SENSOR_MAIN1, eSTEREO_SENSOR_MAIN2};

  int32_t sensorScens[2];
  sensorScens[0] = StereoSettingProvider::getSensorScenarioMain1(__KERNEL_KEY);
  sensorScens[1] = StereoSettingProvider::getSensorScenarioMain2(__KERNEL_KEY);

  NSCam::IHalSensorList* sensorList = NSCam::IHalSensorList::get();

  if (NULL == sensorList) {
    MY_LOGE("Cannot get sensor list");
  } else {
    SensorCropWinInfo rSensorCropInfo;
    MUINT32 junkStride;
    NSCam::MSize szMain1RRZO;
    NSCam::MRect tgCropRect;
    MINT32 err = 0;
    for (size_t sensor = 0; sensor < 2; sensor++) {
      auto pIHalSensor = sensorList->createSensor(LOG_TAG,
                                                  __sensorIndex[sensor]);
      if (NULL == pIHalSensor) {
        MY_LOGE("Cannot get hal sensor of sensor %d", __sensorIndex[sensor]);
        err = 1;
      } else {
        auto _p = std::memset(&rSensorCropInfo, 0, sizeof(rSensorCropInfo));
        err = pIHalSensor->sendCommand(
                __sensorDevIndex[sensor],
                NSCam::SENSOR_CMD_GET_SENSOR_CROP_WIN_INFO,
                (MUINTPTR)&sensorScens[sensor],
                (MUINTPTR)&rSensorCropInfo, 0);
      }

      if (!err) {
        IStereoSizeProvider::getInstance()->getPass1Size(
            {sensorEnums[sensor],
             NSCam::eImgFmt_FG_BAYER10,
             STEREO_DMA_PORT::DEPTH,
             __eScenario,
             StereoSettingProvider::getBasePreviewCropRatio(__KERNEL_KEY)},
             // below are outputs
             tgCropRect, szMain1RRZO, junkStride);

        STEREO_KERNEL_FLOW_INFO_STRUCT* kernelInfo = kernelRemapInfos[sensor];

        kernelInfo->pixel_array_width = rSensorCropInfo.full_w;
        kernelInfo->pixel_array_height = rSensorCropInfo.full_h;
        kernelInfo->sensor_offset_x0 = rSensorCropInfo.x0_offset;
        kernelInfo->sensor_offset_y0 = rSensorCropInfo.y0_offset;
        kernelInfo->sensor_size_w0 = rSensorCropInfo.w0_size;
        kernelInfo->sensor_size_h0 = rSensorCropInfo.h0_size;
        kernelInfo->sensor_scale_w = rSensorCropInfo.scale_w;
        kernelInfo->sensor_scale_h = rSensorCropInfo.scale_h;
        kernelInfo->sensor_offset_x1 = rSensorCropInfo.x1_offset;
        kernelInfo->sensor_offset_y1 = rSensorCropInfo.y1_offset;
        kernelInfo->tg_offset_x = rSensorCropInfo.x2_tg_offset;
        kernelInfo->tg_offset_y = rSensorCropInfo.y2_tg_offset;
        kernelInfo->sensor_size_w1 = rSensorCropInfo.w1_size;
        kernelInfo->sensor_size_h1 = rSensorCropInfo.h1_size;
        kernelInfo->tg_size_w = rSensorCropInfo.w2_tg_size;
        kernelInfo->tg_size_h = rSensorCropInfo.h2_tg_size;

        kernelInfo->rrz_usage_width = tgCropRect.s.w;
        kernelInfo->rrz_usage_height = tgCropRect.s.h;
        kernelInfo->rrz_offset_x = tgCropRect.p.x;
        kernelInfo->rrz_offset_y = tgCropRect.p.y;

        kernelInfo->rrz_out_width = szMain1RRZO.w;
        kernelInfo->rrz_out_height = szMain1RRZO.h;
      }

      if (pIHalSensor) {
        pIHalSensor->destroyInstance(LOG_TAG);
      }
    }
  }

  return;
}

void N3D_HAL_KERNEL::__initSysConfig(STEREO_KERNEL_MODE& mode,
                                     uint32_t& config) {
  if (__eMode == ENUM_N3D_MODE::E_LEARNING) {
    mode = STEREO_LEARNING;
  } else if (__eMode == ENUM_N3D_MODE::E_WARPING) {
    mode = STEREO_WARPING;
  } else {
    mode = STEREO_DEFAULT;
  }

  config = 0x450003;  // 0 01 00 0 10 10 00 00 00 0 00 0 0 0 0 1 1

  if (!__hasCalibration) {
    config |= (1 << 2);
  }

  if (GETPROP(PROPERTY_ENABLE_CC, 0) == 1) {
    config &= ~(1 << 3);
  }

  // TODO(MTK): always LDC flow
  config |= 1 << 4;

  if (__R_POS == 1) {
    config |= (1 << 6);
  }

  config |= (__isAF[0] << 9);
  config |= (__isAF[1] << 10);

  config |= 3 << 15;  // main2

  config |= __useExternalCalibration << 31;
  config |= (!__useExternalCalibration) << 30;  // For mtk internal phone

  // Check tuning for config
  config |= 1 << 28;  // Turn on LDC golden diff
  config |= 1 << 29;  // Turn on convergence by default

  auto modifyConfig = [&](int bit, int val) {
    if (val == 0) {
      config &= ~(1 << bit);
    } else {
      config |= 1 << bit;
    }
  };

  for (const auto& tuning : __tuningList) {
    int bit = -1;
    if (tuning.first == "n3d.conv_en") {
      bit = 29;
    } else if (tuning.first == "n3d.golden_curve_diff") {
      bit = 28;
    }

    if (bit >= 0) {
      modifyConfig(bit, tuning.second);
      __fastLogger.FastLogD("Overwrite bit %d to %d(%s)",
                             bit, tuning.second, tuning.first.c_str());
    }
  }

  // Check bit overwrite
  const size_t MAX_BITS = sizeof(config) * 8;
  std::string BIT_PREFIX = "n3d.system_cfg.bit";
  for (auto& tuning : __tuningList) {
    auto pos = tuning.first.find(BIT_PREFIX);
    if (pos != std::string::npos) {
      auto name = tuning.first;
      name.erase(0, BIT_PREFIX.length());
      int bit = stoi(name);
      if (bit >= 0 && bit < MAX_BITS) {
        modifyConfig(bit, tuning.second);
        __fastLogger.FastLogD("Overwrite bit %d to %d", bit, tuning.second);
      }
    }
  }
  __fastLogger.print();
  config = GETPROP(PROPERTY_SYSTEM_CFG, config);

  return;
}

void N3D_HAL_KERNEL::__initTuningInfo(int32_t& offset) {
  for (const auto& tuning : __tuningList) {
    if (tuning.first == "n3d.c_offset") {
      // Since the config is based on "main cam is on the rhs"
      // if the main cam is on the lhs, need to reverse the sign(direction)
      if (tuning.second != 0) {
        if (__R_POS == 0) {
          offset = -tuning.second;
        } else {
          offset = tuning.second;
        }
        MY_LOGI("%s: %d", tuning.first.c_str(), offset);
      }
    }
  }
  return;
}

void N3D_HAL_KERNEL::__initWorkingBuffer(const size_t BUFFER_SIZE) {
  if (0 == BUFFER_SIZE) {
    return;
  }

  __workBufHolder = StereoDpUtil::allocImageBuffer(
      LOG_TAG, "N3D_HAL_WORKING_BUFFER", NSCam::eImgFmt_Y8,
      NSCam::MSize(BUFFER_SIZE, 1));
  if (__workBufHolder != nullptr) {
    MY_LOGI("Create working buffer with size %zu", BUFFER_SIZE);
    __algoWorkBufInfo.ext_mem_size = BUFFER_SIZE;
    __algoWorkBufInfo.ext_mem_start_addr =
        reinterpret_cast<uint8_t*>(__workBufHolder->getBufVA(0));
    auto _p = std::memset(__algoWorkBufInfo.ext_mem_start_addr, 0,
                          __algoWorkBufInfo.ext_mem_size);

    MINT32 err = __pStereoDrv->StereoKernelFeatureCtrl(
                   STEREO_KERNEL_FEATURE_SET_WORK_BUF_INFO,
                   &__algoWorkBufInfo, NULL);
    if (err) {
      MY_LOGE("SET_WORK_BUF_INFO Failed, error %d", err);
    }
  } else {
    MY_LOGE("Fail to create working buffer with size %zu", BUFFER_SIZE);
  }
  return;
}

void N3D_HAL_KERNEL::__initFeFmRingBuffer() {
  size_t bufferSize = 0;
  NSCam::MSize feoSize;
  NSCam::MSize fmoSize;

  if (!__SLANT_MODULE) {
    bufferSize += (StereoSettingProvider::queryHWFEOBufferSize(
        NSCam::MSize(__algoInitInfo.geo_img[0].img_main.act_width,
                     __algoInitInfo.geo_img[0].img_main.act_height),
        StereoSettingProvider::fefmBlockSize(1), feoSize));
    bufferSize += StereoSettingProvider::queryHWFMOBufferSize(feoSize, fmoSize);

    bufferSize += (StereoSettingProvider::queryHWFEOBufferSize(
        NSCam::MSize(__algoInitInfo.geo_img[1].img_main.act_width,
                     __algoInitInfo.geo_img[1].img_main.act_height),
        StereoSettingProvider::fefmBlockSize(2), feoSize));
    bufferSize += StereoSettingProvider::queryHWFMOBufferSize(feoSize, fmoSize);
  } else {
    bufferSize += (StereoSettingProvider::queryHWFEOBufferSize(
        NSCam::MSize(__algoInitInfo.geo_img[0].img_main.rot_width,
                     __algoInitInfo.geo_img[0].img_main.rot_height),
        StereoSettingProvider::fefmBlockSize(1), feoSize));
    bufferSize += StereoSettingProvider::queryHWFMOBufferSize(feoSize, fmoSize);

    bufferSize += (StereoSettingProvider::queryHWFEOBufferSize(
        NSCam::MSize(__algoInitInfo.geo_img[1].img_main.rot_width,
                     __algoInitInfo.geo_img[1].img_main.rot_height),
        StereoSettingProvider::fefmBlockSize(2), feoSize));
    bufferSize += StereoSettingProvider::queryHWFMOBufferSize(feoSize, fmoSize);
  }

  bufferSize *= 2;

  MUINT8* addr = NULL;
  __fefmRingBufHolder = StereoDpUtil::allocImageBuffer(
      LOG_TAG, "N3D_HAL_FEFM_RING_BUFFER", NSCam::eImgFmt_Y8,
      NSCam::MSize(bufferSize * MAX_FEFM_RING_BUFFER_SIZE, 1));
  if (__fefmRingBufHolder != nullptr) {
    MY_LOGI("Create ring buffer with size %zu",
             bufferSize * MAX_FEFM_RING_BUFFER_SIZE);

    addr = reinterpret_cast<uint8_t*>(__fefmRingBufHolder->getBufVA(0));
    for (auto& buf : __fefmRingBufInfo) {
      buf.addr = addr;
      buf.size = bufferSize;

      addr += bufferSize;
    }
  } else {
    MY_LOGE("Fail to create ring buffer with size %zu",
             bufferSize * MAX_FEFM_RING_BUFFER_SIZE);
  }
  return;
}

};  // namespace StereoHAL
