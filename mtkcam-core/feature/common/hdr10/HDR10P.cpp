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
#include <mtkcam-core/feature/hdr10/HDR10P.h>
#include <mtkcam-halif/utils/metadata_tag/1.x/mtk_metadata_tag.h>
#include <mtkcam-interfaces/utils/imgbuf/IImageBuffer.h>
#include <mtkcam-interfaces/utils/imgbuf/IImageBufferOps.h>
#include <mtkcam-interfaces/utils/debug/Properties.h>
#include <mtkcam-interfaces/utils/std/Format.h>

#define LOG_TAG "MtkCam/Hdr10MetaHelper"
#include <mtkcam-interfaces/utils/std/Log.h>
#include <mtkcam-interfaces/utils/std/ULog.h>
CAM_ULOG_DECLARE_MODULE_ID(MOD_P2_STREAMING_HDR10);


#include <algorithm>
#include <vector>
#include <sstream>

#define PIPE_MODULE_TAG "MtkCam/HDR10P"
#define PIPE_CLASS_TAG "HDR10P"
#define PIPE_TRACE TRACE_HDR10P
#include "feature/core/featurePipe/core/include/PipeLog.h"

namespace NSCam {
namespace hdr10 {

#define MY_LOGV(fmt, arg...) CAM_ULOGMV("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGD(fmt, arg...) CAM_ULOGMD("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGCAT(fmt, arg...) CAM_ULOGMD("[CAT][FD] " fmt, ##arg)
#define MY_LOGI(fmt, arg...) CAM_ULOGMI("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGW(fmt, arg...) CAM_ULOGMW("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGE(fmt, arg...) CAM_ULOGME("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGA(fmt, arg...) CAM_ULOGM_FATAL("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGF(fmt, arg...) CAM_ULOGM_FATAL("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGD_IF(cond, ...)   \
    {                           \
      if (cond) {               \
        MY_LOGD(__VA_ARGS__);   \
      }                         \
    }                           \

#define MAX(a, b, c) ((a > b) ? ((a > c) ? a : c) : ((b > c) ? b : c))
#define PANEL_NIT 400

const int32_t Hdr10MetaHelper::nits[HIST_NUM] = {
  0,    31,   63,   94,   125,  156,  188,  219,  250,  281,  313,
  344,  375,  406,  438,  469,  500,  531,  563,  594,  625,  656,
  688,  719,  750,  781,  813,  844,  875,  906,  938,  969,  1000,
  1125, 1250, 1375, 1500, 1625, 1750, 1875, 2000, 2125, 2250, 2375,
  2500, 2625, 2750, 2875, 3000, 3125, 3250, 3375, 3500, 3625, 3750,
  3875, 4000, 4125, 4250, 4375, 4500, 4625, 4750, 4875, 5000, 5125,
  5250, 5375, 5500, 5625, 5750, 5875, 6000, 6125, 6250, 6375, 6500,
  6625, 6750, 6875, 7000, 7125, 7250, 7375, 7500, 7625, 7750, 7875,
  8000, 8125, 8250, 8375, 8500, 8625, 8750, 8875, 9000, 9125, 9250,
  9375, 9500, 9625, 9750, 9875, 10000
};

const int32_t Hdr10MetaHelper::pixelValues[HIST_NUM] = {
  0,    406,  472,  513,  543,  566,  586,  602,  616,  629,
  641,  651,  661,  669,  677,  685,  692,  699,  705,  711,
  717,  722,  727,  732,  737,  742,  746,  750,  754,  758,
  762,  766,  769,  782,  794,  805,  814,  823,  832,  839,
  846,  853,  860,  866,  871,  877,  882,  887,  892,  896,
  900,  905,  909,  912,  916,  920,  923,  927,  930,  933,
  936,  939,  942,  945,  948,  951,  953,  956,  958,  961,
  963,  965,  968,  970,  972,  974,  977,  979,  981,  983,
  985,  986,  988,  990,  992,  994,  996,  997,  999,  1001,
  1002, 1004, 1006, 1007, 1009, 1010, 1012, 1013, 1015, 1016,
  1018, 1019, 1020, 1022, 1023
};

Hdr10MetaHelper::Hdr10MetaHelper(bool needSWLib) {
  mLogLevel =
    NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.hdr10p.log", 0);
  mNeedDump =
    NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.hdr10p.dump", 0);
  mDebugCustomMeta =
    NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.hdr10p.custom.meta", 0);
  mNeedSWLib = needSWLib;
}

Hdr10MetaHelper::~Hdr10MetaHelper() {
  if (mHdr10pLib) {
    mHdr10pLib->destroyInstance(mHdr10pLib);
  }
}

void Hdr10MetaHelper::init() {
  // SW lib for VSS
  if (mNeedSWLib) {
    DHDR10P_INIT_INFO_STRUCT  hdrInitInfo {
                                .coreNumber = 8 };
    mHdr10pLib = MTKHdr10p::createInstance(DRV_HDR10p_OBJ_SW);
    if (mHdr10pLib) {
      mHdr10pLib->MTKHDR10P_Init(&hdrInitInfo);
    } else {
      MY_LOGD("create SW lib fail");
    }
  }
}

TccsoInfo Hdr10MetaHelper::extractTccsoInfo(mcam::IImageBuffer* dst,
                                            mcam::IImageBuffer* tccso) {
  uint32_t* base = reinterpret_cast<uint32_t*>(tccso->getBufVA(0));
  dumpTCCSO(base);
  TccsoInfo tccsoInfo;
  tccsoInfo.tcc_rgb_max_var = base[105];
  // 0 ~ 9
  tccsoInfo.r_max_var = tccsoInfo.tcc_rgb_max_var & 0x000003ff;
  // 10 ~ 19
  tccsoInfo.g_max_var = (tccsoInfo.tcc_rgb_max_var & 0x000ffc00) >> 10;
  // 20 ~ 29
  tccsoInfo.b_max_var = (tccsoInfo.tcc_rgb_max_var & 0x3ff00000) >> 20;

  tccsoInfo.tcc_max_rgb_sum_lsb = base[106];
  tccsoInfo.tcc_max_rgb_sum_msb = base[107];
  tccsoInfo.maxrgb_sum = (tccsoInfo.tcc_max_rgb_sum_msb << 32) +
                          tccsoInfo.tcc_max_rgb_sum_lsb;
  tccsoInfo.average_maxrgb = tccsoInfo.maxrgb_sum /
                            (dst->getImgSize().w * dst->getImgSize().h);
  MY_LOGD_IF(mLogLevel, "r_max: %d, g_max: %d, b_max: %d,"
             "msb: %" PRIu64 ", msb<<32: %" PRIu64 ""
             ", lsb: %" PRIu64 ", maxrgb_sum: %" PRIu64 "\n",
             tccsoInfo.r_max_var, tccsoInfo.g_max_var, tccsoInfo.b_max_var,
             tccsoInfo.tcc_max_rgb_sum_msb, tccsoInfo.tcc_max_rgb_sum_msb << 32,
             tccsoInfo.tcc_max_rgb_sum_lsb, tccsoInfo.maxrgb_sum);
  return tccsoInfo;
}

CameraHdrInfo
Hdr10MetaHelper::prepareBasicMetadata() {
  CameraHdrInfo staticMeta;
  staticMeta.colorPrimaries = 9;
  staticMeta.transformCharacter = 18;
  staticMeta.matrixCoeffs = 9;
  staticMeta.displayPrimariesX[0] = 0;
  staticMeta.displayPrimariesX[1] = 0;
  staticMeta.displayPrimariesX[2] = 0;
  staticMeta.displayPrimariesY[0] = 0;
  staticMeta.displayPrimariesY[1] = 0;
  staticMeta.displayPrimariesY[2] = 0;
  staticMeta.whitePointX = 0;
  staticMeta.whitePointY = 0;
  staticMeta.maxDisplayMasteringLuminance = 0;
  staticMeta.minDisplayMasteringLuminance = 0;
  staticMeta.maxContentLightLevel = 0;
  staticMeta.maxPicAverageLightLevel = 0;
  dumpStaticMeta(staticMeta, "HLG");
  return staticMeta;
}

CameraHdrInfo
Hdr10MetaHelper::prepareStaticMetadata(TccsoInfo& tccsoInfo) {
  CameraHdrInfo staticMeta;
  staticMeta.colorPrimaries = 9;
  staticMeta.transformCharacter = 16;
  staticMeta.matrixCoeffs = 9;
  staticMeta.displayPrimariesX[0] = 0.265 * 50000;
  staticMeta.displayPrimariesX[1] = 0.150 * 50000;
  staticMeta.displayPrimariesX[2] = 0.680 * 50000;
  staticMeta.displayPrimariesY[0] = 0.690 * 50000;
  staticMeta.displayPrimariesY[1] = 0.06 * 50000;
  staticMeta.displayPrimariesY[2] = 0.32 * 50000;
  staticMeta.whitePointX = 0.3127 * 50000;
  staticMeta.whitePointY = 0.3290 * 50000;
  staticMeta.maxDisplayMasteringLuminance = 1000;
  staticMeta.minDisplayMasteringLuminance = 0;
  staticMeta.maxContentLightLevel =
    pixelToNit(MAX(tccsoInfo.r_max_var,
                   tccsoInfo.g_max_var,
                   tccsoInfo.b_max_var));
  staticMeta.maxPicAverageLightLevel =
    pixelToNit((tccsoInfo.r_max_var +
                tccsoInfo.g_max_var +
                tccsoInfo.b_max_var) / 3);
  dumpStaticMeta(staticMeta, "HDR10/HDR10+");
  return staticMeta;
}

CameraHdr10pDynamicMetadata
Hdr10MetaHelper::prepareDynamicMetadata(TccsoInfo& tccsoInfo,
                                        mcam::IImageBuffer* tccso) {
  uint32_t* base = reinterpret_cast<uint32_t*>(tccso->getBufVA(0));
  CameraHdr10pDynamicMetadata dynamicMeta;
  __Dynamic_MetaData__ pdHdrDynamicMeta;
  int32_t histSum = 0;
  for (int i = 0; i < HIST_NUM; ++i) {
    histSum += base[i];
  }
  int32_t cummulativeSum = 0;
  float cummulativePercentage[HIST_NUM] = {};

  pdHdrDynamicMeta.country_code = 181;
  pdHdrDynamicMeta.terminal_provider_code = 60;
  pdHdrDynamicMeta.terminal_provider_oriented_code = 1;
  pdHdrDynamicMeta.application_identifier = 4;
  pdHdrDynamicMeta.application_version = 1;
  pdHdrDynamicMeta.num_windows = 1;
  pdHdrDynamicMeta.targeted_system_display_maximum_luminance = 0;
  pdHdrDynamicMeta.targeted_system_display_actual_peak_luminance_flag = 0;
  pdHdrDynamicMeta.maxscl[0] = pixelToNit(tccsoInfo.r_max_var) * 10;
  pdHdrDynamicMeta.maxscl[1] = pixelToNit(tccsoInfo.g_max_var) * 10;
  pdHdrDynamicMeta.maxscl[2] = pixelToNit(tccsoInfo.b_max_var) * 10;

  pdHdrDynamicMeta.average_maxrgb = pixelToNit(tccsoInfo.average_maxrgb) * 10;
  pdHdrDynamicMeta.num_distribution_maxrgb_percentiles = 9;
  /* 1%, 5%, 10%, 25%, 50%, 75%, 90%, 95%, 98%, 99% */
  pdHdrDynamicMeta.distribution_maxrgb_percentages[0] = 1;
  pdHdrDynamicMeta.distribution_maxrgb_percentages[1] = 5;
  pdHdrDynamicMeta.distribution_maxrgb_percentages[2] = 10;
  pdHdrDynamicMeta.distribution_maxrgb_percentages[3] = 25;
  pdHdrDynamicMeta.distribution_maxrgb_percentages[4] = 50;
  pdHdrDynamicMeta.distribution_maxrgb_percentages[5] = 75;
  pdHdrDynamicMeta.distribution_maxrgb_percentages[6] = 90;
  pdHdrDynamicMeta.distribution_maxrgb_percentages[7] = 95;
  pdHdrDynamicMeta.distribution_maxrgb_percentages[8] = 99;
  pdHdrDynamicMeta.distribution_maxrgb_percentages[9] = 0;

  int distributionY99x10 = 0;
  int distributionY100nit = 0;

  for (int i = 0; i < HIST_NUM; ++i) {
    cummulativeSum += base[i];
    cummulativePercentage[i] = static_cast<float>(cummulativeSum)/histSum;

    float l_percentage = (i > 0)? cummulativePercentage[i-1] : 0;
    float r_percentage = cummulativePercentage[i];
    int l_nit = (i > 0)? nits[i-1] : 0;
    int r_nit = nits[i];
    if (l_percentage <= 0.01 && r_percentage >= 0.01) {
      pdHdrDynamicMeta.distribution_maxrgb_percentiles[0] =
        interpolation(l_nit, r_nit, l_percentage, r_percentage, 0.01) * 10;
      continue;
    }
    if (l_percentage <= 0.25 && r_percentage >= 0.25) {
      pdHdrDynamicMeta.distribution_maxrgb_percentiles[3] =
        interpolation(l_nit, r_nit, l_percentage, r_percentage, 0.25) * 10;
      continue;
    }
    if (l_percentage <= 0.5 && r_percentage >= 0.5) {
      pdHdrDynamicMeta.distribution_maxrgb_percentiles[4] =
        interpolation(l_nit, r_nit, l_percentage, r_percentage, 0.5) * 10;
      continue;
    }
    if (l_percentage <= 0.75 && r_percentage >= 0.75) {
      pdHdrDynamicMeta.distribution_maxrgb_percentiles[5] =
        interpolation(l_nit, r_nit, l_percentage, r_percentage, 0.75) * 10;
      continue;
    }
    if (l_percentage <= 0.9 && r_percentage >= 0.9) {
      pdHdrDynamicMeta.distribution_maxrgb_percentiles[6] =
        interpolation(l_nit, r_nit, l_percentage, r_percentage, 0.9) * 10;
      continue;
    }
    if (l_percentage <= 0.95 && r_percentage >= 0.95) {
      pdHdrDynamicMeta.distribution_maxrgb_percentiles[7] =
        interpolation(l_nit, r_nit, l_percentage, r_percentage, 0.95) * 10;
      continue;
    }
    if (l_percentage <= 0.9998 && r_percentage >= 0.9998) {
      pdHdrDynamicMeta.distribution_maxrgb_percentiles[8] =
        interpolation(l_nit, r_nit, l_percentage, r_percentage, 0.9998) * 10;
      continue;
    }
    if (l_percentage <= 0.9999 && r_percentage >= 0.9999) {
      distributionY99x10 =
        interpolation(l_nit, r_nit, l_percentage, r_percentage, 0.9999) * 10;
      continue;
    }
    if (i == 4) {
      distributionY100nit =
        interpolation(l_percentage, r_percentage, l_nit, r_nit, 100) * 100;
    }
  }

  pdHdrDynamicMeta.distribution_maxrgb_percentiles[1] = distributionY99x10;
  pdHdrDynamicMeta.distribution_maxrgb_percentiles[2] = distributionY100nit;

  pdHdrDynamicMeta.fraction_bright_pixels = 0; /* N.A. */
  pdHdrDynamicMeta.mastering_display_actual_peak_luminance_flag = 0; /* N.A. */
  pdHdrDynamicMeta.tone_mapping_flag = 0;
  pdHdrDynamicMeta.knee_point_x = 0;
  pdHdrDynamicMeta.knee_point_y = 0;
  pdHdrDynamicMeta.num_bezier_curve_anchors = 0; /* 2~15 */
  for (int i = 0; i < 15; ++i) {
    pdHdrDynamicMeta.bezier_curve_anchors[i] = 0;
  }
  pdHdrDynamicMeta.color_saturation_mapping_flag = 0; /* =0 */
  pdHdrDynamicMeta.color_saturation_weight = 0; /* N.A. */
  dumpDynamicMeta(pdHdrDynamicMeta, "Before");

  hdrFW.MetadataDynamic(&pdHdrDynamicMeta, PANEL_NIT);
  toCamHDRMeta(pdHdrDynamicMeta, dynamicMeta);
  dumpDynamicMeta(&dynamicMeta, "After");

  return dynamicMeta;
}

/*
 * 1. Calculate static and dynamic metadata through TCCSO statics.
 * 2. Update metadata to buffer
 * 3. HDR Standards:
 *    HLG: basic metadata (no need to update metadata through IMapper)
 *    HDR10: static metadata
 *    HDR10+: static & dynamic metadata
*/
bool Hdr10MetaHelper::updateHDR10pMetadata(mcam::IImageBuffer* tccso,
                                           mcam::IImageBuffer* dst,
                                           int64_t dynamicRangeProfile,
                                           IMetadata* appMeta) {
  if (isDolbyVision(dynamicRangeProfile)) {
    // TODO(MTK): Short-term solution of VTS
    // Wait for Dolby reply the structure of SMPTE2094_10
    return NSCam::IImageBufferOps::updateDolbyVisionInfo(dst);
  }
  if (!isHDR10(dynamicRangeProfile) && !isHDR10p(dynamicRangeProfile)) {
    MY_LOGD("No need to update HDR metadata, hdrProfile:%" PRId64,
            dynamicRangeProfile);
    return true;
  }
  bool ret = false;
  TccsoInfo tccsoInfo = extractTccsoInfo(dst, tccso);
  CameraHdrInfo staticMeta = prepareStaticMetadata(tccsoInfo);
  CameraHdr10pDynamicMetadata res;
  CameraHdr10pDynamicMetadata* pDynamicMeta;
  if (isHDR10p(dynamicRangeProfile)) {
    res = prepareDynamicMetadata(tccsoInfo, tccso);
    pDynamicMeta = &res;
  } else {
    pDynamicMeta = NULL;
  }
  if (hdr10pCustom.isSupportCustomMeta() || mDebugCustomMeta) {
    MY_LOGD_IF(mLogLevel, "Enable HDR10+ Custom Metadata");
    hdr10pCustom.modifyStaticMetadata(&staticMeta);
    dumpStaticMeta(staticMeta, "Customize");
    if (pDynamicMeta) {
      hdr10pCustom.modifyDynamicMetadata(pDynamicMeta);
      dumpDynamicMeta(pDynamicMeta, "Customize");
    }
  }
  ret = IHdr10pBufferHelper::updateHdr10pInfo(dst, &staticMeta, pDynamicMeta);

  // update staticMeta to vendor tag
  if (appMeta) {
    IMetadata::setEntry<int32_t>(
      appMeta,
      MTK_STREAMING_FEATURE_HDR10_MAX_CONTENT_LIGHT_LEVEL,
      staticMeta.maxContentLightLevel);

    IMetadata::setEntry<int32_t>(
      appMeta,
      MTK_STREAMING_FEATURE_HDR10_MAX_AVERAGE_CONTENT_LIGHT_LEVEL,
      staticMeta.maxPicAverageLightLevel);
  } else {
    MY_LOGI("No app meta");
  }

  return ret;
}

int32_t Hdr10MetaHelper::pixelToNit(int32_t pixel) {
  static int32_t mappingTable[1024] = {0};
  static bool inited = false;

  if (!inited) {
    for (int i = 0; i < HIST_NUM; ++i) {
      mappingTable[pixelValues[i]] = nits[i];
    }
    inited = true;
  }
  if (pixel < 0 || pixel > 1023) {
    MY_LOGE("invalid pixel value: %d", pixel);
    return 0;
  }
  if (pixel == 0 || mappingTable[pixel] != 0) {
    return mappingTable[pixel];
  }

  int32_t nit = 0;
  for (int i = 1; i < HIST_NUM; ++i) {
    if (pixelValues[i-1] < pixel && pixel < pixelValues[i]) {
      nit = interpolation(
              nits[i-1], nits[i], pixelValues[i-1], pixelValues[i], pixel);
      mappingTable[pixel] = nit;
    }
  }
  return nit;
}

void Hdr10MetaHelper::toCamHDRMeta(__Dynamic_MetaData__& src,
                                   CameraHdr10pDynamicMetadata& dst) {
  dst.countryCode = src.country_code;
  dst.terminalProviderCode = src.terminal_provider_code;
  dst.terminalProviderOrientedCode =
    src.terminal_provider_oriented_code;
  dst.applicationIdentifier = src.application_identifier;
  dst.applicationVersion = src.application_version;
  dst.numWindows = src.num_windows;
  dst.targetedSystemDisplayMaximumLuminance =
    src.targeted_system_display_maximum_luminance;
  dst.targetedSystemDisplayActualPeakLuminanceFlag =
    src.targeted_system_display_actual_peak_luminance_flag;

  for (int i = 0; i < 3; ++i) {
    dst.maxscl[i] = src.maxscl[i];
  }
  dst.averageMaxrgb = src.average_maxrgb;
  dst.numDistributionMaxrgbPercentiles =
    src.num_distribution_maxrgb_percentiles;
  for (int i = 0; i < 10; ++i) {
    dst.distributionMaxrgbPercentages[i] =
      src.distribution_maxrgb_percentages[i];
    dst.distributionMaxrgbPercentiles[i] =
      src.distribution_maxrgb_percentiles[i];
  }

  dst.fractionBrightPixels = src.fraction_bright_pixels;
  dst.masteringDisplayActualPeakLuminanceFlag =
    src.mastering_display_actual_peak_luminance_flag;
  dst.toneMappingFlag = src.tone_mapping_flag;

  dst.kneePointX = src.knee_point_x;
  dst.kneePointY = src.knee_point_y;
  dst.numBezierCurveAnchors = src.num_bezier_curve_anchors;
  for (int i = 0; i < 15; ++i) {
    dst.bezierCurveAnchors[i] = src.bezier_curve_anchors[i];
  }
  dst.colorSaturationMappingFlag = src.color_saturation_mapping_flag;
  dst.colorSaturationWeight = src.color_saturation_weight;
}

void Hdr10MetaHelper::toSWStaticMeta(CameraHdrInfo& src,
                                     DHDR10P_COLORDESC_T& dst) {
  dst.u4ColorPrimaries = src.colorPrimaries;
  dst.u4TransformCharacter = src.transformCharacter;
  dst.u4MatrixCoeffs = src.matrixCoeffs;
  dst.u4DisplayPrimariesX[0] = src.displayPrimariesX[0];
  dst.u4DisplayPrimariesX[1] = src.displayPrimariesX[1];
  dst.u4DisplayPrimariesX[2] = src.displayPrimariesX[2];
  dst.u4DisplayPrimariesY[0] = src.displayPrimariesY[0];
  dst.u4DisplayPrimariesY[1] = src.displayPrimariesY[1];
  dst.u4DisplayPrimariesY[2] = src.displayPrimariesY[2];
  dst.u4WhitePointX = src.whitePointX;
  dst.u4WhitePointY = src.whitePointY;
  dst.u4MaxDisplayMasteringLuminance = src.maxDisplayMasteringLuminance;
  dst.u4MinDisplayMasteringLuminance = src.minDisplayMasteringLuminance;
  dst.u4MaxCLL = src.maxContentLightLevel;
  dst.u4MaxFALL = src.maxPicAverageLightLevel;
}

void Hdr10MetaHelper::toSWDynamicMeta(CameraHdr10pDynamicMetadata* src,
                                      DHDR10P_DYNAMIC_METADATA_T* dst) {
  dst->country_code = src->countryCode;
  dst->terminal_provider_code = src->terminalProviderCode;
  dst->terminal_provider_oriented_code =
    src->terminalProviderOrientedCode;
  dst->application_identifier = src->applicationIdentifier;
  dst->application_version = src->applicationVersion;
  dst->num_windows = src->numWindows;
  dst->targeted_system_display_maximum_luminance =
    src->targetedSystemDisplayMaximumLuminance;
  dst->targeted_system_display_actual_peak_luminance_flag =
    src->targetedSystemDisplayActualPeakLuminanceFlag;

  for (int i = 0; i < 3; ++i) {
    dst->maxscl[i] = src->maxscl[i];
  }
  dst->average_maxrgb = src->averageMaxrgb;
  dst->num_distribution_maxrgb_percentiles =
    src->numDistributionMaxrgbPercentiles;
  for (int i = 0; i < 10; ++i) {
    dst->distribution_maxrgb_percentages[i] =
      src->distributionMaxrgbPercentages[i];
    dst->distribution_maxrgb_percentiles[i] =
      src->distributionMaxrgbPercentiles[i];
  }

  dst->fraction_bright_pixels = src->fractionBrightPixels;
  dst->mastering_display_actual_peak_luminance_flag =
    src->masteringDisplayActualPeakLuminanceFlag;
  dst->tone_mapping_flag = src->toneMappingFlag;

  dst->knee_point_x = src->kneePointX;
  dst->knee_point_y = src->kneePointY;
  dst->num_bezier_curve_anchors = src->numBezierCurveAnchors;
  for (int i = 0; i < 15; ++i) {
    dst->bezier_curve_anchors[i] = src->bezierCurveAnchors[i];
  }
  dst->color_saturation_mapping_flag = src->colorSaturationMappingFlag;
  dst->color_saturation_weight = src->colorSaturationWeight;
}

void Hdr10MetaHelper::dumpTCCSO(uint32_t* tccso) {
  if (!mLogLevel) {
    return;
  }
  std::stringstream ss;

  for (int i=0; i < 108; ++i) {
    ss << i << ":" << tccso[i] << ",";
    if ((i+1)%60 == 0)
        ss << "\n";
  }
  MY_LOGD_IF(mLogLevel, "[tccso] %s\n", ss.str().c_str());
}

void Hdr10MetaHelper::dumpStaticMeta(
    CameraHdrInfo& staticMeta, const char* label) {
  if (!mLogLevel) {
    return;
  }
  std::stringstream ss;
  ss << "colorPrimaries: " << staticMeta.colorPrimaries
     << ", transformCharacter: " << staticMeta.transformCharacter
     << ", matrixCoeffs: " << staticMeta.matrixCoeffs
     << ", displayPrimariesX[0]: " << staticMeta.displayPrimariesX[0]
     << ", displayPrimariesX[1]: " << staticMeta.displayPrimariesX[1]
     << ", displayPrimariesX[2]: " << staticMeta.displayPrimariesX[2]
     << "\n"
     << ", displayPrimariesY[0]: " << staticMeta.displayPrimariesY[0]
     << ", displayPrimariesY[1]: " << staticMeta.displayPrimariesY[1]
     << ", displayPrimariesY[2]: " << staticMeta.displayPrimariesY[2]
     << ", whitePointX: " << staticMeta.whitePointX
     << ", whitePointY: " << staticMeta.whitePointY  << "\n"
     << ", maxDisplayMasteringLuminance: "
        << staticMeta.maxDisplayMasteringLuminance
     << ", minDisplayMasteringLuminance: "
        << staticMeta.minDisplayMasteringLuminance
     << ", maxContentLightLevel: " << staticMeta.maxContentLightLevel
     << ", maxPicAverageLightLevel: "
        << staticMeta.maxPicAverageLightLevel << "\n";

  MY_LOGD_IF(mLogLevel, "[HDR static meta][%s] %s", label, ss.str().c_str());
}

void Hdr10MetaHelper::dumpDynamicMeta(
    __Dynamic_MetaData__& dynamicMeta, const char* label) {
  if (!mLogLevel) {
    return;
  }
  std::stringstream ss;
  ss << "country_code: " << dynamicMeta.country_code
     << ", terminal_provider_code: " << dynamicMeta.terminal_provider_code
     << ", terminal_provider_oriented_code: "
        << dynamicMeta.terminal_provider_oriented_code
     << ", application_identifier: " << dynamicMeta.application_identifier
     << ", application_version: " << dynamicMeta.application_version << "\n"
     << ", num_windows: " << dynamicMeta.num_windows
     << ", targeted_system_display_maximum_luminance: "
        << dynamicMeta.targeted_system_display_maximum_luminance
     << ", targeted_system_display_actual_peak_luminance_flag: "
        << dynamicMeta.targeted_system_display_actual_peak_luminance_flag
     << ", maxscl[0]: " << dynamicMeta.maxscl[0]
     << ", maxscl[1]: " << dynamicMeta.maxscl[1]
     << ", maxscl[2]: " << dynamicMeta.maxscl[2]  << "\n"
     << ", average_maxrgb: " << dynamicMeta.average_maxrgb
     << ", num_distribution_maxrgb_percentiles: "
        << dynamicMeta.num_distribution_maxrgb_percentiles
     << ", fraction_bright_pixels: " << dynamicMeta.fraction_bright_pixels
     << ", mastering_display_actual_peak_luminance_flag: "
        << dynamicMeta.mastering_display_actual_peak_luminance_flag
     << ", tone_mapping_flag: " << dynamicMeta.tone_mapping_flag << "\n"
     << ", knee_point_x: " << dynamicMeta.knee_point_x
     << ", knee_point_y: " << dynamicMeta.knee_point_y
     << ", num_bezier_curve_anchors: " << dynamicMeta.num_bezier_curve_anchors
     << ", color_saturation_mapping_flag: "
        << dynamicMeta.color_saturation_mapping_flag
     << ", color_saturation_weight: "
        << dynamicMeta.color_saturation_weight << "\n"
     << ", distribution_maxrgb_percentages: ";
  for (int i=0; i < 10; ++i) {
    ss << dynamicMeta.distribution_maxrgb_percentages[i]
       << "%(" << dynamicMeta.distribution_maxrgb_percentiles[i] << "),";
  }

  ss << ", bezier_curve_anchors: ";
  for (int i=0; i < 15; ++i) {
    ss << "[" << i << "]:"
       << dynamicMeta.bezier_curve_anchors[i] << ",";
  }

  MY_LOGD_IF(mLogLevel, "[HDR dynamic meta][%s] %s", label, ss.str().c_str());
}

void Hdr10MetaHelper::dumpDynamicMeta(
    CameraHdr10pDynamicMetadata* dynamicMeta, const char* label) {
  if (!mLogLevel) {
    return;
  }
  std::stringstream ss;
  ss << "countryCode: " << dynamicMeta->countryCode
     << ", terminalProviderCode: " << dynamicMeta->terminalProviderCode
     << ", terminalProviderOrientedCode: "
        << dynamicMeta->terminalProviderOrientedCode
     << ", applicationIdentifier: " << dynamicMeta->applicationIdentifier
     << ", applicationVersion: " << dynamicMeta->applicationVersion  << "\n"
     << ", numWindows: " << dynamicMeta->numWindows
     << ", targetedSystemDisplayMaximumLuminance: "
        << dynamicMeta->targetedSystemDisplayMaximumLuminance
     << ", targetedSystemDisplayActualPeakLuminanceFlag: "
        << dynamicMeta->targetedSystemDisplayActualPeakLuminanceFlag
     << ", maxscl[0]: " << dynamicMeta->maxscl[0]
     << ", maxscl[1]: " << dynamicMeta->maxscl[1]
     << ", maxscl[2]: " << dynamicMeta->maxscl[2]  << "\n"
     << ", averageMaxrgb: " << dynamicMeta->averageMaxrgb
     << ", numDistributionMaxrgbPercentiles: "
        << dynamicMeta->numDistributionMaxrgbPercentiles
     << ", fractionBrightPixels: " << dynamicMeta->fractionBrightPixels
     << ", masteringDisplayActualPeakLuminanceFlag: "
        << dynamicMeta->masteringDisplayActualPeakLuminanceFlag
     << ", toneMappingFlag: " << dynamicMeta->toneMappingFlag << "\n"
     << ", kneePointX: " << dynamicMeta->kneePointX
     << ", kneePointY: " << dynamicMeta->kneePointY
     << ", numBezierCurveAnchors: " << dynamicMeta->numBezierCurveAnchors
     << ", colorSaturationMappingFlag: "
        << dynamicMeta->colorSaturationMappingFlag
     << ", colorSaturationWeight: "
        << dynamicMeta->colorSaturationWeight << "\n"
     << ", distributionMaxrgbPercentages: ";
  for (int i=0; i < 10; ++i) {
    ss << dynamicMeta->distributionMaxrgbPercentages[i]
       << "%(" << dynamicMeta->distributionMaxrgbPercentiles[i] << "),";
  }

  ss << ", bezierCurveAnchors: ";
  for (int i=0; i < 15; ++i) {
    ss << "[" << i << "]:"
       << dynamicMeta->bezierCurveAnchors[i] << ",";
  }

  MY_LOGD_IF(mLogLevel, "[HDR dynamic meta][%s] %s", label, ss.str().c_str());
}

bool Hdr10MetaHelper::applyHDR10pVSS(mcam::IImageBuffer* src,
                                     mcam::IImageBuffer* dst,
                                     mcam::IImageBuffer* tccso,
                                     int64_t dynamicRangeProfile) {
  if (!mHdr10pLib || !tccso || !dst || !src) {
    MY_LOGE("hdr10p sw lib(%d), tccso(%d), src(%d), dst(%d) is null",
             !!mHdr10pLib, !!tccso, !!src, !!dst);
    return false;
  }
  if (!isHdrStandard(dynamicRangeProfile)) {
    MY_LOGE("Not support this HDR standard on VSS, hdrProfile:%" PRId64,
            dynamicRangeProfile);
    return false;
  }

  DHDR10P_INPUT_PARAM_STRUCT hdrFrameInfo;
  DHDR10P_COLORDESC_T& dstStaticMeta =  hdrFrameInfo.HDR2SDR_STMDInfo;
  hdrFrameInfo.Dynamic_METADATA = NULL;
  hdrFrameInfo.Curve_TUNINGInfo = NULL;

  hdrFrameInfo.width = dst->getImgSize().w;
  hdrFrameInfo.height = dst->getImgSize().h;
  MY_LOGD("width: %d, height: %d, hdrProfile: %" PRId64,
             hdrFrameInfo.width, hdrFrameInfo.height, dynamicRangeProfile);
  hdrFrameInfo.SrcImgAddr_Y = reinterpret_cast<MUINT16*>(src->getBufVA(0));
  hdrFrameInfo.SrcImgAddr_UV = reinterpret_cast<MUINT16*>(src->getBufVA(1));
  hdrFrameInfo.SrcImgY_stride = src->getBufStridesInBytes(0);
  hdrFrameInfo.SrcImgUV_stride = src->getBufStridesInBytes(1);
  hdrFrameInfo.DstImgAddr_Y = reinterpret_cast<MUINT8*>(dst->getBufVA(0));
  hdrFrameInfo.DstImgAddr_UV = reinterpret_cast<MUINT8*>(dst->getBufVA(1));
  hdrFrameInfo.DstImgY_stride = dst->getBufStridesInBytes(0);
  hdrFrameInfo.DstImgUV_stride = dst->getBufStridesInBytes(1);
  hdrFrameInfo.DstImgFmt = (dst->getImgFormat() == eImgFmt_NV21) ?
                              DHDR10P_IMAGE_NV21 : DHDR10P_IMAGE_NV12;
  hdrFrameInfo.SrcImg_fd = src->getFD();
  hdrFrameInfo.SrcImgY_size = src->getBufSizeInBytes(0);
  hdrFrameInfo.SrcImgUV_size = src->getBufSizeInBytes(1);
  hdrFrameInfo.DstImg_fd = dst->getFD();
  hdrFrameInfo.DstImgY_size = dst->getBufSizeInBytes(0);
  hdrFrameInfo.DstImgUV_size = dst->getBufSizeInBytes(1);

  TccsoInfo tccsoInfo = extractTccsoInfo(dst, tccso);
  CameraHdrInfo staticMeta;
  if (isHLG(dynamicRangeProfile)) {
    staticMeta = prepareBasicMetadata();
  } else {
    staticMeta = prepareStaticMetadata(tccsoInfo);
  }
  toSWStaticMeta(staticMeta, dstStaticMeta);

  DHDR10P_DYNAMIC_METADATA_T dstDynamicMeta;
  if (isHDR10p(dynamicRangeProfile)) {
    CameraHdr10pDynamicMetadata dynamicMeta =
      prepareDynamicMetadata(tccsoInfo, tccso);
    toSWDynamicMeta(&dynamicMeta, &dstDynamicMeta);
    hdrFrameInfo.Dynamic_METADATA = &dstDynamicMeta;
  }

  dumpBuffer(src, "beforeSW");
  mHdr10pLib-> MTKHDR10P_SetParam(DHDR10P_FEATURE_SET_FRAME_INFO,
                                  &hdrFrameInfo);
  mHdr10pLib-> MTKHDR10P_Main();
  dst->syncCache(mcam::eCACHECTRL_FLUSH);
  dumpBuffer(dst, "afterSW");
  return true;
}

void Hdr10MetaHelper::dumpBuffer(mcam::IImageBuffer* buf, const char* prefix) {
  if (!mNeedDump) {
    return;
  }
  char path[256] = {};
  auto fmt = buf->getImgFormat();
  int n = snprintf(path, sizeof(path),
      "/data/vendor/camera_dump/hdr10p-%s-PW%dx%d-%zu.%s",
      prefix,
      buf->getImgSize().w, buf->getImgSize().h,
      buf->getBufStridesInBytes(0),
      Utils::Format::queryImageFormatName(fmt).c_str());
  if (n < 0 || n >= sizeof(path)) {
    MY_LOGW("Dump HDR10+ VSS buffer failed.");
    strncpy(path, "path is out of index", sizeof(path));
    path[sizeof(path) - 1] = 0;
  }
  buf->saveToFile(path);
  MY_LOGD("dump img: %s", path);
}


}  // namespace hdr10
}  // namespace NSCam
