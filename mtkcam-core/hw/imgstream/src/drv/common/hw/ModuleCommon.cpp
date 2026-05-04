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
#define LOG_TAG "ImgStream-ModuleCommon"

#include <hw_definition.h>  // for job_thre_pr
#include "ModuleCommon.h"

#include <memory>
#include <vector>

#include "ImgS-Compiler.h"
#include "ImgS-MyLogs.h"

#define LOG_WRN IMGS_LOGW   // Deprecated. Replace it with MY_LOGW().

namespace NSCam {
namespace NSImgStream {


/******************************************************************************
 *
 ******************************************************************************/
static
const std::vector<NSCam::TuningUtils::eModule>
kNddModuleTable = {
  NSCam::TuningUtils::eModule::kREG_TRAW,
  NSCam::TuningUtils::eModule::kREG_LTRAW,
  NSCam::TuningUtils::eModule::kREG_XTRAW,
  NSCam::TuningUtils::eModule::kREG_DIP,
  NSCam::TuningUtils::eModule::kREG_PQDIP_A,
  NSCam::TuningUtils::eModule::kREG_PQDIP_B,
  NSCam::TuningUtils::eModule::kREG_WPE,
  NSCam::TuningUtils::eModule::kREG_WPET,
  NSCam::TuningUtils::eModule::kREG_WPEC,
  NSCam::TuningUtils::eModule::kREG_ME,
};

static NSCam::TuningUtils::INdd* ndd = NSCam::TuningUtils::INdd::getInstance();
bool
updateNddDumpIfEnabled(
    char* nddfp,
    const TuningUtils::eCategory& category,
    const TuningUtils::NddData& nddData) {
  if (cc_unlikely(!ndd)) {
    return false;
  }

  if (cc_likely(!ndd->is_enable_ndd())) {
    return false;
  }

  nddfp[0] = '\0';
  bool needDump = false;
  auto& rNddData = *const_cast<TuningUtils::NddData*>(&nddData);
  size_t i = 0;
  for (; i < kNddModuleTable.size(); i++) {
    auto module = kNddModuleTable[i];
    int res = ndd->query_file_path(category, module, rNddData, nddfp);
    if (!res) {
      needDump = true;
      break;
    }
  }

  MY_LOGI("needDump:%d i:%zu category:%d feature(%d) sensorId(%d) nddfp(%s)",
          needDump, i, category,
          nddData.feature, nddData.sensorId,
          nddfp);

  return needDump;
}


int TaskPriorityMapping(IMG_PRIORITY pri) {
  switch (pri) {
    case IMG_PRIORITY_PREVIEW:
    case IMG_PRIORITY_RECORD:
      return job_thre_pr_high;
    case IMG_PRIORITY_AUX_1:
      return job_thre_pr_middle;
    case IMG_PRIORITY_AUX_2:
      return job_thre_pr_low;
    case IMG_PRIORITY_DEFAULT:
      return job_thre_pr_low;
    default:
      MY_LOGE("Can't find Task Priority Mapping IMG_PRIORITY:%d", pri);
      return -1;
  }
}


MUINT32 ImgBufFmtMappingToV4L2FmtNormal(NSCam::EImageFormat eImgFmtBuf) {
  switch (eImgFmtBuf) {
    // YUV Format
    case eImgFmt_NV61:
      return V4L2_PIX_FMT_NV61;
    case eImgFmt_NV16:
      return V4L2_PIX_FMT_NV16;
    case eImgFmt_NV12:
      return V4L2_PIX_FMT_NV12;
    case eImgFmt_NV21:
      return V4L2_PIX_FMT_NV21;
    case eImgFmt_YV16:
      return V4L2_PIX_FMT_YUV422P;
    case eImgFmt_I422:
      return V4L2_PIX_FMT_YUV422;
    case eImgFmt_I420:
      return V4L2_PIX_FMT_YUV420;
    case eImgFmt_YV12:
      return V4L2_PIX_FMT_YVU420;
    case eImgFmt_Y8:
      return V4L2_PIX_FMT_GREY;
    case eImgFmt_Y8_2PLANE:
      return V4L2_PIX_FMT_MTISP_Y8_2P;
    case eImgFmt_UYVY:
      return V4L2_PIX_FMT_UYVY;
    case eImgFmt_YUY2:
      return V4L2_PIX_FMT_YUYV;
    case eImgFmt_YVYU:
      return V4L2_PIX_FMT_YVYU;
    case eImgFmt_VYUY:
      return V4L2_PIX_FMT_VYUY;
    case eImgFmt_MTK_YUYV_Y210:
      return V4L2_PIX_FMT_YUYV_Y210P;
    case eImgFmt_MTK_YVYU_Y210:
      return V4L2_PIX_FMT_YVYU_Y210P;
    case eImgFmt_MTK_UYVY_Y210:
      return V4L2_PIX_FMT_UYVY_Y210P;
    case eImgFmt_MTK_VYUY_Y210:
      return V4L2_PIX_FMT_VYUY_Y210P;
    case eImgFmt_MTK_YUV_P210:
      return V4L2_PIX_FMT_YUV_2P210P;
    case eImgFmt_MTK_YVU_P210:
      return V4L2_PIX_FMT_YVU_2P210P;
    case eImgFmt_MTK_YUV_P210_3PLANE:
      return V4L2_PIX_FMT_YUV_3P210P;
    case eImgFmt_MTK_YUV_P010:
      return V4L2_PIX_FMT_YUV_2P010P;
    case eImgFmt_MTK_YVU_P010:
      return V4L2_PIX_FMT_YVU_2P010P;
    case eImgFmt_MTK_YUV_P010_3PLANE:
      return V4L2_PIX_FMT_YUV_3P010P;
    case eImgFmt_YUYV_Y210:
      return V4L2_PIX_FMT_YUYV_Y210;
    case eImgFmt_YVYU_Y210:
      return V4L2_PIX_FMT_YVYU_Y210;
    case eImgFmt_UYVY_Y210:
      return V4L2_PIX_FMT_UYVY_Y210;
    case eImgFmt_VYUY_Y210:
      return V4L2_PIX_FMT_VYUY_Y210;
    case eImgFmt_YUV_P210:
      return V4L2_PIX_FMT_YUV_2P210;
    case eImgFmt_YVU_P210:
      return V4L2_PIX_FMT_YVU_2P210;
    case eImgFmt_YUV_P210_3PLANE:
      return V4L2_PIX_FMT_YUV_3P210;
    case eImgFmt_YUV_P010:
      return V4L2_PIX_FMT_YUV_2P010;
    case eImgFmt_YVU_P010:
      return V4L2_PIX_FMT_YVU_2P010;
    case eImgFmt_YUV_P010_3PLANE:
      return V4L2_PIX_FMT_YUV_3P010;
    case eImgFmt_MTK_YUV_P012:
      return V4L2_PIX_FMT_YUV_2P012P;
    case eImgFmt_MTK_YVU_P012:
      return V4L2_PIX_FMT_YVU_2P012P;
    case eImgFmt_YUV_P012:
      return V4L2_PIX_FMT_YUV_2P012;
    case eImgFmt_YVU_P012:
      return V4L2_PIX_FMT_YVU_2P012;
    // UFBC YUV Format
    case eImgFmt_UFBC_NV12:
      return V4L2_PIX_FMT_UFBC_NV12;
    case eImgFmt_UFBC_NV21:
      return V4L2_PIX_FMT_UFBC_NV21;
    case eImgFmt_UFBC_YUV_P010:
      return V4L2_PIX_FMT_UFBC_YUV_2P010P;
    case eImgFmt_UFBC_YVU_P010:
      return V4L2_PIX_FMT_UFBC_YVU_2P010P;
    case eImgFmt_UFBC_YUV_P012:
      return V4L2_PIX_FMT_UFBC_YUV_2P012P;
    case eImgFmt_UFBC_YVU_P012:
      return V4L2_PIX_FMT_UFBC_YVU_2P012P;
    // RGB Format
    case eImgFmt_RGB565:
      return V4L2_PIX_FMT_RGB565;
    case eImgFmt_RGB888:
      return V4L2_PIX_FMT_RGB24;
    case eImgFmt_RGBA8888:
      return V4L2_PIX_FMT_RGBA32;
    case eImgFmt_BGRA8888:
      return V4L2_PIX_FMT_BGRA32;
    case eImgFmt_RGB48:
      return V4L2_PIX_FMT_MTISP_RGB48;
    // AFBC format
    case eImgFmt_AFBC_RGBA8888:
      return V4L2_PIX_FMT_AFBC_RGBA32;
    case eImgFmt_AFBC_NV12:
      return V4L2_PIX_FMT_AFBC_NV12;
    case eImgFmt_AFBC_NV21:
      return V4L2_PIX_FMT_AFBC_NV21;
    case eImgFmt_AFBC_YUV_P010:
      return V4L2_PIX_FMT_AFBC_YUV_2P010P;
    // RGB 3 Plane Format
    case eImgFmt_RGB8_PAK_3PLANE:
      return V4L2_PIX_FMT_MTISP_RGB3PP8;
    case eImgFmt_RGB10_PAK_3PLANE:
      return V4L2_PIX_FMT_MTISP_RGB3PP10;
    case eImgFmt_RGB12_PAK_3PLANE:
      return V4L2_PIX_FMT_MTISP_RGB3PP12;
    case eImgFmt_RGB8_UNPAK_3PLANE:
      return V4L2_PIX_FMT_MTISP_RGB3PU8;
    case eImgFmt_RGB10_UNPAK_3PLANE:
      return V4L2_PIX_FMT_MTISP_RGB3PU10;
    case eImgFmt_RGB12_UNPAK_3PLANE:
      return V4L2_PIX_FMT_MTISP_RGB3PU12;
    // WARP Format
    case eImgFmt_WARP_2PLANE:
      return V4L2_PIX_FMT_WARP2P;
    // Tuning Data Format
    case eImgFmt_BLOB:
    case eImgFmt_ISP_TUNING:
      return V4L2_META_FMT_MTISP_DESC;
    case eImgFmt_STA_BYTE:
      return V4L2_PIX_FMT_MTISP_Y8;
    case eImgFmt_STA_2BYTE:
      return V4L2_PIX_FMT_MTISP_Y16;
    case eImgFmt_STA_3BYTE:
      return V4L2_PIX_FMT_MTISP_Y24;
    case eImgFmt_STA_4BYTE:
      return V4L2_PIX_FMT_MTISP_Y32;
    default:
      break;
  }
  return 0;
}

MUINT32 ImgBufFmtMappingToV4L2FmtOrder(NSCam::EImageFormat eImgFmtBuf,
                                       MUINT32 ColorArrangement) {
  switch (eImgFmtBuf) {
    // RAW Format
    case eImgFmt_BAYER10_MIPI:
      if (ColorArrangement == SENSOR_FORMAT_ORDER_RAW_B)
        return V4L2_PIX_FMT_MTISP_SBGGRM10;
      else if (ColorArrangement == SENSOR_FORMAT_ORDER_RAW_Gb)
        return V4L2_PIX_FMT_MTISP_SGBRGM10;
      else if (ColorArrangement == SENSOR_FORMAT_ORDER_RAW_Gr)
        return V4L2_PIX_FMT_MTISP_SGRBGM10;
      else if (ColorArrangement == SENSOR_FORMAT_ORDER_RAW_R)
        return V4L2_PIX_FMT_MTISP_SRGGBM10;
      LOG_WRN(
          "Error!! don't support Imgbuf format(%x), ColorArrangement(%d) "
          "convert to v4l2 format\n",
          eImgFmtBuf, ColorArrangement);
      return V4L2_PIX_FMT_MTISP_SBGGRM10;
    case eImgFmt_BAYER12_MIPI:
      if (ColorArrangement == SENSOR_FORMAT_ORDER_RAW_B)
        return V4L2_PIX_FMT_MTISP_SBGGRM12;
      else if (ColorArrangement == SENSOR_FORMAT_ORDER_RAW_Gb)
        return V4L2_PIX_FMT_MTISP_SGBRGM12;
      else if (ColorArrangement == SENSOR_FORMAT_ORDER_RAW_Gr)
        return V4L2_PIX_FMT_MTISP_SGRBGM12;
      else if (ColorArrangement == SENSOR_FORMAT_ORDER_RAW_R)
        return V4L2_PIX_FMT_MTISP_SRGGBM12;
      LOG_WRN(
          "Error!! don't support Imgbuf format(%x), ColorArrangement(%d) "
          "convert to v4l2 format\n",
          eImgFmtBuf, ColorArrangement);
      return V4L2_PIX_FMT_MTISP_SBGGRM12;
    case eImgFmt_BAYER14_MIPI:
      if (ColorArrangement == SENSOR_FORMAT_ORDER_RAW_B)
        return V4L2_PIX_FMT_MTISP_SBGGRM14;
      else if (ColorArrangement == SENSOR_FORMAT_ORDER_RAW_Gb)
        return V4L2_PIX_FMT_MTISP_SGBRGM14;
      else if (ColorArrangement == SENSOR_FORMAT_ORDER_RAW_Gr)
        return V4L2_PIX_FMT_MTISP_SGRBGM14;
      else if (ColorArrangement == SENSOR_FORMAT_ORDER_RAW_R)
        return V4L2_PIX_FMT_MTISP_SRGGBM14;
      LOG_WRN(
          "Error!! don't support Imgbuf format(%x), ColorArrangement(%d) "
          "convert to v4l2 format\n",
          eImgFmtBuf, ColorArrangement);
      return V4L2_PIX_FMT_MTISP_SBGGRM14;
    case eImgFmt_BAYER8:
      if (ColorArrangement == SENSOR_FORMAT_ORDER_RAW_B)
        return V4L2_PIX_FMT_MTISP_SBGGR8;
      else if (ColorArrangement == SENSOR_FORMAT_ORDER_RAW_Gb)
        return V4L2_PIX_FMT_MTISP_SGBRG8;
      else if (ColorArrangement == SENSOR_FORMAT_ORDER_RAW_Gr)
        return V4L2_PIX_FMT_MTISP_SGRBG8;
      else if (ColorArrangement == SENSOR_FORMAT_ORDER_RAW_R)
        return V4L2_PIX_FMT_MTISP_SRGGB8;
      LOG_WRN(
          "Error!! don't support Imgbuf format(%x), ColorArrangement(%d) "
          "convert to v4l2 format\n",
          eImgFmtBuf, ColorArrangement);
      return V4L2_PIX_FMT_MTISP_SBGGR8;
    case eImgFmt_BAYER10:
      if (ColorArrangement == SENSOR_FORMAT_ORDER_RAW_B)
        return V4L2_PIX_FMT_MTISP_SBGGR10;
      else if (ColorArrangement == SENSOR_FORMAT_ORDER_RAW_Gb)
        return V4L2_PIX_FMT_MTISP_SGBRG10;
      else if (ColorArrangement == SENSOR_FORMAT_ORDER_RAW_Gr)
        return V4L2_PIX_FMT_MTISP_SGRBG10;
      else if (ColorArrangement == SENSOR_FORMAT_ORDER_RAW_R)
        return V4L2_PIX_FMT_MTISP_SRGGB10;
      LOG_WRN(
          "Error!! don't support Imgbuf format(%x), ColorArrangement(%d) "
          "convert to v4l2 format\n",
          eImgFmtBuf, ColorArrangement);
      return V4L2_PIX_FMT_MTISP_SBGGR10;
    case eImgFmt_BAYER12:
      if (ColorArrangement == SENSOR_FORMAT_ORDER_RAW_B)
        return V4L2_PIX_FMT_MTISP_SBGGR12;
      else if (ColorArrangement == SENSOR_FORMAT_ORDER_RAW_Gb)
        return V4L2_PIX_FMT_MTISP_SGBRG12;
      else if (ColorArrangement == SENSOR_FORMAT_ORDER_RAW_Gr)
        return V4L2_PIX_FMT_MTISP_SGRBG12;
      else if (ColorArrangement == SENSOR_FORMAT_ORDER_RAW_R)
        return V4L2_PIX_FMT_MTISP_SRGGB12;
      LOG_WRN(
          "Error!! don't support Imgbuf format(%x), ColorArrangement(%d) "
          "convert to v4l2 format\n",
          eImgFmtBuf, ColorArrangement);
      return V4L2_PIX_FMT_MTISP_SBGGR12;
    case eImgFmt_BAYER14:
      if (ColorArrangement == SENSOR_FORMAT_ORDER_RAW_B)
        return V4L2_PIX_FMT_MTISP_SBGGR14;
      else if (ColorArrangement == SENSOR_FORMAT_ORDER_RAW_Gb)
        return V4L2_PIX_FMT_MTISP_SGBRG14;
      else if (ColorArrangement == SENSOR_FORMAT_ORDER_RAW_Gr)
        return V4L2_PIX_FMT_MTISP_SGRBG14;
      else if (ColorArrangement == SENSOR_FORMAT_ORDER_RAW_R)
        return V4L2_PIX_FMT_MTISP_SRGGB14;
      LOG_WRN(
          "Error!! don't support Imgbuf format(%x), ColorArrangement(%d) "
          "convert to v4l2 format\n",
          eImgFmtBuf, ColorArrangement);
      return V4L2_PIX_FMT_MTISP_SBGGR14;
    case eImgFmt_BAYER10_UNPAK:
      if (ColorArrangement == SENSOR_FORMAT_ORDER_RAW_B)
        return V4L2_PIX_FMT_MTISP_SBGGRU10;
      else if (ColorArrangement == SENSOR_FORMAT_ORDER_RAW_Gb)
        return V4L2_PIX_FMT_MTISP_SGBRGU10;
      else if (ColorArrangement == SENSOR_FORMAT_ORDER_RAW_Gr)
        return V4L2_PIX_FMT_MTISP_SGRBGU10;
      else if (ColorArrangement == SENSOR_FORMAT_ORDER_RAW_R)
        return V4L2_PIX_FMT_MTISP_SRGGBU10;
      LOG_WRN(
          "Error!! don't support Imgbuf format(%x), ColorArrangement(%d) "
          "convert to v4l2 format\n",
          eImgFmtBuf, ColorArrangement);
      return V4L2_PIX_FMT_MTISP_SBGGRU10;
    case eImgFmt_BAYER12_UNPAK:
      if (ColorArrangement == SENSOR_FORMAT_ORDER_RAW_B)
        return V4L2_PIX_FMT_MTISP_SBGGRU12;
      else if (ColorArrangement == SENSOR_FORMAT_ORDER_RAW_Gb)
        return V4L2_PIX_FMT_MTISP_SGBRGU12;
      else if (ColorArrangement == SENSOR_FORMAT_ORDER_RAW_Gr)
        return V4L2_PIX_FMT_MTISP_SGRBGU12;
      else if (ColorArrangement == SENSOR_FORMAT_ORDER_RAW_R)
        return V4L2_PIX_FMT_MTISP_SRGGBU12;
      LOG_WRN(
          "Error!! don't support Imgbuf format(%x), ColorArrangement(%d) "
          "convert to v4l2 format\n",
          eImgFmtBuf, ColorArrangement);
      return V4L2_PIX_FMT_MTISP_SBGGRU12;
    case eImgFmt_BAYER14_UNPAK:
      if (ColorArrangement == SENSOR_FORMAT_ORDER_RAW_B)
        return V4L2_PIX_FMT_MTISP_SBGGRU14;
      else if (ColorArrangement == SENSOR_FORMAT_ORDER_RAW_Gb)
        return V4L2_PIX_FMT_MTISP_SGBRGU14;
      else if (ColorArrangement == SENSOR_FORMAT_ORDER_RAW_Gr)
        return V4L2_PIX_FMT_MTISP_SGRBGU14;
      else if (ColorArrangement == SENSOR_FORMAT_ORDER_RAW_R)
        return V4L2_PIX_FMT_MTISP_SRGGBU14;
      LOG_WRN(
          "Error!! don't support Imgbuf format(%x), ColorArrangement(%d) "
          "convert to v4l2 format\n",
          eImgFmtBuf, ColorArrangement);
      return V4L2_PIX_FMT_MTISP_SBGGRU14;
    case eImgFmt_BAYER15_UNPAK:
      if (ColorArrangement == SENSOR_FORMAT_ORDER_RAW_B)
        return V4L2_PIX_FMT_MTISP_SBGGRU15;
      else if (ColorArrangement == SENSOR_FORMAT_ORDER_RAW_Gb)
        return V4L2_PIX_FMT_MTISP_SGBRGU15;
      else if (ColorArrangement == SENSOR_FORMAT_ORDER_RAW_Gr)
        return V4L2_PIX_FMT_MTISP_SGRBGU15;
      else if (ColorArrangement == SENSOR_FORMAT_ORDER_RAW_R)
        return V4L2_PIX_FMT_MTISP_SRGGBU15;
      LOG_WRN(
          "Error!! don't support Imgbuf format(%x), ColorArrangement(%d) "
          "convert to v4l2 format\n",
          eImgFmtBuf, ColorArrangement);
      return V4L2_PIX_FMT_MTISP_SBGGRU15;
    case eImgFmt_BAYER16_UNPAK:
      if (ColorArrangement == SENSOR_FORMAT_ORDER_RAW_B)
        return V4L2_PIX_FMT_MTISP_SBGGR16;
      else if (ColorArrangement == SENSOR_FORMAT_ORDER_RAW_Gb)
        return V4L2_PIX_FMT_MTISP_SGBRG16;
      else if (ColorArrangement == SENSOR_FORMAT_ORDER_RAW_Gr)
        return V4L2_PIX_FMT_MTISP_SGRBG16;
      else if (ColorArrangement == SENSOR_FORMAT_ORDER_RAW_R)
        return V4L2_PIX_FMT_MTISP_SRGGB16;
      LOG_WRN(
          "Error!! don't support Imgbuf format(%x), ColorArrangement(%d) "
          "convert to v4l2 format\n",
          eImgFmtBuf, ColorArrangement);
      return V4L2_PIX_FMT_MTISP_SBGGR16;
    case eImgFmt_BAYER22_PAK:
      if (ColorArrangement == SENSOR_FORMAT_ORDER_RAW_B)
        return V4L2_PIX_FMT_MTISP_SBGGR22;
      else if (ColorArrangement == SENSOR_FORMAT_ORDER_RAW_Gb)
        return V4L2_PIX_FMT_MTISP_SGBRG22;
      else if (ColorArrangement == SENSOR_FORMAT_ORDER_RAW_Gr)
        return V4L2_PIX_FMT_MTISP_SGRBG22;
      else if (ColorArrangement == SENSOR_FORMAT_ORDER_RAW_R)
        return V4L2_PIX_FMT_MTISP_SRGGB22;
      LOG_WRN(
          "Error!! don't support Imgbuf format(%x), ColorArrangement(%d) "
          "convert to v4l2 format\n",
          eImgFmtBuf, ColorArrangement);
      return V4L2_PIX_FMT_MTISP_SBGGR22;
    // UFBC RAW Format
    case eImgFmt_UFBC_BAYER8:
      if (ColorArrangement == SENSOR_FORMAT_ORDER_RAW_B)
        return V4L2_PIX_FMT_MTISP_UFBC_SBGGR8;
      else if (ColorArrangement == SENSOR_FORMAT_ORDER_RAW_Gb)
        return V4L2_PIX_FMT_MTISP_UFBC_SGBRG8;
      else if (ColorArrangement == SENSOR_FORMAT_ORDER_RAW_Gr)
        return V4L2_PIX_FMT_MTISP_UFBC_SGRBG8;
      else if (ColorArrangement == SENSOR_FORMAT_ORDER_RAW_R)
        return V4L2_PIX_FMT_MTISP_UFBC_SRGGB8;
      LOG_WRN(
          "Error!! don't support Imgbuf format(%x), ColorArrangement(%d) "
          "convert to v4l2 format\n",
          eImgFmtBuf, ColorArrangement);
      return V4L2_PIX_FMT_MTISP_UFBC_SBGGR8;
    case eImgFmt_UFBC_BAYER10:
      if (ColorArrangement == SENSOR_FORMAT_ORDER_RAW_B)
        return V4L2_PIX_FMT_MTISP_UFBC_SBGGR10;
      else if (ColorArrangement == SENSOR_FORMAT_ORDER_RAW_Gb)
        return V4L2_PIX_FMT_MTISP_UFBC_SGBRG10;
      else if (ColorArrangement == SENSOR_FORMAT_ORDER_RAW_Gr)
        return V4L2_PIX_FMT_MTISP_UFBC_SGRBG10;
      else if (ColorArrangement == SENSOR_FORMAT_ORDER_RAW_R)
        return V4L2_PIX_FMT_MTISP_UFBC_SRGGB10;
      LOG_WRN(
          "Error!! don't support Imgbuf format(%x), ColorArrangement(%d) "
          "convert to v4l2 format\n",
          eImgFmtBuf, ColorArrangement);
      return V4L2_PIX_FMT_MTISP_UFBC_SBGGR10;
    case eImgFmt_UFBC_BAYER12:
      if (ColorArrangement == SENSOR_FORMAT_ORDER_RAW_B)
        return V4L2_PIX_FMT_MTISP_UFBC_SBGGR12;
      else if (ColorArrangement == SENSOR_FORMAT_ORDER_RAW_Gb)
        return V4L2_PIX_FMT_MTISP_UFBC_SGBRG12;
      else if (ColorArrangement == SENSOR_FORMAT_ORDER_RAW_Gr)
        return V4L2_PIX_FMT_MTISP_UFBC_SGRBG12;
      else if (ColorArrangement == SENSOR_FORMAT_ORDER_RAW_R)
        return V4L2_PIX_FMT_MTISP_UFBC_SRGGB12;
      LOG_WRN(
          "Error!! don't support Imgbuf format(%x), ColorArrangement(%d) "
          "convert to v4l2 format\n",
          eImgFmtBuf, ColorArrangement);
      return V4L2_PIX_FMT_MTISP_UFBC_SBGGR12;
    case eImgFmt_UFBC_BAYER14:
      if (ColorArrangement == SENSOR_FORMAT_ORDER_RAW_B)
        return V4L2_PIX_FMT_MTISP_UFBC_SBGGR14;
      else if (ColorArrangement == SENSOR_FORMAT_ORDER_RAW_Gb)
        return V4L2_PIX_FMT_MTISP_UFBC_SGBRG14;
      else if (ColorArrangement == SENSOR_FORMAT_ORDER_RAW_Gr)
        return V4L2_PIX_FMT_MTISP_UFBC_SGRBG14;
      else if (ColorArrangement == SENSOR_FORMAT_ORDER_RAW_R)
        return V4L2_PIX_FMT_MTISP_UFBC_SRGGB14;
      LOG_WRN(
          "Error!! don't support Imgbuf format(%x), ColorArrangement(%d) "
          "convert to v4l2 format\n",
          eImgFmtBuf, ColorArrangement);
      return V4L2_PIX_FMT_MTISP_UFBC_SBGGR14;

    case eImgFmt_FG_BAYER8:
      if (ColorArrangement == SENSOR_FORMAT_ORDER_RAW_B)
        return V4L2_PIX_FMT_MTISP_SBGGR8F;
      else if (ColorArrangement == SENSOR_FORMAT_ORDER_RAW_Gb)
        return V4L2_PIX_FMT_MTISP_SGBRG8F;
      else if (ColorArrangement == SENSOR_FORMAT_ORDER_RAW_Gr)
        return V4L2_PIX_FMT_MTISP_SGRBG8F;
      else if (ColorArrangement == SENSOR_FORMAT_ORDER_RAW_R)
        return V4L2_PIX_FMT_MTISP_SRGGB8F;
      LOG_WRN(
          "Error!! don't support Imgbuf format(%x), ColorArrangement(%d) "
          "convert to v4l2 format\n",
          eImgFmtBuf, ColorArrangement);
      return V4L2_PIX_FMT_MTISP_SBGGR8F;
    case eImgFmt_FG_BAYER10:
      if (ColorArrangement == SENSOR_FORMAT_ORDER_RAW_B)
        return V4L2_PIX_FMT_MTISP_SBGGR10F;
      else if (ColorArrangement == SENSOR_FORMAT_ORDER_RAW_Gb)
        return V4L2_PIX_FMT_MTISP_SGBRG10F;
      else if (ColorArrangement == SENSOR_FORMAT_ORDER_RAW_Gr)
        return V4L2_PIX_FMT_MTISP_SGRBG10F;
      else if (ColorArrangement == SENSOR_FORMAT_ORDER_RAW_R)
        return V4L2_PIX_FMT_MTISP_SRGGB10F;
      LOG_WRN(
          "Error!! don't support Imgbuf format(%x), ColorArrangement(%d) "
          "convert to v4l2 format\n",
          eImgFmtBuf, ColorArrangement);
      return V4L2_PIX_FMT_MTISP_SBGGR10F;
    case eImgFmt_FG_BAYER12:
      if (ColorArrangement == SENSOR_FORMAT_ORDER_RAW_B)
        return V4L2_PIX_FMT_MTISP_SBGGR12F;
      else if (ColorArrangement == SENSOR_FORMAT_ORDER_RAW_Gb)
        return V4L2_PIX_FMT_MTISP_SGBRG12F;
      else if (ColorArrangement == SENSOR_FORMAT_ORDER_RAW_Gr)
        return V4L2_PIX_FMT_MTISP_SGRBG12F;
      else if (ColorArrangement == SENSOR_FORMAT_ORDER_RAW_R)
        return V4L2_PIX_FMT_MTISP_SRGGB12F;
      LOG_WRN(
          "Error!! don't support Imgbuf format(%x), ColorArrangement(%d) "
          "convert to v4l2 format\n",
          eImgFmtBuf, ColorArrangement);
      return V4L2_PIX_FMT_MTISP_SBGGR12F;
     // FullG 2 Plane Format
    case eImgFmt_FG_BAYER8_PAK_2PLANE:
      if (ColorArrangement == SENSOR_FORMAT_ORDER_RAW_B)
        return V4L2_PIX_FMT_MTISP_FGRB2P8_BGGR;
      else if (ColorArrangement == SENSOR_FORMAT_ORDER_RAW_Gb)
        return V4L2_PIX_FMT_MTISP_FGRB2P8_GBRG;
      else if (ColorArrangement == SENSOR_FORMAT_ORDER_RAW_Gr)
        return V4L2_PIX_FMT_MTISP_FGRB2P8_GRBG;
      else if (ColorArrangement == SENSOR_FORMAT_ORDER_RAW_R)
        return V4L2_PIX_FMT_MTISP_FGRB2P8_RGGB;
      LOG_WRN(
          "Error!! don't support Imgbuf format(%x), ColorArrangement(%d) "
          "convert to v4l2 format\n",
          eImgFmtBuf, ColorArrangement);
      return V4L2_PIX_FMT_MTISP_FGRBP8;
    case eImgFmt_FG_BAYER10_PAK_2PLANE:
      if (ColorArrangement == SENSOR_FORMAT_ORDER_RAW_B)
        return V4L2_PIX_FMT_MTISP_FGRB2P10_BGGR;
      else if (ColorArrangement == SENSOR_FORMAT_ORDER_RAW_Gb)
        return V4L2_PIX_FMT_MTISP_FGRB2P10_GBRG;
      else if (ColorArrangement == SENSOR_FORMAT_ORDER_RAW_Gr)
        return V4L2_PIX_FMT_MTISP_FGRB2P10_GRBG;
      else if (ColorArrangement == SENSOR_FORMAT_ORDER_RAW_R)
        return V4L2_PIX_FMT_MTISP_FGRB2P10_RGGB;
      LOG_WRN(
          "Error!! don't support Imgbuf format(%x), ColorArrangement(%d) "
          "convert to v4l2 format\n",
          eImgFmtBuf, ColorArrangement);
      return V4L2_PIX_FMT_MTISP_FGRBP10;
    case eImgFmt_FG_BAYER12_PAK_2PLANE:
      if (ColorArrangement == SENSOR_FORMAT_ORDER_RAW_B)
        return V4L2_PIX_FMT_MTISP_FGRB2P12_BGGR;
      else if (ColorArrangement == SENSOR_FORMAT_ORDER_RAW_Gb)
        return V4L2_PIX_FMT_MTISP_FGRB2P12_GBRG;
      else if (ColorArrangement == SENSOR_FORMAT_ORDER_RAW_Gr)
        return V4L2_PIX_FMT_MTISP_FGRB2P12_GRBG;
      else if (ColorArrangement == SENSOR_FORMAT_ORDER_RAW_R)
        return V4L2_PIX_FMT_MTISP_FGRB2P12_RGGB;
      LOG_WRN(
          "Error!! don't support Imgbuf format(%x), ColorArrangement(%d) "
          "convert to v4l2 format\n",
          eImgFmtBuf, ColorArrangement);
      return V4L2_PIX_FMT_MTISP_FGRBP12;
    // FullG 3 Plane Format
    case eImgFmt_FG_BAYER8_PAK_3PLANE:
      if (ColorArrangement == SENSOR_FORMAT_ORDER_RAW_B)
        return V4L2_PIX_FMT_MTISP_FGRB3P8_BGGR;
      else if (ColorArrangement == SENSOR_FORMAT_ORDER_RAW_Gb)
        return V4L2_PIX_FMT_MTISP_FGRB3P8_GBRG;
      else if (ColorArrangement == SENSOR_FORMAT_ORDER_RAW_Gr)
        return V4L2_PIX_FMT_MTISP_FGRB3P8_GRBG;
      else if (ColorArrangement == SENSOR_FORMAT_ORDER_RAW_R)
        return V4L2_PIX_FMT_MTISP_FGRB3P8_RGGB;
      LOG_WRN(
          "Error!! don't support Imgbuf format(%x), ColorArrangement(%d) "
          "convert to v4l2 format\n",
          eImgFmtBuf, ColorArrangement);
      return V4L2_PIX_FMT_MTISP_FGRB3P8;
    case eImgFmt_FG_BAYER10_PAK_3PLANE:
      if (ColorArrangement == SENSOR_FORMAT_ORDER_RAW_B)
        return V4L2_PIX_FMT_MTISP_FGRB3P10_BGGR;
      else if (ColorArrangement == SENSOR_FORMAT_ORDER_RAW_Gb)
        return V4L2_PIX_FMT_MTISP_FGRB3P10_GBRG;
      else if (ColorArrangement == SENSOR_FORMAT_ORDER_RAW_Gr)
        return V4L2_PIX_FMT_MTISP_FGRB3P10_GRBG;
      else if (ColorArrangement == SENSOR_FORMAT_ORDER_RAW_R)
        return V4L2_PIX_FMT_MTISP_FGRB3P10_RGGB;
      LOG_WRN(
          "Error!! don't support Imgbuf format(%x), ColorArrangement(%d) "
          "convert to v4l2 format\n",
          eImgFmtBuf, ColorArrangement);
      return V4L2_PIX_FMT_MTISP_FGRB3P10;
    case eImgFmt_FG_BAYER12_PAK_3PLANE:
      if (ColorArrangement == SENSOR_FORMAT_ORDER_RAW_B)
        return V4L2_PIX_FMT_MTISP_FGRB3P12_BGGR;
      else if (ColorArrangement == SENSOR_FORMAT_ORDER_RAW_Gb)
        return V4L2_PIX_FMT_MTISP_FGRB3P12_GBRG;
      else if (ColorArrangement == SENSOR_FORMAT_ORDER_RAW_Gr)
        return V4L2_PIX_FMT_MTISP_FGRB3P12_GRBG;
      else if (ColorArrangement == SENSOR_FORMAT_ORDER_RAW_R)
        return V4L2_PIX_FMT_MTISP_FGRB3P12_RGGB;
      LOG_WRN(
          "Error!! don't support Imgbuf format(%x), ColorArrangement(%d) "
          "convert to v4l2 format\n",
          eImgFmtBuf, ColorArrangement);
      return V4L2_PIX_FMT_MTISP_FGRB3P12;
    default:
      break;
  }
  return 0;
}

MUINT32 ImgBufFmtMappingToV4L2Fmt(NSCam::EImageFormat eImgFmtBuf,
                                  MUINT32 ColorArrangement,
                                  const std::shared_ptr<mcam::IImageBuffer>&) {
  MUINT32 ret = 0;

  ret = ImgBufFmtMappingToV4L2FmtNormal(eImgFmtBuf);
  if (ret == 0)
    ret = ImgBufFmtMappingToV4L2FmtOrder(eImgFmtBuf,
                                         ColorArrangement);
  if (cc_unlikely(ret == 0)) {
      MY_LOGE(
          "Error!! don't support Imgbuf format(%x), ColorArrangement(%d) "
          "convert to v4l2 format\n",
          eImgFmtBuf, ColorArrangement);
  }
  return ret;
}

bool TransformMapping(imgsysrotation& ImgRot,
                      imgsysflip& ImgFlip,
                      MINT32 Transform) {
  switch (Transform) {
    case 0:
      ImgRot = imgsysrotation_0;
      ImgFlip = imgsysflip_off;
      break;
    case eTransform_FLIP_H:
      ImgRot = imgsysrotation_0;
      ImgFlip = imgsysflip_on;
      break;
    case eTransform_FLIP_V:
      ImgRot = imgsysrotation_180;
      ImgFlip = imgsysflip_on;
      break;
    case eTransform_ROT_180:
      ImgRot = imgsysrotation_180;
      ImgFlip = imgsysflip_off;
      break;
    case eTransform_ROT_90:
      ImgRot = imgsysrotation_90;
      ImgFlip = imgsysflip_off;
      break;
    case (eTransform_FLIP_H | eTransform_ROT_90):
      ImgRot = imgsysrotation_270;
      ImgFlip = imgsysflip_on;
      break;
    case (eTransform_FLIP_V | eTransform_ROT_90):
      ImgRot = imgsysrotation_90;
      ImgFlip = imgsysflip_on;
      break;
    case eTransform_ROT_270:
      ImgRot = imgsysrotation_270;
      ImgFlip = imgsysflip_off;
      break;
    default:
      MY_LOGE(
          "Error!! We don't support this transform, Please check enque "
          "setting!!\n");
      return false;
  }
  return true;
}

};  // namespace NSImgStream
};  // namespace NSCam
